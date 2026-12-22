"""Multithreaded C version of CpuBackend (same models, same servo law, bit-identical; about 10x faster per thread).

Needs a C compiler, with OpenMP for more than one thread (tested with gcc on Linux only); the shared library is compiled on first use against the MuJoCo headers and library of the
installed `mujoco` wheel. Two extras that are off by default and only used by the controller comparison:
`cal_gain` / `cal_off` map the commanded joint angle to the angle the servo is really driven to (calibration error),
and `com_shift` displaces the chassis centre of mass.
"""
import copy
import ctypes
import glob
import hashlib
import os
import subprocess
import tempfile
from pathlib import Path

import mujoco
import numpy as np
import torch

from .config import DECIM

SRC = Path(__file__).parent / "native" / "stepper.c"
NP = 43


def _build():
    mj = Path(mujoco.__file__).parent
    lib = sorted(glob.glob(str(mj / "libmujoco.so*")) + glob.glob(str(mj / "libmujoco*.dylib")))[0]
    key = hashlib.sha256(SRC.read_bytes() + mujoco.__version__.encode() + str(mj).encode()).hexdigest()[:16]
    cache = Path(os.environ.get("STANDUP_NATIVE_DIR", Path(tempfile.gettempdir()) / f"standup-native-{os.getuid()}"))
    cache.mkdir(mode=0o700, parents=True, exist_ok=True)
    out = cache / f"stepper-{key}.so"
    if not out.exists():
        tmp = cache / f"{out.name}.{os.getpid()}"
        # -ffp-contract=off: no fused multiply-add, so the servo law rounds exactly like numpy
        cmd = [os.environ.get("CC", "gcc"), "-O2", "-ffp-contract=off", "-fPIC", "-shared", f"-I{mj / 'include'}",
               str(SRC), "-o", str(tmp), lib, f"-Wl,-rpath,{mj}", "-lm"]
        if subprocess.run(cmd + ["-fopenmp"], capture_output=True).returncode != 0:
            subprocess.run(cmd, check=True)      # no OpenMP: same results, single thread
        os.replace(tmp, out)
    return ctypes.CDLL(str(out))


_lib = None


def _ptr(a):
    return a.ctypes.data_as(ctypes.c_void_p)


class NativeBackend:
    def __init__(self, xml, n, threads=1):
        global _lib
        if _lib is None:
            _lib = _build()
        self.n, self.device, self.threads = n, torch.device("cpu"), threads
        m = self.mjm = mujoco.MjModel.from_xml_path(xml)
        self._models = [m] + [copy.copy(m) for _ in range(threads - 1)]
        self._datas = [mujoco.MjData(x) for x in self._models]
        self._mp = (ctypes.c_void_p * threads)(*[x._address for x in self._models])
        self._dp = (ctypes.c_void_p * threads)(*[x._address for x in self._datas])
        self.floor = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "floor")
        self.gcls = np.full(m.ngeom, -1, np.int32)
        for g in range(m.ngeom):
            if g == self.floor:
                self.gcls[g] = 0
            elif m.geom_contype[g] or m.geom_conaffinity[g]:
                self.gcls[g] = int(m.geom_bodyid[g])
        self.acc_adr, self.gyro_adr = m.sensor("acc").adr[0], m.sensor("gyro").adr[0]
        self.qpos, self.qvel, self.warm = np.zeros((n, 9)), np.zeros((n, 8)), np.zeros((n, 8))
        self.sens, self.params = np.zeros((n, m.nsensordata)), np.zeros((n, NP))
        self.beta, self.mside = np.zeros((n, 2)), np.zeros((n, 2))
        self.cal_gain, self.cal_off, self.com_shift = np.ones((n, 2)), np.zeros((n, 2)), np.zeros((n, 3))
        self._touched = np.arange(n, dtype=np.int32)

    def set_params(self, idx, p):
        i = idx.numpy()
        f = lambda k: p[k].double().numpy().reshape(len(i), -1)
        self.params[i] = np.concatenate([f("mass"), f("ipos"), f("inertia"), f("iquat"), f("subtreemass"), f("damping"),
                                         f("armature"), f("frictionloss"), f("floor_friction")], 1)
        self.params[i, 3:6] += self.com_shift[i]

    def set_backlash(self, idx, half_play):
        self.beta[idx.numpy()] = half_play.double().numpy()

    def set_state(self, idx, qpos, qvel):
        i = idx.numpy().astype(np.int32)
        self.qpos[i], self.qvel[i] = qpos.double().numpy(), qvel.double().numpy()
        self.warm[i] = 0; self.sens[i] = 0; self.mside[i] = 0
        self._touched = i

    def lowest_z(self):
        """Lowest collision point of the worlds of the last set_state call (the others read 0)."""
        out = np.zeros(len(self._touched))
        _lib.su_lowest_z(len(out), _ptr(self._touched), self.threads, self._mp, self._dp, _ptr(self.gcls), self.floor,
                         _ptr(self.qpos), _ptr(out))
        z = np.zeros(self.n); z[self._touched] = out
        return torch.tensor(z, dtype=torch.float32)

    def control_step(self, cmd_buf, latency, servo, xfrc_chassis, use_graph=None):
        n = self.n
        cmd = np.ascontiguousarray(cmd_buf.double().numpy() * self.cal_gain[:, None] + self.cal_off[:, None])
        lat = np.ascontiguousarray(latency.numpy().astype(np.int32))
        sv, xf = (np.ascontiguousarray(x.double().numpy()) for x in (servo, xfrc_chassis))
        tau2, sat, flags, mind = np.empty((n, 2)), np.empty((n, 2)), np.empty((n, 4)), np.empty(n)
        _lib.su_control_step(n, DECIM, self.threads, self._mp, self._dp, _ptr(self.gcls), self.floor,
                             self.sens.shape[1], _ptr(self.qpos), _ptr(self.qvel), _ptr(self.warm), _ptr(self.sens),
                             _ptr(self.params), _ptr(cmd), _ptr(lat), _ptr(sv), _ptr(xf), _ptr(self.beta),
                             _ptr(self.mside), _ptr(tau2), _ptr(sat), _ptr(flags), _ptr(mind))
        T = lambda x: torch.tensor(x, dtype=torch.float32)
        return dict(tau2=T(tau2), sat=T(sat), flags=T(flags), mind=T(mind))

    def state(self):
        T = lambda x: torch.tensor(x, dtype=torch.float32)
        a, g = self.acc_adr, self.gyro_adr
        return dict(qpos=T(self.qpos), qvel=T(self.qvel), acc=T(self.sens[:, a:a + 3]), gyro=T(self.sens[:, g:g + 3]))
