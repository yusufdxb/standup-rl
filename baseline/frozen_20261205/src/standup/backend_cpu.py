"""CPU reference backend: one MjModel/MjData per world, MuJoCo C physics, identical servo law in numpy.

Used with the full-hull model (all self-contacts) as the independent reference and evaluator.
"""
import numpy as np
import mujoco
import torch

from .config import DECIM


class CpuBackend:
    def __init__(self, xml, n, device="cpu"):
        self.n, self.device = n, torch.device("cpu")
        self.models = [mujoco.MjModel.from_xml_path(xml) for _ in range(n)]
        self.datas = [mujoco.MjData(m) for m in self.models]
        m = self.mjm = self.models[0]
        self.floor = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "floor")
        self.gcls = np.full(m.ngeom, -1)
        for g in range(m.ngeom):
            if g == self.floor:
                self.gcls[g] = 0
            elif m.geom_contype[g] or m.geom_conaffinity[g]:
                self.gcls[g] = int(m.geom_bodyid[g])
        self.acc_adr, self.gyro_adr = m.sensor("acc").adr[0], m.sensor("gyro").adr[0]
        self.pts = None

    def set_params(self, idx, p):
        for k, i in enumerate(idx.tolist()):
            m = self.models[i]
            m.body_mass[1:4] = p["mass"][k].numpy()
            m.body_ipos[1:4] = p["ipos"][k].numpy()
            m.body_inertia[1:4] = p["inertia"][k].numpy()
            m.body_iquat[1:4] = p["iquat"][k].numpy()
            m.body_subtreemass[1:4] = p["subtreemass"][k].numpy()
            m.dof_damping[6:8] = p["damping"][k].numpy()
            m.dof_armature[6:8] = p["armature"][k].numpy()
            m.dof_frictionloss[6:8] = p["frictionloss"][k].numpy()
            m.geom_friction[self.floor, 0] = float(p["floor_friction"][k])

    def set_state(self, idx, qpos, qvel):
        for k, i in enumerate(idx.tolist()):
            d = self.datas[i]
            mujoco.mj_resetData(self.models[i], d)
            d.qpos[:] = qpos[k].double().numpy()
            d.qvel[:] = qvel[k].double().numpy()

    def lowest_z(self):
        """Exact: minimum over collision geoms of the AABB-free support distance via mj_geomDistance to floor."""
        z = np.zeros(self.n)
        for i, (m, d) in enumerate(zip(self.models, self.datas)):
            mujoco.mj_kinematics(m, d)
            mujoco.mj_camlight(m, d)
            best = 1e9
            for g in range(m.ngeom):
                if self.gcls[g] <= 0:
                    continue
                fromto = np.zeros(6)
                dist = mujoco.mj_geomDistance(m, d, g, self.floor, 1.0, fromto)
                best = min(best, dist + float(d.geom_xpos[self.floor][2]))  # floor at z=0
            z[i] = best
        return torch.tensor(z, dtype=torch.float32)

    def control_step(self, cmd_buf, latency, servo, xfrc_chassis, use_graph=None):
        n = self.n
        cmd, lat, sv = cmd_buf.double().numpy(), latency.numpy(), servo.double().numpy()
        xf = xfrc_chassis.double().numpy()
        tau2, sat = np.zeros((n, 2)), np.zeros((n, 2))
        flags, mind = np.zeros((n, 4)), np.ones(n)
        for i, (m, d) in enumerate(zip(self.models, self.datas)):
            d.xfrc_applied[1] = xf[i]
            for s in range(DECIM):
                k = 0 if s >= lat[i] else (1 if s + DECIM >= lat[i] else 2)
                target = cmd[i, k]
                q, v = d.qpos[7:9], d.qvel[6:8]
                tp, b, kp, db = sv[i, :, 0], sv[i, :, 1], sv[i, :, 2], sv[i, :, 3]
                e = target - q
                e = np.where(np.abs(e) <= db, 0.0, e - np.sign(e) * db)
                duty = np.clip(kp * e, -1.0, 1.0)
                tau = np.clip(tp * duty - b * v, -tp, tp)
                d.ctrl[:] = tau + b * v
                tau2[i] += tau * tau
                sat[i] += np.abs(tau) >= 0.999 * tp
                mujoco.mj_step(m, d)
                for c in d.contact[: d.ncon]:
                    if c.dist > 0:
                        continue
                    a, bb = self.gcls[c.geom1], self.gcls[c.geom2]
                    if a < 0 or bb < 0:
                        continue
                    if a == 0 or bb == 0:
                        flags[i, a + bb - 1] = 1.0
                    else:
                        flags[i, 3] = 1.0
                        mind[i] = min(mind[i], c.dist)
        T = lambda x: torch.tensor(x, dtype=torch.float32)
        return dict(tau2=T(tau2 / DECIM), sat=T(sat / DECIM), flags=T(flags), mind=T(mind))

    def state(self):
        qpos = torch.tensor(np.stack([d.qpos for d in self.datas]), dtype=torch.float32)
        qvel = torch.tensor(np.stack([d.qvel for d in self.datas]), dtype=torch.float32)
        sd = np.stack([d.sensordata for d in self.datas])
        return dict(qpos=qpos, qvel=qvel, acc=torch.tensor(sd[:, self.acc_adr:self.acc_adr + 3], dtype=torch.float32),
                    gyro=torch.tensor(sd[:, self.gyro_adr:self.gyro_adr + 3], dtype=torch.float32))
