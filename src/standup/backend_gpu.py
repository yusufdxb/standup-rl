"""MuJoCo Warp backend: N worlds on the GPU, servo law + contact accounting in Warp kernels,
one control step (DECIM physics steps) captured as a single CUDA graph.

Body ids: 0 world, 1 chassis, 2 mid_link, 3 arm. qpos: [xyz, quat wxyz, j_lower, j_upper].
"""
import numpy as np
import mujoco
import torch
import warp as wp
import mujoco_warp as mjw

from .config import DECIM

BATCHED = ["body_mass", "body_ipos", "body_inertia", "body_iquat", "body_subtreemass",
           "dof_damping", "dof_armature", "dof_frictionloss", "geom_friction"]


@wp.kernel
def servo_kernel(qpos: wp.array2d(dtype=float), qvel: wp.array2d(dtype=float),
                 cmd_buf: wp.array3d(dtype=float), latency: wp.array(dtype=int),
                 servo: wp.array3d(dtype=float), substep: int, beta_arr: wp.array2d(dtype=float), dt: float,
                 mside: wp.array2d(dtype=float),
                 ctrl: wp.array2d(dtype=float), tau2: wp.array2d(dtype=float), sat: wp.array2d(dtype=float)):
    w, j = wp.tid()
    L = latency[w]
    k = int(2)
    if substep >= L:
        k = 0
    elif substep + DECIM >= L:
        k = 1
    target = cmd_buf[w, k, j]
    q = qpos[w, 7 + j]
    v = qvel[w, 6 + j]
    tp = servo[w, j, 0]
    b = servo[w, j, 1]
    kp = servo[w, j, 2]
    db = servo[w, j, 3]
    e = target - q
    if wp.abs(e) <= db:
        e = 0.0
    else:
        e = e - wp.sign(e) * db
    duty = wp.clamp(kp * e, -1.0, 1.0)
    tau = wp.clamp(tp * duty - b * v, -tp, tp)   # linear torque-speed line, |tau| <= peak
    applied = tau
    beta = beta_arr[w, j]
    if beta > 0.0:
        # Backlash as torque-reversal dead time: mside = motor position inside the play, relative to the output,
        # in [-beta, beta]. Torque passes only when the motor sits on the face it pushes; after a torque reversal
        # the motor crosses the gap at its unloaded speed (duty * no-load speed). Tends to no backlash as beta -> 0.
        dirn = wp.sign(tau)
        s = mside[w, j]
        if dirn != 0.0:
            if s * dirn >= beta - 1.0e-7:
                mside[w, j] = dirn * beta
            else:
                applied = 0.0
                spd = wp.max(wp.abs(tau) / tp, 0.05) * (tp / b)
                mside[w, j] = wp.clamp(s + dirn * spd * dt, -beta, beta)
        else:
            applied = 0.0
    ctrl[w, j] = applied + b * v                 # joint damping b (implicit) re-applies -b*v
    tau2[w, j] = tau2[w, j] + tau * tau
    if wp.abs(tau) >= 0.999 * tp:
        sat[w, j] = sat[w, j] + 1.0


@wp.kernel
def contact_kernel(nacon: wp.array(dtype=int), geom: wp.array(dtype=wp.vec2i), dist: wp.array(dtype=float),
                   worldid: wp.array(dtype=int), gcls: wp.array(dtype=int),
                   flags: wp.array2d(dtype=float), mind: wp.array(dtype=float)):
    # flags: 0 chassis-floor, 1 mid-floor, 2 arm-floor, 3 robot self-contact (counted at last substep only)
    c = wp.tid()
    if c >= nacon[0]:
        return
    if dist[c] > 0.0:
        return
    g = geom[c]
    a = gcls[g[0]]
    b = gcls[g[1]]
    w = worldid[c]
    if a < 0 or b < 0:
        return
    if a == 0 or b == 0:
        r = a + b  # other body class 1..3
        flags[w, r - 1] = 1.0
    else:
        flags[w, 3] = 1.0
        wp.atomic_min(mind, w, dist[c])


class GpuBackend:
    def __init__(self, xml, n, device="cuda:0", contacts_per_world=24, njmax=96):
        self.n, self.device = n, torch.device(device)
        self.stream = torch.cuda.Stream(device=self.device)
        torch.cuda.set_stream(self.stream)
        wp.set_device(device)
        wp.set_stream(wp.stream_from_torch(self.stream))
        self.mjm = mujoco.MjModel.from_xml_path(xml)
        self.m = mjw.put_model(self.mjm, batch_sizes={f: n for f in BATCHED})
        self.d = mjw.make_data(self.mjm, nworld=n, naconmax=n * contacts_per_world, njmax=njmax)
        self.naconmax = n * contacts_per_world
        T = wp.to_torch
        self.qpos, self.qvel, self.ctrl = T(self.d.qpos), T(self.d.qvel), T(self.d.ctrl)
        self.sensordata, self.xfrc = T(self.d.sensordata), T(self.d.xfrc_applied)
        self.qacc_ws, self.xpos, self.xquat = T(self.d.qacc_warmstart), T(self.d.xpos), T(self.d.xquat)
        self.mf = {f: T(getattr(self.m, f)) for f in BATCHED}
        floor = mujoco.mj_name2id(self.mjm, mujoco.mjtObj.mjOBJ_GEOM, "floor")
        gcls = np.full(self.mjm.ngeom, -1, np.int32)
        for g in range(self.mjm.ngeom):
            if g == floor:
                gcls[g] = 0
            elif self.mjm.geom_contype[g] or self.mjm.geom_conaffinity[g]:
                gcls[g] = int(self.mjm.geom_bodyid[g])  # 1,2,3
        self.gcls = wp.array(gcls, dtype=int)
        self.floor = floor
        self.acc_adr = self.mjm.sensor("acc").adr[0]
        self.gyro_adr = self.mjm.sensor("gyro").adr[0]
        # graph inputs / outputs (persistent)
        self.w_cmd = wp.zeros((n, 3, 2), dtype=float)
        self.w_lat = wp.zeros(n, dtype=int)
        self.w_servo = wp.zeros((n, 2, 4), dtype=float)
        self.w_tau2 = wp.zeros((n, 2), dtype=float)
        self.w_sat = wp.zeros((n, 2), dtype=float)
        self.w_flags = wp.zeros((n, 4), dtype=float)
        self.w_mind = wp.zeros(n, dtype=float)
        self.w_beta = wp.zeros((n, 2), dtype=float)
        self.w_mside = wp.zeros((n, 2), dtype=float)
        self.t_beta, self.t_mside = T(self.w_beta), T(self.w_mside)
        self.t_cmd, self.t_lat, self.t_servo = T(self.w_cmd), T(self.w_lat), T(self.w_servo)
        self.t_tau2, self.t_sat, self.t_flags, self.t_mind = T(self.w_tau2), T(self.w_sat), T(self.w_flags), T(self.w_mind)
        self.graph = None
        # robot surface points per body (for reset placement): train-model hull vertices + box corners
        self.pts = self._surface_points()

    def _surface_points(self):
        pts = {1: [], 2: [], 3: []}
        m = self.mjm
        for g in range(m.ngeom):
            b = int(m.geom_bodyid[g])
            if b == 0 or not (m.geom_contype[g] or m.geom_conaffinity[g]):
                continue
            R = np.zeros(9); mujoco.mju_quat2Mat(R, m.geom_quat[g]); R = R.reshape(3, 3)
            if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
                mid = m.geom_dataid[g]
                v = m.mesh_vert[m.mesh_vertadr[mid]: m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
            elif m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX:
                s = m.geom_size[g]
                v = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]) * s
            else:
                continue
            pts[b].append(v @ R.T + m.geom_pos[g])
        out = {}
        for b, lst in pts.items():
            P = np.vstack(lst)
            if len(P) > 400:
                P = P[np.random.default_rng(0).choice(len(P), 400, replace=False)]
            out[b] = torch.tensor(P, dtype=torch.float32, device=self.device)
        return out

    # ---------------------------------------------------------------- params / state
    def set_params(self, idx, p):
        """p: dict of torch tensors indexed like idx. Keys: mass(…,3) ipos(…,3,3) inertia(…,3,3) iquat(…,3,4)
        subtreemass(…,3) damping(…,2) armature(…,2) frictionloss(…,2) floor_friction(…)."""
        mf = self.mf
        mf["body_mass"][idx, 1:4] = p["mass"]
        mf["body_ipos"][idx, 1:4] = p["ipos"]
        mf["body_inertia"][idx, 1:4] = p["inertia"]
        mf["body_iquat"][idx, 1:4] = p["iquat"]
        mf["body_subtreemass"][idx, 1:4] = p["subtreemass"]
        mf["dof_damping"][idx, 6:8] = p["damping"]
        mf["dof_armature"][idx, 6:8] = p["armature"]
        mf["dof_frictionloss"][idx, 6:8] = p["frictionloss"]
        mf["geom_friction"][idx, self.floor, 0] = p["floor_friction"]

    def set_state(self, idx, qpos, qvel):
        self.qpos[idx] = qpos
        self.qvel[idx] = qvel
        self.qacc_ws[idx] = 0.0
        self.ctrl[idx] = 0.0
        self.xfrc[idx] = 0.0
        self.t_mside[idx] = 0.0   # motor centred in the play at reset

    def set_backlash(self, idx, half_play):
        self.t_beta[idx] = half_play.to(self.device)

    def lowest_z(self):
        from .env import quat_to_mat
        mjw.kinematics(self.m, self.d)
        xmat = quat_to_mat(self.xquat)
        z = []
        for b, P in self.pts.items():
            pw = torch.einsum("nij,pj->npi", xmat[:, b], P) + self.xpos[:, b, None]
            z.append(pw[..., 2].min(1).values)
        return torch.stack(z, 1).min(1).values

    # ---------------------------------------------------------------- stepping
    def _substeps(self):
        self.w_tau2.zero_(); self.w_sat.zero_(); self.w_flags.zero_(); self.w_mind.fill_(1.0)
        for s in range(DECIM):
            wp.launch(servo_kernel, dim=(self.n, 2),
                      inputs=[self.d.qpos, self.d.qvel, self.w_cmd, self.w_lat, self.w_servo, s, self.w_beta,
                              float(self.mjm.opt.timestep), self.w_mside],
                      outputs=[self.d.ctrl, self.w_tau2, self.w_sat])
            mjw.step(self.m, self.d)
            wp.launch(contact_kernel, dim=self.naconmax,
                      inputs=[self.d.nacon, self.d.contact.geom, self.d.contact.dist, self.d.contact.worldid, self.gcls],
                      outputs=[self.w_flags, self.w_mind])

    def control_step(self, cmd_buf, latency, servo, xfrc_chassis, use_graph=True):
        self.t_cmd.copy_(cmd_buf); self.t_lat.copy_(latency); self.t_servo.copy_(servo)
        self.xfrc[:, 1, :] = xfrc_chassis
        if not use_graph:
            self._substeps()
        else:
            if self.graph is None:
                self._substeps()  # this call: eager (also compiles kernels); then record without executing
                with wp.ScopedCapture() as cap:
                    self._substeps()
                self.graph = cap.graph
            else:
                wp.capture_launch(self.graph)
        return dict(tau2=self.t_tau2 / DECIM, sat=self.t_sat / DECIM, flags=self.t_flags.clone(),
                    mind=self.t_mind.clone())

    def state(self):
        sd = self.sensordata
        return dict(qpos=self.qpos, qvel=self.qvel,
                    acc=sd[:, self.acc_adr:self.acc_adr + 3], gyro=sd[:, self.gyro_adr:self.gyro_adr + 3])
