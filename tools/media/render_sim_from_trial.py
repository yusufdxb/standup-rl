#!/usr/bin/env python3
"""Closed-loop MuJoCo run of the deployed policy from a recorded trial's start pose, rendered with the twin UI camera.

    .venv-sim/bin/python -I tools/media/render_sim_from_trial.py --out FRAMES_DIR \
        --up 0.026,-1.005,-0.0075 --q0 0 0 --lo -1.51 -1.27 --hi 1.40 1.55 --rate 20 --secs 4.4

Initial state and stepping are identical to tools/sim/repro_trial1.py (CPU reference model, NOMINAL ranges with
fw_obs and the given slew rate, no IMU noise, seed 0, export/ft4_s0/actor_only.pt). One frame per 50 Hz control
step (f00000.png = t 0, before the first action). Camera = twin UI pane camera: offset (0.48,-0.58,0.27) from a
target 0.05 m above the chassis origin (followed in x/y like the twin's SIM pane), vertical fov 32 deg, 660x992.
Writes FRAMES_DIR/sim_track.json with t, tilt_deg, roll per frame and first-upright time.
"""
import argparse, json, math, sys
from pathlib import Path
import numpy as np, torch, mujoco
from PIL import Image

p = argparse.ArgumentParser()
p.add_argument("--root", default=str(Path(__file__).resolve().parents[2]))
p.add_argument("--out", required=True)
p.add_argument("--up", required=True)
p.add_argument("--q0", type=float, nargs=2, default=[0.0, 0.0])
p.add_argument("--lo", type=float, nargs=2, required=True)
p.add_argument("--hi", type=float, nargs=2, required=True)
p.add_argument("--rate", type=float, default=20.0)
p.add_argument("--secs", type=float, default=4.4)
p.add_argument("--W", type=int, default=660)
p.add_argument("--H", type=int, default=992)
a = p.parse_args()
ROOT = Path(a.root).resolve()
sys.path.insert(0, str(ROOT / "src"))
from standup import config as C  # noqa: E402
from standup.env import StandupEnv, quat_to_mat, axis_angle_quat  # noqa: E402
from standup.backend_cpu import CpuBackend  # noqa: E402
from standup.policy import Actor  # noqa: E402

torch.manual_seed(0)
MD = ROOT / "model/rl"
r = C.Ranges(**{**C.NOMINAL.__dict__, "fw_obs": True, "max_rate": (a.rate, a.rate),
                "acc_noise": (0.0, 0.0), "gyro_noise": (0.0, 0.0)})
b = CpuBackend(str(MD / "standup_c3_r3d_rl.xml"), 1)
env = StandupEnv(b, r, str(MD / "mass_properties.json"), seed=0, episode_s=a.secs + 1)
ub = torch.tensor([float(x) for x in a.up.split(",")]); ub = ub / ub.norm(); ez = torch.tensor([0.0, 0, 1])
ax = torch.linalg.cross(ub, ez); ang = torch.acos(torch.clamp(ub @ ez, -1, 1))
ax = ax / ax.norm() if ax.norm() > 1e-6 else torch.tensor([1.0, 0, 0])
q = axis_angle_quat(ax[None], ang[None])
qpos = torch.zeros(1, 9); qpos[0, 2] = 0.3; qpos[0, 3:7] = q; qpos[0, 7:9] = torch.tensor(a.q0); qvel = torch.zeros(1, 8)
b.set_state(torch.tensor([0]), qpos, qvel); z = b.lowest_z()
qpos[0, 2] += -z[0] + 0.0005; b.set_state(torch.tensor([0]), qpos, qvel)
env.lo[:] = torch.tensor(a.lo); env.hi[:] = torch.tensor(a.hi)
env.rate[:] = a.rate if a.rate > 0 else 1e9
env.qcmd[:] = torch.tensor(a.q0); env.cmd_buf[:] = torch.tensor(a.q0); env.act_hist[:] = 0
acc0 = quat_to_mat(qpos[:, 3:7]).transpose(1, 2) @ torch.tensor([0, 0, C.G])
f0 = env._frame(torch.cat([acc0, torch.zeros(1, 3)], 1), torch.tensor([0]), torch.tensor([a.q0]) / C.CMD_LIMIT)
env.obs_hist[:] = f0[:, None]; env.last_imu[:] = torch.cat([acc0, torch.zeros(1, 3)], 1)
ck = torch.load(ROOT / "export/ft4_s0/actor_only.pt", map_location="cpu", weights_only=False)
act = Actor(); act.load_state_dict(ck["actor"] if "actor" in ck else ck); act.eval()

# renderer: render_sim.py styling (lightened checker floor, far-plane pixels white), twin camera geometry
m, d = b.models[0], b.datas[0]
tid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_TEXTURE, "grid")
if tid >= 0:
    adr, n = m.tex_adr[tid], m.tex_width[tid] * m.tex_height[tid] * m.tex_nchannel[tid]
    px = m.tex_data[adr:adr + n].astype(np.float32)
    m.tex_data[adr:adr + n] = (255 - (255 - px) * 0.18).astype(np.uint8)
m.vis.global_.offwidth, m.vis.global_.offheight = max(a.W, m.vis.global_.offwidth), max(a.H, m.vis.global_.offheight)
m.vis.global_.fovy = 32.0
m.mat_emission[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_MATERIAL, "grid")] = 0.75  # visual only: light floor like the twin pane
m.vis.headlight.ambient[:] = 0.25
rr, rd = mujoco.Renderer(m, a.H, a.W), mujoco.Renderer(m, a.H, a.W)
rd.enable_depth_rendering()
cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
off = np.array([0.48, -0.58, 0.27])
cam.distance = float(np.linalg.norm(off))
cam.azimuth = math.degrees(math.atan2(-off[1], -off[0]))
cam.elevation = -math.degrees(math.asin(off[2] / cam.distance))
x0 = d.qpos[0:2].copy()  # chassis origin at start = twin anchor (0, 0)
follow = np.zeros(2)
out = Path(a.out); out.mkdir(parents=True, exist_ok=True)


def shot(k):
    global follow
    mujoco.mj_forward(m, d)
    follow = follow + 0.08 * ((d.qpos[0:2] - x0) - follow) if k else follow
    cam.lookat[:] = (x0[0] + follow[0], x0[1] + follow[1], 0.05)
    for _ in range(2):
        rr.update_scene(d, cam); img = rr.render().copy()
        rd.update_scene(d, cam); depth = rd.render()
    img[depth >= depth.max() * 0.999] = 255
    Image.fromarray(img).save(out / f"f{k:05d}.png")


def tilt_roll():
    R = quat_to_mat(torch.tensor(d.qpos[3:7], dtype=torch.float32)[None])[0]; up = R[2]
    return math.degrees(math.acos(float(up[2].clamp(-1, 1)))), math.atan2(float(up[1]), float(up[2]))


obs = env.obs(); track = []
tl, rl = tilt_roll(); track.append(dict(t=0.0, tilt=tl, roll=rl)); shot(0)
first_up = None
with torch.no_grad():
    for k in range(1, int(round(a.secs / C.CTRL_DT)) + 1):
        obs, _, _, info = env.step(act(obs))
        tl, rl = tilt_roll()
        if first_up is None and bool(info["stable"][0]) and tl < 15:
            first_up = k * C.CTRL_DT
        track.append(dict(t=round(k * C.CTRL_DT, 3), tilt=tl, roll=rl, q=d.qpos[7:9].tolist()))
        shot(k)
(out / "sim_track.json").write_text(json.dumps(dict(args=vars(a), first_up_s=first_up, ctrl_dt=C.CTRL_DT,
                                                     track=track), indent=0))
print(f"frames {len(track)} first_up={first_up} final tilt={track[-1]['tilt']:.1f} deg")
