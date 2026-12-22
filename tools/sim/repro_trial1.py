"""Simulate the start attitude of physical trial 1 (20261210_122340): lying with body -Y up, joints ASSUMED at 0, hold-pose arm.
Usage: .venv-sim/bin/python tools/sim/repro_trial1.py [--lo l0 l1] [--hi h0 h1] [--rate 20] [--torque_scale 1] [--speed_scale 1] [--secs 10] [--fwobs 1]
"""
import argparse, math, sys, os, json
import numpy as np, torch
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, f"{ROOT}/src")
from standup import config as C
from standup.env import StandupEnv, quat_to_mat, axis_angle_quat
from standup.backend_cpu import CpuBackend
from standup.policy import Actor
p = argparse.ArgumentParser()
p.add_argument("--lo", type=float, nargs=2, default=[-C.CMD_LIMIT] * 2)
p.add_argument("--hi", type=float, nargs=2, default=[C.CMD_LIMIT] * 2)
p.add_argument("--rate", type=float, default=20.0)
p.add_argument("--torque_scale", type=float, default=1.0)
p.add_argument("--speed_scale", type=float, default=1.0)
p.add_argument("--secs", type=float, default=10.0)
p.add_argument("--fwobs", type=int, default=1)
p.add_argument("--ckpt", default=f"{ROOT}/export/ft4_s0/actor_only.pt")
p.add_argument("--tag", default="run")
p.add_argument("--up", default=None, help="start: world up expressed in the body frame, e.g. -0.86,0.03,-0.44")
p.add_argument("--q0", type=float, nargs=2, default=[0.0, 0.0])  # initial joint angles (rad), commanded = actual
p.add_argument("--neutral_rate", type=float, default=0.0)  # firmware supervisor: after the standing latch ramp q to 0
p.add_argument("--prehold", type=float, default=0.0)  # s of open-loop command at (lo[0], hi[1]) before the policy
a = p.parse_args()
torch.manual_seed(0)
MD = f"{ROOT}/model/rl"
r = C.Ranges(**{**C.NOMINAL.__dict__, "fw_obs": bool(a.fwobs), "max_rate": (a.rate, a.rate),
                "acc_noise": (0.0, 0.0), "gyro_noise": (0.0, 0.0)})
b = CpuBackend(f"{MD}/standup_c3_r3d_rl.xml", 1)
env = StandupEnv(b, r, f"{MD}/mass_properties.json", seed=0, episode_s=a.secs + a.prehold + 1)
# servo params: [tp, b, kp, db]; b = tp / w0 (back-EMF); reduce torque and/or speed
sv = env.servo.clone()
tp0, w0 = sv[0, :, 0].clone(), sv[0, :, 0] / sv[0, :, 1]
tp, w = tp0 * a.torque_scale, w0 * a.speed_scale
sv[0, :, 0], sv[0, :, 1] = tp, tp / w
env.servo = sv
m = b.models[0]; m.dof_damping[6:8] = (tp / w).numpy()
# initial state: body -Y up (rotate -90 deg about x), joints 0, resting contact
if a.up:
    ub = torch.tensor([float(x) for x in a.up.split(",")]); ub = ub / ub.norm(); ez = torch.tensor([0.0, 0, 1])
    ax = torch.linalg.cross(ub, ez); ang = torch.acos(torch.clamp(ub @ ez, -1, 1))
    ax = ax / ax.norm() if ax.norm() > 1e-6 else torch.tensor([1.0, 0, 0])
    q = axis_angle_quat(ax[None], ang[None])
else:
    q = axis_angle_quat(torch.tensor([[1.0, 0, 0]]), torch.tensor([-math.pi / 2]))
qpos = torch.zeros(1, 9); qpos[0, 2] = 0.3; qpos[0, 3:7] = q; qpos[0, 7:9] = torch.tensor(a.q0); qvel = torch.zeros(1, 8)
b.set_state(torch.tensor([0]), qpos, qvel); z = b.lowest_z()
qpos[0, 2] += -z[0] + 0.0005; b.set_state(torch.tensor([0]), qpos, qvel)
env.lo[:] = torch.tensor(a.lo); env.hi[:] = torch.tensor(a.hi)
env.rate[:] = a.rate if a.rate > 0 else 1e9
env.qcmd[:] = torch.tensor(a.q0); env.cmd_buf[:] = torch.tensor(a.q0); env.act_hist[:] = 0
acc0 = quat_to_mat(qpos[:, 3:7]).transpose(1, 2) @ torch.tensor([0, 0, C.G])
f0 = env._frame(torch.cat([acc0, torch.zeros(1, 3)], 1), torch.tensor([0]), torch.tensor([a.q0]) / C.CMD_LIMIT)
env.obs_hist[:] = f0[:, None]; env.last_imu[:] = torch.cat([acc0, torch.zeros(1, 3)], 1)
ck = torch.load(a.ckpt, map_location="cpu", weights_only=False)
act = Actor(); act.load_state_dict(ck["actor"] if "actor" in ck else ck); act.eval()
obs = env.obs(); rows = []
if a.prehold > 0:
    u0 = torch.tensor([[a.lo[0] / C.CMD_LIMIT, a.hi[1] / C.CMD_LIMIT]])
    for _ in range(int(a.prehold / C.CTRL_DT)): obs, *_ = env.step(u0)
    st = b.state(); up = quat_to_mat(st["qpos"][:, 3:7])[0, 2]
    print(f"prehold end: roll {math.atan2(float(up[1]), float(up[2])):+.3f} q {st['qpos'][0,7:9].tolist()} |w| {float(st['qvel'][0,3:6].norm()):.4f} gyro {st['gyro'][0].tolist()}")
first_up = None
latched, ok_t, tilted_t, falls, latch_t = False, 0.0, 0.0, [], []
with torch.no_grad():
    for t in range(int(a.secs / C.CTRL_DT)):
        if t % 50 == 49 and os.environ.get("SEC"): print("  t", (t+1)*C.CTRL_DT, "roll", round(rows[-1]["roll"],2), "act", [round(v,2) for v in rows[-1]["act"]], "gx", round(rows[-1]["gx"],2))
        u = act(obs)
        if a.neutral_rate > 0:
            if latched:
                tilted_t = tilted_t + C.CTRL_DT if rows and rows[-1]["tilt"] >= 15 else 0.0
                if tilted_t >= 0.1 - 1e-6:
                    latched = False; falls.append((t + 1) * C.CTRL_DT); ok_t = 0.0
            if latched:
                qn = env.qcmd[0].clone(); step = a.neutral_rate * C.CTRL_DT
                qn = qn - torch.clamp(qn, -step, step)
                u = (qn / C.CMD_LIMIT)[None]
            elif rows:
                ok_t = ok_t + C.CTRL_DT if rows[-1]["tilt"] < 15 and rows[-1]["gmax"] < 0.5 else 0.0
                if ok_t >= 1.0 - 1e-6:
                    latched = True; latch_t.append((t + 1) * C.CTRL_DT)
        obs, _, _, info = env.step(u)
        st = b.state(); R = quat_to_mat(st["qpos"][:, 3:7]); up = R[0, 2]  # world z in body
        roll = math.atan2(float(up[1]), float(up[2])); tilt = math.degrees(math.acos(float(up[2].clamp(-1, 1))))
        if first_up is None and bool(info["stable"][0]) and tilt < 15: first_up = (t + 1) * C.CTRL_DT
        rows.append(dict(t=(t + 1) * C.CTRL_DT, act=u[0].clamp(-1, 1).tolist(), qcmd=env.qcmd[0].tolist(),
                         q=st["qpos"][0, 7:9].tolist(), roll=roll, tilt=tilt, gx=float(st["gyro"][0, 0]),
                         gmax=float(st["gyro"][0].abs().max())))
print(f"[{a.tag}] tp={tp.tolist()} w0_deg={torch.rad2deg(w).tolist()} lo={a.lo} hi={a.hi} rate={a.rate} fwobs={a.fwobs}")
for x in rows[:50:2]:
    print(f" {x['t']:.2f} act {x['act'][0]:+.2f} {x['act'][1]:+.2f} qcmd {x['qcmd'][0]:+.2f} {x['qcmd'][1]:+.2f} q {x['q'][0]:+.2f} {x['q'][1]:+.2f} roll {x['roll']:+.2f} gx {x['gx']:+.2f}")
rl = [x["roll"] for x in rows]; i = int(np.argmax(rl[:100]))
fin = rows[-1]
print(f"SUMMARY {a.tag}: stood={'y' if first_up else 'n'} t_up={first_up} peak_roll_1st2s={rl[i]:+.2f}@{rows[i]['t']:.2f} "
      f"final roll={fin['roll']:+.2f} tilt={fin['tilt']:.0f}deg act={[round(v,2) for v in fin['act']]} q={[round(v,2) for v in fin['q']]} "
      f"first_acts={[[round(v,2) for v in x['act']] for x in rows[:3]]}")
if a.neutral_rate > 0:
    after = [x for x in rows if latch_t and x["t"] > latch_t[0]]
    print(f"NEUTRAL {a.tag}: latch={latch_t} falls={falls} max_tilt_after_latch={max((x['tilt'] for x in after), default=None)} "
          f"final q={[round(v,2) for v in rows[-1]['q']]} qcmd={[round(v,2) for v in rows[-1]['qcmd']]} final tilt={rows[-1]['tilt']:.1f}")
