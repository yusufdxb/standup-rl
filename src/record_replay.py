"""Record closed-loop MuJoCo episodes for firmware replay / equivalence tests.

Deployment semantics (matches firmware SHADOW with nominal limits): target at start = hold pose 0, travel +-90,
no slew limit, previous-command observation = processed target. Writes per episode:
  imu[T,6]   accelerometer (m/s^2) and gyro (rad/s) exactly as the policy saw them (noise included, clamped)
  obs[T,24]  actor observation, act[T,2] actor output clipped to [-1,1], q_cmd[T,2] processed target (rad)
Format: .npz plus a raw little-endian float32 file (imu only, T x 6) for upload to the firmware.
python -I record_replay.py <root> <ckpt> <out_dir> [episodes] [ranges=robust_no_push] [actor=torch|f32|q8]"""
import sys, os, json, hashlib
import numpy as np, torch
root, ck, out = sys.argv[1], sys.argv[2], sys.argv[3]
n = int(sys.argv[4]) if len(sys.argv) > 4 else 4
rname = sys.argv[5] if len(sys.argv) > 5 else "robust_no_push"
mode = sys.argv[6] if len(sys.argv) > 6 else "torch"
sys.path.insert(0, f"{root}/src")
from standup import config as C
from standup.config import CMD_LIMIT, G
from standup.env import StandupEnv
from standup.backend_cpu import CpuBackend
from standup.policy import Actor
from standup.embedded import EmbeddedActor
from standup.success import episode_success
os.makedirs(out, exist_ok=True)
sd = torch.load(ck, map_location="cpu", weights_only=False)["actor"]
pol = Actor(); pol.load_state_dict(sd); pol.eval()
if mode != "torch":
    pol = EmbeddedActor(sd, mode)
b = CpuBackend(f"{root}/model/rl/standup_c3_r3d_rl.xml", n)
env = StandupEnv(b, C.HELDOUT[rname], f"{root}/model/rl/mass_properties.json", seed=80_000, episode_s=C.EVAL_EPISODE_S)
# firmware start: processed target = hold pose 0, previous-command feature 0 in every history frame
env.cmd_buf.zero_(); env.qcmd.zero_()
oh = env.obs_hist.clone(); oh[:, :, 6:8] = 0; env.obs_hist = oh
T = env.T - 1
imu, obs, act, qc = (np.zeros((n, T, k), np.float32) for k in (6, 24, 2, 2))
o = env.obs()
fin = None
with torch.no_grad():
    for t in range(T):
        a = pol(o).clamp(-1, 1)
        obs[:, t] = o.numpy(); act[:, t] = a.numpy(); qc[:, t] = (a * CMD_LIMIT).numpy()
        f0 = o[:, :8].numpy()
        imu[:, t, :3] = f0[:, :3] * G; imu[:, t, 3:] = f0[:, 3:6] * 8.0
        o, r, d, info = env.step(a)
        if "final" in info: fin = info["final"]
succ = env.succ.numpy().tolist()
meta = dict(ckpt=ck, ckpt_sha256=hashlib.sha256(open(ck, "rb").read()).hexdigest(), actor=mode, ranges=rname,
            steps=T, control_hz=50, success_at_end=succ,
            semantics="start target 0, travel +-90 deg, no slew limit, prev_cmd = processed target")
for i in range(n):
    np.savez(f"{out}/ep{i}.npz", imu=imu[i], obs=obs[i], act=act[i], q_cmd=qc[i])
    imu[i].astype("<f4").tofile(f"{out}/ep{i}_imu.f32")
json.dump(meta, open(f"{out}/meta.json", "w"), indent=1)
print(json.dumps(meta))
