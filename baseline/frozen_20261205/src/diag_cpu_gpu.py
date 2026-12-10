"""Isolate CPU vs GPU differences: free-fall, upright-on-ground, with/without per-world param writes."""
import sys, math
import numpy as np, mujoco, torch
sys.path.insert(0, f"{sys.argv[1]}/src")
from standup.backend_gpu import GpuBackend
from standup.backend_cpu import CpuBackend
from standup.env import quat_to_mat

TR = f"{sys.argv[1]}/model/rl/standup_c3_r3d_train.xml"
n = 4
mjm = mujoco.MjModel.from_xml_path(TR)
servo = torch.tensor([[0.17, 0.17 / math.radians(550), 7.2, 0.0087]] * 2).repeat(n, 1, 1)
lat = torch.full((n,), 10, dtype=torch.int32)


def run(case, write_params, steps=5):
    gb = GpuBackend(TR, n); cb = CpuBackend(TR, n)
    q = np.zeros((n, 9)); q[:, 3] = 1
    if case == "air":
        q[:, 2] = 0.3
    else:
        q[:, 2] = 0.0012
    q[:, 7:9] = [[0.3, -0.4]] * n
    if write_params:  # write nominal (unchanged) values through the batched views on both sides
        for f in ["body_mass", "body_ipos", "body_inertia", "body_iquat", "body_subtreemass"]:
            gb.mf[f][:] = torch.tensor(getattr(mjm, f), dtype=torch.float32, device="cuda")
    qt = torch.tensor(q, dtype=torch.float32)
    gb.set_state(torch.arange(n, device="cuda"), qt.cuda(), torch.zeros(n, 8, device="cuda"))
    cb.set_state(torch.arange(n), qt, torch.zeros(n, 8))
    cmd = torch.zeros(n, 3, 2); cmd[:, :, 0] = 0.8; cmd[:, :, 1] = -0.8
    out = []
    for k in range(steps):
        gb.control_step(cmd.cuda(), lat.cuda(), servo.cuda(), torch.zeros(n, 6, device="cuda"), use_graph=False)
        cb.control_step(cmd, lat, servo, torch.zeros(n, 6))
        g, c = gb.state(), cb.state()
        out.append(((g["qpos"].cpu() - c["qpos"]).abs().max().item(), (g["qvel"].cpu() - c["qvel"]).abs().max().item(),
                    (g["acc"].cpu() - c["acc"]).abs().max().item()))
    print(case, "write_params" if write_params else "", ["%.2e/%.2e/%.2e" % o for o in out])
    print("   gpu qpos0", g["qpos"][0].cpu().numpy().round(4), "\n   cpu qpos0", c["qpos"][0].numpy().round(4))


for case in ["air", "ground"]:
    for wpar in [False, True]:
        run(case, wpar)
