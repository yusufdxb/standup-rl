"""Pre-training validation suite. Writes docs/validation_report.json and prints PASS/FAIL per check.

python validate.py <root>    (root = <repo root>)
"""
import sys, json, math, time, itertools
import numpy as np
import mujoco
import torch

sys.path.insert(0, f"{sys.argv[1]}/src")
from standup import config as C
from standup.env import StandupEnv, quat_to_mat

ROOT = sys.argv[1]
RL = f"{ROOT}/model/rl/standup_c3_r3d_rl.xml"
TR = f"{ROOT}/model/rl/standup_c3_r3d_train.xml"
MJ = f"{ROOT}/model/rl/mass_properties.json"
rep, ok_all = {}, True


def check(name, ok, **data):
    global ok_all
    ok_all &= bool(ok)
    rep[name] = dict(ok=bool(ok), **{k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in data.items()})
    print(f"[{'PASS' if ok else 'FAIL'}] {name}: " + json.dumps(rep[name], default=float)[:400], flush=True)


# ---------------------------------------------------------------- 1 model, mass, geometry
for nm, path in [("rl", RL), ("train", TR)]:
    m = mujoco.MjModel.from_xml_path(path)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    tot = float(m.body_mass[1:].sum())
    check(f"load_{nm}", abs(tot - 0.1007) < 1e-6 and m.nu == 2 and m.nq == 9, total_mass_g=tot * 1e3,
          ngeom=int(m.ngeom), nmesh=int(m.nmesh), body_mass_g=(m.body_mass[1:] * 1e3).round(3))
m = mujoco.MjModel.from_xml_path(RL); d = mujoco.MjData(m)
d.qpos[:] = 0; d.qpos[2] = 0.001; d.qpos[3] = 1; mujoco.mj_forward(m, d)
ax_l, ax_u = d.xaxis[m.joint("j_lower").id], d.xaxis[m.joint("j_upper").id]
an_l, an_u = d.xanchor[m.joint("j_lower").id] * 1e3, d.xanchor[m.joint("j_upper").id] * 1e3
check("joint_axes", np.allclose(ax_l, [1, 0, 0]) and np.allclose(ax_u, [0, 1, 0]) and abs(ax_l @ ax_u) < 1e-9
      and np.allclose(an_l, [-19.2, 0, 55.1], atol=1e-6) and np.allclose(an_u, [-1.8, -17.4, 100.1], atol=1e-6),
      lower_axis=ax_l, upper_axis=ax_u, lower_anchor_mm=an_l, upper_anchor_mm=an_u,
      note="CAD axes: lower X-parallel line at (Y=26,Z=54.1)mm, upper Y-parallel at (X=34.2,Z=99.1)mm assembly coords; world = assembly - (36,26,0) + 1 mm lift")
# joint sign convention: +q_lower rotates mid-link about +X (tip moves -Y); +q_upper about +Y (tip moves +X)
def tip(ql, qu):
    d.qpos[7], d.qpos[8] = ql, qu; mujoco.mj_kinematics(m, d); return d.site("arm_tip").xpos.copy() * 1e3
t0, tl, tu = tip(0, 0), tip(0.3, 0), tip(0, 0.3)
check("joint_sign_convention", tl[1] < t0[1] and tu[0] > t0[0], tip0_mm=t0, tip_lower_p03_mm=tl, tip_upper_p03_mm=tu)
# assembly COM and static standing margin over all commanded joint poses
d.qpos[:] = 0; d.qpos[2] = 0.001; d.qpos[3] = 1
foot = np.array([[-36, -26], [36, 26]]) * 1e-3  # base footprint from body_r3 bbox (mm -> m)
margins, worst = [], None
for ql, qu in itertools.product(np.linspace(-C.CMD_LIMIT, C.CMD_LIMIT, 19), repeat=2):
    d.qpos[7], d.qpos[8] = ql, qu
    mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d)
    com = d.subtree_com[1]
    mg = min(com[0] - foot[0, 0], foot[1, 0] - com[0], com[1] - foot[0, 1], foot[1, 1] - com[1])
    margins.append(mg)
    if worst is None or mg < worst[0]:
        worst = (mg, math.degrees(ql), math.degrees(qu), (com * 1e3).round(2).tolist())
d.qpos[7:9] = 0; mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d)
check("standing_config_static_feasibility", min(margins) > 0.005, com_ref_pose_mm=(d.subtree_com[1] * 1e3).round(2),
      min_margin_mm=worst[0] * 1e3, worst_pose_deg=worst[1:3], worst_com_mm=worst[3],
      note="COM projection inside 72x52 mm base for every commanded pose in +-90 x +-90 deg (19x19 grid)")
cs = json.load(open(f"{ROOT}/docs/collision_sweep.json"))
check("self_collision_sweep", cs["free_range_lower_deg"][0] <= -100 and cs["free_range_lower_deg"][1] >= 100
      and cs["free_range_upper_deg"][0] <= -100 and cs["free_range_upper_deg"][1] >= 100
      and all(g["n"] == 0 for g in cs["grid"] if abs(g["lower"]) <= 90 and abs(g["upper"]) <= 90)
      and len([r for r in cs["reference_pose"] if r["dist_mm"] < 0]) == 0,
      free_lower_deg=cs["free_range_lower_deg"], free_upper_deg=cs["free_range_upper_deg"],
      note="40 CoACD hulls + servo boxes, all body pairs; +-90x+-90 grid collision-free; hard limit +-100 deg")


# ---------------------------------------------------------------- 2 actuator tests (CPU backend, robot upright)
from standup.backend_cpu import CpuBackend


def run_servo_test(xml, ranges, targets, steps, init="upright", seed=0):
    rr = C.Ranges(**{**ranges.__dict__, "init": init})
    env = StandupEnv(CpuBackend(xml, 1), rr, MJ, seed=seed, episode_s=1e3)
    a = torch.tensor([targets], dtype=torch.float32) / C.CMD_LIMIT
    log = []
    for k in range(steps):
        _, _, _, info = env.step(a)
        st = env.b.state()
        dd = env.b.datas[0]
        log.append(dict(q=st["qpos"][0, 7:9].numpy().copy(), qd=st["qvel"][0, 6:8].numpy().copy(),
                        tau=(dd.actuator_force - env.servo[0, :, 1].numpy() * dd.qvel[6:8]).copy(),
                        tilt=float(info["tilt"][0])))
    return env, log


# step response of the upper servo 0 -> 60 deg, robot upright
env, log = run_servo_test(RL, C.NOMINAL, [0.0, math.radians(60)], 30)
q = np.array([l["q"][1] for l in log]); qd = np.array([l["qd"][1] for l in log])
t90 = next((i for i, x in enumerate(q) if x > math.radians(54)), None)
peak = float(np.abs(qd).max())
check("actuator_step_response_upper", t90 is not None and peak <= math.radians(550) * 1.02,
      time_to_90pct_s=None if t90 is None else (t90 + 1) * C.CTRL_DT, peak_speed_deg_s=math.degrees(peak),
      final_deg=math.degrees(q[-1]), no_load_speed_deg_s=550,
      expected="~0.11 s per 60 deg at no load + 20 ms latency")
env, log = run_servo_test(RL, C.NOMINAL, [math.radians(60), 0.0], 30)
q = np.array([l["q"][0] for l in log])
check("actuator_step_response_lower", q[-1] > math.radians(55), final_deg=math.degrees(q[-1]),
      time_to_55deg_s=next(((i + 1) * C.CTRL_DT for i, x in enumerate(q) if x > math.radians(55)), None))
# torque law: applied motor torque never exceeds peak; torque-speed line
taus = np.array([l["tau"] for l in log])
check("actuator_torque_bound", np.abs(taus).max() <= 0.17 * 1.0001, max_abs_tau=float(np.abs(taus).max()))
# stall: lower servo must lift mid+arm against gravity; compute static demand at worst pose
mm_ = mujoco.MjModel.from_xml_path(RL); dd = mujoco.MjData(mm_)
worst_tau = 0
for ql, qu in itertools.product(np.linspace(-C.CMD_LIMIT, C.CMD_LIMIT, 37), repeat=2):
    dd.qpos[:] = 0; dd.qpos[3] = 1; dd.qpos[7], dd.qpos[8] = ql, qu; dd.qvel[:] = 0
    mujoco.mj_forward(mm_, dd)
    worst_tau = max(worst_tau, abs(dd.qfrc_bias[6]))
check("lower_servo_gravity_margin_upright", worst_tau < 0.12, worst_gravity_torque_Nm=worst_tau,
      peak_torque_range=[0.12, 0.19], note="static gravity load on the lower servo, robot upright, any arm pose")
# torque limit is real: an impossible load must stall. Clamp chassis, put arm horizontal with +200 g tip load.
def tip_load_test(load):
    e = StandupEnv(CpuBackend(RL, 1), C.Ranges(**{**C.NOMINAL.__dict__, "init": "upright"}), MJ, seed=0, episode_s=1e3)
    mt = e.b.models[0]
    mt.body_mass[1] = 100.0; mt.body_inertia[1] = [10, 10, 10]  # clamp the chassis (very heavy base)
    mt.body_ipos[3] = (mt.body_ipos[3] * mt.body_mass[3] + np.array([0, -0.003, 0.092]) * load) / (mt.body_mass[3] + load)
    mt.body_inertia[3] += load * 0.092 ** 2 * np.array([1, 1, 0])
    mt.body_mass[3] += load
    demand = 9.81 * mt.body_mass[3] * np.linalg.norm(mt.body_ipos[3][[0, 2]])
    for _ in range(50):
        e.step(torch.tensor([[0.0, 1.0]]))
    return math.degrees(e.b.datas[0].qpos[8]), demand


# The arm is an inverted pendulum about the upper hinge: past vertical, gravity pulls it AWAY from 0.
# Commanded 90 deg (horizontal): the servo must hold a load below peak torque and lose a load above it.
q_lo, dem_lo = tip_load_test(0.10)
q_hi, dem_hi = tip_load_test(0.20)
pred_lo = 90 + math.degrees(dem_lo / (0.17 * 7.2)) + 0.5  # P-servo steady-state droop + deadband
check("actuator_torque_limit_hold_vs_fail", abs(q_lo - pred_lo) < 1.5 and q_hi > 95, predicted_100g_deg=pred_lo,
      load_100g=dict(final_deg=q_lo, horizontal_demand_Nm=dem_lo), load_200g=dict(final_deg=q_hi, horizontal_demand_Nm=dem_hi),
      note="chassis clamped; command 90 deg for 1 s; peak 0.17 N m; 200 g case must fall to the hard stop (100 deg)")

# ---------------------------------------------------------------- 3 sensor orientation
mm3 = mujoco.MjModel.from_xml_path(RL); d3 = mujoco.MjData(mm3)
def imu(quat, angvel=(0, 0, 0)):
    mujoco.mj_resetData(mm3, d3); d3.qpos[2] = 0.3; d3.qpos[3:7] = quat; d3.qvel[3:6] = angvel
    mm3.opt.gravity[:] = [0, 0, -9.81]; mujoco.mj_forward(mm3, d3)
    return d3.sensor("acc").data.copy(), d3.sensor("gyro").data.copy()
env3 = StandupEnv(CpuBackend(RL, 1), C.Ranges(**{**C.NOMINAL.__dict__, "init": "upright", "acc_noise": (0, 0), "gyro_noise": (0, 0)}), MJ, seed=0, episode_s=1e3)
for _ in range(25):
    env3.step(torch.zeros(1, 2))
st = env3.b.state()
acc_rest = st["acc"][0].numpy()
_, g_spin = imu([1, 0, 0, 0], angvel=(0.0, 0.0, 1.0))
_, g_spx = imu([1, 0, 0, 0], angvel=(1.0, 0.0, 0.0))
check("imu_orientation", abs(acc_rest[2] - 9.81) < 0.15 and np.abs(acc_rest[:2]).max() < 0.15
      and abs(g_spin[2] - 1) < 1e-6 and abs(g_spx[0] - 1) < 1e-6,
      acc_upright_rest=acc_rest, gyro_spin_z=g_spin, gyro_spin_x=g_spx,
      note="IMU frame ASSUMED aligned with chassis frame (x long 72 mm side, z up through lid); upright rest reads +g on z")

# ---------------------------------------------------------------- 4 standing feasibility under DR (hold q=0 for 10 s)
for nm, rr in [("nominal", C.NOMINAL), ("robust_worst", C.Ranges(**{**C.ROBUST.__dict__, "push_force": (0, 0)}))]:
    rr = C.Ranges(**{**rr.__dict__, "init": "upright"})
    env = StandupEnv(CpuBackend(RL, 8), rr, MJ, seed=1, episode_s=1e3)
    stable = np.zeros(8)
    for _ in range(500):
        _, _, _, info = env.step(torch.zeros(8, 2))
        stable += info["stable"].numpy()
    check(f"hold_upright_10s_{nm}", (stable >= 490).all(), stable_steps_of_500=stable.tolist(),
          max_selfcol_steps=float(env.stats["selfcol_steps"].max()))

# ---------------------------------------------------------------- 5 numerical stability + reset (GPU, random actions, robust DR)
from standup.backend_gpu import GpuBackend
N = 1024
env = StandupEnv(GpuBackend(TR, N), C.ROBUST, MJ, seed=2, episode_s=4.0)
z0 = env.b.lowest_z()
pen0 = float(z0.min())
t0 = time.time(); bad = 0; maxv = 0.0; n_final = 0; sc = 0
for k in range(1000):
    a = torch.rand(N, 2, device="cuda") * 2 - 1
    _, r, done, info = env.step(a)
    bad += int(info["bad"].sum()); maxv = max(maxv, float(env.b.qvel.abs().max()))
    if "final" in info:
        n_final += len(info["final"]["idx"])
torch.cuda.synchronize()
check("gpu_random_action_stability", bad == 0 and maxv < 200, steps=1000 * N, nonfinite_or_blowup=bad,
      max_abs_qvel=maxv, episodes_reset=n_final, min_clearance_after_reset_mm=pen0 * 1e3, wall_s=time.time() - t0)
check("reset_clearance", pen0 > 0.0 and pen0 < 0.02, min_lowest_point_mm=pen0 * 1e3)

# passive energy check: servos off (zero torque), drop from random pose, mechanical energy must not grow
mm4 = mujoco.MjModel.from_xml_path(RL); d4 = mujoco.MjData(mm4)
rng = np.random.default_rng(0); growth = []
for trial in range(10):
    mujoco.mj_resetData(mm4, d4)
    q = rng.normal(size=4); d4.qpos[3:7] = q / np.linalg.norm(q); d4.qpos[2] = 0.25; d4.qpos[7:9] = rng.uniform(-1.4, 1.4, 2)
    mm4.opt.enableflags |= mujoco.mjtEnableBit.mjENBL_ENERGY
    mujoco.mj_forward(mm4, d4); e0 = d4.energy.sum(); emax = e0
    for _ in range(1500):
        mujoco.mj_step(mm4, d4); emax = max(emax, d4.energy.sum())
    growth.append(emax - e0)
check("passive_energy_non_increasing", max(growth) < 1e-4, max_energy_growth_J=max(growth))

# ---------------------------------------------------------------- 6 CPU vs GPU (same train model, same params/state/commands)
n = 16
gb = GpuBackend(TR, n)
genv = StandupEnv(gb, C.Ranges(**{**C.ROBUST.__dict__, "push_force": (0, 0)}), MJ, seed=3, episode_s=1e3)
cb = CpuBackend(TR, n)
for i in range(n):  # copy per-world physics params and state
    mm_ = cb.models[i]
    mm_.body_mass[:] = gb.mf["body_mass"][i].cpu().numpy(); mm_.body_ipos[:] = gb.mf["body_ipos"][i].cpu().numpy()
    mm_.body_inertia[:] = gb.mf["body_inertia"][i].cpu().numpy(); mm_.body_iquat[:] = gb.mf["body_iquat"][i].cpu().numpy()
    mm_.body_subtreemass[:] = gb.mf["body_subtreemass"][i].cpu().numpy()
    mm_.dof_damping[:] = gb.mf["dof_damping"][i].cpu().numpy(); mm_.dof_armature[:] = gb.mf["dof_armature"][i].cpu().numpy()
    mm_.dof_frictionloss[:] = gb.mf["dof_frictionloss"][i].cpu().numpy(); mm_.geom_friction[:] = gb.mf["geom_friction"][i].cpu().numpy()
    cb.datas[i].qpos[:] = gb.qpos[i].cpu().numpy(); cb.datas[i].qvel[:] = 0
    mujoco.mj_forward(mm_, cb.datas[i])
rng = np.random.default_rng(5)
errs_q, errs_root, errs_tilt = [], [], []
cmd = genv.cmd_buf.clone()
for k in range(100):  # 2 s, smooth random commands
    if k % 10 == 0:
        tgt = torch.tensor(rng.uniform(-1, 1, (n, 2)), dtype=torch.float32, device="cuda") * C.CMD_LIMIT
    cmd = torch.cat([tgt[:, None], cmd[:, :2]], 1)
    gb.control_step(cmd, genv.lat, genv.servo, torch.zeros(n, 6, device="cuda"))
    cb.control_step(cmd.cpu(), genv.lat.cpu(), genv.servo.cpu(), torch.zeros(n, 6))
    gs, cs_ = gb.state(), cb.state()
    errs_q.append((gs["qpos"][:, 7:9].cpu() - cs_["qpos"][:, 7:9]).abs().max(1).values.numpy())
    errs_root.append((gs["qpos"][:, 0:3].cpu() - cs_["qpos"][:, 0:3]).norm(dim=1).numpy())
    Rg, Rc = quat_to_mat(gs["qpos"][:, 3:7].cpu()), quat_to_mat(cs_["qpos"][:, 3:7])
    errs_tilt.append(torch.acos(((Rg * Rc).sum((1, 2)) - 1).clamp(-2, 2) / 2).numpy())
eq, er, et = np.array(errs_q), np.array(errs_root), np.array(errs_tilt)
check("cpu_vs_gpu_trajectory", np.median(eq[9]) < math.radians(1.0) and np.median(er[24]) < 0.005,
      joint_err_deg_median_at=[float(np.degrees(np.median(eq[i]))) for i in (0, 9, 24, 49, 99)],
      root_err_mm_median_at=[float(np.median(er[i]) * 1e3) for i in (0, 9, 24, 49, 99)],
      orient_err_deg_median_at=[float(np.degrees(np.median(et[i]))) for i in (0, 9, 24, 49, 99)],
      at_steps=[1, 10, 25, 50, 100],
      note="contact-rich chaotic dynamics: divergence growth over seconds is expected; short-horizon agreement checked")

rep["ALL_PASS"] = bool(ok_all)
json.dump(rep, open(f"{ROOT}/docs/validation_report.json", "w"), indent=1, default=float)
print("ALL_PASS" if ok_all else "SOME_FAILED")
