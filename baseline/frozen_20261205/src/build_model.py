"""Build the Standup C3 R3d RL model (MJCF) from the CAD meshes.

Usage: python build_model.py <model_dir> [--analysis]
  <model_dir> contains source_r3d/meshes and collision/ (from decompose.py).
  Writes <model_dir>/standup_c3_r3d_rl.xml (or standup_c3_r3d_analysis.xml) and mass_properties.json.

Frames: identical to the source CAD model (README of source_r3d). Mesh units are metres.
Every number below is tagged MEASURED (given by owner), DATASHEET, CAD (from geometry) or ASSUMED.
"""
import sys, os, json, glob
import numpy as np, trimesh

MD = sys.argv[1]
MODE = "analysis" if "--analysis" in sys.argv else ("train" if "--train" in sys.argv else "rl")
ANALYSIS = MODE == "analysis"
SRC = f"{MD}/source_r3d/meshes"
mm = 1e-3

# ---------------------------------------------------------------- servo constants
SERVO = dict(
    stall_torque_6v=0.196,          # DATASHEET (Miuzei MS60 / MG90S class), N m at 6 V
    peak_torque_5v=0.17,            # ASSUMED provisional peak at 5 V (owner-provided provisional)
    no_load_speed=np.deg2rad(550),  # ASSUMED estimate, rad/s at 5 V (owner-provided estimate)
    armature=3e-5,                  # ASSUMED reflected rotor+gear inertia, kg m^2 (mech time const ~1.7 ms)
    frictionloss=0.004,             # ASSUMED gear-train Coulomb friction, N m
    case_mass=0.0130, horn_mass=0.0004,  # DATASHEET-class 13.4 g total, split ASSUMED
    hard_limit=np.deg2rad(100),     # ASSUMED mechanical stop beyond the 180 deg command span
)
SERVO["backemf_damping"] = SERVO["peak_torque_5v"] / SERVO["no_load_speed"]


def mesh_inertia(path, mass):
    m = trimesh.load(path, force="mesh")
    if not m.is_watertight:
        m = max(m.split(only_watertight=False), key=lambda c: len(c.faces))
    scale = mass / m.mass  # trimesh default density 1
    return np.array(m.center_mass), np.array(m.moment_inertia) * scale, m.volume


def box(mass, center_mm, size_mm):
    c = np.array(center_mm) * mm
    a, b, h = np.array(size_mm) * mm
    I = mass / 12.0 * np.diag([b * b + h * h, a * a + h * h, a * a + b * b])
    return c, I


def combine(items):
    M = sum(i["mass"] for i in items)
    com = sum(i["mass"] * i["com"] for i in items) / M
    I = np.zeros((3, 3))
    for i in items:
        d = i["com"] - com
        I += i["I"] + i["mass"] * (d @ d * np.eye(3) - np.outer(d, d))
    return M, com, I


def comp(name, mass, kind, src, com, I, extra=None):
    r = dict(name=name, mass=mass, kind=kind, source=src, com=np.asarray(com), I=np.asarray(I))
    if extra:
        r.update(extra)
    return r


bodies = {}
# ------------------------------------------------------------------- chassis
c, I, v = mesh_inertia(f"{SRC}/body_r3.stl", 0.029)
ch = [comp("body_r3 print", 0.029, "MEASURED", "empty base 29 g", c, I, dict(solid_pla_g=v * 1240e3))]
c, I, v = mesh_inertia(f"{SRC}/lid_r3.stl", 0.026 - 0.0134)
ch.append(comp("lid_r3 print", 0.026 - 0.0134, "DERIVED", "lid+lower servo 26 g minus servo 13.4 g", c, I,
               dict(solid_pla_g=v * 1240e3)))
# lower servo case: main block + mounting flange, mass split by CAD volume (6.314 : 0.985)
for nm, cen, sz, fr in [("lower servo case", (1.1, 0, 48.5), (22.7, 12.2, 22.8), 6.314 / 7.299),
                        ("lower servo flange", (-4.8, 0, 48.5), (2.5, 12.2, 32.3), 0.985 / 7.299)]:
    c, I = box(SERVO["case_mass"] * fr, cen, sz)
    ch.append(comp(nm, SERVO["case_mass"] * fr, "DATASHEET/CAD", "13.0 g case, CAD hardware shell placement", c, I))
c, I = box(0.006, (0, 0, 11.5), (40, 25, 5))
ch.append(comp("USB+MPU6050+ESP32", 0.006, "MEASURED mass / ASSUMED placement", "on PCB top face", c, I))
c, I = box(0.006, (0, 0, 8.2), (60, 40, 1.6))
ch.append(comp("PCB", 0.006, "ASSUMED split of provisional 12 g", "CAD PCB shell", c, I))
c, I = box(0.006, (0, 0, 32), (60, 40, 45))
ch.append(comp("wires+fasteners", 0.006, "ASSUMED split of provisional 12 g", "uniform over chassis interior", c, I))
bodies["chassis"] = ch
# ------------------------------------------------------------------- middle link
c, I, v = mesh_inertia(f"{SRC}/mid_link_r3d.stl", 0.0047)
ml = [comp("mid_link_r3d print", 0.0047, "MEASURED (approx)", "R3d link ~4.7 g", c, I, dict(solid_pla_g=v * 1240e3))]
for nm, cen, sz, fr in [("upper servo case", (17.4, 2.9, 39.4), (12.2, 22.7, 22.8), 6.314 / 7.299),
                        ("upper servo flange", (17.4, -3.0, 39.4), (12.2, 2.5, 32.3), 0.985 / 7.299)]:
    c, I = box(SERVO["case_mass"] * fr, cen, sz)
    ml.append(comp(nm, SERVO["case_mass"] * fr, "DATASHEET/CAD",
                   "CAD: upper servo case is bolted to the middle link (mid_link_hardware shell)", c, I))
c, I = box(SERVO["horn_mass"], (2.5, 0, 0), (5, 7.2, 7.2))
ml.append(comp("lower servo horn", SERVO["horn_mass"], "ASSUMED", "horn rides on middle link", c, I))
bodies["mid_link"] = ml
# ------------------------------------------------------------------- arm
c, I, v = mesh_inertia(f"{SRC}/arm_r3.stl", 0.023 - 0.0134)
ar = [comp("arm_r3 print", 0.023 - 0.0134, "DERIVED", "arm+upper servo 23 g minus servo 13.4 g", c, I,
           dict(solid_pla_g=v * 1240e3))]
c, I = box(SERVO["horn_mass"], (0, 2.5, 0), (7.2, 5, 7.2))
ar.append(comp("upper servo horn", SERVO["horn_mass"], "ASSUMED", "horn rides on arm", c, I))
bodies["arm"] = ar

props = {}
for b, items in bodies.items():
    M, com, I = combine(items)
    ev = np.linalg.eigvalsh(I)
    assert ev.min() > 0 and ev[0] + ev[1] >= ev[2] * (1 - 1e-9), (b, ev)
    props[b] = dict(mass=M, com=com, I=I,
                    components=[dict(name=i["name"], mass_g=round(i["mass"] * 1e3, 3), kind=i["kind"],
                                     source=i["source"], com_mm=(i["com"] / mm).round(2).tolist(),
                                     com_m=i["com"].tolist(), I_kgm2=i["I"].tolist(), mass_kg=i["mass"],
                                     **({"solid_pla_g": round(i["solid_pla_g"], 2)} if "solid_pla_g" in i else {}))
                                for i in items])
total = sum(p["mass"] for p in props.values())


def inertial(p):
    I = p["I"]
    return (f'<inertial pos="{p["com"][0]:.6g} {p["com"][1]:.6g} {p["com"][2]:.6g}" mass="{p["mass"]:.6g}" '
            f'fullinertia="{I[0,0]:.6g} {I[1,1]:.6g} {I[2,2]:.6g} {I[0,1]:.6g} {I[0,2]:.6g} {I[1,2]:.6g}"/>')


# ------------------------------------------------------------------- collision geometry
asset_lines, geom = [], {"chassis": [], "mid_link": [], "arm": []}
owner = {"body_r3": "chassis", "lid_r3": "chassis", "mid_link_r3d": "mid_link", "arm_r3": "arm"}
if MODE == "train":
    # One convex hull per rigid part (body+lid share one hull). Exported once to collision_train/.
    os.makedirs(f"{MD}/collision_train", exist_ok=True)
    groups = {"chassis_hull": ["body_r3", "lid_r3"], "mid_link_hull": ["mid_link_r3d"], "arm_hull": ["arm_r3"]}
    gowner = {"chassis_hull": "chassis", "mid_link_hull": "mid_link", "arm_hull": "arm"}
    for g, parts in groups.items():
        v = np.vstack([trimesh.load(f"{SRC}/{p}.stl", force="mesh").vertices for p in parts])
        trimesh.Trimesh(v).convex_hull.export(f"{MD}/collision_train/{g}.stl")
        asset_lines.append(f'<mesh name="{g}" file="../collision_train/{g}.stl"/>')
        geom[gowner[g]].append(f'<geom class="col" name="{g}" mesh="{g}"/>')
else:
    hulls = {p: sorted(glob.glob(f"{MD}/collision/{p}_*.stl")) for p in owner}
    for p, files in hulls.items():
        for f in files:
            n = os.path.splitext(os.path.basename(f))[0]
            asset_lines.append(f'<mesh name="{n}" file="../collision/{os.path.basename(f)}"/>')
            geom[owner[p]].append(f'<geom class="col" name="{n}" mesh="{n}"/>')
    geom["chassis"].append('<geom class="col" name="lower_servo_box" type="box" pos="0.0011 0 0.0485" size="0.01135 0.0061 0.0114"/>')
# Upper servo case is exposed on the middle link and must collide in every variant.
geom["mid_link"].append('<geom class="col" name="upper_servo_box" type="box" pos="0.0174 0.0029 0.0394" size="0.0061 0.01135 0.0114"/>')
geom["mid_link"].append('<geom class="col" name="upper_servo_flange" type="box" pos="0.0174 -0.003 0.0394" size="0.0061 0.00125 0.01615"/>')

src_meshes = ["body_r3", "lid_r3", "chassis_hardware", "mid_link_r3d", "mid_link_hardware", "arm_r3", "arm_hardware"]
vis_assets = "\n    ".join(f'<mesh name="{n}" file="../source_r3d/meshes/{n}.stl"/>' for n in src_meshes)
col_assets = "\n    ".join(asset_lines)
S = SERVO
flag = '<flag filterparent="disable"/>' if MODE in ("analysis", "rl") else ""

xml = f"""<mujoco model="standup_c3_r3d_rl">
  <!-- Generated by src/build_model.py. Mass {total*1e3:.2f} g. See docs/ASSUMPTIONS.md. -->
  <compiler angle="radian" meshdir="." inertiafromgeom="false" autolimits="true"/>
  <option timestep="0.002" integrator="implicitfast">{flag}</option>
  <size memory="4M"/>
  <visual><global offwidth="1280" offheight="720"/><quality shadowsize="2048"/></visual>
  <default>
    <default class="vis"><geom type="mesh" contype="0" conaffinity="0" group="2" density="0"/></default>
    <default class="hw"><geom type="mesh" contype="0" conaffinity="0" group="2" density="0" rgba="0.34 0.39 0.45 1"/></default>
    <default class="col"><geom type="mesh" contype="2" conaffinity="3" group="3" density="0" condim="3"
        friction="0.3 0.005 0.0001" rgba="0.9 0.3 0.2 0.3" margin="0" solref="0.01 1"/></default>
    <default class="servo"><joint type="hinge" damping="{S['backemf_damping']:.6g}" armature="{S['armature']:.6g}"
        frictionloss="{S['frictionloss']:.6g}" range="{-S['hard_limit']:.6f} {S['hard_limit']:.6f}" solreflimit="0.005 1"/></default>
  </default>
  <asset>
    <texture name="grid" type="2d" builtin="checker" rgb1="0.25 0.27 0.30" rgb2="0.30 0.32 0.36" width="256" height="256"/>
    <material name="grid" texture="grid" texrepeat="8 8"/>
    {vis_assets}
    {col_assets}
  </asset>
  <worldbody>
    <light pos="0.2 -0.3 0.6" dir="-0.2 0.3 -0.6" castshadow="true"/>
    <camera name="side" mode="targetbody" target="chassis" pos="0.35 -0.45 0.25"/>
    <geom name="floor" type="plane" size="1 1 0.02" contype="1" conaffinity="2" condim="3" friction="0.6 0.005 0.0001" material="grid"/>
    <body name="chassis" pos="0 0 0.001">
      {inertial(props['chassis'])}
      <freejoint name="root"/>
      <site name="imu" pos="0 0 0.0115" size="0.003" rgba="1 0 0 1"/>
      <geom class="vis" mesh="body_r3" rgba="0.86 0.89 0.92 1"/>
      <geom class="vis" mesh="lid_r3" rgba="0.86 0.89 0.92 0.9"/>
      <geom class="hw" mesh="chassis_hardware"/>
      {chr(10).join('      ' + g for g in geom['chassis']).strip()}
      <body name="mid_link" pos="-0.0192 0 0.0541">
        {inertial(props['mid_link'])}
        <joint name="j_lower" class="servo" axis="1 0 0"/>
        <geom class="vis" mesh="mid_link_r3d" rgba="0.31 0.37 0.43 1"/>
        <geom class="hw" mesh="mid_link_hardware"/>
        {chr(10).join('        ' + g for g in geom['mid_link']).strip()}
        <body name="arm" pos="0.0174 -0.0174 0.045">
          {inertial(props['arm'])}
          <joint name="j_upper" class="servo" axis="0 1 0"/>
          <site name="arm_tip" pos="0 -0.003 0.092" size="0.003"/>
          <geom class="vis" mesh="arm_r3" rgba="0.95 0.55 0.15 1"/>
          <geom class="hw" mesh="arm_hardware"/>
          {chr(10).join('          ' + g for g in geom['arm']).strip()}
        </body>
      </body>
    </body>
  </worldbody>
  <actuator>
    <!-- Torque inputs. The servo law (P-duty, saturation, latency, deadband) is computed by the env each physics step;
         back-EMF (torque-speed slope) is the joint damping so the integrator treats it implicitly. -->
    <motor name="m_lower" joint="j_lower" ctrlrange="-1 1"/>
    <motor name="m_upper" joint="j_upper" ctrlrange="-1 1"/>
  </actuator>
  <sensor>
    <accelerometer name="acc" site="imu"/>
    <gyro name="gyro" site="imu"/>
    <framequat name="chassis_quat" objtype="body" objname="chassis"/>
  </sensor>
</mujoco>
"""
name = f"standup_c3_r3d_{MODE}.xml"
os.makedirs(f"{MD}/rl", exist_ok=True)
open(f"{MD}/rl/{name}", "w").write(xml)
out = dict(total_mass_g=round(total * 1e3, 3), servo={k: float(v) for k, v in SERVO.items()},
           bodies={b: dict(mass_g=round(p["mass"] * 1e3, 3), com_mm=(p["com"] / mm).round(3).tolist(),
                           inertia_kgm2=p["I"].tolist(), principal=np.linalg.eigvalsh(p["I"]).tolist(),
                           components=p["components"]) for b, p in props.items()})
json.dump(out, open(f"{MD}/rl/mass_properties.json", "w"), indent=1)
print(json.dumps({b: (v["mass_g"], v["com_mm"]) for b, v in out["bodies"].items()}), "total_g", out["total_mass_g"])
