"""Constants, nominal parameters, domain-randomization ranges and held-out evaluation sets.

Tags: MEASURED (owner), DATASHEET, CAD, ASSUMED (provisional, needs hardware calibration).
"""
import math
from dataclasses import dataclass, field

PHYS_DT = 0.002          # 500 Hz physics (owner spec)
DECIM = 10
CTRL_DT = PHYS_DT * DECIM  # 50 Hz policy (owner spec)
CMD_LIMIT = math.radians(90.0)  # ASSUMED: 180 deg servo span centred on the CAD pose
HARD_LIMIT = math.radians(100.0)
G = 9.81
HIST = 3                 # actor observation frames (current + 2 previous)
FRAME = 8                # acc(3) gyro(3) prev_cmd(2)
OBS_DIM = HIST * FRAME
ACT_DIM = 2
ACC_RANGE = 4 * G        # ASSUMED MPU6050 configured +-4 g
GYRO_RANGE = math.radians(1000)  # ASSUMED MPU6050 configured +-1000 deg/s
ACC_SCALE, GYRO_SCALE = 1.0 / G, 1.0 / 8.0

# --- episode / task -----------------------------------------------------------
TRAIN_EPISODE_S = 15.0
EVAL_EPISODE_S = 20.0
DWELL_S = 10.0
UPRIGHT_TILT = math.radians(15.0)
STABLE_W = 0.5           # rad/s chassis angular speed
STABLE_V = 0.05          # m/s chassis linear speed


@dataclass
class Ranges:
    """Uniform ranges (lo, hi). Nominal = (x, x)."""
    peak_torque: tuple = (0.17, 0.17)               # N m at 5 V, ASSUMED provisional
    no_load_speed_deg: tuple = (550.0, 550.0)       # deg/s, ASSUMED estimate
    latency_ms: tuple = (20.0, 20.0)                # command latency, ASSUMED nominal
    kp_duty: tuple = (7.2, 7.2)                     # 1/rad: full duty at ~8 deg error, ASSUMED
    deadband_deg: tuple = (0.5, 0.5)                # servo deadband + backlash proxy, ASSUMED
    armature: tuple = (3e-5, 3e-5)                  # kg m^2, ASSUMED
    frictionloss: tuple = (0.004, 0.004)            # N m, ASSUMED
    floor_friction: tuple = (0.6, 0.6)
    acc_noise: tuple = (0.03, 0.03)                 # m/s^2 rms per sample
    gyro_noise: tuple = (0.02, 0.02)                # rad/s rms per sample
    acc_bias: tuple = (0.0, 0.0)                    # m/s^2 per-axis max |bias|
    gyro_bias: tuple = (0.0, 0.0)                   # rad/s per-axis max |bias|
    imu_tilt_deg: tuple = (0.0, 0.0)                # IMU mounting misalignment
    obs_delay_steps: tuple = (0, 0)                 # integer control steps
    push_force: tuple = (0.0, 0.0)                  # N, random horizontal pushes on chassis
    push_prob: float = 0.0                          # per control step
    mass_scale: dict = field(default_factory=dict)  # component -> (lo, hi) scale
    total_mass_g: tuple = (0.0, 1e9)                # rejection bounds
    init: str = "random"                            # initial orientation mode
    # --- sim-to-real extensions (2026-12-05 study); defaults reproduce the original training env
    travel_deg: tuple = (90.0, 90.0)                # per joint side, firmware-clamped command travel
    max_rate: tuple = (0.0, 0.0)                    # rad/s firmware command slew limit (0 = none)
    fw_obs: bool = False                            # prev-command obs = processed target (firmware semantics)
    arm_hold_prob: float = 0.0                      # P(initial target = hold pose 0 instead of resting angle)
    settle_prob: float = 0.0                        # P(start in resting contact, 0.5 mm) instead of 2-17 mm drop
    backlash_deg: tuple = (0.0, 0.0)                # total transmission play (lumped, motor-side state)
    extra_damp: tuple = (0.0, 0.0)                  # N m s/rad gearbox viscous loss, not compensated by the servo
    cable_n: tuple = (0.0, 0.0)                     # N, USB/power cable force at the cable exit
    cable_prob: float = 0.0                         # P(cable attached) per episode


NOMINAL = Ranges()

# Component scale ranges. Provisional 12 g (PCB/wires/fasteners) gets the widest range.
_MASS_DR = {
    "body_r3 print": (0.95, 1.05), "lid_r3 print": (0.85, 1.15),
    "lower servo case": (0.92, 1.08), "lower servo flange": (0.92, 1.08),
    "USB+MPU6050+ESP32": (0.85, 1.15), "PCB": (0.5, 1.5), "wires+fasteners": (0.3, 2.0),
    "mid_link_r3d print": (0.9, 1.1), "upper servo case": (0.92, 1.08), "upper servo flange": (0.92, 1.08),
    "lower servo horn": (0.5, 2.0), "arm_r3 print": (0.85, 1.15), "upper servo horn": (0.5, 2.0),
}

ROBUST = Ranges(
    peak_torque=(0.12, 0.19), no_load_speed_deg=(400.0, 600.0), latency_ms=(10.0, 40.0),
    kp_duty=(4.0, 12.0), deadband_deg=(0.0, 1.5), armature=(1.5e-5, 8e-5), frictionloss=(0.001, 0.01),
    floor_friction=(0.3, 1.0), acc_noise=(0.01, 0.08), gyro_noise=(0.005, 0.05),
    acc_bias=(0.0, 0.3), gyro_bias=(0.0, 0.05), imu_tilt_deg=(0.0, 3.0), obs_delay_steps=(0, 1),
    push_force=(0.0, 0.25), push_prob=0.004, mass_scale=_MASS_DR, total_mass_g=(90.0, 115.0),
)

# Fine-tune ranges after the mechanical study (docs/MECH_STUDY.md): firmware action path, reduced/asymmetric
# travel, backlash, gear friction/viscous loss, cable force, resting-contact starts. Pushes kept.
CABLE_POINT = (-0.030, 0.0, 0.012)  # ASSUMED cable exit in the chassis frame (m)
ROBUST2 = Ranges(**{**ROBUST.__dict__, "frictionloss": (0.001, 0.04), "travel_deg": (65.0, 90.0),
                    "max_rate": (10.0, 20.0), "fw_obs": True, "arm_hold_prob": 0.5, "settle_prob": 0.5,
                    "backlash_deg": (0.0, 3.0), "extra_damp": (0.0, 0.02), "cable_n": (0.0, 0.25), "cable_prob": 0.5})

# Held-out: unseen seeds, range edges and modest extrapolation, harder initial states.
HELDOUT = {
    "nominal": NOMINAL,
    "robust_in_dist": ROBUST,
    "robust_no_push": Ranges(**{**ROBUST.__dict__, "push_force": (0.0, 0.0), "push_prob": 0.0}),
    "weak_slow_servo": Ranges(**{**ROBUST.__dict__, "peak_torque": (0.12, 0.13),
                                 "no_load_speed_deg": (400.0, 430.0), "latency_ms": (35.0, 40.0)}),
    "heavy": Ranges(**{**ROBUST.__dict__, "total_mass_g": (108.0, 115.0),
                       "mass_scale": {**_MASS_DR, "wires+fasteners": (1.5, 2.0), "PCB": (1.2, 1.5)}}),
    "low_friction": Ranges(**{**ROBUST.__dict__, "floor_friction": (0.3, 0.35)}),
    "high_friction": Ranges(**{**ROBUST.__dict__, "floor_friction": (0.95, 1.0)}),
    "upside_down": Ranges(**{**ROBUST.__dict__, "init": "upside_down"}),
    "on_side": Ranges(**{**ROBUST.__dict__, "init": "on_side"}),
    "extrap_torque_0p11": Ranges(**{**ROBUST.__dict__, "peak_torque": (0.11, 0.11)}),
}
