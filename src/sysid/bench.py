"""Single-servo bench model with the simulator's servo law, for fitting and for synthetic validation data.

The horn carries a lever that is horizontal at neutral, so gravity gives a known torque m g l cos(q). Same law as
src/standup/backend_cpu.py: P-duty with deadband, linear torque-speed line, Coulomb friction, armature, latency.
b = peak_torque / no_load_speed is the TOTAL viscous slope: the simulator's `extra_damp` acts in the same way at the
horn and cannot be told apart from it, so it is part of the effective no-load speed here.
"""
from dataclasses import dataclass

import numpy as np

G = 9.81
#        name             unit     low    high   (plausible range; a parameter whose interval is wide against it is refused)
PARAMS = (("us_per_rad", "us", 560.0, 760.0), ("neutral_us", "us", 1300.0, 1700.0), ("kp_duty", "1/rad", 3.0, 20.0),
          ("deadband_deg", "deg", 0.0, 3.0), ("peak_torque", "N m", 0.08, 0.30), ("no_load_speed_deg", "deg/s", 300.0, 900.0),
          ("armature", "kg m^2", 5e-6, 1.5e-4), ("frictionloss", "N m", 0.0, 0.05), ("latency_ms", "ms", 0.0, 100.0))   # well beyond the simulator, which clamps latency at 40 ms
NAMES = [p[0] for p in PARAMS]
LO, HI = np.array([p[2] for p in PARAMS]), np.array([p[3] for p in PARAMS])
DT, SUB = 1e-3, 2      # logger period and integration steps per sample


@dataclass
class Segments:
    """S command segments of T samples at 1 kHz. cmd_us [S, T] is the pulse width of the frame active at each sample."""
    cmd_us: np.ndarray
    mass_kg: np.ndarray           # [S] added mass at lever_m
    lever_m: float = 0.10
    lever_inertia: float = 6e-6   # kg m^2, bare lever and magnet holder, weighed and measured
    lever_mgl: float = 0.0015     # N m, bare lever

    def __len__(self):
        return len(self.cmd_us)


def simulate(theta, seg):
    """theta [K, P] -> horn angle [K, S, T] in rad, starting at rest at the first command (deadband undecided: centred)."""
    th = np.atleast_2d(theta)[:, None, :]                       # [K, 1, P]
    upr, u0, kp, db, tp, w0, Jm, fc, lat = np.moveaxis(th, -1, 0)
    db, b = np.radians(db), tp / np.radians(w0)
    S, T = seg.cmd_us.shape
    J = Jm + seg.lever_inertia + seg.mass_kg * seg.lever_m ** 2
    mgl = seg.lever_mgl + seg.mass_kg * G * seg.lever_m
    q = (seg.cmd_us[None, :, 0] - u0) / upr - mgl * np.cos((seg.cmd_us[None, :, 0] - u0) / upr) / (kp * tp)
    w, out = np.zeros_like(q), np.empty((th.shape[0], S, T))
    dt, rows, cols = DT / SUB, np.arange(S)[None], T - 1
    for t in range(T):
        out[:, :, t] = q
        for s in range(SUB):
            x = np.clip(t + s / SUB - lat / (1e3 * DT), 0, cols)     # fractional delay: average of neighbouring samples
            i = x.astype(int); f = x - i
            us = seg.cmd_us[rows, i] * (1 - f) + seg.cmd_us[rows, np.minimum(i + 1, cols)] * f
            e = (us - u0) / upr - q
            e = np.sign(e) * np.maximum(np.abs(e) - db, 0)
            drive = tp * np.clip(kp * e, -1, 1)
            grav = mgl * np.cos(q)
            wi = (w + dt / J * (drive - grav)) / (1 + dt * b / J)     # implicit in the back-EMF term
            tau = np.clip(drive - b * wi, -tp, tp)
            wn = w + dt / J * (tau - grav)
            slip = dt / J * fc
            w = np.sign(wn) * np.maximum(np.abs(wn) - slip, 0)        # Coulomb friction, sticks at zero speed
            q = q + dt * w
    return out


def test_segments(rng, masses=(0.0, 0.025, 0.050), repeats=2, seconds=0.7):
    """Dynamic and static segments of the protocol: large steps, reversals, and small staircases, in random order."""
    T, rows = round(seconds / DT), []
    frame = round(0.020 / DT)                                          # a new pulse every 20 ms
    for m in masses:
        for _ in range(repeats):
            for amp in (120, 350, 700):
                for sgn in (-1, 1):
                    c = rng.uniform(1350, 1550)
                    u = np.full(T, c - sgn * amp / 2); u[3 * frame:] = c + sgn * amp / 2
                    rows.append((u, m))
            for sgn in (-1, 1):                                      # staircase of small steps, then reversal
                c, k = rng.uniform(1300, 1650), np.arange(T) // (2 * frame)
                n = k.max() // 2
                rows.append((c + sgn * 4.0 * np.where(k <= n, k, 2 * n - k), m))
    order = rng.permutation(len(rows))
    return Segments(np.array([rows[i][0] for i in order]), np.array([rows[i][1] for i in order]))


def measure(q, rng, noise_deg=0.05, bits=12, repeat_deg=0.0):
    """Encoder reading: per-segment repeatability error, white noise, quantization to 360 deg / 2^bits."""
    lsb = 2 * np.pi / 2 ** bits
    q = q + np.radians(repeat_deg) * rng.standard_normal((len(q), 1)) + np.radians(noise_deg) * rng.standard_normal(q.shape)
    return np.round(q / lsb) * lsb
