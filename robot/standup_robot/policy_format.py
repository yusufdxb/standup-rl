"""SPOL v1 policy file: writer, reader and numpy reference inference.

Byte layout (little endian) is specified in docs/POLICY_FORMAT.md and parsed
by firmware/lib/core/src/policy.cpp.
"""
from __future__ import annotations

import hashlib
import struct
import time
import zlib
from dataclasses import dataclass, field

import numpy as np

from . import contract

ACTS = {"none": 0, "relu": 1, "tanh": 2, "elu": 3}
ACT_NAMES = {v: k for k, v in ACTS.items()}
HEADER = struct.Struct("<4sHHIHHHBBHHII24sII")
assert HEADER.size == 64
MAX_BYTES = 160 * 1024
MAX_WIDTH = 256
MAX_LAYERS = 8


FLAG_Q8 = 1
_F = np.float32
_TANH_LUT = np.tanh(np.arange(1025, dtype=np.float32) * _F(6.0 / 1024.0)).astype(np.float32)


def fast_tanh(x: np.ndarray) -> np.ndarray:
    """Mirror of firmware fast_tanh(): 1024-entry table on [0,6], linear interpolation."""
    x = np.asarray(x, np.float32)
    ax = np.abs(x)
    big = ~(ax < _F(6.0))
    t = (np.where(big, _F(0), ax) * _F(1024.0 / 6.0)).astype(np.float32)
    i = t.astype(np.int32)
    f = (t - i.astype(np.float32)).astype(np.float32)
    y = (_TANH_LUT[i] + (_TANH_LUT[i + 1] - _TANH_LUT[i]) * f).astype(np.float32)
    y = np.where(big, _TANH_LUT[1024], y).astype(np.float32)
    return np.where(np.isnan(x), x, np.where(x < 0, -y, y)).astype(np.float32)


def quantize_rows(w: np.ndarray):
    """int8 weights with a per-output-row float32 scale (symmetric)."""
    w = np.asarray(w, np.float32)
    amax = np.abs(w).max(axis=1)
    scale = np.where(amax > 0, amax / _F(127.0), _F(1.0)).astype(np.float32)
    q = np.clip(np.rint(w / scale[:, None]), -127, 127).astype(np.int8)
    return q, scale


def q8_layer(x, wq, scale, b, act):
    x = np.asarray(x, np.float32)
    amax = np.abs(x).max() if x.size else _F(0)
    s_in = (amax / _F(32767.0)) if amax > 0 else _F(1.0)
    inv = (_F(32767.0) / amax) if amax > 0 else _F(0.0)
    xq = np.clip(np.rint((x * _F(inv)).astype(np.float32)), -32767, 32767).astype(np.int64)
    acc = (wq.astype(np.int64) @ xq).astype(np.int32)
    y = (acc.astype(np.float32) * (scale * _F(s_in)).astype(np.float32)).astype(np.float32) + b
    return _act(y.astype(np.float32), act)


def _act(x: np.ndarray, kind: int) -> np.ndarray:
    if kind == 1:
        return np.maximum(x, np.float32(0))
    if kind == 2:
        return fast_tanh(x)
    if kind == 3:
        return np.where(x > 0, x, np.expm1(x)).astype(np.float32)
    return x


@dataclass
class MlpPolicy:
    weights: list            # [out, in] float32 arrays
    biases: list             # [out] float32 arrays
    obs_mean: np.ndarray
    obs_std: np.ndarray
    act_scale: np.ndarray    # rad per unit action
    act_offset: np.ndarray   # rad
    hidden_act: str = "tanh"
    output_act: str = "none"
    obs_clip: float = contract.OBS_CLIP
    control_hz: int = contract.CONTROL_HZ
    policy_version: int = 1
    name: str = "policy"
    quantized: bool = False   # Q8: int8 weights (per-row scale), int16 activations
    contract_id: int = contract.CONTRACT_ID
    created_unix: int = field(default_factory=lambda: int(time.time()))

    def __post_init__(self):
        f = lambda a: np.ascontiguousarray(a, dtype=np.float32)
        self.weights = [f(w) for w in self.weights]
        self.biases = [f(b).reshape(-1) for b in self.biases]
        self.obs_mean, self.obs_std = f(self.obs_mean).reshape(-1), f(self.obs_std).reshape(-1)
        self.act_scale, self.act_offset = f(self.act_scale).reshape(-1), f(self.act_offset).reshape(-1)

    @property
    def dims(self):
        return [self.weights[0].shape[1]] + [w.shape[0] for w in self.weights]

    def infer(self, obs) -> np.ndarray:
        """Reference inference (float64 accumulation, float32 activations). The firmware accumulates
        sequentially in float32; agreement is checked to 1e-5 by tests and the on-device self-test (1e-4)."""
        x = (np.asarray(obs, np.float32) - self.obs_mean) * (np.float32(1) / self.obs_std)
        x = np.clip(x, -np.float32(self.obs_clip), np.float32(self.obs_clip)).astype(np.float32)
        n = len(self.weights)
        if self.quantized:
            for i, (w, b) in enumerate(zip(self.weights, self.biases)):
                q, sc = quantize_rows(w)
                x = q8_layer(x, q, sc, b, ACTS[self.output_act] if i == n - 1 else ACTS[self.hidden_act])
            return np.clip(x, -1, 1).astype(np.float32)
        for i, (w, b) in enumerate(zip(self.weights, self.biases)):
            x = (w.astype(np.float64) @ x.astype(np.float64) + b).astype(np.float32)
            x = _act(x, ACTS[self.output_act] if i == n - 1 else ACTS[self.hidden_act]).astype(np.float32)
        return np.clip(x, -1, 1).astype(np.float32)

    def validate(self):
        d = self.dims
        if len(self.weights) != len(self.biases) or not 1 <= len(self.weights) <= MAX_LAYERS:
            raise ValueError("bad layer count")
        for i, (w, b) in enumerate(zip(self.weights, self.biases)):
            if w.shape != (d[i + 1], d[i]) or b.shape != (d[i + 1],):
                raise ValueError(f"layer {i} shape mismatch")
        if any(not 1 <= x <= MAX_WIDTH for x in d):
            raise ValueError("layer width out of range")
        if d[0] != contract.OBS_DIM or d[-1] != contract.ACT_DIM:
            raise ValueError(f"dims {d} do not match contract obs={contract.OBS_DIM} act={contract.ACT_DIM}")
        if self.obs_mean.shape != (d[0],) or self.obs_std.shape != (d[0],) or np.any(self.obs_std <= 0):
            raise ValueError("bad obs normalization")
        if self.act_scale.shape != (d[-1],) or self.act_offset.shape != (d[-1],):
            raise ValueError("bad action scale/offset")
        for a in [*self.weights, *self.biases, self.obs_mean, self.obs_std, self.act_scale, self.act_offset]:
            if not np.all(np.isfinite(a)):
                raise ValueError("non-finite parameter")
        if not 10 <= self.control_hz <= 200:
            raise ValueError("control_hz out of range")

    def to_bytes(self, test_obs: np.ndarray | None = None, n_test: int = 16, seed: int = 0) -> bytes:
        self.validate()
        d = self.dims
        if test_obs is None:
            rng = np.random.default_rng(seed)
            test_obs = (self.obs_mean + self.obs_std * rng.standard_normal((n_test, d[0]))).astype(np.float32)
        test_obs = np.asarray(test_obs, np.float32).reshape(-1, d[0])
        if len(test_obs) > 64:
            raise ValueError("at most 64 test vectors")
        dims_b = struct.pack(f"<{len(d)}H", *d)
        dims_b += b"\0" * ((-len(dims_b)) % 4)
        body = [dims_b, self.obs_mean.tobytes(), self.obs_std.tobytes(), struct.pack("<f", self.obs_clip),
                self.act_scale.tobytes(), self.act_offset.tobytes()]
        for w, b in zip(self.weights, self.biases):
            if self.quantized:
                q, sc = quantize_rows(w)
                qb = q.tobytes()
                body += [qb + b"\0" * ((-len(qb)) % 4), sc.tobytes(), b.tobytes()]
            else:
                body += [w.tobytes(), b.tobytes()]
        for o in test_obs:
            body += [o.tobytes(), self.infer(o).tobytes()]
        payload = b"".join(body)
        total = HEADER.size + len(payload) + 4
        if total > MAX_BYTES:
            raise ValueError(f"policy is {total} bytes, firmware limit is {MAX_BYTES}")
        hdr = HEADER.pack(b"SPOL", 1, 64, self.contract_id, d[0], d[-1], len(self.weights),
                          ACTS[self.hidden_act], ACTS[self.output_act], self.control_hz, len(test_obs),
                          self.policy_version, self.created_unix, self.name.encode()[:23], total,
                          FLAG_Q8 if self.quantized else 0)
        blob = hdr + payload
        return blob + struct.pack("<I", zlib.crc32(blob) & 0xFFFFFFFF)


def sha256(blob: bytes) -> str:
    return hashlib.sha256(blob).hexdigest()


def read(blob: bytes) -> tuple[MlpPolicy, np.ndarray, np.ndarray]:
    """Parse and verify an SPOL file. Returns (policy, test_obs, test_out)."""
    if len(blob) < 68:
        raise ValueError("file too short")
    (magic, ver, hsz, cid, od, ad, nl, ha, oa, hz, nt, pver, created, name, total, flags) = HEADER.unpack_from(blob)
    if magic != b"SPOL" or ver != 1 or hsz != 64 or total != len(blob):
        raise ValueError("bad header")
    if struct.unpack_from("<I", blob, len(blob) - 4)[0] != zlib.crc32(blob[:-4]) & 0xFFFFFFFF:
        raise ValueError("CRC mismatch")
    off = 64
    dims = list(struct.unpack_from(f"<{nl + 1}H", blob, off))
    off += (2 * (nl + 1) + 3) & ~3

    def take(n):
        nonlocal off
        a = np.frombuffer(blob, np.float32, n, off).copy()
        off += 4 * n
        return a

    mean, std = take(od), take(od)
    clip = float(take(1)[0])
    scale, offset = take(ad), take(ad)
    ws, bs = [], []
    for i in range(nl):
        if flags & FLAG_Q8:
            n = dims[i] * dims[i + 1]
            q = np.frombuffer(blob, np.int8, n, off).reshape(dims[i + 1], dims[i])
            off += (n + 3) & ~3
            sc = take(dims[i + 1])
            ws.append((q.astype(np.float32) * sc[:, None]).astype(np.float32))  # dequantized (re-quantizes exactly)
        else:
            ws.append(take(dims[i] * dims[i + 1]).reshape(dims[i + 1], dims[i]))
        bs.append(take(dims[i + 1]))
    t = take(nt * (od + ad)).reshape(nt, od + ad)
    p = MlpPolicy(ws, bs, mean, std, scale, offset, ACT_NAMES[ha], ACT_NAMES[oa], clip, hz, pver,
                  name.rstrip(b"\0").decode(), bool(flags & FLAG_Q8), cid, created)
    return p, t[:, :od], t[:, od:]


def random_policy(hidden=(64, 64), seed=0, **kw) -> MlpPolicy:
    """Deterministic random policy for tests and benchmarks (never for hardware)."""
    rng = np.random.default_rng(seed)
    dims = [contract.OBS_DIM, *hidden, contract.ACT_DIM]
    ws = [rng.standard_normal((dims[i + 1], dims[i])) / np.sqrt(dims[i]) for i in range(len(dims) - 1)]
    bs = [0.1 * rng.standard_normal(dims[i + 1]) for i in range(len(dims) - 1)]
    kw.setdefault("name", f"random-{'x'.join(map(str, hidden))}")
    return MlpPolicy(ws, bs, np.zeros(dims[0]), np.ones(dims[0]), np.full(2, contract.CMD_LIMIT), np.zeros(2), **kw)
