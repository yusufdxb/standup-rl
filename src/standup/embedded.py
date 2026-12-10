"""Batched torch mirror of the firmware policy math (robot/standup_robot/policy_format.py MlpPolicy.infer),
used to evaluate in closed loop exactly what runs on the ESP32-C3: float32 with the 1024-entry tanh table
(mode "f32") or int8 per-row weights with per-vector int16 activations (mode "q8").
Normalisation: (obs - mean) / sqrt(var + NORM_EPS), clipped to +-OBS_CLIP, as exported by export.py."""
import numpy as np
import torch

NORM_EPS, OBS_CLIP = 1e-6, 8.0
_LUT = torch.tensor(np.tanh(np.arange(1025, dtype=np.float32) * np.float32(6.0 / 1024.0)).astype(np.float32))


def fast_tanh(x):
    lut = _LUT.to(x.device)
    ax = x.abs()
    big = ~(ax < 6.0)
    t = torch.where(big, torch.zeros_like(ax), ax) * (1024.0 / 6.0)
    i = t.to(torch.int64).clamp(max=1023)
    f = t - i.float()
    y = lut[i] + (lut[i + 1] - lut[i]) * f
    y = torch.where(big, lut[1024].expand_as(y), y)
    return torch.where(x < 0, -y, y)


class EmbeddedActor:
    def __init__(self, actor_sd, mode="q8", device="cpu"):
        sd = {k: v.detach().float().to(device) for k, v in actor_sd.items()}
        self.mode = mode
        self.mean = sd["norm.mean"]; self.std = torch.sqrt(sd["norm.var"] + NORM_EPS)
        keys = [k for k in sd if k.endswith(".weight") and sd[k].ndim == 2]
        self.W = [sd[k] for k in keys]; self.B = [sd[k[:-7] + ".bias"] for k in keys]
        if mode == "q8":
            self.Q, self.S = [], []
            for w in self.W:
                amax = w.abs().max(1).values
                s = torch.where(amax > 0, amax / 127.0, torch.ones_like(amax))
                self.Q.append(torch.clamp(torch.round(w / s[:, None]), -127, 127))
                self.S.append(s)

    def __call__(self, obs):
        x = ((obs - self.mean) * (1.0 / self.std)).clamp(-OBS_CLIP, OBS_CLIP)
        n = len(self.W)
        for i in range(n):
            if self.mode == "q8":
                amax = x.abs().max(1, keepdim=True).values
                s_in = torch.where(amax > 0, amax / 32767.0, torch.ones_like(amax))
                inv = torch.where(amax > 0, 32767.0 / amax, torch.zeros_like(amax))
                xq = torch.clamp(torch.round(x * inv), -32767, 32767).double()
                acc = (xq @ self.Q[i].double().T)          # exact integer accumulation
                y = acc.float() * (self.S[i][None, :] * s_in) + self.B[i]
            else:
                y = x @ self.W[i].T + self.B[i]
            x = y if i == n - 1 else fast_tanh(y)
        return x.clamp(-1, 1)
