"""Actor (deployable, 24->64->64->2 tanh) and privileged critic."""
import torch
import torch.nn as nn
from .config import OBS_DIM, ACT_DIM
from .env import PRIV_DIM
C_OBS, C_ACT = OBS_DIM, ACT_DIM


class RunningNorm(nn.Module):
    def __init__(self, n):
        super().__init__()
        self.register_buffer("mean", torch.zeros(n)); self.register_buffer("var", torch.ones(n))
        self.register_buffer("count", torch.tensor(1e-4))

    @torch.no_grad()
    def update(self, x):
        bm, bv, bc = x.mean(0), x.var(0, unbiased=False), x.shape[0]
        d = bm - self.mean; tot = self.count + bc
        self.mean += d * bc / tot
        self.var = (self.var * self.count + bv * bc + d * d * self.count * bc / tot) / tot
        self.count = tot

    def forward(self, x):
        return ((x - self.mean) / torch.sqrt(self.var + 1e-6)).clamp(-8, 8)


class Actor(nn.Module):
    def __init__(self):
        super().__init__()
        self.norm = RunningNorm(OBS_DIM)
        self.net = nn.Sequential(nn.Linear(OBS_DIM, 64), nn.Tanh(), nn.Linear(64, 64), nn.Tanh(), nn.Linear(64, ACT_DIM))
        self.log_std = nn.Parameter(torch.full((ACT_DIM,), -0.7))
        nn.init.orthogonal_(self.net[-1].weight, 0.01); nn.init.zeros_(self.net[-1].bias)

    def forward(self, o):
        return self.net(self.norm(o))


class Critic(nn.Module):
    def __init__(self):
        super().__init__()
        self.norm = RunningNorm(PRIV_DIM)
        self.net = nn.Sequential(nn.Linear(PRIV_DIM, 256), nn.ELU(), nn.Linear(256, 256), nn.ELU(), nn.Linear(256, 1))

    def forward(self, o):
        return self.net(self.norm(o))[..., 0]
