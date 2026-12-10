"""Component-level mass/inertia randomization -> per-world MuJoCo body parameters."""
import json
import numpy as np

BODIES = ["chassis", "mid_link", "arm"]


class MassModel:
    def __init__(self, mass_json):
        d = json.load(open(mass_json))
        self.comps = {b: d["bodies"][b]["components"] for b in BODIES}
        self.names = [c["name"] for b in BODIES for c in self.comps[b]]

    def sample(self, n, ranges, rng):
        """Returns dict of arrays: mass (n,3), ipos (n,3,3), inertia diag (n,3,3), iquat (n,3,4), total (n,)."""
        lo_hi = ranges.mass_scale
        out = {k: [] for k in ("mass", "ipos", "inertia", "iquat")}
        scales = {nm: np.ones(n) for nm in self.names}
        todo = np.arange(n)
        for _ in range(200):  # rejection sampling on total mass
            for nm in self.names:
                lo, hi = lo_hi.get(nm, (1.0, 1.0))
                scales[nm][todo] = rng.uniform(lo, hi, len(todo))
            tot = sum(c["mass_kg"] * scales[c["name"]] for b in BODIES for c in self.comps[b]) * 1e3
            todo = np.where((tot < ranges.total_mass_g[0]) | (tot > ranges.total_mass_g[1]))[0]
            if len(todo) == 0:
                break
        if len(todo):
            raise RuntimeError("mass rejection sampling failed")
        for b in BODIES:
            cs = self.comps[b]
            m = np.stack([c["mass_kg"] * scales[c["name"]] for c in cs], 1)       # (n,k)
            com = np.array([c["com_m"] for c in cs])                                # (k,3)
            I = np.array([c["I_kgm2"] for c in cs])                                 # (k,3,3), scales with mass
            M = m.sum(1)
            cm = m @ com / M[:, None]
            d = com[None] - cm[:, None]                                             # (n,k,3)
            dd = np.einsum("nki,nki->nk", d, d)
            par = dd[..., None, None] * np.eye(3) - np.einsum("nki,nkj->nkij", d, d)
            It = np.einsum("nk,kij->nij", m / np.array([c["mass_kg"] for c in cs]), I) + np.einsum("nk,nkij->nij", m, par)
            w, V = np.linalg.eigh(It)
            V = np.where(np.linalg.det(V)[:, None, None] < 0, V * np.array([1, 1, -1]), V)
            out["mass"].append(M)
            out["ipos"].append(cm)
            out["inertia"].append(w)
            out["iquat"].append(mat2quat(V))
        r = {k: np.stack(v, 1) for k, v in out.items()}
        r["total"] = r["mass"].sum(1)
        return r


def mat2quat(R):
    """(n,3,3) rotation matrices -> (n,4) wxyz quaternions."""
    n = R.shape[0]
    q = np.zeros((n, 4))
    tr = R[:, 0, 0] + R[:, 1, 1] + R[:, 2, 2]
    for i in range(n):
        m = R[i]
        if tr[i] > 0:
            s = np.sqrt(tr[i] + 1.0) * 2
            q[i] = [0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s]
        elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
            s = np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
            q[i] = [(m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s]
        elif m[1, 1] > m[2, 2]:
            s = np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
            q[i] = [(m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s]
        else:
            s = np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
            q[i] = [(m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s]
    return q / np.linalg.norm(q, axis=1, keepdims=True)
