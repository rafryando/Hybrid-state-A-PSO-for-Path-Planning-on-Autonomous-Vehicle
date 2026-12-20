"""PSO jendela pada pergeseran normal key node (Subbab 3.2.2.4, Tabel 3.6).

Metode P: inersia SIW (Pers. 3.2) + SOBL (Pers. 3.3). B3: inersia turun linear, tanpa SOBL.
Feasibility-first. iterate() adalah generator agar antarmuka live bisa menggambar G per iterasi.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field

import numpy as np

from hapso.optim.keynodes import extract_blocks
from hapso.optim.objective import block_components, normalizer_from_p0
from hapso.optim.spline import chord_param, sample_block
from hapso.path.builder import finalize


@dataclass
class PSOStats:
    iterations: list = field(default_factory=list)   # iterasi sampai berhenti per jendela
    history: list = field(default_factory=list)      # (iterasi global, J gbest, layak)
    J_p0: float = math.nan
    J_ps: float = math.nan
    J_g: float = math.nan
    feasible_ps: bool = False
    feasible_g: bool = False
    window_time: list = field(default_factory=list)
    timed_out: bool = False


def sobl(X, r, lb, ub):
    """Pers. 3.3: X~ = lb + ub - r X, dipotong ke batas. Batas simetris -> -r X."""
    return np.clip(lb + ub - r * X, lb, ub)


def inertia(method, it, K_max, q, rng):
    """P: SIW Pers. 3.2 (chi_max - (chi_max - chi_min)(n/K_max) e^{r_b}); B3: turun linear."""
    frac = (q.chi_max - q.chi_min) * (it / K_max)
    return q.chi_max - frac * (math.exp(rng.uniform(-q.rb, q.rb)) if method == "P" else 1.0)


class RoutePSO:
    def __init__(self, p0, P, gm, method="P", seed=0, weights=None):
        if method not in ("P", "B3"):
            raise ValueError(method)
        self.p0, self.P, self.gm, self.method = p0, P, gm, method
        self.rng = np.random.default_rng(seed)
        self.blocks = extract_blocks(p0, P, gm)
        self.norm = normalizer_from_p0(p0, P, gm, weights)
        self.t = [chord_param(b.nodes) for b in self.blocks]
        self.X = [np.zeros(b.n_interior) for b in self.blocks]
        # blok crab (eksploratif) dan blok tanpa titik interior diambil utuh dari P0
        self.optimizable = [b.mu != 2 and b.n_interior > 0 for b in self.blocks]
        self.cache = [self._block(i, self.X[i][None])[0] if self.optimizable[i] else self._p0_block(i)
                      for i in range(len(self.blocks))]
        self.windows = []
        for i, b in enumerate(self.blocks):
            if not self.optimizable[i]:
                continue
            for a in range(0, b.n_interior, P.pso.m_max):
                self.windows.append((i, a, min(a + P.pso.m_max, b.n_interior)))
        self.stats = PSOStats()

    # ---------------------------------------------------------------- evaluasi
    def nodes(self, i, X):
        b = self.blocks[i]
        X = np.atleast_2d(X)
        nodes = np.broadcast_to(b.nodes, X.shape[:1] + b.nodes.shape).copy()
        nodes[:, 1:-1] += X[..., None] * b.normals[1:-1]
        return nodes

    def curve(self, i, X, ds=None):
        b = self.blocks[i]
        return sample_block(self.nodes(i, X), b.t0, b.t1, b.sigma, ds or self.P.ds, self.t[i])

    def _block(self, i, X):
        x, y, th, k = self.curve(i, X)
        c = block_components(x, y, k, th, self.P, self.gm)
        return [type(c)(*(np.atleast_1d(getattr(c, f))[j] for f in c.__dataclass_fields__))
                for j in range(len(np.atleast_1d(c.length)))]

    def _p0_block(self, i):
        a, b = self.blocks[i].p0_slice
        p = self.p0
        return block_components(p.x[a:b + 1], p.y[a:b + 1], p.kappa[a:b + 1], p.theta[a:b + 1], self.P, self.gm,
                                primitive=True)

    def _total(self, i, comps):
        """J dan V seluruh rute bila blok i diganti comps (array partikel)."""
        others = None
        for j, c in enumerate(self.cache):
            if j != i:
                others = c if others is None else others + c
        tot = comps if others is None else comps + others
        J = self.norm.J(tot)
        V = np.where(np.isfinite(J), tot.viol, np.inf)
        return np.where(np.isfinite(J), J, np.inf), V

    def evaluate(self, i, Xfull):
        x, y, th, k = self.curve(i, Xfull)
        comps = block_components(x, y, k, th, self.P, self.gm)
        J, V = self._total(i, comps)
        return V <= 0, J, V

    def current(self):
        """(layak, J, V) rute saat ini (X terbaik semua blok)."""
        tot = None
        for c in self.cache:
            tot = c if tot is None else tot + c
        J = float(self.norm.J(tot))
        V = float(tot.viol)
        return V <= 0, J, V

    @staticmethod
    def _key(feas, J, V):
        """Kunci urut feasibility-first: (0, J) untuk layak, (1, V) untuk tak layak."""
        return np.where(feas, 0.0, 1.0), np.where(feas, J, V)

    @staticmethod
    def _better(f1, J1, V1, f2, J2, V2):
        return np.where(f1 != f2, f1, np.where(f1, J1 < J2, V1 < V2))

    # ------------------------------------------------------------------- iterasi
    def iterate(self, deadline=None):
        P, q = self.P, self.P.pso
        rng = self.rng
        feas, J, _ = self.current()
        self.stats.J_ps, self.stats.feasible_ps = J, feas
        g_iter = 0
        for w, (i, a, b) in enumerate(self.windows):
            tw = time.perf_counter()
            m = b - a
            base = self.X[i].copy()
            vmax = q.v_frac * q.d_max

            def full(Xw):
                F = np.broadcast_to(base, (len(Xw), len(base))).copy()
                F[:, a:b] = Xw
                return F

            X = rng.uniform(-q.d_max, q.d_max, size=(q.N_p, m))
            X[0] = 0.0                                                    # X = 0 -> P_s
            V = rng.uniform(-vmax, vmax, size=(q.N_p, m))
            f, Jv, Vv = self.evaluate(i, full(X))
            pb, pf, pJ, pV = X.copy(), f.copy(), Jv.copy(), Vv.copy()
            gi = 0
            for j in range(1, q.N_p):
                if self._better(pf[j], pJ[j], pV[j], pf[gi], pJ[gi], pV[gi]):
                    gi = j
            G, gf, gJ, gV = pb[gi].copy(), bool(pf[gi]), float(pJ[gi]), float(pV[gi])
            best_hist, it = [], 0
            for it in range(1, q.K_max + 1):
                if deadline is not None and time.perf_counter() > deadline:
                    self.stats.timed_out = True
                    break
                chi = inertia(self.method, it, q.K_max, q, rng)
                r1, r2 = rng.random((q.N_p, m)), rng.random((q.N_p, m))
                V = chi * V + q.c1 * r1 * (pb - X) + q.c2 * r2 * (G - X)  # Pers. 2.3
                V = np.clip(V, -vmax, vmax)
                X = X + V                                                 # Pers. 2.4
                out = np.abs(X) > q.d_max
                X = np.clip(X, -q.d_max, q.d_max)
                V[out] = 0.0
                f, Jv, Vv = self.evaluate(i, full(X))
                upd = self._better(f, Jv, Vv, pf, pJ, pV)
                pb[upd], pf[upd], pJ[upd], pV[upd] = X[upd], f[upd], Jv[upd], Vv[upd]
                k = int(np.argmin(np.where(pf, pJ, np.inf))) if pf.any() else int(np.argmin(pV))
                if self._better(pf[k], pJ[k], pV[k], gf, gJ, gV):
                    G, gf, gJ, gV = pb[k].copy(), bool(pf[k]), float(pJ[k]), float(pV[k])
                if self.method == "P":                                   # SOBL Pers. 3.3
                    cand = np.vstack([pb, G[None]])
                    r = rng.standard_normal((len(cand), 1))
                    opp = sobl(cand, r, -q.d_max, q.d_max)
                    of, oJ, oV = self.evaluate(i, full(opp))
                    upd = self._better(of[:-1], oJ[:-1], oV[:-1], pf, pJ, pV)
                    pb[upd], pf[upd], pJ[upd], pV[upd] = opp[:-1][upd], of[:-1][upd], oJ[:-1][upd], oV[:-1][upd]
                    cands = [(G, gf, gJ, gV), (opp[-1], bool(of[-1]), float(oJ[-1]), float(oV[-1]))]
                    k = int(np.argmin(np.where(pf, pJ, np.inf))) if pf.any() else int(np.argmin(pV))
                    cands.append((pb[k], bool(pf[k]), float(pJ[k]), float(pV[k])))
                    for cX, cf, cJ, cV in cands[1:]:
                        if self._better(cf, cJ, cV, gf, gJ, gV):
                            G, gf, gJ, gV = np.array(cX).copy(), cf, cJ, cV
                g_iter += 1
                val = gJ if gf else gV
                best_hist.append((gf, val))
                self.stats.history.append((g_iter, gJ if gf else math.nan, gf))
                yield {"type": "pso", "window": w, "n_windows": len(self.windows), "iter": it,
                       "J": gJ, "feasible": gf, "V": gV, "block": i, "X": full(G[None])[0],
                       "nodes": self.nodes(i, full(G[None]))[0]}
                if len(best_hist) > q.stall_iters:                       # perbaikan relatif < 1e-4 / 10 iterasi
                    of_, ov = best_hist[-1 - q.stall_iters]
                    nf_, nv = best_hist[-1]
                    if of_ == nf_ and abs(ov) > 0 and (ov - nv) / abs(ov) < q.stall_tol:
                        break
            self.stats.iterations.append(it)
            self.stats.window_time.append(time.perf_counter() - tw)
            self.X[i][a:b] = G
            self.cache[i] = self._block(i, self.X[i][None])[0]
            if self.stats.timed_out:
                break
        feas, J, _ = self.current()
        self.stats.J_g, self.stats.feasible_g = J, feas

    def run(self, deadline=None):
        for _ in self.iterate(deadline):
            pass
        return self.stats

    # -------------------------------------------------------------- jalur akhir
    def path(self, X=None, map_version=0):
        """Jalur G (atau P_s bila X = 0): blok spline disampel tepat tiap Delta s, blok yang tidak
        dioptimasi diambil dari P0. Digabung lalu diproses pembentuk jalur."""
        from hapso.path.builder import rebuild
        from hapso.path.path import Path

        X = self.X if X is None else X
        parts = []
        for i, b in enumerate(self.blocks):
            a, c = b.p0_slice
            if self.optimizable[i]:
                x, y, th, k = (v[0] for v in self.curve(i, X[i][None], ds=self.P.ds / 4))
                s = np.r_[0.0, np.cumsum(np.hypot(np.diff(x), np.diff(y)))]
                n = max(2, math.ceil(s[-1] / self.P.ds - 1e-9) + 1)
                su = np.linspace(0, s[-1], n)
                x, y, th, k = (np.interp(su, s, v) for v in (x, y, th, k))
                th = (th + math.pi) % (2 * math.pi) - math.pi
                z = np.zeros((n, 4))
                parts.append(Path(su, x, y, th, k, np.full(n, b.mu), np.full(n, b.sigma),
                                  np.zeros(n, bool), z, z, "spline", map_version, np.full(n, -1)))
            else:
                parts.append(self.p0.slice(a, c + 1))
        if len(parts) > 1:                       # titik ganti mode milik blok berikutnya
            parts = [p.slice(0, len(p) - 1) if j < len(parts) - 1 else p for j, p in enumerate(parts)]
        src = "spline" if all(self.optimizable) else "mixed"
        return rebuild(parts, self.P, map_version, src)

    def deviation_ps_p0(self):
        """Deviasi lateral maksimum P_s terhadap P0 (m)."""
        from scipy.spatial import cKDTree
        ps = self.path([np.zeros_like(x) for x in self.X])
        d, _ = cKDTree(np.column_stack([self.p0.x, self.p0.y])).query(np.column_stack([ps.x, ps.y]))
        return float(d.max())
