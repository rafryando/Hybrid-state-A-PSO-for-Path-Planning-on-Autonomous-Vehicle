"""B4: A*-PSO dasar, implementasi sendiri. A* 8 tetangga lalu PSO standar (Kennedy & Eberhart, inersia turun linear Shi & Eberhart).

Simpul kunci, partikel (dx, dy), fungsi waktu gerak, pembentuk jalur, dan validator sama dengan B2, sehingga B4 dan B2 hanya berbeda pada
varian PSO (tanpa SIW dan SOBL), seperti B3 terhadap P. Tidak ada cadangan P0.
"""
from __future__ import annotations

import time
from dataclasses import dataclass

import numpy as np

from hapso.baselines.b2_apso import evaluator, finish


@dataclass
class PSOResult:
    x: np.ndarray
    feasible: bool
    J: float
    V: float
    iterations: int


def _better(fa, Ja, Va, fb, Jb, Vb):
    """Feasibility-first, tervektorisasi: layak > tak layak; dua layak J kecil; dua tak layak V kecil."""
    return np.where(fa != fb, fa, np.where(fa, Ja < Jb, Va < Vb))


def pso(ev, dim, q, rng):
    """PSO standar pada kotak [-d_max, d_max]^dim. ev(X [N_p, dim]) -> (layak, J, V). Partikel pertama mulai di 0."""
    vmax = q.v_frac * q.d_max
    X = rng.uniform(-q.d_max, q.d_max, (q.N_p, dim))
    X[0] = 0.0
    Vel = rng.uniform(-vmax, vmax, X.shape)
    best, (f, J, V) = X.copy(), ev(X)
    f, J, V = f.copy(), J.copy(), V.copy()

    def leader():
        return int(np.argmin(np.where(f, J, np.inf))) if f.any() else int(np.argmin(V))
    g, hist, it = leader(), [], 0
    for it in range(1, q.K_max + 1):
        chi = q.chi_max - (q.chi_max - q.chi_min) * it / q.K_max
        Vel = np.clip(chi * Vel + q.c1 * rng.random(X.shape) * (best - X) + q.c2 * rng.random(X.shape) * (best[g] - X), -vmax, vmax)
        X = X + Vel
        Vel[np.abs(X) > q.d_max] = 0.0
        X = np.clip(X, -q.d_max, q.d_max)
        fn, Jn, Vn = ev(X)
        u = _better(fn, Jn, Vn, f, J, V)
        best[u], f[u], J[u], V[u] = X[u], fn[u], Jn[u], Vn[u]
        g = leader()
        hist.append((bool(f[g]), float(J[g] if f[g] else V[g])))
        if len(hist) > q.stall_iters:
            (of, ov), (nf, nv) = hist[-1 - q.stall_iters], hist[-1]
            if of == nf and abs(ov) > 0 and (ov - nv) / abs(ov) < q.stall_tol:
                break
    return PSOResult(best[g].copy(), bool(f[g]), float(J[g]), float(V[g]), it)


def run(P, gm, start, goal, A, seed=0):
    """A = b2_apso.prepare(...) (A* 8 tetangga + pembuangan simpul redundan). -> PlanResult."""
    t0 = time.perf_counter()
    dim = 2 * (len(A.nodes) - 2)
    ev = evaluator(P, gm, start, goal, A.nodes)
    f0, T0, V0 = ev(np.zeros((1, dim)))
    r = PSOResult(np.zeros(dim), bool(f0[0]), float(T0[0]), float(V0[0]), 0)
    if dim:
        r = pso(ev, dim, P.pso, np.random.default_rng(seed))
    return finish(P, gm, start, goal, A, r.x, {"T": r.J, "T0": float(T0[0]), "feasible": r.feasible, "iterations": r.iterations}, t0)
