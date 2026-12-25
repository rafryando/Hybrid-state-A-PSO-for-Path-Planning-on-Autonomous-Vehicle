"""B2: APSO, implementasi ulang Huang dkk. 2023 (A* 8-tetangga + PSO dengan SIW dan SOBL).

A* pada peta terinflasi 1.03 m -> buang simpul kolinear dan simpul transisi yang bisa dilewati garis bebas ->
PSO menggeser simpul kunci (dx, dy) dengan fungsi waktu gerak T = panjang/u_ref + sum|dphi|/r_max.
Rumus T dan rincian PSO tidak tersedia di naskah (lihat docs/ASSUMPTIONS.md). Simpul hasil PSO menjadi spline
terjepit pada heading awal/tujuan dan melewati pembentuk jalur dan validator yang sama. Tidak ada cadangan P0.
"""
from __future__ import annotations

import heapq
import math
import time
from dataclasses import dataclass, field

import numpy as np

from hapso.baselines.common import spline_part
from hapso.optim.pso import RoutePSO, inertia, sobl
from hapso.path.builder import rebuild
from hapso.path.validator import validate
from hapso.planner import PlanResult

SPACING = None                       # jarak maksimum simpul tambahan (m); nilai terkunci di planner_evaluasi.yaml


@dataclass
class AStarResult:
    success: bool
    nodes: np.ndarray = field(default_factory=lambda: np.empty((0, 2)))
    length: float = math.inf
    expansions: int = 0
    time: float = 0.0


def _astar(free, start, goal, res):
    """A* 8-tetangga heuristik oktil. start/goal = (baris, kolom). Mengembalikan (daftar sel, biaya, ekspansi)."""
    h, w = free.shape
    F = free.ravel()
    s, t = start[0] * w + start[1], goal[0] * w + goal[1]
    if not (F[s] and F[t]):
        return None, math.inf, 0
    gr, gc, r2 = goal[0], goal[1], math.sqrt(2)
    G, par, closed = {s: 0.0}, {s: -1}, set()
    heap, n = [(0.0, s)], 0
    moves = [(dr, dc, dr * w + dc, r2 if dr and dc else 1.0) for dr in (-1, 0, 1) for dc in (-1, 0, 1) if dr or dc]
    while heap:
        _, u = heapq.heappop(heap)
        if u in closed:
            continue
        closed.add(u)
        n += 1
        if u == t:
            path = []
            while u >= 0:
                path.append((u // w, u % w))
                u = par[u]
            return path[::-1], G[t] * res, n
        r, c = divmod(u, w)
        gu = G[u]
        for dr, dc, k, cost in moves:
            rr, cc = r + dr, c + dc
            if not (0 <= rr < h and 0 <= cc < w):
                continue
            v = u + k
            if not F[v] or v in closed:
                continue
            ng = gu + cost
            if ng < G.get(v, math.inf) - 1e-12:
                G[v], par[v] = ng, u
                a, b = abs(rr - gr), abs(cc - gc)
                heapq.heappush(heap, (ng + max(a, b) + (r2 - 1) * min(a, b), v))
    return None, math.inf, n


def _line_free(gm, a, b, radius):
    n = max(2, math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / (gm.resolution / 2)) + 1)
    t = np.linspace(0, 1, n)
    return bool((gm.distance_at(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])) >= radius).all())


def prepare(P, gm, start, goal, spacing=SPACING):
    """A* + pembuangan simpul redundan (deterministik, sekali per instans)."""
    t0 = time.perf_counter()
    free = gm.inflated_free(P.inflation_radius)
    (cs, rs), (cg, rg) = gm.world_to_grid(*start[:2]), gm.world_to_grid(*goal[:2])
    cells, cost, n = _astar(free, (int(rs), int(cs)), (int(rg), int(cg)), gm.resolution)
    if cells is None:
        return AStarResult(False, expansions=n, time=time.perf_counter() - t0)
    rc = np.array(cells)
    x, y = gm.grid_to_world(rc[:, 1], rc[:, 0])
    pts = np.column_stack([x, y])
    pts[0], pts[-1] = start[:2], goal[:2]
    d = np.diff(rc, axis=0)
    keep = np.r_[True, (np.diff(d, axis=0) != 0).any(axis=1), True] if len(rc) > 2 else np.ones(len(rc), bool)
    pts = pts[keep]                                                    # simpul kolinear
    out, i = [0], 0                                                    # simpul transisi yang bisa dilompati
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not _line_free(gm, pts[i], pts[j], P.inflation_radius):
            j -= 1
        out.append(j)
        i = j
    nodes = pts[out]
    if spacing:
        dense = [nodes[:1]]
        for a, b in zip(nodes[:-1], nodes[1:]):
            k = max(1, math.ceil(np.hypot(*(b - a)) / spacing - 1e-9))
            dense.append(a + (b - a) * (np.arange(1, k + 1) / k)[:, None])
        nodes = np.vstack(dense)
    return AStarResult(True, nodes, cost, n, time.perf_counter() - t0)


def _fitness(nodes, P, gm, th0, th1, n_seg):
    """T (s) dan pelanggaran V tiap partikel. nodes [B, m, 2]."""
    D = np.diff(nodes, axis=1)
    L = np.hypot(D[..., 0], D[..., 1])
    phi = np.arctan2(D[..., 1], D[..., 0])
    B = len(nodes)
    ang = np.concatenate([np.full((B, 1), th0), phi, np.full((B, 1), th1)], axis=1)
    turn = np.abs((np.diff(ang, axis=1) + math.pi) % (2 * math.pi) - math.pi)
    T = L.sum(axis=1) / P.vehicle.u_ref + turn.sum(axis=1) / P.vehicle.r_max
    V = np.zeros(B)
    for j, n in enumerate(n_seg):
        t = np.linspace(0, 1, n)
        q = nodes[:, j, None, :] + t[None, :, None] * D[:, j, None, :]
        V += np.maximum(0.0, P.inflation_radius - gm.distance_at(q[..., 0], q[..., 1])).sum(axis=1)
    return T, V


def evaluator(P, gm, start, goal, base):
    """ev(X [B, 2m]) -> (layak, T, V) untuk pergeseran (dx, dy) simpul interior."""
    m = len(base) - 2
    n_seg = [max(2, math.ceil(np.hypot(*(b - a)) / (gm.resolution / 2)) + 1) for a, b in zip(base[:-1], base[1:])]

    def ev(X):
        N = np.broadcast_to(base, (len(X),) + base.shape).copy()
        N[:, 1:-1] += X.reshape(len(X), m, 2)
        T, V = _fitness(N, P, gm, start[2], goal[2], n_seg)
        return V <= 1e-9, T, V
    return ev


def finish(P, gm, start, goal, A, X, info, t0):
    """Simpul terbaik -> spline terjepit -> pembentuk jalur dan validator -> PlanResult (tanpa cadangan P0)."""
    nodes = A.nodes.copy()
    nodes[1:-1] += np.asarray(X).reshape(-1, 2)
    g = rebuild([spline_part(nodes, start[2], goal[2], 0, 1, P, gm.version)], P, gm.version, "spline")
    v = validate(g, P, gm)
    res = PlanResult("OK" if v.ok else "HOLD", path=g if v.ok else None, chosen="G" if v.ok else None, g=g)
    res.validation["G"] = v
    res.pso = info
    res.reason = "ok" if v.ok else "validator_rejected_all"
    res.t_search, res.t_pso = A.time, time.perf_counter() - t0
    res.t_total = res.t_search + res.t_pso
    return res


def run(P, gm, start, goal, A, seed=0):
    """PSO SIW + SOBL pada simpul kunci, lalu pembentuk jalur dan validator. -> PlanResult."""
    t0 = time.perf_counter()
    q, rng = P.pso, np.random.default_rng(seed)
    base = A.nodes
    m = len(base) - 2
    ev = evaluator(P, gm, start, goal, base)
    better = RoutePSO._better
    f0, T0, V0 = ev(np.zeros((1, 2 * m)))
    G, gf, gJ, gV, it = np.zeros(2 * m), bool(f0[0]), float(T0[0]), float(V0[0]), 0
    if m > 0:
        vmax = q.v_frac * q.d_max
        X = rng.uniform(-q.d_max, q.d_max, size=(q.N_p, 2 * m))
        X[0] = 0.0
        Vel = rng.uniform(-vmax, vmax, size=X.shape)
        pf, pJ, pV = ev(X)
        pb, hist = X.copy(), []

        def lead():
            k = int(np.argmin(np.where(pf, pJ, np.inf))) if pf.any() else int(np.argmin(pV))
            return pb[k].copy(), bool(pf[k]), float(pJ[k]), float(pV[k])
        G, gf, gJ, gV = lead()
        for it in range(1, q.K_max + 1):
            chi = inertia("P", it, q.K_max, q, rng)
            Vel = np.clip(chi * Vel + q.c1 * rng.random(X.shape) * (pb - X) + q.c2 * rng.random(X.shape) * (G - X),
                          -vmax, vmax)
            X = X + Vel
            out = np.abs(X) > q.d_max
            X = np.clip(X, -q.d_max, q.d_max)
            Vel[out] = 0.0
            for Y in (X, sobl(pb, rng.standard_normal((q.N_p, 1)), -q.d_max, q.d_max)):
                f, J, V = ev(Y)
                u = better(f, J, V, pf, pJ, pV)
                pb[u], pf[u], pJ[u], pV[u] = Y[u], f[u], J[u], V[u]
            opp = sobl(G[None], rng.standard_normal((1, 1)), -q.d_max, q.d_max)
            f, J, V = ev(opp)
            for c in (lead(), (opp[0], bool(f[0]), float(J[0]), float(V[0]))):
                if better(c[1], c[2], c[3], gf, gJ, gV):
                    G, gf, gJ, gV = c
            hist.append((gf, gJ if gf else gV))
            if len(hist) > q.stall_iters:
                (of, ov), (nf, nv) = hist[-1 - q.stall_iters], hist[-1]
                if of == nf and abs(ov) > 0 and (ov - nv) / abs(ov) < q.stall_tol:
                    break
    return finish(P, gm, start, goal, A, G, {"T": gJ, "T0": float(T0[0]), "feasible": gf, "iterations": it}, t0)
