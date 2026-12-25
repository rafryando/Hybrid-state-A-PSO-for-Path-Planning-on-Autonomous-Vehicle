"""Hybrid A* sesuai Subbab 3.2.2.3 (Tabel 3.5).

Keadaan q = (x, y, theta, mu, kappa); kunci sel (ix, iy, itheta, mu, ikappa), satu keadaan terbaik
per sel. Biaya Pers. 3.1 (meter), heuristik h = max(h_h, h_RS) tanpa bobot, ekspansi analitik
Reeds-Shepp tiap N_a ekspansi. search_iter() adalah generator agar antarmuka live bisa
menampilkan kemajuan; search() menjalankannya sampai selesai.
"""
from __future__ import annotations

import heapq
import math
import time
from dataclasses import dataclass, field

import numpy as np

from hapso.geometry import wrap_angle
from hapso.search import reeds_shepp
from hapso.search.heuristic import HolonomicHeuristic
from hapso.search.primitives import PrimitiveSet
from hapso.vehicle.kinematics import integrate_arc


@dataclass(frozen=True)
class Segment:
    """Satu potong jalur P0: busur dari pose (x, y, theta) dengan kappa tetap sepanjang length."""
    x: float
    y: float
    theta: float
    kappa: float
    sigma: int
    mode: str          # 'F' maju, 'R' mundur, 'C' crab-left (eksploratif)
    length: float
    beta: float = 0.0
    src: str = "prim"  # 'prim' (primitif Hybrid A*) atau 'rs' (sambungan Reeds-Shepp)

    def end(self):
        x, y, th = integrate_arc(self.x, self.y, self.theta, self.kappa, self.length, self.sigma, self.beta)
        return float(x), float(y), float(th)


@dataclass
class SearchResult:
    success: bool
    reason: str
    segments: list = field(default_factory=list)
    expansions: int = 0
    time: float = 0.0
    cost: float = math.inf
    explored: np.ndarray | None = None
    heuristic: HolonomicHeuristic | None = None
    analytic: bool = False


def clearance(gm, x, y, theta, circle_x, rho):
    """d_k = min_lingkaran(EDT(pusat) - rho) untuk pose-pose (array). Di luar peta: EDT = 0."""
    x, y, theta = (np.asarray(a, dtype=float)[..., None] for a in (x, y, theta))
    cx = np.asarray(circle_x)
    inv = 1.0 / gm.resolution
    c = ((x + cx * np.cos(theta) - gm.origin[0]) * inv).astype(np.int64)
    r = ((y + cx * np.sin(theta) - gm.origin[1]) * inv).astype(np.int64)
    h, w = gm.grid.shape
    inside = (c >= 0) & (c < w) & (r >= 0) & (r < h)  # astype memotong ke nol: tepi kiri/bawah diuji ulang
    edt = gm.edt()[np.clip(r, 0, h - 1), np.clip(c, 0, w - 1)]
    lo = (x + cx * np.cos(theta) < gm.origin[0]) | (y + cx * np.sin(theta) < gm.origin[1])
    return (np.where(inside & ~lo, edt, 0.0) - rho).min(axis=-1)


class HybridAStar:
    def __init__(self, P, gm, modes=None, steer_step_max=None):
        self.P, self.gm = P, gm
        self.prims = PrimitiveSet(P, modes, steer_step_max)
        self.R = P.vehicle.R_min                                 # h_RS selalu memakai R_min
        # radius ekspansi analitik: > R_min menyisakan ruang kelengkungan untuk spline PSO
        self.R_conn = self.R if P.search.rs_radius is None else float(P.search.rs_radius)
        if self.R_conn < self.R - 1e-9:
            raise ValueError(f"rs_radius {self.R_conn} < R_min {self.R}")
        self.cx, self.rho, self.dm = P.env.circle_x, P.env.rho, P.env.d_margin
        self.dtheta = P.search.dtheta
        self.w = P.search.h_weight
        self.key_k = P.search.key_kappa
        self.n_theta = int(round(2 * math.pi / self.dtheta))
        self.mode_ix = {m: i for i, m in enumerate(self.prims.modes)}
        # tabel successor per (mode, ikappa) dalam bentuk array agar cek tabrakan tervektorisasi
        self._succ = {}
        for m in self.prims.modes:
            for ik in range(len(self.prims.K)):
                ps = self.prims.successors(m, ik)
                local = np.stack([p.local for p in ps])                     # [n, s, 3]
                step = np.array([math.hypot(p.local[-1, 0], p.local[-1, 1]) for p in ps])
                cost = (step + P.search.lambda_theta * np.abs(local[:, -1, 2])
                        + P.search.lambda_mu * np.array([p.mode != m for p in ps])
                        + P.search.lambda_b * np.array([p.sigma < 0 for p in ps]))
                self._succ[(m, ik)] = (ps, local, cost)

    # ----------------------------------------------------------------- utilitas
    def pose_clear(self, x, y, theta):
        return float(clearance(self.gm, [x], [y], [theta], self.cx, self.rho)[0])

    def _key(self, x, y, th, mode, ik):
        r = self.gm.resolution
        it = int((th % (2 * math.pi)) / self.dtheta) % self.n_theta
        return (math.floor((x - self.gm.origin[0]) / r), math.floor((y - self.gm.origin[1]) / r),
                it, self.mode_ix[mode], ik if self.key_k else 0)

    def sample_segments(self, segs, step):
        """Sampel pose sepanjang segmen dengan interval <= step (tanpa titik awal segmen pertama)."""
        xs, ys, ts = [], [], []
        for s in segs:
            n = max(1, math.ceil(s.length / step - 1e-9))
            d = np.linspace(s.length / n, s.length, n)
            x, y, t = integrate_arc(s.x, s.y, s.theta, s.kappa, d, s.sigma, s.beta)
            xs.append(x); ys.append(y); ts.append(t)
        if not xs:
            return np.empty(0), np.empty(0), np.empty(0)
        return np.concatenate(xs), np.concatenate(ys), np.concatenate(ts)

    def _analytic(self, x, y, th, goal):
        modes = self.prims.modes
        if "F" not in modes:
            return None
        res = reeds_shepp.shortest((x, y, th), goal, self.R_conn, allow_reverse="R" in modes)
        if res is None:
            return None
        raw, _ = reeds_shepp.segments((x, y, th), res[1], self.R_conn)
        segs = [Segment(a, b, c, k, sg, "F" if sg > 0 else "R", L, 0.0, "rs") for a, b, c, k, sg, L in raw]
        sx, sy, st = self.sample_segments(segs, self.gm.resolution / 2)
        if len(sx) and clearance(self.gm, sx, sy, st, self.cx, self.rho).min() < self.dm:
            return None
        return segs  # sudut roda busur <= 15.1 deg (kappa_max) <= delta_max: selalu dalam batas

    # -------------------------------------------------------------------- cari
    def search_iter(self, start, goal, start_mode="F", start_ikappa=2, heuristic=None,
                    deadline=None, max_expansions=None, progress_every=400):
        """Generator. Menghasilkan {'type': 'progress', ...} lalu {'type': 'done', 'result': ...}."""
        t0 = time.perf_counter()
        P, gm = self.P, self.gm
        n_max = max_expansions or P.search.N_max
        eps_xy, eps_th = gm.resolution, P.search.eps_theta
        gx, gy, gth = goal

        def done(ok, reason, segs=(), exp=0, cost=math.inf, explored=(), analytic=False):
            pts = np.array(explored, dtype=float).reshape(-1, 2)
            return {"type": "done", "result": SearchResult(ok, reason, list(segs), exp, time.perf_counter() - t0,
                                                           cost, pts, hh, analytic)}

        hh = None
        if self.pose_clear(*start) < self.dm:
            yield done(False, "start_collision"); return
        if self.pose_clear(*goal) < self.dm:
            yield done(False, "goal_collision"); return
        hh = heuristic or HolonomicHeuristic(gm, (gx, gy), P.inflation_radius, P.search.h_factor)
        h0 = float(hh(np.array([start[0]]), np.array([start[1]]))[0])
        if not math.isfinite(h0):
            yield done(False, "unreachable"); return
        use_rs = self.prims.all_arc

        X, Y, T, M, IK, G, PAR, PRIM, HH = ([start[0]], [start[1]], [start[2]], [start_mode], [start_ikappa],
                                            [0.0], [-1], [None], [h0])
        keys = [self._key(start[0], start[1], start[2], start_mode, start_ikappa)]
        best = {keys[0]: 0}
        closed = set()
        w = self.w
        heap = [(w * h0, 0, False)]
        exp, explored, last_report = 0, [], 0

        def chain(nid):
            segs = []
            while PAR[nid] >= 0:
                p, pr = PAR[nid], PRIM[nid]
                segs.append(Segment(X[p], Y[p], T[p], pr.kappa, pr.sigma, pr.mode, pr.length, pr.beta, "prim"))
                nid = p
            return segs[::-1]

        while heap:
            f, nid, exact = heapq.heappop(heap)
            key = keys[nid]
            if key in closed or best.get(key) != nid:
                continue
            x, y, th, g = X[nid], Y[nid], T[nid], G[nid]
            if use_rs and not exact:
                fe = g + w * max(HH[nid], reeds_shepp.length((x, y, th), goal, self.R))
                if fe > f + 1e-9:                     # evaluasi h_RS tertunda: f naik, masuk ulang
                    heapq.heappush(heap, (fe, nid, True))
                    continue
            closed.add(key)
            exp += 1
            explored.append((x, y))

            if math.hypot(x - gx, y - gy) <= eps_xy and abs(float(wrap_angle(th - gth))) <= eps_th:
                yield done(True, "goal", chain(nid), exp, g, explored); return
            if exp == 1 or exp % P.search.N_a == 0:
                rs = self._analytic(x, y, th, goal)
                if rs is not None:
                    cost = g + sum(s.length for s in rs)
                    yield done(True, "analytic", chain(nid) + rs, exp, cost, explored, True); return
            if exp >= n_max:
                yield done(False, "max_expansions", exp=exp, explored=explored); return
            if deadline is not None and exp % 32 == 0 and time.perf_counter() > deadline:
                yield done(False, "timeout", exp=exp, explored=explored); return
            if progress_every and exp - last_report >= progress_every:
                last_report = exp
                yield {"type": "progress", "expansions": exp, "explored": np.array(explored[-progress_every:]),
                       "f": f, "elapsed": time.perf_counter() - t0}

            # ---- successor (tervektorisasi): uji (1) tabrakan, (2)+(3) sudah di tabel
            ps, local, cost = self._succ[(M[nid], IK[nid])]
            c, s = math.cos(th), math.sin(th)
            wx = x + c * local[..., 0] - s * local[..., 1]
            wy = y + s * local[..., 0] + c * local[..., 1]
            wt = th + local[..., 2]
            ok = clearance(gm, wx, wy, wt, self.cx, self.rho).min(axis=1) >= self.dm
            if not ok.any():
                continue
            ex, ey, et = wx[:, -1], wy[:, -1], wt[:, -1]
            hv = hh(ex, ey)
            ok &= np.isfinite(hv)
            for j in np.flatnonzero(ok):
                p = ps[j]
                nx, ny = float(ex[j]), float(ey[j])
                nt = (float(et[j]) + math.pi) % (2 * math.pi) - math.pi
                k = self._key(nx, ny, nt, p.mode, p.ikappa)
                if k in closed:
                    continue
                ng = g + float(cost[j])
                old = best.get(k)
                if old is not None and G[old] <= ng:
                    continue
                X.append(nx); Y.append(ny); T.append(nt); M.append(p.mode); IK.append(p.ikappa)
                G.append(ng); PAR.append(nid); PRIM.append(p); HH.append(float(hv[j])); keys.append(k)
                new = len(X) - 1
                best[k] = new
                heapq.heappush(heap, (ng + w * float(hv[j]), new, not use_rs))
        yield done(False, "open_empty", exp=exp, explored=explored)

    def search(self, start, goal, **kw):
        kw.setdefault("progress_every", 0)
        for ev in self.search_iter(start, goal, **kw):
            if ev["type"] == "done":
                return ev["result"]
