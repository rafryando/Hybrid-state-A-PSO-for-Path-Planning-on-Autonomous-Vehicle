"""Perencanaan ulang lokal R1-R8 (Subbab 3.2.2.6), status OK/HOLD.

Strategi: RP2 perbaikan segmen q_a -> q_b (usulan); RP0 ulang penuh Hybrid A* q_a -> q_g tanpa PSO;
RP1 ulang penuh q_a -> q_g dengan PSO; RP3 (pembanding) Field D* inkremental + DWA q_a -> q_g. t_rep diukur dari kejadian O_new sampai Gamma_baru atau HOLD
siap (R1-R6). Waktu dibaca lewat clock() (default time.perf_counter) agar bisa diuji.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field

import numpy as np

from hapso.baselines import b5_fd_dwa
from hapso.env.grid_map import GridMap
from hapso.optim.objective import normalizer_from_p0, path_components
from hapso.optim.pso import RoutePSO
from hapso.path.builder import from_segments, rebuild
from hapso.path.path import MODE_NAME
from hapso.path.validator import validate
from hapso.search.heuristic import HolonomicHeuristic
from hapso.search.hybrid_astar import HybridAStar, clearance

OK, HOLD = "OK", "HOLD"


@dataclass
class ReplanOutcome:
    status: str
    action: str                     # baris Tabel 3.7 (lihat ASSUMPTIONS)
    path: object = None             # Gamma_baru bila dikirim
    t_rep: float = math.nan
    steps: list = field(default_factory=list)
    k: dict = field(default_factory=dict)
    segment: object = None          # segmen perbaikan terpilih (untuk tampilan)
    t_fd: float = math.nan          # RP3: waktu perbaikan Field D* saja (DWA sudah bisa mulai bergerak setelahnya)
    used_pso: bool = False
    attempts: int = 0
    r8: str = ""                    # metode yang menghasilkan rute baru di R8


def nearest_index(path, x, y, start=0):
    d = np.hypot(path.x[start:] - x, path.y[start:] - y)
    return int(start + np.argmin(d))


class LocalReplanner:
    def __init__(self, P, gm: GridMap, path, goal, strategy="RP2", seed=0, weights=None, clock=None,
                 window_margin=8.0, max_restarts=3, budget=None, b5=None):
        self.P, self.gm, self.path, self.goal = P, gm, path, goal
        self.strategy, self.seed, self.weights = strategy, seed, weights
        self.clock = clock or time.perf_counter
        self.window_margin, self.max_restarts = window_margin, max_restarts
        self.budget = P.replan.t_bud if budget is None else budget   # batas waktu R4/R5 (default t_bud)
        self.status = OK
        self.log = []
        self.fd, self.b5 = None, b5_fd_dwa.config(b5 or P.replan.b5)
        self.r8 = {"RP0": "B0", "RP1": "P", "RP3": "B5"}.get(strategy, P.replan.r8)   # hanya RP2 yang mengikuti config
        if strategy == "RP3":                                        # pohon pencarian sudah ada sejak rute awal diminta
            start = (float(path.x[0]), float(path.y[0]), float(path.theta[0]))
            self.fd = b5_fd_dwa.global_layer(P, gm, start, goal, self.b5)[0]

    # ------------------------------------------------------------- utilitas
    def _d(self, path, i0=0):
        e = self.P.env
        return clearance(self.gm, path.x[i0:], path.y[i0:], path.theta[i0:], e.circle_x, e.rho)

    def _crop(self, pts):
        """Jendela lokal (peta saat ini) di sekitar titik-titik, EDT diambil dari peta penuh."""
        gm, m = self.gm, self.window_margin
        pts = np.asarray(pts)
        c0, r0 = gm.world_to_grid(pts[:, 0].min() - m, pts[:, 1].min() - m)
        c1, r1 = gm.world_to_grid(pts[:, 0].max() + m, pts[:, 1].max() + m)
        h, w = gm.shape
        r0, r1, c0, c1 = max(int(r0), 0), min(int(r1) + 1, h), max(int(c0), 0), min(int(c1) + 1, w)
        sub = gm.crop(r0, r1, c0, c1)
        sub._edt = gm.edt()[r0:r1, c0:c1].copy()
        return sub

    def _start_state(self, k):
        p = self.path
        K = np.array([-1, -0.5, 0, 0.5, 1]) * self.P.kappa_max
        return MODE_NAME[int(p.mu[k])], int(np.argmin(np.abs(K - p.kappa[k])))

    def _segment(self, qa, qb, k_a, deadline, pts, check):
        """R4 + R5 + R6 kandidat. Hybrid A* q_a -> q_b bertenggat; kandidat P0 segmen divalidasi lebih
        dulu (check), lalu PSO segmen bila sisa waktu > t_PSO,min setelah menyisihkan 2 x waktu
        validasi P0 untuk membentuk dan memvalidasi G. Mengembalikan (terbaik atau None, PSO dipakai, hasil R4)."""
        P = self.P
        if self.strategy == "RP3":
            return self._field_dstar_dwa(qa, qb, k_a, deadline, check)
        # ulang penuh (RP0/RP1) mencari di seluruh peta kerja, bukan hanya di sekitar jalur lama
        sub = self.gm if self.strategy in ("RP0", "RP1") else self._crop(pts)
        mode, ik = self._start_state(k_a)
        astar = HybridAStar(P, sub)
        hh = HolonomicHeuristic(sub, qb[:2], P.inflation_radius, P.search.h_factor)
        real = time.perf_counter() + max(deadline - self.clock(), 0.0)   # tenggat dalam jam nyata
        res = astar.search(qa, qb, start_mode=mode, start_ikappa=ik, heuristic=hh, deadline=real)
        if not res.success:
            return None, False, res
        seg0 = from_segments(res.segments, P, self.gm.version)
        norm = normalizer_from_p0(seg0, P, sub, self.weights)
        tv = time.perf_counter()
        best = check("P0", seg0, float(norm.J(path_components(seg0, P, sub))), None)
        reserve = 2.0 * (time.perf_counter() - tv)          # bentuk G + J + validasi, lihat ASSUMPTIONS
        used = False
        method = {"RP2": "P", "RP1": "P"}.get(self.strategy)
        left = deadline - self.clock() - reserve
        if method and left > P.replan.t_pso_min:                          # R5
            opt = RoutePSO(seg0, P, sub, method, self.seed, self.weights)
            opt.run(time.perf_counter() + left)
            g = opt.path(map_version=self.gm.version)
            best = check("G", g, float(norm.J(path_components(g, P, sub))), best)
            used = True
        return best, used, res

    def _field_dstar_dwa(self, qa, qb, k_a, deadline, check):
        """RP3: perbaiki pohon Field D* di sel yang berubah, lalu DWA dari q_a pada u_ref. Validator lewat check seperti strategi lain."""
        t = self.clock()
        self.fd.update()
        moving = self.path.sigma[k_a] > 0
        res = b5_fd_dwa.run(self.P, self.gm, qa, qb, self.b5, fd=self.fd, v=self.P.vehicle.u_ref if moving else 0.0,
                            kappa=float(self.path.kappa[k_a]), deadline=time.perf_counter() + max(deadline - self.clock(), 0.0))
        self._t_fd = self.clock() - t - res.t_pso
        res.expansions = res.fd["expansions"]
        return (check("G", res.path, 0.0, None) if res.path is not None else None), False, res

    # -------------------------------------------------------------- R1 - R7
    def on_obstacles(self, obstacles, pose_fn, before_send=None):
        """Kejadian O_new. pose_fn() -> (x, y, theta) pose terbaru (sudah termasuk t_pose).
        before_send: kait uji yang dipanggil tepat sebelum pemeriksaan R6."""
        P = self.P
        t0 = self.clock()
        self._pose_fn = pose_fn
        out = ReplanOutcome(self.status, "")
        # R1: M_{k+1} = M_k U O_new, EDT lokal, versi naik
        if obstacles:
            self.gm.add_obstacles(obstacles, margin=P.env.d_safe + P.env.rho)
        out.steps.append(("R1", self.gm.version))
        restarts = 0
        while True:
            # R2: validasi jalur sisa dari k_c
            x, y, _ = pose_fn()
            k_c = nearest_index(self.path, x, y)
            d = self._d(self.path, k_c)
            if (d >= P.env.d_margin).all():
                out.action = "lanjut" if (d >= P.env.d_safe).all() else "lanjut_dekat"
                out.status, out.t_rep = self.status, self.clock() - t0
                out.steps.append(("R2", "bebas"))
                out.k = {"k_c": k_c}
                return self._record(out)
            # R3
            p = self.path
            k_hit = k_c + int(np.argmax(d < P.env.d_margin))
            ahead = P.vehicle.u_max * (P.replan.t_lat + P.replan.t_bud + P.replan.t_pose)
            k_a = int(np.searchsorted(p.s, p.s[k_c] + ahead - 1e-9))
            k_a = min(k_a, len(p) - 1)
            out.k = {"k_c": k_c, "k_hit": k_hit, "k_a": k_a}
            gap = p.s[k_hit] - p.s[k_a]
            out.steps.append(("R3", round(float(gap), 3)))
            if gap < P.d_stop + P.env.d_margin:
                return self._hold(out, t0, "hold_jarak_kurang")
            res = self._repair(out, t0, k_c, k_a, k_hit, before_send)
            if res == "restart":
                restarts += 1
                if restarts > self.max_restarts:
                    return self._hold(out, t0, "hold_ulang_berulang")
                continue
            return res

    def _repair(self, out, t0, k_c, k_a, k_hit, before_send):
        P, p = self.P, self.path
        deadline = t0 + self.budget
        qa = (float(p.x[k_a]), float(p.y[k_a]), float(p.theta[k_a]))
        full = self.strategy in ("RP0", "RP1", "RP3")
        k_ref = self._blocked_end(k_hit) if P.replan.s_rejoin_ref == "akhir" and not full else k_hit
        s_b = p.s[k_ref] + P.s_rejoin
        if P.replan.rejoin_ke_tujuan:
            s_b = min(s_b, p.s[-1])
        while True:
            # titik sambung k_b (RP2) atau tujuan (RP0/RP1)
            if full:
                k_b = len(p) - 1
                qb = self.goal
            else:
                d = self._d(p)
                cand = np.flatnonzero((p.s >= s_b) & (d >= P.env.d_margin))
                if len(cand) == 0:                          # tidak ada titik sambung bebas sampai tujuan
                    return self._hold(out, t0, "hold_r7_sampai_tujuan")
                k_b = int(cand[0])
                qb = (float(p.x[k_b]), float(p.y[k_b]), float(p.theta[k_b]))
            out.k.update({"k_b": k_b})
            out.attempts += 1
            pts = np.column_stack([p.x[k_a:k_b + 1], p.y[k_a:k_b + 1]])
            def check(name, seg, J, best):                  # R6 untuk satu kandidat
                tail = [] if full else [p.slice(k_b, len(p))]
                if not full:
                    e = (seg.x[-1] - p.x[k_b], seg.y[-1] - p.y[k_b])
                    dth = abs(math.remainder(seg.theta[-1] - p.theta[k_b], 2 * math.pi))
                    if math.hypot(*e) > self.gm.resolution + 1e-9 or dth > P.replan.eps_theta + 1e-9:
                        out.steps.append(("R6", name, "sambungan"))
                        return best
                new = rebuild([p.slice(k_c, k_a + 1), seg] + tail, P, self.gm.version)
                v = validate(new, P, self.gm)
                out.steps.append(("R6", name, "lolos" if v.ok else ",".join(v.kinds())))
                if v.ok and (best is None or J < best[2]):
                    return (name, new, J, seg)
                return best

            n0 = len(out.steps)
            best, used, res = self._segment(qa, qb, k_a, deadline, pts, check)
            out.used_pso |= used
            out.t_fd = getattr(self, "_t_fd", math.nan)
            out.steps.insert(n0, ("R4", res.reason, res.expansions))
            if best is not None:
                if before_send:
                    before_send()
                version_now = self.gm.version
                x, y, _ = self._pose_fn_cache()
                k_now = nearest_index(p, x, y)
                if k_now >= k_a or version_now != best[1].map_version:
                    out.steps.append(("R6", "buang", "lewat_k_a" if k_now >= k_a else "versi_peta"))
                    return "restart"
                if p.s[k_hit] - p.s[k_now] < P.d_stop + P.env.d_margin:
                    return self._hold(out, t0, "hold_r6_terlalu_dekat")
                self.path = best[1]
                self.status = OK
                out.status, out.path, out.segment = OK, best[1], best[3]
                out.action = "kirim_" + ("ulang_penuh" if full else "perbaikan") + ("_r7" if out.attempts > 1 else "")
                out.t_rep = self.clock() - t0
                return self._record(out)
            # R7: majukan k_b sejauh s_rejoin; tujuan dicoba terakhir, lalu rute tertutup
            if full or self.clock() > deadline:
                return self._hold(out, t0, "hold_perbaikan_gagal")
            if k_b >= len(p) - 1:
                return self._hold(out, t0, "hold_r7_sampai_tujuan")
            s_b = min(p.s[k_b] + P.s_rejoin, p.s[-1])

    def _blocked_end(self, k_hit):
        """Sampel tabrakan terakhir pada ruas tertutup mulai k_hit; ruas yang berjarak < s_rejoin digabung."""
        p, k = self.path, k_hit
        for b in np.flatnonzero(self._d(p) < self.P.env.d_margin):
            if b > k:
                if p.s[b] - p.s[k] >= self.P.s_rejoin:
                    break
                k = int(b)
        return k

    def _hold(self, out, t0, action):
        self.status = HOLD
        out.status, out.action = HOLD, action
        out.t_rep = self.clock() - t0
        return self._record(out)

    def _record(self, out):
        self.log.append(out)
        return out

    # pose terbaru untuk pemeriksaan R6 (disetel on_obstacles lewat pose_fn)
    def _pose_fn_cache(self):
        return self._pose_fn()

    # -------------------------------------------------------------------- R8
    def recover(self, stop_pose, method=None, max_expansions=None, get_search=None):
        """R8: setelah berhenti, rencanakan rute dari pose henti ke tujuan pada peta terbaru.
        method (default self.r8): satu metode atau rantai "P>B5"; metode berikutnya dipakai bila sebelumnya gagal.
        get_search(fn): kait cache pencarian deterministik (eksperimen); fn() menjalankan pencarian."""
        chain = (method or self.r8).split(">")
        for i, m in enumerate(chain):
            cap = self.P.replan.r8_n_max if max_expansions is None and i < len(chain) - 1 else max_expansions
            out = self._recover(stop_pose, m, cap, get_search)
            if out.status == OK:
                out.r8 = m
                break
        return out

    def _recover(self, stop_pose, method, max_expansions, get_search):
        from hapso.planner import plan
        P = self.P
        if method == "B5":
            res = b5_fd_dwa.run(P, self.gm, stop_pose, self.goal, self.b5)
            self.status = res.status
            if res.status == OK:
                self.path = res.path
                return self._record(ReplanOutcome(OK, "r8_rute_baru", res.path))
            return self._record(ReplanOutcome(HOLD, "hold_r8_gagal:" + res.reason))
        hh = HolonomicHeuristic(self.gm, self.goal[:2], P.inflation_radius, P.search.h_factor)
        if not math.isfinite(float(hh([stop_pose[0]], [stop_pose[1]])[0])):
            self.status = HOLD
            return self._record(ReplanOutcome(HOLD, "hold_tujuan_tak_tercapai"))
        k = nearest_index(self.path, stop_pose[0], stop_pose[1])
        mode, ik = self._start_state(k)
        search = None
        if get_search is not None:
            search = get_search(lambda: HybridAStar(P, self.gm).search(
                stop_pose, self.goal, start_mode=mode, start_ikappa=ik, heuristic=hh, max_expansions=max_expansions))
        res = plan(P, self.gm, stop_pose, self.goal, method=method, seed=self.seed, weights=self.weights,
                   heuristic=hh, start_mode=mode, start_ikappa=ik, max_expansions=max_expansions, search=search)
        if res.status == OK:
            self.path, self.status = res.path, OK
            return self._record(ReplanOutcome(OK, "r8_rute_baru", res.path))
        self.status = HOLD
        return self._record(ReplanOutcome(HOLD, "hold_r8_gagal:" + res.reason))
