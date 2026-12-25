"""B5: Field D* (global) + DWA (lokal), implementasi sendiri.

Field D* pada peta terinflasi 1.03 m memberi jalur acuan ke titik pendekatan di belakang tujuan, dilanjutkan garis lurus searah heading
tujuan. DWA dijalankan dari pose awal sampai tujuan; lintasan yang ditempuh (busur per siklus) menjadi jalur dan melewati pembentuk jalur serta
validator yang sama dengan metode lain. Bila menyimpang > dev_max atau melewati tujuan, jalur acuan diambil ulang dari pose terkini.
Bila tidak ada kecepatan maju yang layak saat diam: pemulihan mundur (seperti recovery pada navigasi ROS).
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, fields

import numpy as np

from hapso.baselines.dwa import DWA, DWAParams, arcs
from hapso.baselines.field_dstar import FieldDStar
from hapso.path.builder import from_segments
from hapso.path.validator import validate
from hapso.planner import PlanResult
from hapso.search.hybrid_astar import Segment, clearance

REF = 0.1                                      # jarak sampel jalur acuan (m)


@dataclass(frozen=True)
class B5Params:
    dwa: DWAParams = DWAParams()
    approach: float = 4.0                      # panjang garis pendekatan ke tujuan (m), dipendekkan bila tidak bebas
    dev_max: float = 1.0                       # simpangan yang memicu pengambilan jalur ulang (m)
    back: float = 2.0                          # panjang pemulihan mundur (m)
    max_back: int = 10
    max_miss: int = 5                          # berapa kali tujuan boleh terlewat


def config(d=None):
    """B5Params dari kamus datar (kunci DWAParams atau B5Params), mis. bagian `b5` di berkas konfigurasi."""
    d = dict(d or {})
    own = {f.name for f in fields(B5Params)} - {"dwa"}
    return B5Params(DWAParams(**{k: v for k, v in d.items() if k not in own}), **{k: v for k, v in d.items() if k in own})


def approach_point(P, gm, goal, d_max):
    """Titik di belakang tujuan sejauh mungkin (<= d_max) dengan garis lurus searah heading yang bebas untuk footprint dan Field D*."""
    s = np.arange(0.0, d_max + 1e-9, P.env.r_m / 2)
    x, y = goal[0] - s * math.cos(goal[2]), goal[1] - s * math.sin(goal[2])
    ok = (clearance(gm, x, y, np.full(len(s), goal[2]), P.env.circle_x, P.env.rho) >= P.env.d_margin) & \
         (gm.distance_at(x, y) >= P.inflation_radius)
    n = len(s) if ok.all() else max(int(np.argmin(ok)), 1)
    return float(x[n - 1]), float(y[n - 1])


def _reference(points, goal, extend):
    """Jalur acuan rapat tiap REF: titik Field D* -> tujuan -> perpanjangan searah heading. -> (xy, s tujuan)."""
    tail = [goal[:2], (goal[0] + extend * math.cos(goal[2]), goal[1] + extend * math.sin(goal[2]))]
    p = np.vstack([points, tail])
    d = np.hypot(*np.diff(p, axis=0).T)
    p = p[np.r_[True, d > 1e-9]]
    s = np.r_[0.0, np.cumsum(np.hypot(*np.diff(p, axis=0).T))]
    q = np.arange(0.0, s[-1] + REF / 2, REF)
    return np.column_stack([np.interp(q, s, p[:, 0]), np.interp(q, s, p[:, 1])]), float(s[-1] - extend)


def follow(P, gm, fd, start, goal, c, v=0.0, kappa=0.0, deadline=None):
    """Jalankan DWA dari start sampai tujuan. -> (segmen, alasan, statistik)."""
    dwa, q, vp = DWA(P, gm, c.dwa), c.dwa, P.vehicle
    pose, segs, L = tuple(float(a) for a in start), [], 0.0
    st = {"siklus": 0, "ambil_ulang": -1, "mundur": 0, "lewat": 0, "panjang_fd": math.nan}
    ref, i, s_goal, l_max = None, 0, 0.0, 0.0
    while True:
        if deadline is not None and time.perf_counter() > deadline:
            return segs, "waktu_habis", st
        if ref is None:
            r = fd.plan(pose)
            if not r.success:
                return segs, "field_dstar:tidak_terhubung", st
            ref, s_goal = _reference(r.points, goal, q.lookahead + 1.0)
            i, st["ambil_ulang"] = 0, st["ambil_ulang"] + 1
            if not l_max:
                l_max, st["panjang_fd"] = 3.0 * r.length + 30.0, r.length + math.hypot(fd.goal[0] - goal[0], fd.goal[1] - goal[1])
        if L > l_max:
            return segs, "batas_panjang", st
        w = ref[i:i + 40]
        d = np.hypot(w[:, 0] - pose[0], w[:, 1] - pose[1])
        i += int(np.argmin(d))
        if i * REF > s_goal + 2 * P.env.r_m:                                # tujuan terlewat tanpa pose yang memenuhi toleransi
            st["lewat"] += 1
            if st["lewat"] > c.max_miss:
                return segs, "pose_tujuan_tidak_tercapai", st
            ref = None
            continue
        if d.min() > c.dev_max and i > 0:
            ref = None
            continue
        st["siklus"] += 1
        carrot = ref[min(i + int(round(q.lookahead / REF)), len(ref) - 1)]
        cmd, sigma = dwa.step(pose, v, kappa, carrot), 1
        if cmd is not None:
            v, kappa = cmd
            ds = v * q.dt
        elif v > 1e-6:                                                      # rem di busur yang sudah terjamin bebas
            v = max(0.0, v - vp.a_dec * q.dt)
            ds = v * q.dt
            if ds < 1e-6:
                continue
        else:
            K = np.linspace(-P.kappa_max, P.kappa_max, 11)
            free = np.minimum(dwa.free_length(pose, K, -1), c.back)
            st["mundur"] += 1
            if free.max() < 0.5 or st["mundur"] > c.max_back:
                return segs, "terjebak", st
            score = dwa.heading(pose, K, free, carrot, -1) + 0.2 * free / c.back
            j = int(np.argmax(np.where(free >= 0.5, score, -np.inf)))
            sigma, ds, kr = -1, float(free[j]), float(K[j])
            segs.append(Segment(*pose, kr, -1, "R", ds))
            pose, L = segs[-1].end(), L + ds
            kappa = kr                                                      # roda boleh dikemudikan saat berhenti: pilih arah maju terbaik
            fwd = dwa.free_length(pose, K)
            kappa = float(K[int(np.argmax(dwa.heading(pose, K, np.minimum(fwd, 1.0), carrot) + 0.2 * fwd / dwa.s[-1]))])
            ref = None
            continue
        # tujuan: titik di busur ini yang memenuhi toleransi pose, dipilih yang posisinya paling dekat
        n = max(1, math.ceil(ds / 0.02))
        s = np.arange(1, n + 1) * (ds / n)
        x, y, th = (a[0] for a in arcs(pose, np.array([kappa]), s, sigma))
        e = np.hypot(x - goal[0], y - goal[1])
        ok = (e <= P.env.r_m) & (np.abs((th - goal[2] + math.pi) % (2 * math.pi) - math.pi) <= P.search.eps_theta)
        if ok.any():
            j = int(np.argmin(np.where(ok, e, np.inf)))
            if j < n - 1 or e[j] < 0.02 or st.get("dekat", math.inf) <= e[j]:
                segs.append(Segment(*pose, kappa, 1, "F", float(s[j])))
                return segs, "ok", st
            st["dekat"] = float(e[j])                                       # masih mendekat: teruskan satu siklus lagi
        elif "dekat" in st:                                                 # siklus lalu memenuhi, siklus ini tidak lagi
            return segs, "ok", st
        segs.append(Segment(*pose, kappa, 1, "F", ds))
        pose, L = segs[-1].end(), L + ds


def run(P, gm, start, goal, c=B5Params(), fd=None, v=0.0, kappa=0.0, deadline=None):
    """fd: FieldDStar yang sudah ada (perencanaan ulang inkremental, peta sudah di-update). -> PlanResult.
    t_search = Field D* pertama (perintah gerak pertama sudah bisa keluar), t_pso = simulasi DWA + validasi."""
    t0 = time.perf_counter()
    if fd is None:
        fd = FieldDStar(gm, P.inflation_radius, approach_point(P, gm, goal, c.approach))
    first = fd.plan(start)
    t1 = time.perf_counter()
    out = PlanResult("HOLD", t_search=t1 - t0)
    out.fd = {"expansions": first.expansions, "length": first.length + math.hypot(fd.goal[0] - goal[0], fd.goal[1] - goal[1]),
              "points": first.points}
    segs, why, st = follow(P, gm, fd, start, goal, c, v, kappa, deadline)
    out.dwa = st
    if segs:
        out.g = from_segments(segs, P, gm.version)
    if why == "ok":
        val = validate(out.g, P, gm)
        out.validation["G"] = val
        if val.ok:
            out.status, out.path, out.chosen = "OK", out.g, "G"
        else:
            why = "validator_rejected_all"
    out.reason = why
    out.t_total = time.perf_counter() - t0
    out.t_pso = out.t_total - out.t_search
    return out
