"""B5: Field D* (global) + DWA (lokal), implementasi sendiri.

Field D* pada peta terinflasi rho + d_margin = 1.19 m (sama dengan uji footprint DWA; 1.03 m bila tidak terhubung) memberi jalur acuan ke titik pendekatan di belakang tujuan, dilanjutkan garis lurus searah heading
tujuan. Setelah titik pendekatan tercapai, acuannya garis itu saja (tahap merapat). DWA dijalankan dari pose awal sampai tujuan; lintasan yang ditempuh (busur per siklus) menjadi jalur dan melewati pembentuk jalur serta
validator yang sama dengan metode lain. Bila menyimpang > dev_max atau melewati tujuan, jalur acuan diambil ulang dari pose terkini.
Pemulihan mundur (seperti recovery pada navigasi ROS) dipakai bila tidak ada kecepatan maju yang layak saat diam, bila tidak ada kemajuan selama
`stall` meter (mengorbit): busur mundur yang paling mengarahkan hidung ke titik pandu; bila terjebak lagi di tempat yang
sama, jarak digandakan dan lintasan yang baru ditempuh disusuri balik. Bila tujuan terlewat, DWA mundur menyusuri garis tujuan lalu mencoba lagi.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, fields, replace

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
    soft_w: float = 2.0                        # bobot biaya sel berjarak d_margin..d_safe pada Field D* (0 = biner)
    back: float = 2.0                          # panjang pemulihan mundur pertama (m)
    max_back: int = 10
    stall: float = 12.0                        # jarak tempuh tanpa kemajuan yang dianggap osilasi (m)
    max_miss: int = 5                          # berapa kali tujuan boleh terlewat


def config(d=None):
    """B5Params dari kamus datar (kunci DWAParams atau B5Params), mis. bagian `b5` di berkas konfigurasi."""
    d = dict(d or {})
    own = {f.name for f in fields(B5Params)} - {"dwa"}
    return B5Params(DWAParams(**{k: v for k, v in d.items() if k not in own}), **{k: v for k, v in d.items() if k in own})


def approach_point(P, gm, goal, d_max, radius):
    """Titik di belakang tujuan sejauh mungkin (<= d_max) dengan garis lurus searah heading yang bebas untuk footprint dan Field D*."""
    s = np.arange(0.0, d_max + 1e-9, P.env.r_m / 2)
    x, y = goal[0] - s * math.cos(goal[2]), goal[1] - s * math.sin(goal[2])
    ok = (clearance(gm, x, y, np.full(len(s), goal[2]), P.env.circle_x, P.env.rho) >= P.env.d_margin) & \
         (gm.distance_at(x, y) >= radius)
    n = len(s) if ok.all() else max(int(np.argmin(ok)), 1)
    return float(x[n - 1]), float(y[n - 1])


def global_layer(P, gm, start, goal, c):
    """Field D* ke titik pendekatan pada inflasi footprint; bila tidak terhubung, inflasi setengah lebar bodi. -> (FieldDStar, hasil)."""
    for radius in (P.env.rho + P.env.d_margin, P.inflation_radius):
        fd = FieldDStar(gm, radius, approach_point(P, gm, goal, c.approach, radius), soft=(P.env.d_safe - P.env.d_margin, c.soft_w))
        first = fd.plan(start)
        if first.success:
            break
    return fd, first


def _reference(points, goal, extend):
    """Jalur acuan rapat tiap REF: titik Field D* -> tujuan -> perpanjangan searah heading. -> (xy, s tujuan)."""
    tail = [goal[:2], (goal[0] + extend * math.cos(goal[2]), goal[1] + extend * math.sin(goal[2]))]
    p = np.vstack([points, tail])
    d = np.hypot(*np.diff(p, axis=0).T)
    p = p[np.r_[True, d > 1e-9]]
    s = np.r_[0.0, np.cumsum(np.hypot(*np.diff(p, axis=0).T))]
    q = np.arange(0.0, s[-1] + REF / 2, REF)
    return np.column_stack([np.interp(q, s, p[:, 0]), np.interp(q, s, p[:, 1])]), float(s[-1] - extend)


class Backup:
    """Jarak pemulihan mundur: base, digandakan tiap kali terjebak lagi dalam radius near dari tempat terjebak terakhir."""
    def __init__(self, base, near=1.5):
        self.base, self.near, self.last, self.d = base, near, None, base

    def distance(self, xy):
        same = self.last is not None and math.hypot(xy[0] - self.last[0], xy[1] - self.last[1]) < self.near
        self.d = 2 * self.d if same else self.base
        self.last = xy
        return self.d


def retrace(trail, dist):
    """Susuri balik lintasan maju `trail` sejauh dist. -> (segmen mundur, sisa jarak yang tidak tersedia)."""
    out = []
    for q in reversed(trail):
        if dist <= 1e-9:
            break
        n = min(q.length, dist)
        out.append(Segment(*q.end(), q.kappa, -1, "R", n))
        dist -= n
    return out, dist


class _Follower:
    """DWA dari start sampai tujuan; segmen yang ditempuh terkumpul di segs."""

    def __init__(self, P, gm, fd, start, goal, c, v, kappa):
        self.P, self.fd, self.goal, self.c, self.v, self.kappa = P, fd, goal, c, v, kappa
        self.dwa, self.pose = DWA(P, gm, c.dwa), tuple(float(a) for a in start)
        self.segs, self.trail, self.L = [], [], 0.0                          # trail: lintasan maju yang bisa disusuri balik dari pose sekarang
        self.backup, self.near, self.dock = Backup(c.back), math.inf, False
        self.st = {"siklus": 0, "ambil_ulang": -1, "mundur": 0, "lewat": 0, "osilasi": 0, "panjang_fd": math.nan}

    def replan(self):
        """Jalur acuan baru: Field D* dari pose sekarang, atau garis heading tujuan pada tahap merapat."""
        if self.dock:
            t, back = self.goal[2], 4 * self.c.approach
            head = (self.goal[0] - back * math.cos(t), self.goal[1] - back * math.sin(t))
            self.ref, self.s_goal = _reference(np.array([head]), self.goal, self.c.dwa.lookahead + 1.0)
            self.i = int(np.argmin(np.hypot(self.ref[:, 0] - self.pose[0], self.ref[:, 1] - self.pose[1])))
            return True
        r = self.fd.plan(self.pose)
        if not r.success:
            return False
        if self.st["ambil_ulang"] < 0:
            a, g = self.fd.goal, self.goal
            self.l_max, self.st["panjang_fd"] = 3.0 * r.length + 60.0, r.length + math.hypot(a[0] - g[0], a[1] - g[1])
        self.ref, self.s_goal = _reference(r.points, self.goal, self.c.dwa.lookahead + 1.0)
        self.i, self.i_dock = 0, int(r.length / REF)
        self.st["ambil_ulang"] += 1
        return True

    def recover(self, carrot):
        """Pemulihan mundur dari keadaan diam. False bila tidak ada ruang atau jatah habis."""
        dwa, P, back = self.dwa, self.P, []
        self.st["mundur"] += 1
        left = self.backup.distance(self.pose[:2])
        K = np.linspace(-P.kappa_max, P.kappa_max, 11)
        if left > self.c.back + 1e-9 and self.trail:                         # terjebak di tempat yang sama: susuri balik
            back, left = retrace(self.trail, left)
            cut, n = self.trail[-len(back)], len(back)
            self.trail = self.trail[:-n]
            if cut.length - back[-1].length > 1e-9:
                self.trail.append(replace(cut, length=cut.length - back[-1].length))
        pose = back[-1].end() if back else self.pose
        while left > 1e-9:
            free = np.minimum(dwa.free_length(pose, K, -1), min(left, dwa.s[-1]))
            score = dwa.heading(pose, K, free, carrot, -1) + 0.2 * free / self.c.back
            j = int(np.argmax(np.where(free >= 0.5, score, -np.inf)))
            if free[j] < 0.5:
                break
            back.append(Segment(*pose, float(K[j]), -1, "R", float(free[j])))
            pose, left, self.trail = back[-1].end(), left - float(free[j]), []
        if not back or self.st["mundur"] > self.c.max_back:
            return False
        self.segs += back
        self.pose, self.L = back[-1].end(), self.L + sum(q.length for q in back)
        self.kappa = self.aim(carrot)
        self.best, self.L_best = math.inf, self.L
        return True

    def aim(self, carrot):
        """Kelengkungan maju terbaik dari keadaan diam (roda boleh dikemudikan saat berhenti)."""
        K = np.linspace(-self.P.kappa_max, self.P.kappa_max, 11)
        free = self.dwa.free_length(self.pose, K)
        return float(K[int(np.argmax(self.dwa.heading(self.pose, K, np.minimum(free, 1.0), carrot) + 0.2 * free / self.dwa.s[-1]))])

    def arrive(self, ds):
        """Panjang busur siklus ini sampai pose tujuan (posisi terdekat dalam toleransi), atau None bila belum tiba / masih mendekat."""
        n = max(1, math.ceil(ds / 0.02))
        s = np.arange(1, n + 1) * (ds / n)
        x, y, th = (a[0] for a in arcs(self.pose, np.array([self.kappa]), s))
        e = np.hypot(x - self.goal[0], y - self.goal[1])
        ok = (e <= self.P.env.r_m) & (np.abs((th - self.goal[2] + math.pi) % (2 * math.pi) - math.pi) <= self.P.search.eps_theta)
        if not ok.any():
            return 0.0 if self.near < math.inf else None                    # siklus lalu memenuhi, siklus ini tidak lagi
        j = int(np.argmin(np.where(ok, e, np.inf)))
        if j < n - 1 or e[j] < 0.02 or self.near <= e[j]:
            return float(s[j])
        self.near = float(e[j])
        return None

    def move(self, ds):
        self.segs.append(Segment(*self.pose, self.kappa, self.sigma, "F" if self.sigma > 0 else "R", ds))
        self.trail = self.trail + [self.segs[-1]] if self.sigma > 0 else []
        self.pose, self.L = self.segs[-1].end(), self.L + ds

    def run(self, deadline=None):
        """-> alasan berhenti ('ok' bila pose tujuan tercapai)."""
        q, c, a_dt, look = self.c.dwa, self.c, self.P.vehicle.a_dec * self.c.dwa.dt, int(round(self.c.dwa.lookahead / REF))
        self.ref, self.best, self.L_best, self.sigma = None, math.inf, 0.0, 1
        halt = None                                                         # alasan mengerem: "osilasi", "lewat", "cukup" (selesai mundur)
        while True:
            if deadline is not None and time.perf_counter() > deadline:
                return "waktu_habis"
            if self.ref is None and not self.replan():
                return "field_dstar:tidak_terhubung"
            if self.L > self.l_max:
                return "batas_panjang"
            j0 = max(self.i - 20, 0) if self.sigma < 0 else self.i
            w = self.ref[j0:self.i + 40]
            d = np.hypot(w[:, 0] - self.pose[0], w[:, 1] - self.pose[1])
            self.i = j0 + int(np.argmin(d))
            rem = self.s_goal - self.i * REF
            if halt is None and self.sigma < 0:
                halt = "cukup" if rem >= c.approach else None
            elif halt is None:
                if not self.dock and self.i >= self.i_dock and d.min() <= c.dev_max:
                    self.dock, self.ref = True, None
                    continue
                if rem < -2 * self.P.env.r_m:                               # tujuan terlewat tanpa pose yang memenuhi toleransi
                    self.st["lewat"] += 1
                    if self.st["lewat"] > c.max_miss:
                        return "pose_tujuan_tidak_tercapai"
                    halt = "lewat"
                elif d.min() > (2 * self.P.vehicle.R_min if self.dock else c.dev_max) and self.i > 0:
                    self.ref, self.dock = None, False
                    continue
                elif rem < self.best - 0.2:
                    self.best, self.L_best = rem, self.L
                elif self.L - self.L_best > c.stall:
                    self.st["osilasi"] += 1
                    halt = "osilasi"
            self.st["siklus"] += 1
            carrot = self.ref[min(max(self.i + self.sigma * look, 0), len(self.ref) - 1)]
            cmd = None if halt else self.dwa.step(self.pose, self.v, self.kappa, carrot, self.sigma)
            if cmd is not None:
                self.v, self.kappa = cmd
            elif self.v > a_dt + 1e-9:                                      # rem di busur yang sudah terjamin bebas
                self.v -= a_dt
            else:                                                           # diam
                self.v, self.near, self.best, self.L_best = 0.0, math.inf, math.inf, self.L
                if self.sigma < 0:                                          # selesai mundur (atau mundur tertahan): maju lagi
                    self.sigma, self.kappa, halt = 1, self.aim(self.ref[min(self.i + look, len(self.ref) - 1)]), None
                    continue
                if halt == "lewat" and self.dock:
                    self.st["mundur"] += 1
                    self.sigma, self.kappa, halt = -1, 0.0, None
                    if self.dwa.free_length(self.pose, np.zeros(1), -1)[0] >= 0.5:
                        continue
                    self.sigma = 1
                if halt:                                                    # arahkan ke jalur dari pose henti, bukan ke jalur lama
                    if not self.replan():
                        return "field_dstar:tidak_terhubung"
                    carrot = self.ref[min(self.i + look, len(self.ref) - 1)]
                self.ref, halt = None, None
                if not self.recover(carrot):
                    return "terjebak"
                continue
            ds = self.v * q.dt
            hit = self.arrive(ds) if self.sigma > 0 else None
            if hit is not None:
                if hit > 0:
                    self.move(hit)
                return "ok"
            self.move(ds)


def run(P, gm, start, goal, c=B5Params(), fd=None, v=0.0, kappa=0.0, deadline=None):
    """fd: FieldDStar yang sudah ada (perencanaan ulang inkremental, peta sudah di-update). -> PlanResult.
    t_search = Field D* pertama (perintah gerak pertama sudah bisa keluar), t_pso = simulasi DWA + validasi."""
    t0 = time.perf_counter()
    if fd is None:
        fd, first = global_layer(P, gm, start, goal, c)
    else:
        first = fd.plan(start)
        if not first.success:                                               # titik pendekatan atau celah pohon lama tertutup: bangun ulang
            fd, first = global_layer(P, gm, start, goal, c)
    t1 = time.perf_counter()
    out = PlanResult("HOLD", t_search=t1 - t0)
    out.fd = {"expansions": first.expansions, "length": first.length + math.hypot(fd.goal[0] - goal[0], fd.goal[1] - goal[1]),
              "points": first.points}
    f = _Follower(P, gm, fd, start, goal, c, v, kappa)
    why = f.run(deadline)
    out.dwa = f.st
    if f.segs:
        out.g = from_segments(f.segs, P, gm.version)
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
