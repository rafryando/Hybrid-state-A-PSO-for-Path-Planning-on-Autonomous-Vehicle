"""Pemutaran visual kendaraan di jalur terkirim (hanya animasi antarmuka, bukan keluaran perencana).

Jalur adalah geometri tanpa waktu. Modul ini menambahkan waktu simulasi untuk ditonton: laju u yang
dipilih pengguna, percepatan terbatas, berhenti dan memutar roda di tanda henti, dan pengereman HOLD.
Simulator evaluasi (hapso/replan/sim.py) tidak memakai modul ini.
"""
from __future__ import annotations

import math
from bisect import bisect_right
from dataclasses import dataclass
from pathlib import Path as FilePath

import numpy as np
import yaml

CONFIG = FilePath(__file__).resolve().parents[2] / "configs" / "playback.yaml"

DRIVE, TURN, HELD, ARRIVED = "jalan", "putar_roda", "tertahan", "tiba"
YAW, STEER, STOP, GOAL = 1, 2, 3, 4
REASONS = {YAW: "dibatasi laju yaw", STEER: "dibatasi laju putar roda", STOP: "mendekati titik henti",
           GOAL: "mendekati tujuan"}
STEP = 0.005            # s, langkah integrasi
S_EPS = 1e-12           # m, dianggap sudah sampai di tanda henti
U_FAST = 1e3            # m/s, "tanpa batas"


@dataclass(frozen=True)
class PlaybackParams:
    u_min: float
    u_default: float
    a_max: float
    factors: tuple
    factor_default: float
    dt_max: float
    queue_margin: float
    frame_ms: int
    view_follow_m: float


def load_playback_params(path=CONFIG) -> PlaybackParams:
    d = yaml.safe_load(FilePath(path).read_text(encoding="utf-8"))
    return PlaybackParams(**{**d, "factors": tuple(float(f) for f in d["factors"]), "factor_default": float(d["factor_default"])})


def _boundaries(path, dd):
    """Pasangan sampel (k, k+1) yang diperiksa per primitif oleh validator: batas primitif dan sambungan."""
    seg = np.full(len(path), -1) if path.seg is None else np.asarray(path.seg)
    joint = np.zeros(len(path) - 1, bool) if path.joint is None else np.asarray(path.joint)[1:]
    prim = (seg[1:] >= 0) & (seg[:-1] >= 0)
    return ((prim & (np.diff(seg) != 0)) | joint) & ~path.stop[1:] & (dd > 0)


def steer_limit(path, P):
    """Laju maksimum (m/s) tiap sampel agar roda sanggup berputar, dengan aturan yang sama dengan
    hapso/path/validator.py: bagian spline per sampel, sedangkan lompatan di batas primitif dan sambungan
    disebar sepanjang satu primitif (s_p). Pasangan yang berakhir di tanda henti tidak dibatasi."""
    n, rate = len(path), P.vehicle.delta_dot_max
    lim = np.full(n, U_FAST)
    if n < 2:
        return lim
    dd = np.abs(np.diff(path.delta, axis=0)).max(axis=1)
    ds = np.maximum(np.diff(path.s), 1e-9)
    edge = _boundaries(path, dd)
    inner = np.flatnonzero(~edge & ~path.stop[1:] & (dd > 1e-12))
    v = rate * ds[inner] / dd[inner]
    np.minimum.at(lim, inner, v)
    np.minimum.at(lim, inner + 1, v)
    for i in np.flatnonzero(edge):
        a, b = i, int(np.searchsorted(path.s, path.s[i] + P.s_p - 1e-9))
        lim[a:b + 1] = np.minimum(lim[a:b + 1], rate * P.s_p / dd[i])
    return lim


class Playback:
    """Kendaraan pada satu jalur: posisi s, laju u, dan sudut roda sebagai fungsi waktu simulasi."""

    def __init__(self, P, path, prm: PlaybackParams, u_set=None, limit=True):
        self.P, self.prm = P, prm
        self.u_set = prm.u_default if u_set is None else u_set
        self.limit = limit
        self.u, self.base, self.holding, self._trail = 0.0, 0.0, False, []
        self._cause = None
        self._load(path)
        self.s, self.phase = 0.0, DRIVE
        self._delta = self._out[0].copy()

    # ------------------------------------------------------------ persiapan jalur
    def _load(self, path):
        P = self.P
        self.path = path
        self._s = [float(v) for v in path.s]
        self._stops = [int(k) for k in np.flatnonzero(path.stop) if k > 0]
        n = len(path)
        if n - 1 not in self._stops:
            self._stops.append(n - 1)
        # batas laju dengan sapuan mundur: laju selalu bisa diturunkan tepat waktu dengan a_max
        yaw = P.vehicle.r_max / np.maximum(np.abs(path.kappa), 1e-9)
        steer = steer_limit(path, P)
        v2 = np.minimum(np.minimum(yaw, steer), U_FAST) ** 2
        cause = np.where(yaw <= steer, YAW, STEER)
        ds = np.diff(path.s)
        for i in range(n - 2, -1, -1):
            reach = v2[i + 1] + 2 * self.prm.a_max * ds[i]
            if reach < v2[i]:
                v2[i], cause[i] = reach, cause[i + 1]
        self._v2, self._why = v2.tolist(), cause.tolist()
        self._wheel_table(path)

    def _wheel_table(self, path):
        """Sudut roda saat masuk (_in) dan keluar (_out) tiap sampel. Berbeda hanya di tanda henti;
        lompatan di sambungan dihabiskan bertahap sepanjang s_p."""
        d_in, d_out = path.delta.copy(), path.delta.copy()
        n = len(path)
        stops = [k for k in self._stops if k < n - 1]
        for k in stops:
            d_in[k] = path.delta[k - 1]
            if not path.stop[k + 1] and np.abs(path.delta[k + 1] - path.delta[k]).max() > self.P.steer_step_max:
                d_out[k] = path.delta[k + 1]
        if n > 1:
            dd = np.abs(np.diff(path.delta, axis=0)).max(axis=1)
            for i in np.flatnonzero(_boundaries(path, dd)):
                end = path.s[i] + self.P.s_p
                nxt = next((k for k in self._stops if k > i), n - 1)
                length = max(min(end, path.s[nxt]) - path.s[i], 1e-9)
                j = np.arange(i + 1, nxt + 1)
                w = np.clip(1.0 - (path.s[j] - path.s[i]) / length, 0.0, 1.0)[:, None] * (path.delta[i] - path.delta[i + 1])
                d_in[j] += w
                d_out[j[:-1]] += w[:-1]
        self._in, self._out = d_in, d_out

    # ------------------------------------------------------------ pembacaan keadaan
    def _cell(self, s=None):
        s = self.s if s is None else s
        i = min(max(bisect_right(self._s, s) - 1, 0), max(len(self._s) - 2, 0))
        if len(self._s) < 2:
            return 0, 0, 0.0
        span = self._s[i + 1] - self._s[i]
        return i, i + 1, 0.0 if span <= 0 else min(max((s - self._s[i]) / span, 0.0), 1.0)

    def pose(self):
        """(x, y, theta) terinterpolasi; theta dari data jalur lewat selisih sudut terpendek."""
        p = self.path
        i, j, f = self._cell()
        x = p.x[i] + f * (p.x[j] - p.x[i])
        y = p.y[i] + f * (p.y[j] - p.y[i])
        th = p.theta[i] + f * math.remainder(float(p.theta[j] - p.theta[i]), 2 * math.pi)
        return float(x), float(y), math.remainder(float(th), 2 * math.pi)

    def wheels(self):
        """Sudut empat roda (rad) yang sedang tergambar."""
        return self._delta.copy()

    @property
    def standing(self):
        return self.phase != DRIVE

    @property
    def travelled(self):
        """Jarak yang sudah ditempuh sejak awal rute, termasuk di jalur sebelum perencanaan ulang."""
        return self.base + self.s

    @property
    def total(self):
        return self.base + self._s[-1]

    def reason(self):
        """Penyebab laju di bawah u yang dipilih, atau None."""
        return REASONS.get(self._cause)

    def trail(self):
        """Titik jalur yang sudah dilalui sampai posisi sekarang."""
        i = self._cell()[0]
        x, y, _ = self.pose()
        xs = [a for a, _ in self._trail] + [self.path.x[:i + 1], [x]]
        ys = [b for _, b in self._trail] + [self.path.y[:i + 1], [y]]
        return np.concatenate(xs), np.concatenate(ys)

    def ahead(self):
        """Titik jalur yang belum dilalui, mulai dari posisi sekarang."""
        j = self._cell()[1]
        x, y, _ = self.pose()
        return np.r_[x, self.path.x[j:]], np.r_[y, self.path.y[j:]]

    # ------------------------------------------------------------ kejadian
    def hold(self):
        """HOLD: rem dengan a_dec dari laju sekarang sampai berhenti di jalur lama."""
        self.holding = True
        if self.phase == TURN or (self.phase == DRIVE and self.u == 0.0):
            self.phase, self.u = HELD, 0.0

    def set_path(self, path, offset=0.0):
        """Ganti jalur. offset = s pada jalur lama yang menjadi s = 0 di jalur baru (titik deteksi k_c),
        sehingga posisi tidak melompat."""
        i = bisect_right(self._s, offset) - 1
        if offset > 0:
            self._trail.append((self.path.x[:i + 1], self.path.y[:i + 1]))
        self.base += offset
        s = max(self.s - offset, 0.0)
        self._load(path)
        self.s, self.holding, self._cause = min(s, self._s[-1]), False, None
        self.phase = DRIVE
        if self.u < 1e-3:
            i, j, f = self._cell()
            target = self._out[i] + f * (self._in[j] - self._out[i])
            self.u = 0.0
            if np.abs(target - self._delta).max() > math.radians(0.5):
                self.phase, self._target = TURN, target.copy()

    # ------------------------------------------------------------ gerak
    def advance(self, dt):
        """Maju dt detik waktu simulasi."""
        while dt > 1e-12 and self.phase in (DRIVE, TURN):
            if self.phase == TURN:
                dt -= self._turn(dt)
            else:
                h = min(dt, STEP)
                self._drive(h)
                dt -= h

    def _turn(self, dt):
        diff = self._target - self._delta
        rate = self.P.vehicle.delta_dot_max
        need = float(np.abs(diff).max()) / rate
        if need <= dt:
            self._delta, self.phase, self._cause = self._target.copy(), DRIVE, None
            return need
        self._delta += np.clip(diff, -rate * dt, rate * dt)
        return dt

    def _next_stop(self):
        for k in self._stops:
            if self._s[k] > self.s + 1e-9:
                return k
        return len(self._s) - 1

    def _drive(self, h):
        a, u = self.prm.a_max, self.u
        k = self._next_stop()
        d = self._s[k] - self.s
        # laju terbesar yang masih bisa berhenti tepat di tanda henti dengan perlambatan a
        q = (a * h / 2) ** 2 + 2 * a * d - a * h * u
        u_stop = -a * h / 2 + math.sqrt(q) if q > 0 else 0.0
        u_stop = max(u_stop, 0.0)
        cause = None
        if self.holding:
            free = u - self.P.vehicle.a_dec * h
        else:
            want = self.u_set
            if self.limit:
                i, j, f = self._cell(self.s + u * h)
                lim = math.sqrt(self._v2[i] + f * (self._v2[j] - self._v2[i]))
                if lim < want:
                    want, cause = lim, self._why[j]
            free = min(u + a * h, want) if want >= u else max(u - a * h, want)
            if cause is not None and u + a * h < want:
                cause = None                                       # masih menambah laju, belum mencapai batas
        if u_stop < free - 1e-12:
            free, cause = u_stop, GOAL if k == len(self._s) - 1 else STOP
        new = max(free, 0.0)
        self.s = min(self.s + (u + new) / 2 * h, self._s[k])
        self.u, self._cause = new, None if self.holding else cause
        left = self._s[k] - self.s
        if left < S_EPS or (new == 0.0 and left < a * STEP ** 2):
            self._reach(k)
        else:
            i, j, f = self._cell()
            self._delta = self._out[i] + f * (self._in[j] - self._out[i])
            if self.holding and new == 0.0:
                self.phase = HELD

    def _reach(self, k):
        self.s, self.u, self._cause = self._s[k], 0.0, None
        self._delta = self._in[k].copy()
        if k == len(self._s) - 1:
            self.phase = ARRIVED
        elif self.holding:
            self.phase = HELD
        else:
            self.phase, self._target = TURN, self._out[k].copy()


class SimClock:
    """Jam simulasi = waktu nyata x faktor putar. Selama perencanaan ulang belum selesai, jam tidak boleh
    melewati t_deteksi + t_lat + waktu hitung nyata yang sudah berlalu, karena t_rep belum diketahui."""

    def __init__(self, P, prm: PlaybackParams):
        self.t_lat, self.prm = P.replan.t_lat, prm
        self.t, self.factor = 0.0, prm.factor_default
        self.t_detect = self.apply_at = self._real0 = None

    @property
    def pending(self):
        return self.t_detect is not None

    def begin(self, now):
        """Rintangan terdeteksi (atau kendaraan berhenti untuk R8); perhitungan dimulai."""
        self.t_detect, self._real0, self.apply_at = self.t, now, None

    def result(self, t_rep):
        self.apply_at = self.t_detect + self.t_lat + t_rep

    def due(self):
        return self.apply_at is not None and self.t >= self.apply_at - 1e-9

    def finish(self):
        self.t_detect = self.apply_at = self._real0 = None

    def grant(self, dt_real, now):
        """Waktu simulasi yang boleh dijalankan untuk interval nyata dt_real."""
        dt = min(dt_real, self.prm.dt_max) * self.factor
        if self.pending:
            cap = self.apply_at
            if cap is None:
                cap = self.t_detect + self.t_lat + max(now - self._real0 - self.prm.queue_margin, 0.0)
            dt = min(dt, max(cap - self.t, 0.0))
        self.t += dt
        return dt
