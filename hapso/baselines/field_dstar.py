"""Field D* (Ferguson & Stentz 2006): D* Lite dengan biaya interpolasi linear di tepi sel, implementasi sendiri.

Simpul = sudut sel, biaya di sel: 1 bebas, 1 + bobot x kedekatan di dalam jangkauan `soft`, tak hingga bila EDT < radius inflasi. Pencarian mundur dari tujuan, inkremental:
update() setelah peta berubah, plan() dari posisi mana pun. Versi optimasi makalah: saat g(s) turun, hanya dua tepi tetangga yang
memuat s dievaluasi; saat g(s) naik, hanya tetangga yang bertumpu pada s dihitung ulang penuh.
Heuristik = jarak Euclid / sqrt(2). Euclid penuh tidak konsisten di sini: rhs(s) bergantung pada g(s1) hanya bila f = g(s1) - g(s2)
< 1/sqrt(2), dan di situ rhs(s) - g(s1) = sqrt(1 - f^2) >= 1/sqrt(2); rhs(s) - g(s2) >= 1 sedangkan h bisa berubah sqrt(2).
Satuan di dalam kelas = sel; keluaran dalam meter.
"""
from __future__ import annotations

import heapq
import math
import time
from dataclasses import dataclass, field

import numpy as np

INF, SQ2, EPS = math.inf, math.sqrt(2.0), 1e-9
# tetangga berlawanan arah jarum jam (dr, dc); genap = ortogonal, ganjil = diagonal
NBR = [(0, 1), (1, 1), (1, 0), (1, -1), (0, -1), (-1, -1), (-1, 0), (-1, 1)]


def edge_cost(c, b, g1, g2):
    """Biaya minimum dari simpul s ke tepi (s1 ortogonal, s2 diagonal). c = sel s-s1-s2, b = sel di seberang tepi s-s1."""
    m = c if c < b else b
    if m == INF:
        return INF
    if g1 <= g2:
        return m + g1
    if c == INF:
        return b + g1
    f = g1 - g2
    if f <= b:
        if c <= f:
            return c * SQ2 + g2
        y = min(f / math.sqrt(c * c - f * f), 1.0)
        return c * math.sqrt(1.0 + y * y) + f * (1.0 - y) + g2
    if c <= b:
        return c * SQ2 + g2
    x = 1.0 - min(b / math.sqrt(c * c - b * b), 1.0)
    return c * math.sqrt(1.0 + (1.0 - x) ** 2) + b * x + g2


@dataclass
class FDResult:
    success: bool
    points: np.ndarray = field(default_factory=lambda: np.empty((0, 2)))
    length: float = INF
    value: float = INF            # biaya batas atas dari posisi awal lewat sudut selnya (m)
    expansions: int = 0
    time: float = 0.0


class FieldDStar:
    def __init__(self, gm, radius, goal, soft=None, h_scale=1.0 / SQ2):
        self.gm, self.radius, self.soft, self.hs = gm, radius, soft, h_scale
        h, w = gm.shape
        self.W = W = w + 3                                        # satu cincin tertutup di sekeliling peta
        n = W * (h + 3)
        self.g, self.rhs, self.key = [INF] * n, [INF] * n, [None] * n
        self.back = [-1] * n                                      # tepi yang memberi rhs (-1: langsung ke tujuan)
        self.base, self.heap, self.km, self.last = {}, [], 0.0, None
        off = [dr * W + dc for dr, dc in NBR]
        quad = [0, -1, -W - 1, -W]                                # sel yang memuat simpul n, per kuadran
        self.off = off
        self.edges = []                                           # (s1, s2, sel c, sel b) relatif simpul
        for e in range(8):
            q = e // 2
            if e % 2 == 0:
                self.edges.append((off[e], off[e + 1], quad[q], quad[(q - 1) % 4]))
            else:
                self.edges.append((off[(e + 1) % 8], off[e], quad[q], quad[(q + 1) % 4]))
        self.C = self._costs()
        self.cost = self.C.tolist()
        self.goal = (float(goal[0]), float(goal[1]))
        gx, gy = self._cell(*self.goal)
        r, c = int(math.floor(gy)), int(math.floor(gx))
        self.goal_cell = (r + 1) * W + c + 1
        self.goal_xy = (gx, gy)
        for dr, dc in ((0, 0), (0, 1), (1, 0), (1, 1)):
            self.base[(r + dr + 1) * W + c + dc + 1] = math.hypot(r + dr - gy, c + dc - gx)
        self.sx, self.sy = gx, gy
        for k in self.base:
            self._refresh(k)

    # ---------------------------------------------------------------- peta
    def _cell(self, x, y):
        """Koordinat kontinu dalam satuan sel."""
        return (x - self.gm.origin[0]) / self.gm.resolution, (y - self.gm.origin[1]) / self.gm.resolution

    def _costs(self):
        c = np.where(self.gm.inflated_free(self.radius), 1.0, INF)
        if self.soft is not None and self.soft[1] > 0:
            rng, w = self.soft
            c = c + w * np.clip((self.radius + rng - self.gm.edt()) / rng, 0.0, 1.0)
        return np.pad(c, ((1, 2), (1, 2)), constant_values=INF).ravel()

    def update(self):
        """Peta berubah: biaya sel diperbarui dan simpul sudutnya dihitung ulang. -> jumlah sel berubah."""
        C = self._costs()
        ch = np.flatnonzero(C != self.C)
        self.C = C
        for c in ch.tolist():
            self.cost[c] = float(C[c])
        W = self.W
        near = [ch, ch + 1, ch + W, ch + W + 1]
        if self.goal_cell in ch:
            near.append(np.array(list(self.base)))
        for k in np.unique(np.concatenate(near)).tolist():
            self._refresh(k)
        return len(ch)

    # ----------------------------------------------------------- D* Lite
    def _refresh(self, n):
        """rhs(n) dihitung penuh atas 8 tepi, lalu antrean diperbarui."""
        g, cost = self.g, self.cost
        best, arg = INF, -1
        b = self.base.get(n)
        if b is not None and self.cost[self.goal_cell] < INF:
            best = b * self.cost[self.goal_cell]
        for e, (s1, s2, c, o) in enumerate(self.edges):
            v = edge_cost(cost[n + c], cost[n + o], g[n + s1], g[n + s2])
            if v < best:
                best, arg = v, e
        self.rhs[n], self.back[n] = best, arg
        self._queue(n)

    def _calc_key(self, n):
        m = min(self.g[n], self.rhs[n])
        r, c = divmod(n, self.W)
        return (m + self.hs * math.hypot(c - 1 - self.sx, r - 1 - self.sy) + self.km, m)

    def _queue(self, n):
        if self.g[n] != self.rhs[n]:
            k = self._calc_key(n)
            if self.key[n] != k:
                self.key[n] = k
                heapq.heappush(self.heap, (*k, n))
        else:
            self.key[n] = None

    def _corners(self):
        """Sudut sel bebas yang memuat posisi awal, dengan biaya ke sana."""
        out = {}
        for q in self._cells_at(self.sx, self.sy):
            for k in (q, q + 1, q + self.W, q + self.W + 1):
                r, c = divmod(k, self.W)
                out[k] = min(out.get(k, INF), self.cost[q] * math.hypot(c - 1 - self.sx, r - 1 - self.sy))
        return out

    def _cells_at(self, x, y):
        """Indeks sel bebas yang memuat titik (tertutup: titik di tepi termasuk kedua sel)."""
        cs = {math.floor(x + 1e-7), math.floor(x - 1e-7)}
        rs = {math.floor(y + 1e-7), math.floor(y - 1e-7)}
        return [k for k in ((r + 1) * self.W + c + 1 for r in rs for c in cs) if self.cost[k] < INF]

    def _search(self):
        g, rhs, key, cost, heap, edges, off = self.g, self.rhs, self.key, self.cost, self.heap, self.edges, self.off
        corners = self._corners()
        if not corners:
            return INF, 0
        n_exp = 0
        while True:
            while heap and key[heap[0][2]] != heap[0][:2]:
                heapq.heappop(heap)                               # entri usang
            v = min(d + g[k] for k, d in corners.items())
            if not heap or heap[0][0] > v + self.km + EPS:
                return v, n_exp
            k1, k2, n = heapq.heappop(heap)
            new = self._calc_key(n)
            if (k1, k2) < new:                                    # posisi awal sudah bergeser (km)
                key[n] = new
                heapq.heappush(heap, (*new, n))
                continue
            key[n] = None
            n_exp += 1
            if g[n] > rhs[n]:
                g[n] = rhs[n]
                for k in range(8):
                    m = n + off[k]
                    j = (k + 4) % 8                               # n dilihat dari m
                    best, arg = rhs[m], -1
                    for e in (j, (j - 1) % 8):
                        s1, s2, c, o = edges[e]
                        w = edge_cost(cost[m + c], cost[m + o], g[m + s1], g[m + s2])
                        if w < best:
                            best, arg = w, e
                    if arg >= 0:
                        rhs[m], self.back[m] = best, arg
                        self._queue(m)
            else:
                g[n] = INF
                for k in range(8):
                    m, j = n + off[k], (k + 4) % 8
                    if self.back[m] in (j, (j - 1) % 8):
                        self._refresh(m)
                self._refresh(n)

    def plan(self, start):
        """Perbaiki nilai bila perlu lalu ambil jalur kontinu dari start (x, y) ke tujuan."""
        t0 = time.perf_counter()
        self.sx, self.sy = self._cell(*start[:2])
        if self.last is not None:
            self.km += self.hs * math.hypot(self.sx - self.last[0], self.sy - self.last[1])
        self.last = (self.sx, self.sy)
        v, n = self._search()
        res = self.gm.resolution
        if v == INF:
            return FDResult(False, expansions=n, time=time.perf_counter() - t0)
        pts = self.extract(start)
        ok = pts is not None
        out = FDResult(ok, value=v * res, expansions=n)
        if ok:
            out.points, out.length = pts, float(np.hypot(*np.diff(pts, axis=0).T).sum())
        out.time = time.perf_counter() - t0
        return out

    # ------------------------------------------------------ pengambilan jalur
    def _step(self, x, y, g_now):
        """Titik terbaik di tepi sel-sel bebas yang memuat (x, y): min |pq| + g interpolasi(q), dengan g(q) < g_now."""
        W, best, arg = self.W, INF, None
        for k in self._cells_at(x, y):
            r, c = divmod(k, W)
            r, c, m = r - 1, c - 1, self.cost[k]
            a, b, d, e = self.g[k], self.g[k + 1], self.g[k + W], self.g[k + W + 1]
            for ga, gb, fixed, vert in ((a, b, r, False), (d, e, r + 1, False), (a, d, c, True), (b, e, c + 1, True)):
                along, perp = (y - r, abs(x - fixed)) if vert else (x - c, abs(y - fixed))
                if perp < 1e-7:
                    continue                                      # titik berada di tepi ini
                cand = []
                if ga < INF and gb < INF:
                    s = gb - ga
                    t = along - s * perp / math.sqrt(m * m - s * s) if abs(s) < m - 1e-12 else (0.0 if s > 0 else 1.0)
                    t = min(max(t, 0.0), 1.0)
                    cand = [(t, ga + s * t)]
                cand += [(t, v) for t, v in ((0.0, ga), (1.0, gb)) if v < INF]
                for t, v in cand:
                    f = m * math.hypot(t - along, perp) + v
                    if v < g_now - EPS and f < best - 1e-12:
                        best, arg = f, ((fixed, r + t, v) if vert else (c + t, fixed, v))
        return arg

    def extract(self, start):
        x, y = self._cell(*start[:2])
        pts, g_now = [(float(start[0]), float(start[1]))], INF
        ox, oy, res = *self.gm.origin, self.gm.resolution
        while self.goal_cell not in self._cells_at(x, y):
            nxt = self._step(x, y, g_now)
            if nxt is None:
                return None
            x, y, g_now = nxt
            pts.append((ox + x * res, oy + y * res))
        pts.append(self.goal)
        P = np.array(pts)
        keep = np.r_[True, np.hypot(*np.diff(P, axis=0).T) > 1e-9]
        P = P[keep]
        P[-1] = self.goal
        return P
