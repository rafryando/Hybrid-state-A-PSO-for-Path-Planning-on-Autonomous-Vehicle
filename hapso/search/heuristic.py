"""Heuristik Pers. 2.2: h = max(h_h, h_RS)."""
from __future__ import annotations

import math

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

from hapso.search import reeds_shepp


class HolonomicHeuristic:
    """h_h = factor x jarak Dijkstra 8-arah mundur dari tujuan pada peta terinflasi.

    Dihitung sekali per tujuan. Sel di luar area terinflasi / tak terjangkau = inf.
    Menyimpan pendahulu agar rute kasar (arah jalan) bisa dibaca."""

    def __init__(self, gm, goal_xy, inflation, factor):
        self.gm, self.factor = gm, factor
        free = gm.inflated_free(inflation)
        h, w = free.shape
        idx = -np.ones(free.shape, dtype=np.int64)
        idx[free] = np.arange(int(free.sum()))
        self.idx, self.n = idx, int(free.sum())
        res = gm.resolution
        fr, fc = np.nonzero(free)
        rows, cols, wts = [], [], []
        for dr, dc in ((0, 1), (1, 0), (1, 1), (1, -1)):
            nr, nc = fr + dr, fc + dc
            ok = (nr < h) & (nc >= 0) & (nc < w)
            ok[ok] = free[nr[ok], nc[ok]]
            rows.append(idx[fr[ok], fc[ok]]); cols.append(idx[nr[ok], nc[ok]])
            wts.append(np.full(int(ok.sum()), res * math.hypot(dr, dc)))
        graph = coo_matrix((np.concatenate(wts), (np.concatenate(rows), np.concatenate(cols))),
                           shape=(self.n, self.n)).tocsr()
        gc, gr = gm.world_to_grid(*goal_xy)
        src = idx[gr, gc] if gm.in_bounds(gc, gr) else -1
        self.dist = np.full(free.shape, np.inf, dtype=np.float64)
        self.pred = None
        if src < 0:
            return  # tujuan di luar area terinflasi: semua tak terjangkau
        d, pred = dijkstra(graph, directed=False, indices=int(src), return_predecessors=True)
        self.dist[free] = d
        self.pred = pred
        self._flat_of = np.flatnonzero(free)

    def __call__(self, x, y):
        c, r = self.gm.world_to_grid(x, y)
        ok = self.gm.in_bounds(c, r)
        out = np.full(np.shape(c), np.inf)
        out[ok] = self.dist[r[ok], c[ok]]
        return self.factor * out

    def coarse_route(self, x, y, max_len=None):
        """Titik-titik pusat sel dari (x, y) menuju tujuan mengikuti pendahulu Dijkstra."""
        c, r = self.gm.world_to_grid(x, y)
        if self.pred is None or not self.gm.in_bounds(c, r) or self.idx[r, c] < 0:
            return np.empty((0, 2))
        node, pts, w = int(self.idx[r, c]), [], self.gm.shape[1]
        while node >= 0:
            flat = self._flat_of[node]
            pts.append(self.gm.grid_to_world(flat % w, flat // w))
            if max_len is not None and len(pts) * self.gm.resolution > max_len:
                break
            node = int(self.pred[node])
        return np.array(pts, dtype=float)


def rs_length(state, goal, R):
    """h_RS: panjang Reeds-Shepp dengan radius R_min."""
    return reeds_shepp.length(state, goal, R)


def route_heading(h: HolonomicHeuristic, x, y, lookahead=3.0, arrive=False):
    """Arah rute kasar: dari (x, y) ke titik sejauh lookahead (berangkat) atau arah kedatangan
    di tujuan (arrive=True). Dipakai untuk heading checkpoint."""
    pts = h.coarse_route(x, y)
    if len(pts) < 2:
        return 0.0
    n = max(1, int(lookahead / h.gm.resolution))
    a, b = (pts[max(len(pts) - 1 - n, 0)], pts[-1]) if arrive else (pts[0], pts[min(n, len(pts) - 1)])
    return math.atan2(b[1] - a[1], b[0] - a[0])
