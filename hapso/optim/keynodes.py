"""Ekstraksi key nodes per blok mode dari P0 (Subbab 3.2.2.4)."""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from hapso.search.hybrid_astar import clearance


@dataclass
class Block:
    mu: int
    sigma: int
    nodes: np.ndarray        # [m, 2] posisi key node (ujung dibekukan)
    normals: np.ndarray      # [m, 2] normal lokal P0 di key node
    t0: float                # arah tangen (arah gerak) di awal blok
    t1: float                # arah tangen di akhir blok
    p0_slice: tuple          # (a, b) indeks sampel P0 blok ini

    @property
    def n_interior(self):
        return max(len(self.nodes) - 2, 0)


def _collinear_filter(pts, eps):
    keep = [0]
    for i in range(1, len(pts) - 1):
        a, b, c = pts[keep[-1]], pts[i], pts[i + 1]
        ab = c - a
        L = math.hypot(*ab)
        dev = abs(ab[0] * (b[1] - a[1]) - ab[1] * (b[0] - a[0])) / L if L > 1e-12 else 0.0
        if dev > eps:
            keep.append(i)
    keep.append(len(pts) - 1)
    return keep


def _line_free(a, b, sigma, P, gm):
    L = math.hypot(b[0] - a[0], b[1] - a[1])
    n = max(2, math.ceil(L / (gm.resolution / 2)) + 1)
    t = np.linspace(0, 1, n)
    th = math.atan2(b[1] - a[1], b[0] - a[0]) + (math.pi if sigma < 0 else 0.0)
    x, y = a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])
    return clearance(gm, x, y, np.full(n, th), P.env.circle_x, P.env.rho).min() >= P.env.d_margin


def extract_blocks(p0, P, gm, seg_ends=True):
    """Bagi P0 per blok mode; kandidat titik = ujung primitif; hapus kolinear (eps_c) dan titik
    yang dapat dilompati garis bebas tabrakan dengan footprint. Awal, tujuan, ganti mode beku."""
    edges = np.r_[0, np.flatnonzero(np.diff(p0.mu) != 0) + 1, len(p0)]
    blocks = []
    for a, b in zip(edges[:-1], edges[1:]):
        b_incl = min(b, len(p0) - 1)                    # titik ganti mode milik kedua blok
        idx = np.arange(a, b_incl + 1)
        if p0.seg is not None and seg_ends:
            cand = idx[np.r_[True, np.diff(p0.seg[idx]) != 0, True][: len(idx)]]
            cand = np.unique(np.r_[a, cand, b_incl])
        else:
            cand = idx
        pts = np.column_stack([p0.x[cand], p0.y[cand]])
        sigma = int(p0.sigma[a])
        keep = [cand[i] for i in _collinear_filter(pts, P.pso.eps_c)]
        # lompat garis lurus bebas tabrakan (serakah dari depan)
        los = [keep[0]]
        i = 0
        while i < len(keep) - 1:
            j = len(keep) - 1
            while j > i + 1 and not _line_free((p0.x[keep[i]], p0.y[keep[i]]), (p0.x[keep[j]], p0.y[keep[j]]),
                                               sigma, P, gm):
                j -= 1
            los.append(keep[j])
            i = j
        # sisipkan kembali titik P0 agar jarak antar key node sepanjang jalur <= node_spacing_max
        dense = [los[0]]
        for i0, i1 in zip(los[:-1], los[1:]):
            gap = p0.s[i1] - p0.s[i0]
            n_add = int(math.ceil(gap / P.pso.node_spacing_max - 1e-9)) - 1
            for k in range(1, n_add + 1):
                target = p0.s[i0] + gap * k / (n_add + 1)
                dense.append(int(i0 + np.argmin(np.abs(p0.s[i0:i1 + 1] - target))))
            dense.append(i1)
        los = np.array(dense)
        th = p0.theta[los] + (math.pi if sigma < 0 else 0.0)
        normals = np.column_stack([-np.sin(p0.theta[los]), np.cos(p0.theta[los])])
        blocks.append(Block(int(p0.mu[a]), sigma, np.column_stack([p0.x[los], p0.y[los]]), normals,
                            float(th[0]), float(th[-1]), (int(a), int(b_incl))))
    return blocks
