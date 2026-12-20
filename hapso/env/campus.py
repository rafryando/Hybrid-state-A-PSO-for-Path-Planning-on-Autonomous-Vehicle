"""Peta kampus Indralaya: rasterisasi ulang 0.5 m -> r_m, checkpoint, koridor rute."""
from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.ndimage import map_coordinates

from hapso.env.grid_map import FREE, OCCUPIED, GridMap

ROOT = Path(__file__).resolve().parents[2]
LEGACY_PGM = ROOT / "legacy" / "campus_map.pgm"
LEGACY_NODES = ROOT / "legacy" / "campus_nodes.json"
DEFAULT_NPZ = ROOT / "data" / "campus_0p2.npz"


@dataclass(frozen=True)
class Checkpoint:
    id: int
    x: float
    y: float
    lat: float
    lon: float
    name: str


def read_pgm(path: Path) -> np.ndarray:
    """PGM biner P5 8-bit."""
    data = Path(path).read_bytes()
    tokens, pos = [], 0
    while len(tokens) < 4:
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b"#":
            pos = data.index(b"\n", pos)
            continue
        end = pos
        while not data[end:end + 1].isspace():
            end += 1
        tokens.append(data[pos:end])
        pos = end
    if tokens[0] != b"P5" or int(tokens[3]) > 255:
        raise ValueError(f"{path}: hanya PGM P5 8-bit yang didukung")
    w, h = int(tokens[1]), int(tokens[2])
    return np.frombuffer(data[pos + 1:pos + 1 + w * h], dtype=np.uint8).reshape(h, w)


def load_nodes(path: Path = LEGACY_NODES):
    d = json.loads(Path(path).read_text(encoding="utf-8"))
    cps = [Checkpoint(n["id"], n["x"], n["y"], n["lat"], n["lon"], n["keterangan"]) for n in d["nodes"]]
    return cps, d["metadata"]


def latlon_to_xy(lat, lon, metadata):
    """Konversi lat/lon ke kerangka peta (sama dengan kode lama: faktor linear dari ref_gps)."""
    ref, conv = metadata["ref_gps"], metadata["conversion"]
    return ((lon - ref["lon"]) * conv["lon_factor"], (lat - ref["lat"]) * conv["lat_factor"])


def rasterize(pgm: np.ndarray, src_res: float, dst_res: float, origin, threshold=0.5) -> GridMap:
    """Interpolasi bilinear probabilitas bebas ke resolusi baru, ambang -> bebas/terisi.
    Baris PGM dibalik (konvensi ROS)."""
    p_free = (pgm.astype(np.float32) / 255.0)[::-1]
    h, w = p_free.shape
    H = int(math.ceil(h * src_res / dst_res))
    W = int(math.ceil(w * src_res / dst_res))
    grid = np.empty((H, W), dtype=np.int8)
    cols = (np.arange(W) + 0.5) * dst_res / src_res - 0.5
    for r0 in range(0, H, 512):  # per blok agar hemat memori
        rows = (np.arange(r0, min(r0 + 512, H)) + 0.5) * dst_res / src_res - 0.5
        rr, cc = np.meshgrid(rows, cols, indexing="ij")
        p = map_coordinates(p_free, [rr, cc], order=1, mode="nearest")  # setengah sel tepi ikut sel tepi
        grid[r0:r0 + len(rows)] = np.where(p > threshold, FREE, OCCUPIED)
    return GridMap(grid, dst_res, tuple(origin))


def build_campus_map(r_m=0.2, threshold=0.5):
    cps, meta = load_nodes()
    m = meta["map"]
    gm = rasterize(read_pgm(LEGACY_PGM), m["resolution"], r_m, (m["origin_x"], m["origin_y"]), threshold)
    return gm, cps, meta


def save_npz(gm: GridMap, path: Path = DEFAULT_NPZ):
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(path, grid=gm.grid, resolution=gm.resolution, origin=np.array(gm.origin))


def load_campus(r_m=0.2, path: Path = DEFAULT_NPZ):
    """Peta kampus r_m (dari cache npz bila ada) + checkpoint."""
    cps, meta = load_nodes()
    if path.exists() and r_m == 0.2:
        d = np.load(path)
        gm = GridMap(d["grid"], float(d["resolution"]), tuple(d["origin"]))
    else:
        gm, _, _ = build_campus_map(r_m)
        if r_m == 0.2:
            save_npz(gm, path)
    return gm, cps, meta


def crop_corridor(gm: GridMap, points, margin: float) -> GridMap:
    """Potong peta pada kotak pembatas titik-titik rute (start, goal, ...) + margin (m)."""
    pts = np.asarray(points, dtype=float)
    c0, r0 = gm.world_to_grid(pts[:, 0].min() - margin, pts[:, 1].min() - margin)
    c1, r1 = gm.world_to_grid(pts[:, 0].max() + margin, pts[:, 1].max() + margin)
    h, w = gm.shape
    return gm.crop(max(int(r0), 0), min(int(r1) + 1, h), max(int(c0), 0), min(int(c1) + 1, w))


def snap_to_free(gm: GridMap, x, y, clearance: float, max_dist: float = 15.0):
    """Titik bebas terdekat dengan EDT >= clearance (checkpoint lama tidak selalu di tengah jalan)."""
    c, r = gm.world_to_grid(x, y)
    k = int(max_dist / gm.resolution)
    h, w = gm.shape
    r0, r1, c0, c1 = max(r - k, 0), min(r + k + 1, h), max(c - k, 0), min(c + k + 1, w)
    ok = gm.edt()[r0:r1, c0:c1] >= clearance
    if not ok.any():
        return None
    rr, cc = np.nonzero(ok)
    i = np.argmin((rr + r0 - r) ** 2 + (cc + c0 - c) ** 2)
    return tuple(float(v) for v in gm.grid_to_world(cc[i] + c0, rr[i] + r0))


def route_endpoints(gm, P, start_xy, goal_xy, max_dist=15.0):
    """Pose awal dan tujuan yang layak (tiga lingkaran d_k >= d_margin) di dekat dua checkpoint.

    Heading = arah rute Dijkstra h_h (berangkat di awal, datang di tujuan). Mengembalikan
    (start, goal, heuristik) atau None bila tidak ada pose layak dalam max_dist."""
    from hapso.search.heuristic import HolonomicHeuristic
    from hapso.search.hybrid_astar import clearance

    clr = P.env.rho + P.env.d_margin
    edt = gm.edt()

    def candidates(x, y):
        c, r = gm.world_to_grid(x, y)
        k = int(max_dist / gm.resolution)
        h, w = gm.shape
        r0, r1, c0, c1 = max(r - k, 0), min(r + k + 1, h), max(c - k, 0), min(c + k + 1, w)
        rr, cc = np.nonzero(edt[r0:r1, c0:c1] >= clr)
        order = np.argsort((rr + r0 - r) ** 2 + (cc + c0 - c) ** 2)
        wx, wy = gm.grid_to_world(cc[order] + c0, rr[order] + r0)
        return wx, wy

    def heading_along(pts, i, n):
        a, b = pts[max(i - n, 0)], pts[min(i + n, len(pts) - 1)]
        return math.atan2(b[1] - a[1], b[0] - a[0])

    gx, gy = candidates(*goal_xy)
    if len(gx) == 0:
        return None
    hh = HolonomicHeuristic(gm, (gx[0], gy[0]), P.inflation_radius, P.search.h_factor)
    n = max(1, int(3.0 / gm.resolution))
    start = goal = None
    sx, sy = candidates(*start_xy)
    for x, y in zip(sx[:400], sy[:400]):
        pts = hh.coarse_route(x, y)
        if len(pts) < 2:
            continue
        th = heading_along(pts, 0, n)
        if clearance(gm, [x], [y], [th], P.env.circle_x, P.env.rho)[0] >= P.env.d_margin:
            start = (float(x), float(y), th)
            goal = (float(gx[0]), float(gy[0]), heading_along(pts, len(pts) - 1, n))
            break
    if start is None:
        return None
    if clearance(gm, [goal[0]], [goal[1]], [goal[2]], P.env.circle_x, P.env.rho)[0] < P.env.d_margin:
        # geser tujuan sepanjang rute ke titik pertama yang layak pada heading jalan
        pts = hh.coarse_route(start[0], start[1])
        for i in range(len(pts) - 1, n, -1):
            th = heading_along(pts, i, n)
            if clearance(gm, [pts[i][0]], [pts[i][1]], [th], P.env.circle_x, P.env.rho)[0] >= P.env.d_margin:
                goal = (float(pts[i][0]), float(pts[i][1]), th)
                hh = HolonomicHeuristic(gm, goal[:2], P.inflation_radius, P.search.h_factor)
                break
        else:
            return None
    return start, goal, hh


def plan_region(full: GridMap, P, start_xy, goal_xy, margin: float = 30.0, search_margins=(200.0, 400.0)):
    """Peta kerja + pose ujung untuk satu rute. Coba koridor garis lurus dulu; bila kedua checkpoint
    tidak terhubung di dalamnya (mis. jalan buntu, rute memutar), cari rute jalan kasar (Dijkstra h_h)
    pada koridor yang lebih lebar lalu potong peta di sekitar rute itu.
    Mengembalikan (gm, (start, goal, hh), 'lurus'|'rute') atau (None, None, alasan)."""
    gm = crop_corridor(full, [start_xy, goal_xy], margin)
    gm.edt()
    ep = route_endpoints(gm, P, start_xy, goal_xy)
    if ep is not None:
        return gm, ep, "lurus"
    for big in search_margins:
        gb = crop_corridor(full, [start_xy, goal_xy], big)
        gb.edt()
        ep = route_endpoints(gb, P, start_xy, goal_xy)
        if ep is None:
            continue
        route = ep[2].coarse_route(ep[0][0], ep[0][1])
        gm = crop_corridor(full, [tuple(p) for p in route[::25]] + [start_xy, goal_xy], margin)
        gm.edt()
        ep = route_endpoints(gm, P, start_xy, goal_xy)
        if ep is not None:
            return gm, ep, "rute"
    return None, None, "tidak_terhubung"
