"""Skenario G1-G5 dan L1-L5 (Subbab 3.3, Tabel 3.8): 470 instans, seed tetap, 30% tuning / 70% evaluasi.

Instans disimpan sebagai geometri kontinu (JSON), bukan grid, sehingga bisa dirasterisasi pada r_m berapa pun
(analisis sensitivitas). Sel terisi bila pusatnya di dalam rintangan (setara ambang 0.5), tepi peta terisi.
Rincian yang tidak ada di naskah dicatat di docs/ASSUMPTIONS.md.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import shapely
from scipy.ndimage import label
from shapely.geometry import LineString, Polygon, box

from hapso.env.grid_map import GridMap
from hapso.params import load_params
from hapso.search.hybrid_astar import clearance

ROOT = Path(__file__).resolve().parents[2]
SCENARIO_DIR = ROOT / "data" / "scenarios"
MASTER_SEED = 20261225
PAD = 4.0                                   # tepi terisi di luar peta (m): radius periksa poligon tidak keluar peta
FOOTPRINT_W = 1.455
# (kelompok, variasi, jumlah)
VARIATIONS = [("G1", "terbuka", 30), ("G2", "10%", 30), ("G2", "20%", 30), ("G2", "30%", 30),
              ("G3", "1.7x", 30), ("G3", "2.0x", 30), ("G3", "2.5x", 30), ("G4", "U", 30), ("G5", "kampus", 20),
              ("L1", "5 m", 30), ("L1", "10 m", 30), ("L1", "15 m", 30), ("L2", "koridor", 30), ("L3", "dua", 30),
              ("L4", "alternatif", 30), ("L5", "tertutup", 30)]


# ------------------------------------------------------------------ geometri
def _circle(x, y, r):
    return {"type": "circle", "x": float(x), "y": float(y), "r": float(r)}


def _poly(pts):
    return {"type": "poly", "pts": [[float(a), float(b)] for a, b in pts]}


def _rect(cx, cy, half_l, half_w, ang=0.0):
    c, s = math.cos(ang), math.sin(ang)
    return _poly([(cx + c * a - s * b, cy + s * a + c * b)
                  for a, b in ((half_l, half_w), (-half_l, half_w), (-half_l, -half_w), (half_l, -half_w))])


def _mask(sh, X, Y):
    if sh["type"] == "circle":
        return np.hypot(X - sh["x"], Y - sh["y"]) <= sh["r"]
    return shapely.contains_xy(Polygon(sh["pts"], sh.get("holes")), X, Y)


def rasterize(sc, r_m=0.2) -> GridMap:
    """GridMap instans sintetis. 'free' (jalan) bila ada: sel di luar jalan terisi; lalu 'obstacles' ditambahkan."""
    m = sc["map"]
    w, h = m["size"]
    x0, y0 = -PAD, -PAD
    W, H = int(round((w + 2 * PAD) / r_m)), int(round((h + 2 * PAD) / r_m))
    X, Y = np.meshgrid(x0 + (np.arange(W) + 0.5) * r_m, y0 + (np.arange(H) + 0.5) * r_m)
    occ = (X < 0) | (X > w) | (Y < 0) | (Y > h)
    if m.get("free"):
        occ |= ~np.logical_or.reduce([_mask(f, X, Y) for f in m["free"]])
    for ob in m.get("obstacles", ()):
        occ |= _mask(ob, X, Y)
    return GridMap(occ.astype(np.int8), r_m, (x0, y0))


def to_obstacle(sh):
    """Bentuk JSON -> masukan GridMap.add_obstacles."""
    return (sh["x"], sh["y"], sh["r"]) if sh["type"] == "circle" else Polygon(sh["pts"])


def pose_ok(gm, P, q):
    return float(clearance(gm, [q[0]], [q[1]], [q[2]], P.env.circle_x, P.env.rho)[0]) >= P.env.d_margin


def connected(gm, P, a, b):
    """Syarat perlu (bukan cukup): kedua titik terhubung pada peta terinflasi 1.03 m (h_h berhingga)."""
    lab, _ = label(gm.inflated_free(P.inflation_radius), structure=np.ones((3, 3)))
    la, lb = (lab[r, c] for c, r in (gm.world_to_grid(q[0], q[1]) for q in (a, b)))
    return bool(la and la == lb)


# ------------------------------------------------------------------ G1 - G4
def _pose(rng, gm, P, xr, yr, tr, tries=60):
    for _ in range(tries):
        q = (rng.uniform(*xr), rng.uniform(*yr), rng.uniform(*tr))
        if pose_ok(gm, P, q):
            return tuple(float(v) for v in q)
    return None


def _make_global(group, var, rng, P):
    S = 30.0
    m = {"size": [S, S], "obstacles": []}
    left, right, yr, tr = (2.5, 7.5), (S - 7.5, S - 2.5), (3.0, S - 3.0), (-math.pi / 4, math.pi / 4)
    if group == "G1":
        gm = rasterize({"map": m})
        a = _pose(rng, gm, P, (2.5, S - 2.5), (2.5, S - 2.5), (-math.pi, math.pi))
        b = _pose(rng, gm, P, (2.5, S - 2.5), (2.5, S - 2.5), (-math.pi, math.pi))
        if a is None or b is None or math.hypot(a[0] - b[0], a[1] - b[1]) < 10.0:
            return None
        return m, a, b
    if group == "G2":
        target = float(var.rstrip("%")) / 100
        n = 300
        xy = (np.arange(n) + 0.5) * S / n
        X, Y = np.meshgrid(xy, xy)
        occ = np.zeros((n, n), bool)
        while occ.mean() < target:
            ob = _circle(rng.uniform(0, S), rng.uniform(0, S), rng.uniform(0.5, 2.0))
            occ |= _mask(ob, X, Y)
            m["obstacles"].append(ob)
    elif group == "G3":
        gap = float(var.rstrip("x")) * FOOTPRINT_W
        xw, yc = S / 2 + rng.uniform(-2, 2), rng.uniform(7.0, S - 7.0)
        m["obstacles"] = [_poly([(xw - 1, -1), (xw + 1, -1), (xw + 1, yc - gap / 2), (xw - 1, yc - gap / 2)]),
                          _poly([(xw - 1, yc + gap / 2), (xw + 1, yc + gap / 2), (xw + 1, S + 1), (xw - 1, S + 1)])]
    elif group == "G4":
        depth, inner, t = rng.uniform(5, 9), rng.uniform(6, 10), 1.0
        xb, yc = rng.uniform(17, 20), rng.uniform(11, S - 11)            # xb = sisi dalam dinding belakang
        hw = inner / 2
        m["obstacles"] = [_poly([(xb, yc - hw - t), (xb + t, yc - hw - t), (xb + t, yc + hw + t), (xb, yc + hw + t)]),
                          _poly([(xb - depth, yc + hw), (xb, yc + hw), (xb, yc + hw + t), (xb - depth, yc + hw + t)]),
                          _poly([(xb - depth, yc - hw - t), (xb, yc - hw - t), (xb, yc - hw), (xb - depth, yc - hw)])]
        left = (max(2.5, xb - depth - 6), xb - depth + 2.0)              # di depan mulut U sampai 2 m di dalamnya
        yr, tr = (yc - hw + 1.5, yc + hw - 1.5), (-math.pi / 9, math.pi / 9)
        right = (xb + t + 3, S - 2.5)
    gm = rasterize({"map": m})
    a = _pose(rng, gm, P, left, yr, tr)
    b = _pose(rng, gm, P, right, yr, tr)
    if a is None or b is None or not connected(gm, P, a, b):
        return None
    return m, a, b


# ------------------------------------------------------------------ L1 - L5
def _centerline(rng, length, curved=True):
    """Sumbu jalan: rangkaian busur landai (|kappa| <= 1/25), sampel tiap 0.5 m, digeser ke kuadran positif."""
    ds, n = 0.5, int(length / 0.5) + 1
    kap = np.repeat(rng.uniform(-1 / 25, 1 / 25, size=n // 30 + 1) if curved else np.zeros(n // 30 + 1), 30)[:n - 1]
    th = np.r_[0.0, np.cumsum(kap * ds)]
    mid = (th[1:] + th[:-1]) / 2
    return np.c_[np.r_[0, np.cumsum(ds * np.cos(mid))], np.r_[0, np.cumsum(ds * np.sin(mid))]], th


def _road(pts, width):
    """Poligon jalan + pergeseran sehingga seluruh jalan berada di kuadran positif."""
    pg = LineString(pts).buffer(width / 2, cap_style="flat")
    x0, y0, x1, y1 = pg.bounds
    off = np.array([1.0 - x0, 1.0 - y0])
    pg = shapely.transform(pg, lambda c: c + off)
    return _poly(list(pg.exterior.coords)[:-1]), pts + off, [float(x1 - x0 + 2), float(y1 - y0 + 2)]


def _make_local(group, var, rng, P):
    if group == "L4":                                   # jalan melingkar: dua rute, satu akan ditutup penuh
        w, W, H = rng.uniform(7.0, 8.0), rng.uniform(46, 54), rng.uniform(34, 40)
        outer, inner = box(1, 1, 1 + W, 1 + H), box(1 + w, 1 + w, 1 + W - w, 1 + H - w)
        free = _poly(list(outer.exterior.coords)[:-1])
        free["holes"] = [[list(c) for c in list(inner.exterior.coords)[:-1]]]
        m = {"size": [W + 2, H + 2], "free": [free]}
        side = 1 if rng.random() < 0.5 else -1          # rute awal lewat sisi bawah (-1) atau atas (+1)
        y_edge = (1 + w + 6.0) if side < 0 else (1 + H - w - 6.0)
        a = (1 + w / 2, y_edge, -math.pi / 2 if side < 0 else math.pi / 2)
        b = (1 + W - w / 2, y_edge, math.pi / 2 if side < 0 else -math.pi / 2)
        yc = 1 + w / 2 if side < 0 else 1 + H - w / 2
        x_ob = rng.uniform(1 + W * 0.45, 1 + W * 0.6)
        events = [{"shape": _rect(x_ob, yc, rng.uniform(0.4, 1.0), w / 2 + 0.5), "d_hit": float(rng.uniform(10, 15))}]
        return m, a, b, events
    width = rng.uniform(6.0, 7.0) if group == "L2" else rng.uniform(10.0, 12.0)
    pts, th = _centerline(rng, 70.0, curved=group != "L2")
    free, pts, size = _road(pts, width)
    m = {"size": size, "free": [free]}
    ka, kb = 8, len(pts) - 9                                              # 4 m dari ujung jalan
    a, b = ((float(pts[k, 0]), float(pts[k, 1]), float(th[k])) for k in (ka, kb))

    def at(s, lat):
        k = min(int(round(s / 0.5)), len(pts) - 1)
        return pts[k, 0] - lat * math.sin(th[k]), pts[k, 1] + lat * math.cos(th[k]), th[k]

    s1 = rng.uniform(28.0, 34.0)
    d_hit = float(var.split()[0]) if group == "L1" else float(rng.uniform(10, 15))
    if group in ("L1", "L3"):
        # posisi relatif jalur awal (s, offset lateral), dijamin memotong: |lateral| < r + rho + d_margin
        def on_path(s):
            r = float(rng.uniform(0.3, 1.0))
            lim = min(1.5, r + P.env.rho + P.env.d_margin - 0.2)
            return {"s": float(s), "lateral": float(rng.uniform(-lim, lim)), "r": r}
        events = [{"on_path": on_path(s1), "d_hit": d_hit}]
        if group == "L3":                               # rintangan kedua pada jalur lama, di luar s_rejoin yang pertama
            events.append({"on_path": on_path(s1 + rng.uniform(16, 22)), "d_hit": float(rng.uniform(10, 15))})
    elif group == "L2":                                 # rintangan panjang di satu sisi, celah bebas 2.8-3.4 m
        gap, side = rng.uniform(2.8, 3.4), rng.choice([-1, 1])
        ow = width - gap
        x, y, t = at(s1, side * (width - ow) / 2)
        events = [{"shape": _rect(x, y, rng.uniform(4, 8) / 2, ow / 2, t), "d_hit": d_hit}]
    else:                                               # L5: jalan tunggal tertutup penuh
        x, y, t = at(s1, 0.0)
        events = [{"shape": _rect(x, y, rng.uniform(0.4, 1.0), width / 2 + 0.6, t), "d_hit": d_hit}]
    return m, a, b, events


# ------------------------------------------------------------------ G5
def _campus_pairs(P, rng, n=20, l_min=30.0, l_max=250.0, radius=260.0):
    """n pasang checkpoint sekitar Fakultas Teknik (id 0), panjang rute jalan l_min..l_max, di luar 10 pasang
    G5_PAIRS yang sudah dipakai menyetel parameter (kedua arah)."""
    from hapso.env.campus import load_campus, plan_region
    from scripts.run_global import G5_PAIRS

    used = {frozenset(p) for p in G5_PAIRS}
    full, cps, _ = load_campus()
    near = [c.id for c in cps if math.hypot(c.x - cps[0].x, c.y - cps[0].y) <= radius]
    cand = [(i, j) for i in near for j in near if i != j and frozenset((i, j)) not in used]
    out, seen = [], set()
    for k in rng.permutation(len(cand)):
        i, j = cand[k]
        if frozenset((i, j)) in seen:
            continue
        A, B = cps[i], cps[j]
        if math.hypot(A.x - B.x, A.y - B.y) > l_max:
            continue
        gm, ep, _ = plan_region(full, P, (A.x, A.y), (B.x, B.y))
        if ep is None:
            continue
        L = float(ep[2](np.array([ep[0][0]]), np.array([ep[0][1]]))[0]) / P.search.h_factor
        if not l_min <= L <= l_max:
            continue
        seen.add(frozenset((i, j)))
        out.append((i, j, L))
        if len(out) == n:
            return out
    raise RuntimeError(f"hanya {len(out)} pasang kampus memenuhi syarat")


# ------------------------------------------------------------------ rangkai
def generate(master_seed=MASTER_SEED, variations=None, prefix="", split=None):
    """variations: subset [(kelompok, variasi, jumlah)]; split: paksa satu label (set uji baru tanpa pembagian)."""
    P = load_params()
    scs, idx = [], {v[:2]: k for k, v in enumerate(VARIATIONS)}
    for group, var, n in variations or VARIATIONS:
        vi = idx[group, var]
        items = []
        if group == "G5":
            for i, j, L in _campus_pairs(P, np.random.default_rng([master_seed, vi]), n):
                items.append({"campus": [int(i), int(j)], "route_len": round(L, 1)})
        else:
            for k in range(n):
                for t in range(3000):
                    rng = np.random.default_rng([master_seed, vi, k, t])
                    made = (_make_global if group[0] == "G" else _make_local)(group, var, rng, P)
                    if made is not None:
                        break
                else:
                    raise RuntimeError(f"{group} {var} #{k}: instans tidak terbentuk")
                it = {"map": made[0], "start": list(made[1]), "goal": list(made[2]), "tries": t}
                if group[0] == "L":
                    it["events"] = made[3]
                items.append(it)
        n_tune = round(0.3 * n)
        tune = set(np.random.default_rng([master_seed, vi, 999]).permutation(n)[:n_tune].tolist())
        for k, it in enumerate(items):
            scs.append({"id": f"{prefix}{group}-{var.replace(' ', '')}-{k:02d}", "group": group, "variation": var,
                        "split": split or ("tuning" if k in tune else "evaluasi"), **it})
    return scs


def save(scs, folder=SCENARIO_DIR):
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    for g in sorted({s["group"] for s in scs}):
        (folder / f"{g}.json").write_text(json.dumps([s for s in scs if s["group"] == g], indent=1), encoding="utf-8")


def load(folder=SCENARIO_DIR, groups=None, split=None):
    out = []
    for f in sorted(Path(folder).glob("*.json")):
        out += json.loads(f.read_text(encoding="utf-8"))
    return [s for s in out if (groups is None or s["group"] in groups) and (split is None or s["split"] == split)]


_campus = {}


def instance(sc, P):
    """(gm, start, goal, heuristik atau None) pada resolusi P.env.r_m."""
    r_m = P.env.r_m
    if "campus" in sc:
        from hapso.env.campus import load_campus, plan_region
        if r_m not in _campus:
            _campus[r_m] = load_campus(r_m)
        full, cps, _ = _campus[r_m]
        A, B = (cps[i] for i in sc["campus"])
        gm, ep, _ = plan_region(full, P, (A.x, A.y), (B.x, B.y))
        return (gm, *ep) if ep else (gm, None, None, None)
    gm = rasterize(sc, r_m)
    gm.edt()
    return gm, tuple(sc["start"]), tuple(sc["goal"]), None
