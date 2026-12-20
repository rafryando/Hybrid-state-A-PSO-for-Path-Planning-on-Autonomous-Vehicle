"""Tuning parameter Hybrid A* pada set tuning (G: rute global, L: perbaikan lokal R1-R6).

    python -m scripts.tune --configs base w1.5 dth7.5 --out out/tuning/hasil.csv
Set G = 10 pasang G5 + koridor L 6 m (batas waktu --g-timeout per instans).
Set L = 10 instans L1 jalan lurus 12 m (d_hit 10/15 m), LocalReplanner RP2 dengan t_bud konfigurasi,
pose kendaraan ditahan (hanya mengukur perencana).
"""
import argparse
import csv
import math
import pickle
import time
from pathlib import Path

import numpy as np

from hapso.env.grid_map import OCCUPIED, GridMap
from hapso.params import load_params, planner_config_path

REV14 = planner_config_path("rev14")   # semua konfigurasi tuning relatif terhadap angka naskah
from hapso.path.builder import from_segments
from hapso.path.validator import validate
from hapso.search.heuristic import HolonomicHeuristic
from hapso.search.hybrid_astar import HybridAStar

CACHE = Path("out/tuning/instances.pkl")

# nama -> override search (kunci YAML). base = naskah rev14.
CONFIGS = {
    "base": {},
    "hf1.0": {"h_factor": 1.0},
    "w1.5": {"h_weight": 1.5},
    "w2": {"h_weight": 2.0},
    "w3": {"h_weight": 3.0},
    "nokappa": {"key_kappa": False},
    "dth7.5": {"dtheta_deg": 7.5},
    "dth10": {"dtheta_deg": 10.0},
    "Na5": {"N_a": 5},
    "Na2": {"N_a": 2},
    "lth0.5": {"lambda_theta": 0.5},
    "lth2": {"lambda_theta": 2.0},
}


def parse_config(name):
    """'w2+nokappa' menggabungkan beberapa entri CONFIGS."""
    out = {}
    for part in name.split("+"):
        if part not in CONFIGS and part.startswith("w"):
            out["h_weight"] = float(part[1:])          # mis. w2.2
        else:
            out.update(CONFIGS[part])
    return out


def build_instances():
    from hapso.env.campus import crop_corridor, load_campus, route_endpoints
    from scripts.run_global import G5_PAIRS

    P = load_params(planner_yaml=REV14)
    full, cps, _ = load_campus()
    G = []
    for i, j in G5_PAIRS:
        A, B = cps[i], cps[j]
        gm = crop_corridor(full, [(A.x, A.y), (B.x, B.y)], 30.0)
        gm.edt()
        ep = route_endpoints(gm, P, (A.x, A.y), (B.x, B.y))
        if ep:
            G.append((f"G5 {i}-{j}", gm, ep[0], ep[1]))
    g = np.ones((150, 150), np.int8)                # koridor L lebar 6 m, belok 90 derajat
    g[10:40, 10:140] = 0
    g[10:140, 110:140] = 0
    gm = GridMap(g, 0.2, (0.0, 0.0))
    gm.edt()
    G.append(("koridor L", gm, (5.0, 5.0, 0.0), (25.0, 25.0, math.pi / 2)))
    CACHE.parent.mkdir(parents=True, exist_ok=True)
    CACHE.write_bytes(pickle.dumps(G))
    return G


def run_G(P, inst, timeout):
    rows = []
    for name, gm, s, g in inst:
        t0 = time.perf_counter()
        hh = HolonomicHeuristic(gm, g[:2], P.inflation_radius, P.search.h_factor)
        res = HybridAStar(P, gm).search(s, g, heuristic=hh, deadline=t0 + timeout)
        t = time.perf_counter() - t0
        row = {"set": "G", "inst": name, "ok": res.success, "reason": res.reason, "exp": res.expansions,
               "time": round(t, 3), "cost": round(res.cost, 3) if res.success else "", "length": "",
               "valid": "", "action": ""}
        if res.success:
            p0 = from_segments(res.segments, P, gm.version)
            row["length"] = round(p0.length, 3)
            row["valid"] = validate(p0, P, gm).ok
        rows.append(row)
    return rows


def run_L(P, n=5, seed=0):
    from hapso.planner import plan
    from hapso.replan.local import LocalReplanner
    from hapso.replan.sim import place_for_dhit

    g = np.ones((70, 400), np.int8)
    g[5:65, 5:395] = 0
    gm0 = GridMap(g, 0.2, (0.0, 0.0))
    goal = (72.0, 7.0, 0.0)
    path = plan(load_params(planner_yaml=REV14), gm0, (5.0, 7.0, 0.0), goal, method="B0").path   # jalur awal sama untuk semua
    rng = np.random.default_rng(seed)
    rows = []
    for d_hit in (10.0, 15.0):
        for i in range(n):
            lat, rad = rng.uniform(-1.5, 1.5), rng.uniform(0.3, 1.0)
            gm = gm0.copy()
            gm.edt()
            ob, s_c, _ = place_for_dhit(P, gm, path, 40.0, lat, rad, d_hit)
            if s_c is None:
                continue
            k = int(np.searchsorted(path.s, s_c))
            pose = (float(path.x[k]), float(path.y[k]), float(path.theta[k]))
            lr = LocalReplanner(P, gm, path, goal, "RP2", seed=i)
            out = lr.on_obstacles([ob], lambda: pose)
            r4 = [st for st in out.steps if st[0] == "R4"]
            rows.append({"set": "L", "inst": f"L1 d{d_hit:.0f} #{i}", "ok": out.status == "OK",
                         "reason": r4[-1][1] if r4 else "", "exp": sum(st[2] for st in r4),
                         "time": round(out.t_rep, 3), "cost": "", "length": "",
                         "valid": validate(out.path, P, gm).ok if out.path is not None else "",
                         "action": out.action})
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--configs", nargs="+", default=["base"])
    ap.add_argument("--g-timeout", type=float, default=30.0)
    ap.add_argument("--skip-g", action="store_true")
    ap.add_argument("--skip-l", action="store_true")
    ap.add_argument("--out", default="out/tuning/hasil.csv")
    a = ap.parse_args()
    inst = pickle.loads(CACHE.read_bytes()) if CACHE.exists() else build_instances()
    out = Path(a.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    new = not out.exists()
    with open(out, "a", newline="", encoding="utf-8") as f:
        w = None
        for name in a.configs:
            P = load_params(planner_yaml=REV14, search=parse_config(name))
            rows = ([] if a.skip_g else run_G(P, inst, a.g_timeout)) + ([] if a.skip_l else run_L(P))
            for r in rows:
                r = {"config": name, **r}
                if w is None:
                    w = csv.DictWriter(f, fieldnames=list(r))
                    if new:
                        w.writeheader()
                w.writerow(r)
                f.flush()
            g = [r for r in rows if r["set"] == "G"]
            lr = [r for r in rows if r["set"] == "L"]
            msg = f"{name:>14}: "
            if g:
                msg += (f"G ok {sum(r['ok'] for r in g)}/{len(g)}, t median {np.median([r['time'] for r in g]):.2f} s, "
                        f"exp median {np.median([r['exp'] for r in g]):.0f}; ")
            if lr:
                msg += (f"L ok {sum(r['ok'] for r in lr)}/{len(lr)}, t_rep p95 "
                        f"{np.percentile([r['time'] for r in lr], 95):.2f} s")
            print(msg, flush=True)


if __name__ == "__main__":
    main()
