"""Tuning fungsi objektif pada set tuning G (Subbab 2.8 / 3.2.2.4).

1. epsilon_S, epsilon_delta = 1% median nilai bukan nol J_smooth, J_steering pada P0 set tuning.
2. Bandingkan set bobot W1-W3 (metode P) dengan metrik mentah: panjang, clearance, kehalusan, kemudi.

    python -m scripts.tune_objective --search '{"h_weight": 2.0}' --seeds 0 1
    python -m scripts.tune_objective --search '{...}' --pso '{"node_spacing_max": 3.0}' --jobs 4
"""
import argparse
import csv
import json
import multiprocessing as mp
import pickle
from pathlib import Path

import numpy as np

from hapso.optim.objective import epsilon_from_tuning, path_components
from hapso.params import load_params, weight_set
from hapso.path.builder import from_segments
from hapso.planner import plan
from hapso.search.heuristic import HolonomicHeuristic
from hapso.search.hybrid_astar import HybridAStar, clearance
from scripts.tune import CACHE, REV14, build_instances


def raw_metrics(path, P, gm):
    c = path_components(path, P, gm)
    d = clearance(gm, path.x, path.y, path.theta, P.env.circle_x, P.env.rho)
    return {"length": float(c.length), "d_min": float(d.min()), "d_mean": float(d.mean()),
            "J_smooth": float(c.smooth), "J_steer": float(c.steer), "kappa_max": float(np.abs(path.kappa).max())}


def _weight_run(a):
    """Satu run metode P untuk satu set bobot, instans, dan seed."""
    P, wname, (name, gm, s, g, hh), seed = a
    r = plan(P, gm, s, g, method="P", seed=seed, weights=weight_set(wname), heuristic=hh)
    if r.status != "OK":
        return {"weights": wname, "inst": name, "seed": seed, "ok": False}
    m, m0 = raw_metrics(r.path, P, gm), raw_metrics(r.p0, P, gm)
    return {"weights": wname, "inst": name, "seed": seed, "ok": True, "chosen": r.chosen,
            "t_pso": round(r.t_pso, 2), **{k: round(v, 5) for k, v in m.items()},
            **{f"{k}_P0": round(v, 5) for k, v in m0.items()}}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--search", default="{}", help="override search (JSON), sama dengan config tuning terpilih")
    ap.add_argument("--pso", default="{}", help="override pso (JSON), mis. node_spacing_max")
    ap.add_argument("--jobs", type=int, default=1, help="proses paralel; > 1 membuat t_pso tidak sebanding")
    ap.add_argument("--seeds", type=int, nargs="+", default=[0, 1])
    ap.add_argument("--timeout", type=float, default=30.0)
    ap.add_argument("--out", default="out/tuning")
    a = ap.parse_args()
    search, pso_over = json.loads(a.search), json.loads(a.pso)
    P = load_params(planner_yaml=REV14, search=search, pso=pso_over)
    inst = pickle.loads(CACHE.read_bytes()) if CACHE.exists() else build_instances()
    inst = [i for i in inst if i[0].startswith("G5")]

    # 1. epsilon dari P0
    p0s, S, D = [], [], []
    for name, gm, s, g in inst:
        hh = HolonomicHeuristic(gm, g[:2], P.inflation_radius, P.search.h_factor)
        import time
        res = HybridAStar(P, gm).search(s, g, heuristic=hh, deadline=time.perf_counter() + a.timeout)
        if not res.success:
            print(f"{name}: P0 gagal ({res.reason}), dilewati")
            continue
        p0 = from_segments(res.segments, P, gm.version)
        c = path_components(p0, P, gm)
        S.append(float(c.smooth))
        D.append(float(c.steer))
        p0s.append((name, gm, s, g, hh))
    eps_S, eps_d = epsilon_from_tuning(S), epsilon_from_tuning(D)
    print(f"P0 tersedia {len(p0s)}/{len(inst)}; J_smooth P0 median {np.median(S):.4g}, "
          f"J_steering P0 median {np.median(D):.4g}")
    print(f"eps_S = {eps_S:.4g} m^-3, eps_delta = {eps_d:.4g} rad^2/m")

    # 2. set bobot
    pso = {**pso_over, "eps_S": eps_S, "eps_delta": eps_d}
    P = load_params(planner_yaml=REV14, search=search, pso=pso)
    tasks = [(P, wname, p, seed) for wname in ("W1", "W2", "W3") for p in p0s for seed in a.seeds]
    rows = []
    with mp.Pool(a.jobs) as pool:
        for row in pool.imap(_weight_run, tasks, chunksize=1):
            rows.append(row)
            print(row, flush=True)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    keys = sorted({k for r in rows for k in r}, key=lambda k: list(rows[-1]).index(k) if k in rows[-1] else 99)
    with open(out / "bobot.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    print("\nmedian per set bobot (rasio terhadap P0 instans yang sama):")
    for wname in ("W1", "W2", "W3"):
        rs = [r for r in rows if r["weights"] == wname and r["ok"]]
        if not rs:
            continue
        rat = lambda k: np.median([r[k] / r[f"{k}_P0"] for r in rs if r[f"{k}_P0"] > 0])  # noqa: E731
        print(f"{wname}: ok {len(rs)}/{sum(r['weights'] == wname for r in rows)}, panjang {rat('length'):.3f}, "
              f"d_min {np.median([r['d_min'] for r in rs]):.3f} m, d_mean {np.median([r['d_mean'] for r in rs]):.3f} m, "
              f"J_smooth {rat('J_smooth'):.3f}, J_steer {rat('J_steer'):.3f}, kappa_max "
              f"{np.median([r['kappa_max'] for r in rs]):.3f}")
    Path(out / "epsilon.json").write_text(json.dumps({"eps_S": eps_S, "eps_delta": eps_d, "n_p0": len(p0s),
                                                      "search": search, "pso": pso_over}, indent=2))


if __name__ == "__main__":
    main()
