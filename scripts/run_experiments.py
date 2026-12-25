"""Pengambilan data Subbab 3.3 dengan konfigurasi terkunci (configs/planner_evaluasi.yaml). Bisa dilanjutkan.

    python -m scripts.run_experiments --fase global  --jobs 4     # 182 instans G: B0, B1 (1x); B2, B3, P (30 seed)
    python -m scripts.run_experiments --fase replan  --jobs 2     # 147 instans L: RP0 (1x); RP1, RP2 (30 seed)
    python -m scripts.run_experiments --fase sensitivitas         # metode P, set tuning, satu faktor
    tambahkan --smoke untuk 2 instans per variasi dan 3 seed (keluaran di out/smoke)
"""
import argparse
from collections import defaultdict
from pathlib import Path

from hapso.experiments import runner as R
from hapso.experiments import scenarios as S

# satu faktor berubah, lainnya tetap; "dasar" = konfigurasi terkunci
FACTORS = {"dasar": {}, "r_m 0.1": {"r_m": 0.1}, "r_m 0.4": {"r_m": 0.4},
           "N_p 20": {"pso": {"N_p": 20}}, "N_p 80": {"pso": {"N_p": 80}},
           "K_max 30": {"pso": {"K_max": 30}}, "K_max 120": {"pso": {"K_max": 120}},
           "m_max 4": {"pso": {"m_max": 4}}, "m_max 16": {"pso": {"m_max": 16}},
           "W1": {"pso": {"weights": "W1"}}, "W2": {"pso": {"weights": "W2"}}, "W3": {"pso": {"weights": "W3"}},
           "eps 0.1x": 0.1, "eps 10x": 10.0}


def few(scs, n):
    seen = defaultdict(int)
    out = []
    for s in scs:
        k = (s["group"], s["variation"])
        if seen[k] < n:
            seen[k] += 1
            out.append(s)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--fase", choices=["global", "replan", "sensitivitas"], required=True)
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--seeds", type=int, default=30)
    ap.add_argument("--smoke", action="store_true")
    ap.add_argument("--config", default="evaluasi", help="nama config (configs/planner_<nama>.yaml)")
    ap.add_argument("--metode", nargs="+", help="batasi metode/strategi")
    ap.add_argument("--sub", help="nama subfolder keluaran (default: nama fase)")
    ap.add_argument("--cache", help="folder cache persiapan yang dipakai ulang")
    ap.add_argument("--out", default="hasil_evaluasi")
    a = ap.parse_args()
    out, seeds = Path(a.out), a.seeds
    scs = S.load(split="tuning" if a.fase == "sensitivitas" else "evaluasi")
    if a.smoke:
        out, seeds, scs = Path("out/smoke"), 3, few(scs, 2)
    log = lambda *m: print(*m, flush=True)
    if a.fase == "global":
        R.execute([s for s in scs if s["group"][0] == "G"], a.metode or R.GLOBAL_METHODS, range(seeds),
                  out / (a.sub or "global") / "runs.csv", cfg=a.config, jobs=a.jobs, cache=a.cache, log=log)
    elif a.fase == "replan":
        R.execute([s for s in scs if s["group"][0] == "L"], a.metode or R.LOCAL_METHODS, range(seeds),
                  out / (a.sub or "replan") / "runs.csv", cfg=a.config, jobs=a.jobs, cache=a.cache, log=log)
    else:
        P = R.params()
        scs = few([s for s in scs if s["group"][0] == "G"], 4)
        for name, over in FACTORS.items():
            if isinstance(over, float):
                over = {"pso": {"eps_S": over * P.pso.eps_S, "eps_delta": over * P.pso.eps_delta}}
            f = name.replace(" ", "_").replace(".", "p")
            R.execute(scs, ["P"], range(3 if a.smoke else 5), out / "sensitivitas" / f"{f}.csv", over=over, jobs=a.jobs,
                      cache=Path("out/eval_cache") / ("sens_" + (f if "r_m" in over else "dasar")), audit_seed=None, log=log)


if __name__ == "__main__":
    main()
