"""Eksekusi metode x instans x seed (Subbab 3.3), paralel dan bisa dilanjutkan.

Tahap 1 (persiapan, sekali per instans, disimpan di cache): pencarian Hybrid A* dan A* B2 (deterministik), serta
jalur awal L (metode P seed 0) dan letak rintangannya. Tahap 2: metode/strategi x seed, baris CSV ditambahkan begitu
tugas selesai; saat dijalankan ulang, kombinasi (id, metode, seed) yang sudah ada dilewati.
"""
from __future__ import annotations

import csv
import math
import multiprocessing as mp
import os
import pickle
import time
from pathlib import Path

for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS"):
    os.environ.setdefault(_v, "1")

import numpy as np
import yaml

from hapso.baselines import astar_pso, b2_apso, b5_fd_dwa
from hapso.experiments import scenarios as S
from hapso.experiments.metrics import audit_clearance, lateral_deviation, path_metrics, violations
from hapso.optim.objective import normalizer_from_p0, path_components
from hapso.params import load_params, planner_config_path
from hapso.path.builder import from_segments
from hapso.planner import plan
from hapso.replan.local import HOLD, LocalReplanner, nearest_index
from hapso.replan.sim import VehicleSim, place_for_dhit
from hapso.search.hybrid_astar import HybridAStar, clearance

GLOBAL_METHODS = ("B0", "B1", "B2", "B3", "B4", "B5", "P")
LOCAL_METHODS = ("RP0", "RP1", "RP2", "RP3")
DETERMINISTIC = ("B0", "B1", "B5", "RP0", "RP3")
G_COLS = ["id", "group", "variation", "split", "method", "seed", "status", "chosen", "failsafe", "reason", "search_ok",
          "search_reason", "expansions", "t_search", "t_post", "t_global", "J", "J_P0", "J_Ps", "J_cand", "panjang",
          "d_min", "d_rata", "J_smooth", "J_steer", "J_clear", "kappa_maks", "ganti_mode", "henti", "n_viol_kin",
          "d_min_poly", "viol_cand", "iter_pso", "dev_ps_p0", "audit_d_min"]
L_COLS = ["id", "group", "variation", "split", "method", "seed", "status_rep", "status_akhir", "action", "t_rep", "t_rep_2",
          "used_pso", "attempts", "valid", "n_viol_kin", "d_min_poly", "dev_lateral", "pct_ganti", "galat_pos",
          "galat_heading_deg", "tambah_panjang", "ganti_mode", "henti", "J_smooth", "hold", "aman_berhenti", "r8_action",
          "t_r8", "t_pulih", "audit_d_min", "t_fd"]


def params(cfg="evaluasi", over=None):
    return load_params(planner_yaml=planner_config_path(cfg), **pickle.loads(pickle.dumps(over or {})))


def baseline_config(cfg="evaluasi"):
    d = yaml.safe_load(planner_config_path(cfg).read_text(encoding="utf-8")).get("baselines", {})
    return {"b1_weights": tuple(d.get("b1_weights", (1.0, 100.0, 1.0, 0.7))), "b2_spacing": d.get("b2_spacing"), "b5": d.get("b5", {})}


def _r(v, n=5):
    return round(v, n) if isinstance(v, float) else v


# ------------------------------------------------------------------ global
def prepare_global(sc, P, b2_spacing=None):
    gm, s, g, _ = S.instance(sc, P)
    res = HybridAStar(P, gm).search(s, g)              # waktu pencarian termasuk heuristik h_h
    res.heuristic = res.explored = None
    return {"search": res, "astar": b2_apso.prepare(P, gm, s, g, b2_spacing)}


def run_global(sc, prep, method, seed, P, base, audit=False, inst=None):
    gm, s, g, _ = inst or S.instance(sc, P)
    res = prep["search"]
    row = {k: sc[k] for k in ("id", "group", "variation", "split")}
    norm = None
    if method in ("B2", "B4", "B5") and res.success:                       # J dinormalkan P0 Hybrid A* instans yang sama
        norm = normalizer_from_p0(from_segments(res.segments, P, gm.version), P, gm)
    if method in ("B2", "B4"):
        A = prep["astar"]
        if not A.success:
            return {**row, "method": method, "seed": seed, "status": HOLD, "failsafe": False, "reason": "astar_gagal",
                    "search_ok": False, "expansions": A.expansions, "t_search": _r(A.time), "t_global": _r(A.time)}
        r = (b2_apso if method == "B2" else astar_pso).run(P, gm, s, g, A, seed)
        ok, why, n_exp, it = True, "goal", A.expansions, r.pso["iterations"]
        if norm is not None:
            r.J["G"] = float(norm.J(path_components(r.g, P, gm)))
    elif method == "B5":
        r = b5_fd_dwa.run(P, gm, s, g, b5_fd_dwa.config(base.get("b5")))
        ok, why, n_exp, it = len(r.fd["points"]) > 0, "goal", r.fd["expansions"], 0
        if norm is not None and r.chosen:
            r.J["G"] = float(norm.J(path_components(r.g, P, gm)))
    else:
        r = plan(P, gm, s, g, method=method, seed=seed, search=res, b1_weights=base["b1_weights"])
        ok, why, n_exp = res.success, res.reason, res.expansions
        it = sum(r.pso.stats.iterations) if r.pso is not None else 0
        norm = normalizer_from_p0(r.p0, P, gm) if r.p0 is not None else None
    row.update(method=method, seed=seed, status=r.status, chosen=r.chosen, failsafe=r.failsafe, reason=r.reason,
               search_ok=ok, search_reason=why, expansions=n_exp, t_search=_r(r.t_search), t_post=_r(r.t_pso),
               t_global=_r(r.t_total), iter_pso=it, dev_ps_p0=_r(r.deviation_ps_p0),
               J_P0=_r(r.J.get("P0", math.nan)), J_Ps=_r(r.J.get("P_s", math.nan)), J_cand=_r(r.J.get("G", math.nan)),
               viol_cand="+".join(r.validation["G"].kinds()) if "G" in r.validation else "")
    if r.path is not None:
        row.update({k: _r(v) for k, v in path_metrics(r.path, P, gm, norm).items()})
        n, d, _ = violations(r.path, P, gm)
        row.update(n_viol_kin=n, d_min_poly=_r(d))
        if audit:
            row["audit_d_min"] = _r(audit_clearance(r.path, P, gm))
    return row


# ------------------------------------------------------------------ lokal
def _place(P, gm, path, sh, d_hit, s_min=0.0):
    """(s_c, s_hit) kendaraan sehingga jarak ke tabrakan pertama = d_hit; s_hit None bila jalur tidak terpotong."""
    test = gm.copy()
    test.add_obstacles([S.to_obstacle(sh)], margin=P.env.d_safe + P.env.rho)
    bad = np.flatnonzero(clearance(test, path.x, path.y, path.theta, P.env.circle_x, P.env.rho) < P.env.d_margin)
    if len(bad):
        s_hit = float(path.s[bad[0]])
        return max(s_hit - d_hit, s_min), s_hit
    c = S.Polygon(sh["pts"]).centroid.coords[0] if sh["type"] == "poly" else (sh["x"], sh["y"])
    return max(float(path.s[nearest_index(path, *c)]) - d_hit, s_min), None


def prepare_local(sc, P):
    gm, s, g, _ = S.instance(sc, P)
    r = plan(P, gm, s, g, method="P", seed=0)
    if r.path is None:
        return {"path": None, "reason": r.reason}
    p = r.path
    goal = (float(p.x[-1]), float(p.y[-1]), float(p.theta[-1]))
    shapes = []
    for e in sc["events"]:
        if "on_path" in e:
            o = e["on_path"]
            (x, y, rad), _, _ = place_for_dhit(P, gm, p, o["s"], o["lateral"], o["r"], e["d_hit"])
            shapes.append(S._circle(x, y, rad))
        else:
            shapes.append(e["shape"])
    return {"path": p, "goal": goal, "shapes": shapes, "hit": _place(P, gm, p, shapes[0], sc["events"][0]["d_hit"]),
            "chosen": r.chosen}


def _simpan(f, obj):
    """Tulis pickle secara atomik. Proses lain boleh menulis isi yang sama lebih dulu (di Windows rename akan gagal)."""
    tmp = f.with_suffix(f".tmp{os.getpid()}")
    tmp.write_bytes(pickle.dumps(obj))
    try:
        os.replace(tmp, f)
    except PermissionError:                                 # Windows: berkas tujuan sedang dibaca proses lain
        if not f.exists():
            raise
        tmp.unlink()


def _r8_cache(folder, key):
    """Pencarian R8 deterministik untuk pose henti yang sama: simpan di disk, dipakai ulang antar seed/strategi."""
    info = {"cached": 0.0}

    def get(fn):
        f = None if folder is None else Path(folder) / f"r8_{key}.pkl"
        if f is not None and f.exists():
            res = pickle.loads(f.read_bytes())
            info["cached"] = res.time                       # waktu pencarian tetap dihitung ke t_r8
            return res
        res = fn()
        res.heuristic = res.explored = None
        if f is not None:
            _simpan(f, res)
        return res
    return get, info


def run_local(sc, prep, method, seed, P, audit=False, inst=None, cache=None, b5=None, at_stop=None):
    """at_stop(lr, pose): bila diisi, dipanggil saat kendaraan berhenti (HOLD) sebagai ganti R8, lalu run selesai."""
    row = {**{k: sc[k] for k in ("id", "group", "variation", "split")}, "method": method, "seed": seed}
    path0 = prep["path"]
    if path0 is None or prep["hit"][1] is None:
        return {**row, "status_rep": "TANPA_JALUR_AWAL" if path0 is None else "TIDAK_TERPOTONG"}
    gm = (inst or S.instance(sc, P))[0].copy()
    gm.edt()
    lr = LocalReplanner(P, gm, path0, prep["goal"], method, seed=seed, b5=b5)
    outs, t_reps, r8, s_min, safe = [], [], None, 0.0, True
    seg_rows = []
    for sh, e in zip(prep["shapes"], sc["events"]):
        old = lr.path
        s_c, s_hit = _place(P, gm, old, sh, e["d_hit"], s_min)
        sim = VehicleSim(P, old)
        sim.s = s_c
        t0 = time.perf_counter()
        out = lr.on_obstacles([S.to_obstacle(sh)], sim.pose_fn(time.perf_counter, t0))
        outs.append(out)
        t_reps.append(out.t_rep)
        if out.path is not None:
            new, k = out.path, out.k
            rem = max(float(old.s[-1] - old.s[k["k_c"]]), 1e-9)
            seg, kb = out.segment, k["k_b"]
            n, d, _ = violations(new, P, gm)
            m = path_metrics(new, P, gm)
            q = prep["goal"] if method != "RP2" else (old.x[kb], old.y[kb], old.theta[kb])
            seg_rows.append({"valid": n == 0 and d >= P.env.d_margin, "n_viol_kin": n, "d_min_poly": d,
                             "dev_lateral": lateral_deviation(new, old),
                             "pct_ganti": 100 * float(old.s[kb] - old.s[k["k_a"]]) / rem,
                             "galat_pos": float(math.hypot(seg.x[-1] - q[0], seg.y[-1] - q[1])),
                             "galat_heading_deg": abs(math.degrees(math.remainder(float(seg.theta[-1] - q[2]), 2 * math.pi))),
                             "tambah_panjang": m["panjang"] - rem, "ganti_mode": m["ganti_mode"], "henti": m["henti"],
                             "J_smooth": m["J_smooth"],
                             **({"audit_d_min": audit_clearance(new, P, gm)} if audit else {})})
            s_min = P.vehicle.u_max * (out.t_rep + P.replan.t_lat)
        if out.status == HOLD:                                       # rem lalu R8
            u = P.vehicle.u_max
            s_stop = min(s_c + u * (out.t_rep + P.replan.t_lat) + P.d_stop, float(old.s[-1]))
            safe &= s_hit is None or s_stop < s_hit + 1e-9
            sim.s = min(math.ceil(s_stop * 10 - 1e-6) / 10, float(old.s[-1]))     # dibulatkan 0.1 m (cache R8)
            if at_stop is not None:
                at_stop(lr, sim.pose())
                break
            cap = P.replan.r8_n_max if ">" in lr.r8 else None          # pencarian berbatas punya kunci cache sendiri
            get, info = _r8_cache(cache if old is path0 else None, f"{sc['id']}_{sim.s:.1f}" + (f"_n{cap}" if cap else ""))
            t0 = time.perf_counter()
            r8 = lr.recover(sim.pose(), get_search=get)
            t_r8 = time.perf_counter() - t0 + info["cached"]
            row.update(r8_action=r8.action, t_r8=_r(t_r8),
                       t_pulih=_r(P.replan.t_lat + u / P.vehicle.a_dec + t_r8) if r8.status != HOLD else math.nan)
            if r8.path is not None:
                n, d, _ = violations(r8.path, P, gm)
                seg_rows.append({"valid": n == 0 and d >= P.env.d_margin, "n_viol_kin": n, "d_min_poly": d,
                                 **({"audit_d_min": audit_clearance(r8.path, P, gm)} if audit else {})})
            s_min = 0.0
            if r8.status == HOLD:
                break
    agg = {"valid": min, "d_min_poly": min, "audit_d_min": min, "n_viol_kin": sum, "ganti_mode": sum, "henti": sum,
           "tambah_panjang": sum, "J_smooth": sum}
    for c in ("valid", "n_viol_kin", "d_min_poly", "dev_lateral", "pct_ganti", "galat_pos", "galat_heading_deg",
              "tambah_panjang", "ganti_mode", "henti", "J_smooth", "audit_d_min"):
        v = [x[c] for x in seg_rows if c in x]
        if v:
            z = agg.get(c, max)(v)
            row[c] = _r(float(z)) if not isinstance(z, (bool, int, np.bool_)) else (bool(z) if c == "valid" else int(z))
    row.update(status_rep=HOLD if any(o.status == HOLD for o in outs) else "OK", status_akhir=lr.status,
               action="|".join(o.action for o in outs), t_rep=_r(max(t_reps)),
               t_rep_2=_r(t_reps[1]) if len(t_reps) > 1 else math.nan, used_pso=any(o.used_pso for o in outs),
               t_fd=_r(float(np.nanmax([o.t_fd for o in outs]))) if any(o.t_fd == o.t_fd for o in outs) else math.nan,
               attempts=sum(o.attempts for o in outs), hold=any(o.status == HOLD for o in outs), aman_berhenti=bool(safe))
    return row


# ------------------------------------------------------------------ paralel
_ctx = {}


def _init(cfg, over, cache, variants=None):
    over = dict(over or {})
    base = {**baseline_config(cfg), **over.pop("baselines", {})}
    _ctx.clear()
    _ctx.update(P=params(cfg, over), base=base, cache=Path(cache), inst=(None, None),
                variants={k: (m, params(cfg, o)) for k, (m, o) in (variants or {}).items()})


def _prep_file(sc):
    return _ctx["cache"] / f"{sc['id'].replace('%', 'pc')}.pkl"


def _prep_task(sc):
    f = _prep_file(sc)
    if not f.exists():
        P = _ctx["P"]
        d = prepare_global(sc, P, _ctx["base"]["b2_spacing"]) if sc["group"][0] == "G" else prepare_local(sc, P)
        _simpan(f, d)
    return sc["id"]


def _run_task(a):
    sc, name, seeds, audit_seed = a
    if _ctx["inst"][0] != sc["id"]:
        _ctx["inst"] = (sc["id"], S.instance(sc, _ctx["P"]))
    method, P = _ctx["variants"].get(name, (name, _ctx["P"]))
    inst, prep, rows = _ctx["inst"][1], pickle.loads(_prep_file(sc).read_bytes()), []
    for seed in seeds:
        kw = {"audit": seed == audit_seed, "inst": inst}
        rows.append(run_global(sc, prep, method, seed, P, _ctx["base"], **kw) if sc["group"][0] == "G"
                    else run_local(sc, prep, method, seed, P, cache=_ctx["cache"], b5=_ctx["base"]["b5"], **kw))
        rows[-1]["method"] = name
    return rows


def execute(scs, methods, seeds, out, cfg="evaluasi", over=None, jobs=4, cache=None, chunk=5, log=print, audit_seed=0,
            variants=None):
    """Jalankan semua kombinasi yang belum ada di berkas CSV `out`.

    variants {nama: (strategi, override)}: varian replan (hanya bagian replan) dalam satu proses, berselang-seling per instans
    sehingga waktu antar varian diukur pada kondisi mesin yang sama."""
    assert all(set(o) <= {"replan"} for _, o in (variants or {}).values())          # jalur awal dan cache R8 dipakai bersama
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    cache = Path(cache or Path("out") / "eval_cache" / out.stem)
    cache.mkdir(parents=True, exist_ok=True)
    cols = G_COLS if scs[0]["group"][0] == "G" else L_COLS
    done = set()
    if out.exists():
        with open(out, newline="", encoding="utf-8") as f:
            done = {(r["id"], r["method"], int(r["seed"])) for r in csv.DictReader(f)}
    tasks = []
    for sc in scs:
        for m in methods:
            todo = [s for s in ([0] if m in DETERMINISTIC else seeds) if (sc["id"], m, s) not in done]
            tasks += [(sc, m, todo[i:i + chunk], audit_seed) for i in range(0, len(todo), chunk)]
    total = sum(len(t[2]) for t in tasks)
    log(f"{out}: {len(done)} baris sudah ada, {total} eksekusi tersisa")
    if not tasks:
        return
    need = {t[0]["id"] for t in tasks}
    with mp.Pool(jobs, initializer=_init, initargs=(cfg, over, str(cache), variants)) as pool:
        t0 = time.perf_counter()
        for k, _ in enumerate(pool.imap_unordered(_prep_task, [s for s in scs if s["id"] in need]), 1):
            if k % 20 == 0:
                log(f"persiapan {k}/{len(need)} ({time.perf_counter() - t0:.0f} s)")
        t0, n = time.perf_counter(), 0
        new = not out.exists()
        with open(out, "a", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, cols, extrasaction="ignore")
            if new:
                w.writeheader()
            for k, rows in enumerate(pool.imap_unordered(_run_task, tasks), 1):
                w.writerows(rows)
                f.flush()
                n += len(rows)
                if k % max(1, len(tasks) // 40) == 0:
                    el = time.perf_counter() - t0
                    log(f"{n}/{total} eksekusi, {el:.0f} s, sisa ~{el / n * (total - n) / 60:.0f} menit")
    log(f"selesai {out}: {n} eksekusi, {time.perf_counter() - t0:.0f} s")
