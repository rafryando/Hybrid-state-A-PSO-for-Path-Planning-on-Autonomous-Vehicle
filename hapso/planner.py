"""Alur perencanaan Hybrid A*-PSO: P0 -> PSO -> pemilihan kandidat akhir (Subbab 3.2.2.4).

Metode: B0 (Hybrid A* tanpa optimasi), B1 (penghalusan gradien konjugat), B3 (Hybrid A* + PSO standar), P (usulan: SIW + SOBL).
plan_iter() adalah generator (untuk antarmuka live); plan() menjalankannya sampai selesai.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field

from hapso.optim.objective import normalizer_from_p0, path_components
from hapso.optim.pso import RoutePSO
from hapso.path.builder import from_segments
from hapso.path.validator import validate
from hapso.search.hybrid_astar import HybridAStar


@dataclass
class PlanResult:
    status: str                       # 'OK' atau 'HOLD'
    path: object = None               # jalur yang dikirim (Path) atau None
    chosen: str | None = None         # 'G' atau 'P0'
    failsafe: bool = False            # hanya P0 yang layak
    p0: object = None
    g: object = None
    search: object = None
    pso: object = None
    J: dict = field(default_factory=dict)
    validation: dict = field(default_factory=dict)
    t_search: float = 0.0
    t_pso: float = 0.0
    t_total: float = 0.0
    deviation_ps_p0: float = math.nan
    reason: str = ""


def path_J(path, norm, P, gm):
    c = path_components(path, P, gm)
    return float(norm.J(c))


def plan_iter(P, gm, start, goal, method="P", seed=0, weights=None, heuristic=None, deadline=None,
              start_mode="F", start_ikappa=2, max_expansions=None, pso_deadline=None, progress_every=400,
              validate_p0=True, steer_step_search=None, search=None, b1_weights=None):
    """validate_p0=False hanya untuk eksperimen ablasi: P0 menjadi kandidat tanpa diperiksa validator.
    steer_step_search (rad): batas lompatan sudut roda di pencarian saja (ablasi); None = nilai naskah 9 deg.
    search: SearchResult Hybrid A* yang sudah ada (deterministik, dipakai ulang antar seed); waktunya tetap
    dihitung ke t_total."""
    t0 = time.perf_counter()
    res = search
    if search is None:
        astar = HybridAStar(P, gm, steer_step_max=steer_step_search)
        for ev in astar.search_iter(start, goal, start_mode, start_ikappa, heuristic, deadline,
                                    max_expansions, progress_every):
            if ev["type"] == "done":
                res = ev["result"]
            else:
                yield ev
    else:
        t0 -= search.time
    out = PlanResult("HOLD", search=res, t_search=res.time)
    if not res.success:
        out.reason = f"hybrid_astar:{res.reason}"
        out.t_total = time.perf_counter() - t0
        yield {"type": "done", "result": out}
        return
    p0 = from_segments(res.segments, P, gm.version)
    out.p0 = p0
    yield {"type": "p0", "path": p0, "search": res}
    norm = normalizer_from_p0(p0, P, gm, weights)

    cands = []
    v0 = validate(p0, P, gm) if validate_p0 else None
    if v0 is not None:
        out.validation["P0"] = v0
    out.J["P0"] = path_J(p0, norm, P, gm)
    if v0 is None or v0.ok:
        cands.append(("P0", out.J["P0"], p0))
    if method in ("P", "B3"):
        tp = time.perf_counter()
        opt = RoutePSO(p0, P, gm, method, seed, weights)
        yield {"type": "pso_start", "pso": opt, "ps": opt.path([0 * x for x in opt.X], gm.version)}
        for ev in opt.iterate(pso_deadline):
            yield ev
        out.t_pso = time.perf_counter() - tp
        g = opt.path(map_version=gm.version)
        out.g, out.pso = g, opt
        vg = validate(g, P, gm)
        out.validation["G"] = vg
        out.J["G"] = path_J(g, norm, P, gm)
        out.J["P_s"] = opt.stats.J_ps
        out.deviation_ps_p0 = opt.deviation_ps_p0()
        if vg.ok:
            cands.append(("G", out.J["G"], g))
    elif method == "B1":                                    # Hybrid A* + penghalusan gradien konjugat
        from hapso.baselines.b1_dolgov import smooth
        tp = time.perf_counter()
        g = smooth(p0, P, gm, b1_weights)
        out.t_pso = time.perf_counter() - tp                # waktu pascaproses
        out.g = g
        vg = validate(g, P, gm)
        out.validation["G"] = vg
        out.J["G"] = path_J(g, norm, P, gm)
        if vg.ok:
            cands.append(("G", out.J["G"], g))
    if cands:
        name, J, path = min(cands, key=lambda c: c[1])
        out.status, out.chosen, out.path = "OK", name, path
        out.failsafe = method in ("P", "B3", "B1") and name == "P0" and "G" not in [c[0] for c in cands]
        out.reason = "failsafe_p0" if out.failsafe else "ok"
    else:
        out.reason = "validator_rejected_all"   # tidak mengirim jalur: HOLD
    out.t_total = time.perf_counter() - t0
    yield {"type": "done", "result": out}


def plan(P, gm, start, goal, **kw):
    kw.setdefault("progress_every", 0)
    for ev in plan_iter(P, gm, start, goal, **kw):
        if ev["type"] == "done":
            return ev["result"]
