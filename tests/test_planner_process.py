"""Uji proses perencana antarmuka (hapso/ui/planner_process.py)."""
import json
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import pytest

from hapso.params import load_params
from hapso.sim.playback import Playback, load_playback_params
from hapso.ui.planner_process import PlannerProcess, PlannerService

BASE = json.loads((Path(__file__).parent / "data" / "baseline_gui_45_23.json").read_text(encoding="utf-8"))
ROUTE = dict(start=45, goal=23, method="P", weights="W1", seed=1)


def run(service, kind, **kw):
    service.events.clear()
    service.handle(kind, kw)
    return {e["type"]: e for e in service.events}


@pytest.fixture(scope="module", autouse=True)
def config_aplikasi():
    """Antarmuka memakai config final, sedangkan tes lain memakai config naskah (conftest.py)."""
    with pytest.MonkeyPatch.context() as m:
        m.setenv("HAPSO_PLANNER", "final")
        yield


@pytest.fixture(scope="module")
def service(config_aplikasi):
    events = []
    s = PlannerService(events.append)
    s.events = events
    return s


@pytest.fixture(scope="module")
def planned(service):
    return run(service, "plan", **ROUTE)


def test_metrik_identik_dengan_baseline(planned):
    d = planned["done"]
    got = {"J_P0": d["J"]["P0"], "J_Ps": d["J"]["P_s"], "J_G": d["J"]["G"], "panjang": d["path"].length,
           "clearance_lingkaran": d["check"]["clearance"], "kappa_maks": float(np.abs(d["path"].kappa).max()),
           "deviasi": d["deviation"]}
    for k, v in got.items():
        assert v == pytest.approx(BASE[k], rel=1e-9), k
    assert int(d["path"].stop.sum()) == BASE["tanda_henti"] and len(d["path"]) == BASE["sampel"]
    assert d["check"] == {"ok": True, "kinds": [], "clearance": d["check"]["clearance"], "shape": "lingkaran"}


def replan(service, path, s_vehicle, strategy="RP2", ob=(-32.0, 95.4, 0.6)):
    pb = Playback(load_params(), path, load_playback_params(), u_set=1.5)
    while pb.s < s_vehicle:
        pb.advance(0.01)
    return pb, run(service, "obstacle", obstacles=[ob], vehicle=pb, strategy=strategy, budget=1.0, seed=1)


def test_perbaikan_disambung_di_titik_deteksi_dan_ulangi_mengembalikan_rencana_awal(service, planned):
    path = planned["done"]["path"]
    pb, ev = replan(service, path, 4.0)
    out = ev["replan"]
    assert out["status"] == "OK" and out["path"] is not None and out["t_rep"] < 1.2
    k = int(round(out["offset"] / 0.05))
    assert out["offset"] == pytest.approx(path.s[k], abs=0.02) and abs(out["offset"] - 4.0) < 0.05
    assert (out["path"].x[0], out["path"].y[0]) == pytest.approx((np.interp(out["offset"], path.s, path.x),
                                                                  np.interp(out["offset"], path.s, path.y)))
    check = ev["check"]["check"]
    assert check["ok"] and check["clearance"] >= load_params().env.d_margin
    assert service.gm.version == 1
    back = run(service, "reset")["reset"]
    assert service.gm.version == 0 and np.array_equal(back["path"].x, path.x) and np.array_equal(service.lr.path.x, path.x)


def test_ganti_strategi_ikut_mengganti_metode_pemulihan(service, planned):
    run(service, "reset")
    replan(service, planned["done"]["path"], 4.0, strategy="RP0")
    assert service.lr.strategy == "RP0" and service.lr.r8 == "B0"
    run(service, "reset")


def test_pemulihan_setelah_hold(service, planned):
    run(service, "reset")
    path = planned["done"]["path"]
    pb, ev = replan(service, path, 6.0, ob=(float(path.x[160]), float(path.y[160]), 0.6))        # 2 m di depan
    assert ev["replan"]["status"] == "HOLD" and ev["replan"]["path"] is None
    pb.hold()
    pb.advance(3.0)
    out = run(service, "recover", pose=pb.pose(), method="P")["recover"]
    if out["status"] == "OK":
        assert (out["path"].x[0], out["path"].y[0]) == pytest.approx(pb.pose()[:2], abs=1e-6) and out["r8"]
    run(service, "reset")


def test_awal_sama_dengan_tujuan_dilaporkan_dengan_kalimat_biasa(service):
    ev = run(service, "plan", **{**ROUTE, "start": 45, "goal": 45})
    assert set(ev) == {"error"} and "berbeda" in ev["error"]["text"]


def test_proses_terpisah_mengabaikan_hasil_tugas_lama():
    p = PlannerProcess()
    try:
        first = p.send("plan", **ROUTE)
        time.sleep(0.2)
        second = p.send("plan", **{**ROUTE, "seed": 2})
        assert second > first and p.busy
        events, t0 = [], time.perf_counter()
        while p.busy and time.perf_counter() - t0 < 60:
            events += p.poll()
            time.sleep(0.01)
        assert {e["job"] for e in events} == {second} and [e["type"] for e in events].count("done") == 1
        assert p.pid != __import__("os").getpid()
    finally:
        p.close()
    assert not p.alive()


def test_proses_perencana_tidak_memuat_tkinter():
    code = "import sys, hapso.ui.planner_process; print(any(m in sys.modules for m in ('tkinter', 'matplotlib')))"
    assert subprocess.run([sys.executable, "-c", code], capture_output=True, text=True).stdout.strip() == "False"


def test_proses_yang_mati_dilaporkan():
    p = PlannerProcess()
    try:
        p.send("plan", **ROUTE)
        p._proc.kill()
        p._proc.join(5)
        events, t0 = [], time.perf_counter()
        while not any(e["type"] == "fatal" for e in events) and time.perf_counter() - t0 < 3:
            events += p.poll()
        assert [e["type"] for e in events].count("fatal") == 1 and not p.busy
        assert p.poll() == []                                                           # dilaporkan sekali saja
    finally:
        p.close()


def test_mulai_ulang_menghentikan_perhitungan_yang_lama():
    p = PlannerProcess()
    try:
        old = p._proc
        lost = p.send("plan", **{**ROUTE, "start": 34, "goal": 20})                       # perlu lebih dari 30 s
        time.sleep(1.5)
        t0 = time.perf_counter()
        p.restart()
        assert time.perf_counter() - t0 < 1.0 and not old.is_alive() and p.alive()
        assert not p.busy and not p.ready
        events = p.poll()
        new = p.send("plan", **ROUTE)
        while p.busy and time.perf_counter() - t0 < 60:
            events += p.poll()
            time.sleep(0.01)
        assert p.ready and new > lost and {e["job"] for e in events} == {new}
        done = next(e for e in events if e["type"] == "done")
        assert done["J"]["G"] == pytest.approx(BASE["J_G"], rel=1e-9)                     # hasil tidak terpengaruh pembatalan
    finally:
        p.close()
