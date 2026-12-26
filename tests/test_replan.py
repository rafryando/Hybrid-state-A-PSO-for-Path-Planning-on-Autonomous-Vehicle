"""Fase 6: R1-R8 pada jalan lurus 12 m (jam palsu: waktu hanya maju bila diminta)."""
import dataclasses
import math

import numpy as np
import pytest

from hapso.env.grid_map import OCCUPIED, GridMap
from hapso.params import load_params, planner_config_path
from hapso.path.validator import validate
from hapso.planner import plan
from hapso.replan.local import HOLD, OK, LocalReplanner
from hapso.replan.sim import FakeClock, VehicleSim, place_for_dhit

GOAL = (72.0, 7.0, 0.0)


@pytest.fixture(scope="module")
def P():
    return load_params()


@pytest.fixture(scope="module")
def road(P):
    g = np.ones((70, 400), np.int8)
    g[5:65, 5:395] = 0
    gm = GridMap(g, 0.2, (0.0, 0.0))
    r = plan(P, gm, (5.0, 7.0, 0.0), GOAL, method="B0")
    assert r.status == OK
    return gm, r.path


def setup(P, road, lateral, d_hit, strategy="RP2", radius=0.8, budget=None):
    gm0, path = road
    gm = gm0.copy()
    gm.edt()
    ob, s_c, s_hit = place_for_dhit(P, gm, path, 40.0, lateral, radius, d_hit)
    clk = FakeClock()
    sim = VehicleSim(P, path)
    sim.s = 20.0 if s_c is None else s_c
    lr = LocalReplanner(P, gm, path, GOAL, strategy, seed=0, clock=clk, budget=budget)
    return lr, sim, clk, ob


def test_r2_rintangan_tidak_memotong(P, road):
    lr, sim, clk, ob = setup(P, road, lateral=4.5, d_hit=10, radius=0.3)
    out = lr.on_obstacles([ob], sim.pose_fn(clk, 0.0))
    assert out.status == OK and out.action in ("lanjut", "lanjut_dekat")
    assert lr.gm.version == 1                       # R1 tetap menaikkan versi peta


def test_r3_jarak_ka_khit_dhit5(P, road):
    lr, sim, clk, ob = setup(P, road, lateral=0.0, d_hit=5)
    out = lr.on_obstacles([ob], sim.pose_fn(clk, 0.0))
    p = road[1]
    gap = p.s[out.k["k_hit"]] - p.s[out.k["k_a"]]
    assert 2.3 - 0.06 <= gap <= 2.4                # angka uji naskah (resolusi sampel 0.05 m)


def test_r3_hold_bila_terlalu_dekat(P, road):
    lr, sim, clk, ob = setup(P, road, lateral=0.0, d_hit=3)
    out = lr.on_obstacles([ob], sim.pose_fn(clk, 0.0))
    assert out.status == HOLD and out.action == "hold_jarak_kurang" and lr.status == HOLD
    assert out.path is None                          # tidak pernah mengirim jalur


def test_r6_buang_saat_versi_berubah_lalu_kirim(P, road):
    lr, sim, clk, ob = setup(P, road, lateral=1.5, d_hit=15, strategy="RP0", budget=1e9)
    calls = []

    def bump():                                      # O_new lain datang sesaat sebelum kirim
        if not calls:
            lr.gm.add_obstacles([(60.0, 12.5, 0.2)], margin=2.0)
        calls.append(1)

    out = lr.on_obstacles([ob], sim.pose_fn(clk, 0.0), before_send=bump)
    assert ("R6", "buang", "versi_peta") in out.steps
    assert out.status == OK and out.path is not None
    assert out.path.map_version == lr.gm.version
    v = validate(out.path, P, lr.gm)
    assert v.ok, v.violations[:3]
    k = int(np.argmin(np.hypot(out.path.x - ob[0], out.path.y - ob[1])))
    assert math.hypot(out.path.x[k] - ob[0], out.path.y[k] - ob[1]) > ob[2]


def test_r6_buang_saat_lewat_ka(P, road):
    lr, sim, clk, ob = setup(P, road, lateral=1.5, d_hit=15, strategy="RP0", budget=1e9)
    out = lr.on_obstacles([ob], sim.pose_fn(clk, 0.0), before_send=lambda: clk.advance(5.0))
    assert ("R6", "buang", "lewat_k_a") in out.steps
    assert out.status == HOLD                         # setelah maju 10 m jaraknya tidak cukup lagi


def test_r8_pulih_dan_tujuan_tertutup(P, road):
    lr, sim, clk, ob = setup(P, road, lateral=0.0, d_hit=3)
    lr.on_obstacles([ob], sim.pose_fn(clk, 0.0))
    stop = sim.pose()
    out = lr.recover(stop, method="B0")
    assert out.status == OK and validate(out.path, P, lr.gm).ok
    # L5: jalan tertutup penuh -> h_h tak berhingga -> HOLD dipertahankan
    lr.gm.add_obstacles([__import__("shapely").box(55.0, 0.0, 56.0, 14.0)], margin=2.0)
    out = lr.recover(stop, method="B0")
    assert out.status == HOLD and out.action == "hold_tujuan_tak_tercapai"


def test_jarak_henti_sim(P, road):
    sim = VehicleSim(P, road[1])
    sim.s = 10.0
    sim.hold()
    while not sim.stopped:
        sim.advance(0.01)
    assert sim.s - 10.0 == pytest.approx(2.0 * 0.3 + 2.0, abs=0.03)   # u t_lat + d_stop


def with_ref(P, ref, s_min):
    return dataclasses.replace(P, replan=dataclasses.replace(P.replan, s_rejoin_ref=ref, s_rejoin_min=s_min))


@pytest.mark.parametrize("ref", ["awal", "akhir"])
def test_acuan_s_rejoin(P, road, ref):
    """"awal": dari sampel tabrakan pertama (naskah). "akhir": dari sampel tabrakan terakhir ruas tertutup."""
    Q = with_ref(P, ref, 6.0)
    lr, sim, clk, ob = setup(Q, road, lateral=1.5, d_hit=15, budget=1e9)
    out = lr.on_obstacles([ob], sim.pose_fn(clk, 0.0))
    p = road[1]
    bad = np.flatnonzero(lr._d(p) < P.env.d_margin)
    assert out.status == OK and out.k["k_hit"] == bad[0] and p.s[bad[-1]] - p.s[bad[0]] > 2.0
    acuan = bad[0] if ref == "awal" else bad[-1]
    assert out.attempts > 1 or 6.0 - 1e-9 <= p.s[out.k["k_b"]] - p.s[acuan] <= 6.0 + 0.06


def test_akhir_ruas_tertutup_digabung_bila_berdekatan(P, road):
    """Ruas tabrakan yang jaraknya < s_rejoin dianggap satu; yang lebih jauh tidak ikut."""
    gm0, path = road
    Q = with_ref(P, "akhir", 6.0)
    for jarak, gabung in ((9.0, True), (25.0, False)):
        gm = gm0.copy()
        gm.add_obstacles([(30.0, 7.0, 0.5), (30.0 + jarak, 7.0, 0.5)], margin=2.0)
        lr = LocalReplanner(Q, gm, path, GOAL, "RP2")
        bad = np.flatnonzero(lr._d(path) < P.env.d_margin)
        k = lr._blocked_end(bad[0])
        assert (k == bad[-1]) == gabung and (gabung or path.s[k] < path.s[bad[0]] + 6.0)


def test_sambung_ke_tujuan_bila_melewati_ujung(P, road):
    """Naskah R7: tujuan ikut dicoba sebagai titik sambung sebelum rute dinyatakan tertutup, juga bila s_rejoin sudah melewati ujung jalur."""
    p = road[1]
    lr, sim, clk, ob = setup(with_ref(P, "akhir", 60.0), road, lateral=1.5, d_hit=15, budget=1e9)    # pasti melewati ujung jalur
    out = lr.on_obstacles([ob], sim.pose_fn(clk, 0.0))
    assert out.status == OK and out.k["k_b"] == len(p) - 1 and validate(out.path, P, lr.gm).ok


def test_tujuan_dicoba_menurut_bawaan():
    """Config yang tidak menyebut opsi ini (mis. rev14) mengikuti naskah R7."""
    assert load_params(planner_yaml=planner_config_path("rev14")).replan.rejoin_ke_tujuan


@pytest.mark.parametrize("ref, s_min", [("awal", 3.0), ("akhir", 6.0)])
def test_r7_maju_s_rejoin_sampai_tujuan(P, road, ref, s_min):
    """Naskah R7: tiap kegagalan memajukan k_b sejauh s_rejoin; percobaan terakhir di tujuan, lalu rute tertutup."""
    Q, p = with_ref(P, ref, s_min), road[1]
    lr, sim, clk, _ = setup(Q, road, lateral=0.0, d_hit=15, budget=1e9)
    out = lr.on_obstacles([__import__("shapely").box(41.0, 0.0, 42.0, 14.0)], sim.pose_fn(clk, 0.0))     # jalan tertutup penuh
    bad = np.flatnonzero(lr._d(p) < P.env.d_margin)
    sisa = p.s[-1] - p.s[bad[0] if ref == "awal" else bad[-1]]
    assert out.status == HOLD and out.action == "hold_r7_sampai_tujuan" and out.path is None
    assert out.k["k_b"] == len(p) - 1                       # tujuan dicoba
    assert out.attempts == math.ceil(sisa / Q.s_rejoin)     # satu percobaan per s_rejoin


def test_rp3_memakai_ulang_pohon_field_dstar_dan_menyambung_mulus():
    from hapso.experiments import runner as R
    from hapso.experiments import scenarios as S
    P = R.params("tuned")
    sc = next(s for s in S.load(groups=["L1"], split="tuning") if s["variation"] == "15 m")
    prep = R.prepare_local(sc, P)
    gm = S.instance(sc, P)[0].copy()
    gm.edt()
    # Yang diuji kebenaran sambungan, bukan kecepatan: pada komputer lambat batas 1 s berakhir HOLD. t_rep dinilai di evaluasi.
    lr = LocalReplanner(P, gm, prep["path"], prep["goal"], "RP3", budget=30.0)
    old, fd = lr.path, lr.fd
    assert fd is not None and fd.last is not None                             # pohon sudah dibangun sebelum kejadian
    s_c = prep["hit"][0]
    k = int(np.searchsorted(old.s, s_c))
    out = lr.on_obstacles([S.to_obstacle(prep["shapes"][0])], lambda: (float(old.x[k]), float(old.y[k]), float(old.theta[k])))
    assert out.status == "OK" and lr.fd is fd and out.t_fd < out.t_rep
    assert validate(out.path, P, gm).ok and out.path.map_version == gm.version
    ka = out.k["k_a"]
    assert (out.segment.x[0], out.segment.y[0]) == pytest.approx((float(old.x[ka]), float(old.y[ka])), abs=1e-6)
    assert math.hypot(out.path.x[-1] - prep["goal"][0], out.path.y[-1] - prep["goal"][1]) <= P.env.r_m + 1e-6


def test_rp3_semua_rute_tertutup_hold():
    from hapso.experiments import runner as R
    from hapso.experiments import scenarios as S
    P = R.params("tuned")
    sc = S.load(groups=["L5"], split="tuning")[0]
    r = R.run_local(sc, R.prepare_local(sc, P), "RP3", 0, P)
    assert r["status_akhir"] == "HOLD" and r["aman_berhenti"] and "d_min_poly" not in r
    assert "RP3" in R.LOCAL_METHODS and "RP3" in R.DETERMINISTIC


# ------------------------------------------------------------------ R8 dengan Field D* + DWA dan rantai cadangan
def with_r8(P, r8, n_max=None):
    return dataclasses.replace(P, replan=dataclasses.replace(P.replan, r8=r8, r8_n_max=n_max))


def berhenti(P, road):
    lr, sim, clk, ob = setup(P, road, lateral=0.0, d_hit=3)
    assert lr.on_obstacles([ob], sim.pose_fn(clk, 0.0)).status == HOLD
    return lr, sim.pose()


def test_r8_bawaan_tetap_hybrid_astar(P, road):
    lr, stop = berhenti(P, road)
    assert P.replan.r8 == "P"
    assert lr.recover(stop, method="B0").r8 == "B0"


def test_r8_field_dstar_dari_config(P, road):
    lr, stop = berhenti(with_r8(P, "B5"), road)
    out = lr.recover(stop)
    assert (out.status, out.r8) == (OK, "B5") and validate(out.path, P, lr.gm).ok
    assert math.hypot(out.path.x[-1] - GOAL[0], out.path.y[-1] - GOAL[1]) < P.env.r_m


def test_r8_rantai_pindah_saat_hybrid_astar_habis_anggaran(P, road):
    lr, stop = berhenti(with_r8(P, "B0>B5", 1), road)
    assert lr.recover(stop).r8 == "B5" and lr.status == OK
    lr, stop = berhenti(with_r8(P, "B0>B5", 50000), road)
    assert lr.recover(stop).r8 == "B0"


def test_r8_batas_ekspansi_tidak_berlaku_untuk_metode_terakhir(P, road):
    lr, stop = berhenti(with_r8(P, "B0", 1), road)
    assert lr.recover(stop).status == OK


@pytest.mark.parametrize("r8", ["B5", "B5>B0", "B0>B5"])
def test_r8_jalan_tertutup_tetap_hold(P, road, r8):
    lr, stop = berhenti(with_r8(P, r8, 5000), road)
    lr.gm.add_obstacles([__import__("shapely").box(55.0, 0.0, 56.0, 14.0)], margin=2.0)
    out = lr.recover(stop)
    assert out.status == lr.status == HOLD and out.path is None and out.r8 == ""


def test_runner_rp2_memakai_r8_config(P):
    from hapso.experiments import runner as R
    from hapso.experiments import scenarios as S
    sc = next(s for s in S.load(split="tuning") if s["group"] == "L4")
    Q = with_r8(P, "B5")
    r = R.run_local(sc, R.prepare_local(sc, Q), "RP2", 0, Q)
    assert r["status_rep"] == HOLD and r["status_akhir"] == OK and r["r8_action"] == "r8_rute_baru" and r["valid"]


def test_runner_at_stop_menerima_keadaan_henti_dan_melewati_r8(P):
    from hapso.experiments import runner as R
    from hapso.experiments import scenarios as S
    sc = next(s for s in S.load(split="tuning") if s["group"] == "L4")
    got = []
    r = R.run_local(sc, R.prepare_local(sc, P), "RP2", 0, P, at_stop=lambda lr, pose: got.append((lr, pose)))
    lr, pose = got[0]
    assert len(got) == 1 and r["status_akhir"] == HOLD and "r8_action" not in r
    assert validate(lr.path, P, lr.gm).ok is False and lr.recover(pose, method="B5").status == OK


def test_config_aktif_memakai_parameter_b5_yang_diuji():
    """Rantai R8 di config aktif harus sama dengan yang diuji di scripts/uji_r8.py, termasuk parameter DWA hasil penyetelan."""
    from hapso.baselines import b5_fd_dwa
    from hapso.experiments import runner as R
    from hapso.params import planner_config_path
    from scripts import uji_r8 as U
    Q = load_params(planner_yaml=planner_config_path("tuned"))
    assert (Q.replan.r8, Q.replan.r8_n_max) == U.VARIAN["P>B5"]
    uji = b5_fd_dwa.config(R.baseline_config(U.CFG)["b5"])
    lr = LocalReplanner(Q, GridMap(np.zeros((5, 5), np.int8), 0.2, (0.0, 0.0)), None, GOAL)
    assert lr.b5 == uji and uji != b5_fd_dwa.config()
    lr = LocalReplanner(Q, lr.gm, None, GOAL, b5={"lookahead": 4.0})                 # argumen eksplisit tetap menang
    assert lr.b5.dwa.lookahead == 4.0


def test_metode_r8_per_strategi(P):
    """RP0, RP1, RP3 memakai metode R8 miliknya sendiri; hanya RP2 (usulan) yang mengikuti config."""
    Q = with_r8(P, "P>B5", 10000)
    gm = GridMap(np.zeros((5, 5), np.int8), 0.2, (0.0, 0.0))
    assert {s: LocalReplanner(Q, gm, None, GOAL, s).r8 for s in ("RP0", "RP1", "RP2")} == {"RP0": "B0", "RP1": "P", "RP2": "P>B5"}
