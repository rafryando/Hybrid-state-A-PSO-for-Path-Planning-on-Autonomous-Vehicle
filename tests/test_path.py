import json
import math

import numpy as np
import pytest

from hapso.env.grid_map import OCCUPIED, GridMap
from hapso.params import load_params
from hapso.path.builder import finalize, from_segments
from hapso.path.path import MODE_CODE
from hapso.path.validator import validate
from hapso.search.hybrid_astar import Segment, clearance


@pytest.fixture(scope="module")
def P():
    return load_params()


def open_map(w=40, h=20):
    g = np.zeros((int(h / 0.2), int(w / 0.2)), np.int8)
    g[0] = g[-1] = OCCUPIED
    g[:, 0] = g[:, -1] = OCCUPIED
    return GridMap(g, 0.2, (0.0, 0.0))


def test_jalur_lurus_lolos(P):
    p = from_segments([Segment(5, 10, 0, 0.0, 1, "F", 20.0)], P)
    assert p.s[-1] == pytest.approx(20) and np.diff(p.s).max() <= P.ds + 1e-9
    v = validate(p, P, open_map())
    assert v.ok, v.violations
    assert p.stop[-1] and not p.stop[:-1].any()


def test_kappa_melebihi_batas_gagal(P):
    p = from_segments([Segment(10, 10, 0, 0.5, 1, "F", 3.0)], P)       # R = 2 m < R_min
    v = validate(p, P, open_map())
    assert not v.ok and "kappa" in v.kinds() and "yaw_rate" in v.kinds()


def test_lompatan_bertanda_henti_bukan_pelanggaran(P):
    k = P.kappa_max
    segs = [Segment(5, 10, 0, 0.0, 1, "F", 2.0)]
    segs.append(Segment(*segs[0].end(), k, 1, "F", 2.0))                 # 0 -> kappa_max: 15.1 deg
    p = from_segments(segs, P)
    i = np.flatnonzero(np.diff(p.seg))[0] + 1
    assert p.stop[i]
    assert validate(p, P, open_map()).ok
    p.stop[i] = False                                                     # tanpa tanda henti
    v = validate(p, P, open_map())
    assert not v.ok and v.kinds() == ["steer_rate"]


def test_ganti_arah_diberi_tanda_henti(P):
    segs = [Segment(15, 10, 0, 0.0, 1, "F", 2.0)]
    segs.append(Segment(*segs[0].end(), 0.0, -1, "R", 2.0))
    p = from_segments(segs, P)
    i = np.flatnonzero(np.diff(p.sigma))[0] + 1
    assert p.stop[i] and p.mu[i] == MODE_CODE["R"]
    assert validate(p, P, open_map()).ok


def test_spline_laju_kemudi_per_sampel(P):
    s = np.arange(0, 3.0001, 0.05)
    kap = np.where(s < 1.5, 0.0, P.kappa_max)                            # lompatan tanpa henti
    th = np.zeros_like(s)
    p = finalize(s, 5 + s, np.full_like(s, 10.0), th, kap, np.zeros(len(s), int), np.ones(len(s), int),
                 P, "spline")
    assert p.stop[np.argmax(kap > 0)]                                    # pembentuk memberi henti
    p.stop[:] = False
    v = validate(p, P, open_map(), check_collision=False)
    assert "steer_rate" in v.kinds()


@pytest.mark.parametrize("mode,kappa,pose,obst", [
    ("C", 0.0, (20.13463906116124, 10.012334462552765), (18.754336898694785, 8.975407594389434)),
    ("F", 1 / 3, (20.154707239981906, 10.00346247230248), (21.453336832515813, 8.958824512168285)),
])
def test_poligon_menolak_yang_lolos_lingkaran(P, mode, kappa, pose, obst):
    """Roda crab 30 deg / roda pada kappa_max menonjol keluar lingkaran: lingkaran menyatakan
    d_k >= d_margin, poligon roda menolak. (Kasus ditemukan dengan pencarian acak.)"""
    gm = GridMap(np.zeros((100, 200), np.int8), 0.2, (0.0, 0.0))
    c, r = gm.world_to_grid(*obst)
    gm.grid[r, c] = OCCUPIED
    p = finalize(np.array([0.0]), np.array([pose[0]]), np.array([pose[1]]), np.array([0.0]),
                 np.array([kappa]), np.array([MODE_CODE[mode]]), np.array([1]), P, "spline")
    v = validate(p, P, gm)
    assert v.d_circle[0] >= P.env.d_margin
    assert not v.ok and v.kinds() == ["clearance"]


def test_lingkaran_pesimis_poligon_lolos(P):
    """Dinding sejajar: lingkaran (lebih lebar dari bodi) memberi d_k < d_margin, poligon >= d_margin."""
    gm = open_map()
    gm.grid[:, :] = 0
    gm.grid[0] = gm.grid[-1] = gm.grid[:, 0] = gm.grid[:, -1] = OCCUPIED
    # dinding pada y <= 9.0 (sel baris 0..44); bodi tepi kanan di y = 10.15 - 0.7275
    gm.grid[:45, :] = OCCUPIED
    p = from_segments([Segment(10, 10.15 + 0.0, 0, 0.0, 1, "F", 5.0)], P)
    v = validate(p, P, gm)
    assert v.d_circle.min() < P.env.d_margin
    assert v.ok and v.d_min_poly >= P.env.d_margin


def test_ekspor(P, tmp_path):
    p = from_segments([Segment(5, 10, 0, 0.0, 1, "F", 1.0)], P)
    p.map_version = 7
    p.to_json(tmp_path / "p.json")
    p.to_csv(tmp_path / "p.csv")
    d = json.loads((tmp_path / "p.json").read_text())
    assert d["map_version"] == 7 and len(d["points"]) == len(p)
    assert set(d["points"][0]) == {"s", "x", "y", "theta", "kappa", "mu", "sigma", "stop"}
    assert (tmp_path / "p.csv").read_text().splitlines()[0] == "s,x,y,theta,kappa,mu,sigma,stop"
