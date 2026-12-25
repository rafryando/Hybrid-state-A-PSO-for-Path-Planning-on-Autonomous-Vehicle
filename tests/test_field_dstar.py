"""Field D* (Ferguson & Stentz 2006): biaya interpolasi, nilai optimal, perbaikan inkremental."""
import math

import numpy as np
import pytest

from hapso.baselines.b2_apso import _astar
from hapso.baselines.field_dstar import FieldDStar, edge_cost
from hapso.env.grid_map import GridMap

INF = math.inf
R = 1.0


def world(h=80, w=110, blocks=()):
    g = np.ones((h, w), np.int8)
    g[3:-3, 3:-3] = 0
    for r0, r1, c0, c1 in blocks:
        g[r0:r1, c0:c1] = 1
    return GridMap(g, 0.2, (0.0, 0.0))


def brute(c, b, g1, g2):
    """Minimum numerik: menyusuri tepi s-s1 sejauh x (biaya sel termurah), lalu garis lurus di sel c ke titik y di tepi s1-s2."""
    best = min(c, b) + g1
    if math.isfinite(c):
        x, y = np.meshgrid(np.linspace(0, 1, 401), np.linspace(0, 1, 401))
        best = min(best, float((min(c, b) * x + c * np.hypot(1 - x, y) + (1 - y) * g1 + y * g2).min()))
    return best


@pytest.mark.parametrize("c,b,g1,g2", [(1, 1, 5, 6), (1, 1, 5, 4.7), (1, 1, 5, 4.0), (1, 1, 5, 4.2), (3, 1, 5, 3.5), (3, 1, 5, 4.5), (3, 1, 5, 1.5),
                                       (1, INF, 5, 4.6), (INF, 1, 5, 2)])
def test_biaya_tepi_sama_dengan_minimum_numerik(c, b, g1, g2):
    """Menyusuri tepi s-s1 sampai s1 ditangani tepi tetangga di sel b, jadi yang dibandingkan minimum kedua tepi yang berbagi s1."""
    assert min(edge_cost(c, b, g1, g2), edge_cost(b, c, g1, INF)) == pytest.approx(brute(c, b, g1, g2), abs=2e-3)


def test_biaya_tepi_kedua_sel_tertutup():
    assert edge_cost(INF, INF, 1.0, 0.0) == INF


@pytest.mark.parametrize("deg", [0, 11, 22.5, 37, 45, 70])
def test_peta_kosong_mendekati_garis_lurus(deg):
    gm = world(120, 120)
    a = (12.0, 12.0)
    b = (a[0] + 9 * math.cos(math.radians(deg)), a[1] + 9 * math.sin(math.radians(deg)))
    r = FieldDStar(gm, R, b).plan(a)
    assert r.success and 9.0 - 1e-6 <= r.length <= 9.0 * 1.01                 # A* 8 arah: sampai 8.2% lebih panjang
    assert r.points[0] == pytest.approx(a) and r.points[-1] == pytest.approx(b)


def test_lebih_pendek_dari_astar_8_arah_dan_bebas_tabrakan():
    gm = world(blocks=[(3, 50, 40, 46), (30, 77, 70, 76)])
    a, b = (3.1, 3.1), (19.0, 12.9)
    r = FieldDStar(gm, R, b).plan(a)
    rc = [tuple(int(v) for v in gm.world_to_grid(*q)[::-1]) for q in (a, b)]
    _, ref, _ = _astar(gm.inflated_free(R), *rc, gm.resolution)
    assert r.success and r.length < 0.99 * ref
    t = np.linspace(0.02, 0.98, 25)
    seg = np.vstack([p + np.outer(t, q - p) for p, q in zip(r.points[:-1], r.points[1:])])
    free = gm.inflated_free(R)
    pad = np.pad(free, 1)
    ok = [any(pad[int(math.floor(y / 0.2 + e)) + 1, int(math.floor(x / 0.2 + f)) + 1] for e in (-1e-6, 1e-6) for f in (-1e-6, 1e-6))
          for x, y in seg]                                                      # titik di tepi sel: salah satu sel bebas
    assert all(ok)


def test_tujuan_tidak_terhubung():
    gm = world(blocks=[(3, 77, 50, 56)])
    r = FieldDStar(gm, R, (19.0, 8.0)).plan((3.0, 8.0))
    assert not r.success and len(r.points) == 0


def test_perbaikan_inkremental_sama_dengan_hitung_ulang():
    """Rintangan baru + posisi awal bergeser: nilai dan panjang selalu sama dengan Field D* baru; ekspansi jauh lebih sedikit bila rintangan
    dalam jarak deteksi (15 m). Rintangan dekat tujuan membatalkan sebagian besar nilai, jadi di situ tidak ada klaim hemat."""
    gm = world(120, 200, blocks=[(3, 60, 60, 66)])
    goal, a = (37.0, 6.0), (3.0, 6.0)
    fd = FieldDStar(gm, R, goal)
    first = fd.plan(a)
    p = first.points[len(first.points) // 4]
    for ob, dekat in (((16.0, 11.5, 1.0), True), ((31.0, 6.5, 0.8), False)):
        gm.add_obstacles([ob], margin=2.0)
        fd.update()
        inc, new = fd.plan(tuple(p)), FieldDStar(gm, R, goal).plan(tuple(p))
        assert inc.success and inc.value == pytest.approx(new.value, abs=1e-9)
        assert inc.length == pytest.approx(new.length, abs=1e-6)
        assert not dekat or inc.expansions < 0.5 * new.expansions


def test_rintangan_di_luar_rute_hampir_tanpa_ekspansi():
    gm = world(120, 200)
    a, goal = (3.0, 4.0), (37.0, 4.0)
    fd = FieldDStar(gm, R, goal)
    first = fd.plan(a)
    gm.add_obstacles([(20.0, 20.0, 1.0)], margin=2.0)
    assert fd.update() > 0
    r = fd.plan(a)
    assert r.value == pytest.approx(first.value) and r.expansions < 0.02 * first.expansions


@pytest.mark.parametrize("deg", [11, 22.5, 37])
def test_heuristik_konsisten_tidak_mengubah_nilai(deg):
    """Nilai sama dengan pencarian tanpa heuristik, dan tidak ada simpul yang diperluas dua kali."""
    gm = world(120, 120, blocks=[(75, 95, 70, 74)])
    a = (12.0, 12.0)
    b = (a[0] + 9 * math.cos(math.radians(deg)), a[1] + 9 * math.sin(math.radians(deg)))
    fd, ref = FieldDStar(gm, R, b), FieldDStar(gm, R, b, h_scale=0.0)
    r, r0 = fd.plan(a), ref.plan(a)
    assert r.value == pytest.approx(r0.value, abs=1e-9) and r.length == pytest.approx(r0.length, abs=1e-6)
    assert r.expansions == sum(v < INF for v in fd.g) < 0.6 * r0.expansions


def test_biaya_bertingkat_menjauhi_dinding_dan_tetap_inkremental():
    """soft = (jangkauan, bobot): sel dekat rintangan lebih mahal. Jalur menengah di celah lebar, nilai inkremental = hitung ulang."""
    gm = world(120, 200, blocks=[(3, 50, 60, 66), (75, 117, 60, 66)])           # celah 5 m di x = 12.0-13.2
    a, goal = (4.0, 6.0), (37.0, 6.0)
    hard, soft = FieldDStar(gm, R, goal).plan(a), FieldDStar(gm, R, goal, soft=(1.0, 3.0))
    s = soft.plan(a)

    def dmin(p):
        q = np.vstack([np.linspace(u, v, 20) for u, v in zip(p[:-1], p[1:])])
        return gm.distance_at(q[:, 0], q[:, 1]).min()
    assert hard.success and s.success and dmin(s.points) > dmin(hard.points) + 0.3
    assert hard.length < s.length < 1.1 * hard.length
    gm.add_obstacles([(22.0, 7.0, 1.0)], margin=2.0)
    soft.update()
    i, n = soft.plan((6.0, 7.0)), FieldDStar(gm, R, goal, soft=(1.0, 3.0)).plan((6.0, 7.0))
    assert i.value == pytest.approx(n.value, abs=1e-9) and i.length == pytest.approx(n.length, abs=1e-6)
