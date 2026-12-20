import numpy as np
import pytest

from hapso.env.campus import latlon_to_xy, load_nodes, rasterize
from hapso.env.grid_map import FREE, OCCUPIED, GridMap


def open_map(w=120, h=80, res=0.2):
    g = np.zeros((h, w), dtype=np.int8)
    g[0, :] = g[-1, :] = g[:, 0] = g[:, -1] = OCCUPIED
    return GridMap(g, res, (-3.0, 5.0))


def test_konversi_bolak_balik():
    gm = open_map()
    x, y = gm.grid_to_world(np.array([0, 17, 119]), np.array([0, 33, 79]))
    c, r = gm.world_to_grid(x, y)
    assert list(c) == [0, 17, 119] and list(r) == [0, 33, 79]
    assert gm.grid_to_world(0, 0) == pytest.approx((-2.9, 5.1))


def test_edt_sintetis():
    g = np.zeros((51, 51), dtype=np.int8)
    g[25, 25] = OCCUPIED
    gm = GridMap(g, 0.2, (0.0, 0.0))
    # EDT = jarak pusat sel ke tepi sel terisi = pusat-ke-pusat - r_m/2
    assert gm.edt()[25, 30] == pytest.approx(0.9)
    assert gm.edt()[28, 29] == pytest.approx(0.9)      # 3-4-5 sel
    assert gm.edt()[25, 25] == 0
    g2 = g.copy(); g2[0, 0] = -1                        # tak diketahui = terisi
    assert GridMap(g2, 0.2, (0, 0)).edt()[0, 1] == pytest.approx(0.1)


def test_update_lokal_sama_dengan_penuh():
    gm = open_map(300, 200)
    gm.edt()
    v0 = gm.version
    margin = 1.0 + 0.89
    bbox = gm.add_obstacles([(10.0, 20.0, 0.8), (12.0, 21.0, 0.4)], margin=margin)
    assert gm.version == v0 + 1 and bbox is not None
    full = GridMap(gm.grid.copy(), gm.resolution, gm.origin).edt()
    m = int(np.ceil(margin / gm.resolution))
    r0, r1, c0, c1 = bbox
    win = (slice(max(r0 - m, 0), r1 + m), slice(max(c0 - m, 0), c1 + m))
    assert np.allclose(gm.edt()[win], full[win])
    # nilai yang relevan (<= d_safe + rho) tepat di seluruh peta
    rel = full <= margin
    assert np.allclose(gm.edt()[rel], full[rel])
    c, r = gm.world_to_grid(10.0, 20.0)
    assert gm.grid[r, c] == OCCUPIED


def test_rasterisasi_bilinear():
    pgm = np.array([[254, 254], [0, 0]], dtype=np.uint8)  # baris atas bebas (dibalik ROS)
    gm = rasterize(pgm, 0.5, 0.25, (0.0, 0.0))
    assert gm.shape == (4, 4)
    assert (gm.grid[-1] == FREE).all() and (gm.grid[0] == OCCUPIED).all()


def test_latlon_checkpoint():
    cps, meta = load_nodes()
    c = cps[0]
    x, y = latlon_to_xy(c.lat, c.lon, meta)
    assert (x, y) == pytest.approx((c.x, c.y), abs=0.5)
