"""Uji panel peta antarmuka (hapso/ui/map_view.py). Dilewati bila tkinter atau layar tidak tersedia."""
import math

import numpy as np
import pytest

tk = pytest.importorskip("tkinter")
from matplotlib.backend_bases import MouseButton, MouseEvent  # noqa: E402

from hapso.env.campus import load_campus  # noqa: E402
from hapso.params import load_params  # noqa: E402
from hapso.path.builder import finalize  # noqa: E402
from hapso.sim.playback import Playback, load_playback_params  # noqa: E402

P, PRM = load_params(), load_playback_params()


@pytest.fixture(scope="module")
def root():
    try:
        r = tk.Tk()
    except tk.TclError as exc:
        pytest.skip(f"tidak ada layar: {exc}")
    r.geometry("975x700+0+0")
    yield r
    r.destroy()


@pytest.fixture
def view(root):
    from hapso.ui.map_view import MapView
    clicks = []
    v = MapView(root, P, load_campus()[0], PRM, on_click=lambda x, y: clicks.append((x, y)))
    v.widget.pack(fill="both", expand=True)
    root.update()
    v.clicks = clicks
    s = np.arange(0, 37.4, 0.05)
    p = finalize(s, np.linspace(-28.1, -36.7, len(s)), np.linspace(112.8, 75.4, len(s)), np.full(len(s), -1.8),
                 0 * s, np.zeros(len(s), int), np.ones(len(s), int), P, "spline")
    v.set_route((-28.1, 112.8, -1.8), (-36.7, 75.4, -1.8))
    v.set_vehicle(Playback(P, p, PRM))
    v.set_stops(p.x[p.stop], p.y[p.stop])
    v.fit()
    v.tick()
    v.path = p
    yield v
    v.widget.destroy()
    root.update()


def mouse(v, name, px, py, button=None, step=0):
    v.canvas.callbacks.process(name, MouseEvent(name, v.canvas, px, py, button, step=step))


def centre(v):
    b = v.ax.bbox
    return int((b.x0 + b.x1) / 2), int((b.y0 + b.y1) / 2)          # MouseEvent membulatkan ke piksel utuh


def test_geser_tidak_menambah_rintangan_tetapi_klik_menambah(view):
    x, y = centre(view)
    x0 = view.ax.get_xlim()[0]
    mouse(view, "button_press_event", x, y, MouseButton.LEFT)
    mouse(view, "motion_notify_event", x + 60, y, MouseButton.LEFT)
    mouse(view, "button_release_event", x + 60, y, MouseButton.LEFT)
    view.tick()
    assert view.clicks == [] and view.ax.get_xlim()[0] < x0 - 1
    mouse(view, "button_press_event", x, y, MouseButton.LEFT)
    mouse(view, "motion_notify_event", x + 2, y + 1, MouseButton.LEFT)              # tangan sedikit bergerak
    mouse(view, "button_release_event", x + 2, y + 1, MouseButton.LEFT)
    assert len(view.clicks) == 1
    assert view.clicks[0] == pytest.approx(tuple(view.ax.transData.inverted().transform((x + 2, y + 1))))


def test_zoom_mempertahankan_titik_di_bawah_kursor(view):
    x, y = centre(view)
    px, py = x + 120, y - 80
    at = view.ax.transData.inverted().transform((px, py))
    w = np.diff(view.ax.get_xlim())[0]
    mouse(view, "scroll_event", px, py, step=2)
    view.tick()
    assert np.diff(view.ax.get_xlim())[0] < w * 0.8
    assert view.ax.transData.inverted().transform((px, py)) == pytest.approx(at, abs=1e-6)


def test_peta_memenuhi_panel_dengan_skala_x_dan_y_sama(view):
    b, f = view.ax.bbox, view.fig.bbox
    assert b.width * b.height > 0.8 * f.width * f.height                              # sisanya untuk angka sumbu; dulu 29% lebar panel
    sx, sy = np.diff(view.ax.get_xlim())[0] / b.width, np.diff(view.ax.get_ylim())[0] / b.height
    assert sx == pytest.approx(sy, rel=1e-9)
    (x0, x1), (y0, y1) = view.ax.get_xlim(), view.ax.get_ylim()
    p = view.path
    assert x0 < p.x.min() and p.x.max() < x1 and y0 < p.y.min() and p.y.max() < y1


def test_tidak_ada_legenda_di_dalam_sumbu_peta(view):
    assert view.ax.get_legend() is None and not view.fig.legends


def test_titik_henti_di_tujuan_tergambar_di_atas_bintang(view):
    stop, goal = view.layers["henti"].artists[0], view.layers["tujuan"].artists[0]
    assert (stop.get_xdata()[-1], stop.get_ydata()[-1]) == (view.path.x[-1], view.path.y[-1])
    assert stop.get_zorder() > goal.get_zorder()
    assert stop.get_markerfacecolor() != goal.get_markerfacecolor()


def test_bodi_sesuai_footprint_dan_roda_mengikuti_sudut_kemudi(view):
    view.vehicle._delta = np.radians([20.0, 15.0, -20.0, -15.0])
    view.tick()
    body, wheels = view.layers["kendaraan"].artists[0], view.layers["kendaraan"].artists[1:5]
    c = body.get_xy()
    sides = sorted(round(float(np.hypot(*(c[i + 1] - c[i]))), 4) for i in range(4))
    assert sides == [1.455, 1.455, 2.57, 2.57]
    th = view.vehicle.pose()[2]
    for w, d in zip(wheels, (20, 15, -20, -15)):
        q = w.get_xy()
        ang = math.atan2(*(q[0] - q[1])[::-1])                                         # sisi panjang roda
        assert math.degrees(math.remainder(ang - th, 2 * math.pi)) == pytest.approx(d, abs=1e-6)


def test_hanya_elemen_yang_ada_di_peta_yang_terdaftar(view):
    keys = [k for k, _ in view.present()]
    assert {"kendaraan", "jalur", "henti", "awal", "tujuan"} <= set(keys) and not {"rintangan", "aman", "segmen", "p0"} & set(keys)
    view.add_obstacle(-32.0, 95.0, 0.6)
    view.set_segment(np.array([-32.0, -33.0]), np.array([99.0, 92.0]))
    keys = [k for k, _ in view.present()]
    assert {"rintangan", "aman", "segmen"} <= set(keys)


def test_elemen_bisa_disembunyikan_kecuali_yang_terkunci(view):
    view.toggle("henti")
    assert not view.layers["henti"].shown and "henti" in [k for k, _ in view.present()]
    assert not view.layers["henti"].artists[0].get_visible()
    view.toggle("henti")
    assert view.layers["henti"].artists[0].get_visible()
    view.add_obstacle(-32.0, 95.0, 0.6)
    for k in ("kendaraan", "jalur", "rintangan"):
        view.toggle(k)
        assert view.layers[k].shown


def test_jalur_yang_sudah_dan_belum_dilalui_berbeda_warna(view):
    view.vehicle.advance(8.0)
    view.tick()
    done, left = view.layers["dilalui"].artists[0], view.layers["jalur"].artists[0]
    x, y, _ = view.vehicle.pose()
    assert (done.get_xdata()[-1], done.get_ydata()[-1]) == pytest.approx((x, y))
    assert (left.get_xdata()[0], left.get_ydata()[0]) == pytest.approx((x, y))
    assert done.get_color() != left.get_color()


def test_ikuti_kendaraan_menjaga_kendaraan_di_tengah_peta(view):
    view.set_follow(True)
    draws = view.full_draws
    while view.vehicle.phase == "jalan":
        view.vehicle.advance(1 / 30)
        view.tick()
        x, y, _ = view.vehicle.pose()
        px, py = view.ax.transAxes.inverted().transform(view.ax.transData.transform((x, y)))
        assert 0.15 < px < 0.85 and 0.15 < py < 0.85
    assert view.full_draws - draws < 15                                                 # peta digeser bertahap, bukan setiap frame


def test_frame_biasa_tidak_menggambar_ulang_latar(view):
    n = view.full_draws
    for _ in range(30):
        view.vehicle.advance(1 / 60)
        view.tick()
    assert view.full_draws == n
