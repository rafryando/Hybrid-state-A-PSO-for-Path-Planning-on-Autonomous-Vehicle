"""Uji antarmuka utuh dengan proses perencana sungguhan. Dilewati bila tkinter atau layar tidak tersedia."""
import math
import time

import numpy as np
import pytest

tk = pytest.importorskip("tkinter")
from _tkinter import DONT_WAIT  # noqa: E402

from hapso.sim.playback import ARRIVED, DRIVE  # noqa: E402

SIZES = [(1400, 880), (1920, 1080)]


@pytest.fixture(scope="module")
def app():
    with pytest.MonkeyPatch.context() as m:
        m.setenv("HAPSO_PLANNER", "final")
        try:
            root = tk.Tk()
        except tk.TclError as exc:
            pytest.skip(f"tidak ada layar: {exc}")
        from hapso.ui.live import LiveApp
        a = LiveApp(root, 45, 23, "P", 1)
        a.v_weights.set("W1")
        wait(a, lambda: a.proc.ready, 30)
        a.plan()
        wait(a, lambda: a.pb is not None and not a.proc.busy, 60)
        yield a
        a.close()


def step(root, limit=0.05):
    """Proses kejadian satu per satu seperti mainloop. root.update() baru kembali bila tidak ada lagi yang menunggu;
    di komputer yang butuh lebih dari 16 ms per bingkai, ia baru kembali setelah kendaraan tiba di tujuan."""
    t0 = time.perf_counter()
    while root.tk.dooneevent(DONT_WAIT) and time.perf_counter() - t0 < limit:
        pass
    root.update_idletasks()


def wait(a, cond, timeout=20.0, each=None):
    t0 = time.perf_counter()
    while not cond():
        assert time.perf_counter() - t0 < timeout, f"terlalu lama; keadaan: {a.state()}"
        step(a.root)
        if each:
            each()
        time.sleep(0.001)


def spin(a, seconds, each=None):
    t0 = time.perf_counter()
    while time.perf_counter() - t0 < seconds:
        step(a.root)
        if each:
            each()
        time.sleep(0.0005)


def fresh(a, u=1.5, factor=1.0, play=True):
    a.set_speed(u)
    a.set_factor(factor)
    a.restart()
    wait(a, lambda: not a.proc.busy)
    if not play:
        a.toggle_play()


def click_ahead(a, metres, lateral=0.0):
    p, s = a.pb.path, a.pb.s + metres
    k = int(np.searchsorted(p.s, s))
    a.add_obstacle(p.x[k] - lateral * math.sin(p.theta[k]), p.y[k] + lateral * math.cos(p.theta[k]))


def box(w):
    x, y = w.winfo_rootx(), w.winfo_rooty()
    return x, y, x + w.winfo_width(), y + w.winfo_height()


def map_box(a):
    """Kotak sumbu peta dalam koordinat layar."""
    x, y, _, y1 = box(a.view.widget)
    b = a.view.ax.bbox
    return x + b.x0, y1 - b.y1, x + b.x1, y1 - b.y0


def overlap(p, q):
    return max(0, min(p[2], q[2]) - max(p[0], q[0])) * max(0, min(p[3], q[3]) - max(p[1], q[1]))


def clipped(widget, scroll=()):
    """Teks yang lebih besar dari tempatnya atau keluar dari jendela."""
    out, top = [], widget.winfo_toplevel()
    X0, Y0, X1, Y1 = box(top)
    for w in widget.winfo_children():
        if not w.winfo_ismapped() or w in scroll or w.winfo_class() == "Toplevel":
            continue
        if w.winfo_class() in ("Label", "TLabel", "TButton", "Radiobutton", "TCheckbutton", "Checkbutton", "TCombobox"):
            x0, y0, x1, y1 = box(w)
            if w.winfo_reqwidth() > w.winfo_width() + 1 or w.winfo_reqheight() > w.winfo_height() + 1 or x0 < X0 or y0 < Y0 or x1 > X1 or y1 > Y1:
                out.append((w.winfo_class(), str(w.cget("text")) if "text" in w.keys() else "", (w.winfo_reqwidth(), w.winfo_width()), box(w)))
        out += clipped(w, scroll)
    return out


def chart_texts(chart):
    """Semua teks grafik yang benar-benar digambar (label tick di luar batas sumbu tidak digambar)."""
    ax, out = chart.ax, [chart.title, chart.ax.xaxis.label, chart.ax.yaxis.label, *chart.fig.legends[0].get_texts()]
    for axis, (lo, hi) in ((ax.xaxis, ax.get_xlim()), (ax.yaxis, ax.get_ylim())):
        out += [t.label1 for t in axis.get_major_ticks() if lo <= t.get_loc() <= hi and t.label1.get_text()]
    return out


def test_metrik_yang_tampil_sama_dengan_baseline(app):
    m = app.metrics.values()
    assert (m["panjang"], m["jarak"], m["lengkung"]) == ("38,52 m", "0,810 m (lingkaran)", "0,300 1/m (radius 3,3 m)")
    assert m["biaya"] == "0,7504 → 0,2552 (turun 66%)" and m["henti"] == "1" and m["deviasi"] == "0,052 m" and m["periksa"] == "Lolos"
    assert app.state() == "Siap" and app.main_btn.cget("text") == "Putar"


@pytest.mark.parametrize("size", SIZES)
@pytest.mark.parametrize("full", [False, True])
@pytest.mark.parametrize("advanced", [False, True])
def test_legenda_di_luar_peta_dan_tidak_ada_teks_terpotong(app, size, full, advanced):
    fresh(app, play=True)
    click_ahead(app, 14.0)                                                                # legenda terpanjang: ada rintangan dan ruas perbaikan
    wait(app, lambda: not app.clock.pending and not app.proc.busy)
    app.root.geometry(f"{size[0]}x{size[1]}+0+0")
    app.set_full(full)
    app.set_advanced(advanced)
    spin(app, 0.6)
    try:
        leg = app.full_legend if full else app.legend
        b = box(leg.frame)
        assert leg.frame.winfo_ismapped() and leg.frame.winfo_height() > 90
        assert overlap(b, map_box(app)) == 0 and overlap(b, box(app.view.widget)) == 0
        win = box(app.root)                                                               # di Windows, Penuh benar-benar selebar layar
        assert win[0] <= b[0] and win[1] <= b[1] and b[2] <= win[2] and b[3] <= win[3]
        assert app.view.ax.get_legend() is None and not app.view.fig.legends
        assert clipped(app.root, scroll=(app.legend.inner, app.full_legend.inner)) == []
        for lg in (leg,):
            assert all(w.winfo_reqwidth() <= lg.canvas.winfo_width() for w in lg.inner.winfo_children())
        if not full:
            r, f = app.chart.canvas.get_renderer(), app.chart.fig.bbox
            assert app.chart.frame.winfo_ismapped() and len(chart_texts(app.chart)) > 8
            for t in chart_texts(app.chart):
                e = t.get_window_extent(r)
                assert e.x0 >= 0 and e.y0 >= 0 and e.x1 <= f.width and e.y1 <= f.height, t.get_text()
            assert not app.chart.fig.legends[0].get_window_extent(r).overlaps(app.chart.ax.bbox)
    finally:
        app.set_full(False)
        app.set_advanced(False)


def test_contoh_legenda_sama_persis_dengan_gambar_di_peta(app):
    from hapso.ui.panels import sample_artists
    for key, lay in app.view.layers.items():
        if not lay.artists:
            continue
        src, smp = lay.artists[0], sample_artists(lay)[0]
        names = (["color", "linewidth", "linestyle", "marker", "markersize", "markerfacecolor", "markeredgecolor", "alpha"]
                 if hasattr(src, "get_marker") else ["facecolor", "edgecolor", "linewidth", "linestyle"])
        for n in names:
            assert getattr(smp, "get_" + n)() == getattr(src, "get_" + n)(), (key, n)


def test_legenda_mengikuti_isi_peta(app):
    fresh(app)
    spin(app, 0.3)
    assert not {"rintangan", "aman", "segmen"} & set(app.legend.keys())
    click_ahead(app, 14.0)
    wait(app, lambda: not app.clock.pending and not app.proc.busy)
    spin(app, 0.3)
    assert {"rintangan", "aman", "segmen", "kendaraan", "jalur"} <= set(app.legend.keys())
    app.legend.click("aman")
    spin(app, 0.2)
    assert not app.view.layers["aman"].shown and "aman" in app.legend.keys()
    app.legend.click("aman")


def test_laju_nyata_di_antarmuka_1_5_meter_per_detik(app):
    fresh(app, u=1.5)
    wait(app, lambda: app.pb.u > 1.4999)
    s0, t0 = app.pb.s, time.perf_counter()
    spin(app, 5.0)
    v = (app.pb.s - s0) / (time.perf_counter() - t0)
    assert v == pytest.approx(1.5, rel=0.02)


def test_minimal_30_fps_saat_perencanaan_ulang_dan_posisi_tidak_melompat(app):
    app.root.geometry("1920x1080+0+0")
    fresh(app, u=1.5)
    wait(app, lambda: app.pb.s > 3)
    frames, pos = [], []
    app.on_frame = lambda now: (frames.append(now), pos.append(app.pb.pose()[:2]))
    try:
        click_ahead(app, 14.0)
        assert app.clock.pending and app.state() == "Merencanakan ulang"
        n0 = len(frames)
        t_det = app.clock.t_detect
        wait(app, lambda: not app.clock.pending)
        n1 = len(frames)
        t_rep = app.last_t_rep
        spin(app, 0.3)
    finally:
        app.on_frame = None
    d = np.diff(frames[n0:n1])
    assert len(d) / d.sum() >= 30, f"{len(d) / d.sum():.1f} FPS"
    assert np.percentile(d, 95) < 0.040
    assert np.hypot(*np.diff(np.array(pos), axis=0).T).max() < 1.5 * max(np.diff(frames)) + 0.03
    assert app.applied_at == pytest.approx(t_det + app.P.replan.t_lat + t_rep, abs=1e-6)
    assert app.metrics.values()["replan"].startswith("Jalur diperbaiki")


def test_faktor_4x_tidak_mengubah_keputusan(app):
    """Dulu pada 4x kendaraan bergerak 8 m/s di mata perencana, sehingga rintangan yang sama berakhir HOLD."""
    fresh(app, u=2.0, factor=4.0)
    wait(app, lambda: app.pb.s > 4)
    click_ahead(app, 14.0)
    wait(app, lambda: not app.clock.pending)
    assert app.metrics.values()["replan"].startswith("Jalur diperbaiki") and app.pb.phase == DRIVE


def test_panjang_rute_setelah_perbaikan_dihitung_dari_awal(app):
    fresh(app)
    wait(app, lambda: app.pb.s > 5)
    click_ahead(app, 14.0)
    wait(app, lambda: not app.clock.pending)
    text = app.metrics.values()["panjang"]
    total = float(text.split(" m")[0].replace(",", "."))
    assert "semula 38,52 m" in text and 38.4 < total < 42


def test_hold_mengerem_lalu_mencari_rute_baru(app):
    fresh(app, u=1.5, factor=2.0)
    wait(app, lambda: app.pb.s > 6)
    states, last, worst = set(), (*app.pb.pose()[:2], app.clock.t), 0.0

    def watch():
        """Lompatan = perpindahan yang melebihi laju tertinggi dikali waktu simulasi yang berlalu."""
        nonlocal last, worst
        states.add(app.state())
        now = (*app.pb.pose()[:2], app.clock.t)
        worst = max(worst, math.hypot(now[0] - last[0], now[1] - last[1]) - 1.5 * max(now[2] - last[2], 0.0))
        last = now
    click_ahead(app, 3.0)
    wait(app, lambda: app.pb.u == 0 and app.pb.phase == "tertahan", 20, watch)
    wait(app, lambda: not app.proc.busy and not app.clock.pending, 60, watch)
    assert "HOLD" in states and worst < 0.01


def test_tombol_utama_pintasan_dan_masukan_berubah(app):
    fresh(app)
    spin(app, 0.3)
    assert app.main_btn.cget("text") == "Jeda" and app.state() == "Berjalan"
    app.root.focus_force()
    app.root.event_generate("<space>")
    spin(app, 0.2)
    s = app.pb.s
    spin(app, 0.3)
    assert app.pb.s == s and app.main_btn.cget("text") == "Putar" and app.state() == "Berhenti"
    app.v_goal.set(app.places[29])
    spin(app, 0.2)
    assert app.main_btn.cget("text") == "Rencanakan"
    app.v_goal.set(app.places[23])
    spin(app, 0.2)
    assert app.main_btn.cget("text") == "Putar"
    app.root.event_generate("<Key-f>")
    spin(app, 0.2)
    assert app.view.follow
    app.root.event_generate("<Key-f>")
    app.root.event_generate("<Key-r>")
    wait(app, lambda: not app.proc.busy)
    assert app.pb.s < 1.0 and app.playing


def test_sampai_tujuan_lalu_putar_lagi_dari_awal(app):
    fresh(app, u=2.0, factor=4.0)
    wait(app, lambda: app.pb.phase == ARRIVED, 30)
    spin(app, 0.2)
    assert app.state() == "Tiba" and app.main_btn.cget("text") == "Putar" and not app.playing
    n = app.view.full_draws
    spin(app, 0.5)
    assert app.view.full_draws == n and app.pb.travelled == pytest.approx(app.pb.total)
    app.main_action()
    wait(app, lambda: not app.proc.busy)
    assert app.playing and app.pb.s < 1.0


def test_semua_tombol_punya_keterangan(app):
    def buttons(w):
        for c in w.winfo_children():
            if c.winfo_class() in ("TButton", "Radiobutton", "Checkbutton", "TCombobox", "TScale", "TSpinbox"):
                yield c
            yield from buttons(c)
    missing = [str(b.cget("text")) if "text" in b.keys() else b.winfo_class() for b in buttons(app.root) if not getattr(b, "tip", None)]
    assert missing == []


def test_menyusun_legenda_tidak_menahan_animasi(app):
    app.set_full(False)
    fresh(app)
    app.view.add_obstacle(0.0, 0.0, 0.5)
    app.legend.refresh()
    app.view.clear_obstacles()
    app.legend.refresh()
    app.view.add_obstacle(0.0, 0.0, 0.5)                                                  # susunan yang sudah pernah digambar
    t0 = time.perf_counter()
    app.legend.refresh()
    assert (time.perf_counter() - t0) < 0.010
    app.view.clear_obstacles()


def test_legenda_tidak_membuat_ulang_baris_yang_sama(app):
    """Membuat ulang semua baris menahan animasi sekitar 50 ms di Windows, tepat saat rintangan muncul."""
    app.set_full(False)
    fresh(app)

    def seen():
        step(app.root)
        rows = sorted((w for w in app.legend.inner.winfo_children() if w.winfo_ismapped()), key=lambda w: w.winfo_y())
        return rows, [r.winfo_children()[1].cget("text") for r in rows]

    app.legend.refresh()                                                                  # di aplikasi legenda disegarkan berkala
    before, names = seen()
    app.view.add_obstacle(0.0, 0.0, 0.5)
    app.legend.refresh()
    rows, more = seen()
    assert set(before) <= set(rows) and more == [v.label for _, v in app.view.present()] and "Rintangan baru" in more
    app.view.clear_obstacles()
    app.legend.refresh()
    assert seen() == (before, names)


def test_sebelum_berangkat_legenda_tidak_memuat_jalur_yang_sudah_dilalui(app):
    app.restart()
    app.playing = False
    wait(app, lambda: not app.proc.busy)
    spin(app, 0.3)
    assert app.pb.travelled == 0 and "dilalui" not in app.legend.keys()
    app.toggle_play()
    wait(app, lambda: app.pb.s > 0.5)
    spin(app, 0.2)
    assert "dilalui" in app.legend.keys()


def test_semua_angka_memakai_koma_desimal(app):
    import re
    app.view.set_follow(True)
    spin(app, 0.2)
    axes = [app.view.ax, app.chart.ax]
    texts = [t.get_text() for a in axes for t in (*a.get_xticklabels(), *a.get_yticklabels())]
    app.view.set_follow(False)
    assert len(texts) > 10 and not [t for t in texts + list(app.metrics.values().values()) if re.search(r"\d\.\d", t)]
    assert any("," in t.get_text() for t in app.chart.ax.get_yticklabels())


@pytest.mark.parametrize("size", SIZES)
def test_kalimat_terpanjang_tetap_muat(app, size):
    from hapso.sim.playback import REASONS
    from hapso.ui import texts as T
    app.root.geometry(f"{size[0]}x{size[1]}+0+0")
    app.playing = False
    spin(app, 0.3)
    values = [("replan", T.replan_text(a)) for a in T.REPLAN] + [("periksa", T.check_text({"ok": False, "kinds": [k]})) for k in T.CHECKS]
    values += [("jalur", T.candidate(c, True)) for c in ("G", "P0")] + [("panjang", "139,08 m (semula 138,52 m)"), ("jalur", "Tidak ada yang layak")]
    bad = []
    for key, v in values:
        app.metrics.set(key, v)
        app.root.update_idletasks()
        bad += clipped(app.metrics.frame)
        app.metrics.set(key, "–")
    for why in [*(REASONS.values() if isinstance(REASONS, dict) else REASONS), "memutar roda"]:
        app.status.set("Merencanakan ulang", f"1,86 m/s ({why})", "138,5 / 138,5 m", "1234,5 s", 1.0)
        app.root.update_idletasks()
        bad += clipped(app.status.frame)
    assert bad == []


def test_galat_di_satu_frame_tidak_mematikan_antarmuka(app, monkeypatch, capsys):
    fresh(app)
    monkeypatch.setattr(app, "_advance", lambda *a: 1 / 0)
    spin(app, 0.2)
    monkeypatch.undo()
    assert app.state() == "Berhenti" and "Galat" in app.hint.cget("text")
    app.toggle_play()
    s = app.pb.s
    spin(app, 0.5)
    assert app.pb.s > s


def test_mode_penuh_hanya_peta_kontrol_putar_dan_legenda(app):
    app.root.geometry("1920x1080+0+0")
    app.set_full(False)
    spin(app, 0.4)
    before = app.view.widget.winfo_height()
    app.set_full(True)
    spin(app, 0.6)
    try:
        assert not any(w.winfo_ismapped() for w in (app.route_box, app.method_box, app.adv_btn, app.metrics.frame, app.chart.frame))
        assert app.main_btn.winfo_ismapped() and app.legend_btn.winfo_ismapped() and app.view.widget.winfo_height() > before
        app.toggle_legend()
        spin(app, 0.2)
        assert not app.full_legend.frame.winfo_ismapped()
        app.toggle_legend()
    finally:
        app.root.event_generate("<Escape>")
        spin(app, 0.4)
    assert not app.is_full and app.route_box.winfo_ismapped() and app.metrics.frame.winfo_ismapped()


@pytest.mark.parametrize("size", [(1280, 640), (1366, 690), (1536, 793)])
def test_layar_laptop_kecil_grafik_dan_metrik_bergantian(app, size):
    """Ukuran jendela 1080p dengan skala Windows 150%, laptop 1366x768, dan 1080p dengan skala 125%, setelah dikurangi
    bilah tugas dan judul."""
    fresh(app)
    click_ahead(app, 14.0)
    wait(app, lambda: not app.clock.pending and not app.proc.busy)
    app.root.geometry(f"{size[0]}x{size[1]}+0+0")
    spin(app, 0.5)
    try:
        assert (app.root.winfo_width(), app.root.winfo_height()) == size                  # tidak dipaksa melebar melewati layar
        for page, on, off in (("metrik", app.metrics.frame, app.chart.frame), ("grafik", app.chart.frame, app.metrics.frame)):
            app.set_page(page)
            spin(app, 0.3)
            assert on.winfo_ismapped() and not off.winfo_ismapped() and app.legend.frame.winfo_height() > 60
            assert overlap(box(app.legend.frame), box(on)) == 0 and overlap(box(app.legend.frame), map_box(app)) == 0
            assert clipped(app.root, scroll=(app.legend.inner, app.full_legend.inner)) == []
        app.set_advanced(True)
        for page in ("metrik", "legenda"):
            app.set_page(page)
            spin(app, 0.3)
            assert clipped(app.root, scroll=(app.legend.inner, app.full_legend.inner)) == []
        assert app.legend.frame.winfo_height() > 200 and not app.metrics.frame.winfo_ismapped()
    finally:
        app.set_page("metrik")
        app.set_advanced(False)
        app.root.geometry("1400x880+0+0")
        spin(app, 0.3)
    assert app.metrics.frame.winfo_ismapped() and app.chart.frame.winfo_ismapped()


def test_dibuka_dari_perintah_biasa_dan_menyimpan_tiga_tangkapan(app, tmp_path):
    """Program sungguhan (proses baru): rencanakan, jalan, rintangan baru, sampai tujuan. `app` hanya memastikan ada layar."""
    import subprocess
    import sys
    pytest.importorskip("PIL")
    r = subprocess.run([sys.executable, "-m", "scripts.run_live", "--snapshot", str(tmp_path / "antarmuka.png")],
                       capture_output=True, text=True, timeout=90)
    assert r.returncode == 0, r.stderr
    assert "Traceback" not in r.stderr, r.stderr
    assert sorted(p.name for p in tmp_path.iterdir()) == ["antarmuka_1_rencana.png", "antarmuka_2_replan.png", "antarmuka_3_akhir.png"]


def test_rintangan_sebelum_berangkat_langsung_diterapkan(app):
    app.restart()
    app.playing = False
    wait(app, lambda: not app.proc.busy)
    click_ahead(app, 14.0)
    assert app.state() == "Merencanakan ulang" and not app.playing
    wait(app, lambda: not app.proc.busy)
    spin(app, 0.2)
    assert app.pb.s == 0 and app.state() == "Siap" and app.pb.path is not app.path0
    assert app.metrics.values()["replan"].startswith("Jalur diperbaiki") and app.main_btn.cget("text") == "Putar"


def test_rintangan_saat_jeda_menjalankan_kendaraan_lagi(app):
    fresh(app)
    wait(app, lambda: app.pb.s > 2)
    app.toggle_play()
    click_ahead(app, 14.0)
    assert app.playing
    wait(app, lambda: not app.clock.pending)
    assert app.pb.phase == DRIVE


def test_jalan_tertutup_berhenti_lalu_ulangi_memulihkan(app):
    fresh(app, u=1.5, factor=2.0)
    wait(app, lambda: app.pb.s > 6)
    app.v_radius.set(2.0)
    try:
        for side in (0.0, 4.5, -4.5):                                                     # menutup lebar jalan sekitar 11 m
            wait(app, lambda: not app.clock.pending and not app.proc.busy, 60)
            if app.pb.phase == DRIVE and not app.pb.holding:
                app.add_obstacle(app.path0.x[400] + side, app.path0.y[400])
        wait(app, lambda: app._stuck or app.pb.phase == ARRIVED, 90)
        spin(app, 0.3)
        assert app._stuck and app.state() == "HOLD" and "Ulangi" in app.hint.cget("text")
        assert app.main_btn.instate(["disabled"])
    finally:
        app.v_radius.set(0.6)
    app.restart()
    wait(app, lambda: not app.proc.busy)
    spin(app, 0.3)
    assert app.playing and app.view.obstacles == [] and app.metrics.values()["panjang"] == "38,52 m"


def test_awal_sama_dengan_tujuan_diberi_pesan_lalu_bisa_dilanjutkan(app):
    app.v_goal.set(app.places[45])
    app.plan()
    wait(app, lambda: not app.planning)
    spin(app, 0.2)
    assert app.state() == "Gagal" and "sama" in app.hint.cget("text")
    app.v_goal.set(app.places[23])
    app.plan()
    wait(app, lambda: app.pb is not None and not app.proc.busy, 60)
    spin(app, 0.2)
    assert app.state() == "Siap" and app.metrics.values()["panjang"] == "38,52 m"


def replace_event(app, monkeypatch, kind, new):
    """Ganti satu jenis kejadian dari proses perencana, seolah-olah perencana gagal."""
    real = app.proc.poll

    def poll():
        out = []
        for ev in real():
            out += [{**new, "job": ev["job"]}] if ev["type"] == kind else [] if ev["type"] == "check" else [ev]
        return out
    monkeypatch.setattr(app.proc, "poll", poll)


def test_perencana_gagal_saat_ada_rintangan_kendaraan_berhenti(app, monkeypatch):
    """Tanpa jalur yang tervalidasi, kendaraan tidak boleh meneruskan jalur lama menembus rintangan."""
    fresh(app)
    wait(app, lambda: app.pb.s > 4)
    replace_event(app, monkeypatch, "replan", {"type": "error", "text": "ValueError: contoh"})
    click_ahead(app, 14.0)
    ox, oy, r = app.view.obstacles[0]
    wait(app, lambda: not app.playing, 20)
    spin(app, 0.2)
    x, y, _ = app.pb.pose()
    assert app.state() == "HOLD" and app._stuck and math.hypot(x - ox, y - oy) > r + 2.0
    assert app.metrics.values()["replan"] == "Berhenti: perhitungan gagal"


def test_perencana_gagal_mencari_rute_baru_tidak_diulang_terus(app, monkeypatch):
    fresh(app)
    wait(app, lambda: app.pb.s > 6)
    replace_event(app, monkeypatch, "recover", {"type": "error", "text": "ValueError: contoh"})
    sent, real = [], app.proc.send
    monkeypatch.setattr(app.proc, "send", lambda kind, **kw: (sent.append(kind), real(kind, **kw)))
    click_ahead(app, 5.0)
    wait(app, lambda: app._stuck, 30)
    spin(app, 1.0)
    assert sent.count("recover") == 1 and not app.playing and app.state() == "HOLD"


def test_jarak_terdekat_ikut_rintangan_baru_walau_jalur_tidak_berubah(app):
    fresh(app)
    wait(app, lambda: app.pb.s > 3)
    app.v_radius.set(0.4)
    click_ahead(app, 14.0, 1.9)
    app.v_radius.set(0.6)
    wait(app, lambda: not app.clock.pending and not app.proc.busy)
    spin(app, 0.2)
    m = app.metrics.values()
    assert m["replan"] == "Jalur tetap aman, tetapi dekat" and m["periksa"] == "Lolos"
    assert float(m["jarak"].split(" m")[0].replace(",", ".")) == pytest.approx(0.608, abs=0.15)      # dulu tetap 0,810


def test_saat_hold_pemeriksaan_dan_waktu_tidak_menyesatkan(app):
    fresh(app)
    wait(app, lambda: app.pb.s > 6)
    click_ahead(app, 5.0)
    wait(app, lambda: not app.clock.pending and app.pb.holding)
    spin(app, 0.2)
    m = app.metrics.values()
    assert m["periksa"] == "Gagal: terlalu dekat rintangan" and m["jarak"] == "Jalur lama menabrak rintangan"
    t_rep = m["t_ulang"]
    app.set_factor(4.0)
    wait(app, lambda: app._stuck or (app.pb.phase == DRIVE and not app.pb.holding and not app.clock.pending), 60)
    spin(app, 0.2)
    assert app.metrics.values()["t_ulang"].startswith(t_rep + " (rute baru ")               # t_rep hanya R1-R6, bukan R8


def test_hold_sebelum_berangkat_langsung_mencari_rute_baru(app):
    app.restart()
    app.playing = False
    wait(app, lambda: not app.proc.busy)
    click_ahead(app, 6.0)
    wait(app, lambda: not app.proc.busy and not app._standing, 40)
    spin(app, 0.2)
    assert not app.playing and app.pb.travelled == 0
    assert (app.state(), app.main_btn.cget("text")) == ("Siap", "Putar") and app.metrics.values()["replan"] == "Rute baru dari posisi berhenti"


def test_simpan_tidak_merusak_gambar_peta(app, tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    fresh(app)
    wait(app, lambda: app.pb.s > 3)
    app.save()
    wait(app, lambda: app.pb.s > 5)
    app.playing = False
    spin(app, 0.1)
    app.view.tick()
    blit = np.asarray(app.view.canvas.buffer_rgba()).copy()
    app.view._dirty = True
    app.view.tick()
    assert (np.abs(blit.astype(int) - np.asarray(app.view.canvas.buffer_rgba())).max() < 40)


def test_simpan_setelah_perencanaan_ulang_tidak_menimpa_rencana_awal(app, tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    fresh(app)
    app.save()
    first = {p.name: p.read_bytes() for p in (tmp_path / "out/live").glob("*.csv")}
    wait(app, lambda: app.pb.s > 3)
    click_ahead(app, 14.0)
    wait(app, lambda: not app.clock.pending and not app.proc.busy)
    app.save()
    after = {p.name: p.read_bytes() for p in (tmp_path / "out/live").glob("*.csv")}
    assert len(first) == 1 and len(after) == 2 and all(after[k] == v for k, v in first.items())


def test_ikuti_tetap_berlaku_setelah_rencana_baru(app):
    fresh(app)
    app.toggle_follow()
    spin(app, 0.2)
    scale = app.view.mpp
    app.playing = False
    app.plan()
    app.toggle_follow()                                                                   # bisa dimatikan walau rute belum ada
    assert not app.view.follow
    wait(app, lambda: app.pb is not None and not app.proc.busy, 60)
    app.toggle_follow()
    app.playing = False
    app.plan()
    wait(app, lambda: app.pb is not None and not app.proc.busy, 60)
    spin(app, 0.2)
    assert app.view.follow and app.view.mpp == pytest.approx(scale)
    app.toggle_follow()


def test_galat_satu_kejadian_tidak_mengunci_tombol(app, monkeypatch):
    monkeypatch.setattr(app, "_planned", lambda ev: 1 / 0)
    app.playing = False
    app.plan()
    wait(app, lambda: not app.planning, 20)
    spin(app, 0.2)
    monkeypatch.undo()
    assert app.main_btn.cget("text") == "Rencanakan" and app.main_btn.instate(["!disabled"]) and "Galat" in app.hint.cget("text")
    app.plan()
    wait(app, lambda: app.pb is not None and not app.proc.busy, 60)


def test_batal_menghentikan_perhitungan_yang_lama(app):
    """Rute 34 ke 20 perlu lebih dari 30 s. Klik ganda pada Rencanakan tidak boleh langsung membatalkan."""
    names = app.v_start.get(), app.v_goal.get()
    app.playing = False
    app._say("Pesan lama", 30.0)                                                          # tidak boleh menutupi petunjuk Batal
    app.v_start.set(app.places[34])
    app.v_goal.set(app.places[20])
    try:
        app.plan()
        app.main_action()                                                                 # klik kedua yang tidak sengaja
        app._refresh()
        assert app.planning and app.main_btn.cget("text") == "Menghitung…" and app.main_btn.instate(["disabled"])
        wait(app, lambda: app.main_btn.cget("text") == "Batal", 3)
        assert app.main_btn.instate(["!disabled"]) and "Batal" in app.hint.cget("text")
        app.main_btn.invoke()
        assert not app.planning
        wait(app, lambda: app.main_btn.cget("text") == "Rencanakan", 10)
        assert app.state() == "Siap" and "dibatalkan" in app.hint.cget("text") and app.main_btn.instate(["!disabled"])
        assert app.pb is None and app.metrics.values()["panjang"] == "–"
    finally:
        app.cancel()
        app.v_start.set(names[0])
        app.v_goal.set(names[1])
    app.plan()
    wait(app, lambda: app.pb is not None and not app.proc.busy, 60)
    assert app.metrics.values()["biaya"].startswith("0,7504 → 0,2552")


def test_acak_hanya_memilih_pasangan_yang_sudah_terbukti_berhasil(app, monkeypatch):
    names, got = (app.v_start.get(), app.v_goal.get()), []
    monkeypatch.setattr(app, "plan", lambda: got.append((app.inputs()["start"], app.inputs()["goal"])))
    for _ in range(600):
        app.random_pair()
    app.v_start.set(names[0])
    app.v_goal.set(names[1])
    bad = {(19, 8), (28, 27), (43, 36), (43, 41), (43, 42), (20, 34), (34, 20), (36, 44), (44, 36), (36, 43)}
    assert len(got) == 600 and not bad & set(got) and len(set(got)) >= 50
    assert all(20 <= math.hypot(app.cps[a].x - app.cps[b].x, app.cps[a].y - app.cps[b].y) <= 80 for a, b in got)


def test_metode_tanpa_pso_menjelaskan_grafik_yang_kosong(app):
    app.v_method.set("Hybrid A* saja (B0)")
    app.plan()
    try:
        wait(app, lambda: app.pb is not None and not app.proc.busy, 60)
        spin(app, 0.2)
        assert "tidak memakai" in app.chart.note.get_text() and not app.chart.ax.axison and not app.chart.fig.legends
        assert app.metrics.values()["t_opt"] == "Tidak dipakai" and app.metrics.values()["henti"] == "3"
        x, y = app.view.layers["henti"].artists[0].get_data()
        assert len(x) == 3
    finally:
        app.v_method.set("Hybrid A* + PSO usulan (P)")
        app.plan()
        wait(app, lambda: app.pb is not None and not app.proc.busy, 60)
    assert len(app.chart.fig.texts) == 2                                                  # judul dan satu keterangan
    assert app.chart.ax.axison and app.chart.note.get_text() == "" and app.metrics.values()["panjang"] == "38,52 m"


def test_proses_perencana_mati_dilaporkan(app):
    """Harus terakhir: proses perencana tidak dihidupkan lagi."""
    app.proc._proc.kill()
    wait(app, lambda: app.dead, 5)
    spin(app, 0.2)
    assert app.state() == "Gagal" and "Tutup aplikasi" in app.hint.cget("text") and app.main_btn.instate(["disabled"])
