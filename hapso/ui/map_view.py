"""Panel peta: latar digambar sekali, lalu tiap frame hanya kendaraan dan jalurnya yang digambar (blitting)."""
from __future__ import annotations

import math

import matplotlib

matplotlib.use("TkAgg")
import numpy as np  # noqa: E402
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg  # noqa: E402
from matplotlib.colors import ListedColormap  # noqa: E402
from matplotlib.figure import Figure  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import Circle, Polygon  # noqa: E402

from hapso.geometry import to_world  # noqa: E402
from hapso.vehicle.footprint import body_local, circle_centers, wheel_local  # noqa: E402

BLOCKED = "#3d4a44"
MARGIN = (58, 46, 14, 14)            # px: kiri, bawah, kanan, atas (untuk angka dan nama sumbu)
CLICK_PX = 5                          # px: gerak mouse di bawah ini dianggap klik, bukan geser
MPP = (0.004, 2.5)                    # m/px: batas zoom
FOLLOW_BOX = 0.27                     # peta digeser bila kendaraan lebih jauh dari ini dari tengah (bagian lebar/tinggi)


class Layer:
    """Satu elemen peta = satu baris legenda."""

    def __init__(self, label, artists=(), locked=False, moving=False, note=""):
        self.label, self.artists, self.locked, self.moving, self.note = label, list(artists), locked, moving, note
        self.shown = True

    def has_data(self):
        for a in self.artists:
            if isinstance(a, Line2D):
                x = np.asarray(a.get_xdata(), float)
                if len(x) and np.isfinite(x).any():
                    return True
            elif getattr(a, "in_use", True):
                return True
        return False


class MapView:
    def __init__(self, parent, P, full, prm, on_click=None, on_layers=None):
        self.P, self.full, self.prm = P, full, prm
        self.on_click, self.on_layers = on_click or (lambda x, y: None), on_layers or (lambda: None)
        self.vehicle, self.follow = None, False
        self.full_draws, self._dirty, self._drag, self._auto = 0, True, None, True
        self._route = None
        self.cx, self.cy, self.mpp = 0.0, 0.0, 0.1
        self.fig = Figure(figsize=(7, 5), dpi=100, facecolor="white")
        self.ax = self.fig.add_axes((0.1, 0.1, 0.8, 0.8))
        self.canvas = FigureCanvasTkAgg(self.fig, parent)
        self.widget = self.canvas.get_tk_widget()
        self._build()
        c = self.canvas.mpl_connect
        c("draw_event", self._on_draw)
        c("resize_event", self._on_resize)
        c("button_press_event", self._press)
        c("motion_notify_event", self._move)
        c("button_release_event", self._release)
        c("scroll_event", self._scroll)

    # ------------------------------------------------------------ elemen peta
    def _build(self):
        ax = self.ax
        ax.set_facecolor(BLOCKED)
        ax.set_xlabel("x (m)", fontsize=9, labelpad=2)
        ax.set_ylabel("y (m)", fontsize=9, labelpad=2)
        ax.tick_params(labelsize=8.5)
        self.img = ax.imshow(np.zeros((2, 2)), cmap=ListedColormap(["#ffffff", BLOCKED]), origin="lower", vmin=0, vmax=1,
                             interpolation="nearest", zorder=0, aspect="auto")

        def line(z, *a, **k):
            ln, = ax.plot([], [], *a, zorder=z, **k)
            return ln
        ahead = line(3.0, lw=4.0, c="#2e8b57", solid_capstyle="round")
        done = line(2.9, lw=4.0, c="#a9bdb4", solid_capstyle="round")
        seg = line(3.1, lw=1.8, c="#2f6db5")
        p0 = line(2.0, ls="--", lw=1.4, c="#6b6b6b")
        g = line(2.1, lw=1.8, c="#f08a24")
        nodes = line(2.2, "o", ms=4, mfc="white", mec="#f08a24")
        exp = line(1.0, ".", ms=2.5, c="#8fb8de", alpha=0.8)
        start = line(4.0, "s", ms=10, c="#2f6db5")
        goal = line(4.0, "*", ms=15, c="#c0392b")
        stop = line(4.5, "o", ms=6.5, mfc="white", mec="#c0392b", mew=1.8)
        body = Polygon(np.zeros((4, 2)), closed=True, fc="#2e8b57", ec="#163f30", lw=1.4, alpha=0.75, zorder=6)
        wheels = [Polygon(np.zeros((4, 2)), closed=True, fc="#1b1b1b", ec="#000000", lw=0.6, zorder=6.1) for _ in range(4)]
        nose = Polygon(np.zeros((3, 2)), closed=True, fc="#ffd34d", ec="#163f30", lw=0.8, zorder=6.2)
        rings = [Circle((0, 0), self.P.env.rho, fc="none", ec="#2f6db5", ls="--", lw=0.9, zorder=5.5) for _ in range(3)]
        for a in (body, *wheels, nose, *rings):
            ax.add_patch(a)
            a.in_use = False
            a.set_visible(False)
        self._nose = np.array([(self.P.vehicle.body_front_x - 0.08, 0.0), (self.P.vehicle.body_front_x - 0.62, 0.36),
                               (self.P.vehicle.body_front_x - 0.62, -0.36)])
        self._body = body_local(self.P.vehicle)
        area = Polygon(np.zeros((3, 2)), fc=BLOCKED, ec="none")                      # contoh warna latar untuk legenda
        self.layers = {
            "kendaraan": Layer("Kendaraan (segitiga = depan)", [body, *wheels, nose], locked=True, moving=True),
            "lingkaran": Layer("Lingkaran pemeriksa tabrakan", rings, moving=True),
            "jalur": Layer("Jalur yang akan dilalui", [ahead], locked=True, moving=True),
            "dilalui": Layer("Jalur yang sudah dilalui", [done], moving=True),
            "segmen": Layer("Ruas hasil perencanaan ulang", [seg], moving=True),
            "henti": Layer("Titik henti", [stop], moving=True),
            "awal": Layer("Lokasi awal", [start], moving=True),
            "tujuan": Layer("Lokasi tujuan", [goal], moving=True),
            "rintangan": Layer("Rintangan baru", [], locked=True, moving=True),
            "aman": Layer("Batas aman untuk garis jalur", [], moving=True,
                          note="Garis jalur tidak masuk ke lingkaran ini bila pemeriksaan memakai lingkaran bodi. Bodi kendaraan boleh "
                               "melewatinya, karena jari-jari lingkaran bodi sudah ikut dihitung. "),
            "p0": Layer("Rute awal (Hybrid A*)", [p0]),
            "g": Layer("Jalur terbaik sementara (PSO)", [g]),
            "simpul": Layer("Titik kendali kurva (PSO)", [nodes]),
            "ekspansi": Layer("Titik yang diperiksa pencarian", [exp]),
            "latar": Layer("Area yang tidak bisa dilalui", [area], locked=True),
        }
        self.obstacles = []
        for lay in self.layers.values():
            for a in lay.artists:
                a.set_animated(lay.moving)

    def present(self):
        """Elemen yang sedang ada di peta (termasuk yang disembunyikan pengguna), urut untuk legenda."""
        return [(k, v) for k, v in self.layers.items() if v.has_data()]

    def toggle(self, key):
        lay = self.layers[key]
        if lay.locked:
            return
        lay.shown = not lay.shown
        self._apply_visible(lay)
        self._changed(static=not lay.moving)

    def _apply_visible(self, lay):
        for a in lay.artists:
            a.set_visible(lay.shown and getattr(a, "in_use", True))

    def _changed(self, static=False):
        self._dirty |= static
        self._frame_due = True
        self.on_layers()

    def _line(self, key, x, y):
        lay = self.layers[key]
        lay.artists[0].set_data(np.asarray(x, float), np.asarray(y, float))
        self._changed(static=not lay.moving)

    # ------------------------------------------------------------ isi peta
    def clear(self):
        self.vehicle = None
        for k in ("jalur", "dilalui", "segmen", "henti", "awal", "tujuan", "p0", "g", "simpul", "ekspansi"):
            self.layers[k].artists[0].set_data([], [])
        self.layers["p0"].artists[0].set_alpha(None)
        for k in ("kendaraan", "lingkaran"):
            for a in self.layers[k].artists:
                a.in_use = False
            self._apply_visible(self.layers[k])
        self.clear_obstacles()
        self._changed(static=True)

    def set_route(self, start, goal):
        self._route = np.array([start[:2], goal[:2]])
        self._line("awal", [start[0]], [start[1]])
        self._line("tujuan", [goal[0]], [goal[1]])

    def add_search(self, pts):
        ln = self.layers["ekspansi"].artists[0]
        self._line("ekspansi", np.r_[ln.get_xdata(), pts[:, 0]], np.r_[ln.get_ydata(), pts[:, 1]])

    def set_p0(self, x, y):
        self._route = np.c_[x, y]
        self._line("p0", x, y)

    def dim_p0(self):
        self.layers["p0"].artists[0].set_alpha(0.4)
        self._changed(static=True)

    def set_g(self, x, y):
        self._line("g", x, y)

    def set_nodes(self, x, y):
        self._line("simpul", x, y)

    def set_segment(self, x, y):
        self._line("segmen", x, y)

    def set_stops(self, x, y):
        self._line("henti", x, y)

    def set_vehicle(self, playback):
        self.vehicle = playback
        for k in ("kendaraan", "lingkaran"):
            for a in self.layers[k].artists:
                a.in_use = playback is not None
            self._apply_visible(self.layers[k])
        self._place_vehicle()
        self._changed()

    def add_obstacle(self, x, y, r):
        """Lingkaran rintangan dan batas aman (r + jari-jari lingkaran bodi + d_margin)."""
        e = self.P.env
        body = Circle((x, y), r, fc="#c0392b", ec="#7b1d14", lw=1.0, alpha=0.9, zorder=3.5)
        ring = Circle((x, y), r + e.rho + e.d_margin, fc="none", ec="#c0392b", ls=":", lw=1.3, zorder=3.4)
        for key, a in (("rintangan", body), ("aman", ring)):
            self.ax.add_patch(a)
            a.set_animated(True)
            a.in_use = True
            self.layers[key].artists.append(a)
            self._apply_visible(self.layers[key])
        self.obstacles.append((x, y, r))
        self._changed()

    def clear_obstacles(self):
        for key in ("rintangan", "aman"):
            for a in self.layers[key].artists:
                a.remove()
            self.layers[key].artists = []
        self.obstacles = []
        self._changed()

    def _place_vehicle(self):
        pb = self.vehicle
        if pb is None:
            return
        x, y, th = pb.pose()
        art = self.layers["kendaraan"].artists
        shapes = [self._body, *wheel_local(self.P.vehicle, pb.wheels()), self._nose]
        for a, pts in zip(art, shapes):
            a.set_xy(np.column_stack(to_world(pts[:, 0], pts[:, 1], x, y, th)))
        for c, xy in zip(self.layers["lingkaran"].artists, circle_centers(x, y, th, self.P.env.circle_x).reshape(-1, 2)):
            c.center = tuple(xy)
        done = self.layers["dilalui"]
        before = done.has_data()
        done.artists[0].set_data(*(pb.trail() if pb.travelled > 0 else ([], [])))
        if done.has_data() != before:
            self.on_layers()
        self.layers["jalur"].artists[0].set_data(*pb.ahead())

    # ------------------------------------------------------------ pandangan
    def _axes_px(self):
        w, h = self.fig.bbox.width, self.fig.bbox.height
        l, b, r, t = MARGIN
        return max(w - l - r, 50.0), max(h - b - t, 50.0)

    def fit(self, pad=4.0):
        """Tampilkan seluruh rute sebesar mungkin."""
        self._auto = True
        if self._route is None:
            h, w = self.full.shape
            o, r = self.full.origin, self.full.resolution
            pts, pad = np.array([o, (o[0] + w * r, o[1] + h * r)]), 0.0
        else:
            pts = self._route
        lo, hi = np.nanmin(pts, axis=0) - pad, np.nanmax(pts, axis=0) + pad
        w, h = self._axes_px()
        self.cx, self.cy = (lo + hi) / 2
        self.mpp = float(np.clip(max((hi[0] - lo[0]) / w, (hi[1] - lo[1]) / h), *MPP))
        self._dirty = True

    def set_follow(self, on):
        self.follow = bool(on)
        if self.follow:
            self.mpp = self.prm.view_follow_m / self._axes_px()[1]
            self._auto = False
            if self.vehicle is not None:
                self.cx, self.cy, _ = self.vehicle.pose()
            self._dirty = True
        else:
            self.fit()

    def _track(self):
        """Ikuti kendaraan: peta digeser bertahap, karena menggeser latar berarti menggambar ulang seluruhnya."""
        w, h = self._axes_px()
        x, y, _ = self.vehicle.pose()
        if abs(x - self.cx) > FOLLOW_BOX * w * self.mpp or abs(y - self.cy) > FOLLOW_BOX * h * self.mpp:
            ax, ay = self.vehicle.ahead()
            k = np.searchsorted(np.r_[0.0, np.cumsum(np.hypot(np.diff(ax), np.diff(ay)))], 0.2 * min(w, h) * self.mpp)
            k = min(int(k), len(ax) - 1)
            self.cx, self.cy = float(ax[k]), float(ay[k])                             # sisakan ruang di depan kendaraan
            self._dirty = True

    def _apply_view(self):
        W, H = self.fig.bbox.width, self.fig.bbox.height
        w, h = self._axes_px()
        self.ax.set_position((MARGIN[0] / W, MARGIN[1] / H, w / W, h / H))
        dx, dy = w * self.mpp / 2, h * self.mpp / 2
        x0, x1, y0, y1 = self.cx - dx, self.cx + dx, self.cy - dy, self.cy + dy
        self.ax.set_xlim(x0, x1)
        self.ax.set_ylim(y0, y1)
        gm = self.full                                                                # hanya bagian peta yang terlihat
        res, (ox, oy), (R, C) = gm.resolution, gm.origin, gm.shape
        c0, c1 = max(int((x0 - ox) / res), 0), min(int((x1 - ox) / res) + 1, C)
        r0, r1 = max(int((y0 - oy) / res), 0), min(int((y1 - oy) / res) + 1, R)
        if c1 <= c0 or r1 <= r0:
            self.img.set_visible(False)
            return
        k = max(int(self.mpp / res), 1)
        data = (gm.grid[r0:r1:k, c0:c1:k] != 0).astype(np.uint8)
        self.img.set_visible(True)
        self.img.set_data(data)
        self.img.set_extent((ox + c0 * res, ox + (c0 + data.shape[1] * k) * res, oy + r0 * res, oy + (r0 + data.shape[0] * k) * res))

    # ------------------------------------------------------------ gambar
    _frame_due = True

    def tick(self):
        """Dipanggil tiap frame. Latar hanya digambar ulang bila pandangan atau elemen latar berubah."""
        if self.vehicle is not None and self.follow and self._drag is None:
            self._track()
        self._place_vehicle()
        if self._dirty:
            self._dirty = False
            self._apply_view()
            self.canvas.draw()                                                        # memanggil _on_draw
        else:
            self.canvas.restore_region(self._bg)
            self._draw_moving()
            self.canvas.blit(self.ax.bbox)
        self._frame_due = False

    @property
    def due(self):
        """Ada perubahan yang belum tergambar walaupun kendaraan diam."""
        return self._dirty or self._frame_due

    def save(self, file, dpi=150):
        """Simpan gambar. Menyimpan ikut menimpa latar blit dengan ukuran berkas, jadi peta digambar ulang sesudahnya."""
        self.fig.savefig(file, dpi=dpi)
        self._dirty = True

    def _on_draw(self, _event):
        self.full_draws += 1
        self._bg = self.canvas.copy_from_bbox(self.ax.bbox)
        self._draw_moving()

    def _draw_moving(self):
        art = [a for lay in self.layers.values() if lay.moving for a in lay.artists if a.get_visible()]
        for a in sorted(art, key=lambda a: a.get_zorder()):
            self.ax.draw_artist(a)

    def _on_resize(self, _event):
        if self._auto:
            self.fit()
        self._apply_view()
        self._dirty = True

    # ------------------------------------------------------------ mouse
    def _press(self, e):
        if e.button == 1 and e.inaxes is self.ax:
            self._drag = {"px": (e.x, e.y), "centre": (self.cx, self.cy), "moved": False}

    def _move(self, e):
        d = self._drag
        if d is None:
            return
        dx, dy = e.x - d["px"][0], e.y - d["px"][1]
        if not d["moved"] and math.hypot(dx, dy) < CLICK_PX:
            return
        d["moved"], self._auto = True, False
        self.cx, self.cy = d["centre"][0] - dx * self.mpp, d["centre"][1] - dy * self.mpp
        self._dirty = True

    def _release(self, e):
        d, self._drag = self._drag, None
        if d is None or e.button != 1 or d["moved"] or e.inaxes is not self.ax:
            return
        self.on_click(float(e.xdata), float(e.ydata))

    def _scroll(self, e):
        if e.inaxes is not self.ax:
            return
        self.zoom(1.25 ** e.step, (e.x, e.y))

    def zoom(self, factor, at=None):
        """Perbesar (factor > 1) dengan titik peta di bawah kursor tetap di tempatnya."""
        b = self.ax.bbox
        px, py = at or ((b.x0 + b.x1) / 2, (b.y0 + b.y1) / 2)
        ox, oy = px - (b.x0 + b.x1) / 2, py - (b.y0 + b.y1) / 2
        new = float(np.clip(self.mpp / factor, *MPP))
        self.cx += ox * (self.mpp - new)
        self.cy += oy * (self.mpp - new)
        self.mpp, self._auto, self._dirty = new, False, True
