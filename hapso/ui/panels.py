"""Bagian-bagian antarmuka: tema, keterangan melayang, legenda, metrik, grafik biaya, dan status."""
from __future__ import annotations

import io
import tkinter as tk
import tkinter.font as tkfont
from tkinter import ttk

import numpy as np
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Polygon, Rectangle
from matplotlib.ticker import FuncFormatter
from matplotlib.transforms import IdentityTransform

from hapso.ui import texts as T

GREEN, GREEN_D, GREEN_L = "#1f5c45", "#163f30", "#d8ebe2"
SOFT, EDGE, INK, INK_2, MUTED = "#f3f7f5", "#dfe7e3", "#16261f", "#4a5a53", "#7b8a83"
COMMA = FuncFormatter(lambda v, _: f"{v:.3f}".replace(".", ","))
STATES = {"Menyiapkan": "#6b7f76", "Siap": "#4d6b5e", "Menghitung": "#a8720a", "Berjalan": "#2e8b57", "Berhenti": "#6b7f76",
          "Merencanakan ulang": "#2f6db5", "HOLD": "#c0392b", "Tiba": "#1f7a4d", "Gagal": "#c0392b"}
FAMILIES = ("Segoe UI", "Inter", "Noto Sans", "DejaVu Sans", "Liberation Sans")


class Fonts:
    """Huruf pertama yang tersedia dan memuat simbol yang dipakai (κ dan panah)."""

    def __init__(self, root):
        have = set(tkfont.families(root))
        ok = [f for f in FAMILIES if f in have and all(tkfont.Font(root, family=f, size=9).measure(c) > 0 for c in "κ→")]
        self.family = ok[0] if ok else tkfont.nametofont("TkDefaultFont", root).actual("family")
        self.symbols = bool(ok)
        self.root = root

    def __call__(self, size=9, *style):
        return (self.family, size, *style)

    def text(self, s):
        """Tanpa huruf yang memuat simbol, tulis pengganti yang tetap terbaca."""
        return s if self.symbols else s.replace("κ", "kappa").replace("→", "->")


class Tip:
    """Keterangan yang muncul saat kursor berhenti di atas widget."""

    def __init__(self, widget, text, fonts):
        self.w, self.message, self.fonts, self.top, self.job = widget, text, fonts, None, None
        widget.tip = self
        widget.bind("<Enter>", self._later, add="+")
        for ev in ("<Leave>", "<ButtonPress>", "<Destroy>"):
            widget.bind(ev, self.hide, add="+")

    def _later(self, _e):
        self.hide()
        self.job = self.w.after(450, self.show)

    def show(self):
        self.job = None
        self.top = t = tk.Toplevel(self.w)
        t.wm_overrideredirect(True)
        lab = tk.Label(t, text=self.fonts.text(self.message), bg="#22332c", fg="white", font=self.fonts(9), justify="left",
                       wraplength=330, padx=9, pady=6)
        lab.pack()
        t.update_idletasks()
        W, H, w, h = t.winfo_screenwidth(), t.winfo_screenheight(), t.winfo_reqwidth(), t.winfo_reqheight()
        x, y = self.w.winfo_rootx(), self.w.winfo_rooty() + self.w.winfo_height() + 6
        if y + h > H:
            y = self.w.winfo_rooty() - h - 6
        t.wm_geometry(f"+{max(min(x, W - w - 4), 0)}+{max(y, 0)}")

    def hide(self, _e=None):
        if self.job:
            self.w.after_cancel(self.job)
            self.job = None
        if self.top is not None:
            self.top.destroy()
            self.top = None


# ---------------------------------------------------------------- legenda
SW, SH = 46, 22                                                    # px, ukuran contoh


def sample_artists(layer):
    """Contoh legenda dengan gaya yang disalin dari gambar di peta, sehingga warna dan bentuknya selalu sama."""
    src, tr, out = layer.artists[0], IdentityTransform(), []
    if isinstance(src, Line2D):
        marker = src.get_marker() not in (None, "None", "", " ")
        x, y = ([SW / 2], [SH / 2]) if marker else ([4, SW - 4], [SH / 2] * 2)
        out.append(Line2D(x, y, transform=tr, color=src.get_color(), lw=src.get_linewidth(), ls=src.get_linestyle(),
                          marker=src.get_marker(), ms=src.get_markersize(), mfc=src.get_markerfacecolor(),
                          mec=src.get_markeredgecolor(), mew=src.get_markeredgewidth(), alpha=src.get_alpha(),
                          solid_capstyle="round"))
        return out

    def style(a):
        return dict(transform=tr, fc=a.get_facecolor(), ec=a.get_edgecolor(), lw=a.get_linewidth(), ls=a.get_linestyle())
    if isinstance(src, Circle):
        return [Circle((SW / 2, SH / 2), 8, **style(src))]
    if len(layer.artists) == 1:
        return [Rectangle((6, 4), SW - 12, SH - 8, **style(src))]
    body, nose = layer.artists[0], layer.artists[-1]                                   # kendaraan: bodi, empat roda, penanda depan
    out.append(Rectangle((10, 5), 26, 12, **style(body)))
    out += [Rectangle((x, y), 7, 3, **style(layer.artists[1])) for x in (12, 27) for y in (4, 15)]
    out.append(Polygon([(35, 11), (28, 15), (28, 7)], **style(nose)))
    return out


def sample_png(layer):
    fig = Figure(figsize=(SW / 100, SH / 100), dpi=100, facecolor="white")
    FigureCanvasAgg(fig)
    for a in sample_artists(layer):
        fig.add_artist(a)
    buf = io.BytesIO()
    fig.savefig(buf, format="png")
    return buf.getvalue()


class LegendPanel:
    """Satu kolom yang bisa digulir; klik satu baris untuk menyembunyikan atau menampilkan elemen itu di peta."""

    def __init__(self, parent, view, fonts):
        self.view, self.fonts, self._rows, self._images = view, fonts, {}, {}      # _images: contoh yang sudah digambar
        self.frame = tk.Frame(parent, bg="white", highlightbackground=EDGE, highlightcolor=EDGE, highlightthickness=1)
        head = tk.Frame(self.frame, bg="white")
        head.pack(fill="x", padx=10, pady=(5, 1))
        tk.Label(head, text="Legenda", bg="white", fg=GREEN_D, font=fonts(10, "bold")).pack(side="left")
        tk.Label(head, text="klik untuk sembunyikan", bg="white", fg=MUTED, font=fonts(8)).pack(side="right")
        box = tk.Frame(self.frame, bg="white")
        box.pack(fill="both", expand=True, padx=(6, 2), pady=(0, 4))
        self.canvas = tk.Canvas(box, bg="white", highlightthickness=0, width=300, height=60)
        self.bar = ttk.Scrollbar(box, orient="vertical", command=self.canvas.yview)
        self.canvas.configure(yscrollcommand=self._scrolled)
        self.canvas.pack(side="left", fill="both", expand=True)
        self.inner = tk.Frame(self.canvas, bg="white")
        self._win = self.canvas.create_window(0, 0, window=self.inner, anchor="nw")
        self.inner.bind("<Configure>", lambda e: self.canvas.configure(scrollregion=(0, 0, e.width, e.height)))
        self.canvas.bind("<Configure>", lambda e: self.canvas.itemconfigure(self._win, width=e.width))
        self._wheel(self.canvas)
        self._made, self._state = {}, {}                             # baris yang pernah dibuat dan keadaan terakhirnya
        self.inner.columnconfigure(0, weight=1)

    def _scrolled(self, lo, hi):
        """Batang gulir hanya tampil bila isinya tidak muat."""
        if float(lo) <= 0.0 and float(hi) >= 1.0:
            self.bar.pack_forget()
        elif not self.bar.winfo_ismapped():
            self.bar.pack(side="right", fill="y")
        self.bar.set(lo, hi)

    def _wheel(self, w):
        w.bind("<MouseWheel>", lambda e: self._scroll(-1 if e.delta > 0 else 1))
        w.bind("<Button-4>", lambda e: self._scroll(-1))
        w.bind("<Button-5>", lambda e: self._scroll(1))

    def _scroll(self, n):
        if self.canvas.yview() != (0.0, 1.0):
            self.canvas.yview_scroll(2 * n, "units")

    def keys(self):
        return list(self._rows)

    def click(self, key):
        self.view.toggle(key)
        self.refresh()

    def refresh(self):
        """Baris dibuat sekali, lalu hanya ditampilkan, disembunyikan, atau diganti gayanya: membuat ulang semuanya
        menahan animasi puluhan milidetik."""
        items = {k: (v, v.shown, v.artists[0].get_alpha()) for k, v in self.view.present()}
        for k in [k for k in self._rows if k not in items]:
            self._made[k][0].grid_remove()
            del self._rows[k]
        for k, (lay, *state) in items.items():
            if k not in self._made:
                self._made[k] = self._row(k, lay)
            row, img, txt = self._made[k]
            if k not in self._rows:
                row.grid()
            if self._state.get(k) != state:
                self._state[k] = state
                style = (k, state[1])
                if style not in self._images:
                    self._images[style] = tk.PhotoImage(master=self.canvas, data=sample_png(lay))
                img.configure(image=self._images[style])
                txt.configure(text=lay.label + ("" if lay.shown else " (disembunyikan)"), fg=INK if lay.shown else MUTED)
        self._rows = {k: self._made[k][0] for k in items}

    def _row(self, k, lay):
        row = tk.Frame(self.inner, bg="white", cursor="arrow" if lay.locked else "hand2")
        row.grid(row=list(self.view.layers).index(k), sticky="ew")
        a = tk.Label(row, bg="white", bd=0)
        a.pack(side="left")
        b = tk.Label(row, bg="white", bd=0, font=self.fonts(9))
        b.pack(side="left", padx=(6, 0))
        for w in (row, a, b):
            self._wheel(w)
            if not lay.locked:
                w.bind("<Button-1>", lambda e: self.click(k))
        Tip(b, lay.note + "Selalu ditampilkan." if lay.locked else lay.note + "Klik untuk menyembunyikan atau menampilkan di peta.", self.fonts)
        return row, a, b


# ---------------------------------------------------------------- metrik
class MetricsPanel:
    def __init__(self, parent, fonts):
        self.frame = tk.Frame(parent, bg="white", highlightbackground=EDGE, highlightcolor=EDGE, highlightthickness=1)
        self.frame.columnconfigure(1, weight=1)
        self.vars, r = {}, 0
        for group, rows in T.METRICS:
            tk.Label(self.frame, text=group, bg="white", fg=GREEN_D, font=fonts(10, "bold"), pady=0).grid(
                row=r, column=0, columnspan=2, sticky="w", padx=10, pady=(5 if r else 4, 0))
            r += 1
            for key, name, tip in rows:
                a = tk.Label(self.frame, text=fonts.text(name), bg="white", fg=INK_2, font=fonts(9), pady=0, bd=0)
                a.grid(row=r, column=0, sticky="w", padx=(10, 8), pady=1)
                v = self.vars[key] = tk.StringVar(master=parent, value="–")
                b = tk.Label(self.frame, textvariable=v, bg="white", fg=INK, font=fonts(9, "bold"), pady=0, bd=0, anchor="w",
                             justify="left", wraplength=228)
                b.grid(row=r, column=1, sticky="w", padx=(0, 8), pady=1)
                for w in (a, b):
                    Tip(w, tip, fonts)
                r += 1
        tk.Frame(self.frame, bg="white", height=4).grid(row=r, column=0)
        self.fonts = fonts

    def set(self, key, value):
        self.vars[key].set(self.fonts.text(value))

    def clear(self):
        for v in self.vars.values():
            v.set("–")

    def values(self):
        return {k: v.get() for k, v in self.vars.items()}


# ---------------------------------------------------------------- grafik biaya
class CostChart:
    """Biaya jalur terbaik tiap iterasi PSO. Keterangan garis ada di atas sumbu, tidak menutupi kurva."""

    W, H = 430, 176

    def __init__(self, parent):
        self.frame = tk.Frame(parent, bg="white", highlightbackground=EDGE, highlightcolor=EDGE, highlightthickness=1)
        self.fig = Figure(figsize=(self.W / 100, self.H / 100), dpi=100, facecolor="white")
        l, b, r, t = 62, 40, 14, 42
        self.ax = self.fig.add_axes((l / self.W, b / self.H, (self.W - l - r) / self.W, (self.H - b - t) / self.H))
        self.canvas = FigureCanvasTkAgg(self.fig, self.frame)
        self.canvas.get_tk_widget().pack(fill="x")
        self.note = self.fig.text(0.5, 0.45, "", ha="center", va="center", fontsize=9, color=MUTED)
        self.clear()

    def clear(self):
        ax = self.ax
        ax.clear()
        self.title = self.fig.suptitle("Penurunan biaya jalur saat optimasi", fontsize=9.5, color=GREEN_D, x=0.5, y=0.99)
        ax.set_xlabel("Iterasi PSO", fontsize=8, labelpad=2)
        ax.set_ylabel("Biaya", fontsize=8, labelpad=3)
        ax.tick_params(labelsize=7.5)
        ax.yaxis.set_major_formatter(COMMA)
        ax.grid(alpha=0.3)
        self.best, = ax.plot([], [], c="#2e8b57", lw=1.8)
        self.bad, = ax.plot([], [], "x", c="#c0392b", ms=4)
        self.h_ps = ax.axhline(np.nan, c="#f08a24", ls=":", lw=1.4)
        self.hist, self.j0, self.jps = [], None, None
        self._empty("Grafik muncul saat PSO bekerja")

    def _empty(self, why):
        """Tanpa data PSO, sumbu kosong hanya membingungkan; tulis alasannya."""
        self.note.set_text(why)
        self.ax.set_axis_off()
        for g in list(self.fig.legends):
            g.remove()
        self.canvas.draw_idle()

    def add(self, J, feasible):
        self.hist.append((len(self.hist) + 1, J, feasible))
        h = np.array(self.hist, float)
        good = h[:, 2] > 0
        self.best.set_data(h[:, 0], np.where(good, h[:, 1], np.nan))
        top = np.nanmax(h[good, 1]) if good.any() else 1.0
        self.bad.set_data(h[~good, 0], np.full((~good).sum(), top))
        self._limits()

    def finish(self, j0, jps, why="PSO tidak dijalankan untuk rute ini"):
        if not self.hist:
            self._empty(why)
            return
        self.j0, self.jps = j0, jps
        if jps is not None:
            self.h_ps.set_ydata([jps, jps])
        self._limits()

    def _limits(self):
        self.note.set_text("")
        self.ax.set_axis_on()
        vals = [j for _, j, ok in self.hist if ok] + ([self.jps] if self.jps is not None else [])
        if vals:
            lo, hi = min(vals), max(vals)
            pad = max(0.02 * hi, 0.1 * (hi - lo), 1e-3)
            self.ax.set_ylim(lo - pad, hi + pad)
        self.ax.set_xlim(0, len(self.hist) + 1)
        self._legend()
        self.canvas.draw_idle()

    def _legend(self):
        """Biaya rute awal jauh di atas rentang grafik, jadi ditulis sebagai teks."""
        for g in list(self.fig.legends):
            g.remove()
        items = [(self.best, "terbaik")]
        if self.jps is not None:
            items.append((self.h_ps, f"sebelum optimasi {T.num(self.jps, 4)}"))
        if len(self.bad.get_xdata()):
            items.append((self.bad, "belum layak"))
        if self.j0 is not None:
            items.append((Line2D([], [], ls="none"), f"rute awal {T.num(self.j0, 4)} (di luar grafik)"))
        self.fig.legend([a for a, _ in items], [b for _, b in items], loc="upper center", bbox_to_anchor=(0.5, 0.895),
                        ncol=len(items), fontsize=7.2, frameon=False, handlelength=1.6, columnspacing=0.9, handletextpad=0.4,
                        borderaxespad=0.0)


# ---------------------------------------------------------------- status
class StatusBar:
    """Keadaan, laju, jarak, waktu simulasi, dan bilah progres di kepala jendela."""

    FIELDS = (("speed", "Kecepatan", 268), ("dist", "Jarak ditempuh", 112), ("time", "Waktu simulasi", 98))

    def __init__(self, parent, fonts):
        self.frame = tk.Frame(parent, bg=GREEN)
        top = tk.Frame(self.frame, bg=GREEN)
        top.pack(fill="x")
        self.vars = {}
        for key, name, width in self.FIELDS:
            f = tk.Frame(top, bg=GREEN, width=width, height=36)
            f.pack_propagate(False)
            f.pack(side="left", padx=(0, 10))
            tk.Label(f, text=name, bg=GREEN, fg="#bcd9cb", font=fonts(8), pady=0, bd=0).pack(anchor="w")
            v = self.vars[key] = tk.StringVar(master=parent, value="–")
            tk.Label(f, textvariable=v, bg=GREEN, fg="white", font=fonts(10, "bold"), pady=0, bd=0).pack(anchor="w")
        box = tk.Frame(top, bg=GREEN, width=176, height=36)
        box.pack_propagate(False)
        box.pack(side="left")
        self.badge = tk.Label(box, text="Menyiapkan", bg=STATES["Menyiapkan"], fg="white", font=fonts(10, "bold"), pady=4)
        self.badge.pack(fill="x", pady=(4, 0))
        self.bar = tk.Canvas(self.frame, height=6, bg="#174634", highlightthickness=0)
        self.bar.pack(fill="x", pady=(5, 0))
        self._fill = self.bar.create_rectangle(0, 0, 0, 6, fill="#8fd3b0", width=0)

    def set(self, state, speed="–", dist="–", time="–", progress=0.0):
        if self.badge.cget("text") != state:
            self.badge.config(text=state, bg=STATES[state])
        for k, v in (("speed", speed), ("dist", dist), ("time", time)):
            if self.vars[k].get() != v:
                self.vars[k].set(v)
        self.bar.coords(self._fill, 0, 0, self.bar.winfo_width() * min(max(progress, 0.0), 1.0), 6)
