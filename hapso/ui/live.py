"""Antarmuka simulasi perencana Hybrid A*-PSO (Tk + matplotlib).

Pembagian kerja: planner_process.py menghitung di proses lain, hapso/sim/playback.py menggerakkan kendaraan,
map_view.py menggambar peta, panels.py berisi legenda, metrik, grafik, dan status. Berkas ini menyusun jendela
dan mengatur alurnya: rencanakan, putar, rintangan baru (R1-R7), HOLD, lalu rute baru dari posisi berhenti (R8).
"""
from __future__ import annotations

import csv
import math
import time
import tkinter as tk
import tkinter.font as tkfont
import traceback
from pathlib import Path
from tkinter import ttk

import numpy as np

from hapso.env.campus import load_campus
from hapso.params import load_params, planner_name, weight_set
from hapso.replan.local import OK
from hapso.sim.playback import ARRIVED, HELD, TURN, Playback, SimClock, load_playback_params
from hapso.ui import texts as T
from hapso.ui.map_view import MapView
from hapso.ui.panels import (EDGE, GREEN, GREEN_D, GREEN_L, INK_2, MUTED, SOFT, CostChart, Fonts, LegendPanel, MetricsPanel,
                             StatusBar, Tip)
from hapso.ui.planner_process import PlannerProcess

SIDE_W = 430
CANCEL_AFTER = 1.0                                                   # s; klik ganda pada Rencanakan tidak langsung membatalkan
PAIRS = Path(__file__).resolve().parents[2] / "configs" / "pasangan_acak.csv"


def random_pairs(path=PAIRS):
    """Pasangan untuk tombol Acak: hanya yang terbukti menghasilkan jalur (scripts/ukur_pasangan_acak.py)."""
    with open(path, encoding="utf-8", newline="") as f:
        return [(int(r["awal"]), int(r["tujuan"])) for r in csv.DictReader(f) if r["status"] == "OK"]


class LiveApp:
    def __init__(self, root, start=45, goal=23, method="P", seed=1):
        self.root = root
        self.P, self.prm = load_params(), load_playback_params()
        self.full, self.cps, _ = load_campus()
        self.places = [f"{c.id} – {c.name}" for c in self.cps]
        self.proc = PlannerProcess()
        self.clock = SimClock(self.P, self.prm)
        self.pb = self.path0 = None
        self.planned = None                                          # masukan yang dipakai rencana sekarang
        self.playing = self.planning = self.failed = self.closed = self.dead = False
        self._stuck = self._standing = False                         # HOLD tanpa rute baru; replan sebelum berangkat
        self._result = self._check = None
        self.last_t_rep = self.applied_at = self.on_frame = None
        self.rng, self.pairs, self._plan_t0 = np.random.default_rng(seed), random_pairs(), 0.0
        self._message, self._message_until = "", 0.0
        self.is_full = False
        self._build(start, goal, method, seed)
        self._last = time.perf_counter()
        self._last_ui = 0.0
        self._jobs = root.after(10, self._tick)
        root.protocol("WM_DELETE_WINDOW", self.close)

    # ------------------------------------------------------------------ tata letak
    def _build(self, start, goal, method, seed):
        r = self.root
        r.title("Simulasi perencana jalur kendaraan 4WID-4WIS")
        r.configure(bg="white")
        sw, sh = r.winfo_screenwidth(), r.winfo_screenheight()
        r.geometry(f"{min(1400, sw)}x{min(880, sh - 40 if sh < 900 else 880)}+0+0")
        self.f = f = Fonts(r)
        self._style(f)
        self._header(f)
        self._controls(f, start, goal, method, seed)
        line = tk.Frame(r, bg="white")
        line.pack(side="bottom", fill="x", padx=12, pady=(3, 0))
        self.hint = tk.Label(line, text="", bg="white", fg=GREEN_D, font=f(9, "bold"))
        self.hint.pack(side="left")
        tk.Label(line, text=T.DISCLAIMER, bg="white", fg=MUTED, font=f(8, "italic")).pack(side="right")
        self.body = body = tk.Frame(r, bg="white")
        body.pack(side="top", fill="both", expand=True, padx=10, pady=(8, 0))
        self.side = side = tk.Frame(body, bg="white", width=SIDE_W)
        side.pack_propagate(False)
        side.pack(side="right", fill="y", padx=(8, 0))
        mapf = tk.Frame(body, bg="white", highlightbackground=EDGE, highlightcolor=EDGE, highlightthickness=1)
        mapf.pack(side="left", fill="both", expand=True)
        self.view = MapView(mapf, self.P, self.full, self.prm, self.add_obstacle, self._layers_changed)
        self.view.widget.pack(fill="both", expand=True)
        self.pages = tk.Frame(side, bg="white")                     # pemilih metrik/grafik, hanya di layar pendek
        self.v_page, self.compact = tk.StringVar(r, "metrik"), (False, True)
        for key, name in (("metrik", "Metrik"), ("grafik", "Grafik biaya"), ("legenda", "Legenda")):
            b = tk.Radiobutton(self.pages, text=name, value=key, variable=self.v_page, indicatoron=False, bd=0, bg=GREEN_L, fg=GREEN_D,
                               selectcolor="#8fd3b0", activebackground="#c3dfd2", font=f(9), padx=10, pady=2, takefocus=0,
                               highlightthickness=0, command=self._side_layout)
            b.pack(side="left", padx=(0, 3))
            Tip(b, f"Tampilkan {name.lower()}. Layar ini tidak cukup tinggi untuk semuanya sekaligus.", f)
        self.chart = CostChart(side)
        self.metrics = MetricsPanel(side, f)
        self.legend = LegendPanel(side, self.view, f)
        self._side_layout()
        side.bind("<Configure>", self._fit_side)
        self.full_side = tk.Frame(body, bg="white", width=300)      # mode Penuh: hanya legenda, bisa ditutup
        self.full_side.pack_propagate(False)
        self.full_legend = LegendPanel(self.full_side, self.view, f)
        self.full_legend.frame.pack(fill="both", expand=True)
        self.legend_open, self._layers_dirty = True, True
        for key, fn in (("<space>", self.toggle_play), ("<Key-r>", self.restart), ("<Key-R>", self.restart),
                        ("<Key-f>", self.toggle_follow), ("<Key-F>", self.toggle_follow)):
            r.bind(key, lambda e, fn=fn: self._shortcut(e, fn))
        r.bind("<Escape>", lambda e: self.set_full(False))
        r.update_idletasks()
        self._sim_w = self.rows[1].winfo_reqwidth()
        self.ctl.bind("<Configure>", self._fit_controls)
        r.minsize(min(self.ctl.winfo_reqwidth() + 20, sw), min(640, sh - 80))
        self.view.fit()

    def _style(self, f):
        s = ttk.Style(self.root)
        s.theme_use("clam")
        for name, bg, fg, hot in (("Main.TButton", GREEN, "white", GREEN_D), ("Soft.TButton", GREEN_L, GREEN_D, "#c3dfd2"),
                                  ("On.TButton", "#2e8b57", "white", GREEN)):
            s.configure(name, background=bg, foreground=fg, padding=(9, 4), borderwidth=0, width=-1,
                        font=f(9, *(["bold"] if name[0] == "M" else [])))
            s.map(name, background=[("disabled", "#b9ccc3"), ("active", hot)], foreground=[("disabled", "white")])
        s.configure("Horizontal.TScale", background=SOFT)
        s.configure("TCombobox", padding=3)
        self.root.option_add("*TCombobox*Listbox.font", f(9))

    def _header(self, f):
        head = tk.Frame(self.root, bg=GREEN)
        head.pack(side="top", fill="x")
        left = tk.Frame(head, bg=GREEN)
        left.pack(side="left", padx=16, pady=8)
        tk.Label(left, text="Perencana Jalur Hybrid A* + PSO", bg=GREEN, fg="white", font=f(15, "bold"), bd=0).pack(anchor="w")
        self.sub = tk.Label(left, text=f"Kampus Indralaya • konfigurasi {planner_name()}", bg=GREEN, fg="#cfe6da", font=f(9), bd=0)
        self.sub.pack(anchor="w")
        self.status = StatusBar(head, f)
        self.status.frame.pack(side="right", padx=16, pady=8)

    def _group(self, parent, title, f, owner=None):
        box = tk.Frame(owner or parent, bg=SOFT)
        box.pack(in_=parent, side="left", padx=(0, 18), anchor="n")
        tk.Label(box, text=title, bg=SOFT, fg=GREEN_D, font=f(8, "bold"), pady=0, bd=0).grid(row=0, column=0, sticky="w", pady=(0, 1))
        box.rowconfigure(1, minsize=28)                              # isi tiap kelompok sejajar
        row = tk.Frame(box, bg=SOFT)
        row.grid(row=1, column=0, sticky="w")
        return row

    def _label(self, parent, text, f, pad=(0, 4)):
        lab = tk.Label(parent, text=text, bg=SOFT, fg=INK_2, font=f(9), bd=0)
        lab.pack(side="left", padx=pad)
        return lab

    def _combo(self, parent, var, values, f, tip):
        zero = self._zero = getattr(self, "_zero", None) or max(tkfont.Font(self.root, font=f(9)).measure("0"), 1)
        w = max(tkfont.Font(self.root, font=f(9)).measure(v) for v in values)
        c = ttk.Combobox(parent, textvariable=var, values=values, state="readonly", font=f(9), width=math.ceil(w / zero) + 1)
        c.pack(side="left", padx=(0, 8))
        c.bind("<<ComboboxSelected>>", lambda e: (c.selection_clear(), self.root.focus_set()))
        Tip(c, tip, f)
        return c

    def _slider(self, parent, var, lo, hi, step, digits, unit, f, tip, length=110):
        def snap(v):
            var.set(round(round(float(v) / step) * step, 4))
        s = ttk.Scale(parent, from_=lo, to=hi, value=var.get(), length=length, command=snap, takefocus=0)
        s.pack(side="left")
        out = tk.Label(parent, bg=SOFT, fg=GREEN_D, font=f(9, "bold"), width=7, anchor="w", bd=0)
        out.pack(side="left", padx=(5, 6))

        def show(*_):
            out.config(text=T.num(var.get(), digits, unit))
            if abs(float(s.get()) - var.get()) > step:
                s.set(var.get())
        var.trace_add("write", show)
        show()
        Tip(s, tip, f)
        return s

    def _button(self, parent, text, cmd, tip, f, style="Soft.TButton", width=None, pad=(0, 6)):
        b = ttk.Button(parent, text=text, command=cmd, style=style, takefocus=0, **({"width": width} if width else {}))
        b.pack(side="left", padx=pad)
        Tip(b, tip, f)
        return b

    def _controls(self, f, start, goal, method, seed):
        ctl = tk.Frame(self.root, bg=SOFT, highlightbackground=EDGE, highlightcolor=EDGE, highlightthickness=1)
        ctl.pack(side="bottom", fill="x", padx=10, pady=(4, 8))
        rows = []
        for _ in range(3):
            rows.append(tk.Frame(ctl, bg=SOFT))
        rows[0].pack(fill="x", padx=12, pady=(6, 3))
        rows[1].pack(fill="x", padx=12, pady=(3, 7))
        self.rows, self.adv_row = rows, rows[2]

        g = self._group(rows[0], "RUTE", f)
        self.route_box = g.master
        self.v_start, self.v_goal = tk.StringVar(self.root, self.places[start]), tk.StringVar(self.root, self.places[goal])
        self._label(g, "Awal", f)
        self._combo(g, self.v_start, self.places, f, "Lokasi kendaraan berangkat.")
        self._label(g, "Tujuan", f)
        self._combo(g, self.v_goal, self.places, f, "Lokasi yang dituju.")
        self._button(g, "Acak", self.random_pair, f"Pilih satu dari {len(self.pairs)} pasangan lokasi berjarak 20 sampai 80 m yang sudah "
                     "diuji berhasil, lalu rencanakan.", f, pad=0)
        g = self._group(rows[0], "METODE", f)
        self.method_box = g.master
        self.v_method = tk.StringVar(self.root, T.METHODS[method])
        self._combo(g, self.v_method, list(T.METHODS.values()), f, "Metode perencana untuk rute awal.")
        g = self._group(rows[0], "TAMPILAN", f, owner=ctl)
        self.view_box = g.master
        self.follow_btn = self._button(g, "Ikuti", self.toggle_follow, "Perbesar peta dan ikuti kendaraan. Pintasan: F.", f)
        self._button(g, "Pas layar", self.fit, "Tampilkan seluruh rute sebesar mungkin.", f)
        self.full_btn = self._button(g, "Penuh", lambda: self.set_full(not self.is_full),
                                     "Layar penuh: hanya peta, kontrol, dan legenda. Keluar: Esc.", f)
        self._button(g, "Simpan", self.save, "Simpan gambar peta, grafik, dan jalur ke folder out/live.", f, pad=0)
        self.legend_btn = ttk.Button(g, text="Tutup legenda", command=self.toggle_legend, style="Soft.TButton", takefocus=0, width=13)
        Tip(self.legend_btn, "Buka atau tutup legenda di samping peta.", f)

        g = self._group(rows[1], "SIMULASI", f)
        self.main_btn = self._button(g, "Rencanakan", self.main_action,
                                     "Tombol utama: hitung rute, batalkan perhitungan, jalankan, atau jeda. Pintasan putar/jeda: Spasi.", f, "Main.TButton", 13)
        self._button(g, "Ulangi", self.restart, "Mulai lagi dari lokasi awal dengan rencana pertama. Rintangan baru dihapus. "
                     "Pintasan: R.", f, pad=(0, 14))
        self.v_speed = tk.DoubleVar(self.root, self.prm.u_default)
        self._label(g, "Kecepatan", f)
        self._slider(g, self.v_speed, self.prm.u_min, self.P.vehicle.u_max, 0.1, 1, "m/s", f,
                     "Laju kendaraan di animasi (u). Tidak mengubah jalur maupun metrik rencana awal.", 90)
        self.v_speed.trace_add("write", lambda *_: self.set_speed(self.v_speed.get()))
        self._label(g, "Faktor", f, (2, 4))
        self.v_factor = tk.StringVar(self.root)
        self.factor_btns = {}
        for k in self.prm.factors:
            b = tk.Radiobutton(g, text=f"{k:g}×".replace(".", ","), value=str(k), variable=self.v_factor, indicatoron=False, bd=0,
                               command=lambda k=k: self.set_factor(k), bg=GREEN_L, fg=GREEN_D, selectcolor="#8fd3b0",
                               activebackground="#c3dfd2", font=f(9), padx=6, pady=4, takefocus=0, highlightthickness=0)
            b.pack(side="left", padx=(0, 2))
            Tip(b, f"Animasi berjalan {k:g} kali waktu nyata.".replace(".", ",", 1) if k != 1 else "Animasi berjalan sesuai waktu nyata.", f)
            self.factor_btns[k] = b
        self.v_limit = tk.BooleanVar(self.root, True)
        c = tk.Checkbutton(g, text="Batasi sesuai kemampuan kendaraan", variable=self.v_limit, takefocus=0, command=self._set_limit,
                           bg=SOFT, activebackground=SOFT, fg=INK_2, font=f(9), bd=0, highlightthickness=0, padx=2, pady=2)
        c.pack(side="left", padx=(8, 0))
        Tip(c, "Kendaraan melambat bila belokan menuntut bodi berputar lebih dari 0,6 rad/s atau roda lebih dari 45°/s, "
            "dengan aturan yang sama seperti pemeriksaan kelayakan.", f)
        g = self._group(rows[1], "RINTANGAN", f)
        self.v_radius = tk.DoubleVar(self.root, 0.6)
        self._label(g, "Jari-jari", f)
        self._slider(g, self.v_radius, 0.2, 2.0, 0.1, 1, "m", f, "Ukuran rintangan yang ditambahkan dengan klik di peta.", 70)
        self.adv_btn = ttk.Button(rows[1], text="Lanjutan ▸", command=lambda: self.set_advanced(not self.advanced),
                                  style="Soft.TButton", takefocus=0)
        self.adv_btn.pack(side="right", anchor="s")
        self.ctl = ctl
        Tip(self.adv_btn, "Pengaturan untuk pengujian: bobot, angka acak, dan perencanaan ulang.", f)

        g = self._group(self.adv_row, "LANJUTAN", f)
        wname = next((n for n in T.WEIGHTS if weight_set(n) == dict(self.P.pso.weights)), "W1")
        self.v_weights = _KeyVar(self.root, T.WEIGHTS, wname)
        self._label(g, "Bobot biaya", f)
        self._combo(g, self.v_weights.var, list(T.WEIGHTS.values()), f, "Bobot panjang, kelengkungan, kehalusan, dan jarak aman di fungsi biaya.")
        self._label(g, "Angka acak", f)
        self.v_seed = tk.StringVar(self.root, str(seed))
        sp = ttk.Spinbox(g, from_=0, to=9999, textvariable=self.v_seed, width=6, font=f(9))
        sp.pack(side="left", padx=(0, 12))
        Tip(sp, "Simbol: seed. Angka yang sama memberi hasil PSO yang sama.", f)
        self._label(g, "Perencanaan ulang", f)
        self.v_strategy = _KeyVar(self.root, T.STRATEGIES, "RP2")
        self._combo(g, self.v_strategy.var, list(T.STRATEGIES.values()), f, "Cara menanggapi rintangan baru.")
        self._label(g, "Batas waktu hitung", f)
        self.v_budget = tk.DoubleVar(self.root, self.P.replan.t_bud)
        self._slider(g, self.v_budget, 0.2, self.P.replan.t_bud, 0.1, 1, "s", f, "Simbol: t_bud. Paling lama 1,0 s, karena titik awal "
                     "perbaikan di jalur selalu dihitung dengan 1,0 s.", 80)
        self.advanced = False
        self.set_factor(self.prm.factor_default)

    def _fit_controls(self, _e=None):
        """Mode Penuh memakai satu baris kontrol bila jendelanya cukup lebar."""
        if not self.is_full:
            return
        one = self._sim_w + self.view_box.winfo_reqwidth() + 60 <= self.ctl.winfo_width()
        if one and self.rows[0].winfo_manager():
            self.view_box.pack(in_=self.rows[1], side="left", anchor="n")
            self.rows[0].pack_forget()
        elif not one and not self.rows[0].winfo_manager():
            self.rows[0].pack(fill="x", padx=12, pady=(6, 3), before=self.rows[1])
            self.view_box.pack(in_=self.rows[0], side="left", padx=(0, 18), anchor="n")

    def _fit_side(self, e):
        """Di layar pendek metrik dan grafik biaya bergantian, supaya legenda tetap terbaca. Bila sisa tempat di
        bawah metrik tidak cukup, legenda hanya ada di halamannya sendiri."""
        need = self.metrics.frame.winfo_reqheight()
        fit = (e.height < need + self.chart.H + 110, e.height >= need + 98)             # (bergantian, legenda muat di bawah metrik)
        if fit != self.compact:
            self.compact = fit
            self._side_layout()

    def _side_layout(self):
        shown, legend = [self.chart.frame, self.metrics.frame], True
        if self.compact[0]:
            page = self.v_page.get()
            shown = [self.pages] + {"grafik": [self.chart.frame], "metrik": [self.metrics.frame], "legenda": []}[page]
            legend = page != "metrik" or self.compact[1]
        for w in (self.pages, self.chart.frame, self.metrics.frame, self.legend.frame):
            w.pack_forget()
        for k, w in enumerate(shown):
            w.pack(side="top", fill="x", pady=(6 if k else 0, 0))
        if legend:
            self.legend.frame.pack(side="top", fill="both", expand=True, pady=(6, 0))

    def set_page(self, key):
        if key != self.v_page.get():
            self.v_page.set(key)
            self._side_layout()

    # ------------------------------------------------------------------ tampilan
    def set_advanced(self, on):
        self.advanced = bool(on)
        self.adv_btn.config(text="Lanjutan ▾" if on else "Lanjutan ▸")
        if on and not self.is_full:
            self.adv_row.pack(fill="x", padx=12, pady=(0, 7))
        else:
            self.adv_row.pack_forget()

    def set_full(self, on):
        if bool(on) == self.is_full:
            return
        self.is_full = bool(on)
        self.root.attributes("-fullscreen", self.is_full)
        self.full_btn.config(style="On.TButton" if on else "Soft.TButton")
        if on:
            self.side.pack_forget()
            self.legend_btn.pack(side="left", padx=(6, 0))
            for w in (self.route_box, self.method_box, self.adv_btn, self.adv_row):
                w.pack_forget()
            self.root.update_idletasks()
            self._fit_controls()
        else:
            self.rows[0].pack(fill="x", padx=12, pady=(6, 3), before=self.rows[1])
            for w in (self.route_box, self.method_box, self.view_box):
                w.pack(in_=self.rows[0], side="left", padx=(0, 18), anchor="n")
            self.adv_btn.pack(side="right", anchor="s")
            self.set_advanced(self.advanced)
            self.full_side.pack_forget()
            self.legend_btn.pack_forget()
            self.side.pack(side="right", fill="y", padx=(8, 0), before=self.view.widget.master)
        self._layers_dirty = True
        self._show_full_legend()

    def toggle_legend(self):
        self.legend_open = not self.legend_open
        self._show_full_legend()

    def _show_full_legend(self):
        self.legend_btn.config(text="Tutup legenda" if self.legend_open else "Buka legenda")
        if self.is_full and self.legend_open:
            self.full_side.pack(side="right", fill="y", padx=(8, 0), before=self.view.widget.master)
        else:
            self.full_side.pack_forget()

    def toggle_follow(self):
        if self.pb is None and not self.view.follow:
            return
        self.view.set_follow(not self.view.follow)
        self.follow_btn.config(style="On.TButton" if self.view.follow else "Soft.TButton")

    def fit(self):
        if self.view.follow:
            self.toggle_follow()
        self.view.fit()

    def _layers_changed(self):
        self._layers_dirty = True

    def _say(self, text, seconds=5.0):
        self._message, self._message_until = text, time.perf_counter() + seconds

    # ------------------------------------------------------------------ keadaan
    def inputs(self):
        try:
            seed = int(self.v_seed.get())
        except ValueError:
            seed = 0
        method = next(k for k, v in T.METHODS.items() if v == self.v_method.get())
        return dict(start=self.places.index(self.v_start.get()), goal=self.places.index(self.v_goal.get()), method=method,
                    weights=self.v_weights.get(), seed=seed)

    def state(self):
        if self.dead:
            return "Gagal"
        if not self.proc.ready:
            return "Menyiapkan"
        if self.planning:
            return "Menghitung"
        if self.failed:
            return "Gagal"
        if self.pb is None:
            return "Siap"
        if self.pb.holding or self.pb.phase == HELD:
            return "HOLD"
        if self.clock.pending or self._standing:
            return "Merencanakan ulang"
        if self.pb.phase == ARRIVED:
            return "Tiba"
        if self.playing:
            return "Berhenti" if self.pb.phase == TURN else "Berjalan"
        return "Siap" if self.pb.travelled == 0 else "Berhenti"

    def _main_text(self):
        if self.dead:
            return "Berhenti…"
        if self.planning:
            return "Batal" if time.perf_counter() - self._plan_t0 >= CANCEL_AFTER else "Menghitung…"
        if not self.proc.ready:
            return "Menyiapkan…"
        if self.playing:
            return "Jeda"
        return "Rencanakan" if self.pb is None or self.inputs() != self.planned else "Putar"

    def _hint_text(self):
        if time.perf_counter() < self._message_until:
            return self._message
        if self.planning:
            sec = time.perf_counter() - self._plan_t0
            return "Rute sedang dihitung…" if sec < CANCEL_AFTER else f"Rute sedang dihitung, {int(sec)} s. Tekan Batal untuk menghentikan"
        if self.pb is None or (not self.playing and self.inputs() != self.planned):
            return "Pilih lokasi awal dan tujuan, lalu tekan Rencanakan"
        if self._stuck:
            return "Kendaraan tertahan dan tidak ada rute baru. Tekan Ulangi untuk mulai lagi"
        if self.pb.phase == ARRIVED:
            return "Kendaraan sampai di tujuan. Tekan Putar untuk melihat lagi"
        if not self.playing:
            return "Tekan Putar untuk menjalankan kendaraan. " + T.HINT
        return T.HINT + ". Putar roda mouse untuk zoom, seret untuk menggeser"

    def _refresh(self):
        """Teks dan legenda diperbarui 10 kali per detik, terpisah dari animasi."""
        text = self._main_text()
        if self.main_btn.cget("text") != text:
            self.main_btn.config(text=text)
        self.main_btn.state(["disabled" if text.endswith("…") or (text == "Putar" and self._stuck) else "!disabled"])
        hint = self._hint_text()
        if self.hint.cget("text") != hint:
            self.hint.config(text=hint)
        state, pb = self.state(), self.pb
        if pb is None:
            self.status.set(state)
        else:
            why = "memutar roda" if pb.phase == TURN and self.playing else pb.reason() if self.playing else None
            u = pb.u if self.playing else 0.0
            self.status.set(state, T.num(u, 2, "m/s") + (f" ({why})" if why else ""), f"{T.num(pb.travelled, 1)} / {T.num(pb.total, 1, 'm')}",
                            T.num(self.clock.t, 1, "s"), pb.travelled / max(pb.total, 1e-9))
        if self._layers_dirty:
            self._layers_dirty = False
            (self.full_legend if self.is_full else self.legend).refresh()

    # ------------------------------------------------------------------ aksi
    def _shortcut(self, e, fn):
        if e.widget.winfo_class() not in ("TEntry", "Entry", "TSpinbox"):
            fn()

    def main_action(self):
        text = self._main_text()
        if text == "Rencanakan":
            self.plan()
        elif text == "Batal":
            self.cancel()
        elif text in ("Putar", "Jeda"):
            self.toggle_play()

    def toggle_play(self):
        if self.pb is None or self.planning or self._stuck:
            return
        if self.pb.phase == ARRIVED:
            self.restart()
            return
        self.playing = not self.playing

    def set_speed(self, u):
        if abs(self.v_speed.get() - u) > 1e-9:
            self.v_speed.set(u)
        if self.pb is not None:
            self.pb.u_set = float(u)

    def set_factor(self, k):
        self.clock.factor = float(k)
        self.v_factor.set(str(float(k)))

    def _set_limit(self):
        if self.pb is not None:
            self.pb.limit = bool(self.v_limit.get())

    def plan(self):
        if not self.proc.ready or self.planning:
            return
        self.planned = self.inputs()
        self.pb = self.path0 = None
        self.playing, self.planning, self.failed = False, True, False
        self._plan_t0, self._message_until = time.perf_counter(), 0.0           # pesan lama tidak menutupi petunjuk Batal
        self._clear_run()
        self.set_page("grafik")                                      # layar pendek: lihat PSO bekerja, lalu metriknya
        A, B = self.cps[self.planned["start"]], self.cps[self.planned["goal"]]
        self.sub.config(text=self.f.text(f"Kampus Indralaya • konfigurasi {planner_name()} • {A.name} → {B.name}"))
        self.proc.send("plan", **self.planned)

    def cancel(self):
        """Batal: hentikan perencanaan awal yang terlalu lama. Perencana siap lagi sekitar satu detik kemudian."""
        if not self.planning:
            return
        self.proc.restart()
        self.planning = False
        self._clear_run()
        self.set_page("metrik")
        self._say("Perhitungan dibatalkan. Pilih lokasi lain, lalu tekan Rencanakan", 15.0)

    def _clear_run(self):
        self._reset_run()
        self.view.clear()
        self.chart.clear()
        self.metrics.clear()

    def _reset_run(self):
        self.clock.finish()
        self.clock.t = 0.0
        self._result = self._check = None
        self._stuck = self._standing = False

    def restart(self):
        """Ulangi: kembali ke awal dengan rencana pertama, tanpa rintangan baru dan tanpa menghitung ulang."""
        if self.path0 is None or self.planning:
            return
        if not self.dead:
            self.proc.send("reset")
        self._reset_run()
        self.view.clear_obstacles()
        self.view.set_segment([], [])
        self._load_route()
        self.playing = True

    def _load_route(self):
        p = self.path0
        self.pb = Playback(self.P, p, self.prm, u_set=self.v_speed.get(), limit=bool(self.v_limit.get()))
        self.view.set_vehicle(self.pb)
        self._path_metrics(p)
        self.metrics.set("periksa", T.check_text(self._first_check))
        self.metrics.set("jarak", T.clearance(self._first_check))
        self.metrics.set("replan", "–")
        self.metrics.set("t_ulang", "–")

    def random_pair(self):
        if self.planning:
            return
        a, b = self.pairs[int(self.rng.integers(len(self.pairs)))]
        self.v_start.set(self.places[a])
        self.v_goal.set(self.places[b])
        self.plan()

    def save(self):
        out = Path("out/live")
        out.mkdir(parents=True, exist_ok=True)
        q = self.planned or self.inputs()
        changed = self.pb is not None and self.pb.path is not self.path0
        name = f"{q['start']}_{q['goal']}_{q['method']}_{q['weights']}_s{q['seed']}" + ("_ulang" if changed else "")
        self.view.save(out / f"{name}_peta.png")
        self.chart.fig.savefig(out / f"{name}_biaya.png", dpi=150)
        if self.pb is not None:
            self.pb.path.to_csv(out / f"{name}.csv")
            self.pb.path.to_json(out / f"{name}.json")
        self._say(f"Tersimpan di {out.resolve()}", 8.0)

    # ------------------------------------------------------------------ rintangan dan perencanaan ulang
    def add_obstacle(self, x, y):
        """Klik peta: rintangan baru O_new. Perhitungan berjalan di proses lain, kendaraan tetap maju di jalur lama."""
        pb = self.pb
        if self.dead:
            return
        if pb is None or self.planning:
            self._say("Rencanakan rute dulu, baru tambahkan rintangan")
            return
        if self.clock.pending or self.proc.busy or self._standing:
            self._say("Tunggu perencanaan ulang selesai")
            return
        if pb.phase in (ARRIVED, HELD) or pb.holding:
            self._say("Kendaraan sudah berhenti. Tekan Ulangi untuk mulai lagi")
            return
        r = float(self.v_radius.get())
        cx, cy, _ = pb.pose()
        if math.hypot(x - cx, y - cy) < r + abs(self.P.body_rear_x) + 0.3:
            self._say("Terlalu dekat dengan kendaraan. Klik lebih jauh")
            return
        self.view.add_obstacle(x, y, r)
        self._standing = pb.travelled == 0 and pb.u == 0 and not self.playing
        vehicle = self._snapshot()
        if not self._standing:
            self.playing = True                                      # rintangan muncul saat kendaraan berjalan
            self.clock.begin(time.perf_counter())
        self.metrics.set("replan", "Menghitung…")
        self.proc.send("obstacle", obstacles=[(x, y, r)], vehicle=vehicle, strategy=self.v_strategy.get(),
                       budget=float(self.v_budget.get()), seed=self.planned["seed"])

    def _snapshot(self):
        """Keadaan kendaraan untuk perencana, yang memajukannya sendiri selama perhitungan."""
        import copy
        pb = copy.copy(self.pb)
        pb._delta = pb._delta.copy()
        if self._standing:
            pb.u_set = 0.0
        return pb

    def _apply_result(self):
        ev, pb = self._result, self.pb
        self._result = None
        self.applied_at = self.clock.t
        self.clock.finish()
        self._standing = False
        took = T.num(ev["t_rep"], 3, "s")
        if ev["type"] == "replan":
            self.last_t_rep = ev["t_rep"]
            self.metrics.set("t_ulang", took)
        else:                                                        # waktu R8 bukan bagian dari t_rep
            self.metrics.set("t_ulang", f"{T.num(self.last_t_rep, 3, 's')} (rute baru {took})")
        text = T.replan_text(ev["action"])
        self.metrics.set("replan", text)
        if ev["status"] == OK:
            if ev["path"] is not None:
                pb.set_path(ev["path"], offset=ev["offset"] if ev["type"] == "replan" else pb.s)
                self.view.dim_p0()
                self.view.set_segment(*(ev.get("segment") or ([], [])))
                self._path_metrics(ev["path"])
            self._say(text)
        elif ev["type"] == "replan":
            pb.hold()
            self._say(text, 8.0)
        else:
            self._stuck, self.playing, self._message_until = True, False, 0.0
        if self._check:
            self._show_check(self._check)

    def _recover(self):
        """R8: setelah berhenti, cari rute dari posisi berhenti ke tujuan pada peta terbaru."""
        if self.pb.travelled == 0:
            self._standing = True                                    # belum berangkat: hasilnya langsung dipakai
        else:
            self.clock.begin(time.perf_counter())
        self._say("Kendaraan berhenti. Mencari rute baru dari posisi ini…", 60.0)
        self.proc.send("recover", pose=self.pb.pose(), method=self.planned["method"])

    def _path_metrics(self, path):
        st = np.flatnonzero(path.stop)
        self.view.set_stops(path.x[st], path.y[st])
        first = self.path0.length
        same = path is self.path0
        self.metrics.set("panjang", T.num(first if same else self.pb.total, 2, "m") + ("" if same else f" (semula {T.num(first, 2, 'm')})"))
        self.metrics.set("lengkung", T.curvature(float(np.abs(path.kappa).max())))
        self.metrics.set("henti", str(len(st)))

    def _show_check(self, check):
        self.metrics.set("periksa", T.check_text(check))
        self.metrics.set("jarak", T.clearance(check))

    # ------------------------------------------------------------------ kejadian dari proses perencana
    def _handle(self, ev):
        t = ev["type"]
        if t == "map":
            self.view.set_route(ev["start"], ev["goal"])
            self.view.fit(25.0)
        elif t == "progress":
            if len(ev["explored"]):
                self.view.add_search(ev["explored"])
        elif t == "p0":
            self.view.set_p0(ev["path"].x, ev["path"].y)
            if not self.view.follow:
                self.view.fit()
        elif t == "pso_start":
            self.view.set_g(*ev["xy"])
        elif t == "pso":
            self.view.set_g(*ev["xy"])
            self.view.set_nodes(*ev["nodes"])
            self.chart.add(ev["J"] if ev["feasible"] else np.nan, ev["feasible"])
        elif t == "done":
            self._planned(ev)
        elif t in ("replan", "recover"):
            self._result, self._check = ev, None
            if self._standing:
                self._apply_result()
            else:
                self.clock.result(ev["t_rep"])
        elif t == "check":
            self._check = ev["check"]
            if self._result is None:                                 # jalurnya sudah dipakai
                self._show_check(ev["check"])
        elif t in ("error", "fatal"):
            self.failed, self.planning, self.playing = self.pb is None, False, self.playing and self.pb is not None
            if self.pb is not None and (self.clock.pending or self._standing):
                self._stuck = True                                   # tidak ada jalur tervalidasi: berhenti, jangan teruskan
                self.pb.hold()
                self.metrics.set("replan", "Berhenti: perhitungan gagal")
            self.clock.finish()
            self._standing = False
            self.dead = self.dead or t == "fatal"
            self._say(ev["text"], math.inf if self.dead else 15.0)
        elif t == "idle":
            self.planning = False

    def _planned(self, ev):
        J = ev["J"]
        self.metrics.set("t_cari", f"{T.num(ev['t_search'], 3, 's')} ({ev['expansions']} titik)")
        self.metrics.set("t_opt", T.num(ev["t_pso"], 3, "s") if self.chart.hist else "Tidak dipakai")
        self.metrics.set("t_total", T.num(ev["t_total"], 3, "s"))
        if "G" in J:
            self.metrics.set("biaya", T.cost(J["P0"], J["G"]))
            self.metrics.set("deviasi", T.num(ev["deviation"], 3, "m"))
        elif "P0" in J:
            self.metrics.set("biaya", T.num(J["P0"], 4))
        self.chart.finish(J.get("P0"), J.get("P_s"), *(["Metode ini tidak memakai optimasi PSO"] if self.planned["method"] == "B0" else []))
        self.set_page("metrik")
        self.view.set_g([], [])
        self.view.set_nodes([], [])
        if ev["status"] != OK:
            self.failed = True
            self.metrics.set("jalur", "Tidak ada yang layak")
            self._say("Tidak ada jalur yang lolos pemeriksaan untuk rute ini", 15.0)
            return
        self.metrics.set("jalur", T.candidate(ev["chosen"], ev["failsafe"]))
        self.path0, self._first_check = ev["path"], ev["check"]
        self._load_route()
        if self.view.follow:
            self.view.set_follow(True)                               # kembali ke skala ikuti setelah seluruh rute ditampilkan
        if getattr(self, "autoplay", False):
            self.playing = True

    # ------------------------------------------------------------------ putaran utama
    def _advance(self, dt, now):
        pb, clock = self.pb, self.clock
        want = min(dt, self.prm.dt_max)
        got = clock.grant(want, now)
        pb.advance(got)
        if clock.due():
            self._apply_result()
            if self.playing:                                         # sisa interval frame ini di jalur baru
                pb.advance(clock.grant(max(want - got / clock.factor, 0.0), now))
        if pb.phase == HELD and self._stuck or pb.phase == ARRIVED and not clock.pending:
            self.playing = False

    def _tick(self):
        """Satu frame. Galat dilaporkan dan animasi dijeda, tetapi antarmuka tetap hidup."""
        if self.closed:
            return
        now = time.perf_counter()
        busy = False
        try:
            busy = self._frame(now)
        except Exception as exc:
            self._broken(exc)
        spent = (time.perf_counter() - now) * 1e3
        self._jobs = self.root.after(max(1, int((self.prm.frame_ms if busy else 40) - spent)), self._tick)

    def _broken(self, exc):
        traceback.print_exc()
        self.playing = False
        self._say(f"Galat: {exc}. Tekan Ulangi atau Rencanakan", 30.0)

    def _frame(self, now):
        dt, self._last = now - self._last, now
        for ev in self.proc.poll():
            try:
                self._handle(ev)
            except Exception as exc:                                 # kejadian sesudahnya (mis. "idle") tetap harus diproses
                self._broken(exc)
        moving = self.playing and self.pb is not None
        if moving:
            self._advance(dt, now)
        if self.pb is not None and self.pb.phase == HELD and not (self.clock.pending or self._standing or self._stuck or self.proc.busy):
            self._recover()
        if moving or self.view.due:
            self.view.tick()
            if self.on_frame:
                self.on_frame(now)
        if now - self._last_ui >= 0.1:
            self._last_ui = now
            self._refresh()
        return moving or self.view.due

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.root.after_cancel(self._jobs)
        self.proc.close()
        self.root.destroy()


class _KeyVar:
    """Pilihan yang tampil sebagai kalimat tetapi dibaca sebagai kode (mis. "RP2")."""

    def __init__(self, root, names, key):
        self.names, self.var = names, tk.StringVar(root, names[key])

    def get(self):
        return next(k for k, v in self.names.items() if v == self.var.get())

    def set(self, key):
        self.var.set(self.names[key])


def main(argv=None):
    import argparse
    import os
    ap = argparse.ArgumentParser(description="Antarmuka simulasi perencana Hybrid A*-PSO")
    ap.add_argument("--start", type=int, default=45)
    ap.add_argument("--goal", type=int, default=23)
    ap.add_argument("--method", choices=list(T.METHODS), default="P")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--auto", action="store_true", help="langsung rencanakan dan jalankan saat dibuka")
    ap.add_argument("--config", default=None, help="final (default, metode yang dievaluasi), tuned (default lama), atau rev14 (angka naskah)")
    ap.add_argument("--snapshot", default=None, help="jalankan contoh tanpa interaksi dan simpan tiga tangkapan layar ke berkas PNG ini")
    a = ap.parse_args(argv)
    if a.config:
        os.environ["HAPSO_PLANNER"] = a.config
    root = tk.Tk()
    app = LiveApp(root, a.start, a.goal, a.method, a.seed)
    if a.snapshot:
        root.after(200, _snapshot, root, app, a.snapshot)
    if a.auto or a.snapshot:
        app.autoplay = True

        def begin():
            if app.proc.ready:
                app.plan()
            else:
                root.after(100, begin)
        root.after(100, begin)
    root.mainloop()


def _snapshot(root, app, path, phase=0):
    """Contoh tanpa interaksi: rute 45-23 berjalan, rintangan baru 14 m di depan, lalu sampai tujuan."""
    from PIL import ImageGrab

    def grab(name):
        app._refresh()                                               # status ikut keadaan terakhir
        root.update()
        x, y = root.winfo_rootx(), root.winfo_rooty()
        file = path.replace(".png", f"_{name}.png")
        ImageGrab.grab(bbox=(x, y, x + root.winfo_width(), y + root.winfo_height())).save(file)
        print("tangkapan:", file, flush=True)

    pb = app.pb
    if phase == 0 and pb is not None and pb.s > 4.0:
        grab("1_rencana")
        k = int(np.searchsorted(pb.path.s, pb.s + 14.0))
        app.v_radius.set(0.5)
        app.add_obstacle(pb.path.x[k] - 0.5 * math.sin(pb.path.theta[k]), pb.path.y[k] + 0.5 * math.cos(pb.path.theta[k]))
        phase = 1
    elif phase == 1 and not app.clock.pending and not app.proc.busy and app.clock.t > app.applied_at + 1.0:
        grab("2_replan")
        app.set_factor(max(app.prm.factors))
        phase = 2
    elif phase == 2 and (pb.phase == ARRIVED or app._stuck):
        grab("3_akhir")
        app.close()
        return
    root.after(200, _snapshot, root, app, path, phase)


if __name__ == "__main__":
    main()
