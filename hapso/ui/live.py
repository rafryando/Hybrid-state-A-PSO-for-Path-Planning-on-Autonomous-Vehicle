"""Antarmuka live perencana Hybrid A*-PSO (Tk + matplotlib).

Perhitungan berjalan di thread pekerja dan mengirim event lewat antrean; thread utama hanya
menggambar. Yang tampil langsung: ekspansi Hybrid A*, P0, kurva G terbaik tiap iterasi PSO,
konvergensi J, lalu kendaraan (footprint bodi + roda + 3 lingkaran) berjalan di jalur terkirim.
Klik peta = rintangan baru O_new -> R1-R6 (status OK/HOLD) -> R8 setelah berhenti.
"""
from __future__ import annotations

import math
import queue
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import ttk

import matplotlib

matplotlib.use("TkAgg")
import numpy as np  # noqa: E402
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg  # noqa: E402
from matplotlib.colors import ListedColormap  # noqa: E402
from matplotlib.figure import Figure  # noqa: E402
from matplotlib.patches import Circle, Polygon  # noqa: E402

from hapso.env.campus import load_campus, plan_region  # noqa: E402
from hapso.params import load_params, planner_name, weight_set  # noqa: E402
from hapso.planner import plan_iter  # noqa: E402
from hapso.replan.local import OK, LocalReplanner  # noqa: E402
from hapso.replan.sim import VehicleSim  # noqa: E402
from hapso.path.validator import validate  # noqa: E402
from hapso.vehicle.footprint import circle_centers, footprint_polygons  # noqa: E402

GREEN, GREEN_D, GREEN_L = "#1f5c45", "#163f30", "#d8ebe2"
STATUS_COLORS = {"Siap": "#6b7f76", "Mencari": "#c48a12", "Optimasi PSO": "#c46a12", "OK": "#2e8b57",
                 "Berjalan": "#2e8b57", "Perencanaan ulang": "#2f6db5", "HOLD": "#c0392b",
                 "Pemulihan R8": "#7d4bb5", "Tercapai": "#1f7a4d", "Gagal": "#c0392b"}
METHOD_TEXT = {"P": "P (SIW + SOBL)", "B3": "B3 (PSO standar)", "B0": "B0 (tanpa optimasi)"}


class Worker:
    """Satu tugas latar sekaligus; event dikirim ke antrean."""

    def __init__(self):
        self.q = queue.Queue()
        self.busy = False

    def run(self, fn):
        if self.busy:
            return False
        self.busy = True

        def body():
            try:
                fn(self.q.put)
            except Exception as exc:  # tampilkan di UI, jangan mematikan aplikasi
                import traceback
                traceback.print_exc()
                self.q.put({"type": "error", "text": f"{type(exc).__name__}: {exc}"})
            finally:
                self.busy = False
                self.q.put({"type": "idle"})
        threading.Thread(target=body, daemon=True).start()
        return True


class LiveApp:
    def __init__(self, root, start=45, goal=23, method="P", seed=1):
        self.root = root
        self.P = load_params()
        self.full, self.cps, _ = load_campus()
        self.worker = Worker()
        self.gm = self.path = self.p0 = self.sim = self.lr = None
        self.start_pose = self.goal_pose = None
        self.playing = False
        self.follow = False
        self.show_circles = True
        self.obstacles = []
        self.t0 = time.perf_counter()
        self.hist = []
        self.iter_total = 0
        self.J_ps = None
        self.trace = []
        self.rng = np.random.default_rng(seed)
        self._build(start, goal, method, seed)
        root.after(40, self._poll)
        root.after(50, self._tick)

    # ------------------------------------------------------------------ tata letak
    def _build(self, start, goal, method, seed):
        r = self.root
        r.title("Simulasi perencana jalur 4WID-4WIS | Hybrid A* + PSO")
        r.configure(bg="white")
        sw, sh = r.winfo_screenwidth(), r.winfo_screenheight()
        r.geometry(f"{min(1400, sw - 20)}x{min(880, sh - 70)}+0+0")
        r.minsize(1000, 620)
        style = ttk.Style(r)
        style.theme_use("clam")
        style.configure("G.TButton", background=GREEN, foreground="white", padding=(10, 5), borderwidth=0)
        style.map("G.TButton", background=[("active", GREEN_D), ("disabled", "#9bb5aa")])
        style.configure("L.TButton", background=GREEN_L, foreground=GREEN_D, padding=(10, 5), borderwidth=0)
        style.map("L.TButton", background=[("active", "#c3dfd2")])
        style.configure("TLabel", background="white")
        style.configure("Horizontal.TScale", background="white")

        head = tk.Frame(r, bg=GREEN, height=74)
        head.pack(fill="x")
        left = tk.Frame(head, bg=GREEN)
        left.pack(side="left", padx=18, pady=8)
        tk.Label(left, text="Perencana Jalur Hybrid A* + PSO", bg=GREEN, fg="white",
                 font=("Segoe UI", 16, "bold")).pack(anchor="w")
        self.sub = tk.Label(left, text="", bg=GREEN, fg="#cfe6da", font=("Segoe UI", 10))
        self.sub.pack(anchor="w")
        right = tk.Frame(head, bg=GREEN)
        right.pack(side="right", padx=18)
        self.status = tk.Label(right, text=" Siap ", bg=STATUS_COLORS["Siap"], fg="white",
                               font=("Segoe UI", 11, "bold"), padx=12, pady=3)
        self.status.pack(anchor="e", pady=(10, 2))
        self.iter_lbl = tk.Label(right, text="Iterasi 0 / 0 • 0,0 s", bg=GREEN, fg="white",
                                 font=("Segoe UI", 10))
        self.iter_lbl.pack(anchor="e")

        # kontrol
        ctl = tk.Frame(r, bg="#f3f7f5", highlightbackground="#dfe7e3", highlightthickness=1)
        ctl.pack(side="bottom", fill="x", padx=10, pady=8)
        row1 = tk.Frame(ctl, bg="#f3f7f5")
        row1.pack(fill="x", padx=8, pady=(8, 4))

        def lab(parent, text):
            tk.Label(parent, text=text, bg="#f3f7f5", fg="#34443d", font=("Segoe UI", 9)).pack(side="left", padx=(8, 3))

        self.v_start, self.v_goal = tk.StringVar(value=str(start)), tk.StringVar(value=str(goal))
        lab(row1, "Awal")
        ttk.Entry(row1, textvariable=self.v_start, width=5).pack(side="left")
        lab(row1, "Tujuan")
        ttk.Entry(row1, textvariable=self.v_goal, width=5).pack(side="left")
        self.v_method = tk.StringVar(value=method)
        lab(row1, "Metode")
        ttk.Combobox(row1, textvariable=self.v_method, values=["P", "B3", "B0"], width=4,
                     state="readonly").pack(side="left")
        wname = next((n for n in ("W1", "W2", "W3") if weight_set(n) == dict(self.P.pso.weights)), "W1")
        self.v_w = tk.StringVar(value=wname)
        lab(row1, "Bobot")
        ttk.Combobox(row1, textvariable=self.v_w, values=["W1", "W2", "W3"], width=4,
                     state="readonly").pack(side="left")
        self.v_seed = tk.IntVar(value=seed)
        lab(row1, "Seed")
        ttk.Spinbox(row1, from_=0, to=9999, textvariable=self.v_seed, width=6).pack(side="left")
        self.v_rp = tk.StringVar(value="RP2")
        lab(row1, "Replan")
        ttk.Combobox(row1, textvariable=self.v_rp, values=["RP2", "RP1", "RP0"], width=5,
                     state="readonly").pack(side="left")
        self.v_speed = tk.DoubleVar(value=1.0)
        self.v_rad = tk.DoubleVar(value=0.6)
        self.v_bud = tk.DoubleVar(value=self.P.replan.t_bud)
        for text, var, lo, hi, fmt in (("Kecepatan", self.v_speed, 0.25, 4.0, "{:.2f}×"),
                                       ("Radius rintangan", self.v_rad, 0.2, 2.0, "{:.2f} m"),
                                       ("t_bud", self.v_bud, 0.2, 10.0, "{:.1f} s")):
            lab(row1, text)
            ttk.Scale(row1, from_=lo, to=hi, variable=var, length=110).pack(side="left")
            out = tk.Label(row1, bg="#f3f7f5", fg=GREEN_D, font=("Segoe UI", 9, "bold"), width=7, anchor="w")
            out.pack(side="left")
            var.trace_add("write", lambda *_, v=var, o=out, f=fmt: o.config(text=f.format(v.get()).replace(".", ",")))
            out.config(text=fmt.format(var.get()).replace(".", ","))

        row2 = tk.Frame(ctl, bg="#f3f7f5")
        row2.pack(fill="x", padx=8, pady=(2, 8))
        self.buttons = {}
        for text, cmd, st in (("Rencanakan", self.plan, "G"), ("Putar lagi", self.replay, "G"),
                              ("Jeda", self.toggle_play, "L"), ("Ulangi", self.reset, "L"),
                              ("Acak", self.random_pair, "L"), ("Simpan", self.save, "L"),
                              ("Perbesar", self.toggle_follow, "L"), ("Lingkaran", self.toggle_circles, "L"),
                              ("Penuh", self.toggle_full, "L")):
            b = ttk.Button(row2, text=text, command=cmd, style=f"{st}.TButton")
            b.pack(side="left", padx=4)
            self.buttons[text] = b
        self.hint = tk.Label(row2, text="Klik peta untuk menambah rintangan baru (O_new) saat kendaraan berjalan.",
                             bg="#f3f7f5", fg="#5b6b64", font=("Segoe UI", 9, "italic"))
        self.hint.pack(side="right", padx=8)
        body = tk.Frame(r, bg="white")
        body.pack(fill="both", expand=True, padx=10, pady=(8, 0))
        # peta
        mapf = tk.Frame(body, bg="white", highlightbackground="#dfe7e3", highlightthickness=1)
        mapf.pack(side="left", fill="both", expand=True)
        self.fig = Figure(figsize=(7.0, 4.6), dpi=100)
        self.fig.subplots_adjust(0.07, 0.09, 0.98, 0.97)
        self.ax = self.fig.add_subplot(111)
        self.canvas = FigureCanvasTkAgg(self.fig, mapf)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)
        self.canvas.mpl_connect("button_press_event", self._on_click)
        # konvergensi + metrik
        side = tk.Frame(body, bg="white", width=430)
        side.pack(side="right", fill="y", padx=(10, 0))
        convf = tk.Frame(side, bg="white", highlightbackground="#dfe7e3", highlightthickness=1)
        convf.pack(fill="x")
        self.fig2 = Figure(figsize=(4.3, 2.3), dpi=100)
        self.fig2.subplots_adjust(0.17, 0.18, 0.97, 0.86)
        self.ax2 = self.fig2.add_subplot(111)
        self.canvas2 = FigureCanvasTkAgg(self.fig2, convf)
        self.canvas2.get_tk_widget().pack(fill="x")
        met = tk.Frame(side, bg="white", highlightbackground="#dfe7e3", highlightthickness=1)
        met.pack(fill="both", expand=True, pady=(8, 0))
        tk.Label(met, text="Metrik", bg="white", fg=GREEN_D, font=("Segoe UI", 11, "bold")).grid(
            row=0, column=0, columnspan=2, sticky="w", padx=10, pady=(6, 2))
        self.metric_vars = {}
        names = ["Kandidat terkirim", "J(P0) / J(Ps) / J(G)", "Panjang jalur", "Clearance min d_k",
                 "κ maks", "Tanda henti", "Ekspansi Hybrid A*", "t_search / t_PSO / t_global",
                 "Deviasi Ps ke P0", "Validator", "Perencanaan ulang", "t_rep terakhir"]
        for i, n in enumerate(names):
            tk.Label(met, text=n, bg="white", fg="#4a5a53", font=("Segoe UI", 9)).grid(
                row=i + 1, column=0, sticky="w", padx=10, pady=0)
            v = tk.StringVar(value="–")
            tk.Label(met, textvariable=v, bg="white", fg="#16261f", font=("Segoe UI", 9, "bold")).grid(
                row=i + 1, column=1, sticky="w", padx=6)
            self.metric_vars[n] = v

        self._init_axes()
        self._update_sub()

    def _init_axes(self):
        ax = self.ax
        ax.clear()
        ax.set_facecolor("#eef2f0")
        ax.set_xlabel("x (m)")
        ax.set_ylabel("y (m)")
        ax.set_aspect("equal")
        self.img = None
        self.l_exp, = ax.plot([], [], ".", ms=1.5, c="#8fb8de", alpha=0.6, label="ekspansi Hybrid A*")
        self.l_p0, = ax.plot([], [], "--", lw=1.3, c="#7a7a7a", label="P0 (Hybrid A*)")
        self.l_g, = ax.plot([], [], lw=1.6, c="#f08a24", label="G terbaik (PSO)")
        self.l_nodes, = ax.plot([], [], "o", ms=3.5, mfc="white", mec="#f08a24", label="key node")
        self.l_path, = ax.plot([], [], lw=2.4, c="#2e8b57", label="jalur terkirim")
        self.l_trace, = ax.plot([], [], lw=1.2, c="#163f30", alpha=0.8, label="lintasan kendaraan")
        self.l_stop, = ax.plot([], [], "o", ms=4, c="#c0392b", label="tanda henti")
        self.l_start, = ax.plot([], [], "s", ms=9, c="#2f6db5", label="awal")
        self.l_goal, = ax.plot([], [], "*", ms=14, c="#c0392b", label="tujuan")
        self.body = [Polygon(np.zeros((4, 2)), closed=True, fc=fc, ec=ec, lw=lw, alpha=a, zorder=6)
                     for fc, ec, lw, a in [("#2e8b57", "#163f30", 1.2, 0.55)] + [("#222", "#000", 0.6, 0.9)] * 4]
        for p in self.body:
            ax.add_patch(p)
            p.set_visible(False)
        self.circles = [Circle((0, 0), self.P.env.rho, fc="none", ec="#2f6db5", ls="--", lw=0.8, zorder=5)
                        for _ in range(3)]
        for c in self.circles:
            ax.add_patch(c)
            c.set_visible(False)
        self.obs_patches = []
        ax.legend(loc="upper left", fontsize=7.5, framealpha=0.85, ncol=3)
        ax2 = self.ax2
        ax2.clear()
        ax2.set_title("Konvergensi J (gbest seluruh rute)", fontsize=10, color=GREEN_D)
        ax2.set_xlabel("iterasi PSO (kumulatif semua jendela)", fontsize=8)
        ax2.set_ylabel("J", fontsize=9)
        ax2.grid(alpha=0.3)
        self.l_J, = ax2.plot([], [], c="#2e8b57", lw=1.8, label="J(G)")
        self.l_inf, = ax2.plot([], [], "x", c="#c0392b", ms=4, label="belum layak")
        self.h_p0 = ax2.axhline(np.nan, c="#7a7a7a", ls="--", lw=1, label="J(P0)")
        self.h_ps = ax2.axhline(np.nan, c="#f08a24", ls=":", lw=1.2, label="J(Ps)")
        ax2.legend(fontsize=7.5, loc="upper right")

    # ---------------------------------------------------------------- utilitas UI
    def _set_status(self, s):
        self.status.config(text=f" {s} ", bg=STATUS_COLORS.get(s, "#6b7f76"))

    def _update_sub(self, extra=""):
        m = self.v_method.get()
        txt = (f"Kampus Indralaya • config {planner_name()} • peta {self.P.env.r_m:.1f} m • metode {METHOD_TEXT.get(m, m)} • "
               f"bobot {self.v_w.get()} • seed {self.v_seed.get()}")
        self.sub.config(text=(txt + ("  •  " + extra if extra else "")).replace(".", ",", 0))

    def _iter_text(self, k, K, label="Iterasi"):
        t = time.perf_counter() - self.t0
        self.iter_lbl.config(text=f"{label} {k} / {K} • {t:.1f} s".replace(".", ","))

    def _metric(self, name, value):
        self.metric_vars[name].set(value)

    def _redraw(self):
        self.canvas.draw_idle()

    def _show_map(self, gm):
        h, w = gm.shape
        ext = (gm.origin[0], gm.origin[0] + w * gm.resolution, gm.origin[1], gm.origin[1] + h * gm.resolution)
        cmap = ListedColormap(["#ffffff", "#3d4a44"])
        data = (gm.grid != 0).astype(np.uint8)
        if self.img is None:
            self.img = self.ax.imshow(data, cmap=cmap, origin="lower", extent=ext, vmin=0, vmax=1,
                                      interpolation="nearest", zorder=0)
        else:
            self.img.set_data(data)
            self.img.set_extent(ext)

    def _fit_view(self, pts, pad=8.0):
        pts = np.asarray(pts)
        x0, y0 = pts.min(axis=0) - pad
        x1, y1 = pts.max(axis=0) + pad
        self.ax.set_xlim(x0, x1)
        self.ax.set_ylim(y0, y1)
        self.view = (x0, x1, y0, y1)

    # ------------------------------------------------------------------- aksi
    def plan(self):
        try:
            a, b = int(self.v_start.get()), int(self.v_goal.get())
            A, B = self.cps[a], self.cps[b]
        except (ValueError, IndexError, KeyError):
            self._set_status("Gagal")
            self.hint.config(text="ID checkpoint tidak valid.")
            return
        if self.worker.busy:
            return
        method, seed = self.v_method.get(), int(self.v_seed.get())
        weights = weight_set(self.v_w.get())
        P, full = self.P, self.full
        self._init_axes()
        self.playing, self.path, self.sim, self.lr, self.obstacles = False, None, None, None, []
        self.hist, self.iter_total, self.trace, self.J_ps = [], 0, [], None
        for v in self.metric_vars.values():
            v.set("–")
        self._update_sub(f"{A.name} → {B.name}")
        self._set_status("Mencari")
        self.t0 = time.perf_counter()

        def job(emit):
            gm, ep, region = plan_region(full, P, (A.x, A.y), (B.x, B.y), 30.0)
            if ep is None:
                emit({"type": "error", "text": f"Tidak ada pose layak / checkpoint tidak terhubung ({region})."})
                return
            s, g, hh = ep
            emit({"type": "map", "gm": gm, "start": s, "goal": g})
            opt = None
            for ev in plan_iter(P, gm, s, g, method=method, seed=seed, weights=weights, heuristic=hh,
                                progress_every=250):
                if ev["type"] == "pso_start":
                    opt = ev["pso"]
                    emit({"type": "pso_start", "J_ps": None, "ps": ev["ps"],
                          "K": P.pso.K_max * len(opt.windows)})
                elif ev["type"] == "pso":
                    xs, ys, nx, ny = [], [], [], []
                    for j, blk in enumerate(opt.blocks):
                        if opt.optimizable[j]:
                            X = ev["X"] if j == ev["block"] else opt.X[j]
                            x, y, _, _ = (v[0] for v in opt.curve(j, X[None], ds=0.2))
                            nd = opt.nodes(j, X[None])[0]
                            nx += list(nd[:, 0])
                            ny += list(nd[:, 1])
                        else:
                            a_, b_ = blk.p0_slice
                            x, y = opt.p0.x[a_:b_ + 1], opt.p0.y[a_:b_ + 1]
                        xs += list(x) + [np.nan]
                        ys += list(y) + [np.nan]
                    ev = {k: v for k, v in ev.items() if k not in ("X", "nodes")}
                    ev.update(xy=(np.array(xs), np.array(ys)), nodes=(np.array(nx), np.array(ny)))
                    emit(ev)
                else:
                    emit(ev)
        self.worker.run(job)

    def replay(self):
        if self.path is None:
            return
        self.sim = VehicleSim(self.P, self.path)
        self.trace = []
        self.playing = True
        self.buttons["Jeda"].config(text="Jeda")
        self._set_status("Berjalan")

    def toggle_play(self):
        if self.sim is None:
            return
        self.playing = not self.playing
        self.buttons["Jeda"].config(text="Jeda" if self.playing else "Lanjut")

    def reset(self):
        """Hapus rintangan tambahan dan rencanakan ulang rute yang sama."""
        self.plan()

    def random_pair(self):
        ids = list(range(len(self.cps)))
        for _ in range(200):
            a, b = self.rng.choice(ids, 2, replace=False)
            d = math.hypot(self.cps[a].x - self.cps[b].x, self.cps[a].y - self.cps[b].y)
            if 20.0 <= d <= 80.0:
                self.v_start.set(str(a))
                self.v_goal.set(str(b))
                self.plan()
                return

    def save(self):
        out = Path("out/live")
        out.mkdir(parents=True, exist_ok=True)
        name = f"{self.v_start.get()}_{self.v_goal.get()}_{self.v_method.get()}_s{self.v_seed.get()}"
        self.fig.savefig(out / f"{name}_peta.png", dpi=150)
        self.fig2.savefig(out / f"{name}_konvergensi.png", dpi=150)
        if self.path is not None:
            self.path.to_csv(out / f"{name}.csv")
            self.path.to_json(out / f"{name}.json")
        self.hint.config(text=f"Tersimpan di {out / name}_*")

    def toggle_follow(self):
        self.follow = not self.follow
        self.buttons["Perbesar"].config(text="Perkecil" if self.follow else "Perbesar")
        if not self.follow and hasattr(self, "view"):
            self.ax.set_xlim(*self.view[:2])
            self.ax.set_ylim(*self.view[2:])
            self._redraw()

    def toggle_circles(self):
        self.show_circles = not self.show_circles

    def toggle_full(self):
        self.root.attributes("-fullscreen", not bool(self.root.attributes("-fullscreen")))

    # ------------------------------------------------------- rintangan + replan
    def _on_click(self, e):
        if e.inaxes is not self.ax or e.button != 1 or self.lr is None or self.worker.busy:
            return
        if self.ax.get_navigate_mode() is not None:
            return
        self.add_obstacle(e.xdata, e.ydata, float(self.v_rad.get()))

    def add_obstacle(self, x, y, r):
        ob = (float(x), float(y), r)
        self.obstacles.append(ob)
        c = Circle(ob[:2], r, fc="#c0392b", ec="#7b1d14", alpha=0.85, zorder=4)
        ring = Circle(ob[:2], r + self.P.env.rho + self.P.env.d_margin, fc="none", ec="#c0392b", ls=":",
                      lw=0.8, zorder=4)
        self.ax.add_patch(c)
        self.ax.add_patch(ring)
        self._set_status("Perencanaan ulang")
        lr, sim = self.lr, self.sim
        lr.strategy = self.v_rp.get()
        lr.budget = float(self.v_bud.get())
        lr.seed = int(self.v_seed.get())

        def job(emit):
            out = lr.on_obstacles([ob], sim.pose if sim else (lambda: (self.path.x[0], self.path.y[0], 0)))
            emit({"type": "replan", "out": out})
        self.worker.run(job)

    def _recover(self):
        lr, sim, method = self.lr, self.sim, self.v_method.get()
        self._set_status("Pemulihan R8")

        def job(emit):
            t = time.perf_counter()
            out = lr.recover(sim.pose(), method=None if method == "P" else method)      # P: ikuti config (replan.r8)
            emit({"type": "recover", "out": out, "t": time.perf_counter() - t})
        self.worker.run(job)

    # ------------------------------------------------------------- event loop
    def _poll(self):
        dirty = False
        try:
            for _ in range(200):
                ev = self.worker.q.get_nowait()
                self._handle(ev)
                dirty = True
        except queue.Empty:
            pass
        if dirty:
            self._redraw()
            self.canvas2.draw_idle()
        self.root.after(40, self._poll)

    def _handle(self, ev):
        t = ev["type"]
        P = self.P
        if t == "map":
            self.gm, self.start_pose, self.goal_pose = ev["gm"], ev["start"], ev["goal"]
            self._show_map(self.gm)
            self.l_start.set_data([ev["start"][0]], [ev["start"][1]])
            self.l_goal.set_data([ev["goal"][0]], [ev["goal"][1]])
            self._fit_view([ev["start"][:2], ev["goal"][:2]], pad=25.0)
        elif t == "progress":
            pts = ev["explored"]
            if len(pts):
                x, y = self.l_exp.get_data()
                self.l_exp.set_data(np.r_[x, pts[:, 0]], np.r_[y, pts[:, 1]])
            self._iter_text(ev["expansions"], P.search.N_max, "Ekspansi")
        elif t == "p0":
            p0 = ev["path"]
            self.p0 = p0
            self.l_p0.set_data(p0.x, p0.y)
            self._fit_view(np.c_[p0.x, p0.y])
            self._metric("Ekspansi Hybrid A*", f"{ev['search'].expansions} ({ev['search'].reason})")
            if self.v_method.get() != "B0":
                self._set_status("Optimasi PSO")
        elif t == "pso_start":
            self.K_total = ev["K"]
            self.l_g.set_data(ev["ps"].x, ev["ps"].y)
        elif t == "pso":
            self.iter_total += 1
            self.hist.append((self.iter_total, ev["J"] if ev["feasible"] else np.nan, ev["feasible"]))
            self.l_g.set_data(*ev["xy"])
            self.l_nodes.set_data(*ev["nodes"])
            h = np.array(self.hist, dtype=float)
            self.l_J.set_data(h[:, 0], h[:, 1])
            bad = h[:, 2] == 0
            fin = h[~bad, 1]
            top = np.nanmax(fin) if len(fin) else 1.0
            self.l_inf.set_data(h[bad, 0], np.full(bad.sum(), top))
            self._conv_limits()
            self._iter_text(self.iter_total, self.K_total)
            self.status.config(text=f" Optimasi PSO • jendela {ev['window'] + 1}/{ev['n_windows']} ")
        elif t == "done":
            self._on_plan_done(ev["result"])
        elif t == "replan":
            self._on_replan(ev["out"])
        elif t == "recover":
            out = ev["out"]
            self._metric("Perencanaan ulang", f"R8: {out.action}{' lewat ' + out.r8 if out.r8 else ''} ({ev['t']:.2f} s)".replace(".", ","))
            if out.status == OK:
                self._replace_route(out.path)
                self.sim.resume(out.path)
                self.playing = True
                self._set_status("Berjalan")
            else:
                self._set_status("HOLD")
        elif t == "error":
            self._set_status("Gagal")
            self.hint.config(text=ev["text"])

    def _set_path(self, path):
        self.path = path
        self.l_path.set_data(path.x, path.y)
        st = np.flatnonzero(path.stop)
        self.l_stop.set_data(path.x[st], path.y[st])
        self._metric("Panjang jalur", f"{path.length:.2f} m".replace(".", ","))
        self._metric("κ maks", f"{np.abs(path.kappa).max():.3f} 1/m".replace(".", ","))
        self._metric("Tanda henti", f"{len(st)}")

    def _replace_route(self, path):
        """Jalur baru dari R6/R8: rencana awal (P0, G) diredupkan, validator dibaca ulang pada peta terbaru."""
        self.l_g.set_data([], [])
        self.l_nodes.set_data([], [])
        self.l_p0.set_alpha(0.35)
        self._set_path(path)
        v = validate(path, self.P, self.gm)
        self._metric("Validator", "lolos" if v.ok else ", ".join(v.kinds()))
        self._metric("Clearance min d_k", self._clear_text(v))

    @staticmethod
    def _clear_text(v):
        d = v.d_min_poly if math.isfinite(v.d_min_poly) else float(np.min(v.d_circle))
        src = "poligon" if math.isfinite(v.d_min_poly) else "lingkaran"
        return f"{d:.3f} m ({src})".replace(".", ",", 1)

    def _conv_limits(self):
        """Skala sumbu J mengikuti J(G) dan J(Ps); J(P0) ditulis di legenda bila di luar skala."""
        vals = [h[1] for h in self.hist if np.isfinite(h[1])]
        if self.J_ps is not None and np.isfinite(self.J_ps):
            vals.append(self.J_ps)
        if not vals:
            return
        lo, hi = min(vals), max(vals)
        pad = max(0.02 * hi, 0.1 * (hi - lo), 1e-3)
        self.ax2.set_ylim(lo - pad, hi + pad)
        self.ax2.set_xlim(0, max(self.iter_total, 1) + 1)

    def _on_plan_done(self, res):
        P = self.P
        t = res.t_total
        J = res.J
        f = lambda k: f"{J[k]:.4f}".replace(".", ",") if k in J else "–"  # noqa: E731
        self._metric("J(P0) / J(Ps) / J(G)", f"{f('P0')} / {f('P_s')} / {f('G')}")
        self._metric("t_search / t_PSO / t_global",
                     f"{res.t_search:.2f} / {res.t_pso:.2f} / {t:.2f} s".replace(".", ","))
        if res.search is not None:
            self._metric("Ekspansi Hybrid A*", f"{res.search.expansions} ({res.search.reason})")
        if not math.isnan(res.deviation_ps_p0):
            self._metric("Deviasi Ps ke P0", f"{res.deviation_ps_p0:.3f} m".replace(".", ","))
        if "P0" in J:
            self.h_p0.set_ydata([J["P0"]] * 2)
            self.h_p0.set_label(f"J(P0) = {J['P0']:.4f}".replace(".", ","))
        if "P_s" in J:
            self.J_ps = J["P_s"]
            self.h_ps.set_ydata([J["P_s"]] * 2)
            self.h_ps.set_label(f"J(Ps) = {J['P_s']:.4f}".replace(".", ","))
        self._conv_limits()
        self.ax2.legend(fontsize=7.5, loc="upper right")
        if res.status != OK:
            self._set_status("HOLD")
            self._metric("Kandidat terkirim", f"tidak ada ({res.reason})")
            return
        v = res.validation[res.chosen]
        self._metric("Kandidat terkirim", res.chosen + (" (fail-safe)" if res.failsafe else ""))
        self._metric("Validator", "lolos" if v.ok else ", ".join(v.kinds()))
        self._metric("Clearance min d_k", self._clear_text(v))
        self._set_path(res.path)
        self.l_nodes.set_data([], [])
        self.lr = LocalReplanner(P, self.gm, res.path, self.goal_pose, self.v_rp.get(), int(self.v_seed.get()),
                                 budget=float(self.v_bud.get()))
        self._set_status("OK")
        self.root.after(600, self.replay)

    def _on_replan(self, out):
        self._metric("t_rep terakhir", f"{out.t_rep:.3f} s".replace(".", ","))
        self._metric("Perencanaan ulang", out.action)
        if out.status == OK:
            if out.path is not None:
                self._replace_route(out.path)
                self.sim.resume(out.path)
                if out.segment is not None:
                    self.ax.plot(out.segment.x, out.segment.y, c="#2f6db5", lw=1.4, zorder=3)
            self._set_status("Berjalan" if self.playing else "OK")
        else:
            self._set_status("HOLD")
            if self.sim is not None:
                self.sim.hold()
        self._show_map(self.gm)

    # ------------------------------------------------------------- animasi
    def _tick(self):
        dt = 0.05
        sim = self.sim
        if sim is not None and self.playing and not sim.stopped:
            sim.advance(dt * float(self.v_speed.get()))
            if sim.stopped:
                if self.lr is not None and self.lr.status != OK:
                    self._recover()
                else:
                    end = (self.path.x[-1], self.path.y[-1])
                    if math.hypot(end[0] - self.goal_pose[0], end[1] - self.goal_pose[1]) < 0.5:
                        self._set_status("Tercapai")
        if sim is not None:
            self._draw_vehicle()
            self._redraw()
        self.root.after(int(dt * 1000), self._tick)

    def _draw_vehicle(self):
        sim, P = self.sim, self.P
        x, y, th = sim.pose()
        k = min(sim.index(), len(sim.path) - 1)
        polys = footprint_polygons(x, y, th, sim.path.delta[k], P.vehicle)
        for patch, poly in zip(self.body, polys):
            patch.set_xy(np.asarray(poly.exterior.coords))
            patch.set_visible(True)
        for c, (cx, cy) in zip(self.circles, circle_centers(x, y, th, P.env.circle_x).reshape(-1, 2)):
            c.center = (cx, cy)
            c.set_visible(self.show_circles)
        self.trace.append((x, y))
        tr = np.array(self.trace)
        self.l_trace.set_data(tr[:, 0], tr[:, 1])
        if self.follow:
            self.ax.set_xlim(x - 12, x + 12)
            self.ax.set_ylim(y - 9, y + 9)
        if self.playing and not sim.stopped and self.status.cget("text").strip() == "OK":
            self._set_status("Berjalan")
        s_tot = sim.path.s[-1]
        self.iter_lbl.config(text=f"s {sim.s:.1f} / {s_tot:.1f} m • u {sim.speed:.1f} m/s".replace(".", ","))


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description="Antarmuka live perencana Hybrid A*-PSO")
    ap.add_argument("--start", type=int, default=45)
    ap.add_argument("--goal", type=int, default=23)
    ap.add_argument("--method", choices=["P", "B3", "B0"], default="P")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--auto", action="store_true", help="langsung rencanakan saat dibuka")
    ap.add_argument("--snapshot", default=None,
                    help="(uji) rencanakan, tambah satu rintangan, simpan tangkapan jendela lalu tutup")
    ap.add_argument("--config", default=None, help="final (default, metode yang dievaluasi), tuned (default lama), atau rev14 (angka naskah)")
    a = ap.parse_args(argv)
    if a.config:
        import os
        os.environ["HAPSO_PLANNER"] = a.config
    root = tk.Tk()
    app = LiveApp(root, a.start, a.goal, a.method, a.seed)
    if a.auto or a.snapshot:
        root.after(300, app.plan)
    if a.snapshot:
        _snapshot_script(root, app, a.snapshot)
    root.mainloop()


def _snapshot_script(root, app, path):
    """Uji tanpa interaksi: tunggu jalur, biarkan kendaraan jalan, klik rintangan di depan, tangkap layar."""
    state = {"phase": 0, "t": time.perf_counter()}

    def grab(name):
        from PIL import ImageGrab
        root.update_idletasks()
        x, y = root.winfo_rootx(), root.winfo_rooty()
        img = ImageGrab.grab(bbox=(x, y, x + root.winfo_width(), y + root.winfo_height()))
        img.save(name)
        print("tangkapan:", name, flush=True)

    def step():
        ph = state["phase"]
        if ph == 0 and app.sim is not None and app.sim.s > 4.0:
            grab(path.replace(".png", "_1_rencana.png"))
            p = app.path
            k = int(np.searchsorted(p.s, app.sim.s + 14.0))
            app.add_obstacle(p.x[k] + 0.5 * math.cos(p.theta[k] + math.pi / 2),
                             p.y[k] + 0.5 * math.sin(p.theta[k] + math.pi / 2), 0.5)
            state.update(phase=1, t=time.perf_counter())
        elif ph == 1 and not app.worker.busy and time.perf_counter() - state["t"] > 3.0:
            grab(path.replace(".png", "_2_replan.png"))
            state.update(phase=2, t=time.perf_counter())
        elif ph == 2 and (time.perf_counter() - state["t"] > 25.0 or
                          (app.sim is not None and app.sim.stopped and not app.worker.busy)):
            grab(path.replace(".png", "_3_akhir.png"))
            root.destroy()
            return
        if time.perf_counter() - state["t"] > 300:
            grab(path.replace(".png", "_timeout.png"))
            root.destroy()
            return
        root.after(200, step)
    root.after(1000, step)


if __name__ == "__main__":
    main()
