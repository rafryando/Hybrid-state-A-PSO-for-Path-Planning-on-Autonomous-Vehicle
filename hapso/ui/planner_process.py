"""Perencana untuk antarmuka, berjalan di proses terpisah supaya animasi tidak ikut terhenti.

PlannerService memegang peta kerja dan LocalReplanner; PlannerProcess menjalankannya di satu proses yang
tetap hidup dan bertukar pesan lewat antrean. Modul ini tidak memuat tkinter maupun matplotlib, supaya
proses anak cepat siap. Algoritma perencana tidak diubah: semua panggilan sama dengan antarmuka lama.
"""
from __future__ import annotations

import math
import multiprocessing as mp
import queue
import time
import traceback

import numpy as np

from hapso.env.campus import load_campus, plan_region
from hapso.params import load_params, weight_set
from hapso.path.validator import validate
from hapso.planner import plan_iter
from hapso.replan.local import OK, LocalReplanner


def summarize(v):
    """Hasil validator untuk panel metrik. Clearance dari poligon bodi bila dihitung, selain itu dari lingkaran."""
    poly = math.isfinite(v.d_min_poly)
    return {"ok": bool(v.ok), "kinds": v.kinds(), "clearance": float(v.d_min_poly if poly else np.min(v.d_circle)),
            "shape": "poligon" if poly else "lingkaran"}


class PlannerService:
    """Menjalankan perintah dan mengirim kejadian lewat emit(dict)."""

    def __init__(self, emit):
        self.emit = emit
        self.P = load_params()
        self.full, self.cps, _ = load_campus()
        self.gm = self.gm0 = self.lr = self.path0 = self.goal = None
        self.budget = self.P.replan.t_bud

    def handle(self, kind, kw):
        getattr(self, "do_" + kind)(**kw)

    # ------------------------------------------------------------- rencana awal
    def do_plan(self, start, goal, method, weights, seed):
        P, A, B = self.P, self.cps[start], self.cps[goal]
        self.lr = None
        if start == goal:
            self.emit({"type": "error", "text": "Lokasi awal dan tujuan sama. Pilih dua lokasi yang berbeda."})
            return
        gm, ep, reason = plan_region(self.full, P, (A.x, A.y), (B.x, B.y), 30.0)
        if ep is None:
            self.emit({"type": "error", "text": "Tidak ada jalan yang menghubungkan kedua lokasi." if reason == "tidak_terhubung"
                       else f"Rute tidak bisa disiapkan ({reason})."})
            return
        s, g, hh = ep
        self.gm, self.gm0, self.goal = gm, gm.copy(), g
        h, w = gm.shape
        self.emit({"type": "map", "start": s, "goal": g, "region": (gm.origin[0], gm.origin[0] + w * gm.resolution,
                                                                    gm.origin[1], gm.origin[1] + h * gm.resolution)})
        opt = None
        for ev in plan_iter(P, gm, s, g, method=method, seed=seed, weights=weight_set(weights), heuristic=hh, progress_every=250):
            t = ev["type"]
            if t == "progress":
                self.emit({"type": t, "explored": ev["explored"], "expansions": ev["expansions"]})
            elif t == "p0":
                self.emit({"type": t, "path": ev["path"], "expansions": ev["search"].expansions, "reason": ev["search"].reason})
            elif t == "pso_start":
                opt = ev["pso"]
                self.emit({"type": t, "K": P.pso.K_max * len(opt.windows), "xy": (ev["ps"].x, ev["ps"].y)})
            elif t == "pso":
                xy, nodes = self._preview(opt, ev)
                self.emit({"type": t, "J": float(ev["J"]), "feasible": bool(ev["feasible"]), "window": ev["window"],
                           "n_windows": ev["n_windows"], "xy": xy, "nodes": nodes})
            elif t == "done":
                self._done(ev["result"], seed)

    @staticmethod
    def _preview(opt, ev):
        """Kurva G dan simpul kunci pada iterasi ini, untuk ditampilkan saja."""
        xs, ys, nx, ny = [], [], [], []
        for j, blk in enumerate(opt.blocks):
            if opt.optimizable[j]:
                X = ev["X"] if j == ev["block"] else opt.X[j]
                x, y, _, _ = (v[0] for v in opt.curve(j, X[None], ds=0.2))
                nd = opt.nodes(j, X[None])[0]
                nx += list(nd[:, 0])
                ny += list(nd[:, 1])
            else:
                a, b = blk.p0_slice
                x, y = opt.p0.x[a:b + 1], opt.p0.y[a:b + 1]
            xs += list(x) + [np.nan]
            ys += list(y) + [np.nan]
        return (np.array(xs), np.array(ys)), (np.array(nx), np.array(ny))

    def _done(self, res, seed):
        out = {"type": "done", "status": res.status, "reason": res.reason, "path": res.path, "chosen": res.chosen,
               "failsafe": res.failsafe, "J": dict(res.J), "t_search": res.t_search, "t_pso": res.t_pso, "t_total": res.t_total,
               "deviation": res.deviation_ps_p0, "expansions": res.search.expansions, "search_reason": res.search.reason,
               "check": summarize(res.validation[res.chosen]) if res.status == OK else None}
        if res.status == OK:
            self.path0 = res.path
            self.lr = LocalReplanner(self.P, self.gm, res.path, self.goal, "RP2", seed)
        self.emit(out)

    def do_reset(self):
        """Kembali ke rencana awal pada peta tanpa rintangan baru, tanpa menghitung ulang."""
        self.gm = self.gm0.copy()
        self.lr = LocalReplanner(self.P, self.gm, self.path0, self.goal, "RP2", self.lr.seed)
        self.emit({"type": "reset", "path": self.path0})

    # ------------------------------------------------------------- perencanaan ulang
    def _strategy(self, strategy, budget, seed):
        old = self.lr
        if strategy != old.strategy:                                  # metode R8 mengikuti strategi (lihat LocalReplanner)
            self.lr = LocalReplanner(self.P, self.gm, old.path, self.goal, strategy, seed)
            self.lr.status = old.status
        self.lr.budget, self.lr.seed = budget, seed

    def do_obstacle(self, obstacles, vehicle, strategy, budget, seed):
        """vehicle: salinan Playback saat rintangan terdeteksi. Kendaraan dianggap terus maju di jalur lama
        selama perhitungan, sesuai laju yang dipilih pengguna."""
        self._strategy(strategy, budget, seed)
        old = self.lr.path
        t0, done = time.perf_counter(), 0.0

        def pose():
            nonlocal done
            now = time.perf_counter() - t0
            vehicle.advance(now - done)
            done = now
            return vehicle.pose()
        out = self.lr.on_obstacles(obstacles, pose)
        k_c = out.k.get("k_c", 0)
        self.emit({"type": "replan", "status": out.status, "action": out.action, "path": out.path, "t_rep": out.t_rep,
                   "offset": float(old.s[k_c]), "segment": None if out.segment is None else (out.segment.x, out.segment.y)})
        self._check(out.path if out.path is not None else old.slice(k_c, len(old)))  # jalur tetap atau HOLD: sisa jalur lama

    def do_recover(self, pose, method):
        t0 = time.perf_counter()
        out = self.lr.recover(pose, method=None if method == "P" else method)       # P: ikuti config (replan.r8)
        self.emit({"type": "recover", "status": out.status, "action": out.action, "path": out.path,
                   "t_rep": time.perf_counter() - t0, "r8": out.r8})
        self._check(out.path)

    def _check(self, path):
        """Validator dibaca ulang pada peta terbaru, dikirim setelah hasil supaya t_rep tidak ikut bertambah."""
        if path is not None:
            self.emit({"type": "check", "check": summarize(validate(path, self.P, self.gm))})


def _serve(commands, events):
    job = 0

    def emit(ev):
        events.put({**ev, "job": job})
    try:
        service = PlannerService(emit)
    except Exception as exc:
        traceback.print_exc()
        events.put({"type": "fatal", "text": f"{type(exc).__name__}: {exc}", "job": 0})
        return
    events.put({"type": "ready", "job": 0})
    parent = mp.parent_process()
    while True:
        try:
            msg = commands.get(timeout=2.0)
        except queue.Empty:
            if parent is not None and not parent.is_alive():
                return
            continue
        if msg is None:
            return
        job, kind, kw = msg
        try:
            service.handle(kind, kw)
        except Exception as exc:                                     # tampil di antarmuka, proses tetap hidup
            traceback.print_exc()
            emit({"type": "error", "text": f"{type(exc).__name__}: {exc}"})
        emit({"type": "idle"})


class PlannerProcess:
    """Sisi antarmuka: kirim perintah, ambil kejadian. Kejadian dari tugas yang sudah digantikan dibuang."""

    def __init__(self):
        self._job = 0
        self._start()

    def _start(self):
        ctx = mp.get_context("spawn")                                # sama di Windows dan Linux
        self._commands, self._events = ctx.Queue(), ctx.Queue()
        self._proc = ctx.Process(target=_serve, args=(self._commands, self._events), daemon=True)
        self._proc.start()
        self.busy = self.ready = self._reported = False

    def restart(self):
        """Batalkan perhitungan yang berjalan, di tahap apa pun, tanpa mengubah kode perencana: proses dihentikan
        lalu dibuat baru dengan antrean baru. Peta kerja dan rencana terakhir di proses itu hilang."""
        self._stop()
        self._start()

    @property
    def pid(self):
        return self._proc.pid

    def alive(self):
        return self._proc.is_alive()

    def send(self, kind, **kw):
        self._job += 1
        self.busy = True
        self._commands.put((self._job, kind, kw))
        return self._job

    def poll(self, limit=200):
        out = []
        for _ in range(limit):
            try:
                ev = self._events.get_nowait()
            except queue.Empty:
                break
            if ev["type"] == "ready":
                self.ready = True
            elif ev["type"] == "fatal":
                self.busy, self._reported = False, True
                out.append(ev)
            elif ev["job"] == self._job:
                if ev["type"] == "idle":
                    self.busy = False
                out.append(ev)
        if not out and not self._reported and not self._proc.is_alive():
            self.busy, self._reported = False, True
            out.append({"type": "fatal", "text": "Proses perencana berhenti. Tutup aplikasi, lalu buka lagi.", "job": self._job})
        return out

    def close(self):
        if self._proc.is_alive():
            self._commands.put(None)
            self._proc.join(0.3)
        self._stop()

    def _stop(self):
        if self._proc.is_alive():
            self._proc.terminate()
            self._proc.join(2.0)
        for q in (self._commands, self._events):
            q.cancel_join_thread()
            q.close()
