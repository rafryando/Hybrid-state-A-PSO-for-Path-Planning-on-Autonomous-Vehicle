"""Ukur semua pasangan lokasi berjarak 20-80 m untuk tombol Acak di antarmuka, simpan ke configs/pasangan_acak.csv.

    python -m scripts.ukur_pasangan_acak

Metode P, seed 1, bobot config aktif antarmuka. Pasangan yang belum selesai dalam batas waktu dicatat LEWAT_WAKTU.
Kolom p0_lolos: rute awal Hybrid A* lolos validator, sehingga metode B0 juga berhasil.
"""
import argparse
import csv
import math
import queue
import threading
import time
from pathlib import Path

from hapso.env.campus import load_campus
from hapso.params import load_params, weight_set
from hapso.ui.planner_process import PlannerProcess

OUT = Path(__file__).resolve().parents[1] / "configs" / "pasangan_acak.csv"


def run(proc, limit, **kw):
    """Kirim satu rencana dan tunggu; kembalikan (kejadian done atau None bila lewat waktu, detik)."""
    while not proc.ready:
        proc.poll()
        time.sleep(0.01)
    t0, done = time.perf_counter(), None
    proc.send("plan", **kw)
    while proc.busy:
        for ev in proc.poll():
            done = ev if ev["type"] in ("done", "error", "fatal") else done
        if time.perf_counter() - t0 > limit:
            proc.restart()
            return None, limit
        time.sleep(0.002)
    return done, time.perf_counter() - t0


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--batas", type=float, default=30.0, help="detik per pasangan")
    ap.add_argument("--proses", type=int, default=3)
    a = ap.parse_args()
    _, c, _ = load_campus()
    P = load_params()
    w = next(n for n in ("W1", "W2", "W3") if weight_set(n) == dict(P.pso.weights))
    todo, rows, lock = queue.Queue(), [], threading.Lock()
    for i in range(len(c)):
        for j in range(len(c)):
            if i != j and 20.0 <= math.hypot(c[i].x - c[j].x, c[i].y - c[j].y) <= 80.0:
                todo.put((i, j))

    def work():
        proc = PlannerProcess()
        while True:
            try:
                i, j = todo.get_nowait()
            except queue.Empty:
                return proc.close()
            ev, t = run(proc, a.batas, start=i, goal=j, method="P", weights=w, seed=1)
            status = "LEWAT_WAKTU" if ev is None else ev.get("status", "GALAT")
            p0 = ""
            if status == "OK":
                b0, _ = run(proc, a.batas, start=i, goal=j, method="B0", weights=w, seed=1)
                p0 = "ya" if b0 is not None and b0.get("status") == "OK" else "tidak"
            with lock:
                rows.append((i, j, c[i].name, c[j].name, status, f"{t:.1f}", p0))
                print(*rows[-1], sep=" | ", flush=True)
    th = [threading.Thread(target=work) for _ in range(a.proses)]
    for x in th:
        x.start()
    for x in th:
        x.join()
    with open(OUT, "w", encoding="utf-8", newline="") as f:
        csv.writer(f).writerows([("awal", "tujuan", "nama_awal", "nama_tujuan", "status", "waktu_s", "p0_lolos"), *sorted(rows)])
    print("tersimpan", OUT, len(rows), "pasangan,", sum(r[4] == "OK" for r in rows), "berhasil")


if __name__ == "__main__":
    main()
