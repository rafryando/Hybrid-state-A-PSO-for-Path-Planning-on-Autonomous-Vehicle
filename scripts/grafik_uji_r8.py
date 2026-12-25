"""Grafik uji R8 (PNG 200 dpi).   python -m scripts.grafik_uji_r8"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

from hapso.experiments import runner as R
from hapso.experiments import scenarios as S
from scripts import uji_r8 as U
from scripts.grafik_evaluasi import AQUA, BLUE, INK

NAMA = {"P": "P: Hybrid A*-PSO", "B5": "B5: Field D* + DWA", "P>B5": "P>B5: rantai"}


def waktu(d, f):
    q = d[(d.seed == 0) & (d.rejoin == "10 m") & (d.group == "L4")]
    fig, a = plt.subplots(figsize=(8, 2.9))
    rng = np.random.default_rng(0)
    for y, v in enumerate(["P>B5", "B5", "P"]):
        k = q[q.varian == v]
        dy = rng.uniform(-0.24, 0.24, len(k))
        ok = (k.status == "OK").to_numpy()
        a.scatter(k.t_r8[ok], y + dy[ok], s=26, color=BLUE, lw=0)
        a.scatter(k.t_r8[~ok], y + dy[~ok], s=26, facecolor="none", edgecolor=INK, lw=0.9)
        a.annotate(f"{ok.sum()} dari {len(k)} dapat rute", (54, y), va="center", fontsize=9)
    a.scatter([], [], s=26, color=BLUE, label="rute baru ditemukan")
    a.scatter([], [], s=26, facecolor="none", edgecolor=INK, label="gagal, kendaraan tetap berhenti")
    a.set(yticks=range(3), yticklabels=[NAMA[v] for v in ("P>B5", "B5", "P")], xlim=(0, 68), xlabel="t_r8 (s)", xticks=range(0, 51, 10))
    a.grid(axis="y", visible=False)
    a.legend(loc="upper center", bbox_to_anchor=(0.4, -0.2), ncol=2, frameon=False)
    a.set_title("Waktu pemulihan R8 di L4, satu titik per instans baru", loc="left", fontweight="bold")
    fig.savefig(f, dpi=200, bbox_inches="tight")
    plt.close(fig)


def contoh(d, f):
    """Instans L4 pertama (urut id) yang berhasil dengan P: rute P dan B5 dari pose henti yang sama."""
    q = d[(d.seed == 0) & (d.rejoin == "10 m") & (d.group == "L4") & (d.varian == "P") & (d.status == "OK")]
    sc = next(s for s in S.load(U.FOLDER) if s["id"] == q.id.min())
    P = R.params(U.CFG)
    (lr, pose), _ = U.keadaan_henti(sc, P, R.baseline_config(U.CFG)["b5"])
    rs = {v: U.pulihkan(lr, pose, v, None, 0)[0].path for v in ("P", "B5")}
    gm, (h, w), (ox, oy) = lr.gm, lr.gm.shape, lr.gm.origin
    fig, ax = plt.subplots(1, 2, figsize=(12, 5.4), width_ratios=[1.25, 1])
    for a in ax:
        a.imshow(gm.grid != 0, origin="lower", extent=(ox, ox + w * gm.resolution, oy, oy + h * gm.resolution), cmap="Greys", vmin=0, vmax=2.6)
        for v, c in (("P", BLUE), ("B5", AQUA)):
            p = rs[v]
            a.plot(p.x, p.y, color=c, lw=2, label=f"{NAMA[v]}, {p.s[-1]:.0f} m, {int((np.diff(p.sigma) != 0).sum())} ganti mode")
        for p, lab in ((pose, "henti"), (lr.goal, "tujuan")):
            a.annotate("", (p[0] + 3 * np.cos(p[2]), p[1] + 3 * np.sin(p[2])), p[:2], arrowprops={"arrowstyle": "-|>", "color": INK, "lw": 1.5})
            a.annotate(lab, p[:2], (4, 8), textcoords="offset points", fontsize=8, annotation_clip=True)
        a.set_aspect("equal")
        a.grid(False)
    X, Y = np.concatenate([p.x for p in rs.values()]), np.concatenate([p.y for p in rs.values()])
    ax[0].set(xlim=(X.min() - 6, X.max() + 6), ylim=(Y.min() - 6, Y.max() + 6), title="Seluruh rute")
    ax[1].set(xlim=(pose[0] - 14, pose[0] + 14), ylim=(pose[1] - 12, pose[1] + 12), title="Sekitar pose henti")
    ax[0].legend(loc="upper center", bbox_to_anchor=(0.9, -0.08), ncol=2, frameon=False)
    fig.suptitle(f"Rute baru R8 pada {sc['id']}: kendaraan harus berputar balik di jalan sempit", x=0.125, y=0.95, ha="left", fontsize=11, fontweight="bold")
    fig.savefig(f, dpi=200, bbox_inches="tight")
    plt.close(fig)


def main():
    out = Path("hasil_evaluasi/uji_r8/grafik")
    out.mkdir(parents=True, exist_ok=True)
    d = pd.read_csv("hasil_evaluasi/uji_r8/runs.csv")
    waktu(d, out / "1_waktu_l4.png")
    contoh(d, out / "2_contoh_l4.png")


if __name__ == "__main__":
    main()
