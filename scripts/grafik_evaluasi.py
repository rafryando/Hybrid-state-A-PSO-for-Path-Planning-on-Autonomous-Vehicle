"""Grafik statis untuk hasil_evaluasi (PNG 200 dpi).   python -m scripts.grafik_evaluasi --root hasil_evaluasi"""
import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

from hapso.experiments import stats as T

BLUE, ORANGE, AQUA, GRAY = "#257de0", "#f47230", "#00b894", "#b9b9b9"
INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"
plt.rcParams.update({"font.size": 9, "axes.edgecolor": GRID, "axes.labelcolor": INK2, "xtick.color": INK2,
                     "ytick.color": INK, "text.color": INK, "axes.spines.top": False, "axes.spines.right": False,
                     "axes.spines.left": False, "axes.titlesize": 10, "axes.titleweight": "bold", "axes.grid": True,
                     "grid.color": GRID, "grid.linewidth": 0.8, "axes.axisbelow": True, "xtick.major.size": 0,
                     "ytick.major.size": 0, "font.family": "DejaVu Sans"})
NAMES = {"B0": "B0 Hybrid A*", "B1": "B1 penghalusan CG", "B2": "B2 APSO", "B3": "B3 PSO standar", "P": "P usulan",
         "RP0": "RP0 ulang penuh, tanpa PSO", "RP1": "RP1 ulang penuh + PSO", "RP2": "RP2 segmen (usulan)"}


def pct_bars(S, order, methods, prop, title, xlabel, f):
    """Batang horizontal SR (%) per skenario, satu panel per metode; metode usulan biru, lainnya abu-abu."""
    fig, ax = plt.subplots(1, len(methods), figsize=(2.3 * len(methods) + 0.8, 0.34 * len(order) + 1.3), sharey=True)
    y = np.arange(len(order))[::-1]
    for a, m in zip(ax, methods):
        v = np.array([S.get((o, m), np.nan) for o in order]) * 100
        a.barh(y, v, height=0.55, color=BLUE if m == prop else GRAY)
        for yi, vi in zip(y, v):
            if np.isfinite(vi):
                a.text(vi + 2, yi, f"{vi:.0f}", va="center", fontsize=8, color=INK2)
        a.set(xlim=(0, 116), xticks=[0, 50, 100], yticks=y, title=NAMES[m])
        a.set_yticklabels(order)
        a.grid(axis="y", visible=False)
        a.set_xlabel(xlabel)
    fig.suptitle(title, x=0.01, ha="left", fontsize=11, fontweight="bold")
    fig.tight_layout()
    fig.savefig(f, dpi=200)
    plt.close(fig)


def quality(d, f):
    """J: median dan IQR antar instans, instans yang berhasil di B0, B1, B3, dan P."""
    M = d[d.status == "OK"].groupby(["group", "id", "method"]).J.median().unstack()[["B0", "B1", "B3", "P"]].dropna()
    gs = sorted(M.index.get_level_values(0).unique())
    fig, ax = plt.subplots(1, len(gs), figsize=(2.3 * len(gs) + 1, 2.4), sharey=True, sharex=True)
    for a, g in zip(np.atleast_1d(ax), gs):
        for i, m in enumerate(["B0", "B1", "B3", "P"]):
            e = T.describe(M.loc[g][m])
            c = BLUE if m == "P" else "#8a8a8a"
            a.plot([e["q1"], e["q3"]], [3 - i] * 2, color=c, lw=2, solid_capstyle="round")
            a.plot(e["median"], 3 - i, "o", ms=8, color=c, mec="white", mew=1.5)
            a.annotate(f"{e['median']:.3f}".replace(".", ","), (e["median"], 3 - i), (0, 8), textcoords="offset points",
                       ha="center", fontsize=8, color=INK2)
        a.set(title=f"{g} (n = {len(M.loc[g])})", yticks=range(4), ylim=(-0.5, 3.7), xlabel="J")
        a.set_yticklabels([NAMES[m] for m in ("P", "B3", "B1", "B0")])
        a.grid(axis="y", visible=False)
    fig.suptitle("Nilai objektif J: median dan IQR antar instans (lebih kecil lebih baik)", x=0.01, ha="left", fontsize=11,
                 fontweight="bold")
    fig.tight_layout()
    fig.savefig(f, dpi=200)
    plt.close(fig)


def ecdf(L, t_bud, f):
    fig, ax = plt.subplots(figsize=(6.4, 3.6))
    L = L[L.group != "L5"]
    for m, c in (("RP0", BLUE), ("RP1", ORANGE), ("RP2", AQUA)):
        t = np.sort(L[L.method == m].t_rep.dropna())
        ax.step(t, 100 * np.arange(1, len(t) + 1) / len(t), color=c, lw=2, where="post", label=NAMES[m])
    ax.axvline(t_bud, color=INK2, lw=1.5, ls=(0, (6, 4)))
    ax.annotate(f"t_bud = {t_bud:.1f} s".replace(".", ","), (t_bud, 4), (4, 0), textcoords="offset points", color=INK2)
    ax.set(xlabel="t_rep (s)", ylabel="Persen run (%)", ylim=(0, 101), xlim=(0, None))
    ax.set_title("Sebaran waktu perencanaan ulang, L1–L4", loc="left")
    ax.legend(frameon=False, loc="upper left")
    fig.tight_layout()
    fig.savefig(f, dpi=200)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default="hasil_evaluasi")
    root = Path(ap.parse_args().root)
    out = root / "grafik"
    out.mkdir(parents=True, exist_ok=True)
    d = pd.read_csv(root / "global" / "runs.csv", low_memory=False)
    L = pd.read_csv(root / "replan" / "runs.csv", low_memory=False)
    d["var"] = d.group + " " + d.variation
    L["var"] = L.group + " " + L.variation
    pct_bars((d.status == "OK").groupby([d["var"], d.method]).mean().to_dict(), sorted(d["var"].unique()),
             ["B0", "B1", "B2", "B3", "P"], "P", "Tingkat keberhasilan perencanaan global", "SR (%)", out / "sr_global.png")
    quality(d, out / "J_global.png")
    q = L[L.group != "L5"]
    order = ["L1 5 m", "L1 10 m", "L1 15 m"] + sorted(v for v in q["var"].unique() if not v.startswith("L1"))
    pct_bars((q.status_rep == "OK").groupby([q["var"], q.method]).mean().to_dict(), order, ["RP0", "RP1", "RP2"], "RP2",
             "Perencanaan ulang selesai tanpa HOLD", "Run (%)", out / "sr_replan.png")
    ecdf(L, 1.0, out / "t_rep.png")
    print("tersimpan di", out)


if __name__ == "__main__":
    main()
