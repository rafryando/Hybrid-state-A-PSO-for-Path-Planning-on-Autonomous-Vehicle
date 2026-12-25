"""Grafik dan tabel hasil awal (sempro) dari CSV di hasil_sempro/ (atau --root folder lain).

    python -m scripts.sempro_figures [--root hasil_sempro_rs4]
"""
import argparse
import glob
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

ROOT = Path("hasil_sempro")
FIG = ROOT / "grafik"
# slot kategorikal tervalidasi (dataviz references/palette.md, 3 slot pertama)
C = {"B0": "#257de0", "B3": "#f47230", "P": "#00b894"}
TXT, TXT2, GRID = "#191919", "#666666", "#e6e6e6"
plt.rcParams.update({"font.size": 11, "axes.edgecolor": TXT2, "axes.labelcolor": TXT, "xtick.color": TXT2,
                     "ytick.color": TXT2, "axes.spines.top": False, "axes.spines.right": False,
                     "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.8, "axes.axisbelow": True})


def idfmt(x, nd=2):
    return f"{x:.{nd}f}".replace(".", ",")


def global_tables():
    df = pd.concat([pd.read_csv(f) for f in glob.glob(str(ROOT / "global" / "stats_*.csv"))], ignore_index=True)
    df["J"] = np.where(df.method == "B0", df.J_P0, df.J_G)
    ok = df[df.status == "OK"]
    # per rute: median antar seed
    per = ok.groupby(["pair", "method"]).agg(J=("J", "median"), t=("t_global", "median"),
                                             L=("length", "median")).reset_index()
    pairs = sorted(df.pair.unique(), key=lambda p: tuple(map(int, p.split("-"))))
    rows = []
    for m in ("B0", "B3", "P"):
        d, o = df[df.method == m], ok[ok.method == m]
        rows.append({"Metode": m, "Run": len(d), "Berhasil": f"{len(o)}/{len(d)}",
                     "J median": idfmt(o.J.median(), 3), "J IQR": f"{idfmt(o.J.quantile(.25), 3)}–{idfmt(o.J.quantile(.75), 3)}",
                     "Panjang median (m)": idfmt(o.length.median(), 1),
                     "t_search median (s)": idfmt(o.t_search.median()), "t_PSO median (s)": idfmt(o.t_pso.median(), 1),
                     "t_global median (s)": idfmt(o.t_global.median(), 1), "t_global p95 (s)": idfmt(o.t_global.quantile(.95), 1),
                     "Fail-safe": int(o.failsafe.sum()), "Ekspansi median": int(o.expansions.median())})
    tab = pd.DataFrame(rows)
    tab.to_csv(ROOT / "tabel_global.csv", index=False)
    # penurunan J P terhadap B0 per rute
    piv = per.pivot(index="pair", columns="method", values="J")
    red = (piv["B0"] - piv["P"]) / piv["B0"] * 100
    return df, per, pairs, tab, red


def fig_global(per, pairs, red):
    fig, ax = plt.subplots(figsize=(12, 5))
    x = np.arange(len(pairs))
    wdt = 0.26
    for k, m in enumerate(("B0", "B3", "P")):
        v = per[per.method == m].set_index("pair").reindex(pairs).J.values
        ax.bar(x + (k - 1) * (wdt + 0.02), v, wdt, color=C[m], label={"B0": "B0 Hybrid A* (P0)", "B3": "B3 Hybrid A* + PSO standar",
                                                                       "P": "P usulan (SIW + SOBL)"}[m])
    ax.set_xticks(x, [p.replace("-", " → ") for p in pairs])
    ax.set_xlabel("pasangan checkpoint G5")
    ax.set_ylabel("J (Pers. 3.4, lebih kecil lebih baik)")
    ax.set_title(f"Fungsi objektif per rute (median 3 seed). P menurunkan J rata-rata {idfmt(red.mean(), 0)}% dari B0",
                 fontsize=12, color=TXT, loc="left")
    ax.legend(frameon=False, ncol=3, loc="upper center", bbox_to_anchor=(0.5, -0.16))
    ax.grid(axis="x", visible=False)
    fig.savefig(FIG / "global_J_per_rute.png", dpi=200, bbox_inches="tight")
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(12, 5))
    for k, m in enumerate(("B0", "B3", "P")):
        v = per[per.method == m].set_index("pair").reindex(pairs).t.values
        ax.plot(x + (k - 1) * 0.18, v, "o", ms=9, color=C[m], mec="white", mew=1.5, label=m)
    ax.set_yscale("log")
    ax.set_xticks(x, [p.replace("-", " → ") for p in pairs])
    ax.set_xlabel("pasangan checkpoint G5")
    ax.set_ylabel("t_global (s, skala log)")
    ax.set_title("Waktu perencanaan global per rute (median 3 seed)", fontsize=12, color=TXT, loc="left")
    ax.legend(frameon=False, ncol=3, loc="upper center", bbox_to_anchor=(0.5, -0.16))
    ax.grid(axis="x", visible=False)
    fig.savefig(FIG / "global_waktu_per_rute.png", dpi=200, bbox_inches="tight")
    plt.close(fig)


def replan_tables():
    parts = []
    for f in glob.glob(str(ROOT / "replan" / "trep_*.csv")):
        d = pd.read_csv(f)
        d["uji"] = "jalan lurus " + Path(f).stem.split("_")[1]
        parts.append(d)
    for f in glob.glob(str(ROOT / "replan" / "replan_kampus_RP2_*.csv")):
        d = pd.read_csv(f)
        d["uji"] = "kampus RP2"
        parts.append(d)
    df = pd.concat(parts, ignore_index=True)
    rows = []
    order = [u for u in ("jalan lurus RP0", "jalan lurus RP1", "jalan lurus RP2", "kampus RP2") if u in set(df.uji)]
    for u in order:
        d = df[df.uji == u]
        rows.append({"Uji": u, "Instans": len(d), "OK": f"{(d.status == 'OK').sum()}/{len(d)}",
                     "HOLD": int((d.status == "HOLD").sum()), "t_rep median (s)": idfmt(d.t_rep.median(), 3),
                     "t_rep p95 (s)": idfmt(d.t_rep.quantile(.95), 3), "t_rep maks (s)": idfmt(d.t_rep.max(), 3),
                     "p95 ≤ t_bud 1 s": "ya" if d.t_rep.quantile(.95) <= 1.0 else "tidak"})
    tab = pd.DataFrame(rows)
    tab.to_csv(ROOT / "tabel_replan.csv", index=False)
    return df, order, tab


def fig_replan(df, order):
    fig, ax = plt.subplots(figsize=(10, 4.8))
    rng = np.random.default_rng(0)
    for k, u in enumerate(order):
        d = df[df.uji == u]
        jit = rng.uniform(-0.15, 0.15, len(d))
        okm = (d.status == "OK").values
        ax.plot(k + jit[okm], d.t_rep.values[okm], "o", ms=8, color="#257de0", mec="white", mew=1.2,
                label="OK (jalur baru dikirim)" if k == 0 else None)
        ax.plot(k + jit[~okm], d.t_rep.values[~okm], "o", ms=8, mfc="white", mec="#ec4647", mew=1.8,
                label="HOLD" if k == 0 else None)
        p95 = d.t_rep.quantile(.95)
        ax.plot([k - 0.28, k + 0.28], [p95, p95], c=TXT, lw=2)
        ax.annotate(f"p95 {idfmt(p95)} s\nOK {okm.sum()}/{len(d)}", (k + 0.3, p95), fontsize=9, color=TXT, va="center")
    ax.axhline(1.0, c=TXT2, ls="--", lw=1.2)
    ax.annotate("t_bud = 1,0 s", (len(order) - 0.5, 1.0), xytext=(0, 4), textcoords="offset points", ha="right",
                fontsize=9, color=TXT2)
    ax.set_xticks(range(len(order)), order)
    ax.set_xlim(-0.5, len(order) - 0.1)
    ax.set_ylabel("t_rep (s), R1–R6")
    ax.set_title("Waktu perencanaan ulang lokal per instans", fontsize=12, color=TXT, loc="left")
    ax.legend(frameon=False, ncol=2, loc="upper center", bbox_to_anchor=(0.5, -0.1))
    ax.grid(axis="x", visible=False)
    fig.savefig(FIG / "replan_t_rep.png", dpi=200, bbox_inches="tight")
    plt.close(fig)


def md_table(tab):
    cols = list(tab.columns)
    lines = ["| " + " | ".join(cols) + " |", "|" + "---|" * len(cols)]
    lines += ["| " + " | ".join(str(v) for v in r) + " |" for r in tab.values]
    return "\n".join(lines)


def main():
    global ROOT, FIG
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default="hasil_sempro")
    ROOT = Path(ap.parse_args().root)
    FIG = ROOT / "grafik"
    FIG.mkdir(parents=True, exist_ok=True)
    df, per, pairs, tg, red = global_tables()
    fig_global(per, pairs, red)
    rdf, order, tr = replan_tables()
    fig_replan(rdf, order)
    (ROOT / "tabel.md").write_text("## Global (G5, 10 pasang)\n\n" + md_table(tg) +
                                   f"\n\nPenurunan J metode P terhadap B0 per rute: rata-rata {idfmt(red.mean(), 1)}%, "
                                   f"rentang {idfmt(red.min(), 1)}–{idfmt(red.max(), 1)}%.\n\n"
                                   "## Perencanaan ulang lokal\n\n" + md_table(tr) + "\n", encoding="utf-8")
    print(tg.to_string(index=False))
    print(tr.to_string(index=False))
    print("penurunan J P vs B0 (%):", red.round(1).to_dict())


if __name__ == "__main__":
    main()
