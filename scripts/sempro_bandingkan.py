"""Bandingkan hasil sempro konfigurasi lama vs baru dengan metrik mentah, dan gambar rute 36 -> 0.

    python -m scripts.sempro_bandingkan --lama <folder keluaran konfigurasi lama> --baru hasil_sempro_rs4
J tiap folder tidak sebanding (bobot, epsilon, dan P0 penormal berbeda), jadi yang dibandingkan adalah panjang,
clearance, J_smooth, J_steering, kappa maks, henti, dan "J bersama": bobot config tuned, dinormalisasi P0 (B0)
konfigurasi LAMA rute yang sama. Membaca jalur CSV per run (tidak di-commit). Keluaran: <baru>/perbandingan/.
"""
import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

from hapso.env.campus import load_campus  # noqa: E402
from hapso.optim.objective import Components, Normalizer, block_components  # noqa: E402
from hapso.params import load_params, planner_config_path  # noqa: E402

C = {"B0": "#666666", "B3": "#2f6db5", "P": "#2e8b57"}


def components(d, P, gm):
    """Suku J dari CSV jalur, per blok mode (sama dengan path_components)."""
    e = np.r_[0, np.flatnonzero(np.diff(pd.factorize(d.mu)[0]) != 0) + 1, len(d)]
    tot = None
    for a, b in zip(e[:-1], e[1:]):
        if b - a < 2:
            continue
        c = block_components(*(d[k].values[a:b] for k in ("x", "y", "kappa", "theta")), P, gm, True)
        tot = c if tot is None else tot + c
    return Components(*(float(getattr(tot, f)) for f in tot.__dataclass_fields__))


def collect(root, sub, P, gm):
    rows = {}
    st = pd.concat([pd.read_csv(f) for f in sorted((root / sub).glob("stats_*.csv"))], ignore_index=True)
    for r in st.itertuples():
        f = root / sub / f"{r.pair.replace('-', '_')}_{r.method}_s{r.seed}.csv"
        row = {"status": r.status, "failsafe": bool(r.failsafe), "t_global": r.t_global, "ekspansi": r.expansions}
        if f.exists():
            d = pd.read_csv(f)
            c = components(d, P, gm)
            row.update(c=c, panjang=c.length, J_smooth=c.smooth, J_steer=c.steer, kappa_maks=float(d.kappa.abs().max()),
                       henti=int(d.stop.astype(int).iloc[:-1].sum()),
                       suku_clearance=c.clear / (c.n * P.env.d_safe ** 2))
        rows[(r.pair, r.method, r.seed)] = row
    return rows


def compare(old, new, P):
    out = []
    for name, R in (("lama", old), ("baru", new)):
        for (pair, m, s), r in R.items():
            r = dict(r)
            c = r.pop("c", None)
            ref = next((v["c"] for k, v in old.items() if k[0] == pair and k[1] == "B0" and "c" in v), None)
            if c is not None and ref is not None:
                n = Normalizer(ref.length, ref.smooth, ref.steer, P.env.d_safe, P.pso.eps_S, P.pso.eps_delta,
                               dict(P.pso.weights))
                r["J_bersama"] = float(n.J(c))
            out.append({"config": name, "rute": pair, "metode": m, "seed": s, **r})
    return pd.DataFrame(out)


def fig_route(root, P, gm, cps, out):
    paths = {m: pd.read_csv(next((root / "rute_36_0").glob(f"36_0_{m}_s*.csv"))) for m in ("B0", "B3", "P")}
    h, w = gm.shape
    ext = (gm.origin[0], gm.origin[0] + w * gm.resolution, gm.origin[1], gm.origin[1] + h * gm.resolution)
    A, B = cps[36], cps[0]
    fig = plt.figure(figsize=(15, 10))
    gs = fig.add_gridspec(2, 3, height_ratios=(1.6, 1))
    zooms = [("awal / jalan buntu 36", (-149, 207)), ("belokan dekat 38", (-333, 209)), ("belokan dekat 45", (-31, 122))]
    axes = [(fig.add_subplot(gs[0, :]), None)] + [(fig.add_subplot(gs[1, k]), z) for k, z in enumerate(zooms)]
    for ax, z in axes:
        ax.imshow(gm.grid != 0, cmap="Greys", origin="lower", extent=ext, vmin=0, vmax=1.8)
        for m, d in paths.items():
            ax.plot(d.x, d.y, "--" if m == "B0" else "-", c=C[m], lw=1.2 if m == "B0" else 1.6,
                    label=f"{m} ({d.s.iloc[-1]:.1f} m)")
        b = paths["B0"][paths["B0"].stop.astype(int) == 1]
        ax.plot(b.x, b.y, "o", c="#c0392b", ms=5, label="tanda henti B0")
        if z is None:
            ax.plot(A.x, A.y, "s", c="#2ca02c", ms=9, label=f"awal (36 {A.name})")
            ax.plot(B.x, B.y, "*", c="#d62728", ms=15, label=f"tujuan (0 {B.name})")
            ax.set_xlim(min(d.x.min() for d in paths.values()) - 30, max(d.x.max() for d in paths.values()) + 30)
            ax.set_ylim(min(d.y.min() for d in paths.values()) - 30, max(d.y.max() for d in paths.values()) + 30)
            ax.legend(loc="upper left", bbox_to_anchor=(1.0, 1.0), fontsize=9)
            ax.set_title("Rute 36 → 0: jalur terkirim tiap metode")
        else:
            ax.set_xlim(z[1][0] - 14, z[1][0] + 14)
            ax.set_ylim(z[1][1] - 14, z[1][1] + 14)
            ax.set_title(z[0], fontsize=10)
        ax.set_aspect("equal")
    fig.savefig(out / "perbandingan_36_0.png", dpi=110, bbox_inches="tight")
    plt.close(fig)
    fig, ax = plt.subplots(figsize=(14, 3.4))
    for m, d in paths.items():
        ax.plot(d.s, d.kappa, c=C[m], lw=0.9, alpha=0.6 if m == "B0" else 1, label=m)
    for v in (-P.kappa_max, P.kappa_max):
        ax.axhline(v, c="#c0392b", lw=0.8, ls=":")
    ax.set_xlabel("s (m)")
    ax.set_ylabel("κ (1/m)")
    ax.set_title("Profil kelengkungan rute 36 → 0 (garis titik: ±κ_max)")
    ax.grid(alpha=0.3)
    ax.legend(loc="upper right")
    fig.savefig(out / "kurvatur_36_0.png", dpi=110, bbox_inches="tight")
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--lama", required=True)
    ap.add_argument("--baru", default="hasil_sempro_rs4")
    a = ap.parse_args()
    P = load_params(planner_yaml=planner_config_path("tuned"))
    gm, cps, _ = load_campus()
    gm.edt()
    lama, baru = Path(a.lama), Path(a.baru)
    out = baru / "perbandingan"
    out.mkdir(parents=True, exist_ok=True)
    T = pd.concat([compare(collect(lama, s, P, gm), collect(baru, s, P, gm), P).assign(set=s)
                   for s in ("global", "rute_36_0")], ignore_index=True)
    T.round(5).to_csv(out / "per_run.csv", index=False)
    cols = ["J_bersama", "panjang", "suku_clearance", "J_smooth", "J_steer", "kappa_maks", "henti", "t_global", "ekspansi"]
    # median antar seed per rute, lalu median antar rute
    per = T.groupby(["set", "metode", "config", "rute"])[cols].median()
    tab = per.groupby(["set", "metode", "config"]).median().round(4)
    n = T.groupby(["set", "metode", "config"]).agg(run=("status", "size"), ok=("status", lambda s: int((s == "OK").sum())),
                                                   failsafe=("failsafe", "sum"))
    tab = n.join(tab)
    tab.to_csv(out / "ringkasan.csv")
    pd.set_option("display.width", 220, "display.max_columns", 30)
    print(tab)
    g = per.loc["global"]
    for m in ("B0", "B3", "P"):
        d = g.loc[m, "baru"] - g.loc[m, "lama"]
        print(m, {c: f"turun {(d[c] < -1e-3).sum()}/naik {(d[c] > 1e-3).sum()}" for c in cols if c != "ekspansi"})
    fig_route(baru, P, gm, cps, baru / "rute_36_0")


if __name__ == "__main__":
    main()
