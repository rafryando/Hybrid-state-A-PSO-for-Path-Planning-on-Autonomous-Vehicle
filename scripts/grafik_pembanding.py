"""Grafik perbandingan P, B4, B5, dan RP3 (PNG 200 dpi).   python -m scripts.grafik_pembanding"""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from hapso.baselines import astar_pso, b2_apso, b5_fd_dwa
from hapso.experiments import runner as R
from hapso.experiments import scenarios as S
from hapso.planner import plan
from scripts.analisis_pembanding import R0, load_global, load_replan
from scripts.grafik_evaluasi import AQUA, BLUE, INK, NAMES, ORANGE, pct_bars


def contoh(f):
    """Instans evaluasi pertama (urut id) yang berhasil di P pada G2 20%, G3 2.0x, G4, G5: jalur P, B4, B5. Garis putus-putus = ditolak validator atau tidak sampai."""
    P, base = R.params("pembanding"), R.baseline_config("pembanding")
    d = load_global()
    ada = set(d[(d.method == "P") & (d.seed == 0) & d.ok].id)
    ev = sorted((s for s in S.load(split="evaluasi") if s["id"] in ada), key=lambda s: s["id"])
    pick = [next(s for s in ev if s["group"] == g and (v is None or s["variation"] == v)) for g, v in (("G2", "20%"), ("G3", "2.0x"), ("G4", None), ("G5", None))]
    fig, ax = plt.subplots(1, 4, figsize=(15, 4.6))
    for a, sc in zip(ax, pick):
        gm, s, g, _ = S.instance(sc, P)
        rs = {"P": plan(P, gm, s, g, method="P", seed=0), "B5": b5_fd_dwa.run(P, gm, s, g, b5_fd_dwa.config(base["b5"]))}
        A = b2_apso.prepare(P, gm, s, g)
        rs["B4"] = astar_pso.run(P, gm, s, g, A, 0)
        h, w = gm.shape
        ox, oy = gm.origin
        a.imshow(gm.grid != 0, origin="lower", extent=(ox, ox + w * gm.resolution, oy, oy + h * gm.resolution), cmap="Greys", vmin=0, vmax=2.6)
        for m, c, lw in (("B4", ORANGE, 2), ("B5", AQUA, 2), ("P", BLUE, 2)):
            q = rs[m].path if rs[m].path is not None else rs[m].g
            a.plot(q.x, q.y, color=c, lw=lw, ls="-" if rs[m].status == "OK" else (0, (3, 2)), label=NAMES[m])
        for p, lab in ((s, "awal"), (g, "tujuan")):
            a.annotate("", (p[0] + 2.2 * np.cos(p[2]), p[1] + 2.2 * np.sin(p[2])), p[:2], arrowprops={"arrowstyle": "-|>", "color": INK, "lw": 1.5})
            a.annotate(lab, p[:2], (4, -11), textcoords="offset points", fontsize=8)
        xs, ys = np.concatenate([[s[0], g[0]], rs["P"].g.x, rs["B4"].g.x]), np.concatenate([[s[1], g[1]], rs["P"].g.y, rs["B4"].g.y])
        c, half = (np.mean([xs.min(), xs.max()]), np.mean([ys.min(), ys.max()])), max(np.ptp(xs), np.ptp(ys)) / 2 + 4
        a.set(xlim=(c[0] - half, c[0] + half), ylim=(c[1] - half, c[1] + half), title=sc["id"], aspect="equal")
        a.grid(False)
    ax[0].legend(loc="upper center", bbox_to_anchor=(2.3, -0.08), ncol=3, frameon=False, fontsize=9)
    fig.suptitle("Contoh jalur (instans evaluasi pertama yang berhasil di P); garis putus-putus = ditolak validator", x=0.125, y=0.97, ha="left", fontsize=11, fontweight="bold")
    fig.savefig(f, dpi=200, bbox_inches="tight")
    plt.close(fig)


def main():
    out = R0 / "grafik"
    out.mkdir(parents=True, exist_ok=True)
    d, r = load_global(), load_replan()
    SR = d.groupby(["var", "method"]).ok.mean().to_dict()
    pct_bars(SR, sorted(d["var"].unique()), ["B4", "B2", "B5", "P"], "P", "Tingkat keberhasilan perencanaan global (%)", "SR (%)", out / "1_sr_global.png")
    r["var"] = r.group + " " + r.variation.astype(str)
    k = r[r.group != "L5"]
    order = sorted(k["var"].unique(), key=lambda v: (v[:2], float(v.split()[1]) if v.startswith("L1") else 0))
    ms = ["RP0", "RP1", "RP3", "RP2"]
    pct_bars(k.groupby(["var", "method"]).ok_akhir.mean().to_dict(), order, ms, "RP2", "SR akhir perencanaan ulang, termasuk rute baru setelah berhenti (%)", "% run", out / "2_replan_sr_akhir.png")
    q = k[k.ok_rep & k.dev_lateral.notna()]
    pct_bars(q.assign(m=q.mundur.astype(float)).groupby(["var", "method"]).m.mean().to_dict(), [v for v in order if v in set(q["var"])], ms, "RP2",
             "Jalur hasil perbaikan yang memakai gerak mundur (%), lebih kecil lebih baik", "% run", out / "3_replan_mundur.png")
    contoh(out / "4_contoh_jalur.png")


if __name__ == "__main__":
    main()
