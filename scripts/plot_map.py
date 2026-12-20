"""Gambar peta 0.2 m dan checkpoint, berdampingan dengan peta 0.5 m."""
import argparse

import matplotlib.pyplot as plt
import numpy as np

from hapso.env.campus import LEGACY_NODES, LEGACY_PGM, load_campus, load_nodes, read_pgm

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="out/peta_0p2.png")
    ap.add_argument("--no-show", action="store_true")
    a = ap.parse_args()
    gm, cps, meta = load_campus()
    m = meta["map"]
    old = read_pgm(LEGACY_PGM)[::-1]
    fig, axs = plt.subplots(1, 2, figsize=(14, 9), sharex=True, sharey=True)
    ext_old = (m["origin_x"], m["origin_x"] + old.shape[1] * m["resolution"],
               m["origin_y"], m["origin_y"] + old.shape[0] * m["resolution"])
    h, w = gm.shape
    ext_new = (gm.origin[0], gm.origin[0] + w * gm.resolution, gm.origin[1], gm.origin[1] + h * gm.resolution)
    axs[0].imshow(old, cmap="gray", origin="lower", extent=ext_old)
    axs[0].set_title("Peta lama 0.5 m")
    axs[1].imshow(gm.grid[::2, ::2] == 0, cmap="gray", origin="lower", extent=ext_new)
    axs[1].set_title("Rasterisasi ulang 0.2 m (ditampilkan tiap 2 sel)")
    for ax in axs:
        ax.scatter([c.x for c in cps], [c.y for c in cps], s=12, c="tab:red")
        for c in cps:
            ax.annotate(str(c.id), (c.x, c.y), fontsize=7, color="tab:red")
        ax.set_xlabel("x (m)")
    axs[0].set_ylabel("y (m)")
    from pathlib import Path
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(a.out, dpi=130, bbox_inches="tight")
    print("tersimpan:", a.out)
    if not a.no_show:
        plt.show()
