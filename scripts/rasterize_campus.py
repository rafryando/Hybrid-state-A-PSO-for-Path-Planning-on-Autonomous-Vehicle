"""Rasterisasi ulang peta kampus 0.5 m -> 0.2 m, simpan data/campus_0p2.npz, laporkan ukuran."""
import time

from hapso.env.campus import DEFAULT_NPZ, build_campus_map, save_npz

if __name__ == "__main__":
    t0 = time.perf_counter()
    gm, cps, _ = build_campus_map(0.2)
    t1 = time.perf_counter()
    save_npz(gm)
    h, w = gm.shape
    print(f"grid {w} x {h} sel ({w * h / 1e6:.1f} juta), {gm.grid.nbytes / 1e6:.0f} MB int8, "
          f"bebas {100 * (gm.grid == 0).mean():.1f}%, rasterisasi {t1 - t0:.1f} s")
    t2 = time.perf_counter()
    gm.edt()
    print(f"EDT penuh {time.perf_counter() - t2:.1f} s, {gm.edt().nbytes / 1e6:.0f} MB float32")
    print(f"tersimpan: {DEFAULT_NPZ}")
