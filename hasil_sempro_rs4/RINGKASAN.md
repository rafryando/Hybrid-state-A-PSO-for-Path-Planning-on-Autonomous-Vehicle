# Hasil awal, konfigurasi baru (radius sambungan 4 m)

Dijalankan 2026-12-25 di container cloud (4 core, Xeon 2,3 GHz, Python murni). Folder `hasil_sempro/` (konfigurasi lama,
laptop) tidak diubah. Konfigurasi `planner_tuned.yaml`: rs_radius 4,0 m, jarak key node 3 m, ε_S 0,1987, ε_δ 0,3771, bobot W1.
**Belum disetujui pembimbing.** Jumlah instans kecil; G5 dipakai untuk tuning ε/bobot dan juga untuk hasil ini, jadi
bukan hasil evaluasi.

**Jangan menggabungkan J dari folder ini dengan `hasil_sempro/`.** Bobot (W1 vs W2), ε, dan P0 penormal berbeda. Waktu juga
tidak sebanding karena mesinnya berbeda. Perbandingan yang sah ada di bagian 3.

## 1. ε dan bobot (`tuning/`)

| Set | κ maks median | Panjang/P0 | Clearance rata-rata |
|---|---|---|---|
| W1 (dipilih) | 0,234 | 1,000 | 1,884 m |
| W2 | 0,243 | 1,001 | 1,884 m |
| W3 | 0,258 | 1,000 | 1,864 m |

W1 dipilih dengan kriteria di `docs/ASSUMPTIONS.md` (κ maks terkecil bila panjang dan clearance beda < 1%; W3 beda 1,1%).
Selisih W1–W2 tidak signifikan (Wilcoxon p = 0,57, n = 10 rute).

## 2. Hasil dengan konfigurasi baru

Global G5 (`tabel.md`, `grafik/`):

| Metode | Berhasil | J median | Panjang median | t_global median | t_global p95 |
|---|---|---|---|---|---|
| B0 | 10/10 | 0,765 | 103,1 m | 0,2 s | 0,3 s |
| B3 | 30/30 | 0,254 | 103,5 m | 3,5 s | 14,1 s |
| P | 30/30 | 0,254 | 103,4 m | 8,5 s | 25,0 s |

- P menurunkan J rata-rata 66,5% dari B0. Tidak ada fail-safe.
- P vs B3 per rute: P lebih kecil di 7, lebih besar di 1, sama di 2; rata-rata 0,6% lebih kecil (p = 0,023, belum
  dikoreksi Holm), dengan waktu sekitar 2×. Pada konfigurasi lama tidak ada beda (p = 0,63).

Replan (1 kali jalan, tanpa proses lain):

| Uji | OK | t_rep median | t_rep p95 | t_rep maks |
|---|---|---|---|---|
| Jalan lurus RP0 | 15/15 | 0,054 s | 0,062 s | 0,064 s |
| Jalan lurus RP1 | 15/15 | 0,985 s | 0,997 s | 1,002 s |
| Jalan lurus RP2 | 15/15 | 0,478 s | 0,895 s | 0,908 s |
| Kampus RP2 | 15/15 | 0,526 s | 0,922 s | 0,928 s |

Semua 15 perbaikan kampus masih memuat manuver mundur. Kriteria p95 ≤ 1 s harus diukur ulang di laptop pengendali.

## 3. Konfigurasi lama vs baru, mesin yang sama (`perbandingan/`)

Konfigurasi lama (commit e9705de) dijalankan ulang di container yang sama (`pembanding_config_lama/`). "J bersama" = bobot W1,
dinormalisasi P0 konfigurasi lama. Median antar 10 rute G5, metode P:

| | Lama | Baru | Rute turun / naik |
|---|---|---|---|
| J bersama | 0,2520 | 0,2533 | 0 / 6 |
| J_smooth (m⁻³) | 0,021 | 0,045 | 1 / 8 |
| Panjang (m) | 101,3 | 103,1 | 3 / 7 |
| κ maks (1/m) | 0,198 | 0,232 | 4 / 6 |
| t_global (s) | 5,9 | 8,5 | 0 / 10 |

(turun/naik: beda > 0,001; tanpa ambang, J bersama naik di 10/10 rute, p = 0,002, rata-rata +1,5%)

Rute 36 → 0 (seed 1), metode P: J_smooth 1,46 → 2,27, waktu 189 → 336 s, panjang 805,4 → 803,5 m.
Replan RP2 p95: jalan lurus 0,71 → 0,90 s, kampus 0,82 → 0,92 s.

**Kesimpulan:** di rute kampus yang lapang, konfigurasi baru sedikit lebih buruk dan lebih lambat. Keuntungannya hanya terlihat
di peta sempit (fail-safe 46 → 11 dari 81, `docs/tuning.md` bagian 5).

## 4. Catatan

- `ui/`: diambil di Linux; beberapa simbol (κ, →) hilang. Untuk slide, ambil ulang di laptop.
- Waktu global diukur dengan 3 proses paralel di 4 core (lama dan baru diselang-seling), jadi hanya perbandingan relatifnya yang
  dipakai. Uji replan dijalankan sendirian.
- Perbaikan replan kampus terhadap `hasil_sempro/` (14/15, p95 1,69 s) bukan karena konfigurasi baru: konfigurasi lama di
  container ini juga 15/15 dengan p95 0,82 s.
- Konfigurasi lama di container vs laptop: J_G beda paling besar 0,0044; ekspansi berbeda di rute 29-31, 1-16, 31-0.

## 5. Mengulang

Hasil ini memakai config `tuned`, yang bukan lagi default sejak 2026-12-26: set dulu `HAPSO_PLANNER=tuned`. Bagian `replan` config itu juga
sudah berubah, jadi untuk hasil perencanaan ulang yang sama jalankan di commit `784f2f4`.

```
python -m scripts.tune_objective --search '{"h_weight": 2.0, "h_factor": 1.0, "rs_radius": 4.0}' --pso '{"node_spacing_max": 3.0}' --jobs 4 --out hasil_sempro_rs4/tuning
python -m scripts.run_global --g5 --method B0 --seed 0 --out hasil_sempro_rs4/global      (P dan B3: seed 0, 1, 2)
python -m scripts.run_global --pairs 36-0 --method P --seed 1 --out hasil_sempro_rs4/rute_36_0      (juga B0, B3)
python -m scripts.run_replan --strategy RP2 --n 5 --out hasil_sempro_rs4/replan      (juga RP0, RP1)
python -m scripts.sempro_replan_kampus --out hasil_sempro_rs4/replan
python -m scripts.run_live --snapshot hasil_sempro_rs4/ui/antarmuka.png
python -m scripts.sempro_figures --root hasil_sempro_rs4
python -m scripts.sempro_bandingkan --lama <keluaran run_global di commit e9705de> --baru hasil_sempro_rs4
```
