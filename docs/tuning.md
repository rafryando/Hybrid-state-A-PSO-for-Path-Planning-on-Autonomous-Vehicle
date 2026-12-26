# Tuning parameter (set tuning)

Dijalankan 2026-12-20 di laptop pengembang (Python murni, tanpa numba). Data mentah di `out/tuning/`
(`sweep_*.csv`, `ringkasan.csv`, `bobot.csv`, `epsilon.json`). Ulangi dengan:

```
python -m scripts.tune --configs base w2 w2+hf1.0 --out out/tuning/hasil.csv
python -m scripts.tune_objective --search '{"h_weight": 2.0, "h_factor": 1.0}' --seeds 0 1
```

## Set tuning

- G: 10 pasang checkpoint G5 (`scripts/run_global.G5_PAIRS`) + koridor L lebar 6 m belok 90°.
  Batas waktu 30 s per instans.
- L: 10 instans L1 pada jalan lurus 12 m (d_hit 10 dan 15 m, offset lateral ±1.5 m, radius 0.3–1.0 m),
  strategi RP2, t_bud 1.0 s, pose kendaraan ditahan (hanya mengukur perencana).
- Pasangan G5 untuk evaluasi akhir harus berbeda dari pasangan ini (Subbab 3.3).

## 1. Parameter Hybrid A* (satu faktor, lalu kombinasi)

| Konfigurasi | G berhasil | t median G (s) | ekspansi median | panjang/base median (maks) | L berhasil | t_rep p95 (s) |
|---|---|---|---|---|---|---|
| base (naskah rev14) | 7/11 | 4.11 | 3680 | 1.000 (1.000) | 1/10 | 1.04 |
| h_weight 1.5 | 10/11 | 0.33 | 290 | 1.000 (1.076) | 6/10 | 1.02 |
| h_weight 2 | 10/11 | 0.38 | 310 | 1.000 (1.067) | 10/10 | 0.67 |
| h_weight 3 | 10/11 | 0.38 | 250 | 1.000 (1.048) | 10/10 | 0.64 |
| h_factor 1.0 | 9/11 | 0.87 | 220 | 1.000 (1.022) | 3/10 | 1.02 |
| kunci tanpa κ | 7/11 | 1.18 | 1170 | 1.000 (1.008) | 3/10 | 1.03 |
| Δθ 7.5° | 7/11 | 2.00 | 2720 | 1.000 (1.006) | 1/10 | 1.03 |
| Δθ 10° | 7/11 | 9.24 | 9950 | 1.000 (1.005) | 1/10 | 1.03 |
| N_a 5 | 7/11 | 3.02 | 2825 | 1.000 (1.000) | 1/10 | 1.02 |
| N_a 2 | 6/11 | 3.39 | 2888 | 1.000 (1.000) | 0/10 | 1.04 |
| λ_θ 0.5 | 7/11 | 3.33 | 4470 | 1.000 (1.002) | 1/10 | 1.03 |
| λ_θ 2 | 7/11 | 4.03 | 5260 | 1.000 (1.003) | 1/10 | 1.02 |
| **h_weight 2 + h_factor 1.0** | **11/11** | **0.19** | **250** | 1.000 (1.061) | **10/10** | **0.79** |
| h_weight 2 + kunci tanpa κ | 11/11 | 0.29 | 370 | 1.000 (1.072) | 10/10 | 1.16 |
| h_weight 2 + Δθ 7.5° | 10/11 | 0.39 | 310 | 1.000 (1.066) | 10/10 | 0.79 |
| h_weight 2 + N_a 5 | 10/11 | 0.34 | 310 | 1.000 (1.067) | 10/10 | 0.85 |
| h_weight 2.2 | 10/11 | 0.28 | 320 | 1.000 (1.064) | 10/10 | 0.81 |
| h_weight 2.5 | 10/11 | 0.29 | 300 | 1.000 (1.055) | 10/10 | 0.81 |

Panjang/base dihitung pada instans yang berhasil di kedua konfigurasi (n = 7). Semua jalur lolos validator.
Faktor yang menentukan adalah bobot heuristik; Δθ, N_a, λ_θ, dan kunci tanpa κ hampir tidak berpengaruh.
Rute 31→0 hanya selesai bila h_factor 1.0 juga dipakai.

**Dipilih: h_weight 2.0, h_factor 1.0** (`configs/planner_tuned.yaml`, **default aplikasi 2026-12-20 s.d. 2026-12-26** atas keputusan user, sekarang `planner_final.yaml` dengan nilai yang sama untuk parameter ini; angka naskah tetap tersedia lewat `--config rev14`). Ini menyimpang dari naskah
(Tabel 3.5: h_h × 0.92, tanpa bobot heuristik). Konsekuensi: P0 tidak lagi dijamin optimal; biaya P0
paling buruk 2× optimal (batas weighted A*), terukur paling buruk +6.1% panjang pada set tuning,
dan P0 kemudian dihaluskan PSO.

## 2. ε (Subbab 2.8: 1% median nilai bukan nol pada P0 set tuning)

P0 dari 10/10 pasang G5 (konfigurasi terpilih): median J_smooth 21.69 m⁻³, median J_steering 41.36 rad²/m.
**ε_S = 0.2169 m⁻³, ε_δ = 0.4136 rad²/m.** Ditulis ke `planner_rev14.yaml` dan `planner_tuned.yaml`
(menggantikan nilai sementara 10⁻³).

## 3. Set bobot (metode P, 10 rute × 2 seed)

| Set | berhasil | panjang/P0 | d_min (m) | d rata-rata (m) | J_smooth/P0 | J_steer/P0 | κ maks (1/m) |
|---|---|---|---|---|---|---|---|
| W1 | 20/20 | 0.994 | 0.410 | 1.901 | 0.002 | 0.002 | 0.213 |
| W2 | 20/20 | 0.995 | 0.410 | 1.916 | 0.002 | 0.002 | 0.205 |
| W3 | 20/20 | 0.994 | 0.410 | 1.920 | 0.002 | 0.002 | 0.238 |

Perbedaan antarset < 1% kecuali κ maks. Naskah tidak menyebut kriteria pemilihan; **W2 dipilih** karena
κ maks terkecil dengan panjang dan clearance setara. d_min sama karena ditentukan titik awal/tujuan
yang dibekukan.

## 4. Verifikasi dengan konfigurasi terpilih

- G5 10 pasang, metode P seed 1 (`run_global --g5 --config tuned`): berhasil 10/10 (rev14: 6/10),
  t_global median 16.5 s, p95 30.4 s. Waktu kini didominasi PSO (Python murni).
- L1 RP2 15 instans d_hit 5/10/15 m (`run_replan --config tuned`): OK 15/15 (rev14: 2/15),
  t_rep median 0.78 s, p95 0.86 s ≤ t_bud 1.0 s.

## Perubahan implementasi yang ikut (bukan angka naskah)

- R5: tenggat PSO segmen = tenggat R4 − 2 × waktu validasi kandidat P0, agar validasi G selesai dalam t_bud.

## 5. Radius sambungan Reeds–Shepp dan jarak key node (2026-12-25)

Masalah: di peta sempit jalur PSO sering melanggar κ_max, sehingga yang dikirim P0 (fail-safe). Pada rute yang
gagal, median blok terburuk P0 seluruhnya busur κ_max. Pencarian perbaikan memakai instans sintetis 0–19,
pengujian memakai instans 20–49 (`python -m scripts.eksp_radius_rs`, data di `hasil_eksperimen/radius_rs/`).
Satu seed, batas 40 000 ekspansi, J dinormalisasi P0 konfigurasi lama.

| Peta sempit (n = 81) | R_min, node 5 m | 4 m, node 5 m | 4 m, node 3 m |
|---|---|---|---|
| Jalur PSO terpakai | 35 | 51 | 70 |
| Fail-safe | 46 | 30 | 11 |
| J rata-rata | 0.458 | 0.360 | 0.278 |
| Ganti mode rata-rata | 0.79 | 1.05 | 1.05 |

G5 (10 rute): PSO terpakai 10/10 di semua konfigurasi; J rata-rata 0.203 → 0.207, t rata-rata 5.9 → 11.7 s.
Replan RP2 (30 kasus kampus + 15 jalan lurus, container cloud): 45/45 OK sebelum dan sesudah; p95 t_rep per
kelompok 0.88–0.94 s sebelum, 0.83–0.94 s sesudah. Waktu belum diukur di laptop pengendali.

**Dipilih: rs_radius 4.0, node_spacing_max 3.0** di `configs/planner_tuned.yaml` (keputusan user 2026-12-25, belum
disetujui pembimbing). Berlaku untuk semua metode berbasis Hybrid A*. ε dan bobot dihitung ulang: **ε_S = 0.1987,
ε_δ = 0.3771, W1** (menggantikan bagian 2 dan 3 untuk config tuned; selisih W1–W2 tidak signifikan, p = 0.57).
Hasil awal dengan konfigurasi ini: `hasil_sempro_rs4/RINGKASAN.md`. Hasil di `hasil_sempro/` serta `hasil_eksperimen/{tanpa_validator,kendala_kemudi,tiga_opsi}` dibuat dengan konfigurasi sebelum perubahan ini
(commit e9705de); jalankan ulang di commit itu untuk mereproduksi.
