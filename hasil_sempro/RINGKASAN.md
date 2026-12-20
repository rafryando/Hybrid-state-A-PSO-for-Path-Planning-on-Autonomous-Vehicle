# Hasil awal (preliminary result) untuk seminar proposal

Dijalankan 2026-12-20 di laptop pengembang (Python murni), konfigurasi `planner_tuned.yaml`
(bobot heuristik 2, h_factor 1,0, bobot W2; belum disetujui pembimbing). Semua angka di bawah berasal
dari CSV di folder ini; tabel lengkap di `tabel.md`, `tabel_global.csv`, `tabel_replan.csv`.

**Status yang perlu disebut di slide:** hasil awal, simulasi, jumlah instans kecil (10 rute global,
15 + 15 instans replan), belum uji statistik. Belum mencakup B1, B2, skenario G1–G4 dan L2–L5.

## Usulan slide

### 1. Antarmuka simulasi
Gambar: `ui/antarmuka_1_rencana.png`, `ui/antarmuka_2_replan.png`, `ui/antarmuka_3_akhir.png`.
Keterangan: simulasi live rute Simpang 3 MIPA → FMIPA; peta kampus 0,2 m, ekspansi Hybrid A*, P0, G hasil PSO,
grafik konvergensi J, kendaraan 4WID-4WIS berjalan; rintangan baru diklik → perbaikan segmen RP2.

### 2. Perencanaan global (10 pasang checkpoint G5)
Gambar: `grafik/global_J_per_rute.png` (utama), `grafik/global_waktu_per_rute.png`, contoh rute
`global/1_4_P_s0.png`.

| Metode | Berhasil | J median | Panjang median | t_global median | t_global p95 |
|---|---|---|---|---|---|
| B0 Hybrid A* | 10/10 | 0,625 | 103,0 m | 1,7 s | 3,0 s |
| B3 Hybrid A* + PSO standar | 30/30 | 0,202 | 101,6 m | 13,2 s | 26,2 s |
| P usulan (SIW + SOBL) | 30/30 | 0,202 | 101,6 m | 20,6 s | 40,7 s |

Poin:
- Semua jalur terkirim lolos validator (kinematika + poligon), tanpa fail-safe.
- PSO menurunkan J sekitar 67% dari P0 Hybrid A* di setiap rute (65–69%).
- P dan B3 belum berbeda pada set ini (J median 0,2020 vs 0,2020); P lebih lambat karena SOBL
  menambah evaluasi. Perbandingan bermakna butuh 30 seed dan uji Wilcoxon (rencana Bab 3).
- Hybrid A* cepat: pencarian ≤ 1,6 s, ekspansi ≤ 1 145. Waktu total didominasi PSO.

### 3. Perencanaan ulang lokal
Gambar: `grafik/replan_t_rep.png` (utama), contoh `replan/replan_kampus_1_4_0.png`.

| Uji | OK | t_rep median | t_rep p95 | p95 ≤ t_bud 1 s |
|---|---|---|---|---|
| Jalan lurus RP0 (ulang penuh, tanpa PSO) | 15/15 | 0,23 s | 0,37 s | ya |
| Jalan lurus RP1 (ulang penuh + PSO) | 15/15 | 0,88 s | 1,11 s | tidak |
| Jalan lurus RP2 (perbaikan segmen, usulan) | 15/15 | 0,79 s | 0,86 s | ya |
| Kampus RP2 (3 rute × 5 rintangan) | 14/15 | 0,71 s | 1,69 s | tidak |

Poin:
- Semua jalur baru yang dikirim lolos validator pada peta terbaru; satu kasus kampus berstatus HOLD (perbaikan
  gagal dalam t_bud): perencana tidak mengirim jalur, kendaraan harus berhenti lalu R8.
- t_rep RP2 sengaja memakai sisa anggaran untuk PSO segmen (R5), jadi lebih besar dari RP0.
- Di kampus p95 t_rep melewati t_bud (maks 3,0 s, kasus dengan PSO segmen).
- Ke-14 perbaikan kampus yang berhasil semuanya memuat manuver mundur singkat di dekat titik sambung k_b.

### 4. (Opsional) Rute panjang 36 → 0
Gambar: `rute_36_0/perbandingan_36_0.png`, `rute_36_0/kurvatur_36_0.png`.
36 berada di jalan buntu; rute jalan 803 m (garis lurus 117 m). B0 8,6 s; PSO 6–10 menit
(B3 dan P dijalankan bersamaan) dan jalur G bergelombang di ruas lurus.

## Temuan dan rencana tindak lanjut (untuk slide "kendala / rencana")
1. Waktu PSO naik dengan panjang rute karena J dihitung ulang pada seluruh rute tiap evaluasi.
2. Normalisasi kehalusan terhadap P0 membuat suku kehalusan lemah (jalur G bisa bergelombang).
3. Titik sambung k_b yang dipatok di jalur lama memaksa manuver mundur pada perbaikan segmen (14/14 kasus kampus).
4. t_rep di kampus belum memenuhi p95 ≤ 1 s; tenggat berbasis jam nyata membuat hasil antar-run berbeda.
5. Konfigurasi tuned (weighted A*) menunggu persetujuan pembimbing.

## Mengulang
```
python -m scripts.run_global --g5 --method B0 --seed 0 --out hasil_sempro/global
python -m scripts.run_global --g5 --method P --seed 0 --out hasil_sempro/global   (seed 0, 1, 2; juga B3)
python -m scripts.run_replan --strategy RP2 --n 5 --out hasil_sempro/replan        (juga RP0, RP1)
python -m scripts.sempro_replan_kampus --out hasil_sempro/replan
python -m scripts.run_live --snapshot hasil_sempro/ui/antarmuka.png
python -m scripts.sempro_figures
```
