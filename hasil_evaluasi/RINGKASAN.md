# Evaluasi lengkap Subbab 3.3: 470 skenario, 25.711 eksekusi

Dijalankan 2026-12-25 di container cloud (4 core, Xeon 2,3 GHz, Python murni). Semua tabel: [`tabel/tabel.md`](tabel/tabel.md).

| Tahap | Isi | Eksekusi |
|---|---|---|
| Penyetelan (30%) | ε, W1–W3, 9 konfigurasi B1, 3 konfigurasi B2 pada 78 instans G | terpisah |
| Global (70%) | 182 instans G × (B0, B1: 1; B2, B3, P: 30 seed) | 16.744 |
| Perencanaan ulang (70%) | 147 instans L × (RP0: 1; RP1, RP2: 30 seed) | 8.967 |
| Sensitivitas | metode P, 36 instans set tuning × 5 seed × 14 konfigurasi | 2.520 |

**Konfigurasi** (`configs/planner_evaluasi.yaml`) dikunci dari set tuning sebelum evaluasi: rs_radius 4 m, h_weight 2,
jarak key node 3 m, ε_S 0,1727, ε_δ 0,333, bobot W2. Konfigurasi ini **menyimpang dari Tabel 3.5 naskah dan belum disetujui
pembimbing**. Selisih W1–W3 praktis nol (κ maks 0,3311–0,3321).

## Kriteria keberhasilan

| Kriteria | Hasil | Status |
|---|---|---|
| 1. Nol pelanggaran kinematika | 0 dari 16.846 run yang mengirim jalur | terpenuhi |
| 2. d_min ≥ 0,3 m | minimum 0,3000 m; audit terpisah 965 jalur: 0,3034 m | terpenuhi |
| 3. Median J P < B0 dan B1, p < 0,05 | 0,225 vs 0,631 dan 0,615, keduanya p < 0,001 | terpenuhi, lihat temuan 2 |
| 4. p95 t_rep ≤ 1,0 s (RP2) | semua run 0,943 s; tanpa HOLD instan 1,001 s; L3 saja 1,069 s | hanya bila HOLD instan dihitung; belum diukur di laptop |
| 5. Tidak mengirim jalur yang belum lolos validator | 0 dari 6.864 run; L5 tidak mengirim jalur | terpenuhi |

## Temuan yang memengaruhi naskah

1. **SIW + SOBL tidak memperbaiki J.** P vs B3 (PSO standar): median 0,225 vs 0,224, p = 0,912, n = 151; tidak signifikan di
   setiap kelompok G1–G5. Waktu PSO metode P 1,93 kali B3. Satu-satunya tanda baik: kandidat P lebih sering lolos validator
   (78% vs 74%, p = 0,027 tanpa koreksi, uji tambahan yang tidak direncanakan).
2. **Sebagian perbandingan sudah ditentukan rancangan.** P₀ ikut menjadi kandidat, jadi J metode P tidak mungkin lebih besar dari B0
   dan SR B0, B1, B3, P pasti sama (83%). Uji P vs B0 hanya menunjukkan seberapa sering dan seberapa besar perbaikannya. Pembanding yang
   informatif adalah B1 dan B3.
3. **Persentase penurunan J_smooth terhadap B0 (98,5%) tidak boleh ditafsirkan apa adanya.** κ pada P₀ berupa tangga, jadi ∫(dκ/ds)²ds pada P₀
   berbanding lurus dengan 1/Δs (7,7; 15,4; 30,9 untuk Δs 0,1; 0,05; 0,025 m). Nilai normalisasi J ikut terpengaruh.
4. **Semua perbaikan RP2 memuat manuver mundur** (2.395 dari 2.395 run; RP0 dan RP1 9–10%). Sebabnya s_rejoin 5,14 m dihitung dari
   sampel tabrakan pertama. Pada set tuning, s_rejoin 5,14 → 10 → 15 m menurunkan run dengan mundur 100% → 64% → 16%
   ([grafik](grafik/s_rejoin.png)).
5. **RP2 belum unggul atas ulang penuh pada peta uji ini (≤ 70 m).** Tanpa HOLD: RP2 80, RP0 84, RP1 84 dari 126 instans (McNemar p = 0,25).
   RP2 lebih cepat daripada RP1 (0,785 vs 0,960 s) dan mengganti lebih sedikit jalur (38% vs 94%), tetapi RP0 jauh lebih cepat
   (0,111 s).
6. **L1 dengan d_hit 5 m selalu HOLD** pada semua strategi. Jarak k_a→k_hit = 5 − 2,0 × (0,3 + 1,0 + 0,05) = 2,30 m, tepat di ambang
   d_stop + d_margin = 2,30 m; pembulatan Δs membuatnya 2,25 m. Ini sifat parameter, bukan kegagalan algoritma.
7. **L4: rute alternatif hanya ditemukan pada 43% (RP0, RP1) dan 29% (RP2) run.** Sisanya mencapai N_max saat harus berbalik di jalan
   7–8 m. R8 yang berhasil butuh 21–33 s (median).
8. **G2 20–30% dan G3 1,7×: SR 43–67%.** Dari 31 kegagalan pencarian, 28 karena N_max dan 3 karena ruang pencarian habis. Skenario hanya disaring
   keterhubungannya, jadi sebagian mungkin memang tidak punya solusi.
9. **B2 (APSO) SR 11%.** Model geraknya menganggap robot bisa berputar di tempat; kandidatnya melanggar κ_max (71%) dan clearance (63%).
   Implementasi ini belum dicocokkan dengan teks lengkap Huang dkk. 2023.

## Batasan

- Waktu diukur dengan 3–4 proses paralel, sekitar 20% lebih lambat daripada satu proses (`tuning/kontensi.csv`). Kriteria 4 wajib diukur ulang di laptop
  pengendali saat modul kontrol berjalan.
- Waktu pada tabel sensitivitas berderau: baris W2 identik dengan dasar, tetapi t_global-nya berbeda −4,8%.
- r_m = 0,1 m menurunkan SR ke 61% (dasar 81%). Batas kemudi per primitif ikut turun ke 4,5°, di bawah 7,0° yang dibutuhkan untuk
  mengubah κ satu tingkat, jadi Hybrid A* hanya bisa berbelok lewat sambungan Reeds–Shepp.
- Skenario L sintetis, belum di peta kampus. Detail geometri ada di `docs/ASSUMPTIONS.md`.
- Tabel 6b dan `tambahan/` dibuat setelah hasil terlihat (eksploratif). Tabel lainnya mengikuti definisi yang di-commit sebelum data evaluasi ada,
  kecuali catatan kaki dan rincian p95 pada kriteria 4.

## Mengulang

```bash
python -m scripts.run_experiments --fase global --jobs 4
python -m scripts.run_experiments --fase replan --jobs 3
python -m scripts.run_experiments --fase sensitivitas --jobs 4
python -m scripts.analisis_evaluasi && python -m scripts.grafik_evaluasi
```
