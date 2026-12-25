# Evaluasi lengkap Subbab 3.3: 470 skenario, 25.711 eksekusi

> Bagian "Kriteria" sampai "Temuan" memakai s_rejoin naskah (5,14 m). Hasil L1–L5 dengan s_rejoin 10 m ada di bagian
> **Evaluasi ulang L** di bawah dan di [`replan_sr10/tabel/tabel.md`](replan_sr10/tabel/tabel.md). Hasil terkuat untuk RP2 ada di bagian
> **Uji konfirmasi pada 126 instans L baru**.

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

## Evaluasi ulang L dengan s_rejoin 10 m

Keputusan user 2026-12-25. RP0, RP1, dan RP2 dijalankan ulang pada 147 instans yang sama (8.967 eksekusi,
`configs/planner_evaluasi_sr10.yaml`). Nilai 10 m dipilih dari set tuning, tetapi pemicunya temuan di set evaluasi, jadi evaluasi ulang ini tidak
sepenuhnya buta. Belum disetujui pembimbing.

| Ukuran (L1–L4) | RP2 5,14 m | RP2 10 m | RP0 | RP1 |
|---|---|---|---|---|
| Instans tanpa HOLD (dari 126) | 80 | 81 | 84 | 84 |
| Perbaikan yang memuat mundur | 100% | 55% | 10% | 9% |
| Tambahan panjang median (m) | 3,44 | 1,77 | 0,73 | 0,51 |
| t_rep median, instans tanpa HOLD (s) | 0,785* | 0,772 | 0,087 | 0,963 |

RP0 dan RP1 diambil dari evaluasi ulang; median panjang dan t_rep dihitung pada instans berpasangan (n = 81). *Evaluasi pertama berjalan pada mesin
yang lebih lambat: RP0 yang sama kini 17% lebih cepat (rasio 0,83). Waktu antar evaluasi tidak boleh dibandingkan langsung.

- **Membaik:** run dengan mundur 100% → 55%, tambahan panjang turun 48%, tanda henti 3 → 2 (berpasangan n = 78, p < 0,001).
- **Tidak berubah:** jumlah instans tanpa HOLD (81 vs 80, McNemar p = 1,0). Terhadap RP0 dan RP1 (84) juga tidak berbeda signifikan (p = 0,5).
- **Kriteria 4:** p95 t_rep 0,937 s; tanpa HOLD instan 0,956 s; L3 0,979 s. Terpenuhi di container, tetapi perbaikan ini tidak bisa
  dikaitkan dengan s_rejoin karena mesinnya juga lebih cepat.
- **Koridor L2 tetap 100% mundur.** Rintangannya menutup 8,6–12,2 m jalur, jadi 10 m habis sebelum kendaraan melewatinya. Yang menentukan adalah
  sisa jarak setelah ruas tertutup (`tambahan/ruas_tertutup_ringkas.csv`, eksploratif, L1 dan L2):

| Sisa jarak setelah ruas tertutup | ≤ 2 m | 2–4 m | 4–5 m | 5–6 m |
|---|---|---|---|---|
| Instans | 21 | 9 | 21 | 12 |
| Run dengan mundur | 100% | 56% | 33% | 17% |

Rumus yang menghitung s_rejoin dari sampel tabrakan **terakhir** diuji di bagian berikut.

## Uji rumus s_rejoin dari akhir ruas tertutup (set tuning)

36 instans tuning (L1 10/15 m, L2, L3) × 3 seed, `python -m scripts.eksp_acuan_rejoin`, data di `tambahan/acuan_rejoin/`. Ruas tabrakan yang jaraknya
kurang dari s_rejoin digabung. Semua jalur terkirim lolos validator. Belum aktif di config mana pun dan belum disetujui pembimbing.

| Varian | Instans tanpa HOLD | Mundur | Mundur L2 | Tambahan panjang (m) | t_rep p95 (s) |
|---|---|---|---|---|---|
| dari awal, 5,14 m (naskah) | 33 | 100% | 100% | 3,04 | 1,009 |
| dari awal, 10 m (aktif) | 36 | 64% | 100% | 1,64 | 0,901 |
| **dari akhir, 5,14 m (terpilih menurut aturan)** | 36 | 38% | 56% | 0,96 | 0,954 |
| dari akhir, 6 m | 34 | 16% | 44% | 0,66 | 0,956 |
| dari akhir, 8 m | 33 | 15% | 33% | 0,56 | 0,980 |
| dari akhir, 10 m | 31 | 13% | 44% | 0,52 | 0,995 |
| *dari akhir, 6 m + sambung ke tujuan (tambahan)* | 36 | 16% | 44% | 0,75 | 0,965 |
| RP0 ulang penuh | 36 | 3% | 0% | 0,57 | 0,207 |
| RP1 ulang penuh + PSO | 36 | 3% | 0% | 0,39 | 1,016 |

- **Aturan pemilihan** (ditulis sebelum hasil terlihat: SR tidak turun, lalu mundur tersedikit) memilih **dari akhir, 5,14 m**: 10 instans lebih jarang mundur
  daripada 10 m dari awal, 0 lebih sering (p Holm = 0,002).
- **HOLD pada varian ≥ 6 m** seluruhnya di L3 pada rintangan kedua: titik sambung melewati ujung jalur, jadi R7 langsung HOLD walau tujuan masih bisa dicapai.
- **Varian tambahan** (`rejoin_ke_tujuan`: tujuan dicoba sebagai titik sambung sebelum HOLD) menghilangkan HOLD itu. Varian ini dirancang **setelah** hasil
  terlihat, jadi eksploratif. Terhadap "dari akhir, 5,14 m": mundur 16% vs 38% (p Holm = 0,028).
- **Terhadap RP0** (eksploratif, `uji_tambahan.csv`): varian tambahan lebih baik pada tanda henti (1 vs 3), J_smooth, deviasi lateral, dan porsi jalur diganti;
  lebih lambat (0,829 vs 0,092 s). Tambahan panjang dan laju mundur tidak berbeda signifikan (p Holm 0,74 dan 0,12), tetapi n = 36 tidak cukup untuk
  menyatakan setara. **Terhadap RP1**: lebih cepat dan mengganti lebih sedikit jalur, tetapi lebih panjang, kurang mulus, dan lebih banyak tanda henti.
- L4 dan L5 tidak diuji di sini.

## Uji konfirmasi pada 126 instans L baru

Rancangan dan aturan keputusan dikunci di commit `2235867` sebelum eksekusi ([`docs/rencana_uji_baru.md`](../docs/rencana_uji_baru.md)); skrip analisisnya tidak
diubah sesudahnya. 15.246 eksekusi, 21 instans per variasi, semua strategi berselang-seling. Semua tabel: [`uji_baru/tabel/tabel.md`](uji_baru/tabel/tabel.md).

**Keputusan menurut aturan terkunci: RP2-B** (s_rejoin 6 m dari akhir ruas tertutup, tujuan sebagai titik sambung cadangan). Belum diaktifkan di config
default dan belum disetujui pembimbing.

| Ukuran (L1 10/15 m, L2, L3; 84 instans) | RP2 10 m (aktif) | RP2-A | RP2-B | RP0 | RP1 |
|---|---|---|---|---|---|
| Run tanpa HOLD | 98% | 98% | 100% | 100% | 100% |
| Perbaikan yang memuat mundur | 58% | 28% | 16% | 7% | 8% |
| Tambahan panjang median (m) | 1,40 | 0,81 | 0,70 | 0,59 | 0,50 |
| t_rep median (s) | 0,785 | 0,816 | 0,855 | 0,129 | 0,943 |
| t_rep p95 (s) | 0,973 | 0,975 | 0,982 | 0,504 | 1,013 |

- **Uji utama** (laju mundur per instans, n = 82, p Holm < 0,001 semua): RP2-A vs 10 m −30,0 poin [−40,2; −20,1]; RP2-B vs 10 m −44,7 [−55,2; −34,5];
  RP2-B vs RP2-A −14,8 [−23,0; −7,3].
- **Keamanan:** laju tanpa HOLD RP2-B +2,4 poin [0,0; 6,0] terhadap 10 m. Nol pelanggaran kinematika, d_min 0,372 m, tidak ada jalur terkirim di L5.
- **RP2-B vs RP0:** lebih baik pada % jalur diganti (50,5 vs 94,1), J_smooth, tanda henti (1 vs 3), dan deviasi lateral (2,09 vs 2,18 m). Lebih buruk pada t_rep
  dan laju mundur (+8,5 poin [2,3; 15,1], p Holm = 0,002). Tambahan panjang tidak berbeda signifikan (p = 0,775).
- **RP2-B vs RP1:** lebih baik pada t_rep (0,868 vs 0,949 s), % jalur diganti, dan deviasi lateral (selisih median hanya 0,006 m). Lebih buruk pada tambahan panjang,
  J_smooth, tanda henti, dan laju mundur (+7,9 poin [2,0; 14,1], p Holm = 0,030).
- **Koridor L2:** mundur 100% → 33% (RP0 dan RP1 24%).
- **Kriteria 4:** p95 t_rep RP2-B 0,982 s (L3 0,999 s), maks 1,017 s; 1,9% run melewati 1,0 s. Sangat dekat ambang dan belum diukur di laptop pengendali.
- **Tambahan (eksploratif), L4:** SR akhir semua varian RP2 19%, RP0 38%. Pada gabungan set lama dan baru (42 instans), 8 instans hanya berhasil dengan RP0 dan 1 hanya
  dengan RP2 10 m (McNemar p = 0,039, tidak direncanakan). Semua kegagalan karena R8 mencapai N_max. s_rejoin tidak berperan: ketiga varian RP2 identik.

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
# evaluasi ulang L, s_rejoin 10 m
python -m scripts.run_experiments --fase replan --config evaluasi_sr10 --sub replan_sr10 --jobs 3
python -m scripts.banding_s_rejoin
# uji konfirmasi pada instans baru
python -m scripts.uji_baru --jalan --jobs 3 && python -m scripts.uji_baru
```
