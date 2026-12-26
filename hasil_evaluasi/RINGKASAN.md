# Evaluasi lengkap Subbab 3.3: 470 skenario, 25.711 eksekusi

> **Untuk perencanaan ulang, pakai bagian "Evaluasi akhir L1–L5 dengan metode final".** Bagian lain adalah riwayat pengembangan.
> Bagian "Kriteria" (evaluasi pertama) sampai "Temuan" memakai s_rejoin naskah (5,14 m). Hasil L1–L5 dengan s_rejoin 10 m ada di bagian
> **Evaluasi ulang L** di bawah dan di [`replan_sr10/tabel/tabel.md`](replan_sr10/tabel/tabel.md). Hasil terkuat untuk RP2 ada di bagian
> **Uji konfirmasi pada 126 instans L baru**. Perbandingan dengan A*-PSO dasar dan Field D* + DWA ada di bagian **Pembanding tambahan**, dan uji pemulihan R8 di bagian **Uji R8 dengan Field D* + DWA**.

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

## Evaluasi akhir L1–L5 dengan metode final

**Ini hasil yang dipakai untuk perencanaan ulang di Bab 4.** 147 instans baru, 13.524 eksekusi. Config final (`configs/planner_final.yaml`), delapan klaim,
dan analisisnya dikunci di [`docs/rencana_evaluasi_akhir.md`](../docs/rencana_evaluasi_akhir.md) (commit `d29fb97`) sebelum instans dibuat. Semua tabel:
[`akhir/tabel/tabel.md`](akhir/tabel/tabel.md).

Metode final memakai pencarian, PSO, bobot W2, dan ε yang sama dengan evaluasi global, jadi hasil 182 instans G tetap berlaku (seed 0 metode P dijalankan
ulang pada 98 instans G1, G3, G5: 98 identik).

**L3–L5 berasal dari ulangan (`akhir/runs_r7.csv`, 5.796 run).** Evaluasi pertama memajukan k_b 2 m pada R7, sedangkan naskah sejauh s_rejoin sampai tujuan.
Kode disamakan dengan naskah, lalu L3–L5 diulang untuk kelima strategi. L1 dan L2 tidak diulang karena tidak ada run yang mencapai R7. Aturan ulangan di-commit
sebelum run pertama (`6924061`), tetapi **setelah** hasil pertama terlihat, jadi ini koreksi, bukan uji konfirmasi baru.

| Dampak ulangan | Sebelum | Sesudah |
|---|---|---|
| Delapan klaim | terbukti semua | terbukti semua |
| HOLD di L3, RP2 final / RP2 versi naskah (630 run) | 19 / 115 | 12 / 91 |
| SR akhir L1–L4, RP2 final / RP2 versi naskah (126 instans) | 126 / 110 | 126 / 110 |
| J_smooth RP2 versi naskah (1/m³) | 2,32 | 4,10 |
| t_rep L5, RP2 final (median) | 0,055 s | 0,020 s |
| p95 t_rep RP2 final | 0,981 s | 0,992 s |

Kenaikan p95 **bukan** akibat R7: 607 run RP2 di L3 yang tidak memakai R7 di kedua berkas menjalankan kode yang sama, dan p95-nya juga naik dari 0,999 ke 1,009 s.
Itu variasi waktu mesin.

| Kriteria naskah | Hasil metode final | Status |
|---|---|---|
| 1. Nol pelanggaran kinematika | 0 dari 10.708 run yang mengirim jalur (L); 0 pada G | terpenuhi |
| 2. d_min ≥ 0,3 m | minimum 0,346 m (L), 0,300 m (G) | terpenuhi |
| 3. Median J P < B0 dan B1 | 0,225 vs 0,631 dan 0,615, p < 0,001 (G) | terpenuhi |
| 4. p95 t_rep ≤ 1,0 s | 0,992 s [0,973; 1,004] pada run yang menghitung perbaikan | terpenuhi tipis di container; selang 95% melewati 1,0 s; belum diukur di laptop pengendali |
| 5. Tidak mengirim jalur yang belum lolos | 0 jalur; 0 di L5 | terpenuhi |

| Klaim terkunci | Hasil | Status |
|---|---|---|
| H1. Bagian jalur yang diganti lebih kecil | 50% vs RP0 dan RP1 94% (p < 0,001) | terbukti |
| H2. Laju mundur lebih kecil daripada RP2 naskah | 21% vs 100% run (p < 0,001) | terbukti |
| H3. SR akhir L1–L4 lebih tinggi | 126/126 vs RP0 113, RP1 113, RP2 naskah 110 (p < 0,001) | terbukti |
| H4. t_rep lebih kecil daripada RP1 | 0,888 vs 0,964 s (p < 0,001) | terbukti |

### Cara membaca klaim itu

1. **H1 hampir pasti benar menurut rancangan.** RP2 menyambung kembali ke jalur lama sebelum tujuan, sedangkan RP0 dan RP1 mengganti semuanya sampai
   tujuan (r = 1,00). Klaim ini baru berarti bila manfaat mempertahankan jalur ditunjukkan, misalnya pada galat pelacakan modul kontrol. Itu belum diukur.
2. **H3 seluruhnya berasal dari L4 (13 dari 13 instans), jadi dari R8, bukan dari perbaikan segmen.** Di L1–L3 SR tanpa HOLD RP0, RP1, dan RP2 sama
   (84 dari 84 instans).
3. **H4 kecil dan dipengaruhi tenggat.** RP1 dan RP2 memakai sisa t_bud untuk PSO, jadi keduanya menumpuk di dekat 1,0 s. RP0 tanpa PSO selesai dalam 0,098 s.
   Yang lebih berarti: p95 RP1 1,021 s melewati target, p95 RP2 0,992 s tidak (eksploratif, Tabel 7).
4. **Kriteria 4 belum kokoh.** L3 sendiri melewati target: p95 1,014 s [1,002; 1,023]. Dua pengukuran dengan kode yang sama berbeda sekitar 0,01 s, sebesar
   sisa margin. Laptop yang sedikit lebih lambat bisa menggagalkannya.

### Di mana RP2 kalah

| Ukuran (median, L1 10/15 m, L2, L3) | RP2 final | RP1 | RP3 Field D* + DWA |
|---|---|---|---|
| Run dengan mundur | 21% | **7%** | **0%** |
| Tambahan panjang (m) | 0,77 | **0,58** | **0,37** |
| J_smooth (1/m³) | 1,42 | **0,13** | **0,78** |
| Tanda henti | 1 | **0** | **0** |
| Deviasi lateral maks (m) | **2,09** | 2,22 | 2,22 (tidak signifikan) |
| % jalur diganti | **50** | 94 | 94 |
| SR akhir L1–L4 | **126/126** | 113/126 | 125/126 |

Semua selisih signifikan (p Holm < 0,05) kecuali deviasi lateral dan SR akhir terhadap RP3. Satu kegagalan RP3 ada di L1 5 m (DWA terjebak saat pemulihan). Di instans
itu Hybrid A*-PSO berhasil, yang mendukung urutan rantai R8 (Hybrid A* dulu).

**Kesimpulan yang didukung data:** RP2 final aman, memenuhi target waktu di container, dan jauh lebih baik daripada RP2 versi naskah. RP2 **tidak** lebih
baik secara umum daripada ulang penuh (RP1) atau Field D* + DWA (RP3): ia menukar kehalusan, panjang, dan gerak mundur dengan jalur lama yang lebih utuh.

![SR akhir](akhir/grafik/1_sr_akhir.png)
![Laju mundur](akhir/grafik/2_mundur.png)

## Kriteria keberhasilan (evaluasi pertama, RP2 versi naskah)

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
| dari awal, 10 m (aktif saat itu) | 36 | 64% | 100% | 1,64 | 0,901 |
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

**Keputusan menurut aturan terkunci: RP2-B** (s_rejoin 6 m dari akhir ruas tertutup, tujuan sebagai titik sambung cadangan). Aktif di config
default sejak 2026-12-26, belum disetujui pembimbing.

| Ukuran (L1 10/15 m, L2, L3; 84 instans) | RP2 10 m (aktif saat itu) | RP2-A | RP2-B | RP0 | RP1 |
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

## Pembanding tambahan: A*-PSO dasar (B4), Field D* + DWA (B5, RP3)

Kedua algoritma ditulis dari nol (`hapso/baselines/astar_pso.py`, `field_dstar.py`, `dwa.py`, `b5_fd_dwa.py`), memakai pembentuk jalur dan
validator yang sama, disetel hanya di set tuning, dan konfigurasinya dikunci (commit `85f9863`) sebelum evaluasi. Keduanya **belum ada di
Tabel 3.8 naskah**. Semua tabel: [`pembanding/tabel/tabel.md`](pembanding/tabel/tabel.md).

| Perencanaan global (182 instans) | P usulan | B4 A*-PSO dasar | B5 Field D* + DWA |
|---|---|---|---|
| SR | 83% | 11% (p < 0,001) | 78% (p = 0,012) |
| J median, instans yang berhasil di keduanya | – | 0,244 vs P 0,214 (n = 29, p < 0,001) | 0,321 vs P 0,222 (n = 141, p < 0,001) |
| Panjang median, instans yang sama (m) | 25,7 | – | 35,2 |
| t_global median / p95 (s) | 1,51 / 20,96 | 0,08 / 0,15 | 0,65 / 2,37 |

| Perencanaan ulang (231 instans L1–L4) | RP0 | RP1 | RP2 (s_rejoin 10 m) | RP3 Field D* + DWA |
|---|---|---|---|---|
| Tanpa HOLD | 73% | 73% | 71% | 72% |
| SR akhir | 89% | 89% | 86% | **100%** |
| SR akhir L4 | 40% | 40% | 24% | **100%** |
| Jalur perbaikan memakai mundur | 8% | 8% | 57% | **1%** |
| % jalur diganti (median) | 94 | 94 | **43** | 94 |
| t_rep median / p95, L1 10/15 m, L2, L3 (s) | 0,106 / 0,362 | 0,961 / 1,014 | 0,735 / 0,942 | 0,531 / 0,960 |

1. **Hybrid A* adalah penentu kelayakan, bukan SIW/SOBL.** Dalam faktorial 2×2, mengganti A* dengan Hybrid A* menaikkan kandidat yang lolos
   52 poin; mengganti PSO standar dengan SIW/SOBL hanya 1,8 poin. Faktor depan tidak murni karena partikel dan fungsi biayanya ikut berbeda.
2. **A*-PSO gagal terutama karena syarat heading.** Tanpa syarat heading awal/tujuan, SR B4 naik dari 11% ke 42% (eksploratif), masih separuh
   P. Inflasi 1,19 m hanya menaikkannya ke 16% di set tuning.
3. **Keunggulan P atas Field D* + DWA pada J tidak merata.** Nyata di G1 dan G3; tidak signifikan di G2, G4, dan **G5 peta kampus**
   (0,229 vs 0,216, p = 0,63), padahal di G5 B5 selesai dalam 2,96 s dan P 18,77 s (median).
4. **RP3 lebih baik daripada RP2 pada hampir semua ukuran perencanaan ulang.** RP2 hanya unggul pada % jalur yang diganti. RP2-B memperkecil
   jaraknya (mundur 16%), tetapi masih kalah pada tambahan panjang, J_smooth, dan tanda henti (n = 83, p < 0,001).
5. **Kegagalan L4 adalah batas N_max, bukan geometri.** Semua kegagalan R8 di L4 (25/42 RP0, 32/42 RP2) berhenti di 200.000 ekspansi
   setelah sekitar 35 s, sedangkan RP3 menemukan rute yang lolos validator di 42/42 instans dalam 1,6 s. Di global, 28 dari 31 kegagalan Hybrid A* juga
   karena N_max; sebagian mungkin memang tidak punya rute.

Batas perbandingan ini: usaha pengembangan B5 lebih besar daripada B1/B2 (beberapa kali perbaikan rancangan di set tuning), jadi B5 diuntungkan.
DWA asli tidak mengenal heading tujuan; garis pendekatan, tahap merapat, dan pemulihan mundur adalah tambahan (lihat `docs/ASSUMPTIONS.md`).
126 instans L baru sudah pernah dipakai untuk uji RP2-B, tetapi belum pernah dipakai untuk memilih apa pun pada B5/RP3.
t_rep maksimum RP3 1,43 s, melewati target 1,0 s; tanpa simulasi DWA penuh, Field D* sendiri selesai dalam 0,056 s (median) dan 0,31 s (maksimum).

![SR global](pembanding/grafik/1_sr_global.png)
![Contoh jalur](pembanding/grafik/4_contoh_jalur.png)

## Uji R8 dengan Field D* + DWA pada 82 instans baru

R8 adalah pemulihan setelah kendaraan berhenti. Rancangan, batas ekspansi, dan aturan keputusan dikunci di
[`docs/rencana_uji_r8.md`](../docs/rencana_uji_r8.md) (commit `8c6848a`) sebelum instans dibuat. Semua varian mulai dari keadaan henti RP2 yang sama.
Tabel lengkap: [`uji_r8/tabel/tabel.md`](uji_r8/tabel/tabel.md).

| R8 | SR L4 (n = 40) | t_r8 L4 median / maks (s) | SR L1 5 m (n = 21) | J L1 5 m | t_r8 L1 5 m median (s) |
|---|---|---|---|---|---|
| P: Hybrid A*-PSO, 200.000 ekspansi (naskah, bawaan) | 22% (9/40) | 37,13 / 50,19 | 100% | 0,205 | 2,25 |
| B5: Field D* + DWA saja | 100% (40/40) | 2,28 / 2,74 | 100% | 0,254 | 0,70 |
| **P>B5: Hybrid A*-PSO ≤ 10.000 ekspansi, lalu Field D* + DWA** | **100% (40/40)** | **4,40 / 5,11** | 100% | **0,205** | 2,28 |

**Keputusan menurut aturan terkunci: P>B5.** Keempat uji utama mendukung (p Holm < 0,001) dan semua syarat keamanan terpenuhi: nol pelanggaran, d_min audit
0,359 m, tidak ada jalur terkirim di L5, tidak ada instans yang berhasil dengan P tetapi gagal dengan P>B5.

1. **Rantai menggabungkan dua kelebihan.** Di L1 5 m semua rute berasal dari Hybrid A* (≤ 1.440 ekspansi), jadi mutunya sama dengan P. Di L4 semua rute
   berasal dari Field D* + DWA.
2. **Batas ekspansi menghilangkan rute Hybrid A* di L4.** Sembilan keberhasilan P di L4 butuh 125.600–193.250 ekspansi (24–50 s). Rute B5 pada
   sembilan instans itu lebih panjang 19–22 m dan ganti mode 6 kali, bukan 3. Median J-nya lebih kecil (0,286 vs 0,632), tetapi J P lebih kecil
   di 4 dari 9 instans.
3. **Dari keadaan henti RP2-B hasilnya sama:** 40 dari 40 di L4 (sekunder).

Batas: semua instans L4 memakai satu topologi (jalan melingkar tertutup di satu sisi), jadi SR 100% [selang 95%: 91–100%] berlaku untuk topologi
itu. Tidak ada instans yang menguji keadaan saat kedua metode gagal padahal rute ada. Waktu diukur di container cloud, belum di laptop pengendali.
R8 naskah memakai Hybrid A*-PSO, jadi P>B5 mengubah naskah dan perlu persetujuan pembimbing.

**Status:** RP2-B dan rantai R8 aktif di `configs/planner_tuned.yaml` dan `configs/planner_final.yaml` (default sejak 2026-12-26) atas keputusan user.
Config evaluasi pertama tidak berubah.
Pemeriksaan gabungan di set tuning (3 seed, [`uji_r8/cek_config_aktif.csv`](uji_r8/cek_config_aktif.csv)): 162 run mengirim jalur, semuanya lolos
validator, d_min audit 0,401 m; laju mundur 54% → 14%; L4 27 dari 27 run mendapat rute baru; p95 t_rep L1 10/15 m, L2, L3 0,976 s. Ini pemeriksaan
aktivasi, bukan bukti baru, karena set tuning sudah dipakai untuk merancang.

![Waktu R8 di L4](uji_r8/grafik/1_waktu_l4.png)
![Contoh rute L4](uji_r8/grafik/2_contoh_l4.png)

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
# pembanding tambahan: A*-PSO dasar dan Field D* + DWA
python -m scripts.setel_pembanding --jobs 4
for f in inflasi global replan waktu heading; do python -m scripts.eval_pembanding --fase $f; done
python -m scripts.analisis_pembanding && python -m scripts.grafik_pembanding
# evaluasi akhir dengan metode final
# runs.csv dibuat di commit d29fb97 (R7 maju 2 m); runs_r7.csv dengan kode sekarang
python -m scripts.evaluasi_akhir --fase r7 --jobs 3 && python -m scripts.evaluasi_akhir --fase analisis
# uji R8 pada instans baru
python -m scripts.uji_r8 --fase jalan --jobs 4 && python -m scripts.uji_r8 --fase analisis && python -m scripts.grafik_uji_r8
```
