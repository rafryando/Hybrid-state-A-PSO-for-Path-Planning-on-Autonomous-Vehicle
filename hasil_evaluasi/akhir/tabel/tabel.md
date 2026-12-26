# Evaluasi akhir L1–L5, metode final

147 instans baru, 13524 eksekusi. Rancangan terkunci: `docs/rencana_evaluasi_akhir.md`.

### Tabel 1. Kriteria dan klaim yang dikunci sebelum data ada

| Kode | Klaim | Hasil | Status |
|---|---|---|---|
| A1 | Nol pelanggaran kinematika | 0 pada 10708 run yang mengirim jalur | terbukti |
| A2 | d_min ≥ 0,3 m | minimum 0,3464 m (validator dan audit) | terbukti |
| A3 | Hanya mengirim jalur yang lolos validator | 0 jalur tidak lolos; 0 jalur terkirim di L5 | terbukti |
| K4 | p95 t_rep RP2 ≤ 1,0 s | p95 0,992 s, maks 1,104 s, 3,9% run > 1,0 s | terbukti |
| H1 | RP2 mengganti bagian jalur lebih kecil | 50,190 vs RP0 94,149 (p < 0,001, r 1,00); 50,190 vs RP1 94,149 (p < 0,001, r 1,00) | terbukti |
| H2 | Laju mundur lebih kecil daripada versi naskah | 0,000 vs RP2N 100,000 (p < 0,001, r 1,00) | terbukti |
| H3 | SR akhir L1–L4 lebih tinggi | 126/126 vs RP0 113/126 (p < 0,001); RP1 113/126 (p < 0,001); RP2N 110/126 (p < 0,001) | terbukti |
| H4 | t_rep lebih kecil | 0,888 vs RP1 0,964 (p < 0,001, r 0,59) | terbukti |

### Tabel 2. Keamanan per strategi

| strategi | run mengirim jalur | pelanggaran kinematika | d_min | d_min audit | tidak lolos validator | terkirim di L5 |
|---|---|---|---|---|---|---|
| RP2 | 3780 | 0 | 0,3618 | 0,3618 | 0 | 0 |
| RP0 | 113 | 0 | 0,3818 | 0,3818 | 0 | 0 |
| RP1 | 3390 | 0 | 0,3818 | 0,3818 | 0 | 0 |
| RP2N | 3300 | 0 | 0,3557 | 0,3771 | 0 | 0 |
| RP3 | 125 | 0 | 0,3464 | 0,3464 | 0 | 0 |

### Tabel 3. SR dan waktu per skenario

| Skenario | Strategi | run | Tanpa HOLD | SR akhir | t_rep median (s) | p95 (s) | maks (s) | t_r8 median (s) | Waktu pemulihan median (s) |
|---|---|---|---|---|---|---|---|---|---|
| L1 5 m | RP2 | 630 | 0% | 100% | 0,001 | 0,001 | 0,001 | 1,96 | 4,3 |
| L1 5 m | RP0 | 21 | 0% | 100% | 0,001 | 0,001 | 0,001 | 0,07 | 2,4 |
| L1 5 m | RP1 | 630 | 0% | 100% | 0,001 | 0,001 | 0,001 | 2,02 | 4,3 |
| L1 5 m | RP2N | 630 | 0% | 100% | 0,001 | 0,001 | 0,001 | 2,00 | 4,3 |
| L1 5 m | RP3 | 21 | 0% | 95% | 0,001 | 0,001 | 0,001 | 0,67 | 3,0 |
| L1 10 m | RP2 | 630 | 100% | 100% | 0,895 | 0,957 | 1,006 | – | – |
| L1 10 m | RP0 | 21 | 100% | 100% | 0,072 | 0,109 | 0,305 | – | – |
| L1 10 m | RP1 | 630 | 100% | 100% | 0,967 | 1,021 | 1,040 | – | – |
| L1 10 m | RP2N | 630 | 98% | 100% | 0,506 | 0,920 | 1,084 | 3,60 | 5,9 |
| L1 10 m | RP3 | 21 | 100% | 100% | 0,673 | 0,761 | 0,767 | – | – |
| L1 15 m | RP2 | 630 | 100% | 100% | 0,939 | 0,986 | 1,010 | – | – |
| L1 15 m | RP0 | 21 | 100% | 100% | 0,078 | 0,221 | 0,277 | – | – |
| L1 15 m | RP1 | 630 | 100% | 100% | 0,977 | 1,025 | 1,044 | – | – |
| L1 15 m | RP2N | 630 | 100% | 100% | 0,887 | 0,945 | 0,969 | – | – |
| L1 15 m | RP3 | 21 | 100% | 100% | 0,584 | 0,874 | 0,920 | – | – |
| L2 koridor | RP2 | 630 | 100% | 100% | 0,764 | 0,898 | 1,068 | – | – |
| L2 koridor | RP0 | 21 | 100% | 100% | 0,224 | 0,521 | 0,694 | – | – |
| L2 koridor | RP1 | 630 | 100% | 100% | 0,849 | 0,972 | 1,002 | – | – |
| L2 koridor | RP2N | 630 | 100% | 100% | 0,814 | 0,896 | 0,967 | – | – |
| L2 koridor | RP3 | 21 | 100% | 100% | 0,746 | 1,041 | 1,093 | – | – |
| L3 dua | RP2 | 630 | 98% | 100% | 0,896 | 1,014 | 1,104 | 2,04 | 4,3 |
| L3 dua | RP0 | 21 | 100% | 100% | 0,092 | 0,207 | 0,518 | – | – |
| L3 dua | RP1 | 630 | 100% | 100% | 0,978 | 1,026 | 1,057 | – | – |
| L3 dua | RP2N | 630 | 86% | 100% | 0,859 | 1,028 | 1,181 | 2,80 | 5,1 |
| L3 dua | RP3 | 21 | 100% | 100% | 0,665 | 0,838 | 0,972 | – | – |
| L4 alternatif | RP2 | 630 | 0% | 100% | 0,011 | 0,015 | 0,021 | 2,83 | 5,1 |
| L4 alternatif | RP0 | 21 | 0% | 38% | 1,007 | 1,010 | 1,010 | 27,46 | 24,8 |
| L4 alternatif | RP1 | 630 | 0% | 38% | 1,008 | 1,011 | 1,016 | 27,53 | 31,0 |
| L4 alternatif | RP2N | 630 | 0% | 24% | 0,013 | 0,018 | 0,027 | 28,02 | 32,4 |
| L4 alternatif | RP3 | 21 | 0% | 100% | 1,042 | 1,043 | 1,047 | 1,53 | 3,8 |
| L5 tertutup | RP2 | 630 | 0% | 100% | 0,020 | 0,026 | 0,042 | 0,13 | – |
| L5 tertutup | RP0 | 21 | 0% | 100% | 0,005 | 0,008 | 0,008 | 0,00 | – |
| L5 tertutup | RP1 | 630 | 0% | 100% | 0,004 | 0,007 | 0,009 | 0,00 | – |
| L5 tertutup | RP2N | 630 | 0% | 100% | 0,023 | 0,032 | 0,046 | 0,00 | – |
| L5 tertutup | RP3 | 21 | 0% | 100% | 0,225 | 0,294 | 0,402 | 0,13 | – |
| Aktif (L1 10/15 m, L2, L3) | RP2 | 2520 | 100% | 100% | 0,865 | 0,992 | 1,104 | 2,04 | 4,3 |
| Aktif (L1 10/15 m, L2, L3) | RP0 | 84 | 100% | 100% | 0,098 | 0,454 | 0,694 | – | – |
| Aktif (L1 10/15 m, L2, L3) | RP1 | 2520 | 100% | 100% | 0,963 | 1,021 | 1,057 | – | – |
| Aktif (L1 10/15 m, L2, L3) | RP2N | 2520 | 96% | 100% | 0,809 | 0,960 | 1,181 | 2,96 | 5,3 |
| Aktif (L1 10/15 m, L2, L3) | RP3 | 84 | 100% | 100% | 0,701 | 0,964 | 1,093 | – | – |
| Semua L1–L4 | RP2 | 3780 | 66% | 100% | 0,733 | 0,981 | 1,104 | 2,68 | 5,0 |
| Semua L1–L4 | RP0 | 126 | 67% | 90% | 0,098 | 1,008 | 1,010 | 5,36 | 2,4 |
| Semua L1–L4 | RP1 | 3780 | 67% | 90% | 0,963 | 1,016 | 1,057 | 8,57 | 4,6 |
| Semua L1–L4 | RP2N | 3780 | 64% | 87% | 0,546 | 0,941 | 1,181 | 3,36 | 4,6 |
| Semua L1–L4 | RP3 | 126 | 67% | 99% | 0,701 | 1,042 | 1,093 | 1,21 | 3,7 |

SR akhir termasuk rute baru R8. L5: HOLD dipertahankan dan tidak ada jalur dikirim. Waktu pemulihan hanya untuk run yang pulih.

### Tabel 4. Mutu jalur hasil perbaikan (tanpa HOLD)

| Skenario | Strategi | instans | Run dengan mundur | % jalur diganti | Tambahan panjang (m) | Deviasi lateral maks (m) | J_smooth (1/m³) | Tanda henti | Galat sambungan maks (m) |
|---|---|---|---|---|---|---|---|---|---|
| L1 10 m | RP2 | 21 | 5% | 42,9 | 0,67 | 1,98 | 1,02 | 0,0 | 0,000 |
| L1 10 m | RP0 | 21 | 0% | 93,7 | 0,53 | 2,22 | 8,22 | 3,0 | 0,000 |
| L1 10 m | RP1 | 21 | 0% | 93,7 | 0,35 | 2,46 | 0,12 | 0,0 | 0,000 |
| L1 10 m | RP2N | 21 | 100% | 29,7 | 2,98 | 1,84 | 7,88 | 3,0 | 0,000 |
| L1 10 m | RP3 | 21 | 0% | 93,7 | 0,43 | 2,28 | 0,83 | 0,0 | 0,035 |
| L1 15 m | RP2 | 21 | 14% | 47,9 | 0,72 | 2,44 | 1,43 | 1,0 | 0,000 |
| L1 15 m | RP0 | 21 | 0% | 94,4 | 0,62 | 2,43 | 9,92 | 3,0 | 0,000 |
| L1 15 m | RP1 | 21 | 0% | 94,4 | 0,60 | 2,52 | 0,06 | 0,0 | 0,000 |
| L1 15 m | RP2N | 21 | 100% | 36,1 | 3,15 | 2,25 | 0,38 | 3,0 | 0,000 |
| L1 15 m | RP3 | 21 | 0% | 94,4 | 0,37 | 2,42 | 0,63 | 0,0 | 0,027 |
| L2 koridor | RP2 | 21 | 48% | 51,1 | 0,67 | 1,97 | 2,01 | 1,0 | 0,000 |
| L2 koridor | RP0 | 21 | 24% | 94,8 | 0,56 | 1,97 | 8,22 | 2,0 | 0,000 |
| L2 koridor | RP1 | 21 | 24% | 94,8 | 0,41 | 1,90 | 0,13 | 0,0 | 0,000 |
| L2 koridor | RP2N | 21 | 100% | 39,6 | 3,05 | 1,99 | 5,39 | 3,0 | 0,000 |
| L2 koridor | RP3 | 21 | 0% | 94,8 | 0,19 | 1,72 | 0,65 | 0,0 | 0,014 |
| L3 dua | RP2 | 21 | 16% | 80,2 | 1,05 | 2,58 | 1,48 | 0,0 | 0,000 |
| L3 dua | RP0 | 21 | 5% | 93,9 | 1,53 | 3,02 | 18,80 | 6,0 | 0,000 |
| L3 dua | RP1 | 21 | 5% | 93,9 | 1,01 | 2,87 | 0,25 | 0,0 | 0,000 |
| L3 dua | RP2N | 21 | 100% | 59,1 | 5,00 | 2,24 | 13,26 | 7,0 | 0,000 |
| L3 dua | RP3 | 21 | 0% | 93,9 | 0,86 | 2,71 | 1,24 | 0,0 | 0,041 |
| Semua | RP2 | 84 | 21% | 50,2 | 0,77 | 2,09 | 1,42 | 1,0 | 0,000 |
| Semua | RP0 | 84 | 7% | 94,1 | 0,77 | 2,23 | 9,91 | 3,0 | 0,000 |
| Semua | RP1 | 84 | 7% | 94,1 | 0,58 | 2,22 | 0,13 | 0,0 | 0,000 |
| Semua | RP2N | 84 | 100% | 38,0 | 3,32 | 1,99 | 4,10 | 4,0 | 0,000 |
| Semua | RP3 | 84 | 0% | 94,1 | 0,37 | 2,22 | 0,78 | 0,0 | 0,041 |

Median 30 seed per instans, lalu median antar instans.

### Tabel 5. Wilcoxon berpasangan RP2 final vs keempat lawan (p Holm per metrik)

| Kelompok | Metrik | Lawan | n | Median usulan | Median lawan | Δm (%) | r | p Holm | Kesimpulan |
|---|---|---|---|---|---|---|---|---|---|
| Semua | t_rep (s) | RP0 | 84 | 0,888 | 0,098 | -803,9 | -1,00 | < 0,001 | usulan lebih buruk |
| Semua | t_rep (s) | RP1 | 84 | 0,888 | 0,964 | 8,0 | 0,59 | < 0,001 | usulan lebih baik |
| Semua | t_rep (s) | RP2N | 84 | 0,888 | 0,806 | -10,1 | -0,42 | < 0,001 | usulan lebih buruk |
| Semua | t_rep (s) | RP3 | 84 | 0,888 | 0,701 | -26,7 | -0,64 | < 0,001 | usulan lebih buruk |
| Semua | Deviasi lateral maks (m) | RP0 | 84 | 2,087 | 2,225 | 6,2 | 0,45 | < 0,001 | usulan lebih baik |
| Semua | Deviasi lateral maks (m) | RP1 | 84 | 2,087 | 2,223 | 6,1 | 0,64 | < 0,001 | usulan lebih baik |
| Semua | Deviasi lateral maks (m) | RP2N | 84 | 2,087 | 1,987 | -5,0 | -0,49 | < 0,001 | usulan lebih buruk |
| Semua | Deviasi lateral maks (m) | RP3 | 84 | 2,087 | 2,221 | 6,0 | -0,10 | 0,417 | tidak signifikan |
| Semua | % jalur diganti | RP0 | 84 | 50,190 | 94,149 | 46,7 | 1,00 | < 0,001 | usulan lebih baik |
| Semua | % jalur diganti | RP1 | 84 | 50,190 | 94,149 | 46,7 | 1,00 | < 0,001 | usulan lebih baik |
| Semua | % jalur diganti | RP2N | 84 | 50,190 | 37,951 | -32,3 | -1,00 | < 0,001 | usulan lebih buruk |
| Semua | % jalur diganti | RP3 | 84 | 50,190 | 94,149 | 46,7 | 1,00 | < 0,001 | usulan lebih baik |
| Semua | Tambahan panjang (m) | RP0 | 84 | 0,765 | 0,768 | 0,4 | 0,06 | 0,649 | tidak signifikan |
| Semua | Tambahan panjang (m) | RP1 | 84 | 0,765 | 0,576 | -32,9 | -0,61 | < 0,001 | usulan lebih buruk |
| Semua | Tambahan panjang (m) | RP2N | 84 | 0,765 | 3,321 | 77,0 | 0,96 | < 0,001 | usulan lebih baik |
| Semua | Tambahan panjang (m) | RP3 | 84 | 0,765 | 0,373 | -105,1 | -0,77 | < 0,001 | usulan lebih buruk |
| Semua | J_smooth (1/m³) | RP0 | 84 | 1,417 | 9,909 | 85,7 | 0,89 | < 0,001 | usulan lebih baik |
| Semua | J_smooth (1/m³) | RP1 | 84 | 1,417 | 0,134 | -956,4 | -0,71 | < 0,001 | usulan lebih buruk |
| Semua | J_smooth (1/m³) | RP2N | 84 | 1,417 | 4,103 | 65,5 | 0,41 | 0,001 | usulan lebih baik |
| Semua | J_smooth (1/m³) | RP3 | 84 | 1,417 | 0,783 | -80,9 | -0,62 | < 0,001 | usulan lebih buruk |
| Semua | Ganti mode | RP0 | 84 | 0,000 | 0,000 | – | -0,68 | 0,004 | usulan lebih buruk |
| Semua | Ganti mode | RP1 | 84 | 0,000 | 0,000 | – | -0,76 | 0,003 | usulan lebih buruk |
| Semua | Ganti mode | RP2N | 84 | 0,000 | 2,000 | 100,0 | 1,00 | < 0,001 | usulan lebih baik |
| Semua | Ganti mode | RP3 | 84 | 0,000 | 0,000 | – | -1,00 | < 0,001 | usulan lebih buruk |
| Semua | Tanda henti | RP0 | 84 | 1,000 | 3,000 | 66,7 | 0,93 | < 0,001 | usulan lebih baik |
| Semua | Tanda henti | RP1 | 84 | 1,000 | 0,000 | – | -0,73 | < 0,001 | usulan lebih buruk |
| Semua | Tanda henti | RP2N | 84 | 1,000 | 4,000 | 75,0 | 0,95 | < 0,001 | usulan lebih baik |
| Semua | Tanda henti | RP3 | 84 | 1,000 | 0,000 | – | -1,00 | < 0,001 | usulan lebih buruk |
| Semua | Laju mundur (%) | RP0 | 84 | 0,000 | 0,000 | – | -0,70 | 0,003 | usulan lebih buruk |
| Semua | Laju mundur (%) | RP1 | 84 | 0,000 | 0,000 | – | -0,47 | 0,018 | usulan lebih buruk |
| Semua | Laju mundur (%) | RP2N | 84 | 0,000 | 100,000 | 100,0 | 1,00 | < 0,001 | usulan lebih baik |
| Semua | Laju mundur (%) | RP3 | 84 | 0,000 | 0,000 | – | -1,00 | < 0,001 | usulan lebih buruk |

Per kelompok ada di `5_uji.csv`.

### Tabel 6. McNemar SR per instans (≥ 15/30 seed), L1–L4

| SR | Kelompok | Lawan | n | Berhasil usulan | Berhasil lawan | Hanya usulan | Hanya lawan | p Holm |
|---|---|---|---|---|---|---|---|---|
| tanpa HOLD | L3 | RP0 | 21 | 21 | 21 | 0 | 0 | 1,000 |
| tanpa HOLD | L3 | RP1 | 21 | 21 | 21 | 0 | 0 | 1,000 |
| tanpa HOLD | L3 | RP2N | 21 | 21 | 18 | 3 | 0 | 1,000 |
| tanpa HOLD | L3 | RP3 | 21 | 21 | 21 | 0 | 0 | 1,000 |
| tanpa HOLD | L4 | RP0 | 21 | 0 | 0 | 0 | 0 | 1,000 |
| tanpa HOLD | L4 | RP1 | 21 | 0 | 0 | 0 | 0 | 1,000 |
| tanpa HOLD | L4 | RP2N | 21 | 0 | 0 | 0 | 0 | 1,000 |
| tanpa HOLD | L4 | RP3 | 21 | 0 | 0 | 0 | 0 | 1,000 |
| tanpa HOLD | Semua | RP0 | 126 | 84 | 84 | 0 | 0 | 1,000 |
| tanpa HOLD | Semua | RP1 | 126 | 84 | 84 | 0 | 0 | 1,000 |
| tanpa HOLD | Semua | RP2N | 126 | 84 | 81 | 3 | 0 | 1,000 |
| tanpa HOLD | Semua | RP3 | 126 | 84 | 84 | 0 | 0 | 1,000 |
| akhir | L3 | RP0 | 21 | 21 | 21 | 0 | 0 | 1,000 |
| akhir | L3 | RP1 | 21 | 21 | 21 | 0 | 0 | 1,000 |
| akhir | L3 | RP2N | 21 | 21 | 21 | 0 | 0 | 1,000 |
| akhir | L3 | RP3 | 21 | 21 | 21 | 0 | 0 | 1,000 |
| akhir | L4 | RP0 | 21 | 21 | 8 | 13 | 0 | < 0,001 |
| akhir | L4 | RP1 | 21 | 21 | 8 | 13 | 0 | < 0,001 |
| akhir | L4 | RP2N | 21 | 21 | 5 | 16 | 0 | < 0,001 |
| akhir | L4 | RP3 | 21 | 21 | 21 | 0 | 0 | 1,000 |
| akhir | Semua | RP0 | 126 | 126 | 113 | 13 | 0 | < 0,001 |
| akhir | Semua | RP1 | 126 | 126 | 113 | 13 | 0 | < 0,001 |
| akhir | Semua | RP2N | 126 | 126 | 110 | 16 | 0 | < 0,001 |
| akhir | Semua | RP3 | 126 | 126 | 125 | 1 | 0 | 1,000 |

### Tabel 7. Tambahan (eksploratif): p95 t_rep per skenario

| Skenario | Strategi | run | p95 t_rep (s) [95%] | run > 1,0 s | run ≥ 0,9 s | PSO dipakai |
|---|---|---|---|---|---|---|
| L1 10 m | RP2 | 630 | 0,957 [0,949; 0,965] | 0,8% | 47,8% | 100% |
| L1 10 m | RP1 | 630 | 1,021 [0,996; 1,028] | 15,6% | 92,5% | 100% |
| L1 15 m | RP2 | 630 | 0,986 [0,974; 0,997] | 1,4% | 67,9% | 100% |
| L1 15 m | RP1 | 630 | 1,025 [1,007; 1,033] | 20,8% | 83,2% | 99% |
| L2 koridor | RP2 | 630 | 0,898 [0,857; 0,907] | 0,3% | 4,3% | 85% |
| L2 koridor | RP1 | 630 | 0,972 [0,922; 0,983] | 0,6% | 31,6% | 72% |
| L3 dua | RP2 | 630 | 1,014 [1,002; 1,023] | 13,0% | 49,2% | 100% |
| L3 dua | RP1 | 630 | 1,026 [1,007; 1,039] | 21,9% | 91,3% | 100% |
| Semua aktif | RP2 | 2520 | 0,992 [0,973; 1,004] | 3,9% | 42,3% | 96% |
| Semua aktif | RP1 | 2520 | 1,021 [1,012; 1,026] | 14,7% | 74,6% | 93% |

Tidak direncanakan; dibuat setelah hasil terlihat. Selang = bootstrap atas instans.
