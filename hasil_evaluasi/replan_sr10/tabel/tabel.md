Kontrol RP0: status sama pada 100% dari 147 instans; rasio t_rep baru/lama median 0,830 (IQR 0,569–0,982, n = 84).

### Tabel 0. Kriteria keberhasilan perencana

| Kriteria | Hasil | Status |
|---|---|---|
| 1. Nol pelanggaran kinematika | 0 pelanggaran pada 16846 run yang mengirim jalur | terpenuhi |
| 2. d_min ≥ 0,3 m pada semua jalur terkirim | minimum 0,3000 m; audit terpisah semua sampel (965 jalur) minimum 0,3034 m | terpenuhi |
| 3. Median J P < B0 dan B1, p < 0,05 (Holm) | 0,225 vs B0 0,631 (p < 0,001); 0,225 vs B1 0,615 (p < 0,001) | terpenuhi |
| 4. p95 t_rep ≤ 1,0 s (RP2) | p95 0,937 s, maks 1,241 s di container (semua run). Tanpa HOLD instan (L1 10/15 m, L2, L3): p95 0,956 s; L3 saja: 0,979 s. Belum diukur di laptop pengendali | terpenuhi |
| 5. Tidak mengirim jalur yang belum lolos validator | 0 dari 6864 run; L5: 0 jalur dikirim | terpenuhi |

### Tabel A. RP2 dengan s_rejoin 5,14 m dan 10 m

| Skenario | tanpa HOLD, RP2 5,14 m | mundur, RP2 5,14 m | t_rep p95 (s), RP2 5,14 m | tanpa HOLD, RP2 10 m | mundur, RP2 10 m | t_rep p95 (s), RP2 10 m |
|---|---|---|---|---|---|---|
| L1 10 m | 100% | 100% | 0,922 | 100% | 24% | 0,923 |
| L1 15 m | 95% | 100% | 0,956 | 100% | 43% | 0,974 |
| L1 5 m | 0% | – | 0,001 | 0% | – | 0,001 |
| L2 koridor | 100% | 100% | 0,887 | 100% | 100% | 0,894 |
| L3 dua | 85% | 100% | 1,069 | 85% | 53% | 0,979 |
| L4 alternatif | 0% | – | 0,050 | 0% | – | 0,034 |
| L5 tertutup | 0% | – | 0,083 | 0% | – | 0,065 |
| Semua L1–L4 | 63% | 100% | 0,948 | 64% | 55% | 0,942 |

mundur = persen perbaikan terkirim yang memuat ganti arah.

### Tabel B. Wilcoxon berpasangan RP2 10 m (usulan) vs 5,14 m (lawan), instans tanpa HOLD di keduanya

| Kelompok | Metrik | Lawan | n | Median usulan | Median lawan | Δm (%) | r | p Holm | Kesimpulan |
|---|---|---|---|---|---|---|---|---|---|
| Semua | t_rep (s) | RP2 5,14 m | 78 | 0,769 | 0,784 | 1,9 | 0,07 | 0,617 | tidak signifikan |
| Semua | Deviasi lateral maks (m) | RP2 5,14 m | 78 | 2,180 | 2,012 | -8,4 | -0,53 | < 0,001 | usulan lebih buruk |
| Semua | % jalur diganti | RP2 5,14 m | 78 | 43,277 | 37,782 | -14,5 | -1,00 | < 0,001 | usulan lebih buruk |
| Semua | Tambahan panjang (m) | RP2 5,14 m | 78 | 1,758 | 3,385 | 48,1 | 0,94 | < 0,001 | usulan lebih baik |
| Semua | J_smooth (1/m³) | RP2 5,14 m | 78 | 2,264 | 5,493 | 58,8 | 0,36 | 0,006 | usulan lebih baik |
| Semua | Ganti mode | RP2 5,14 m | 78 | 2,000 | 2,000 | 0,0 | 0,97 | < 0,001 | usulan lebih baik |
| Semua | Tanda henti | RP2 5,14 m | 78 | 2,000 | 3,000 | 33,3 | 0,82 | < 0,001 | usulan lebih baik |

t_rep tidak sebanding: kedua evaluasi dijalankan pada kecepatan mesin yang berbeda (lihat kontrol RP0).

### Tabel C. McNemar SR per instans, RP2 10 m vs 5,14 m

| SR | Kelompok | Lawan | n | Berhasil usulan | Berhasil lawan | Hanya usulan | Hanya lawan | p Holm |
|---|---|---|---|---|---|---|---|---|
| tanpa HOLD | Semua | RP2 5,14 m | 126 | 81 | 80 | 4 | 3 | 1,000 |
| akhir | Semua | RP2 5,14 m | 126 | 111 | 111 | 0 | 0 | 1,000 |

### Tabel 7. Perencanaan ulang per skenario

| Skenario | Strategi | run | SR tanpa HOLD | HOLD | SR akhir (setelah R8) | t_rep median (s) | t_rep p95 (s) | t_rep maks (s) | PSO dipakai | t pulih median (s) |
|---|---|---|---|---|---|---|---|---|---|---|
| L1 5 m | RP0 | 21 | 0% | 100% | 100% | 0,000 | 0,001 | 0,001 | 0% | 2,4 |
| L1 5 m | RP1 | 630 | 0% | 100% | 100% | 0,000 | 0,001 | 0,001 | 0% | 3,8 |
| L1 5 m | RP2 | 630 | 0% | 100% | 100% | 0,000 | 0,001 | 0,001 | 0% | 3,9 |
| L1 10 m | RP0 | 21 | 100% | 0% | 100% | 0,068 | 0,129 | 0,174 | 0% | – |
| L1 10 m | RP1 | 630 | 100% | 0% | 100% | 0,976 | 1,006 | 1,065 | 100% | – |
| L1 10 m | RP2 | 630 | 100% | 0% | 100% | 0,567 | 0,923 | 0,960 | 100% | – |
| L1 15 m | RP0 | 21 | 100% | 0% | 100% | 0,070 | 0,158 | 0,271 | 0% | – |
| L1 15 m | RP1 | 630 | 100% | 0% | 100% | 0,964 | 1,018 | 1,056 | 96% | – |
| L1 15 m | RP2 | 630 | 100% | 0% | 100% | 0,708 | 0,974 | 1,010 | 100% | – |
| L2 koridor | RP0 | 21 | 100% | 0% | 100% | 0,157 | 0,722 | 0,781 | 0% | – |
| L2 koridor | RP1 | 630 | 100% | 0% | 100% | 0,776 | 0,908 | 1,037 | 69% | – |
| L2 koridor | RP2 | 630 | 100% | 0% | 100% | 0,837 | 0,894 | 0,989 | 95% | – |
| L3 dua | RP0 | 21 | 100% | 0% | 100% | 0,095 | 0,150 | 0,218 | 0% | – |
| L3 dua | RP1 | 630 | 100% | 0% | 100% | 0,968 | 1,028 | 1,066 | 100% | – |
| L3 dua | RP2 | 630 | 85% | 15% | 100% | 0,811 | 0,979 | 1,241 | 100% | 3,0 |
| L4 alternatif | RP0 | 21 | 0% | 100% | 43% | 1,009 | 1,011 | 1,012 | 0% | 23,1 |
| L4 alternatif | RP1 | 630 | 0% | 100% | 43% | 1,009 | 1,013 | 1,018 | 0% | 32,4 |
| L4 alternatif | RP2 | 630 | 0% | 100% | 29% | 0,024 | 0,034 | 0,049 | 0% | 35,2 |
| L5 tertutup | RP0 | 21 | 0% | 100% | 100% | 0,004 | 0,006 | 0,007 | 0% | – |
| L5 tertutup | RP1 | 630 | 0% | 100% | 100% | 0,005 | 0,008 | 0,011 | 0% | – |
| L5 tertutup | RP2 | 630 | 0% | 100% | 100% | 0,044 | 0,065 | 0,083 | 0% | – |
| Semua kecuali L5 | RP0 | 126 | 67% | 33% | 90% | 0,086 | 1,009 | 1,012 | 0% | 2,4 |
| Semua kecuali L5 | RP1 | 3780 | 67% | 33% | 90% | 0,959 | 1,013 | 1,066 | 61% | 4,1 |
| Semua kecuali L5 | RP2 | 3780 | 64% | 36% | 88% | 0,534 | 0,942 | 1,241 | 66% | 4,0 |

SR tanpa HOLD = semua kejadian selesai lewat R1–R6. L5: SR akhir = HOLD dipertahankan dan tidak ada jalur dikirim. t pulih = latensi + pengereman + R8, hanya run yang pulih.

### Tabel 8. Kualitas jalur hasil perencanaan ulang (tanpa HOLD)

| Kelompok | Strategi | instans | Deviasi lateral maks (m) | % jalur diganti | Galat sambungan posisi maks (m) | Galat sambungan heading maks (°) | Tambahan panjang (m) | Run dengan mundur | Tanda henti | J_smooth |
|---|---|---|---|---|---|---|---|---|---|---|
| L1 | RP0 | 42 | 2,50 | 94,0 | 0,000 | 0,00 | 0,70 | 2% | 3,0 | 9,31 |
| L1 | RP1 | 42 | 2,68 | 94,0 | 0,000 | 0,00 | 0,54 | 2% | 0,0 | 0,10 |
| L1 | RP2 | 42 | 2,37 | 43,8 | 0,000 | 0,00 | 0,84 | 33% | 1,0 | 1,55 |
| L2 | RP0 | 21 | 1,93 | 94,9 | 0,000 | 0,00 | 0,54 | 24% | 2,0 | 9,31 |
| L2 | RP1 | 21 | 1,86 | 94,9 | 0,000 | 0,00 | 0,42 | 24% | 0,0 | 0,16 |
| L2 | RP2 | 21 | 1,98 | 39,2 | 0,000 | 0,00 | 2,92 | 100% | 3,0 | 5,74 |
| L3 | RP0 | 21 | 2,91 | 93,9 | 0,000 | 0,00 | 1,45 | 10% | 6,0 | 17,23 |
| L3 | RP1 | 21 | 2,65 | 93,8 | 0,000 | 0,00 | 0,88 | 8% | 0,0 | 0,19 |
| L3 | RP2 | 18 | 2,63 | 73,6 | 0,000 | 0,00 | 1,79 | 53% | 3,0 | 3,29 |
| Semua | RP0 | 84 | 2,27 | 94,1 | 0,000 | 0,00 | 0,74 | 10% | 3,0 | 10,43 |
| Semua | RP1 | 84 | 2,26 | 94,1 | 0,000 | 0,00 | 0,53 | 9% | 0,0 | 0,13 |
| Semua | RP2 | 81 | 2,20 | 43,6 | 0,000 | 0,00 | 1,77 | 55% | 2,0 | 2,29 |

### Tabel 9. Uji Wilcoxon berpasangan RP2 vs RP0 dan RP1 (gabungan, p Holm)

| Kelompok | Metrik | Lawan | n | Median usulan | Median lawan | Δm (%) | r | p Holm | Kesimpulan |
|---|---|---|---|---|---|---|---|---|---|
| Semua | t_rep (s) | RP0 | 81 | 0,772 | 0,087 | -789,1 | -1,00 | < 0,001 | usulan lebih buruk |
| Semua | t_rep (s) | RP1 | 81 | 0,772 | 0,963 | 19,8 | 0,77 | < 0,001 | usulan lebih baik |
| Semua | Deviasi lateral maks (m) | RP0 | 81 | 2,199 | 2,266 | 3,0 | 0,38 | 0,003 | usulan lebih baik |
| Semua | Deviasi lateral maks (m) | RP1 | 81 | 2,199 | 2,263 | 2,8 | 0,41 | 0,003 | usulan lebih baik |
| Semua | % jalur diganti | RP0 | 81 | 43,632 | 94,136 | 53,7 | 1,00 | < 0,001 | usulan lebih baik |
| Semua | % jalur diganti | RP1 | 81 | 43,632 | 94,136 | 53,7 | 1,00 | < 0,001 | usulan lebih baik |
| Semua | Tambahan panjang (m) | RP0 | 81 | 1,773 | 0,730 | -142,8 | -0,58 | < 0,001 | usulan lebih buruk |
| Semua | Tambahan panjang (m) | RP1 | 81 | 1,773 | 0,506 | -250,5 | -0,84 | < 0,001 | usulan lebih buruk |
| Semua | J_smooth (1/m³) | RP0 | 81 | 2,287 | 10,373 | 78,0 | 0,82 | < 0,001 | usulan lebih baik |
| Semua | J_smooth (1/m³) | RP1 | 81 | 2,287 | 0,131 | -1643,8 | -0,84 | < 0,001 | usulan lebih buruk |
| Semua | Ganti mode | RP0 | 81 | 2,000 | 0,000 | – | -0,97 | < 0,001 | usulan lebih buruk |
| Semua | Ganti mode | RP1 | 81 | 2,000 | 0,000 | – | -0,97 | < 0,001 | usulan lebih buruk |
| Semua | Tanda henti | RP0 | 81 | 2,000 | 3,000 | 33,3 | 0,62 | < 0,001 | usulan lebih baik |
| Semua | Tanda henti | RP1 | 81 | 2,000 | 0,000 | – | -0,95 | < 0,001 | usulan lebih buruk |

Per kelompok ada di `9_uji_replan.csv`.

### Tabel 10. McNemar SR perencanaan ulang RP2 vs RP0 dan RP1 (L1–L4)

| SR | Kelompok | Lawan | n | Berhasil usulan | Berhasil lawan | Hanya usulan | Hanya lawan | p Holm |
|---|---|---|---|---|---|---|---|---|
| tanpa HOLD | Semua | RP0 | 126 | 81 | 84 | 0 | 3 | 0,500 |
| tanpa HOLD | Semua | RP1 | 126 | 81 | 84 | 0 | 3 | 0,500 |
| akhir | Semua | RP0 | 126 | 111 | 114 | 1 | 4 | 0,750 |
| akhir | Semua | RP1 | 126 | 111 | 114 | 1 | 4 | 0,750 |
