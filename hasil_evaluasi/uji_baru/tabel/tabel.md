Keputusan menurut aturan terkunci: **RP2-B** (RP2-B akhir 6 m).

### Tabel 1. Uji utama: laju mundur per instans

| Uji | Varian | Lawan | n | Mundur varian (%) | Mundur lawan (%) | Selisih [95%] | Lebih jarang | Lebih sering | p Holm |
|---|---|---|---|---|---|---|---|---|---|
| U1 | RP2-A | RP2-10 | 82 | 28,4 | 58,3 | -30,0 [-40,2; -20,1] | 29 | 4 | < 0,001 |
| U2 | RP2-B | RP2-10 | 82 | 13,6 | 58,3 | -44,7 [-55,2; -34,5] | 42 | 1 | < 0,001 |
| U3 | RP2-B | RP2-A | 82 | 13,6 | 28,4 | -14,8 [-23,0; -7,3] | 20 | 2 | < 0,001 |

Instans tanpa HOLD di kedua strategi.

### Tabel 2. Syarat keamanan 1: laju tanpa HOLD, L1–L3

| Varian | Lawan | n | Tanpa HOLD varian (%) | Tanpa HOLD lawan (%) | Selisih [95%] | Aman |
|---|---|---|---|---|---|---|
| RP2-A | RP2-10 | 84 | 97,6 | 97,6 | 0,0 [0,0; 0,0] | ya |
| RP2-B | RP2-10 | 84 | 100,0 | 97,6 | 2,4 [0,0; 6,0] | ya |
| RP2-B | RP2-A | 84 | 100,0 | 97,6 | 2,4 [0,0; 6,0] | ya |

Aman bila batas bawah > −5 poin.

### Tabel 3. Syarat keamanan 2: mutu jalur terkirim

| strategi | jalur terkirim | pelanggaran | tidak valid | d_min | d_min audit | terkirim di L5 | lolos |
|---|---|---|---|---|---|---|---|
| RP0 | 92 | 0 | 0 | 0,3826 | 0,3826 | 0 | ya |
| RP1 | 2756 | 0 | 0 | 0,3791 | 0,3826 | 0 | ya |
| RP2-10 | 2640 | 0 | 0 | 0,3816 | 0,3826 | 0 | ya |
| RP2-A | 2640 | 0 | 0 | 0,3826 | 0,3826 | 0 | ya |
| RP2-B | 2640 | 0 | 0 | 0,3719 | 0,3826 | 0 | ya |

### Tabel 4. Hasil per skenario

| Skenario | Strategi | run | Tanpa HOLD | SR akhir | Mundur | Tambahan panjang (m) | t_rep median (s) | t_rep p95 (s) | t_rep maks (s) |
|---|---|---|---|---|---|---|---|---|---|
| L1 10 m | RP0 | 21 | 100% | 100% | 0% | 0,53 | 0,112 | 0,247 | 0,279 |
| L1 10 m | RP1 | 630 | 100% | 100% | 0% | 0,32 | 0,950 | 1,011 | 1,070 |
| L1 10 m | RP2-10 | 630 | 100% | 100% | 24% | 0,53 | 0,693 | 0,949 | 1,004 |
| L1 10 m | RP2-A | 630 | 100% | 100% | 10% | 0,54 | 0,735 | 0,953 | 1,009 |
| L1 10 m | RP2-B | 630 | 100% | 100% | 0% | 0,50 | 0,798 | 0,953 | 1,011 |
| L1 15 m | RP0 | 21 | 100% | 100% | 0% | 0,46 | 0,103 | 0,283 | 0,295 |
| L1 15 m | RP1 | 630 | 100% | 100% | 0% | 0,29 | 0,965 | 1,017 | 1,061 |
| L1 15 m | RP2-10 | 630 | 100% | 100% | 48% | 0,90 | 0,818 | 0,984 | 1,013 |
| L1 15 m | RP2-A | 630 | 100% | 100% | 29% | 0,80 | 0,903 | 0,979 | 1,012 |
| L1 15 m | RP2-B | 630 | 100% | 100% | 10% | 0,70 | 0,920 | 0,987 | 1,011 |
| L2 koridor | RP0 | 21 | 100% | 100% | 24% | 0,58 | 0,272 | 0,835 | 0,909 |
| L2 koridor | RP1 | 630 | 100% | 100% | 24% | 0,42 | 0,793 | 0,920 | 0,973 |
| L2 koridor | RP2-10 | 630 | 100% | 100% | 100% | 2,87 | 0,768 | 0,886 | 0,987 |
| L2 koridor | RP2-A | 630 | 100% | 100% | 33% | 0,67 | 0,691 | 0,884 | 1,040 |
| L2 koridor | RP2-B | 630 | 100% | 100% | 33% | 0,59 | 0,691 | 0,884 | 0,998 |
| L3 dua | RP0 | 21 | 100% | 100% | 5% | 1,70 | 0,112 | 0,246 | 0,277 |
| L3 dua | RP1 | 630 | 100% | 100% | 7% | 1,25 | 0,970 | 1,019 | 1,037 |
| L3 dua | RP2-10 | 630 | 90% | 100% | 62% | 2,02 | 0,880 | 0,981 | 1,120 |
| L3 dua | RP2-A | 630 | 90% | 100% | 43% | 1,39 | 0,922 | 1,003 | 1,099 |
| L3 dua | RP2-B | 630 | 100% | 100% | 20% | 1,59 | 0,941 | 0,999 | 1,017 |
| L4 alternatif | RP0 | 21 | 0% | 38% | – | – | 1,009 | 1,011 | 1,012 |
| L4 alternatif | RP1 | 630 | 0% | 37% | – | – | 1,009 | 1,012 | 1,022 |
| L4 alternatif | RP2-10 | 630 | 0% | 19% | – | – | 0,024 | 0,043 | 0,047 |
| L4 alternatif | RP2-A | 630 | 0% | 19% | – | – | 0,023 | 0,042 | 0,051 |
| L4 alternatif | RP2-B | 630 | 0% | 19% | – | – | 0,023 | 0,035 | 0,054 |
| L5 tertutup | RP0 | 21 | 0% | 100% | – | – | 0,004 | 0,006 | 0,008 |
| L5 tertutup | RP1 | 630 | 0% | 100% | – | – | 0,004 | 0,005 | 0,008 |
| L5 tertutup | RP2-10 | 630 | 0% | 100% | – | – | 0,041 | 0,064 | 0,093 |
| L5 tertutup | RP2-A | 630 | 0% | 100% | – | – | 0,039 | 0,057 | 0,082 |
| L5 tertutup | RP2-B | 630 | 0% | 100% | – | – | 0,038 | 0,050 | 0,084 |
| Semua L1–L3 | RP0 | 84 | 100% | 100% | 7% | 0,59 | 0,129 | 0,504 | 0,909 |
| Semua L1–L3 | RP1 | 2520 | 100% | 100% | 8% | 0,50 | 0,943 | 1,013 | 1,070 |
| Semua L1–L3 | RP2-10 | 2520 | 98% | 100% | 58% | 1,40 | 0,785 | 0,973 | 1,120 |
| Semua L1–L3 | RP2-A | 2520 | 98% | 100% | 28% | 0,81 | 0,816 | 0,975 | 1,099 |
| Semua L1–L3 | RP2-B | 2520 | 100% | 100% | 16% | 0,70 | 0,855 | 0,982 | 1,017 |
| Semua L1–L4 | RP0 | 105 | 80% | 88% | 7% | 0,59 | 0,166 | 1,009 | 1,012 |
| Semua L1–L4 | RP1 | 3150 | 80% | 87% | 8% | 0,50 | 0,963 | 1,013 | 1,070 |
| Semua L1–L4 | RP2-10 | 3150 | 78% | 84% | 58% | 1,40 | 0,696 | 0,967 | 1,120 |
| Semua L1–L4 | RP2-A | 3150 | 78% | 84% | 28% | 0,81 | 0,742 | 0,970 | 1,099 |
| Semua L1–L4 | RP2-B | 3150 | 80% | 84% | 16% | 0,70 | 0,797 | 0,978 | 1,017 |

L5: SR akhir = HOLD dipertahankan dan tidak ada jalur dikirim.

### Tabel 5a. Uji sekunder: RP2-A (usulan) vs RP0 dan RP1

| Kelompok | Metrik | Lawan | n | Median usulan | Median lawan | Δm (%) | r | p Holm | Kesimpulan |
|---|---|---|---|---|---|---|---|---|---|
| Semua | t_rep (s) | RP0 | 82 | 0,831 | 0,127 | -554,7 | -0,98 | < 0,001 | usulan lebih buruk |
| Semua | t_rep (s) | RP1 | 82 | 0,831 | 0,946 | 12,2 | 0,76 | < 0,001 | usulan lebih baik |
| Semua | Deviasi lateral maks (m) | RP0 | 82 | 2,075 | 2,164 | 4,1 | 0,45 | < 0,001 | usulan lebih baik |
| Semua | Deviasi lateral maks (m) | RP1 | 82 | 2,075 | 2,090 | 0,7 | 0,31 | 0,016 | usulan lebih baik |
| Semua | % jalur diganti | RP0 | 82 | 48,593 | 94,070 | 48,3 | 1,00 | < 0,001 | usulan lebih baik |
| Semua | % jalur diganti | RP1 | 82 | 48,593 | 94,070 | 48,3 | 1,00 | < 0,001 | usulan lebih baik |
| Semua | Tambahan panjang (m) | RP0 | 82 | 0,813 | 0,592 | -37,4 | -0,17 | 0,172 | tidak signifikan |
| Semua | Tambahan panjang (m) | RP1 | 82 | 0,813 | 0,489 | -66,4 | -0,65 | < 0,001 | usulan lebih buruk |
| Semua | J_smooth (1/m³) | RP0 | 82 | 1,777 | 11,022 | 83,9 | 0,95 | < 0,001 | usulan lebih baik |
| Semua | J_smooth (1/m³) | RP1 | 82 | 1,777 | 0,150 | -1086,6 | -0,70 | < 0,001 | usulan lebih buruk |
| Semua | Ganti mode | RP0 | 82 | 0,000 | 0,000 | – | -0,90 | < 0,001 | usulan lebih buruk |
| Semua | Ganti mode | RP1 | 82 | 0,000 | 0,000 | – | -0,90 | < 0,001 | usulan lebih buruk |
| Semua | Tanda henti | RP0 | 82 | 1,000 | 3,000 | 66,7 | 0,84 | < 0,001 | usulan lebih baik |
| Semua | Tanda henti | RP1 | 82 | 1,000 | 0,000 | – | -0,76 | < 0,001 | usulan lebih buruk |
| Semua | Laju mundur (%) | RP0 | 82 | 0,000 | 0,000 | – | -0,92 | < 0,001 | usulan lebih buruk |
| Semua | Laju mundur (%) | RP1 | 82 | 0,000 | 0,000 | – | -0,77 | < 0,001 | usulan lebih buruk |

### Tabel 5b. Uji sekunder: RP2-B (usulan) vs RP0 dan RP1

| Kelompok | Metrik | Lawan | n | Median usulan | Median lawan | Δm (%) | r | p Holm | Kesimpulan |
|---|---|---|---|---|---|---|---|---|---|
| Semua | t_rep (s) | RP0 | 84 | 0,868 | 0,129 | -574,5 | -0,98 | < 0,001 | usulan lebih buruk |
| Semua | t_rep (s) | RP1 | 84 | 0,868 | 0,949 | 8,5 | 0,79 | < 0,001 | usulan lebih baik |
| Semua | Deviasi lateral maks (m) | RP0 | 84 | 2,089 | 2,175 | 3,9 | 0,46 | < 0,001 | usulan lebih baik |
| Semua | Deviasi lateral maks (m) | RP1 | 84 | 2,089 | 2,095 | 0,3 | 0,37 | 0,003 | usulan lebih baik |
| Semua | % jalur diganti | RP0 | 84 | 50,544 | 94,060 | 46,3 | 1,00 | < 0,001 | usulan lebih baik |
| Semua | % jalur diganti | RP1 | 84 | 50,544 | 94,060 | 46,3 | 1,00 | < 0,001 | usulan lebih baik |
| Semua | Tambahan panjang (m) | RP0 | 84 | 0,698 | 0,595 | -17,3 | 0,04 | 0,775 | tidak signifikan |
| Semua | Tambahan panjang (m) | RP1 | 84 | 0,698 | 0,502 | -38,9 | -0,54 | < 0,001 | usulan lebih buruk |
| Semua | J_smooth (1/m³) | RP0 | 84 | 1,357 | 11,291 | 88,0 | 0,93 | < 0,001 | usulan lebih baik |
| Semua | J_smooth (1/m³) | RP1 | 84 | 1,357 | 0,157 | -762,3 | -0,63 | < 0,001 | usulan lebih buruk |
| Semua | Ganti mode | RP0 | 84 | 0,000 | 0,000 | – | -0,77 | 0,025 | usulan lebih buruk |
| Semua | Ganti mode | RP1 | 84 | 0,000 | 0,000 | – | -0,79 | 0,025 | usulan lebih buruk |
| Semua | Tanda henti | RP0 | 84 | 1,000 | 3,000 | 66,7 | 0,94 | < 0,001 | usulan lebih baik |
| Semua | Tanda henti | RP1 | 84 | 1,000 | 0,000 | – | -0,60 | < 0,001 | usulan lebih buruk |
| Semua | Laju mundur (%) | RP0 | 84 | 0,000 | 0,000 | – | -0,86 | 0,002 | usulan lebih buruk |
| Semua | Laju mundur (%) | RP1 | 84 | 0,000 | 0,000 | – | -0,50 | 0,030 | usulan lebih buruk |

### Tabel 6. Selang bootstrap 95% rerata selisih per instans

| Varian | Lawan | Ukuran | n | Rerata selisih [95%] |
|---|---|---|---|---|
| RP2-A | RP0 | Laju mundur (poin) | 82 | 22,28 [13,41; 31,63] |
| RP2-A | RP0 | Tambahan panjang (m) | 82 | 0,10 [-0,09; 0,29] |
| RP2-A | RP0 | % jalur diganti (poin) | 82 | -41,58 [-44,25; -38,63] |
| RP2-A | RP1 | Laju mundur (poin) | 82 | 21,54 [12,85; 30,73] |
| RP2-A | RP1 | Tambahan panjang (m) | 82 | 0,37 [0,18; 0,56] |
| RP2-A | RP1 | % jalur diganti (poin) | 82 | -41,58 [-44,25; -38,63] |
| RP2-B | RP0 | Laju mundur (poin) | 84 | 8,53 [2,30; 15,08] |
| RP2-B | RP0 | Tambahan panjang (m) | 84 | 0,08 [-0,18; 0,39] |
| RP2-B | RP0 | % jalur diganti (poin) | 84 | -38,64 [-41,53; -35,50] |
| RP2-B | RP1 | Laju mundur (poin) | 84 | 7,94 [1,98; 14,05] |
| RP2-B | RP1 | Tambahan panjang (m) | 84 | 0,36 [0,11; 0,65] |
| RP2-B | RP1 | % jalur diganti (poin) | 84 | -38,64 [-41,52; -35,50] |

Selisih = varian − lawan; negatif berarti varian lebih kecil.

### Tabel 7. McNemar SR per instans (≥ 15/30 seed), L1–L4

| Usulan | SR | Kelompok | Lawan | n | Berhasil usulan | Berhasil lawan | Hanya usulan | Hanya lawan | p Holm |
|---|---|---|---|---|---|---|---|---|---|
| RP2-A | tanpa HOLD | Semua | RP2-10 | 105 | 82 | 82 | 0 | 0 | 1,000 |
| RP2-A | tanpa HOLD | Semua | RP0 | 105 | 82 | 84 | 0 | 2 | 1,000 |
| RP2-A | tanpa HOLD | Semua | RP1 | 105 | 82 | 84 | 0 | 2 | 1,000 |
| RP2-A | akhir | Semua | RP2-10 | 105 | 88 | 88 | 0 | 0 | 1,000 |
| RP2-A | akhir | Semua | RP0 | 105 | 88 | 92 | 0 | 4 | 0,375 |
| RP2-A | akhir | Semua | RP1 | 105 | 88 | 92 | 0 | 4 | 0,375 |
| RP2-B | tanpa HOLD | Semua | RP2-10 | 105 | 84 | 82 | 2 | 0 | 1,000 |
| RP2-B | tanpa HOLD | Semua | RP0 | 105 | 84 | 84 | 0 | 0 | 1,000 |
| RP2-B | tanpa HOLD | Semua | RP1 | 105 | 84 | 84 | 0 | 0 | 1,000 |
| RP2-B | akhir | Semua | RP2-10 | 105 | 88 | 88 | 0 | 0 | 1,000 |
| RP2-B | akhir | Semua | RP0 | 105 | 88 | 92 | 0 | 4 | 0,375 |
| RP2-B | akhir | Semua | RP1 | 105 | 88 | 92 | 0 | 4 | 0,375 |
