# Pembanding tambahan: A*-PSO dasar dan Field D* + DWA

### Tabel 0. Pemeriksaan jalur B4, B5, dan RP3 yang dikirim

| Pemeriksaan | Nilai | dari |
|---|---|---|
| Pelanggaran kinematika pada jalur terkirim | 0 | 979 |
| Clearance poligon minimum menurut validator (m) | 0,3000 | 833 |
| Clearance poligon minimum menurut audit terpisah (m) | 0,3026 | 393 |
| Jalur terkirim di L5 | 0 | 42 |

Pengulangan seed 0 untuk B0–B3 dan P: 910 dari 910 run memberi status dan J yang sama persis dengan data lama.

### Tabel 1. SR perencanaan global

| Skenario | n | B0 | B1 | B2 | B3 | B4 | B5 | P |
|---|---|---|---|---|---|---|---|---|
| G1 terbuka | 21 | 100% | 100% | 0% | 100% | 0% | 100% | 100% |
| G2 10% | 21 | 95% | 95% | 26% | 95% | 26% | 90% | 95% |
| G2 20% | 21 | 67% | 67% | 3% | 67% | 3% | 57% | 67% |
| G2 30% | 21 | 43% | 43% | 1% | 43% | 1% | 29% | 43% |
| G3 1.7x | 21 | 48% | 48% | 11% | 48% | 11% | 43% | 48% |
| G3 2.0x | 21 | 100% | 100% | 21% | 100% | 19% | 95% | 100% |
| G3 2.5x | 21 | 100% | 100% | 22% | 100% | 22% | 100% | 100% |
| G4 U | 21 | 100% | 100% | 0% | 100% | 0% | 95% | 100% |
| G5 kampus | 14 | 100% | 100% | 22% | 100% | 21% | 100% | 100% |
| Semua G | 182 | 83% | 83% | 11% | 83% | 11% | 78% | 83% |

SR = run dengan jalur lolos validator / semua run. B0, B1, B3, P punya cadangan P₀ yang sama; B2, B4, B5 tidak punya cadangan.

### Tabel 2. McNemar SR per instans, P vs B4 dan B5

| Kelompok | Lawan | n | Berhasil usulan | Berhasil lawan | Hanya usulan | Hanya lawan | p Holm |
|---|---|---|---|---|---|---|---|
| G1 | B4 | 21 | 21 | 0 | 21 | 0 | < 0,001 |
| G1 | B5 | 21 | 21 | 21 | 0 | 0 | 1,000 |
| G2 | B4 | 63 | 43 | 7 | 36 | 0 | < 0,001 |
| G2 | B5 | 63 | 43 | 37 | 7 | 1 | 0,070 |
| G3 | B4 | 63 | 52 | 10 | 43 | 1 | < 0,001 |
| G3 | B5 | 63 | 52 | 50 | 2 | 0 | 0,500 |
| G4 | B4 | 21 | 21 | 0 | 21 | 0 | < 0,001 |
| G4 | B5 | 21 | 21 | 20 | 1 | 0 | 1,000 |
| G5 | B4 | 14 | 14 | 3 | 11 | 0 | 0,002 |
| G5 | B5 | 14 | 14 | 14 | 0 | 0 | 1,000 |
| Semua | B4 | 182 | 151 | 20 | 132 | 1 | < 0,001 |
| Semua | B5 | 182 | 151 | 142 | 10 | 1 | 0,012 |

### Tabel 3. Kualitas jalur, instans yang berhasil di B0, B1, B3, B5, dan P

| Kelompok | Metode | n | J | Panjang (m) | Clearance min d_k (m) | Clearance rata-rata (m) | J_smooth (1/m³) | J_steering (rad²/m) | κ maks (1/m) | Ganti mode | Tanda henti | run dengan mundur |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Semua | B0 | 141 | 0,630 | 26,00 | 0,352 | 1,896 | 14,325 | 27,412 | 0,333 | 1,000 | 3,000 | 60% |
| Semua | B1 | 141 | 0,615 | 25,89 | 0,352 | 1,926 | 8,204 | 15,835 | 0,333 | 1,000 | 2,000 | 60% |
| Semua | B3 | 141 | 0,222 | 25,71 | 0,410 | 1,961 | 0,174 | 0,329 | 0,333 | 1,000 | 1,000 | 60% |
| Semua | B5 | 141 | 0,321 | 35,19 | 0,410 | 1,955 | 2,190 | 4,238 | 0,333 | 2,000 | 2,000 | 63% |
| Semua | P | 141 | 0,222 | 25,75 | 0,410 | 1,963 | 0,175 | 0,339 | 0,332 | 1,000 | 1,000 | 60% |

Median 30 seed per instans lalu median antar instans. Per kelompok: `3_kualitas_instans_sama.csv`.

### Tabel 4. Uji Wilcoxon berpasangan P vs B4 dan B5 (p Holm)

| Kelompok | Metrik | Lawan | n | Median usulan | Median lawan | Δm (%) | r | p Holm | Kesimpulan |
|---|---|---|---|---|---|---|---|---|---|
| Semua | J | B4 | 29 | 0,214 | 0,244 | 12,3 | 0,75 | < 0,001 | usulan lebih baik |
| Semua | J | B5 | 141 | 0,222 | 0,321 | 30,9 | 0,60 | < 0,001 | usulan lebih baik |
| Semua | Panjang (m) | B4 | 29 | 24,962 | 23,677 | -5,4 | -0,96 | < 0,001 | usulan lebih buruk |
| Semua | Panjang (m) | B5 | 141 | 25,748 | 35,194 | 26,8 | 0,74 | < 0,001 | usulan lebih baik |
| Semua | Clearance min d_k (m) | B4 | 29 | 0,410 | 0,141 | -190,0 | 1,00 | < 0,001 | usulan lebih baik |
| Semua | Clearance min d_k (m) | B5 | 141 | 0,410 | 0,410 | 0,0 | 0,26 | 0,008 | usulan lebih baik |
| Semua | Clearance rata-rata (m) | B4 | 29 | 2,041 | 2,223 | 8,2 | 0,56 | 0,015 | usulan lebih baik |
| Semua | Clearance rata-rata (m) | B5 | 141 | 1,963 | 1,955 | -0,4 | 0,25 | 0,015 | usulan lebih baik |
| Semua | J_smooth (1/m³) | B4 | 29 | 0,061 | 0,013 | -355,4 | -0,92 | < 0,001 | usulan lebih buruk |
| Semua | J_smooth (1/m³) | B5 | 141 | 0,175 | 2,190 | 92,0 | 0,50 | < 0,001 | usulan lebih baik |
| Semua | J_steering (rad²/m) | B4 | 29 | 0,114 | 0,025 | -354,1 | -0,92 | < 0,001 | usulan lebih buruk |
| Semua | J_steering (rad²/m) | B5 | 141 | 0,339 | 4,238 | 92,0 | 0,50 | < 0,001 | usulan lebih baik |
| Semua | κ maks (1/m) | B4 | 29 | 0,315 | 0,179 | -76,0 | -0,96 | < 0,001 | usulan lebih buruk |
| Semua | κ maks (1/m) | B5 | 141 | 0,332 | 0,333 | 0,4 | 0,83 | < 0,001 | usulan lebih baik |
| Semua | Ganti mode | B4 | 29 | 0,000 | 0,000 | – | -1,00 | 0,005 | usulan lebih buruk |
| Semua | Ganti mode | B5 | 141 | 1,000 | 2,000 | 50,0 | 0,65 | < 0,001 | usulan lebih baik |
| Semua | Tanda henti | B4 | 29 | 0,000 | 0,000 | – | -1,00 | 0,005 | usulan lebih buruk |
| Semua | Tanda henti | B5 | 141 | 1,000 | 2,000 | 50,0 | 0,47 | < 0,001 | usulan lebih baik |

Hanya instans yang berhasil di kedua metode; untuk B4 itu bagian kecil dan mudah, jadi hasilnya bersyarat.

### Tabel 5. Faktorial 2×2: kandidat PSO yang lolos validator tanpa cadangan P₀

| Kelompok | n | A* + PSO standar (B4) | A* + SIW/SOBL (B2) | Hybrid A* + PSO standar (B3) | Hybrid A* + SIW/SOBL (P) | efek Hybrid A* (poin) | p depan | efek SIW/SOBL (poin) | p PSO |
|---|---|---|---|---|---|---|---|---|---|
| G1 | 21 | 0,0% | 0,0% | 100,0% | 100,0% | 100,0 | < 0,001 | 0,0 | 1,000 |
| G2 | 63 | 9,8% | 10,1% | 41,8% | 47,2% | 34,6 | < 0,001 | 2,8 | 0,004 |
| G3 | 63 | 17,3% | 17,9% | 67,2% | 70,3% | 51,1 | < 0,001 | 1,9 | 0,065 |
| G4 | 21 | 0,5% | 0,0% | 49,4% | 49,8% | 49,4 | < 0,001 | 0,0 | 0,861 |
| G5 | 14 | 21,4% | 21,7% | 86,0% | 89,5% | 66,2 | 0,001 | 1,9 | 0,437 |
| Semua | 182 | 11,1% | 11,4% | 61,6% | 64,9% | 52,0 | < 0,001 | 1,8 | 0,008 |

Efek = selisih rata-rata antar taraf faktor (poin persen); p Wilcoxon per instans tanpa koreksi antar kelompok. Faktor depan tidak murni: B2/B4 juga memakai partikel (dx, dy) dan fungsi waktu gerak, B3/P memakai geseran normal dan J.

### Tabel 6a. Alasan penolakan keluarga A*-PSO

| Metode | run | lolos | κ > κ_max | laju kemudi | clearance < 0,3 m | hanya clearance |
|---|---|---|---|---|---|---|
| B2 | 5460 | 11% | 71% | 48% | 63% | 17% |
| B4 | 5460 | 11% | 71% | 49% | 59% | 18% |

### Tabel 6b. Hasil B5 per kelompok (jumlah instans)

| Kelompok | batas_panjang | ok | pose_tujuan_tidak_tercapai | terjebak |
|---|---|---|---|---|
| G1 | 0 | 21 | 0 | 0 |
| G2 | 2 | 37 | 2 | 22 |
| G3 | 11 | 50 | 0 | 2 |
| G4 | 0 | 20 | 1 | 0 |
| G5 | 0 | 14 | 0 | 0 |

### Tabel 7. Waktu perencanaan global (seed 0, semua metode berselang-seling pada beban yang sama, run berhasil)

| Kelompok | Metode | run | t_global median (s) | p95 (s) | maks (s) | pencarian median (s) |
|---|---|---|---|---|---|---|
| G5 | B0 | 14 | 0,76 | 1,21 | 1,33 | 0,165 |
| G5 | B1 | 14 | 1,08 | 1,80 | 1,80 | 0,165 |
| G5 | B2 | 3 | 0,15 | 0,22 | 0,23 | 0,012 |
| G5 | B3 | 14 | 11,80 | 21,58 | 22,41 | 0,165 |
| G5 | B4 | 2 | 0,10 | 0,14 | 0,15 | 0,015 |
| G5 | B5 | 14 | 2,96 | 4,22 | 4,23 | 0,439 |
| G5 | P | 14 | 18,77 | 34,41 | 36,87 | 0,165 |
| Semua | B0 | 151 | 0,22 | 11,97 | 25,14 | 0,105 |
| Semua | B1 | 151 | 0,37 | 12,10 | 25,29 | 0,105 |
| Semua | B2 | 22 | 0,09 | 0,22 | 0,30 | 0,003 |
| Semua | B3 | 151 | 0,92 | 17,23 | 26,34 | 0,105 |
| Semua | B4 | 20 | 0,08 | 0,15 | 0,17 | 0,003 |
| Semua | B5 | 142 | 0,65 | 2,37 | 4,23 | 0,055 |
| Semua | P | 151 | 1,51 | 20,96 | 36,87 | 0,105 |

B5: pencarian = Field D*, sisanya simulasi DWA seluruh rute.

### Tabel 6c. Eksploratif: B4 dengan dan tanpa syarat heading awal/tujuan (seed 0)

| Kelompok | bebas | diminta |
|---|---|---|
| G1 | 100% | 0% |
| G2 | 29% | 10% |
| G3 | 51% | 19% |
| G4 | 5% | 0% |
| G5 | 29% | 14% |
| Semua | 42% | 11% |

bebas = heading ujung mengikuti arah ruas A* pertama/terakhir, jadi jalur tidak lagi memenuhi pose awal dan tujuan yang diminta.

### Tabel 8. Perencanaan ulang per skenario (147 instans evaluasi + 126 instans baru)

| Skenario | Strategi | instans | tanpa HOLD | SR akhir | run dengan mundur | % jalur diganti | tanda henti |
|---|---|---|---|---|---|---|---|
| L1 10 m | RP0 | 42 | 100% | 100% | 0% | 94 | 3,0 |
| L1 10 m | RP1 | 42 | 100% | 100% | 0% | 94 | 0,0 |
| L1 10 m | RP2 | 42 | 100% | 100% | 24% | 40 | 1,0 |
| L1 10 m | RP2-B | 21 | 100% | 100% | 0% | 43 | 0,0 |
| L1 10 m | RP3 | 42 | 100% | 100% | 0% | 94 | 0,0 |
| L1 15 m | RP0 | 42 | 100% | 100% | 2% | 94 | 3,0 |
| L1 15 m | RP1 | 42 | 100% | 100% | 2% | 94 | 0,0 |
| L1 15 m | RP2 | 42 | 100% | 100% | 45% | 47 | 1,0 |
| L1 15 m | RP2-B | 21 | 100% | 100% | 10% | 50 | 0,0 |
| L1 15 m | RP3 | 42 | 100% | 100% | 0% | 94 | 0,0 |
| L1 5 m | RP0 | 21 | 0% | 100% | – | – | – |
| L1 5 m | RP1 | 21 | 0% | 100% | – | – | – |
| L1 5 m | RP2 | 21 | 0% | 100% | – | – | – |
| L1 5 m | RP3 | 21 | 0% | 100% | – | – | – |
| L2 koridor | RP0 | 42 | 100% | 100% | 24% | 95 | 3,0 |
| L2 koridor | RP1 | 42 | 100% | 100% | 24% | 95 | 0,0 |
| L2 koridor | RP2 | 42 | 100% | 100% | 100% | 40 | 3,0 |
| L2 koridor | RP2-B | 21 | 100% | 100% | 33% | 51 | 1,0 |
| L2 koridor | RP3 | 42 | 98% | 100% | 0% | 95 | 0,0 |
| L3 dua | RP0 | 42 | 100% | 100% | 7% | 94 | 5,5 |
| L3 dua | RP1 | 42 | 100% | 100% | 8% | 94 | 0,0 |
| L3 dua | RP2 | 42 | 88% | 100% | 58% | 73 | 3,0 |
| L3 dua | RP2-B | 21 | 100% | 100% | 20% | 77 | 1,0 |
| L3 dua | RP3 | 42 | 100% | 100% | 2% | 94 | 0,0 |
| L4 alternatif | RP0 | 42 | 0% | 40% | – | – | – |
| L4 alternatif | RP1 | 42 | 0% | 40% | – | – | – |
| L4 alternatif | RP2 | 42 | 0% | 24% | – | – | – |
| L4 alternatif | RP2-B | 21 | 0% | 19% | – | – | – |
| L4 alternatif | RP3 | 42 | 0% | 100% | – | – | – |
| L5 tertutup | RP0 | 42 | 0% | 100% | – | – | – |
| L5 tertutup | RP1 | 42 | 0% | 100% | – | – | – |
| L5 tertutup | RP2 | 42 | 0% | 100% | – | – | – |
| L5 tertutup | RP2-B | 21 | 0% | 100% | – | – | – |
| L5 tertutup | RP3 | 42 | 0% | 100% | – | – | – |
| Semua kecuali L5 | RP0 | 231 | 73% | 89% | 8% | 94 | 3,0 |
| Semua kecuali L5 | RP1 | 231 | 73% | 89% | 8% | 94 | 0,0 |
| Semua kecuali L5 | RP2 | 231 | 71% | 86% | 57% | 43 | 2,0 |
| Semua kecuali L5 | RP2-B | 105 | 80% | 84% | 16% | 51 | 1,0 |
| Semua kecuali L5 | RP3 | 231 | 72% | 100% | 1% | 94 | 0,0 |

RP2 = s_rejoin 10 m (default), RP2-B hanya ada di 126 instans baru. Mundur, % diganti, dan henti hanya untuk run tanpa HOLD yang mengganti jalur.

### Tabel 9. Waktu perencanaan ulang (seed 0, strategi berselang-seling pada beban yang sama)

| Skenario | Strategi | run | t_rep median (s) | p95 (s) | maks (s) | Field D* saja, median (s) | Field D* saja, maks (s) |
|---|---|---|---|---|---|---|---|
| L1 10/15 m, L2, L3 | RP0 | 168 | 0,106 | 0,362 | 0,911 | – | – |
| L1 10/15 m, L2, L3 | RP1 | 168 | 0,961 | 1,014 | 1,045 | – | – |
| L1 10/15 m, L2, L3 | RP2 | 168 | 0,735 | 0,942 | 1,013 | – | – |
| L1 10/15 m, L2, L3 | RP3 | 168 | 0,531 | 0,960 | 1,429 | 0,056 | 0,310 |
| L4 | RP0 | 42 | 1,007 | 1,012 | 1,041 | – | – |
| L4 | RP1 | 42 | 1,008 | 1,010 | 1,011 | – | – |
| L4 | RP2 | 42 | 0,023 | 0,032 | 0,037 | – | – |
| L4 | RP3 | 42 | 1,040 | 1,047 | 1,058 | 0,151 | 0,308 |
| L5 | RP0 | 42 | 0,005 | 0,006 | 0,009 | – | – |
| L5 | RP1 | 42 | 0,004 | 0,006 | 0,008 | – | – |
| L5 | RP2 | 42 | 0,041 | 0,054 | 0,074 | – | – |
| L5 | RP3 | 42 | 0,228 | 0,368 | 0,411 | 0,227 | 0,410 |

t_rep RP3 mencakup simulasi DWA sampai tujuan dan validasi. Bila DWA dijalankan daring, perintah pertama siap setelah Field D* saja.

### Tabel 10. McNemar RP2 vs RP3 (L1–L4)

| SR | Kelompok | Lawan | n | Berhasil usulan | Berhasil lawan | Hanya usulan | Hanya lawan | p Holm |
|---|---|---|---|---|---|---|---|---|
| tanpa HOLD | L1 | RP3 | 105 | 84 | 84 | 0 | 0 | 1,000 |
| tanpa HOLD | L2 | RP3 | 42 | 42 | 41 | 1 | 0 | 1,000 |
| tanpa HOLD | L3 | RP3 | 42 | 37 | 42 | 0 | 5 | 0,062 |
| tanpa HOLD | L4 | RP3 | 42 | 0 | 0 | 0 | 0 | 1,000 |
| tanpa HOLD | Semua | RP3 | 231 | 163 | 167 | 1 | 5 | 0,219 |
| akhir | L1 | RP3 | 105 | 105 | 105 | 0 | 0 | 1,000 |
| akhir | L2 | RP3 | 42 | 42 | 42 | 0 | 0 | 1,000 |
| akhir | L3 | RP3 | 42 | 42 | 42 | 0 | 0 | 1,000 |
| akhir | L4 | RP3 | 42 | 10 | 42 | 0 | 32 | < 0,001 |
| akhir | Semua | RP3 | 231 | 199 | 231 | 0 | 32 | < 0,001 |

### Tabel 11. Uji Wilcoxon berpasangan RP2 dan RP2-B vs RP3 (gabungan)

| Usulan | Kelompok | Metrik | Lawan | n | Median usulan | Median lawan | Δm (%) | r | p Holm | Kesimpulan |
|---|---|---|---|---|---|---|---|---|---|---|
| RP2 | Semua | Deviasi lateral maks (m) | RP3 | 162 | 2,160 | 2,135 | -1,2 | -0,20 | 0,028 | usulan lebih buruk |
| RP2 | Semua | % jalur diganti | RP3 | 162 | 43,478 | 94,076 | 53,8 | 1,00 | < 0,001 | usulan lebih baik |
| RP2 | Semua | Tambahan panjang (m) | RP3 | 162 | 1,559 | 0,347 | -348,7 | -0,90 | < 0,001 | usulan lebih buruk |
| RP2 | Semua | J_smooth (1/m³) | RP3 | 162 | 2,140 | 0,774 | -176,5 | -0,80 | < 0,001 | usulan lebih buruk |
| RP2 | Semua | Ganti mode | RP3 | 162 | 2,000 | 0,000 | – | -1,00 | < 0,001 | usulan lebih buruk |
| RP2 | Semua | Tanda henti | RP3 | 162 | 2,000 | 0,000 | – | -1,00 | < 0,001 | usulan lebih buruk |
| RP2-B | Semua | Deviasi lateral maks (m) | RP3 | 83 | 2,092 | 2,158 | 3,1 | -0,16 | 0,210 | tidak signifikan |
| RP2-B | Semua | % jalur diganti | RP3 | 83 | 50,579 | 94,054 | 46,2 | 1,00 | < 0,001 | usulan lebih baik |
| RP2-B | Semua | Tambahan panjang (m) | RP3 | 83 | 0,697 | 0,371 | -87,9 | -0,70 | < 0,001 | usulan lebih buruk |
| RP2-B | Semua | J_smooth (1/m³) | RP3 | 83 | 1,340 | 0,876 | -52,9 | -0,60 | < 0,001 | usulan lebih buruk |
| RP2-B | Semua | Ganti mode | RP3 | 83 | 0,000 | 0,000 | – | -1,00 | < 0,001 | usulan lebih buruk |
| RP2-B | Semua | Tanda henti | RP3 | 83 | 1,000 | 0,000 | – | -1,00 | < 0,001 | usulan lebih buruk |
