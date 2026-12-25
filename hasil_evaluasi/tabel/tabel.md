### Tabel 0. Kriteria keberhasilan perencana

| Kriteria | Hasil | Status |
|---|---|---|
| 1. Nol pelanggaran kinematika | 0 pelanggaran pada 16846 run yang mengirim jalur | terpenuhi |
| 2. d_min ≥ 0,3 m pada semua jalur terkirim | minimum 0,3000 m; audit terpisah semua sampel (965 jalur) minimum 0,3034 m | terpenuhi |
| 3. Median J P < B0 dan B1, p < 0,05 (Holm) | 0,225 vs B0 0,631 (p < 0,001); 0,225 vs B1 0,615 (p < 0,001) | terpenuhi |
| 4. p95 t_rep ≤ 1,0 s (RP2) | p95 0,943 s, maks 1,256 s di container (semua run). Tanpa HOLD instan (L1 10/15 m, L2, L3): p95 1,001 s; L3 saja: 1,069 s. Belum diukur di laptop pengendali | terpenuhi pada semua run; TIDAK bila HOLD instan dikeluarkan |
| 5. Tidak mengirim jalur yang belum lolos validator | 0 dari 6864 run; L5: 0 jalur dikirim | terpenuhi |

### Tabel 1. Tingkat keberhasilan (SR) perencanaan global

| Skenario | n | B0 | B1 | B2 | B3 | P | cadangan P₀ B1 | cadangan P₀ B3 | cadangan P₀ P |
|---|---|---|---|---|---|---|---|---|---|
| G1 terbuka | 21 | 100% | 100% | 0% | 100% | 100% | 33% | 0% | 0% |
| G2 10% | 21 | 95% | 95% | 26% | 95% | 95% | 80% | 30% | 28% |
| G2 20% | 21 | 67% | 67% | 3% | 67% | 67% | 71% | 52% | 38% |
| G2 30% | 21 | 43% | 43% | 1% | 43% | 43% | 67% | 37% | 26% |
| G3 1.7x | 21 | 48% | 48% | 11% | 48% | 48% | 50% | 37% | 24% |
| G3 2.0x | 21 | 100% | 100% | 21% | 100% | 100% | 38% | 23% | 18% |
| G3 2.5x | 21 | 100% | 100% | 22% | 100% | 100% | 48% | 5% | 8% |
| G4 U | 21 | 100% | 100% | 0% | 100% | 100% | 81% | 51% | 50% |
| G5 kampus | 14 | 100% | 100% | 22% | 100% | 100% | 64% | 14% | 10% |
| Semua G | 182 | 83% | 83% | 11% | 83% | 83% | 58% | 26% | 22% |

SR = run dengan jalur lolos validator / semua run. B0, B1, B3, dan P selalu punya SR sama karena memakai P₀ yang sama dan P₀ menjadi cadangan. Cadangan P₀ = persen run berhasil yang mengirim P₀ karena jalur optimasinya ditolak.

### Tabel 2. Kualitas jalur global (median antar instans yang berhasil di B0, B1, B3, dan P)

| Kelompok | Metode | n | J | Panjang (m) | Clearance min d_k (m) | Clearance rata-rata (m) | J_smooth (1/m³) | J_steering (rad²/m) | κ maks (1/m) | Ganti mode | Tanda henti | t_global (s) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| G1 | B0 | 21 | 0,600 | 17,73 | 2,810 | 7,128 | 2,512 | 4,751 | 0,250 | 1,000 | 3,000 | 0,02 |
| G1 | B1 | 21 | 0,215 | 17,73 | 2,810 | 7,158 | 0,090 | 0,172 | 0,255 | 1,000 | 1,000 | 0,15 |
| G1 | B3 | 21 | 0,202 | 17,65 | 2,810 | 7,141 | 0,018 | 0,036 | 0,332 | 1,000 | 1,000 | 0,31 |
| G1 | P | 21 | 0,202 | 17,65 | 2,810 | 7,141 | 0,019 | 0,037 | 0,331 | 1,000 | 1,000 | 0,51 |
| G2 | B0 | 43 | 0,646 | 25,30 | 0,291 | 1,040 | 16,845 | 32,307 | 0,333 | 2,000 | 3,000 | 0,17 |
| G2 | B1 | 43 | 0,633 | 25,29 | 0,352 | 1,054 | 14,472 | 27,399 | 0,333 | 2,000 | 3,000 | 0,41 |
| G2 | B3 | 43 | 0,246 | 24,94 | 0,352 | 1,163 | 0,342 | 0,657 | 0,333 | 2,000 | 3,000 | 0,59 |
| G2 | P | 43 | 0,245 | 24,94 | 0,352 | 1,163 | 0,283 | 0,544 | 0,333 | 2,000 | 3,000 | 1,16 |
| G3 | B0 | 52 | 0,632 | 27,15 | 0,352 | 2,388 | 13,770 | 26,555 | 0,333 | 0,000 | 3,000 | 0,23 |
| G3 | B1 | 52 | 0,240 | 27,04 | 0,352 | 2,417 | 0,529 | 1,014 | 0,326 | 0,000 | 1,000 | 0,41 |
| G3 | B3 | 52 | 0,225 | 26,51 | 0,410 | 2,446 | 0,144 | 0,278 | 0,332 | 0,000 | 0,500 | 0,99 |
| G3 | P | 52 | 0,226 | 26,51 | 0,410 | 2,465 | 0,149 | 0,288 | 0,332 | 0,000 | 0,500 | 1,60 |
| G4 | B0 | 21 | 0,627 | 29,83 | 0,352 | 1,572 | 22,385 | 43,163 | 0,333 | 1,000 | 3,000 | 7,87 |
| G4 | B1 | 21 | 0,623 | 29,87 | 0,352 | 1,602 | 18,203 | 35,352 | 0,333 | 1,000 | 3,000 | 8,04 |
| G4 | B3 | 21 | 0,452 | 29,86 | 0,410 | 1,667 | 12,651 | 24,353 | 0,333 | 1,000 | 3,000 | 8,83 |
| G4 | P | 21 | 0,438 | 29,86 | 0,410 | 1,693 | 12,148 | 23,442 | 0,333 | 1,000 | 3,000 | 9,68 |
| G5 | B0 | 14 | 0,640 | 166,55 | 0,321 | 1,247 | 53,882 | 102,151 | 0,333 | 0,000 | 3,000 | 0,73 |
| G5 | B1 | 14 | 0,635 | 166,55 | 0,352 | 1,360 | 32,708 | 61,748 | 0,333 | 0,000 | 1,000 | 1,02 |
| G5 | B3 | 14 | 0,226 | 166,13 | 0,352 | 1,343 | 0,490 | 0,929 | 0,294 | 0,000 | 0,000 | 13,00 |
| G5 | P | 14 | 0,229 | 166,09 | 0,352 | 1,354 | 0,440 | 0,828 | 0,281 | 0,000 | 0,000 | 22,66 |
| Semua | B0 | 151 | 0,631 | 26,36 | 0,352 | 1,857 | 14,879 | 28,566 | 0,333 | 1,000 | 3,000 | 0,22 |
| Semua | B1 | 151 | 0,615 | 26,36 | 0,352 | 1,897 | 9,178 | 17,697 | 0,333 | 1,000 | 2,000 | 0,41 |
| Semua | B3 | 151 | 0,224 | 26,25 | 0,410 | 1,907 | 0,214 | 0,409 | 0,333 | 1,000 | 1,000 | 0,97 |
| Semua | P | 151 | 0,225 | 26,25 | 0,410 | 1,897 | 0,224 | 0,426 | 0,332 | 1,000 | 1,000 | 1,57 |

Median 30 seed per instans, lalu median antar instans. IQR ada di `2_kualitas_global.csv`. B2 tidak dimuat karena SR-nya jauh lebih rendah (Tabel 1). d_k memakai tiga lingkaran dan lebih ketat daripada poligon; batas 0,3 m diperiksa validator dengan poligon.

### Tabel 3. Uji Wilcoxon berpasangan P vs pembanding (p terkoreksi Holm)

| Kelompok | Metrik | Lawan | n | Median usulan | Median lawan | Δm (%) | r | p Holm | Kesimpulan |
|---|---|---|---|---|---|---|---|---|---|
| G1 | J | B0 | 21 | 0,202 | 0,600 | 66,3 | 1,00 | < 0,001 | usulan lebih baik |
| G1 | J | B1 | 21 | 0,202 | 0,215 | 6,0 | 1,00 | < 0,001 | usulan lebih baik |
| G1 | J | B2 | 0 | – | – | – | – | – | – |
| G1 | J | B3 | 21 | 0,202 | 0,202 | 0,0 | -0,40 | 0,113 | tidak signifikan |
| G2 | J | B0 | 43 | 0,245 | 0,646 | 62,1 | 1,00 | < 0,001 | usulan lebih baik |
| G2 | J | B1 | 43 | 0,245 | 0,633 | 61,3 | 0,78 | < 0,001 | usulan lebih baik |
| G2 | J | B2 | 10 | 0,214 | 0,252 | 14,8 | 0,89 | 0,020 | usulan lebih baik |
| G2 | J | B3 | 43 | 0,245 | 0,246 | 0,5 | 0,08 | 0,665 | tidak signifikan |
| G3 | J | B0 | 52 | 0,226 | 0,632 | 64,3 | 1,00 | < 0,001 | usulan lebih baik |
| G3 | J | B1 | 52 | 0,226 | 0,240 | 6,1 | 0,71 | < 0,001 | usulan lebih baik |
| G3 | J | B2 | 14 | 0,225 | 0,245 | 7,9 | 0,68 | 0,049 | usulan lebih baik |
| G3 | J | B3 | 52 | 0,226 | 0,225 | -0,5 | 0,09 | 0,557 | tidak signifikan |
| G4 | J | B0 | 21 | 0,438 | 0,627 | 30,1 | 1,00 | 0,003 | usulan lebih baik |
| G4 | J | B1 | 21 | 0,438 | 0,623 | 29,7 | 0,66 | 0,053 | tidak signifikan |
| G4 | J | B2 | 0 | – | – | – | – | – | – |
| G4 | J | B3 | 21 | 0,438 | 0,452 | 3,1 | -0,13 | 0,654 | tidak signifikan |
| G5 | J | B0 | 14 | 0,229 | 0,640 | 64,3 | 1,00 | 0,005 | usulan lebih baik |
| G5 | J | B1 | 14 | 0,229 | 0,635 | 64,0 | 0,75 | 0,050 | tidak signifikan |
| G5 | J | B2 | 5 | 0,201 | 0,225 | 10,5 | 0,60 | 0,625 | tidak signifikan |
| G5 | J | B3 | 14 | 0,229 | 0,226 | -1,0 | -0,22 | 0,625 | tidak signifikan |
| Semua | J | B0 | 151 | 0,225 | 0,631 | 64,2 | 1,00 | < 0,001 | usulan lebih baik |
| Semua | J | B1 | 151 | 0,225 | 0,615 | 63,3 | 0,77 | < 0,001 | usulan lebih baik |
| Semua | J | B2 | 29 | 0,214 | 0,244 | 12,3 | 0,76 | < 0,001 | usulan lebih baik |
| Semua | J | B3 | 151 | 0,225 | 0,224 | -0,5 | -0,01 | 0,912 | tidak signifikan |
| Semua | Panjang (m) | B0 | 151 | 26,252 | 26,359 | 0,4 | 0,63 | < 0,001 | usulan lebih baik |
| Semua | Panjang (m) | B1 | 151 | 26,252 | 26,359 | 0,4 | 0,46 | < 0,001 | usulan lebih baik |
| Semua | Panjang (m) | B2 | 29 | 24,962 | 23,669 | -5,5 | -0,96 | < 0,001 | usulan lebih buruk |
| Semua | Panjang (m) | B3 | 151 | 26,252 | 26,252 | 0,0 | -0,03 | 0,724 | tidak signifikan |
| Semua | Clearance min d_k (m) | B0 | 151 | 0,410 | 0,352 | -16,6 | 0,92 | < 0,001 | usulan lebih baik |
| Semua | Clearance min d_k (m) | B1 | 151 | 0,410 | 0,352 | -16,6 | 0,49 | < 0,001 | usulan lebih baik |
| Semua | Clearance min d_k (m) | B2 | 29 | 0,410 | 0,141 | -190,0 | 1,00 | < 0,001 | usulan lebih baik |
| Semua | Clearance min d_k (m) | B3 | 151 | 0,410 | 0,410 | 0,0 | -0,19 | 0,441 | tidak signifikan |
| Semua | Clearance rata-rata (m) | B0 | 151 | 1,897 | 1,857 | -2,1 | 0,74 | < 0,001 | usulan lebih baik |
| Semua | Clearance rata-rata (m) | B1 | 151 | 1,897 | 1,897 | 0,0 | 0,37 | < 0,001 | usulan lebih baik |
| Semua | Clearance rata-rata (m) | B2 | 29 | 2,041 | 2,223 | 8,2 | 0,55 | 0,017 | usulan lebih baik |
| Semua | Clearance rata-rata (m) | B3 | 151 | 1,897 | 1,907 | 0,5 | 0,07 | 0,498 | tidak signifikan |
| Semua | J_smooth (1/m³) | B0 | 151 | 0,224 | 14,879 | 98,5 | 1,00 | < 0,001 | usulan lebih baik |
| Semua | J_smooth (1/m³) | B1 | 151 | 0,224 | 9,178 | 97,6 | 0,78 | < 0,001 | usulan lebih baik |
| Semua | J_smooth (1/m³) | B2 | 29 | 0,056 | 0,013 | -321,0 | -0,86 | < 0,001 | usulan lebih buruk |
| Semua | J_smooth (1/m³) | B3 | 151 | 0,224 | 0,214 | -4,5 | 0,16 | 0,093 | tidak signifikan |
| Semua | J_steering (rad²/m) | B0 | 151 | 0,426 | 28,566 | 98,5 | 1,00 | < 0,001 | usulan lebih baik |
| Semua | J_steering (rad²/m) | B1 | 151 | 0,426 | 17,697 | 97,6 | 0,77 | < 0,001 | usulan lebih baik |
| Semua | J_steering (rad²/m) | B2 | 29 | 0,107 | 0,025 | -326,3 | -0,85 | < 0,001 | usulan lebih buruk |
| Semua | J_steering (rad²/m) | B3 | 151 | 0,426 | 0,409 | -4,3 | 0,15 | 0,128 | tidak signifikan |
| Semua | κ maks (1/m) | B0 | 151 | 0,332 | 0,333 | 0,3 | 0,47 | < 0,001 | usulan lebih baik |
| Semua | κ maks (1/m) | B1 | 151 | 0,332 | 0,333 | 0,3 | -0,10 | 0,307 | tidak signifikan |
| Semua | κ maks (1/m) | B2 | 29 | 0,306 | 0,174 | -75,9 | -0,95 | < 0,001 | usulan lebih buruk |
| Semua | κ maks (1/m) | B3 | 151 | 0,332 | 0,333 | 0,2 | 0,33 | 0,002 | usulan lebih baik |
| Semua | Ganti mode | B0 | 151 | 1,000 | 1,000 | 0,0 | 0,00 | 1,000 | tidak signifikan |
| Semua | Ganti mode | B1 | 151 | 1,000 | 1,000 | 0,0 | 0,00 | 1,000 | tidak signifikan |
| Semua | Ganti mode | B2 | 29 | 0,000 | 0,000 | – | -1,00 | 0,019 | usulan lebih buruk |
| Semua | Ganti mode | B3 | 151 | 1,000 | 1,000 | 0,0 | 0,00 | 1,000 | tidak signifikan |
| Semua | Tanda henti | B0 | 151 | 1,000 | 3,000 | 66,7 | 1,00 | < 0,001 | usulan lebih baik |
| Semua | Tanda henti | B1 | 151 | 1,000 | 2,000 | 50,0 | 0,86 | < 0,001 | usulan lebih baik |
| Semua | Tanda henti | B2 | 29 | 0,000 | 0,000 | – | -1,00 | 0,010 | usulan lebih buruk |
| Semua | Tanda henti | B3 | 151 | 1,000 | 1,000 | 0,0 | 0,53 | 0,054 | tidak signifikan |
| Semua | t_global (s) | B0 | 151 | 1,566 | 0,222 | -605,4 | -1,00 | < 0,001 | usulan lebih buruk |
| Semua | t_global (s) | B1 | 151 | 1,566 | 0,409 | -283,0 | -1,00 | < 0,001 | usulan lebih buruk |
| Semua | t_global (s) | B2 | 29 | 1,313 | 0,113 | -1058,7 | -1,00 | < 0,001 | usulan lebih buruk |
| Semua | t_global (s) | B3 | 151 | 1,566 | 0,965 | -62,3 | -1,00 | < 0,001 | usulan lebih buruk |

Δm = (m_B − m_P)/m_B (Pers. 3.7); positif berarti nilai P lebih kecil. r = rank-biserial, positif berarti P lebih baik sesuai arah metrik. Semua kelompok × metrik ada di `3_uji_global.csv`.

### Tabel 4. McNemar SR per instans (berhasil bila ≥ 15/30 seed), P vs pembanding

| Kelompok | Lawan | n | Berhasil usulan | Berhasil lawan | Hanya usulan | Hanya lawan | p Holm |
|---|---|---|---|---|---|---|---|
| Semua | B0 | 182 | 151 | 151 | 0 | 0 | 1,000 |
| Semua | B1 | 182 | 151 | 151 | 0 | 0 | 1,000 |
| Semua | B2 | 182 | 151 | 21 | 131 | 1 | < 0,001 |
| Semua | B3 | 182 | 151 | 151 | 0 | 0 | 1,000 |

### Tabel 5. Waktu perencanaan global (run berhasil)

| Kelompok | Metode | run | median (s) | p95 (s) | maks (s) | t_pasca median (s) | ekspansi median | iterasi PSO median | deviasi P_s–P₀ median (m) |
|---|---|---|---|---|---|---|---|---|---|
| G5 | B0 | 14 | 0,73 | 1,44 | 1,48 | 0,00 | 745 | – | – |
| G5 | B1 | 14 | 1,02 | 1,97 | 2,26 | 0,23 | 745 | – | – |
| G5 | B2 | 91 | 0,22 | 0,41 | 1,83 | 0,21 | 4521 | 19 | – |
| G5 | B3 | 420 | 12,46 | 23,67 | 31,44 | 10,97 | 745 | 141 | 0,09 |
| G5 | P | 420 | 22,83 | 45,03 | 56,99 | 20,78 | 745 | 136 | 0,09 |
| Semua | B0 | 151 | 0,22 | 12,19 | 18,55 | 0,00 | 600 | – | – |
| Semua | B1 | 151 | 0,41 | 12,44 | 18,80 | 0,14 | 600 | – | – |
| Semua | B2 | 620 | 0,10 | 0,30 | 1,83 | 0,09 | 811 | 20 | – |
| Semua | B3 | 4530 | 0,93 | 18,03 | 31,44 | 0,54 | 600 | 64 | 0,07 |
| Semua | P | 4530 | 1,52 | 20,86 | 56,99 | 1,04 | 600 | 60 | 0,07 |

Semua kelompok ada di `5_waktu_global.csv`.

### Tabel 6. Hasil validator pada kandidat optimasi (sebelum cadangan P₀)

| Metode | kandidat | lolos | κ > κ_max | laju kemudi | kecepatan roda | clearance < 0,3 m |
|---|---|---|---|---|---|---|
| B1 | 151 | 42% | 58% | 20% | 19% | 0% |
| B2 | 5460 | 11% | 71% | 48% | 62% | 63% |
| B3 | 4530 | 74% | 26% | 0% | 0% | 0% |
| P | 4530 | 78% | 22% | 0% | 0% | 0% |

Satu kandidat bisa melanggar lebih dari satu kendala.

### Tabel 6b. Tambahan (eksploratif): P vs B3 per instans

| Ukuran | n | P | B3 | median rasio P/B3 | p (tanpa koreksi) |
|---|---|---|---|---|---|
| Kandidat PSO lolos validator (%) | 151 | 78,2 | 74,2 | 1,00 | 0,027 |
| J kandidat PSO, lolos atau tidak | 151 | 0,222 | 0,222 | 1,00 | 0,941 |
| Waktu PSO + validasi (s) | 151 | 1,046 | 0,541 | 1,93 | < 0,001 |
| Iterasi PSO | 151 | 70,000 | 69,000 | 0,99 | < 0,001 |

Analisis ini tidak direncanakan; dibuat setelah hasil global terlihat, jadi p hanya indikatif.

### Tabel 7. Perencanaan ulang per skenario

| Skenario | Strategi | run | SR tanpa HOLD | HOLD | SR akhir (setelah R8) | t_rep median (s) | t_rep p95 (s) | t_rep maks (s) | PSO dipakai | t pulih median (s) |
|---|---|---|---|---|---|---|---|---|---|---|
| L1 5 m | RP0 | 21 | 0% | 100% | 100% | 0,001 | 0,001 | 0,001 | 0% | 2,4 |
| L1 5 m | RP1 | 630 | 0% | 100% | 100% | 0,001 | 0,001 | 0,001 | 0% | 4,1 |
| L1 5 m | RP2 | 630 | 0% | 100% | 100% | 0,001 | 0,001 | 0,002 | 0% | 4,1 |
| L1 10 m | RP0 | 21 | 100% | 0% | 100% | 0,097 | 0,147 | 0,324 | 0% | – |
| L1 10 m | RP1 | 630 | 100% | 0% | 100% | 0,969 | 1,002 | 1,036 | 100% | – |
| L1 10 m | RP2 | 630 | 100% | 0% | 100% | 0,679 | 0,922 | 1,028 | 98% | 6,3 |
| L1 15 m | RP0 | 21 | 100% | 0% | 100% | 0,097 | 0,276 | 0,315 | 0% | – |
| L1 15 m | RP1 | 630 | 100% | 0% | 100% | 0,964 | 1,020 | 1,044 | 99% | – |
| L1 15 m | RP2 | 630 | 95% | 5% | 100% | 0,817 | 0,956 | 1,015 | 90% | 5,4 |
| L2 koridor | RP0 | 21 | 100% | 0% | 100% | 0,275 | 0,779 | 0,953 | 0% | – |
| L2 koridor | RP1 | 630 | 100% | 0% | 100% | 0,790 | 0,936 | 1,049 | 68% | – |
| L2 koridor | RP2 | 630 | 100% | 0% | 100% | 0,764 | 0,887 | 1,018 | 71% | – |
| L3 dua | RP0 | 21 | 100% | 0% | 100% | 0,097 | 0,217 | 0,271 | 0% | – |
| L3 dua | RP1 | 630 | 100% | 0% | 100% | 0,971 | 1,031 | 1,050 | 100% | – |
| L3 dua | RP2 | 630 | 85% | 15% | 100% | 0,895 | 1,069 | 1,256 | 100% | 4,8 |
| L4 alternatif | RP0 | 21 | 0% | 100% | 43% | 1,009 | 1,012 | 1,014 | 0% | 23,0 |
| L4 alternatif | RP1 | 630 | 0% | 100% | 43% | 1,009 | 1,013 | 1,028 | 0% | 31,6 |
| L4 alternatif | RP2 | 630 | 0% | 100% | 29% | 0,035 | 0,050 | 0,074 | 0% | 35,7 |
| L5 tertutup | RP0 | 21 | 0% | 100% | 100% | 0,005 | 0,007 | 0,008 | 0% | – |
| L5 tertutup | RP1 | 630 | 0% | 100% | 100% | 0,004 | 0,007 | 0,015 | 0% | – |
| L5 tertutup | RP2 | 630 | 0% | 100% | 100% | 0,054 | 0,083 | 0,092 | 0% | – |
| Semua kecuali L5 | RP0 | 126 | 67% | 33% | 90% | 0,110 | 1,010 | 1,014 | 0% | 2,4 |
| Semua kecuali L5 | RP1 | 3780 | 67% | 33% | 90% | 0,956 | 1,013 | 1,050 | 61% | 4,5 |
| Semua kecuali L5 | RP2 | 3780 | 63% | 37% | 88% | 0,532 | 0,948 | 1,256 | 60% | 4,5 |

SR tanpa HOLD = semua kejadian selesai lewat R1–R6. L5: SR akhir = HOLD dipertahankan dan tidak ada jalur dikirim. t pulih = latensi + pengereman + R8, hanya run yang pulih.

### Tabel 8. Kualitas jalur hasil perencanaan ulang (tanpa HOLD)

| Kelompok | Strategi | instans | Deviasi lateral maks (m) | % jalur diganti | Galat sambungan posisi maks (m) | Galat sambungan heading maks (°) | Tambahan panjang (m) | Run dengan mundur | Tanda henti | J_smooth |
|---|---|---|---|---|---|---|---|---|---|---|
| L1 | RP0 | 42 | 2,50 | 94,0 | 0,000 | 0,00 | 0,70 | 2% | 3,0 | 9,31 |
| L1 | RP1 | 42 | 2,65 | 94,0 | 0,000 | 0,00 | 0,56 | 2% | 0,0 | 0,09 |
| L1 | RP2 | 41 | 2,00 | 33,7 | 0,000 | 0,00 | 3,17 | 100% | 3,0 | 0,77 |
| L2 | RP0 | 21 | 1,93 | 94,9 | 0,000 | 0,00 | 0,54 | 24% | 2,0 | 9,31 |
| L2 | RP1 | 21 | 1,86 | 94,9 | 0,000 | 0,00 | 0,42 | 24% | 0,0 | 0,16 |
| L2 | RP2 | 21 | 2,01 | 39,2 | 0,000 | 0,00 | 2,99 | 100% | 3,0 | 16,26 |
| L3 | RP0 | 21 | 2,91 | 93,9 | 0,000 | 0,00 | 1,45 | 10% | 6,0 | 17,23 |
| L3 | RP1 | 21 | 2,60 | 93,8 | 0,000 | 0,00 | 0,86 | 8% | 0,0 | 0,21 |
| L3 | RP2 | 19 | 2,02 | 56,7 | 0,000 | 0,00 | 5,42 | 100% | 6,0 | 13,21 |
| Semua | RP0 | 84 | 2,27 | 94,1 | 0,000 | 0,00 | 0,74 | 10% | 3,0 | 10,43 |
| Semua | RP1 | 84 | 2,26 | 94,1 | 0,000 | 0,00 | 0,54 | 9% | 0,0 | 0,13 |
| Semua | RP2 | 81 | 2,01 | 38,1 | 0,000 | 0,00 | 3,44 | 100% | 3,0 | 5,82 |

### Tabel 9. Uji Wilcoxon berpasangan RP2 vs RP0 dan RP1 (gabungan, p Holm)

| Kelompok | Metrik | Lawan | n | Median usulan | Median lawan | Δm (%) | r | p Holm | Kesimpulan |
|---|---|---|---|---|---|---|---|---|---|
| Semua | t_rep (s) | RP0 | 81 | 0,785 | 0,111 | -607,2 | -0,97 | < 0,001 | usulan lebih buruk |
| Semua | t_rep (s) | RP1 | 81 | 0,785 | 0,960 | 18,2 | 0,83 | < 0,001 | usulan lebih baik |
| Semua | Deviasi lateral maks (m) | RP0 | 81 | 2,013 | 2,266 | 11,2 | 0,62 | < 0,001 | usulan lebih baik |
| Semua | Deviasi lateral maks (m) | RP1 | 81 | 2,013 | 2,262 | 11,0 | 0,64 | < 0,001 | usulan lebih baik |
| Semua | % jalur diganti | RP0 | 81 | 38,135 | 94,136 | 59,5 | 1,00 | < 0,001 | usulan lebih baik |
| Semua | % jalur diganti | RP1 | 81 | 38,135 | 94,136 | 59,5 | 1,00 | < 0,001 | usulan lebih baik |
| Semua | Tambahan panjang (m) | RP0 | 81 | 3,436 | 0,745 | -361,4 | -0,96 | < 0,001 | usulan lebih buruk |
| Semua | Tambahan panjang (m) | RP1 | 81 | 3,436 | 0,542 | -534,2 | -0,97 | < 0,001 | usulan lebih buruk |
| Semua | J_smooth (1/m³) | RP0 | 81 | 5,823 | 10,436 | 44,2 | 0,45 | < 0,001 | usulan lebih baik |
| Semua | J_smooth (1/m³) | RP1 | 81 | 5,823 | 0,138 | -4130,9 | -0,89 | < 0,001 | usulan lebih buruk |
| Semua | Ganti mode | RP0 | 81 | 2,000 | 0,000 | – | -1,00 | < 0,001 | usulan lebih buruk |
| Semua | Ganti mode | RP1 | 81 | 2,000 | 0,000 | – | -1,00 | < 0,001 | usulan lebih buruk |
| Semua | Tanda henti | RP0 | 81 | 3,000 | 3,000 | 0,0 | -0,41 | 0,002 | usulan lebih buruk |
| Semua | Tanda henti | RP1 | 81 | 3,000 | 0,000 | – | -0,99 | < 0,001 | usulan lebih buruk |

Per kelompok ada di `9_uji_replan.csv`.

### Tabel 10. McNemar SR perencanaan ulang RP2 vs RP0 dan RP1 (L1–L4)

| SR | Kelompok | Lawan | n | Berhasil usulan | Berhasil lawan | Hanya usulan | Hanya lawan | p Holm |
|---|---|---|---|---|---|---|---|---|
| tanpa HOLD | Semua | RP0 | 126 | 80 | 84 | 0 | 4 | 0,250 |
| tanpa HOLD | Semua | RP1 | 126 | 80 | 84 | 0 | 4 | 0,250 |
| akhir | Semua | RP0 | 126 | 111 | 114 | 1 | 4 | 0,750 |
| akhir | Semua | RP1 | 126 | 111 | 114 | 1 | 4 | 0,750 |

### Tabel 11. Sensitivitas satu faktor (metode P, set tuning)

| Faktor | run | SR | Cadangan P₀ | pasangan | Δ Panjang (%) | Δ J_smooth (%) | Δ Clearance rata-rata (%) | Δ t_global (%) | Δ J (%) | p J (Wilcoxon) |
|---|---|---|---|---|---|---|---|---|---|---|
| dasar | 180 | 81% | 21% | 29 | 0,0 | 0,0 | 0,0 | 0,0 | 0,00 | – |
| r m 0,1 | 180 | 61% | 50% | 22 | 0,3 | 0,0 | 0,4 | -24,7 | tidak sebanding | – |
| r m 0,4 | 180 | 72% | 30% | 24 | -0,3 | 8,1 | 0,0 | -21,1 | tidak sebanding | – |
| N p 20 | 180 | 81% | 26% | 29 | 0,1 | 0,0 | 0,0 | -44,8 | 0,14 | 0,002 |
| N p 80 | 180 | 81% | 23% | 29 | 0,0 | 0,0 | 0,0 | 64,7 | -0,01 | 0,355 |
| K max 30 | 180 | 81% | 23% | 29 | 0,0 | 0,0 | 0,0 | -25,5 | 0,02 | 0,038 |
| K max 120 | 180 | 81% | 22% | 29 | 0,0 | 0,0 | 0,0 | -8,3 | 0,04 | 0,012 |
| m max 4 | 180 | 81% | 29% | 29 | 0,2 | 2,8 | 0,0 | -0,3 | 0,29 | 0,009 |
| m max 16 | 180 | 81% | 26% | 29 | 0,0 | 0,0 | 0,0 | -23,2 | 0,00 | 0,265 |
| W1 | 180 | 81% | 20% | 29 | 0,0 | -1,2 | 0,0 | -5,6 | tidak sebanding | – |
| W2 | 180 | 81% | 21% | 29 | 0,0 | 0,0 | 0,0 | -4,8 | tidak sebanding | – |
| W3 | 180 | 81% | 21% | 29 | -0,1 | 0,0 | -0,4 | -11,5 | tidak sebanding | – |
| eps 0,1x | 180 | 81% | 21% | 29 | 0,0 | 0,0 | 0,0 | -8,7 | tidak sebanding | – |
| eps 10x | 180 | 81% | 21% | 29 | 0,0 | 0,0 | 0,0 | -18,5 | tidak sebanding | – |

Δ = median selisih relatif berpasangan terhadap konfigurasi dasar. J tidak sebanding antar bobot, ε, dan r_m karena bobot atau P₀ penormalnya berubah.
