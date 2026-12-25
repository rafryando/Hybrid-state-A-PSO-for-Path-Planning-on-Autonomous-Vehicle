Keputusan menurut aturan terkunci: **P>B5**.

Instans tanpa henti (tidak dipakai): 0. Jalur P>B5 yang berasal dari P identik dengan P pada seed 0: 21 dari 21.

### Tabel 1. Uji utama

| Uji | Ukuran | Varian | Lawan | n | Nilai varian | Nilai lawan | Varian lebih baik | Lawan lebih baik | p Holm | Mendukung varian |
|---|---|---|---|---|---|---|---|---|---|---|
| U1 | SR R8 di L4 | P>B5 | P | 40 | 100% | 22% | 31 | 0 | < 0,001 | ya |
| U2 | SR R8 di L4 | B5 | P | 40 | 100% | 22% | 31 | 0 | < 0,001 | ya |
| U3 | t_r8 di L4 (s, median) | P>B5 | P | 40 | 4,398 | 37,129 | 40 | 0 | < 0,001 | ya |
| U4 | J di L1 5 m (median) | P>B5 | B5 | 21 | 0,205 | 0,254 | 20 | 1 | < 0,001 | ya |

### Tabel 2. Syarat keamanan

| varian | jalur terkirim | pelanggaran | tidak valid | d_min | d_min audit | terkirim di L5 | gagal padahal P berhasil | lolos |
|---|---|---|---|---|---|---|---|---|
| P | 900 | 0 | 0 | 0,3846 | 0,3846 | 0 | 0 | ya |
| B5 | 101 | 0 | 0 | 0,3264 | 0,3264 | 0 | 0 | ya |
| P>B5 | 101 | 0 | 0 | 0,3590 | 0,3590 | 0 | 0 | ya |

### Tabel 3. SR dan waktu R8

| s_rejoin | Skenario | R8 | n | Rute baru | SR [95% CP] | dari B5 | t_r8 median (s) | p95 (s) | maks (s) |
|---|---|---|---|---|---|---|---|---|---|
| 10 m | L1 | B5 | 21 | 21 | 100% [84; 100] | 21 | 0,70 | 0,92 | 0,97 |
| 10 m | L1 | P | 21 | 21 | 100% [84; 100] | 0 | 2,25 | 2,92 | 3,54 |
| 10 m | L1 | P>B5 | 21 | 21 | 100% [84; 100] | 0 | 2,28 | 3,07 | 3,71 |
| 10 m | L4 | B5 | 40 | 40 | 100% [91; 100] | 40 | 2,28 | 2,64 | 2,74 |
| 10 m | L4 | P | 40 | 9 | 22% [11; 38] | 0 | 37,13 | 46,03 | 50,19 |
| 10 m | L4 | P>B5 | 40 | 40 | 100% [91; 100] | 40 | 4,40 | 4,89 | 5,11 |
| 10 m | L5 | B5 | 21 | 0 | 0% [0; 16] | 0 | 0,21 | 0,25 | 0,25 |
| 10 m | L5 | P | 21 | 0 | 0% [0; 16] | 0 | 0,01 | 0,01 | 0,01 |
| 10 m | L5 | P>B5 | 21 | 0 | 0% [0; 16] | 0 | 0,21 | 0,26 | 0,26 |
| RP2-B | L4 | B5 | 40 | 40 | 100% [91; 100] | 40 | 2,25 | 2,67 | 2,80 |
| RP2-B | L4 | P>B5 | 40 | 40 | 100% [91; 100] | 40 | 4,17 | 4,92 | 5,10 |

Di L5 hasil yang benar adalah 0 rute baru (HOLD dipertahankan).

### Tabel 4. Mutu rute baru (median antar instans dari median seed)

| Skenario | Instans | R8 | n | J | Panjang (m) | Clearance rata-rata (m) | J_smooth (1/m³) | Ganti mode | Tanda henti |
|---|---|---|---|---|---|---|---|---|---|
| L1 | semua yang berhasil | P | 21 | 0,205 | 36,5 | 2,53 | 0,09 | 0,0 | 0,0 |
| L1 | semua yang berhasil | B5 | 21 | 0,254 | 36,4 | 2,73 | 1,10 | 0,0 | 0,0 |
| L1 | semua yang berhasil | P>B5 | 21 | 0,205 | 36,5 | 2,53 | 0,09 | 0,0 | 0,0 |
| L1 | berhasil di ketiganya | P | 21 | 0,205 | 36,5 | 2,53 | 0,09 | 0,0 | 0,0 |
| L1 | berhasil di ketiganya | B5 | 21 | 0,254 | 36,4 | 2,73 | 1,10 | 0,0 | 0,0 |
| L1 | berhasil di ketiganya | P>B5 | 21 | 0,205 | 36,5 | 2,53 | 0,09 | 0,0 | 0,0 |
| L4 | semua yang berhasil | P | 9 | 0,632 | 110,2 | 1,35 | 43,62 | 3,0 | 5,0 |
| L4 | semua yang berhasil | B5 | 40 | 0,286 | 127,2 | 1,31 | 4,86 | 6,0 | 6,0 |
| L4 | semua yang berhasil | P>B5 | 40 | 0,286 | 127,2 | 1,31 | 4,86 | 6,0 | 6,0 |
| L4 | berhasil di ketiganya | P | 9 | 0,632 | 110,2 | 1,35 | 43,62 | 3,0 | 5,0 |
| L4 | berhasil di ketiganya | B5 | 9 | 0,286 | 131,5 | 1,34 | 4,90 | 6,0 | 6,0 |
| L4 | berhasil di ketiganya | P>B5 | 9 | 0,286 | 131,5 | 1,34 | 4,90 | 6,0 | 6,0 |

J hanya terdefinisi bila P₀ Hybrid A* ada, karena dinormalkan terhadapnya.
