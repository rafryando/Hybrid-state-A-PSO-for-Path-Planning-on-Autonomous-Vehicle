# Rancangan uji R8 dengan Field D* + DWA pada instans baru

Ditulis dan di-commit **sebelum** instans dijalankan. Skrip dan analisis: `scripts/uji_r8.py` (di-commit bersama dokumen ini). Perubahan
setelah data terlihat harus diberi label "tambahan (eksploratif)".

## Mengapa instans baru

Gagasan memakai Field D* + DWA di R8 muncul setelah hasil L4 di 273 instans lama (147 evaluasi + 126 `baru-`) terlihat. Menguji ulang di sana
hanya mengulang apa yang sudah diketahui.

## Varian R8

| Nama | Isi |
|---|---|
| P | Hybrid A*-PSO, N_max 200.000 ekspansi (bawaan) |
| B5 | Field D* + DWA saja |
| P>B5 | Hybrid A*-PSO dengan batas 10.000 ekspansi; bila gagal, Field D* + DWA |

Batas 10.000 dipilih dari set tuning (`hasil_evaluasi/uji_r8/tuning.csv`): pilihan terkecil dari {5.000, 10.000, 20.000, 50.000} yang ≥ 2× ekspansi
terbesar pencarian yang berhasil di L1 5 m (3.950). Di sana Hybrid A* juga memberi J lebih kecil daripada B5 di 9 dari 9 instans, sedangkan di L4
ia gagal di 8 dari 9 instans. Konfigurasi B5 tetap yang terkunci di `configs/planner_pembanding.yaml`.

## Data

- Generator Tabel 3.8, seed induk 20261227, id berprefiks `r8-`, disimpan di `data/scenarios_r8/`: L4 40, L1 5 m 21, L5 21 = **82 instans**.
  L1 10/15 m, L2 tidak pernah berhenti dan L3 hanya kadang-kadang, jadi tidak diikutkan.
- RP2 (s_rejoin 10 m, seed 0) dijalankan sekali sampai berhenti; semua varian mulai dari keadaan henti yang sama. Berhasil/gagalnya P ditentukan
  pencarian Hybrid A* yang deterministik, jadi SR dihitung per instans.
- Mutu jalur P: median 30 seed. P>B5 memakai jalur P pada seed yang sama bila pencariannya ≤ 10.000 ekspansi (identik; diperiksa di seed 0).
- Waktu hanya dari seed 0, varian berselang-seling di mesin yang sama.
- Sekunder: P>B5 dan B5 dari keadaan henti RP2-B (s_rejoin 6 m dari akhir ruas) di L4.

## Uji utama (dua sisi, Holm atas empat uji, α = 0,05)

- U1: SR R8 di L4, P>B5 vs P (McNemar eksak)
- U2: SR R8 di L4, B5 vs P (McNemar eksak)
- U3: t_r8 di L4, P>B5 vs P, termasuk run gagal karena kendaraan tetap menunggu (Wilcoxon berpasangan, Pratt)
- U4: J di L1 5 m, P>B5 vs B5 (Wilcoxon berpasangan, Pratt)

## Syarat keamanan

Nol pelanggaran kinematika, d_min ≥ 0,3 m (validator dan audit terpisah), semua jalur terkirim lolos validator, tidak ada jalur terkirim di L5, dan
tidak ada instans (L1 5 m atau L4) yang berhasil dengan P tetapi gagal dengan varian yang dipilih.

## Aturan keputusan

1. **P>B5** bila U1, U3, dan U4 signifikan ke arah P>B5 dan syarat keamanan terpenuhi.
2. Jika tidak, **B5** bila U2 signifikan ke arah B5 dan syarat keamanan terpenuhi (tanpa U4, rantai tidak membenarkan kerumitannya).
3. Jika tidak, **P** tetap dipakai.

Hasil hanya menjadi rekomendasi; config bawaan tidak diubah tanpa persetujuan.

Sekunder tanpa peran dalam keputusan: panjang, J_smooth, ganti mode, tanda henti di L4 dan L1 5 m; selang Clopper-Pearson 95% untuk SR.
