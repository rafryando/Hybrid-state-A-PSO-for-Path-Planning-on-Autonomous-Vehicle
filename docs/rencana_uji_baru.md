# Rancangan uji rumus s_rejoin pada instans baru

Ditulis dan di-commit **sebelum** instans dijalankan. Skrip: `scripts/uji_baru.py` (definisi tabel dan aturan keputusan ada di sana dan di-commit
bersama dokumen ini). Perubahan setelah data terlihat harus diberi label "tambahan (eksploratif)".

## Mengapa instans baru

Set evaluasi L sudah dipakai dua kali, dan temuannya ikut memicu perubahan s_rejoin. Varian B bahkan dirancang setelah hasil tuning terlihat.
Uji konfirmasi harus memakai instans yang belum pernah dilihat.

## Data

- Generator sama dengan Tabel 3.8, seed induk baru 20261226, id berprefiks `baru-`, disimpan di `data/scenarios_baru/`.
- 21 instans per variasi (sama dengan ukuran set evaluasi): L1 10 m, L1 15 m, L2, L3, L4, L5 = **126 instans**.
- L1 5 m tidak diikutkan: semua strategi HOLD di R3 (jarak k_a ke k_hit < d_stop + d_margin) sebelum s_rejoin dihitung.
- Config dasar `configs/planner_evaluasi_sr10.yaml`. Strategi stokastik 30 seed, RP0 satu kali: 126 × (4 × 30 + 1) = **15.246 eksekusi**.
- Semua strategi berjalan berselang-seling per instans dalam satu proses (3 proses paralel), jadi waktunya sebanding.

| Nama | Strategi |
|---|---|
| RP2-10 | RP2, s_rejoin 10 m dari sampel tabrakan pertama (config aktif) |
| RP2-A | RP2, s_rejoin 5,14 m dari akhir ruas tertutup |
| RP2-B | RP2, s_rejoin 6 m dari akhir ruas tertutup, tujuan sebagai titik sambung cadangan |
| RP0, RP1 | ulang penuh tanpa dan dengan PSO |

## Uji utama

Ukuran: laju mundur per instans (persen seed yang perbaikannya memuat ganti arah), instans tanpa HOLD di kedua strategi.
Wilcoxon berpasangan dua sisi (Pratt), Holm atas tiga uji, α = 0,05.

- U1: RP2-A vs RP2-10
- U2: RP2-B vs RP2-10
- U3: RP2-B vs RP2-A

## Syarat keamanan

1. Laju tanpa HOLD (L1–L3, rerata per instans) tidak lebih rendah dari RP2-10 lebih dari 5 poin: batas bawah selang bootstrap 95% (10.000 ulangan
   atas instans, seed 0) > −5 poin. Margin 5 poin adalah pilihan peneliti, bukan dari naskah.
2. Nol pelanggaran kinematika, d_min ≥ 0,3 m, semua jalur terkirim lolos validator, dan tidak ada jalur terkirim di L5.

## Aturan keputusan

1. RP2-B dipilih bila U2 dan U3 signifikan dengan laju mundur lebih kecil dan kedua syarat keamanan terpenuhi (juga terhadap RP2-A).
2. Jika tidak, RP2-A dipilih bila U1 signifikan dengan laju mundur lebih kecil dan kedua syarat terpenuhi.
3. Jika tidak, config tetap 10 m.

p95 t_rep dilaporkan tetapi tidak menentukan, karena kriteria 4 mensyaratkan pengukuran di laptop pengendali.

## Uji sekunder

RP2-A dan RP2-B vs RP0 dan RP1 pada metrik Tabel 3.10 (Holm per metrik), termasuk % jalur diganti sebagai klaim utama RP2. Untuk laju mundur dan
tambahan panjang dilaporkan juga selang bootstrap 95% dari selisihnya; hasil "tidak signifikan" tidak akan ditafsirkan sebagai setara.
