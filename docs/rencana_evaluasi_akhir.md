# Rancangan evaluasi akhir L1–L5 dengan metode final

Ditulis dan di-commit **sebelum** instans dibuat. Skrip dan analisis: `scripts/evaluasi_akhir.py` (di-commit bersama dokumen ini). Perubahan
setelah data terlihat harus diberi label "tambahan (eksploratif)".

## Metode final

`configs/planner_final.yaml`: pencarian, PSO, bobot W2, dan ε dari `planner_evaluasi.yaml` (terkunci lewat prosedur naskah), ditambah perencanaan
ulang RP2-B (s_rejoin 6 m dari akhir ruas tertutup, tujuan sebagai titik sambung cadangan) dan rantai R8 (Hybrid A*-PSO ≤ 10.000 ekspansi, lalu
Field D* + DWA).

Perencanaan **global** tidak berubah: kode dan parameternya sama dengan evaluasi 182 instans G (`hasil_evaluasi/global/`), jadi G tidak diulang.
Pemeriksaan: seed 0 metode P pada G1, G3, dan G5 dijalankan lagi dengan config final dan J-nya harus identik.

## Data

- Generator Tabel 3.8, seed induk 20261228, id berprefiks `akhir-`, disimpan di `data/scenarios_akhir/`.
- 21 instans untuk setiap dari 7 variasi L (L1 5/10/15 m, L2, L3, L4, L5) = **147 instans**, sama dengan ukuran set evaluasi naskah.
- Set evaluasi lama (147) dan dua set uji (126, 82) tidak dipakai karena sudah memengaruhi rancangan metode.
- Stokastik 30 seed, deterministik 1 kali: 147 × (3 × 30 + 2) = **13.524 eksekusi**, berselang-seling, 3 proses.

| Nama | Strategi |
|---|---|
| RP2 | metode final |
| RP2N | RP2 versi naskah: s_rejoin 5,14 m dari k_hit, R8 = Hybrid A*-PSO |
| RP0, RP1 | ulang penuh tanpa dan dengan PSO (naskah), R8 = Hybrid A* dan Hybrid A*-PSO |
| RP3 | Field D* inkremental + DWA (pembanding tambahan) |

## Kriteria dan klaim

Wilcoxon berpasangan per instans (median 30 seed, Pratt) dan McNemar (≥ 15/30 seed), dua sisi, Holm per metrik atas empat lawan (RP0, RP1, RP2N, RP3),
α = 0,05, gabungan semua kelompok. Satu klaim terbukti hanya bila semua lawan yang disebut signifikan ke arah RP2.

| Kode | Klaim | Lawan |
|---|---|---|
| A1 | Nol pelanggaran kinematika pada jalur terkirim (kriteria 1) | – |
| A2 | d_min ≥ 0,3 m menurut validator dan audit terpisah (kriteria 2) | – |
| A3 | Semua jalur terkirim lolos validator; tidak ada jalur di L5 (kriteria 5) | – |
| K4 | p95 t_rep RP2 ≤ 1,0 s pada run yang menghitung perbaikan (L1 10/15 m, L2, L3) (kriteria 4) | – |
| H1 | RP2 mengganti bagian jalur yang lebih kecil | RP0, RP1 |
| H2 | Laju mundur RP2 lebih kecil daripada versi naskah | RP2N |
| H3 | SR akhir L1–L4 RP2 lebih tinggi | RP0, RP1, RP2N |
| H4 | t_rep RP2 lebih kecil | RP1 |

K4 memakai run yang benar-benar menghitung perbaikan, karena HOLD instan (L1 5 m, L4, L5) memperkecil p95 tanpa menunjukkan kecepatan
algoritma. K4 di sini diukur di container; kriteria naskah mensyaratkan laptop pengendali.

A1–A3 diperiksa pada semua strategi. Semua metrik Tabel 3.10 dilaporkan untuk keempat lawan, termasuk yang merugikan RP2.

## Yang tidak bisa disimpulkan dari rancangan ini

- H3 menguji **sistem** RP2 + R8 baru. RP0 dan RP1 memakai R8 naskah, jadi keunggulan di L4 berasal dari R8, bukan dari perbaikan segmen.
- Dari hasil sebelumnya diperkirakan RP2 kalah dari RP3 pada gerak mundur, tambahan panjang, J_smooth, dan tanda henti, dan kalah dari RP0 pada
  t_rep. Perkiraan ini ditulis di muka supaya tidak disembunyikan bila benar.

## Perubahan setelah data terlihat: langkah R7 (2026-12-26)

Ditulis dan di-commit sebelum ulangan dijalankan. Ini **bukan** bagian rancangan semula.

- **Alasan.** Evaluasi pertama memakai kode yang memajukan k_b 2 m per kegagalan, dan RP2N tidak mencoba tujuan. Naskah pascasempro (R7) memajukan
  k_b sejauh s_rejoin dan mencoba tujuan sebelum rute dinyatakan tertutup. Kode disamakan dengan naskah, bukan disetel ke hasil.
- **Cakupan.** Di L1 dan L2 tidak ada run RP2 maupun RP2N yang mencapai R7, jadi 7.728 run itu tetap berlaku. L3, L4, dan L5 diulang untuk
  **kelima** strategi (63 instans, 5.796 run), supaya waktu semua strategi diukur pada kondisi mesin yang sama. Instans, seed, dan config tidak berubah.
- **Data.** Run lama tetap di `runs.csv`; ulangan di `runs_r7.csv`. Analisis memakai L1–L2 dari berkas pertama dan L3–L5 dari berkas kedua.
- **Klaim** dan uji statistik tidak berubah. Klaim yang gugur dilaporkan gugur. RP2N sekarang mengikuti R7 naskah, jadi menjadi lawan yang lebih kuat.
- **Kontrol.** RP0, RP1, dan RP3 tidak memakai R7. Selisih t_rep mereka antara kedua berkas menunjukkan beda kecepatan mesin.
- **Tidak buta.** Uji pendahuluan (`hasil_evaluasi/tambahan/r7_naskah/`) sudah memperlihatkan arah hasil: di L3, HOLD RP2 14 vs 19 dari 630 run.

**Hasil ulangan (ditulis sesudahnya).** Delapan klaim tetap terbukti; ringkasannya di `hasil_evaluasi/RINGKASAN.md`. RP1 ternyata kontrol waktu yang lemah karena t_rep-nya
dibatasi tenggat. Sebagai gantinya dipakai run RP2 yang tidak mencapai R7 di kedua berkas (607 di L3); pemilihan kontrol ini eksploratif.
