# Catatan untuk bimbingan

Hasil yang tidak cocok dengan rancangan naskah. Angka spesifikasi belum diubah.

## 1. Hybrid A* tanpa bobot heuristik lambat pada rute melengkung (Fase 3)

Pengukuran di laptop pengembangan (Python 3.13, tanpa numba), parameter persis Tabel 3.5:

| Kasus | Hasil | Ekspansi | Waktu |
|---|---|---|---|
| Peta kosong, lurus 25 m | analitik RS | 1 | < 0.05 s |
| Koridor L 6 m, belok 90°, ±45 m | berhasil (analitik) | 71 250 | 37 s |
| Kampus 45 → 23 (38 m) | analitik RS | 1 | < 0.1 s |
| Kampus 0 → 45 (93 m) | analitik RS | 1 | < 0.1 s |
| Kampus 1 → 4 (130 m) | analitik RS | 20 | < 0.1 s |
| Kampus 0 → 1 (79 m, jalan melengkung) | gagal pada 60 000 ekspansi | 60 000 | 33 s |

Penyebab: h_h = 0.92 × jarak Dijkstra menyisakan selisih sekitar 8% dari panjang rute, dan
kunci sel memuat κ (5 nilai) dan μ (2 nilai). Semua keadaan di koridor yang biayanya masih di
bawah f* ikut diekspansi. Biaya per ekspansi di Python ±0.5 ms.

Pilihan yang bisa dibahas (belum diterapkan):
- heuristik berbobot (weighted A*, mis. ε = 1.5–2), mengorbankan optimalitas terbatas ε;
- menghapus κ dan/atau μ dari kunci sel;
- numba untuk biaya per ekspansi (tidak mengubah jumlah ekspansi);
- rute global dua tingkat (rute kasar Dijkstra lalu Hybrid A* per segmen) seperti kode lama.

## Pengukuran Fase 5–6 (laptop pengembang, tanpa numba)

- G5, metode P seed 1, 10 pasang checkpoint (`python -m scripts.run_global --g5 --method P --seed 1`):
  berhasil 6/10. Empat gagal karena Hybrid A* mencapai N_max = 2×10⁵ ekspansi (0-1, 29-31, 45-44, 31-0;
  112–300 s). Pada enam yang berhasil J turun dari ±0,75 (P0) ke ±0,25 (G), semua G lolos validator.
  t_global seluruh 10: median 25 s, p95 274 s. Waktu PSO 1,5–22 s per rute (Python murni).
- t_rep RP2 pada L1 sederhana (jalan lurus 12 m, 15 instans, `python -m scripts.run_replan --strategy RP2 --n 5`):
  OK 2/15, median 1,09 s, p95 1,68 s (> t_bud 1,0 s). Penyebab utama: Hybrid A* segmen q_a→q_b
  habis waktu (±1 500 ekspansi per detik); dengan anggaran tak terbatas satu perbaikan butuh ±20 000 ekspansi.
  t_rep melewati t_bud karena validasi dan PSO dijalankan setelah tenggat pencarian.
- Kriteria keberhasilan 4 (p95 t_rep ≤ t_bud) belum terpenuhi dengan spesifikasi saat ini. Opsi untuk dibahas
  sama dengan di atas (weighted A*, kunci sel tanpa κ/μ, numba, rute dua tingkat).
