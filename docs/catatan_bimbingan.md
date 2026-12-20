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
