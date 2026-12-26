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

## Hasil tuning (2026-12-20, rincian di docs/tuning.md)

- Penyebab utama lambatnya Hybrid A* adalah heuristik tanpa bobot. Dengan h_weight 2 dan h_factor 1.0
  (`configs/planner_tuned.yaml`): G5 10/10 (rev14 6/10), replan RP2 15/15 dengan p95 t_rep 0.86 s ≤ t_bud.
  Harga: P0 bukan lagi optimal (paling buruk +6.1% panjang di set tuning).
- 2026-12-20: atas keputusan user, konfigurasi tuned dijadikan default kode (`hapso.params.DEFAULT_PLANNER`).
  Angka naskah tetap bisa dipakai dengan `--config rev14`; tes angka uji naskah tetap memakai rev14.
  Perlu dikonfirmasi pembimbing sebelum naskah (Tabel 3.5) diubah.
- ε_S = 0.2169, ε_δ = 0.4136 sudah dihitung dengan prosedur naskah. Set bobot terpilih W2. (Config tuned sejak 2026-12-25: 0.1987, 0.3771, W1.)

## Uji rute 36 → 0 (2026-12-20, config tuned, seed 1)

- 36 (Teknik elektro) berada di ujung jalan buntu; rute jalan 801 m (garis lurus 117 m). Koridor 30 m lama
  tidak memuat jalan itu → ditambah `plan_region` (koridor sepanjang rute jalan).
- B0: 802.9 m, 3080 ekspansi, t_search 1.6 s, t_global 8.6 s, 3 tanda henti, 384 lompatan κ.
  B3: 804.2 m, J 0.222, t_PSO 355 s. P: 805.4 m, J 0.226, t_PSO 575 s (B3 dan P dijalankan paralel).
- PSO: 1 blok, 169 titik interior, 22 jendela; satu evaluasi 40 partikel menghitung ulang spline seluruh
  800 m (0.78 s). Biaya PSO naik sebanding panjang rute × jumlah jendela.
- G terlihat bergelombang di ruas lurus (κ sampai ±0.3 1/m di s 200–600 m) walau J jauh di bawah P0:
  J_smooth(P0) sangat besar karena lompatan κ primitif (217 m⁻³), sehingga suku kehalusan G hampir tidak
  berbobot setelah normalisasi. Perlu dibahas: normalisasi kehalusan terhadap P_s, atau evaluasi J lokal.

## Hasil awal sempro (2026-12-20, hasil_sempro/RINGKASAN.md)

- G5 10 pasang: B0 10/10, B3 30/30, P 30/30 lolos validator; PSO menurunkan J ±67% dari P0; P ≈ B3 (J median 0,202).
- Replan: RP0 p95 0,37 s, RP2 jalan lurus p95 0,86 s, RP2 kampus 14/15 OK dengan p95 1,69 s (> t_bud).
- Semua 14 perbaikan kampus yang berhasil memuat manuver mundur di dekat k_b (q_b dipatok di jalur lama).

## Perlu persetujuan: radius sambungan Reeds–Shepp 4 m (2026-12-25, docs/tuning.md bagian 5)

- Config tuned kini memakai radius sambungan 4 m (naskah: R_min = 3 m) dan jarak key node 3 m (sebelumnya 5 m).
- Peta sempit: fail-safe turun 46 → 11 dari 81 instans. Rute kampus: tidak membaik, waktu PSO sekitar 2×.
- ε, bobot (W2 → W1), dan hasil sempro sudah dihitung ulang di `hasil_sempro_rs4/`. Di 10 rute kampus konfigurasi baru sedikit
  lebih buruk (J bersama +1,5%, J_smooth sekitar 2×, waktu P 5,9 → 8,5 s); keuntungannya di peta sempit.
- Bila disetujui: tulis di Subbab 3.2.2.3/Tabel 3.5 dan terapkan pada B0, B1, B3, dan P.

## Perlu persetujuan: RP2-B dan rantai R8 (aktif di config default sejak 2026-12-26)

Default aplikasi sekarang `configs/planner_final.yaml` (bobot W2), sama dengan config evaluasi akhir.

- **R3/R7:** s_rejoin 6 m dihitung dari akhir ruas tertutup, bukan max(3 m, 2 × panjang) = 5,14 m dari k_hit. Tujuan dicoba sebagai titik sambung
  sebelum HOLD; ini sudah ada di R7 naskah, jadi bukan perubahan. Pada 126 instans baru laju mundur turun 44,7 poin dibanding s_rejoin 10 m (`docs/rencana_uji_baru.md`).
- **R8:** Hybrid A*-PSO dibatasi 10.000 ekspansi, lalu Field D* + DWA bila gagal. Pada 40 instans L4 baru rute ditemukan di 40 instans, naskah 9
  (`docs/rencana_uji_r8.md`).
- Bila disetujui: tulis di Subbab 3.2.2.6 dan Tabel 3.7, tambahkan Field D* dan DWA ke Bab 2. Evaluasi akhir
  L1–L5 sudah dijalankan dengan metode ini (2026-12-26, `hasil_evaluasi/akhir/`) dan harus diulang bila metode diubah.
- Bila tidak: `--config rev14`, atau buat config baru dengan bagian `replan` naskah lalu ulangi evaluasi. `planner_final.yaml` terkunci, jangan diubah.

## Temuan dari naskah pascasempro (2026-12-26)

Dibaca saat menyusun draf Subbab 3.2.2.6. Drafnya berupa berkas Word dengan perubahan terlacak dan tidak disimpan di repo ini.

- **R7:** kode semula memajukan k_b 2 m per percobaan, naskah sejauh s_rejoin sampai tujuan. Kode sudah disamakan dan L3–L5 diulang (`hasil_evaluasi/akhir/runs_r7.csv`);
  semua klaim tetap terbukti. Tulis di Bab 4 bahwa ulangan ini koreksi setelah hasil terlihat.
- **R8 dan [18]:** Subbab 3.3 menulis DWA tidak dibandingkan karena keluarannya perintah kecepatan. Alasan itu gugur bila Field D* + DWA dipakai sebagai cadangan
  R8. Di L4 Hybrid A* gagal dalam 10.000 ekspansi pada 21 dari 21 instans, jadi seluruh keberhasilan L4 berasal dari metode [18], bukan dari Hybrid A*-PSO.
- **R3:** manuver S 1,5 m membutuhkan 4,5 m, bukan 4,0 m, bila laju kemudi 45°/s pada u_ref ikut dihitung.
- **Tabel 3.7 baris 6** bertentangan dengan teks R6 (HOLD atau ulang dari R2). Kode dan draf mengikuti teks R6, paling banyak tiga kali.
- **Tabel 3.9:** B4 naskah = Field D* dengan spline, belum diimplementasikan. B4 di kode = A*-PSO dasar.
- **Subbab 3.3:** "Set evaluasi tidak dipakai untuk menyetel apa pun" tidak lagi benar untuk L; evaluasi L diulang pada 147 instans baru (seed 20261228).
