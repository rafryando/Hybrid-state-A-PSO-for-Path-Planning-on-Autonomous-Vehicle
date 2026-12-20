# CLAUDE.md — Perencana Jalur Hybrid A*–PSO (Skripsi Radhitya Febryando)

Berkas ini dibaca otomatis oleh Claude Code. Isinya konteks proyek dan spesifikasi
yang **wajib** diikuti kode. Sumber kebenaran adalah naskah proposal rev14
(`docs/PROPOSAL_Radhitya_Febryando_A_IDL_rev14.docx`, versi teks: `docs/naskah_rev14.md`).
Bila kode dan naskah berbeda, ikuti naskah. Bila naskah tidak menyebut suatu detail,
pilih default yang wajar, lalu catat di `docs/ASSUMPTIONS.md` (satu baris per asumsi,
dengan alasan dan rujukan subbab).

## Konteks

- Judul: *Perancangan Algoritma Hybrid A\* dan Particle Swarm Optimization untuk
  Perencanaan Rute pada Autonomous Vehicle di Lingkungan Kampus Indralaya Universitas Sriwijaya*.
- Objek: prototipe kendaraan listrik 4WID-4WIS. Tim terdiri atas modul Vision, Path Planning
  (proyek ini), Kontrol (RL), dan Integrasi (supervisor Behavior Tree, ROS 2 Humble).
- Lingkup perencana: **jalur (path) tanpa parameter waktu**. Profil kecepatan milik modul kontrol.
  Kelayakan jalur diperiksa pada kecepatan acuan desain `u_ref = 1.5 m/s`.
- Rintangan hanya statis, termasuk rintangan baru yang terdeteksi saat kendaraan bergerak.
- Kode lama (commit 63f94e3) ada di `legacy/`. Kode lama berbasis trajektori waktu dan primitif
  lurus/crab/zero-turn; jangan dipakai sebagai acuan perilaku, hanya sebagai sumber utilitas.

## Aturan kerja

1. Jangan mengubah angka spesifikasi di bawah tanpa bertanya.
2. Satuan SI di seluruh kode (m, rad, s). Derajat hanya di berkas konfigurasi dan log.
3. Setiap fase punya tes `pytest` yang memeriksa angka kunci dari naskah (lihat "Angka uji").
4. Semua komponen acak menerima `seed` eksplisit. Tidak ada `np.random` global.
5. Kode Python ≥ 3.10, dependensi: numpy, scipy, shapely ≥ 2, matplotlib, pyyaml, pytest;
   opsional scikit-image (Dijkstra cepat lewat `MCP_Geometric`), numba (bila t_rep lambat),
   rsplan (Reeds–Shepp) atau implementasi sendiri.
6. Ukur waktu dengan `time.perf_counter()`. Kriteria: persentil-95 `t_rep` ≤ `t_bud` = 1.0 s.
7. Commit kecil per subtugas dengan pesan berbahasa Indonesia. Jangan push tanpa diminta.

## Struktur paket target

```
hapso/
  params.py            # dataclass parameter (Tabel 3.2, 3.5, 3.6) + loader YAML
  geometry.py          # wrap angle, rotasi, util
  vehicle/
    kinematics.py      # Pers. 2.5 dan 2.6, sudut roda, kecepatan roda dengan offset e
    footprint.py       # 3 lingkaran, poligon bodi + 4 roda
  env/
    grid_map.py        # GridMap: world<->grid, EDT, inflasi, versi peta, update O_new
    campus.py          # rasterisasi ulang peta kampus 0.5 m -> 0.2 m, koridor rute
  search/
    primitives.py      # primitif busur (mode, kappa, s_p)
    heuristic.py       # h_h (Dijkstra 8-arah, inflasi 1.03 m, x0.92) dan h_RS
    reeds_shepp.py     # panjang dan sampling kurva Reeds–Shepp R_min
    hybrid_astar.py    # pencarian global P0 (dan segmen perbaikan R4)
  path/
    path.py            # struktur jalur Γ (array s, x, y, θ, κ, μ, σ, stop, δ_i, ω_i)
    builder.py         # pembentuk jalur 5 langkah (3.2.2.5)
    validator.py       # validator kinematika + poligon (dipakai SEMUA metode)
  optim/
    keynodes.py        # ekstraksi key nodes per blok mode
    spline.py          # spline kubik parametrik terjepit per blok
    objective.py       # Pers. 3.4 + normalisasi
    pso.py             # PSO (P: SIW+SOBL, B3: standar), feasibility-first, jendela
  replan/
    local.py           # R1–R8, status OK/HOLD
  baselines/
    b1_dolgov.py       # penghalusan gradien konjugat
    b2_apso.py         # APSO: A* 8-tetangga + PSO (implementasi ulang Huang dkk.)
  experiments/
    scenarios.py       # G1–G5, L1–L5 (470 instans), pembagian tuning/evaluasi
    runner.py          # eksekusi metode × seed, simpan CSV/Parquet
    metrics.py         # metrik Tabel 3.10
    stats.py           # Shapiro–Wilk, Wilcoxon (Pratt), Holm, McNemar, rank-biserial
  ros2/                # (fase terakhir) node ROS 2
configs/
  vehicle_rev14.yaml   # parameter Tabel 3.2 beserta status
  planner_rev14.yaml   # Tabel 3.5, 3.6, replanning
scripts/               # CLI: rasterize_campus.py, run_global.py, run_replan.py, run_experiments.py
tests/
docs/                  # naskah, ASSUMPTIONS.md, catatan desain
legacy/                # kode lama
```

## Spesifikasi (naskah rev14)

### Kendaraan (Tabel 3.2) — titik referensi = tengah empat sumbu kemudi

| Parameter | Simbol | Nilai | Status |
|---|---|---|---|
| Jarak antar sumbu kemudi depan-belakang | L | 1.36 m | CAD |
| Lebar antar sumbu kemudi kiri-kanan | W | 0.96 m | CAD |
| Footprint bodi | – | 2.57 m × 1.455 m | CAD |
| Pergeseran pusat roda ke luar dari sumbu kemudi | e | 0.16 m | CAD |
| Overhang depan / belakang (dari sumbu kemudi) | – | 0.53 m / 0.68 m | CAD |
| Kamera di belakang ujung bumper depan | – | 0.714 m | CAD |
| Jari-jari roda (ban 175/65 R14) | R_w | 0.29 m (lebar ban 0.175 m, Ø 0.583 m) | Inspeksi |
| Batas sudut kemudi | δ_max | ±90° | Rancangan |
| Laju kemudi maksimum | δ̇_max | 45°/s | Rancangan |
| Kecepatan maksimum | u_max | 2.0 m/s | Rancangan |
| Kecepatan sudut roda maksimum | ω_max | 6.9 rad/s | Rancangan |
| Laju yaw maksimum | r_max | 0.6 rad/s | Rancangan |
| Radius putar minimum | R_min | 3.0 m (κ_max = 1/3 m⁻¹) | Rancangan |
| Perlambatan (asumsi d_stop) | a_dec | 1.0 m/s² | Rancangan |
| Kecepatan acuan desain | u_ref | 1.5 m/s | Rancangan |
| Sudut crab | β | 30° ke kiri (eksploratif) | Rancangan |

- Bodi: depan x = L/2 + 0.53 = 1.21 m, belakang x = −(L/2 + 0.68) = −1.36 m.
- Margin 85%: hanya untuk parameter berstatus *Terukur*. Batas atas × 0.85, R_min ÷ 0.85.
  Nilai berstatus *Rancangan* dipakai apa adanya (contoh di naskah memakai nilai mentah).
- Mode gerak (Tabel 3.3): prototipe hanya **busur maju dan mundur** (lurus = κ 0).
  Crab-left hanya simulasi eksploratif (diberi label). Zero-turn, Ackermann, crab-right tidak dipakai.

### Kinematika

- Pers. 2.5: ẋ = u cosθ − v sinθ, ẏ = u sinθ + v cosθ, θ̇ = r.
- Pers. 2.6: δ_i = atan2(v + r·x_w,i, u − r·y_w,i), sumbu kemudi di (±L/2, ±W/2).
  Mode busur: v = 0, r = u·κ, sehingga δ_i hanya fungsi κ. Pilih δ_i atau δ_i + π (arah putar
  dibalik) yang meminimalkan |Δδ_i| dan memenuhi batas mekanis.
- Offset e tidak mengubah δ. Offset mengubah kecepatan pusat roda sebesar ±e(r + δ̇) dan
  selubung roda (pusat roda = sumbu kemudi + e ke arah luar, tegak lurus arah roda).
- Saat roda dikemudikan dalam keadaan diam, pusat roda bergerak sampai 0.13 m/s (catatan saja).

### Lingkungan (3.2.2.2)

- Peta raster `r_m = 0.2 m`. Peta kampus lama 0.5 m (`legacy/campus_map.pgm`, metadata di
  `legacy/campus_nodes.json`, origin (−363.4422, −147.1297), jalan 6 m) **dirasterisasi ulang**
  ke 0.2 m: interpolasi bilinear probabilitas bebas, ambang 0.5, sel tak diketahui = terisi.
  Peta dibatasi koridor rute uji untuk menekan jumlah sel.
- Footprint pencarian/PSO: 3 lingkaran di x = 0.782, −0.075, −0.932 m, jari-jari ρ = 0.89 m.
- d_k = min_lingkaran(EDT(pusat) − ρ). Tabrakan bila d_k < d_margin = 0.3 m. d_safe = 1.0 m.
- Validator akhir: poligon bodi + empat persegi panjang roda pada sudut kemudi sampel (Shapely),
  interval sampel ≤ r_m/2. Lingkaran menutupi bodi dan roda untuk |δ| ≤ 15.1°.
- Sensitivitas resolusi: r_m/2, r_m, 2r_m (s_p dan interval tabrakan ikut berskala).

### Hybrid A* (3.2.2.3, Tabel 3.5)

- Keadaan q = (x, y, θ, μ, κ); κ ∈ K = {0, ±κ_max/2, ±κ_max}. Kunci sel = (ix, iy, iθ, μ, iκ),
  satu keadaan terbaik per sel. Δxy = r_m, Δθ = 5°.
- Primitif: panjang s_p = 1.5·Δxy = 0.3 m, κ′ tetap, integrasi eksak busur.
- Transisi lolos bila: (1) bebas tabrakan sepanjang primitif (interval ≤ r_m/2);
  (2) mode ∈ P; (3) sudut dalam batas dan untuk setiap roda |δ_i(κ′) − δ_i(κ)| ≤ δ̇_max·s_p/u_ref
  (= 9.0°). Perubahan mode (μ′ ≠ μ) tidak diuji laju kemudi karena titik ganti mode = titik henti.
- Biaya Pers. 3.1: g(n′) = g(n) + ‖Δp‖ + λ_θ|Δθ| + λ_μ·1[μ′≠μ] + λ_b·1[mundur],
  λ_θ = 1.0 m/rad, λ_μ = 2.0 m, λ_b = 2.0 m. Biaya dalam meter, bukan waktu.
- Heuristik Pers. 2.2: h = max(h_h, h_RS). h_h = 0.92 × jarak Dijkstra mundur 8-arah dari tujuan
  pada peta yang diinflasi 1.03 m (setengah lebar bodi + d_margin), dihitung sekali per tujuan.
  h_RS = panjang Reeds–Shepp R_min, **hanya** bila semua mode di P memiliki v = 0. Tanpa bobot
  heuristik (bukan weighted A*).
- Ekspansi analitik: tiap N_a = 10 ekspansi coba Reeds–Shepp ke tujuan; diterima bila bebas
  tabrakan dan sudut dalam batas. Lompatan κ di sambungan Reeds–Shepp tidak ditolak di sini.
- Terminasi: toleransi tujuan ε_xy = r_m, ε_θ = 5°; gagal bila ekspansi > N_max = 2×10⁵.
- Keluaran: rangkaian pose berlabel mode = P₀. Catat jumlah ekspansi (metrik).

### Pembentuk jalur dan validator (3.2.2.5)

Jalur Γ = {Γ_k}, Γ_k = (s_k, x_k, y_k, θ_k, κ_k, μ_k, σ_k), σ = +1 maju / −1 mundur, Δs = 0.05 m.
Lima langkah: (1) sampel tiap Δs; (2) θ(s) dan κ(s); (3) δ_i(s) dengan Pers. 2.6 dan pemilihan
δ atau δ+π; (4) isi μ_k, σ_k, beri **tanda henti** pada titik ganti mode, peralihan maju-mundur,
dan lompatan κ yang perubahan sudut rodanya > δ̇_max·s_p/u_ref; (5) ω_i pada u_ref dengan offset e.

Validator (dipakai semua metode, pada versi peta terbaru), lima kendala pada u_ref:
κ ≤ κ_max; u_ref|κ| ≤ r_max; ω_i ≤ ω_max; |δ_i| ≤ δ_max; laju kemudi.
- Jalur spline: laju kemudi per sampel, u_ref·|dδ_i/ds| ≤ δ̇_max.
- Jalur berbasis primitif (P₀, sambungan Reeds–Shepp): per primitif seperti uji Hybrid A*;
  lompatan yang sudah bertanda henti bukan pelanggaran.
- Clearance poligon ≥ d_margin. Keluaran: lolos/tidak + daftar pelanggaran.

### PSO (3.2.2.4, Tabel 3.6)

- Key nodes: bagi P₀ per blok mode; hapus titik kolinear (toleransi ε_c) dan titik yang dapat
  dilompati garis bebas tabrakan dengan footprint. Titik awal, tujuan, ganti mode dibekukan.
- Kurva: spline kubik parametrik terjepit per blok, tangen ujung dari P₀ (C2 di dalam blok).
  Mode busur: θ(s) = sudut tangen (+π bila mundur). Crab: θ tetap.
- Partikel: X_j = pergeseran titik interior j sepanjang normal lokal n_j P₀, dalam [−d_max, d_max],
  d_max = 1.5 m. X = 0 → kurva P_s (≠ P₀). Partikel lain seragam.
- Jendela: maksimum m_max = 8 titik interior per jendela; batas jendela dibekukan; PSO per jendela
  berurutan; saat evaluasi, jendela lain memakai hasil terbaik terakhir; J dihitung pada seluruh rute.
- N_p = 40, K_max = 60, c₁ = c₂ = 1.5, |V| ≤ 0.2·d_max; posisi di luar batas dipotong dan komponen
  kecepatannya dinolkan. Berhenti bila perbaikan relatif terbaik < 10⁻⁴ selama 10 iterasi.
- Pers. 2.3–2.4: V = χV + c₁r₁(P_p − X) + c₂r₂(G − X), X ← X + V.
- Metode P: SIW Pers. 3.2, χ = χ_max − (χ_max − χ_min)(n/K_max)·e^{r_b}, χ 0.9/0.4,
  r_b ~ U(−0.1, 0.1); SOBL Pers. 3.3 di akhir tiap iterasi untuk setiap P_p dan G:
  X̃_j = lb_j + ub_j − r·X_j, r Gauss pada (0, 1) [Huang dkk. 2023]; ganti hanya bila lebih baik
  (feasibility-first). Karena batas simetris, X̃_j = −r·X_j.
- B3: χ turun linear 0.9 → 0.4, tanpa SOBL.
- Feasibility-first: layak > tak layak; dua layak → J kecil; dua tak layak → V kecil
  (V = pelanggaran d_margin + pelanggaran kinematika ternormalisasi); J tak berhingga → V = ∞.
- Kandidat akhir: {G hasil PSO, P₀ diproses pembentuk jalur tanpa spline}; validator pada peta
  terkini; kirim yang layak dengan J terkecil; hanya P₀ layak → fail-safe (dicatat);
  keduanya gagal → tidak mengirim jalur, status HOLD, eksekusi gagal.

### Fungsi objektif (Pers. 3.4, Subbab 2.8)

J = w_L·J_length/J_length(P₀) + w_C·J_clearance/(N·d_safe²) + w_S·J_smooth/max(J_smooth(P₀), ε_S)
  + w_δ·J_steering/max(J_steering(P₀), ε_δ)

- J_length = Σ jarak Euclid antarsampel.
- J_clearance = Σ_k max(0, d_safe − d_k)², N = jumlah interval sampel.
- J_smooth = ∫(dκ/ds)² ds [m⁻³]; J_steering = Σ_i ∫(dδ_i/ds)² ds [rad²/m]; keduanya per blok mode,
  lompatan di titik ganti mode tidak dihitung.
- ε = 1% median nilai bukan nol komponen itu pada P₀ di set tuning (sensitivitas 0.1ε dan 10ε).
- Skala normalisasi selalu dari P₀ instans yang sama untuk semua metode (termasuk B2).
- Set bobot (jumlah 1): W1 semua 0.25; W2 w_C 0.4, lainnya 0.2; W3 w_L 0.4, lainnya 0.2.
  Pilih di set tuning, kunci sebelum evaluasi.

### Perencanaan ulang lokal R1–R8 (3.2.2.6)

Parameter: d_det = 14.286 m (15 − 0.714), t_lat = 0.3 s, u_max = 2.0, a_dec = 1.0,
d_stop = u_max²/(2a_dec) = 2.0 m, Pers. 3.5 t_bud = (d_det − d_stop − d_margin)/u_max − t_lat
= 5.69 s (batas teoretis), **target desain t_bud = 1.0 s**, t_PSO,min = 0.2 s,
s_rejoin = max(3 m, 2 × panjang) = 5.14 m, ε_pos = r_m, ε_θ = 2°.

1. R1: M_{k+1} = M_k ∪ O_new, hitung ulang EDT di sekitar O_new, naikkan versi peta.
2. R2: validasi jalur sisa dari k_c (sampel terdekat pose terbaru). Semua d_k ≥ d_margin → lanjut.
   d_margin ≤ d_k < d_safe tidak memicu perencanaan ulang.
3. R3: k_hit = indeks pertama d_k < d_margin; k_a = sampel pertama sejauh ≥ u_max(t_lat + t_bud + t_pose)
   di depan k_c sepanjang jalur; bila jarak k_a→k_hit < d_stop + d_margin → HOLD, ke R8;
   k_b = indeks pertama setelah k_hit + s_rejoin yang bebas tabrakan.
4. R4: Hybrid A* q_a → q_b pada M_{k+1} dengan batas ekspansi dan batas waktu t_bud.
5. R5: PSO segmen hanya bila sisa waktu > t_PSO,min; jika tidak, pakai hasil R4.
6. R6: Γ_baru = Γ_lama[k_c..k_a] + segmen + Γ_lama[k_b..N]; validasi seluruh Γ_baru pada peta
   terbaru termasuk kesinambungan posisi (ε_pos) dan heading (ε_θ); sebelum kirim baca pose dan
   versi peta; bila kendaraan melewati k_a atau peta berubah → buang, ulangi R2; bila jarak ke
   k_hit < d_stop + d_margin → HOLD, ke R8.
7. R7: perbaikan gagal → majukan k_b sepanjang jalur lama; sampai tujuan → HOLD, ke R8.
8. R8: setelah berhenti, Hybrid A*–PSO dari pose henti ke tujuan pada peta terbaru;
   h_h(q_h) tak berhingga → tujuan tak tercapai, pertahankan HOLD.

Tabel 3.7 (kondisi → aksi → status) harus tercermin di kode dan tes.

### Antarmuka ROS 2 (Tabel 3.4, fase terakhir)

- Masuk: `/perception/static_obstacles` (OccupancyGrid atau kustom, per kejadian, O_new di kerangka
  peta), `/localization/pose` (PoseStamped/Odometry, 20 Hz, x, y, θ, kovariansi).
- Keluar: `/planning/path` (pesan kustom `Path4WIS.msg`: s, x, y, θ, κ, μ, σ, tanda henti, versi peta;
  per perencanaan), `/planning/status` (OK/HOLD, 10 Hz).
- Perencana tidak mengirim perintah ke motor.

### Eksperimen (3.3, Tabel 3.8–3.10)

- Skenario (470 instans): G1 area terbuka 30 pasang; G2 kepadatan 10/20/30% × 30; G3 celah
  lebar = lebar footprint × 1.7/2.0/2.5 × 30; G4 perangkap U 30; G5 peta Fakultas Teknik 20 pasang;
  L1 satu rintangan memotong jalur, d_hit = 5/10/15 m × 30; L2 koridor sempit, sambungan jauh 30;
  L3 dua rintangan berurutan 30; L4 rute awal tertutup, rute alternatif ada 30; L5 semua rute
  tertutup 30. d_hit = jarak sepanjang jalur dari posisi kendaraan saat rintangan muncul ke k_hit.
- Pembagian acak seed tetap per variasi kondisi: 30% tuning, 70% evaluasi (182 G + 147 L).
  G5: peta sama, pasangan berbeda.
- Metode: B0 Hybrid A* tanpa optimasi; B1 Hybrid A* + penghalusan gradien konjugat (Dolgov dkk. 2010);
  B2 APSO (A* 8-tetangga + PSO SIW/SOBL, implementasi ulang Huang dkk. 2023); B3 Hybrid A* + PSO
  standar; P usulan. Perencanaan ulang: RP0 ulang penuh Hybrid A* q_a→q_g tanpa PSO, RP1 ulang penuh
  dengan PSO, RP2 perbaikan segmen (usulan). Deterministik (B0, B1, RP0) 1 kali; stokastik
  (B2, B3, P, RP1, RP2) 30 seed. Jalur awal L dibangkitkan sekali dengan P seed tetap.
- Semua metode memakai pembentuk jalur dan validator yang sama, usaha penyetelan sama.
- Metrik Tabel 3.10: SR (Pers. 3.6); panjang; clearance min/rata-rata; J_smooth; κ maks; jumlah ganti
  mode; J_steering; pelanggaran kinematika; J; t_global dan t_rep (median, p95, maks); ekspansi
  Hybrid A*; iterasi PSO; % fail-safe; deviasi P_s ke P₀; SR perencanaan ulang; deviasi lateral
  maks; % panjang berubah; galat sambungan; % HOLD; SR perencanaan ulang rute; waktu pemulihan;
  (lapangan: galat pelacakan, respons HOLD, latensi, tabrakan, clearance terukur, galat posisi akhir).
- t_global: dari permintaan rute sampai jalur pertama siap (tanpa muat peta).
  t_rep: dari kejadian O_new sampai Γ_baru atau HOLD siap (R1–R6).
- Statistik: median, IQR, mean, SD; Shapiro–Wilk; Wilcoxon signed-rank berpasangan per instans
  (median 30 seed per instans, nol → Pratt); Holm α = 0.05 per keluarga (P vs B0–B3 per metrik per
  kelompok; RP2 vs RP0, RP1); efek: Pers. 3.7 Δm = (m_B − m_P)/m_B × 100% dan rank-biserial;
  SR per instans: berhasil bila lolos ≥ 15/30 seed → McNemar. Sensitivitas satu faktor:
  r_m, N_p, K_max, m_max, W1–W3, ε.

### Kriteria keberhasilan perencana

1. Nol pelanggaran kinematika pada semua jalur yang lolos validator.
2. d_min ≥ d_margin pada semua jalur yang dikirim (simulasi).
3. Median J metode P < B0 dan B1, p < 0.05 setelah Holm.
4. p95 t_rep ≤ t_bud (diukur di laptop pengendali saat modul kontrol berjalan).
5. Tidak pernah mengirim jalur yang belum lolos validator pada versi peta terbaru (termasuk L5).

## Angka uji (harus lolos di `tests/`)

- δ_FL pada κ = 1/3: 15.1°. Perubahan δ_FL 0 → κ_max/2: 7.0°; κ_max/2 → κ_max: 8.1°;
  0 → κ_max: 15.1° (> 9.0°, transisi ditolak). Batas per primitif δ̇_max·s_p/u_ref = 9.0°.
- Pusat lingkaran footprint: 0.782, −0.075, −0.932 m; jari-jari penutup bodi 0.844 m;
  bodi + roda pada |δ| = 15.1° → 0.885 m; tonjolan roda 6.7 cm; crab 30° butuh 0.92 m.
- Inflasi heuristik 1.03 m (1.455/2 + 0.3). Faktor 0.92 ≤ 1/1.082.
- u_ref·κ_max = 0.5 rad/s ≤ r_max. Kecepatan roda maksimum pada u_ref dan κ_max ≤ 6.9 rad/s.
- t_bud teoretis 5.69 s; d_stop 2.0 m; s_rejoin 5.14 m; u_ref per siklus 20 Hz = 0.075 m > Δs.
- L1 d_hit = 5 m: jarak k_a→k_hit 2.3–2.4 m (batas dekat ambang HOLD 2.3 m).
