# Panduan melanjutkan revisi basecode di Claude Code

Berkas pendamping: `CLAUDE.md` (taruh di root repo). Claude Code membacanya otomatis setiap sesi,
jadi prompt di bawah cukup pendek dan merujuk ke sana.

## 1. Persiapan (jalankan sendiri di terminal)

```bash
git clone https://github.com/rafryando/Test-Simulation.git
cd Test-Simulation
git checkout -b rev14-restructure

mkdir -p docs
# salin dua berkas ini ke repo:
#   CLAUDE.md                                     -> ./CLAUDE.md
#   PROPOSAL_Radhitya_Febryando_A_IDL_rev14.docx  -> ./docs/

# versi teks naskah untuk dibaca Claude Code (butuh pandoc; persamaan ikut terkonversi ke LaTeX)
pandoc docs/PROPOSAL_Radhitya_Febryando_A_IDL_rev14.docx -t gfm -o docs/naskah_rev14.md

python -m venv .venv
source .venv/bin/activate            # Windows PowerShell: .venv\Scripts\Activate.ps1
pip install numpy scipy shapely matplotlib pyyaml pytest scikit-image

claude
```

Tanpa pandoc, minta Claude Code mengonversi docx ke markdown dengan `python-docx` di Fase 0.

## 2. Cara memakai prompt

- Satu fase per sesi. Tempel prompt fase, biarkan selesai, periksa hasil tes, baru lanjut.
- Bila Claude Code bertanya soal angka yang tidak ada di naskah, jawab, lalu minta dicatat di
  `docs/ASSUMPTIONS.md`.
- Setelah tiap fase, jalankan prompt "Tinjauan fase" (bagian 4).
- Untuk sesi baru, awali dengan: `Baca CLAUDE.md dan docs/ASSUMPTIONS.md, lalu lanjutkan Fase N.`

## 3. Prompt per fase

### Fase 0 — Struktur, arsip kode lama, parameter

```text
Baca CLAUDE.md sampai selesai. Kita membangun ulang basecode sesuai naskah rev14.

Kerjakan Fase 0:
1. Pindahkan semua kode lama (berkas .py, folder planning/, vehicle/, environment/, peta, CSV, PNG)
   ke folder legacy/ memakai `git mv`, supaya riwayat terjaga. Pastikan legacy/ tidak diimpor
   oleh paket baru.
2. Buat kerangka paket `hapso/` dan folder configs/, scripts/, tests/, docs/ persis seperti
   "Struktur paket target" di CLAUDE.md, lengkap dengan __init__.py, pyproject.toml (nama paket
   hapso, Python >=3.10) dan requirements.txt.
3. Tulis hapso/params.py: dataclass beku untuk VehicleParams (Tabel 3.2, termasuk status tiap
   parameter dan aturan margin 85% yang hanya berlaku untuk status "Terukur"), EnvParams,
   SearchParams (Tabel 3.5), PSOParams (Tabel 3.6), ReplanParams (3.2.2.6). Nilai default diambil
   dari configs/vehicle_rev14.yaml dan configs/planner_rev14.yaml yang juga kamu buat.
   Sediakan properti turunan: kappa_max, s_p, steer_step_max (= δ̇_max·s_p/u_ref), d_stop,
   t_bud_theoretical, inflation_radius (= lebar_bodi/2 + d_margin), s_rejoin, body_front_x, body_rear_x.
4. Bila docs/naskah_rev14.md belum ada, konversi docs/*.docx ke markdown.
5. Buat docs/ASSUMPTIONS.md (kosong dengan format tabel: Asumsi | Alasan | Subbab naskah).
6. Tes tests/test_params.py: d_stop = 2.0, t_bud teoretis ≈ 5.69 s, inflasi ≈ 1.03 m,
   s_rejoin = 5.14 m, steer_step_max = 9.0°, kappa_max = 1/3, u_ref·kappa_max = 0.5 ≤ r_max.
7. Jalankan pytest, lalu commit.

Jangan menulis kode perencana dulu.
```

### Fase 1 — Kinematika dan footprint kendaraan

```text
Baca CLAUDE.md bagian "Kendaraan", "Kinematika", "Lingkungan", dan "Angka uji". Kerjakan Fase 1:

1. hapso/vehicle/kinematics.py:
   - pose_derivative (Pers. 2.5) dan integrasi eksak busur dengan κ tetap (maju/mundur, juga crab
     β = 30° dengan r = 0).
   - wheel_steering_angles(u, v, r) dengan Pers. 2.6 pada sumbu kemudi (±L/2, ±W/2), dan versi
     mode busur steering_from_kappa(kappa).
   - pemilihan δ atau δ+π yang meminimalkan |Δδ| terhadap sudut sebelumnya dan memenuhi δ_max.
   - wheel_speeds(u, v, r, delta, delta_dot) termasuk offset e (pusat roda e ke luar, tegak lurus
     arah roda), dikembalikan dalam rad/s per roda.
2. hapso/vehicle/footprint.py:
   - tiga lingkaran (pusat dan ρ dari params), fungsi circle_centers(x, y, θ) tervektorisasi.
   - body_polygon dan wheel_polygons(x, y, θ, deltas) dengan Shapely (roda Ø 0.583 m, lebar 0.175 m,
     pusat roda = sumbu kemudi + e ke luar).
3. tests/test_vehicle.py memeriksa semua angka di "Angka uji" yang terkait kendaraan:
   δ_FL(1/3) = 15.1°, perubahan 7.0° dan 8.1°, transisi 0→κ_max 15.1° > 9.0°, pusat lingkaran,
   jari-jari penutup 0.844 m dan 0.885 m, tonjolan 6.7 cm, crab 30° butuh 0.92 m, kecepatan roda
   maksimum pada u_ref dan κ_max ≤ 6.9 rad/s. Toleransi 0.05° untuk sudut dan 2 mm untuk jarak.
4. pytest, commit.
```

### Fase 2 — Peta: rasterisasi ulang 0.2 m

```text
Baca CLAUDE.md bagian "Lingkungan". Kerjakan Fase 2:

1. hapso/env/grid_map.py: kelas GridMap (occupancy int8: 0 bebas, 1 terisi, -1 tak diketahui),
   resolusi, origin, world_to_grid/grid_to_world tervektorisasi, edt() (scipy.ndimage
   distance_transform_edt, sel tak diketahui = terisi, dalam meter), inflated_free(radius),
   versi peta (int yang naik setiap update), add_obstacles(O_new) yang mengembalikan bounding box
   area terdampak, dan update EDT lokal di sekitar O_new (hitung ulang pada jendela + margin
   ≥ d_safe + ρ, bukan seluruh peta).
2. hapso/env/campus.py + scripts/rasterize_campus.py: baca legacy/campus_map.pgm (0.5 m) dan
   legacy/campus_nodes.json, rasterisasi ulang ke r_m = 0.2 m (interpolasi bilinear probabilitas
   bebas, ambang 0.5, konvensi baris ROS dibalik seperti kode lama). Simpan ke data/campus_0p2.npz
   (grid + metadata). Sediakan crop_corridor(start, goal, margin) untuk membatasi peta pada koridor
   rute uji.
3. Pindahkan pemilihan checkpoint dan konversi lat/lon dari legacy ke hapso/env/campus.py
   seperlunya (hanya fungsi yang dibutuhkan untuk G5).
4. scripts/plot_map.py: gambar peta 0.2 m dan checkpoint, bandingkan dengan peta 0.5 m.
5. Tes: konversi koordinat bolak-balik, EDT pada peta sintetis, update lokal EDT sama dengan
   hitung ulang penuh pada jendela, versi peta bertambah.
6. Laporkan ukuran grid, memori, dan waktu EDT penuh. pytest, commit.
```

### Fase 3 — Hybrid A* sesuai 3.2.2.3

```text
Baca CLAUDE.md bagian "Hybrid A*". Kerjakan Fase 3:

1. hapso/search/primitives.py: primitif busur maju/mundur dengan κ′ ∈ K, panjang s_p,
   integrasi eksak; crab-left hanya bila mode eksploratif diaktifkan.
2. hapso/search/heuristic.py: h_h = 0.92 × Dijkstra mundur 8-arah dari tujuan pada peta
   terinflasi 1.03 m (pakai skimage.graph.MCP_Geometric atau scipy.sparse.csgraph, jangan heapq
   Python murni untuk peta besar), dihitung sekali per tujuan, dibatasi koridor. h_RS = panjang
   Reeds–Shepp R_min, hanya bila semua mode di P punya v = 0. h = max(h_h, h_RS).
3. hapso/search/reeds_shepp.py: panjang dan sampling kurva Reeds–Shepp (implementasi sendiri atau
   rsplan); tes terhadap kasus lurus, setengah lingkaran, dan simetri.
4. hapso/search/hybrid_astar.py: keadaan (x, y, θ, μ, κ), kunci sel (ix, iy, iθ, μ, iκ), tiga uji
   transisi, biaya Pers. 3.1 (λ_θ, λ_μ, λ_b), tanpa bobot heuristik, ekspansi analitik Reeds–Shepp
   tiap N_a = 10, toleransi tujuan r_m dan 5°, N_max = 2e5. Cek tabrakan pakai lingkaran + EDT,
   interval ≤ r_m/2, tervektorisasi. Kembalikan P₀ berlabel mode beserta statistik (ekspansi,
   waktu, alasan gagal). Dukung batas waktu (dipakai R4).
5. scripts/run_global.py: rencanakan antar checkpoint G5 pada peta 0.2 m, simpan PNG jalur +
   footprint dan CSV statistik.
6. Tes: peta kosong lurus, belokan 90° di koridor, celah sempit yang lolos/tertolak sesuai d_margin,
   transisi 0→κ_max ditolak, ekspansi analitik dipakai, h ≤ biaya sebenarnya pada kasus tanpa rintangan.
7. Laporkan median dan p95 waktu t_global untuk 10 pasang checkpoint. pytest, commit.
```

### Fase 4 — Pembentuk jalur dan validator

```text
Baca CLAUDE.md bagian "Pembentuk jalur dan validator". Kerjakan Fase 4:

1. hapso/path/path.py: dataclass Path (array numpy s, x, y, θ, κ, μ, σ, stop, delta[N,4],
   omega[N,4], source ∈ {primitive, spline}, map_version) + ekspor CSV/JSON sesuai isi Path4WIS.msg.
2. hapso/path/builder.py: lima langkah 3.2.2.5 (Δs = 0.05 m) untuk jalur primitif (P₀, Reeds–Shepp)
   dan jalur spline. Tanda henti di titik ganti mode, peralihan maju-mundur, dan lompatan κ
   yang melebihi δ̇_max·s_p/u_ref.
3. hapso/path/validator.py: lima kendala pada u_ref, laju kemudi per sampel (spline) atau per
   primitif (P₀/RS), clearance poligon bodi + roda ≥ d_margin dengan prafilter lingkaran-EDT
   (poligon hanya dihitung bila d_k lingkaran < d_margin + margin aman), interval ≤ r_m/2.
   Keluaran: lolos/tidak + daftar pelanggaran (indeks, jenis, nilai). Validator ini dipakai
   semua metode.
4. Hubungkan: run_global.py sekarang mengeluarkan Path tervalidasi.
5. Tes: jalur lurus lolos, jalur dengan κ > κ_max gagal, lompatan bertanda henti tidak dihitung
   pelanggaran, poligon menolak kasus yang lingkaran loloskan secara keliru (dan sebaliknya tidak).
6. pytest, commit.
```

### Fase 5 — PSO dan fungsi objektif

```text
Baca CLAUDE.md bagian "PSO" dan "Fungsi objektif". Kerjakan Fase 5:

1. hapso/optim/keynodes.py: blok per mode, hapus titik kolinear (ε_c, catat nilainya di
   ASSUMPTIONS.md) dan titik yang bisa dilompati garis bebas tabrakan dengan footprint; bekukan
   awal, tujuan, titik ganti mode.
2. hapso/optim/spline.py: spline kubik parametrik terjepit per blok (scipy CubicSpline
   bc_type='clamped' pada parameter panjang kumulatif), tangen ujung dari P₀, θ(s) sesuai mode.
3. hapso/optim/objective.py: J_length, J_clearance, J_smooth, J_steering, normalisasi dari P₀,
   ε dari set tuning (fungsi untuk menghitung ε dari kumpulan P₀), set bobot W1–W3, pelanggaran V.
4. hapso/optim/pso.py: representasi pergeseran normal, jendela m_max = 8, P (SIW Pers. 3.2 +
   SOBL Pers. 3.3) dan B3 (χ linear), feasibility-first, batas kecepatan, terminasi 1e-4/10 iterasi,
   seed eksplisit. Evaluasi partikel tervektorisasi sebisa mungkin.
5. Pemilihan kandidat akhir G vs P₀ dan fail-safe/HOLD sesuai CLAUDE.md. Catat deviasi P_s ke P₀,
   J(P₀), J(P_s), J(G), iterasi sampai konvergen.
6. scripts/run_global.py --method {B0,B3,P} --seed N.
7. Tes: X = 0 menghasilkan P_s; J(G) ≤ J(P_s) bila P_s layak; SOBL dengan batas simetris = −rX;
   seed sama → hasil sama; J berhingga pada jalur lurus.
8. Ukur waktu PSO per jendela. pytest, commit.
```

### Fase 6 — Perencanaan ulang lokal R1–R8

```text
Baca CLAUDE.md bagian "Perencanaan ulang lokal R1–R8". Kerjakan Fase 6:

1. hapso/replan/local.py: kelas LocalReplanner dengan state jalur aktif, versi peta, pose,
   langkah R1–R8, status OK/HOLD, dan pencatatan waktu t_rep (R1–R6). Gunakan t_bud = 1.0 s
   sebagai batas waktu R4/R5 dan t_PSO,min = 0.2 s.
2. Simulator sederhana (hapso/replan/sim.py): kendaraan mengikuti jalur pada u_max untuk keperluan
   k_c/k_a (tanpa dinamika), menyuntikkan O_new pada d_hit tertentu, mendukung t_pose.
3. RP0 (ulang penuh Hybrid A* q_a→q_g tanpa PSO) dan RP1 (ulang penuh dengan PSO) sebagai pembanding.
4. Tes untuk setiap baris Tabel 3.7 (10 kondisi), termasuk L1 d_hit = 5 m (jarak k_a→k_hit
   2.3–2.4 m, dekat ambang HOLD), L4 (R8 menemukan rute lain), L5 (HOLD dipertahankan,
   tidak pernah mengirim jalur belum tervalidasi).
5. Laporkan median, p95, maks t_rep. Bila p95 > 1.0 s, profilkan dan optimalkan (vektorisasi
   atau numba) sebelum lanjut. pytest, commit.
```

### Fase 7 — Pembanding B1 dan B2

```text
Baca CLAUDE.md bagian "Eksperimen" (metode pembanding). Kerjakan Fase 7:

1. hapso/baselines/b1_dolgov.py: penghalusan jalur Hybrid A* dengan gradien konjugat mengikuti
   Dolgov dkk. 2010 (suku rintangan berbasis EDT, suku kehalusan, suku kelengkungan > κ_max),
   scipy.optimize.minimize(method='CG'). Keluaran melewati pembentuk jalur dan validator yang sama.
2. hapso/baselines/b2_apso.py: APSO implementasi ulang Huang dkk. 2023: A* 8-tetangga pada grid,
   hapus simpul kolinear dan simpul transisi yang bisa dilewati langsung, PSO SIW + SOBL dengan
   fungsi objektif estimasi waktu operasi APSO. Hasil dievaluasi dengan J (Pers. 3.4) memakai
   skala P₀ instans yang sama. Catat setiap detail yang tidak eksplisit di paper ke ASSUMPTIONS.md.
3. Tes kecil untuk keduanya. pytest, commit.
```

### Fase 8 — Skenario, runner, metrik, statistik

```text
Baca CLAUDE.md bagian "Eksperimen" dan "Kriteria keberhasilan". Kerjakan Fase 8:

1. hapso/experiments/scenarios.py: generator G1–G5 dan L1–L5 (total 470 instans) dengan seed tetap,
   pembagian 30% tuning / 70% evaluasi per variasi kondisi (182 G + 147 L evaluasi), disimpan ke
   data/scenarios/*.json.
2. hapso/experiments/runner.py: jalankan metode × instans × seed (deterministik 1 kali, stokastik
   30 seed), paralel dengan multiprocessing, hasil ke data/results/*.parquet atau CSV, bisa dilanjutkan
   bila terhenti.
3. hapso/experiments/metrics.py: semua metrik simulasi Tabel 3.10.
4. hapso/experiments/stats.py: Shapiro–Wilk, Wilcoxon berpasangan per instans (median seed, Pratt),
   Holm per keluarga, McNemar (berhasil bila ≥ 15/30 seed), Pers. 3.7, rank-biserial, sensitivitas.
5. Tahap tuning: hitung ε dari P₀ set tuning, pilih W1–W3, kunci ke configs/locked_rev14.yaml.
6. scripts/run_experiments.py --smoke (2 instans per kategori, 3 seed) dulu; laporkan perkiraan
   waktu untuk evaluasi penuh 25.711 eksekusi sebelum menjalankannya.
7. Laporan otomatis docs/results.md: tabel per metrik, uji statistik, status kriteria 1–5.
```

### Fase 9 — Node ROS 2 (setelah simulasi stabil)

```text
Baca CLAUDE.md bagian "Antarmuka ROS 2". Kerjakan Fase 9 di folder ros2_ws/:
paket hapso_msgs (Path4WIS.msg) dan hapso_planner (rclpy) yang berlangganan /localization/pose dan
/perception/static_obstacles, menerbitkan /planning/path dan /planning/status (10 Hz), memakai
LocalReplanner. Sertakan launch file dan mode replay rosbag untuk uji semi-fisik.
```

## 4. Prompt tinjauan fase (jalankan setelah setiap fase)

```text
Tinjau pekerjaan fase ini terhadap CLAUDE.md dan docs/naskah_rev14.md:
1. Daftar setiap angka/aturan spesifikasi yang dipakai fase ini dan tunjukkan baris kode yang
   menerapkannya. Tandai yang berbeda dari naskah.
2. Jalankan pytest dan laporkan hasilnya.
3. Daftar asumsi baru yang belum masuk docs/ASSUMPTIONS.md.
Jangan mengubah kode dulu; laporkan temuan.
```

## 5. Catatan

- Kalau Claude Code meminta izin menjalankan `pip install`, setujui hanya paket di bagian
  Persiapan, plus `rsplan` atau `numba` bila fase memintanya.
- Jangan push ke `main`. Kerja di cabang `rev14-restructure`, lalu buat pull request sendiri
  setelah Fase 4 dan Fase 8.
- Bila hasil eksperimen nanti tidak cocok dengan rancangan naskah (misalnya t_rep jauh di atas
  1.0 s), catat angkanya dan bawa ke bimbingan sebelum mengubah naskah.
