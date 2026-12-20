# Modul Path Planning AEV: Kontrak Antarmuka

Dokumen ini untuk tim **kendali**, **vision**, dan **integrasi**. Isinya menjelaskan apa yang diterima dan dikirim modul path planning.

Middleware antarmodul belum disepakati. Karena itu semua pesan berbentuk **dataclass Python yang bisa diubah ke/dari JSON** (`to_json()` / `from_json()`). Pesan yang sama bisa dibungkus menjadi topic ROS 2, dikirim lewat socket, atau dipanggil langsung sebagai fungsi Python.

## Alur

```
Integrasi ──plan_global(VehiclePose, GoalRequest)──► Path Planning ──RouteResponse──► Kendali
   ▲                                                                       (waypoint)
   │  Vision mendeteksi obstakel di rute
   │  Integrasi: STOP/HOLD ke kendali
   └──replan(VehiclePose, [ObstacleReport, ...])──► Path Planning ──RouteResponse──► Kendali
```

1. **Sebelum mobil bergerak**, integrasi memanggil `plan_global`.
2. Saat vision melaporkan obstakel, integrasi menahan mobil (HOLD) lalu memanggil `replan` dengan **pose mobil saat ini** dan **daftar obstakel**.
3. Path planning mencoba **replan lokal** lebih dulu: menghindari obstakel lalu bergabung kembali ke rute lama ±10 m setelah obstakel. Bila gagal atau melewati 0,5 s, modul melakukan **replan global** ke goal. Bila tetap gagal, `status = NO_PATH` dan mobil tetap HOLD.

## Frame & satuan

| Besaran | Frame | Satuan |
|---|---|---|
| Pose mobil, waypoint, goal (x, y) | Peta kampus ENU, sama dengan `campus_map.pgm` (origin −363,4422; −147,1297; 0,5 m/sel) | meter |
| Heading / sudut | Positif berlawanan arah jarum jam, 0 = sumbu +x peta | radian, [−π, π) |
| Posisi obstakel dari vision | **Relatif mobil**: x ke depan, y ke kiri | meter |

## Pesan masuk

### `VehiclePose` (dari integrasi/lokalisasi)
```json
{"x": -320.62, "y": 439.96, "heading": 1.36}
```

### `GoalRequest`
Berisi ID checkpoint kampus (0–54) **atau** koordinat peta. `heading` opsional.
```json
{"checkpoint_id": 26, "x": null, "y": null, "heading": null}
```
```json
{"checkpoint_id": null, "x": -250.0, "y": 300.0, "heading": 0.0}
```

### `ObstacleReport` (dari vision, diteruskan integrasi)
```json
{"x_rel": 29.15, "y_rel": -1.75, "radius": 2.0, "width": null, "distance": 29.21, "obstacle_id": "demo-1"}
```
- `x_rel`, `y_rel`: pusat obstakel relatif mobil. **Ini sumber posisi utama.** Modul mengubahnya ke frame peta memakai `VehiclePose` yang dikirim bersama permintaan replan. Jadi pose itu harus pose **saat obstakel terdeteksi** (mobil sedang HOLD).
- `radius` **atau** `width` wajib diisi; `width` diubah menjadi radius = `width / 2`.
- `distance`: jarak mobil→obstakel dari vision. Dipakai hanya untuk cek konsistensi; muncul peringatan bila selisihnya dengan `hypot(x_rel, y_rel)` lebih dari 1,0 m.
- Modul menambah **margin aman 1,0 m** di sekeliling setiap obstakel (parameter `obstacle_margin`).

## Pesan keluar

### `RouteResponse` (ke integrasi → kendali)
```json
{
  "status": "OK",
  "route_id": 2,
  "is_replan": true,
  "waypoints": [
    {"x": -320.62, "y": 439.96, "heading": 1.36},
    {"x": -320.41, "y": 440.94, "heading": 1.36}
  ],
  "compute_time_s": 0.382,
  "message": "Replan lokal, bergabung kembali di waypoint 53 (rute lama indeks)."
}
```
(Contoh nyata dari `examples/hasil_demo_segmen_s2/`, waypoint dipotong.)

| `status` | Arti | Tindakan integrasi |
|---|---|---|
| `OK` | Rute valid dari pose sekarang sampai goal | Kirim waypoint ke kendali, lepas HOLD |
| `NO_PATH` | Tidak ada rute (jalan tertutup) | Tetap HOLD |
| `START_IN_COLLISION` | Pose mobil sudah di dalam zona aman obstakel/peta | Tetap HOLD; perlu penanganan manual atau mundur |
| `INVALID_REQUEST` | Permintaan salah (mis. replan sebelum `plan_global`, ID checkpoint tidak ada) | Perbaiki permintaan |

**Waypoint (untuk tim kendali):**
- Jarak antar-waypoint ±1 m. Urutannya dari pose mobil saat ini sampai goal.
- `heading` adalah **orientasi bodi** mobil di titik itu. Kendaraan 4WIS bisa bergerak diagonal atau menyamping (crab), jadi **heading tidak selalu sama dengan arah gerak**. Tempuh segmen dari waypoint *i* ke *i+1* dengan arah gerak = arah garis antar keduanya, sambil mempertahankan heading waypoint *i+1*.
- Dua waypoint berurutan bisa punya (x, y) sama dengan heading berbeda. Artinya **putar di tempat** (zero-turn).
- `route_id` naik setiap kali rute baru terbit. Kendali sebaiknya selalu memakai `route_id` terbesar.

## Pemakaian (Python)

```python
from planning_module import PathPlanningModule, VehiclePose, GoalRequest, ObstacleReport

planner = PathPlanningModule()                      # memuat peta & checkpoint kampus
route = planner.plan_global(VehiclePose(x, y, heading), GoalRequest(checkpoint_id=26))

# ... vision mendeteksi obstakel, integrasi menahan mobil ...
new_route = planner.replan(VehiclePose(x, y, heading),
                           [ObstacleReport(x_rel=29.6, y_rel=-1.4, radius=2.0)])

json_text = new_route.to_json()                     # kirim lewat middleware apa pun
```

`planner.active_path()` mengembalikan node Hybrid A* rute aktif (dengan primitive dan sudut roda) untuk membangun trajektori berwaktu (`TrajectoryBuilder`) dan visualisasi. Fungsi ini bukan bagian dari pesan antarmodul.

Setelah replan lokal, sisa rute lama **disambung ulang** dari ujung jalur lokal, sehingga rute kontinu dan lolos `TrajectoryValidator`. Bila sambungan itu bertabrakan atau ujungnya bergeser lebih dari 1 m dari goal, modul beralih ke replan global.

## Demo

Jalankan dari folder root proyek:

```
python examples/demo_path_planning_module.py                     # interaktif: pilih checkpoint, PSO ya/tidak, obstakel
python examples/demo_path_planning_module.py --start 23 --goal 45 --obstakel 20,0,1.0 --tanpa-pso
python examples/demo_path_planning_module.py --start 23 --goal 45 --obstakel 20,0,1.0
python examples/demo_path_planning_module.py --segmen-s2         # preset ruas S2 kakak tingkat
```

Demo mencetak hasil pencarian, ringkasan trajektori, dan validasi (kinematika + tabrakan) untuk rute global dan rute replan. Hasilnya juga digambar:
- peta dengan checkpoint, rute global, trajektori berwarna waktu, footprint, dan obstakel;
- zoom area obstakel dengan bodi golf cart dan heading;
- profil gerak (vx, vy, yaw rate).

Semua pesan JSON dan gambar disimpan ke `examples/hasil_demo_<rute>/`. Opsi lain: `--deteksi`, `--margin`, `--no-show`, `--out`, `--pso` / `--tanpa-pso`.

**PSO ya/tidak:** di mode interaktif demo bertanya `Gunakan PSO untuk menghaluskan rute? [Y/n]` setelah rute dipilih (Enter = pakai PSO). Tanpa interaksi, defaultnya dengan PSO; pakai `--tanpa-pso` untuk Hybrid A* saja. Output tanpa PSO disimpan ke `examples/hasil_demo_<rute>_tanpa_pso/`, jadi hasil kedua mode bisa dibandingkan berdampingan.

## Rute global jarak jauh (dua tingkat)
Hybrid A* langsung dari start ke goal ratusan meter kehabisan iterasi. Graf checkpoint kampus tidak punya edge, jadi `plan_global` (dan replan global) memakai dua tingkat (`planning_module/global_route.py`):
1. **Rute kasar:** jalur terpendek pada occupancy grid (Dijkstra).
2. **Subgoal:** tiap ±40 m sepanjang rute kasar, ditaruh di **tengah badan jalan** dengan heading searah jalan.
3. **Detail:** Hybrid A* per segmen. Tiap segmen mulai tepat dari state akhir segmen sebelumnya, jadi rute tetap kontinu dan lolos validasi trajektori.

Rute pendek (tanpa subgoal) tetap memakai satu pencarian langsung.

Hasil pada lima rute uji kakak tingkat (golf cart 2,3 × 1,2 m). Trajektori tiap rute dibangun dan divalidasi `TrajectoryValidator`:

| Rute | Pasangan | Jalur grid | Segmen | Waktu | Trajektori |
|---|---|---|---|---|---|
| R1 | 18 → 0 | 568 m | 14 | 19,2 s | valid, bebas tabrakan |
| R2 | 36 → 26 | 716 m | 18 | 18,5 s | valid, bebas tabrakan (sebelumnya gagal setelah 151 s) |
| R3 | 23 → 36 | 752 m | 19 | 28,7 s | valid, bebas tabrakan |
| R4 | 0 → 17 | 332 m | 8 | 16,7 s | valid, bebas tabrakan |
| R5 | 24 → 0 | 381 m | 10 | 8,7 s | valid, bebas tabrakan |

**Penting untuk integrasi: goal bisa digeser.** Beberapa koordinat checkpoint (mis. 0, 17, 24, 26) tidak muat untuk footprint golf cart, misalnya karena terlalu dekat tepi jalan atau di halaman gedung. Dalam kasus itu goal digeser ke posisi layak terdekat sepanjang rute, maksimal 15 m. Pergeserannya dicatat di `message`, misalnya `goal digeser 3.3 m ke posisi layak`, dan **waypoint terakhir adalah posisi akhir yang sebenarnya**. Bila tidak ada posisi layak, `status = NO_PATH`.

Bila heading goal tidak diisi di `GoalRequest`, heading akhir mengikuti arah jalan di goal.

## Penghalusan jalur dengan PSO (`planning_module/pso_smoother.py`)
Hybrid A* hanya bisa memutar heading per 30°. Di jalan yang arahnya bukan kelipatan 30°, mobil bergeser diagonal (zig-zag) dan sering berhenti untuk mengganti konfigurasi roda. Karena itu, sebelum rute diterbitkan, jalur Hybrid A* dihaluskan dengan **PSO standar**:

- **Variabel:** geseran lateral titik kontrol tiap 5 m sepanjang jalur Hybrid A* (|geser| ≤ 2 m; start, arah awal, dan goal tetap). Kurvanya adalah cubic spline melalui titik kontrol.
- **Biaya:** panjang + kelengkungan² + penalti jarak bodi ke tepi jalan/obstakel (peta jarak EDT, bodi didekati 3 lingkaran) + penalti keras untuk hampir menabrak dan untuk kelengkungan di atas batas yaw rate.
- **PSO standar:** 24 partikel × 50 iterasi per jendela 12 titik kontrol (±60 m), inersia w turun linear 0,9 → 0,4, c1 = c2 = 2,0, seed tetap (`config.RANDOM_SEED`). Parameter ada di `PSOParameters`.
- **Trajektori:** kurva dijalankan pengikut jalur (pure pursuit, 0,5 m/s), sehingga menghasilkan sampel (x, y, θ, t, vx, ω, sudut 4 roda). Sampel ini divalidasi `TrajectoryValidator` yang sama dengan trajektori Hybrid A*. **Bila tidak lolos, rute Hybrid A* yang diterbitkan** (dicatat di `message`).
- **Waypoint terbit** diambil dari trajektori PSO tiap ±1 m. Pada rute PSO, heading = arah kurva dan mobil selalu **maju** (tanpa gerak diagonal/crab).
- **Replan:** pose mobil di kurva PSO punya heading sembarang. Modul lebih dulu **memutar mobil di tempat** ke heading rute Hybrid A* terdekat (primitive zero-turn bersudut khusus), lalu replan dan menghaluskan ulang rute baru.

Hasil pada rute uji kakak tingkat (trajektori PSO semuanya valid dan bebas tabrakan):

| Rute | Waktu PSO | Gerak lateral (sampel) HA* → PSO | Durasi tempuh HA* → PSO |
|---|---|---|---|
| R1 18 → 0 | 16,2 s | 4.220 → 0 | 1.205 → 1.120 s |
| R2 36 → 26 | 12,8–32,9 s | 5.160 → 0 | 1.494 → 1.408 s |
| R3 23 → 36 | 27,9 s | 6.300 → 0 | 1.613 → 1.474 s |
| R4 0 → 17 | 5,5 s | 3.160 → 0 | 717 → 659 s |
| R5 24 → 0 | 10,5 s | 2.420 → 0 | 798 → 766 s |
| S2 (110 m) | 2,0 s | 300 → 0 | 226 → 220 s |

PSO bisa dimatikan dengan `PathPlanningModule(pso_smoothing=False)`. `active_trajectory()` mengembalikan trajektori PSO beserta hasil validasinya.

## Asumsi & batasan saat ini
- Saat replan, mobil diasumsikan **berhenti dengan roda lurus** (sudut keempat roda = 0).
- Heading hanya berubah lewat putar di tempat dengan langkah 30°. Heading goal dan subgoal otomatis disesuaikan ke kelipatan 30° terdekat dari heading start, supaya bisa dicapai dalam toleransi 5°.
- Obstakel bersifat **statis dan permanen** sampai `clear_obstacles()` dipanggil.
- Parameter kendaraan selain ukuran bodi (2,3 × 1,2 m) masih estimasi (`config.py`).
- **Margin perencanaan:** Hybrid A* memeriksa footprint tiap 0,25 m sepanjang gerak, sedangkan validator tiap 0,05 m. Supaya bodi tidak menyerempet tepi jalan di antara sampel, planner memakai margin aman 0,05 + 0,125 m (`module.checker`), sedangkan validasi memakai margin asli 0,05 m (`module.validation_checker`).
- **Waktu komputasi:** PSO menambah ±2 s untuk rute ±100 m dan ±10–33 s untuk 500–750 m (laptop uji, angkanya berubah-ubah sesuai beban). PSO dijalankan ulang di setiap replan untuk seluruh sisa rute.
- **Celah sempit:** celah di samping obstakel yang lebih sempit dari ±2,2 m bisa dianggap tertutup oleh heuristik grid, karena sel peta 0,5 m dibulatkan ke atas saat area bebas dipersempit.
- Rute global Hybrid A* 300–750 m butuh ±9–29 s di laptop uji (belum termasuk PSO). Ini cukup sebelum mobil berangkat, tetapi replan global jarak jauh saat HOLD juga memakan waktu sebesar itu.
- Rute per segmen tidak dijamin optimal secara global: subgoal mengikuti jalur terpendek grid, bukan jalur terbaik untuk kinematika kendaraan.
- Anggaran waktu replan lokal (0,5 s) sensitif terhadap beban komputer. Bila terlewati, modul otomatis beralih ke replan global.
