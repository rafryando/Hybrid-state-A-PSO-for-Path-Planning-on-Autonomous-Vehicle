# Asumsi

Detail yang tidak disebut naskah rev14. Satu baris per asumsi.

| Asumsi | Alasan | Subbab naskah |
|---|---|---|
| `legacy/` diisi dari HEAD repo lama `caf2b26` (Test-Simulation), bukan commit 63f94e3. | Commit 63f94e3 tidak ada di repo lokal. | – |
| `docs/naskah_rev14.md` belum ada; CLAUDE.md dipakai sebagai satu-satunya rujukan spesifikasi. | Berkas docx naskah rev14 tidak tersedia di folder kerja. | – |
| Jari-jari penutup 0.885 m (roda pada \|δ\| = 15.1°) dan 0.92 m (crab 30°) dihitung dari sudut-sudut bodi/roda ke pusat lingkaran terdekat. Bila seluruh tepi roda disampel, butuh 0.893 m (> ρ = 0.89 m, selisih 3 mm, roda belakang-kiri). | Mereproduksi angka naskah; celah 3 mm ditangkap validator poligon. Perlu diperiksa saat bimbingan. | 3.2.2.2 |
| Semua roda memakai sudut yang sama untuk uji 0.885 m (kasus terburuk \|δ\| = 15.1°). | Mode busur κ_max memberi roda dalam 15.1° dan roda luar 11.1°; nilai naskah cocok dengan semua roda 15.1°. | 3.2.2.2 |
| Rasterisasi: sel bebas bila probabilitas bebas hasil interpolasi > 0.5 (tepat 0.5 = terisi); setengah sel di tepi peta mengikuti sel tepi. | Ambang naskah tidak menyebut perlakuan nilai sama dengan ambang; memilih sisi aman. | 3.2.2.2 |
| EDT = jarak pusat sel bebas ke pusat sel tidak-bebas terdekat (m), dibaca pada sel terdekat titik (tanpa interpolasi). | Naskah hanya menyebut EDT; galat diskretisasi ≤ r_m/√2 ditangkap validator poligon. | 3.2.2.2 |
| O_new: sel ditandai terisi bila pusatnya berjarak ≤ r + r_m/2 dari pusat rintangan (lingkaran) atau berada di poligon yang dibesarkan r_m/2. | Sel yang tersentuh sebagian ikut terisi (konservatif). | 3.2.2.6 R1 |
| Update EDT lokal: EDT_baru = min(EDT_lama, EDT jendela) pada jendela bbox O_new + (d_safe + ρ). Tepat di dalam jendela; di luar jendela hanya jarak > d_safe + ρ yang bisa berubah, dan nilai itu tidak memengaruhi d_k < d_safe. | Rintangan hanya bertambah. | 3.2.2.6 R1 |
| Checkpoint lama digeser ke sel terdekat dengan EDT ≥ ρ + d_margin (≤ 15 m); heading awal/tujuan = arah rute Dijkstra h_h di titik itu. | Naskah tidak memberi heading checkpoint; beberapa checkpoint lama di tepi jalan. | 3.3 (G5) |
