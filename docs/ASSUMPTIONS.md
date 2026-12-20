# Asumsi

Detail yang tidak disebut naskah rev14. Satu baris per asumsi.

| Asumsi | Alasan | Subbab naskah |
|---|---|---|
| `legacy/` diisi dari HEAD repo lama `caf2b26` (Test-Simulation), bukan commit 63f94e3. | Commit 63f94e3 tidak ada di repo lokal. | – |
| `docs/naskah_rev14.md` belum ada; CLAUDE.md dipakai sebagai satu-satunya rujukan spesifikasi. | Berkas docx naskah rev14 tidak tersedia di folder kerja. | – |
| Jari-jari penutup 0.885 m (roda pada \|δ\| = 15.1°) dan 0.92 m (crab 30°) dihitung dari sudut-sudut bodi/roda ke pusat lingkaran terdekat. Bila seluruh tepi roda disampel, butuh 0.893 m (> ρ = 0.89 m, selisih 3 mm, roda belakang-kiri). | Mereproduksi angka naskah; celah 3 mm ditangkap validator poligon. Perlu diperiksa saat bimbingan. | 3.2.2.2 |
| Semua roda memakai sudut yang sama untuk uji 0.885 m (kasus terburuk \|δ\| = 15.1°). | Mode busur κ_max memberi roda dalam 15.1° dan roda luar 11.1°; nilai naskah cocok dengan semua roda 15.1°. | 3.2.2.2 |
| Rasterisasi: sel bebas bila probabilitas bebas hasil interpolasi > 0.5 (tepat 0.5 = terisi); setengah sel di tepi peta mengikuti sel tepi. | Ambang naskah tidak menyebut perlakuan nilai sama dengan ambang; memilih sisi aman. | 3.2.2.2 |
| EDT = jarak pusat sel bebas ke tepi sel tidak-bebas terdekat = (jarak pusat-ke-pusat) − r_m/2, dibaca pada sel terdekat titik (tanpa interpolasi). | Rintangan raster berupa persegi r_m; jarak pusat-ke-pusat melebih-lebihkan clearance ±0.1 m sehingga jalur lolos uji lingkaran tetapi gagal uji poligon. Sisa galat (≤ r_m/√2 baca sel, ~0.04 m sudut sel) ditangkap validator poligon. | 3.2.2.2 |
| O_new: sel ditandai terisi bila pusatnya berjarak ≤ r + r_m/2 dari pusat rintangan (lingkaran) atau berada di poligon yang dibesarkan r_m/2. | Sel yang tersentuh sebagian ikut terisi (konservatif). | 3.2.2.6 R1 |
| Update EDT lokal: EDT_baru = min(EDT_lama, EDT jendela) pada jendela bbox O_new + (d_safe + ρ). Tepat di dalam jendela; di luar jendela hanya jarak > d_safe + ρ yang bisa berubah, dan nilai itu tidak memengaruhi d_k < d_safe. | Rintangan hanya bertambah. | 3.2.2.6 R1 |
| Checkpoint lama digeser ke sel terdekat dengan EDT ≥ ρ + d_margin (≤ 15 m); heading awal/tujuan = arah rute Dijkstra h_h di titik itu. | Naskah tidak memberi heading checkpoint; beberapa checkpoint lama di tepi jalan. | 3.3 (G5) |
| Jalur primitif: perubahan sudut roda di batas primitif dianggap tersebar sepanjang satu primitif, jadi δ̇ = Δδ · u_ref / s_p (≤ δ̇_max karena Δδ ≤ 9°) saat menghitung ω_i. Jalur spline: δ̇ = u_ref · Δδ/Δs per sampel. | Sesuai model uji laju kemudi per primitif (Tabel 3.5); kalau dihitung per Δs = 0.05 m, lompatan 9° memberi δ̇ 4.7 rad/s yang tidak terjadi secara fisik. | 3.2.2.5 |
| Prafilter validator: poligon diperiksa bila \|δ\| > 15.1° atau d_k lingkaran < d_margin + r_m/√2 + 0.05 m. | Batas galat baca EDT dan penutupan lingkaran. | 3.2.2.5 |
| Biaya bagian Reeds-Shepp hasil ekspansi analitik = panjangnya (m), tanpa suku λ_θ, λ_μ, λ_b. | Pers. 3.1 hanya didefinisikan per primitif. | 3.2.2.3 |
| h_RS dievaluasi tertunda: simpul masuk antrian dengan f = g + h_h, h_RS dihitung saat simpul pertama kali keluar; bila f naik, simpul dimasukkan ulang. Nilai h tetap max(h_h, h_RS). | Menghemat ~10x evaluasi RS (90–120 µs per evaluasi di Python) tanpa mengubah heuristik. | 3.2.2.3 |
| Toleransi kolinear key node ε_c = 0.02 m (jarak titik ke garis tetangga). | Naskah tidak memberi nilai ε_c; 0.02 m = r_m/10. | 3.2.2.4 |
| Setelah penghapusan kolinear dan lompat-garis, titik P0 disisipkan kembali sehingga jarak antar key node sepanjang P0 ≤ 5 m. | Tanpa ini jalan lurus menyisakan nol titik interior: spline menjadi kurva Hermite ujung-ke-ujung yang menabrak tepi jalan dan tidak ada yang bisa dioptimasi PSO. 5 m sama dengan jarak titik kontrol PSO kode lama. | 3.2.2.4 |
| Parameter spline = panjang tali busur key node dasar (sebelum digeser), sama untuk semua partikel; turunan ujung = vektor satuan arah gerak P0. | Memungkinkan satu panggilan CubicSpline untuk semua partikel. | 3.2.2.4 |
| Kecepatan awal partikel ~ U(−0.2 d_max, 0.2 d_max); X partikel pertama = 0 (P_s), lainnya ~ U(−d_max, d_max). | Naskah hanya menyebut posisi awal. | 3.2.2.4 |
| SOBL: satu bilangan r ~ N(0, 1) per kandidat (bukan per dimensi); hasil −rX dipotong ke [−d_max, d_max]. | "r Gauss" tanpa indeks j; r bisa > 1. | 3.2.2.4 |
| Blok crab (eksploratif) tidak dioptimasi PSO; diambil dari P0. | Kurva crab punya θ tetap, tidak cocok dengan representasi spline busur. | 3.2.2.4 |
| Henti konvergensi: perbaikan relatif nilai kunci gbest (J bila layak, V bila tidak) < 10⁻⁴ dibanding 10 iterasi sebelumnya, dengan status kelayakan sama. | Bentuk tepat uji berhenti tidak dirinci. | 3.2.2.4 |
