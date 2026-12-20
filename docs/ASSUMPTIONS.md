# Asumsi

Detail yang tidak disebut naskah rev14. Satu baris per asumsi.

| Asumsi | Alasan | Subbab naskah |
|---|---|---|
| `legacy/` diisi dari HEAD repo lama `caf2b26` (Test-Simulation), bukan commit 63f94e3. | Commit 63f94e3 tidak ada di repo lokal. | – |
| `docs/naskah_rev14.md` belum ada; CLAUDE.md dipakai sebagai satu-satunya rujukan spesifikasi. | Berkas docx naskah rev14 tidak tersedia di folder kerja. | – |
| Jari-jari penutup 0.885 m (roda pada \|δ\| = 15.1°) dan 0.92 m (crab 30°) dihitung dari sudut-sudut bodi/roda ke pusat lingkaran terdekat. Bila seluruh tepi roda disampel, butuh 0.893 m (> ρ = 0.89 m, selisih 3 mm, roda belakang-kiri). | Mereproduksi angka naskah; celah 3 mm ditangkap validator poligon. Perlu diperiksa saat bimbingan. | 3.2.2.2 |
| Semua roda memakai sudut yang sama untuk uji 0.885 m (kasus terburuk \|δ\| = 15.1°). | Mode busur κ_max memberi roda dalam 15.1° dan roda luar 11.1°; nilai naskah cocok dengan semua roda 15.1°. | 3.2.2.2 |
