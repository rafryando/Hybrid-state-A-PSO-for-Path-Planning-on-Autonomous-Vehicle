"""Kalimat dan format angka di antarmuka. Nama metrik memakai artinya; simbol naskah hanya ada di keterangan (tooltip)."""
from __future__ import annotations

METRICS = [
    ("Kualitas jalur", [
        ("jalur", "Jalur yang dipakai",
         "Kandidat berbiaya terendah di antara yang lolos pemeriksaan: rute awal Hybrid A* (P0) atau hasil optimasi PSO (G)."),
        ("panjang", "Panjang rute",
         "Simbol: L. Setelah perencanaan ulang: jarak yang sudah ditempuh ditambah sisa jalur baru."),
        ("lengkung", "Kelengkungan maksimum",
         "Simbol: κ maks. Tajamnya belokan paling tajam, sama dengan 1 dibagi radius belok. Batas kendaraan 0,333 1/m (radius 3 m). "
         "Setelah perencanaan ulang, dihitung dari titik deteksi."),
        ("henti", "Jumlah titik henti",
         "Tempat kendaraan berhenti: saat ganti arah maju/mundur, saat roda harus diputar besar, dan di tujuan."),
        ("biaya", "Biaya jalur, awal → akhir",
         "Simbol: J(P0) → J(G). Gabungan panjang, kelengkungan, kehalusan, dan jarak ke rintangan; makin kecil makin baik. "
         "J(Ps) = biaya kurva sebelum optimasi. Nilai ini untuk rencana awal, bukan hasil perencanaan ulang."),
        ("deviasi", "Geseran kurva dari rute awal",
         "Simbol: deviasi Ps ke P0. Jarak menyamping terbesar antara kurva sebelum optimasi dan rute awal Hybrid A*."),
    ]),
    ("Keamanan", [
        ("jarak", "Jarak terdekat ke rintangan",
         "Simbol: d_k minimum. Batas terkecil yang diizinkan 0,300 m. Diukur dari lingkaran pemeriksa, atau dari bentuk bodi "
         "asli bila jalurnya dekat rintangan; kedua ukuran itu tidak bisa dibandingkan langsung."),
        ("periksa", "Pemeriksaan kelayakan",
         "Validator: kelengkungan, laju yaw, laju roda, sudut dan laju kemudi, serta tabrakan di sepanjang jalur."),
        ("replan", "Rintangan baru",
         "Keputusan perencana setelah rintangan baru muncul."),
    ]),
    ("Waktu komputasi", [
        ("t_cari", "Pencarian rute awal", "Simbol: t_search. Lama pencarian Hybrid A*, dan jumlah titik yang diperiksa (ekspansi)."),
        ("t_opt", "Optimasi jalur", "Simbol: t_PSO. Lama optimasi PSO untuk seluruh rute."),
        ("t_total", "Total perencanaan awal", "Simbol: t_global. Pencarian, optimasi, dan pemeriksaan."),
        ("t_ulang", "Perencanaan ulang", "Simbol: t_rep. Dari rintangan terdeteksi sampai jalur baru atau keputusan berhenti siap. Target 1 s. "
         "Bila kendaraan berhenti, waktu mencari rute baru ditulis terpisah karena bukan bagian dari t_rep."),
    ]),
]

REPLAN = {
    "lanjut": "Jalur tetap aman, lanjut",
    "lanjut_dekat": "Jalur tetap aman, tetapi dekat",
    "kirim_perbaikan": "Jalur diperbaiki",
    "kirim_perbaikan_r7": "Jalur diperbaiki lebih panjang",
    "kirim_ulang_penuh": "Rute baru sampai tujuan",
    "kirim_ulang_penuh_r7": "Rute baru sampai tujuan",
    "hold_jarak_kurang": "Berhenti: rintangan terlalu dekat",
    "hold_ulang_berulang": "Berhenti: perbaikan terus terlambat",
    "hold_r6_terlalu_dekat": "Berhenti: rintangan terlalu dekat",
    "hold_perbaikan_gagal": "Berhenti: perbaikan tidak ditemukan",
    "hold_r7_sampai_tujuan": "Berhenti: sisa jalur tertutup",
    "hold_tujuan_tak_tercapai": "Berhenti: tujuan tidak terjangkau",
    "hold_r8_gagal": "Berhenti: rute baru tidak ditemukan",
    "r8_rute_baru": "Rute baru dari posisi berhenti",
}

CHECKS = {
    "kappa": "belokan terlalu tajam", "yaw_rate": "bodi berputar terlalu cepat", "wheel_speed": "roda berputar terlalu cepat",
    "steer_angle": "sudut roda terlalu besar", "steer_rate": "roda dibelokkan terlalu cepat", "clearance": "terlalu dekat rintangan",
}

METHODS = {"P": "Hybrid A* + PSO usulan (P)", "B3": "Hybrid A* + PSO standar (B3)", "B0": "Hybrid A* saja (B0)"}
STRATEGIES = {"RP2": "Perbaiki sebagian jalur (RP2)", "RP1": "Ulang penuh dengan PSO (RP1)", "RP0": "Ulang penuh tanpa PSO (RP0)"}
WEIGHTS = {"W1": "W1: semua sama", "W2": "W2: utamakan belokan halus", "W3": "W3: utamakan rute pendek"}

DISCLAIMER = "Animasi ilustratif, keluaran perencana berupa jalur tanpa waktu"
HINT = "Klik peta untuk menambah rintangan"


def num(v, digits, unit=""):
    return (f"{v:.{digits}f}".replace(".", ",") + (" " + unit if unit else ""))


def curvature(k):
    return num(k, 3, "1/m") + (f" (radius {num(1 / k, 1)} m)" if k > 1e-3 else " (lurus)")


def cost(j0, jg):
    drop = f" (turun {round(100 * (1 - jg / j0))}%)" if jg < j0 else ""
    return f"{num(j0, 4)} → {num(jg, 4)}{drop}"


def candidate(chosen, failsafe=False):
    name = {"G": "Hasil optimasi PSO", "P0": "Rute awal Hybrid A*"}.get(chosen, chosen)
    return name + (" (cadangan)" if failsafe else "")


def replan_text(action):
    return REPLAN[action.split(":")[0]]


def check_text(check):
    return "Lolos" if check["ok"] else "Gagal: " + ", ".join(CHECKS[k] for k in check["kinds"])


def clearance(check):
    if check["clearance"] <= 0:
        return "Jalur lama menabrak rintangan"
    return num(check["clearance"], 3, "m") + (" (bentuk bodi)" if check["shape"] == "poligon" else " (lingkaran)")
