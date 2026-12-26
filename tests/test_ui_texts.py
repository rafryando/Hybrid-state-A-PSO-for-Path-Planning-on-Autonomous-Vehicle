"""Uji kalimat di antarmuka (hapso/ui/texts.py): simbol dan kode internal diganti bahasa biasa."""
import re
from pathlib import Path

import pytest

from hapso.ui import texts as T

SRC = Path(__file__).resolve().parents[1] / "hapso"
SYMBOLS = re.compile(r"κ|Δ|θ|σ|kappa|J\(|\bt_|d_k|_|\bR[1-8]\b|\bP0\b|\bPs\b|\bPSO\b.*=")


def test_nama_metrik_memakai_arti_dan_simbol_hanya_di_keterangan():
    rows = [r for _, group in T.METRICS for r in group]
    assert [g for g, _ in T.METRICS] == ["Kualitas jalur", "Keamanan", "Waktu komputasi"]
    for key, name, tip in rows:
        assert not SYMBOLS.search(name), name
        assert len(name) <= 34 and tip
    tips = " ".join(t for _, _, t in rows)
    for symbol in ("κ maks", "t_rep", "t_search", "t_PSO", "t_global", "d_k", "J(P0)", "J(Ps)", "J(G)"):
        assert symbol in tips, symbol


def test_semua_keputusan_perencanaan_ulang_punya_kalimat():
    code = (SRC / "replan" / "local.py").read_text(encoding="utf-8")
    actions = set(re.findall(r'"(hold_[a-z0-9_]+):?"', code)) | {"lanjut", "lanjut_dekat", "r8_rute_baru"}
    actions |= {f"kirim_{a}{b}" for a in ("ulang_penuh", "perbaikan") for b in ("", "_r7")} | {"hold_r8_gagal:validator_rejected_all"}
    assert len(actions) > 10
    for a in actions:
        text = T.replan_text(a)
        assert text[0].isupper() and "_" not in text, a


def test_semua_pelanggaran_validator_punya_kalimat():
    code = (SRC / "path" / "validator.py").read_text(encoding="utf-8")
    kinds = set(re.findall(r'V\.append\(\(int\([^)]*\), "([a-z_]+)"', code))
    assert {"kappa", "clearance", "steer_rate"} <= kinds
    for k in kinds:
        assert "_" not in T.check_text({"ok": False, "kinds": [k]}) and k not in T.check_text({"ok": False, "kinds": [k]})
    assert T.check_text({"ok": True, "kinds": []}) == "Lolos"


def test_angka_memakai_koma_desimal():
    assert T.num(1.8634, 2, "m/s") == "1,86 m/s" and T.num(38.5195, 2, "m") == "38,52 m"
    assert T.curvature(0.30023) == "0,300 1/m (radius 3,3 m)" and T.curvature(0.0) == "0,000 1/m (lurus)"
    assert T.cost(0.7503507, 0.2552184) == "0,7504 → 0,2552 (turun 66%)"


@pytest.mark.parametrize("chosen, failsafe, text", [("G", False, "Hasil optimasi PSO"), ("P0", False, "Rute awal Hybrid A*"),
                                                    ("P0", True, "Rute awal Hybrid A* (cadangan)")])
def test_kandidat_terkirim(chosen, failsafe, text):
    assert T.candidate(chosen, failsafe) == text
