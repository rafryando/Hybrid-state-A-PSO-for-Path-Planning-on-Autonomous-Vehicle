"""Fase 8: satu instans kecil per jenis, semua metode; hasil bisa dilanjutkan tanpa duplikasi."""
import csv
import pickle
from pathlib import Path
from types import SimpleNamespace

import pytest

from hapso.experiments import runner as R
from hapso.experiments import scenarios as S


@pytest.fixture(scope="module")
def P():
    return R.params("tuned")


def pick(group, split="tuning"):
    return S.load(groups=[group], split=split)[0]


@pytest.mark.parametrize("group", ["G1", "G3"])
def test_global_semua_metode(P, group):
    sc = pick(group)
    if group == "G3":
        sc = next(s for s in S.load(groups=["G3"]) if s["variation"] == "2.5x")
    prep = R.prepare_global(sc, P)
    base = R.baseline_config("tuned")
    for m in R.GLOBAL_METHODS:
        r = R.run_global(sc, prep, m, 0, P, base, audit=True)
        assert set(r) <= set(R.G_COLS)
        if r["status"] == "OK":                                  # kriteria 1 dan 2 naskah
            assert r["n_viol_kin"] == 0 and r["audit_d_min"] >= P.env.d_margin - 1e-6
        if m == "B0":
            assert r["J"] == pytest.approx(r["J_P0"], abs=1e-4)


def test_lokal_l1_dan_l5(P):
    sc = next(s for s in S.load(groups=["L1"]) if s["variation"] == "15 m")
    prep = R.prepare_local(sc, P)
    assert prep["hit"][1] - prep["hit"][0] == pytest.approx(15.0)
    r = R.run_local(sc, prep, "RP2", 0, P, audit=True)
    assert set(r) <= set(R.L_COLS) and (r["status_rep"] != "OK" or r["valid"])
    sc = pick("L5")
    r = R.run_local(sc, R.prepare_local(sc, P), "RP0", 0, P)
    assert r["status_akhir"] == "HOLD" and r["aman_berhenti"] and "d_min_poly" not in r   # tidak ada jalur dikirim


def test_lanjut_tanpa_duplikasi(tmp_path):
    scs = [pick("G1")]
    for seeds in ([0], [0, 1]):
        R.execute(scs, ["B0", "B2"], seeds, tmp_path / "g.csv", cfg="tuned", jobs=1, cache=tmp_path / "c", log=lambda *_: None)
    rows = list(csv.DictReader(open(tmp_path / "g.csv")))
    assert sorted((r["method"], r["seed"]) for r in rows) == [("B0", "0"), ("B2", "0"), ("B2", "1")]


def test_varian_strategi_dalam_satu_berkas(tmp_path, P):
    """Varian = (strategi, override) dengan nama sendiri; hasilnya sama dengan menjalankan strategi itu langsung."""
    sc = next(s for s in S.load(groups=["L1"], split="tuning") if s["variation"] == "15 m")
    V = {"A": ("RP2", {"replan": {"s_rejoin_ref": "akhir", "s_rejoin_min": 5.14}}), "N": ("RP2", {"replan": {"s_rejoin_ref": "awal", "s_rejoin_min": 5.14}})}
    R.execute([sc], ["RP0", "N", "A"], [0], tmp_path / "v.csv", cfg="tuned", jobs=1, cache=tmp_path / "c", variants=V, log=lambda *_: None)
    rows = {r["method"]: r for r in csv.DictReader(open(tmp_path / "v.csv"))}
    assert set(rows) == {"RP0", "N", "A"}
    assert float(rows["A"]["pct_ganti"]) > float(rows["N"]["pct_ganti"]) and float(rows["RP0"]["pct_ganti"]) > float(rows["A"]["pct_ganti"])
    assert float(rows["N"]["galat_pos"]) <= P.env.r_m + 1e-6                # diukur ke titik sambung, bukan ke tujuan


def test_cache_r8_berbatas_terpisah_dari_pencarian_penuh(tmp_path):
    """Pencarian R8 berbatas ekspansi disimpan dengan kunci sendiri, dipakai ulang antar seed, dan waktunya tetap dihitung."""
    Q = R.params("tuned", {"replan": {"r8_n_max": 2000}})
    sc = next(s for s in S.load(groups=["L4"], split="tuning"))
    prep = R.prepare_local(sc, Q)
    a = R.run_local(sc, prep, "RP2", 0, Q, cache=tmp_path)
    f = list(tmp_path.glob("r8_*"))
    assert len(f) == 1 and f[0].stem.endswith("_n2000")
    b = R.run_local(sc, prep, "RP2", 1, Q, cache=tmp_path)
    t = pickle.loads(f[0].read_bytes()).time
    assert a["status_akhir"] == b["status_akhir"] == "OK" and min(a["t_r8"], b["t_r8"]) > t > 0


def test_cache_r8_dua_proses_menulis_berkas_sama(tmp_path, monkeypatch):
    """Di Windows rename gagal bila tujuan sudah ada. Proses lain bisa menulis cache yang sama lebih dulu; run tidak boleh berhenti."""
    asli = Path.rename

    def rename_windows(self, tujuan):
        if Path(tujuan).exists():
            raise FileExistsError(17, "Cannot create a file when that file already exists", str(tujuan))
        return asli(self, tujuan)

    monkeypatch.setattr(Path, "rename", rename_windows)
    get, _ = R._r8_cache(tmp_path, "L4-x_12.3")

    def cari():
        lain, _ = R._r8_cache(tmp_path, "L4-x_12.3")
        lain(lambda: SimpleNamespace(heuristic=1, explored=1, time=0.5, nilai=7))       # proses lain selesai lebih dulu
        return SimpleNamespace(heuristic=1, explored=1, time=0.5, nilai=7)

    assert get(cari).nilai == 7
    assert [f.suffix for f in tmp_path.iterdir()] == [".pkl"]                       # tidak ada berkas sementara tertinggal


def test_simpan_saat_berkas_sedang_dibaca_proses_lain(tmp_path, monkeypatch):
    """Windows menolak mengganti berkas yang sedang dibuka: bila cache sudah ada, isinya dipakai; bila belum, galat diteruskan."""
    def tolak(*_):
        raise PermissionError(13, "Access is denied")

    monkeypatch.setattr(R.os, "replace", tolak)
    f = tmp_path / "a.pkl"
    with pytest.raises(PermissionError):
        R._simpan(f, 1)
    f.write_bytes(pickle.dumps(2))
    R._simpan(f, 2)
    assert pickle.loads(f.read_bytes()) == 2 and [x.name for x in tmp_path.iterdir()] == ["a.pkl"]
