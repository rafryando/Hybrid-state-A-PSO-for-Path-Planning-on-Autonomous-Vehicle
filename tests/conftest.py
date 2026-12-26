"""Tes memeriksa angka uji naskah rev14 (CLAUDE.md), jadi default tes = rev14.
Config tuned dan final (default aplikasi) diuji secara eksplisit di test_params dan test_pso."""
import os

os.environ["HAPSO_PLANNER"] = "rev14"
