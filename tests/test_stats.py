"""Fase 8: statistik dengan nilai rujukan yang bisa dihitung tangan."""
import math

import numpy as np
import pytest

from hapso.experiments import stats as T


def test_holm():
    assert T.holm([0.01, 0.04, 0.03, 0.005]) == pytest.approx([0.03, 0.06, 0.06, 0.02])
    r = T.holm([0.01, math.nan, 0.04])
    assert r[0] == pytest.approx(0.02) and math.isnan(r[1]) and r[2] == pytest.approx(0.04)


def test_wilcoxon_dan_rank_biserial():
    b = np.arange(1.0, 11.0)
    assert T.wilcoxon(b - 0.5, b) == pytest.approx(2 / 2 ** 10, rel=0.8)      # semua turun, eksak ~0.002
    assert T.rank_biserial(b - 0.5, b) == 1.0 and T.rank_biserial(b, b) == 0.0
    assert T.wilcoxon(b, b) == 1.0 and math.isnan(T.wilcoxon([], []))


def test_mcnemar_eksak():
    a, b = np.r_[np.ones(6), np.zeros(4)], np.r_[np.zeros(6), np.zeros(4)]
    p, n10, n01 = T.mcnemar(a, b)
    assert (n10, n01) == (6, 0) and p == pytest.approx(2 * 0.5 ** 6)
    assert T.mcnemar(a, a)[0] == 1.0


def test_pers_3_7():
    assert T.improvement(0.25, 1.0) == pytest.approx(75.0)
