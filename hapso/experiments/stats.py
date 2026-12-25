"""Statistik Subbab 3.3: Wilcoxon berpasangan (Pratt), Holm, McNemar eksak, rank-biserial, Pers. 3.7."""
from __future__ import annotations

import math

import numpy as np
from scipy import stats as st

TOL = 1e-9


def describe(v):
    v = np.asarray([x for x in v if x is not None and np.isfinite(x)], float)
    if len(v) == 0:
        return {"n": 0, "median": math.nan, "q1": math.nan, "q3": math.nan, "mean": math.nan, "sd": math.nan}
    q1, q2, q3 = np.percentile(v, [25, 50, 75])
    return {"n": len(v), "median": float(q2), "q1": float(q1), "q3": float(q3), "mean": float(v.mean()),
            "sd": float(v.std(ddof=1)) if len(v) > 1 else 0.0}


def shapiro(diff):
    d = np.asarray(diff, float)
    return float(st.shapiro(d).pvalue) if len(d) >= 3 and np.ptp(d) > TOL else math.nan


def rank_biserial(p, b):
    """(W_b>p - W_b<p) / jumlah rank tak nol; +1 = P selalu lebih kecil dari pembanding. Nol ikut diberi rank (Pratt)."""
    d = np.asarray(b, float) - np.asarray(p, float)
    d[np.abs(d) < TOL] = 0.0
    r = st.rankdata(np.abs(d))
    tot = r[d != 0].sum()
    return float((r[d > 0].sum() - r[d < 0].sum()) / tot) if tot else 0.0


def wilcoxon(p, b):
    """p-value dua sisi, selisih nol diperlakukan dengan Pratt. NaN bila < 1 pasangan; 1 bila semua selisih nol."""
    d = np.asarray(p, float) - np.asarray(b, float)
    if len(d) == 0:
        return math.nan
    d[np.abs(d) < TOL] = 0.0
    if not d.any():
        return 1.0
    return float(st.wilcoxon(d, zero_method="pratt").pvalue)


def holm(ps):
    """p terkoreksi Holm; NaN dibiarkan dan tidak dihitung dalam keluarga."""
    ps = np.asarray(ps, float)
    out = np.full(len(ps), math.nan)
    ok = np.flatnonzero(np.isfinite(ps))
    run = 0.0
    for i, k in enumerate(ok[np.argsort(ps[ok], kind="stable")]):
        run = max(run, min(1.0, (len(ok) - i) * ps[k]))
        out[k] = run
    return out


def mcnemar(a, b):
    """Uji eksak dua sisi. a, b boolean per instans. -> (p, hanya a berhasil, hanya b berhasil)."""
    a, b = np.asarray(a, bool), np.asarray(b, bool)
    n10, n01 = int((a & ~b).sum()), int((~a & b).sum())
    n = n10 + n01
    return (1.0 if n == 0 else float(st.binomtest(n10, n, 0.5).pvalue)), n10, n01


def improvement(m_p, m_b):
    """Pers. 3.7: (m_B - m_P) / m_B x 100%."""
    return (m_b - m_p) / m_b * 100 if m_b else math.nan
