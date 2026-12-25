"""B4: A*-PSO dasar (A* 8 tetangga + PSO standar) dan sambungan B4/B5 ke runner."""
import numpy as np
import pytest

from hapso.baselines import astar_pso, b2_apso
from hapso.env.grid_map import GridMap
from hapso.experiments import runner as R
from hapso.experiments import scenarios as S
from hapso.params import load_params, planner_config_path


@pytest.fixture(scope="module")
def P():
    return load_params(planner_yaml=planner_config_path("tuned"))


@pytest.fixture(scope="module")
def room():
    g = np.ones((140, 190), np.int8)
    g[20:120, 20:170] = 0
    g[55:85, 85:95] = 1
    gm = GridMap(g, 0.2, (0.0, 0.0))
    gm.edt()
    return gm, (7.0, 13.0, 0.0), (31.0, 14.0, 0.0)


def test_pso_standar_menemukan_minimum(P):
    """Bola bergeser dengan kendala: minimum terkendala di x0 = 0.5 diketahui secara analitik."""
    c = np.array([0.2, -0.7, 0.9])

    def ev(X):
        V = np.maximum(0.0, 0.5 - X[:, 0])
        return V <= 1e-9, ((X - c) ** 2).sum(axis=1), V
    r = astar_pso.pso(ev, 3, P.pso, np.random.default_rng(0))
    assert r.feasible and r.x == pytest.approx([0.5, -0.7, 0.9], abs=0.02) and r.J == pytest.approx(0.09, abs=0.01)


def test_pso_memakai_inersia_linear_dan_np_evaluasi_per_iterasi(P):
    """Standar: N_p evaluasi per iterasi (tanpa langkah SOBL), posisi selalu di dalam batas."""
    sizes, far = [], []

    def ev(X):
        sizes.append(len(X))
        far.append(np.abs(X).max())
        return np.ones(len(X), bool), (X ** 2).sum(axis=1) + 1.0, np.zeros(len(X))
    r = astar_pso.pso(ev, 4, P.pso, np.random.default_rng(1))
    assert sizes == [P.pso.N_p] * (r.iterations + 1) and max(far) <= P.pso.d_max + 1e-12


def test_b4_menurunkan_waktu_gerak_dan_seed(P, room):
    gm, s, g = room
    A = b2_apso.prepare(P, gm, s, g)
    a, b, c = (astar_pso.run(P, gm, s, g, A, seed=k) for k in (1, 1, 2))
    assert np.array_equal(a.g.x, b.g.x) and not np.array_equal(a.g.x, c.g.x)
    assert a.pso["T"] <= a.pso["T0"] + 1e-9 and a.pso["feasible"]
    assert (a.status == "OK") == a.validation["G"].ok and (a.path is None) == (a.status == "HOLD")


def test_runner_b4_b5(P):
    for sc in S.load(groups=["G4"], split="tuning"):                       # instans dengan simpul interior
        prep = R.prepare_global(sc, P, None)
        if len(prep["astar"].nodes) > 2:
            break
    base = R.baseline_config("evaluasi")
    r4, r5 = (R.run_global(sc, prep, m, 0, P, base) for m in ("B4", "B5"))
    assert r4["method"] == "B4" and r4["expansions"] == prep["astar"].expansions and r4["iter_pso"] > 0
    assert r5["status"] == "OK" and r5["n_viol_kin"] == 0 and r5["d_min_poly"] >= P.env.d_margin
    assert r5["search_ok"] and r5["expansions"] > 0
    assert r5["J"] > 0 and r5["t_search"] < r5["t_global"]
    assert "B5" in R.DETERMINISTIC and "B4" not in R.DETERMINISTIC and {"B4", "B5"} <= set(R.GLOBAL_METHODS)
