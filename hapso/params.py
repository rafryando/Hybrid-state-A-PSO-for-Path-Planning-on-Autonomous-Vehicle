"""Parameter naskah rev14 (Tabel 3.2, 3.5, 3.6, Subbab 3.2.2.6) sebagai dataclass beku.

Nilai dibaca dari configs/*.yaml. Sudut di YAML dalam derajat, di sini radian.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path

import yaml

CONFIG_DIR = Path(__file__).resolve().parent.parent / "configs"
MARGIN = 0.85  # hanya untuk status "Terukur"


def _effective(entry: dict) -> float:
    """Nilai pakai: margin 85% hanya untuk status Terukur (batas atas x0.85, batas bawah /0.85)."""
    value = float(entry["value"])
    if entry.get("status") == "Terukur":
        kind = entry.get("kind")
        if kind == "upper":
            value *= MARGIN
        elif kind == "lower":
            value /= MARGIN
    if entry.get("unit", "").startswith("deg"):
        value = math.radians(value)
    return value


@dataclass(frozen=True)
class VehicleParams:
    L: float
    W: float
    body_length: float
    body_width: float
    e: float
    overhang_front: float
    overhang_rear: float
    camera_offset: float
    wheel_radius: float
    wheel_width: float
    wheel_diameter: float
    delta_max: float
    delta_dot_max: float
    u_max: float
    omega_max: float
    r_max: float
    R_min: float
    a_dec: float
    u_ref: float
    crab_beta: float
    status: dict = field(default_factory=dict, compare=False, repr=False)

    @property
    def kappa_max(self) -> float:
        return 1.0 / self.R_min

    @property
    def body_front_x(self) -> float:
        return self.L / 2 + self.overhang_front

    @property
    def body_rear_x(self) -> float:
        return -(self.L / 2 + self.overhang_rear)

    @property
    def d_stop(self) -> float:
        return self.u_max ** 2 / (2 * self.a_dec)

    @property
    def steer_axes(self):
        """Sumbu kemudi (x, y) urutan FL, FR, RL, RR."""
        a, b = self.L / 2, self.W / 2
        return ((a, b), (a, -b), (-a, b), (-a, -b))


@dataclass(frozen=True)
class EnvParams:
    r_m: float
    circle_x: tuple
    rho: float
    d_margin: float
    d_safe: float
    free_threshold: float


@dataclass(frozen=True)
class SearchParams:
    dtheta: float
    sp_factor: float
    lambda_theta: float
    lambda_mu: float
    lambda_b: float
    h_factor: float
    N_a: int
    eps_theta: float
    N_max: int
    modes: tuple
    h_weight: float = 1.0       # bobot heuristik f = g + w h (naskah: 1.0, tanpa bobot)
    key_kappa: bool = True      # kunci sel memuat i_kappa (naskah: ya)
    rs_radius: float | None = None  # radius sambungan analitik Reeds-Shepp (m); None = R_min (naskah)


@dataclass(frozen=True)
class PSOParams:
    N_p: int
    K_max: int
    c1: float
    c2: float
    d_max: float
    v_frac: float
    chi_max: float
    chi_min: float
    rb: float
    m_max: int
    stall_tol: float
    stall_iters: int
    eps_c: float
    node_spacing_max: float
    eps_S: float
    eps_delta: float
    weights: dict


@dataclass(frozen=True)
class ReplanParams:
    sensor_range: float
    t_lat: float
    t_bud: float
    t_pso_min: float
    t_pose: float
    s_rejoin_min: float
    eps_theta: float
    s_rejoin_ref: str = "awal"      # "awal": dari k_hit (naskah R3); "akhir": dari akhir ruas tertutup
    rejoin_ke_tujuan: bool = True   # bila s_rejoin melewati ujung jalur, tujuan dicoba sebagai k_b (naskah R7); False: langsung HOLD (uji sebelum 2026-12-26)
    r8: str = "P"                   # metode pemulihan R8 untuk RP2; rantai cadangan dipisah ">", mis. "P>B5"
    r8_n_max: int | None = None     # batas ekspansi Hybrid A* di R8 bila masih ada metode cadangan sesudahnya
    b5: dict = field(default_factory=dict)   # parameter Field D* + DWA untuk R8 (kunci DWAParams/B5Params); kosong = bawaan kode


@dataclass(frozen=True)
class Params:
    vehicle: VehicleParams
    env: EnvParams
    search: SearchParams
    pso: PSOParams
    replan: ReplanParams
    ds: float

    # --- properti turunan (lihat "Angka uji" CLAUDE.md) ---
    @property
    def kappa_max(self) -> float:
        return self.vehicle.kappa_max

    @property
    def s_p(self) -> float:
        return self.search.sp_factor * self.env.r_m

    @property
    def steer_step_max(self) -> float:
        """Perubahan sudut roda maksimum per primitif: delta_dot_max * s_p / u_ref."""
        return self.vehicle.delta_dot_max * self.s_p / self.vehicle.u_ref

    @property
    def d_stop(self) -> float:
        return self.vehicle.d_stop

    @property
    def d_det(self) -> float:
        return self.replan.sensor_range - self.vehicle.camera_offset

    @property
    def t_bud_theoretical(self) -> float:
        """Pers. 3.5."""
        return (self.d_det - self.d_stop - self.env.d_margin) / self.vehicle.u_max - self.replan.t_lat

    @property
    def inflation_radius(self) -> float:
        return self.vehicle.body_width / 2 + self.env.d_margin

    @property
    def s_rejoin(self) -> float:
        return max(self.replan.s_rejoin_min, 2 * self.vehicle.body_length)

    @property
    def body_front_x(self) -> float:
        return self.vehicle.body_front_x

    @property
    def body_rear_x(self) -> float:
        return self.vehicle.body_rear_x


DEFAULT_PLANNER = "final"   # metode yang dievaluasi (user 2026-12-26); sebelumnya "tuned"; naskah = "rev14"


def planner_name() -> str:
    import os
    return os.environ.get("HAPSO_PLANNER", DEFAULT_PLANNER)


def planner_config_path(name: str | None = None) -> Path:
    """configs/planner_<nama>.yaml; nama dari argumen, variabel lingkungan HAPSO_PLANNER, atau DEFAULT_PLANNER."""
    return CONFIG_DIR / f"planner_{name or planner_name()}.yaml"


def load_params(vehicle_yaml: Path | None = None, planner_yaml: Path | None = None,
                **overrides) -> Params:
    """Muat parameter. overrides: r_m=0.1 (sensitivitas resolusi), search={...}, pso={...}, replan={...}
    (kunci sama dengan berkas YAML, mis. search={"dtheta_deg": 7.5}) untuk tuning."""
    v = yaml.safe_load(Path(vehicle_yaml or CONFIG_DIR / "vehicle_rev14.yaml").read_text())
    p = yaml.safe_load(Path(planner_yaml or planner_config_path()).read_text())

    vehicle = VehicleParams(**{k: _effective(e) for k, e in v.items()},
                            status={k: e["status"] for k, e in v.items()})
    env_cfg = dict(p["env"])
    if "r_m" in overrides:
        env_cfg["r_m"] = overrides.pop("r_m")
    env = EnvParams(**{**env_cfg, "circle_x": tuple(env_cfg["circle_x"])})

    s = {**p["search"], **overrides.pop("search", {})}
    search = SearchParams(
        dtheta=math.radians(s.pop("dtheta_deg")), eps_theta=math.radians(s.pop("eps_theta_deg")),
        modes=tuple(s.pop("modes")), N_a=int(s.pop("N_a")), N_max=int(s.pop("N_max")), **s)

    q = {**p["pso"], **overrides.pop("pso", {})}
    q["weights"] = dict(p["weight_sets"][q["weights"]])
    pso = PSOParams(**q)

    r = {**p["replan"], **overrides.pop("replan", {})}
    replan = ReplanParams(eps_theta=math.radians(r.pop("eps_theta_deg")), **r)

    params = Params(vehicle=vehicle, env=env, search=search, pso=pso, replan=replan,
                    ds=float(p["path"]["ds"]))
    if overrides:
        raise TypeError(f"override tidak dikenal: {sorted(overrides)}")
    return params


def weight_set(name: str) -> dict:
    p = yaml.safe_load((CONFIG_DIR / "planner_rev14.yaml").read_text())
    return dict(p["weight_sets"][name])
