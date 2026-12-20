"""
Penghalusan jalur Hybrid A* dengan PSO standar.

Masalah: Hybrid A* hanya bisa memutar heading per 30 deg, sehingga di
jalan yang arahnya bukan kelipatan 30 deg kendaraan bergeser diagonal /
zig-zag dan sering berhenti untuk mengganti konfigurasi roda.

Pendekatan:
    1. Jalur Hybrid A* menjadi REFERENSI. Titik kontrol tiap
       control_spacing m; variabel PSO = geseran lateral d_k tiap titik
       kontrol (tegak lurus arah referensi, |d_k| <= max_offset).
       Titik kontrol pertama & terakhir tetap (start & goal).
    2. Kurva = cubic spline melalui titik kontrol.
    3. Biaya (per kandidat):
           J = panjang
             + w_curvature  * integral(kappa^2) ds
             + w_clearance  * integral(max(0, c_des - c)^2) ds
             + w_hard       * integral(max(0, c_min - c)^2) ds     (hampir menabrak)
             + w_hard       * integral(max(0, |kappa| - kappa_max)^2) ds
             + w_offset     * sum(d_k^2)
       c = jarak bodi ke halangan terdekat (peta jarak / EDT, bodi
       didekati 3 lingkaran yang menutup persegi panjang footprint).
    4. PSO standar: inersia w turun linear 0.9 -> 0.4, c1 = c2 = 2.0,
       kecepatan dibatasi, seed tetap (config.RANDOM_SEED).
       Rute panjang dioptimasi per jendela titik kontrol (berurutan),
       titik kontrol di luar jendela tetap.
    5. Kurva hasil dijalankan pengikut jalur (pure pursuit) dengan
       kecepatan konstan -> trajektori berwaktu (vx, omega, sudut 4 roda)
       yang konsisten secara kinematika, lalu divalidasi dengan
       TrajectoryValidator yang sama dengan trajektori Hybrid A*.
       Bila tidak lolos, pemanggil tetap memakai jalur Hybrid A*.
"""

import math
import time
from dataclasses import dataclass, field

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import distance_transform_edt

import config

from planning.trajectory_builder import Trajectory, TrajectoryPoint


WHEELS = ("FL", "FR", "RL", "RR")


@dataclass
class PSOParameters:
    """Parameter PSO standar dan fungsi biaya (nilai awal, bisa dituning)."""

    particles: int = 24
    iterations: int = 50
    inertia_start: float = 0.9
    inertia_end: float = 0.4
    c1: float = 2.0                 # kognitif (pbest)
    c2: float = 2.0                 # sosial (gbest)
    velocity_fraction: float = 0.2  # |v| <= fraksi * rentang variabel
    seed: int = config.RANDOM_SEED

    control_spacing: float = 5.0    # m antar titik kontrol
    max_offset: float = 2.0         # m geseran lateral maksimum
    window: int = 12                # titik kontrol per jendela PSO
    sample_step: float = 0.25       # m sampling kurva saat evaluasi

    desired_clearance: float = 0.5  # m jarak bodi ke halangan yang diinginkan
    min_clearance: float = 0.15     # m di bawah ini dianggap hampir menabrak
    w_curvature: float = 5.0
    w_clearance: float = 10.0
    w_hard: float = 1.0e4
    w_offset: float = 0.01


@dataclass
class SmoothingResult:
    ok: bool
    message: str
    path_xy: np.ndarray = None              # kurva hasil PSO (sampel)
    trajectory: Trajectory = None           # trajektori pengikut jalur
    validation: dict = None
    cost_reference: float = math.nan        # biaya kurva tanpa geseran
    cost_optimized: float = math.nan
    pso_time_s: float = 0.0
    evaluations: int = 0
    history: list = field(default_factory=list)   # gbest per iterasi (jendela terakhir)


# ============================================================
# PETA JARAK
# ============================================================

class ClearanceMap:
    """
    Jarak (m) dari pusat sel ke sel terisi terdekat, dihitung dengan EDT
    pada potongan peta di sekitar rute (termasuk obstakel dinamis yang
    sudah dicap ke grid).
    """

    def __init__(self, environment, xy, pad=15.0):

        res = environment.resolution
        x0, y0 = xy.min(axis=0) - pad
        x1, y1 = xy.max(axis=0) + pad

        c0, r0 = environment.world_to_grid(x0, y0)
        c1, r1 = environment.world_to_grid(x1, y1)
        c0, r0 = max(c0, 0), max(r0, 0)
        c1 = min(c1 + 1, environment.width)
        r1 = min(r1 + 1, environment.height)

        free = environment.get_grid()[r0:r1, c0:c1] == 0

        # Jarak pusat sel ke pusat sel terisi, dikurangi setengah diagonal
        # sel supaya menjadi batas bawah jarak ke TEPI sel terisi.
        self.distance = (
            distance_transform_edt(free) * res - res * math.sqrt(2.0) / 2.0
        )

        self.res = res
        self.c0, self.r0 = c0, r0
        self.origin_x = environment.origin_x
        self.origin_y = environment.origin_y

    def lookup(self, x, y):

        cols = np.floor((x - self.origin_x) / self.res).astype(int) - self.c0
        rows = np.floor((y - self.origin_y) / self.res).astype(int) - self.r0

        h, w = self.distance.shape
        inside = (cols >= 0) & (cols < w) & (rows >= 0) & (rows < h)

        out = np.full(np.shape(x), -1.0)
        out[inside] = self.distance[rows[inside], cols[inside]]

        return out


# ============================================================
# GEOMETRI KURVA
# ============================================================

def resample_polyline(xy, step):

    seg = np.hypot(*np.diff(xy, axis=0).T)
    keep = np.concatenate([[True], seg > 1e-9])
    xy = xy[keep]
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(xy, axis=0).T))])

    if s[-1] < 1e-9:
        return xy[:1], s[:1]

    n = max(int(math.ceil(s[-1] / step)), 1)
    t = np.linspace(0.0, s[-1], n + 1)

    return np.column_stack([np.interp(t, s, xy[:, 0]), np.interp(t, s, xy[:, 1])]), t


def spline_samples(points, step):
    """Sampel cubic spline melalui titik kontrol: xy, heading, kurvatur, ds."""

    chord = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(points, axis=0).T))])
    chord = np.maximum.accumulate(chord + np.arange(len(chord)) * 1e-9)

    spline = CubicSpline(chord, points, bc_type="natural")

    n = max(int(math.ceil(chord[-1] / step)), 2)
    t = np.linspace(0.0, chord[-1], n + 1)

    p = spline(t)
    d1 = spline(t, 1)
    d2 = spline(t, 2)

    speed = np.hypot(d1[:, 0], d1[:, 1])
    speed = np.maximum(speed, 1e-9)
    kappa = (d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]) / speed ** 3
    heading = np.arctan2(d1[:, 1], d1[:, 0])
    ds = np.concatenate([np.hypot(*np.diff(p, axis=0).T), [0.0]])

    return p, heading, kappa, ds, t, spline


# ============================================================
# SMOOTHER
# ============================================================

class PSOPathSmoother:

    def __init__(self, environment, vehicle_model, validation_checker,
                 speed, params=None):

        self.environment = environment
        self.vehicle_model = vehicle_model
        self.checker = validation_checker
        self.speed = float(speed)
        self.p = params or PSOParameters()

        L = config.SIM_VEHICLE_LENGTH
        W = config.SIM_VEHICLE_WIDTH

        # 3 lingkaran menutup persegi panjang L x W (konservatif).
        self.circle_offsets = np.array([-L / 3.0, 0.0, L / 3.0])
        self.circle_radius = math.hypot(L / 6.0, W / 2.0)

        self.kappa_max = config.SIM_MAX_YAW_RATE / self.speed

    # --------------------------------------------------------
    # API
    # --------------------------------------------------------

    def smooth(self, reference_xy, start_heading):
        """
        reference_xy  : (N, 2) jalur Hybrid A* (posisi node).
        start_heading : heading bodi di start (rad).
        """

        t0 = time.perf_counter()
        p = self.p

        reference_xy = np.asarray(reference_xy, dtype=float)
        ref, ref_s = resample_polyline(reference_xy, 0.5)

        if ref_s[-1] < 2.0 * p.control_spacing:
            return SmoothingResult(False, "jalur terlalu pendek untuk PSO")

        clearance = ClearanceMap(self.environment, ref)

        # Titik kontrol dan normal referensi (arah dihaluskan +-3 m agar
        # zig-zag Hybrid A* tidak membuat normal berbolak-balik).
        n_ctrl = max(int(round(ref_s[-1] / p.control_spacing)), 2)
        s_ctrl = np.linspace(0.0, ref_s[-1], n_ctrl + 1)
        base = np.column_stack([np.interp(s_ctrl, ref_s, ref[:, 0]),
                                np.interp(s_ctrl, ref_s, ref[:, 1])])

        ahead = np.column_stack([np.interp(s_ctrl + 3.0, ref_s, ref[:, 0]),
                                 np.interp(s_ctrl + 3.0, ref_s, ref[:, 1])])
        behind = np.column_stack([np.interp(s_ctrl - 3.0, ref_s, ref[:, 0]),
                                  np.interp(s_ctrl - 3.0, ref_s, ref[:, 1])])
        direction = np.arctan2(*(ahead - behind)[:, ::-1].T)
        normals = np.column_stack([-np.sin(direction), np.cos(direction)])

        # Titik kontrol kedua ditaruh searah heading start supaya kurva
        # berangkat sejajar bodi (tanpa belok mendadak di awal).
        base[1] = base[0] + p.control_spacing * np.array(
            [math.cos(start_heading), math.sin(start_heading)]
        )

        offsets = np.zeros(len(base))
        fixed = np.zeros(len(base), dtype=bool)
        fixed[[0, 1, -1]] = True

        def points_for(o):
            return base + normals * o[:, None]

        cost_reference = self._cost(points_for(offsets), offsets, clearance)

        rng = np.random.default_rng(p.seed)
        evaluations = 0
        history = []

        free_idx = np.flatnonzero(~fixed)

        for w0 in range(0, len(free_idx), p.window):

            idx = free_idx[w0:w0 + p.window]

            # Evaluasi hanya pada bagian kurva yang dipengaruhi jendela.
            lo = max(idx[0] - 2, 0)
            hi = min(idx[-1] + 3, len(base))

            def cost_window(sub):
                o = offsets.copy()
                o[idx] = sub
                return self._cost(points_for(o)[lo:hi], o[idx], clearance)

            best_sub, best_cost, n_eval, hist = self._pso(
                cost_window, offsets[idx], rng
            )

            offsets[idx] = best_sub
            evaluations += n_eval
            history = hist

        points = points_for(offsets)
        cost_optimized = self._cost(points, offsets, clearance)
        pso_time = time.perf_counter() - t0

        path_xy, _, _, _, _, _ = spline_samples(points, 0.1)

        trajectory = self._follow(path_xy, start_heading)

        if trajectory is None:
            return SmoothingResult(
                False, "pengikut jalur tidak mencapai ujung kurva",
                path_xy=path_xy, cost_reference=cost_reference,
                cost_optimized=cost_optimized, pso_time_s=pso_time,
                evaluations=evaluations, history=history,
            )

        return SmoothingResult(
            True, "ok", path_xy=path_xy, trajectory=trajectory,
            cost_reference=cost_reference, cost_optimized=cost_optimized,
            pso_time_s=pso_time, evaluations=evaluations, history=history,
        )

    # --------------------------------------------------------
    # PSO STANDAR
    # --------------------------------------------------------

    def _pso(self, cost, initial, rng):

        p = self.p
        dim = len(initial)
        low, high = -p.max_offset, p.max_offset
        v_max = p.velocity_fraction * (high - low)

        x = rng.uniform(low, high, size=(p.particles, dim))
        x[0] = initial                      # partikel 0 = solusi awal
        if p.particles > 1:
            x[1] = 0.0                      # partikel 1 = referensi Hybrid A*
        v = rng.uniform(-v_max, v_max, size=(p.particles, dim))

        f = np.array([cost(xi) for xi in x])
        pbest, pbest_f = x.copy(), f.copy()
        g = int(np.argmin(f))
        gbest, gbest_f = x[g].copy(), f[g]
        n_eval = p.particles
        history = [gbest_f]

        for it in range(p.iterations):

            w = p.inertia_start - (p.inertia_start - p.inertia_end) * it / max(
                p.iterations - 1, 1
            )

            r1 = rng.random((p.particles, dim))
            r2 = rng.random((p.particles, dim))

            v = w * v + p.c1 * r1 * (pbest - x) + p.c2 * r2 * (gbest - x)
            v = np.clip(v, -v_max, v_max)
            x = np.clip(x + v, low, high)

            f = np.array([cost(xi) for xi in x])
            n_eval += p.particles

            better = f < pbest_f
            pbest[better], pbest_f[better] = x[better], f[better]

            g = int(np.argmin(pbest_f))
            if pbest_f[g] < gbest_f:
                gbest, gbest_f = pbest[g].copy(), pbest_f[g]

            history.append(gbest_f)

        return gbest, gbest_f, n_eval, history

    # --------------------------------------------------------
    # FUNGSI BIAYA
    # --------------------------------------------------------

    def _cost(self, points, offsets, clearance):

        p = self.p
        xy, heading, kappa, ds, _, _ = spline_samples(points, p.sample_step)

        c = self._body_clearance(xy, heading, clearance)

        length = float(ds.sum())
        bend = float(np.sum(kappa ** 2 * ds))
        soft = float(np.sum(np.maximum(0.0, p.desired_clearance - c) ** 2 * ds))
        hard = float(np.sum(np.maximum(0.0, p.min_clearance - c) ** 2 * ds))
        over = float(np.sum(np.maximum(0.0, np.abs(kappa) - self.kappa_max) ** 2 * ds))

        return (length
                + p.w_curvature * bend
                + p.w_clearance * soft
                + p.w_hard * (hard + over)
                + p.w_offset * float(np.sum(np.asarray(offsets) ** 2)))

    def _body_clearance(self, xy, heading, clearance):

        cx = xy[:, 0][:, None] + np.cos(heading)[:, None] * self.circle_offsets[None, :]
        cy = xy[:, 1][:, None] + np.sin(heading)[:, None] * self.circle_offsets[None, :]

        d = clearance.lookup(cx, cy) - self.circle_radius

        return d.min(axis=1)

    # --------------------------------------------------------
    # PENGIKUT JALUR -> TRAJEKTORI
    # --------------------------------------------------------

    def _follow(self, path_xy, start_heading, lookahead=2.0):

        dt = 0.1
        v = self.speed
        omega_max = config.SIM_MAX_YAW_RATE
        # Batasi perubahan yaw rate per langkah agar laju steering roda
        # (dari model 4 roda) tetap jauh di bawah batasnya.
        domega_max = 0.05

        x, y = float(path_xy[0, 0]), float(path_xy[0, 1])
        theta = float(start_heading)
        omega = 0.0

        steering = (0.0, 0.0, 0.0, 0.0)
        points = [TrajectoryPoint(x=x, y=y, theta=theta, t=0.0, vx=0.0, vy=0.0,
                                  omega=0.0, steering_angles=steering,
                                  primitive_name=None, phase="initial")]

        s_path = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(path_xy, axis=0).T))])
        total = s_path[-1]
        index = 0
        t = 0.0
        max_steps = int(3.0 * total / (v * dt)) + 50

        for _ in range(max_steps):

            # Titik terdekat (maju saja) dan carrot lookahead.
            window = path_xy[index:index + 60]
            index += int(np.argmin(np.hypot(window[:, 0] - x, window[:, 1] - y)))

            end_distance = math.hypot(path_xy[-1, 0] - x, path_xy[-1, 1] - y)

            if end_distance < 0.1 or (
                index >= len(path_xy) - 2 and end_distance < 0.3
            ):
                break

            target_s = s_path[index] + lookahead
            k = min(int(np.searchsorted(s_path, target_s)), len(path_xy) - 1)
            alpha = math.atan2(path_xy[k, 1] - y, path_xy[k, 0] - x) - theta
            alpha = (alpha + math.pi) % (2.0 * math.pi) - math.pi

            omega_cmd = 2.0 * v * math.sin(alpha) / lookahead
            omega_cmd = max(-omega_max, min(omega_max, omega_cmd))
            omega += max(-domega_max, min(domega_max, omega_cmd - omega))

            # Integrasi twist konstan (eksak, sama dengan validator).
            if abs(omega) < 1e-12:
                x += v * math.cos(theta) * dt
                y += v * math.sin(theta) * dt
            else:
                x += v / omega * (math.sin(theta + omega * dt) - math.sin(theta))
                y -= v / omega * (math.cos(theta + omega * dt) - math.cos(theta))
            theta = (theta + omega * dt + math.pi) % (2.0 * math.pi) - math.pi
            t = round(t + dt, 10)

            evaluation = self.vehicle_model.evaluate_motion(
                u=v, v=0.0, r=omega,
                previous_angles=dict(zip(WHEELS, steering)),
                dt=None, check_steering_rate=False,
            )
            steering = tuple(
                float(evaluation["wheel_states"][w]["steering_angle"]) for w in WHEELS
            )

            points.append(TrajectoryPoint(
                x=x, y=y, theta=theta, t=t, vx=v, vy=0.0, omega=omega,
                steering_angles=steering, primitive_name="pso_spline",
                phase="motion",
            ))

        else:
            return None

        return Trajectory(
            points=tuple(points),
            motion_duration=t,
            steering_transition_duration=0.0,
            velocity_discontinuities=(
                {"time": 0.0, "previous_twist": (0.0, 0.0, 0.0),
                 "next_twist": (v, 0.0, points[1].omega if len(points) > 1 else 0.0),
                 "reason": "Start from standstill without acceleration profile."},
            ),
        )
