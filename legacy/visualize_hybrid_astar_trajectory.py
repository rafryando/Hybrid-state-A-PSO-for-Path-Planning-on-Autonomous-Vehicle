import math
import time
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt

from matplotlib.colors import ListedColormap, BoundaryNorm
from matplotlib.collections import LineCollection
from matplotlib.patches import Polygon

import config

from environment.campus_data import CampusData
from planning.checkpoint_validator import CheckpointValidator
from planning.route_selection import build_campus_route

from vehicle.vehicle_model import VehicleModel

from planning.state import VehicleState
from planning.motion_primitives import MotionPrimitiveGenerator
from planning.state_discretization import StateDiscretizer
from planning.grid_heuristic import GridDistanceHeuristic
from planning.motion_primitive_validator import MotionPrimitiveValidator
from planning.motion_primitive_transition_validator import (
    MotionPrimitiveTransitionValidator,
)
from planning.motion_primitive_sequence_validator import (
    MotionPrimitiveSequenceValidator,
)
from planning.collision_checker import CollisionChecker
from planning.hybrid_astar import HybridAStar
from planning.trajectory_builder import TrajectoryBuilder
from planning.trajectory_validator import TrajectoryValidator


class DiagnosticHybridAStar(HybridAStar):
    """
    HybridAStar dengan:
    - bobot heuristik (weighted A*): f = g + w * h, w = 1.0 setara A* biasa;
    - pencatatan pendekatan terdekat ke goal (diagnostik).
    """

    def __init__(self, *args, heuristic_weight=1.0, **kwargs):

        if (
            not isinstance(heuristic_weight, (int, float))
            or not math.isfinite(heuristic_weight)
            or heuristic_weight < 1.0
        ):
            raise ValueError(
                "heuristic_weight harus >= 1.0 dan finit."
            )

        self.heuristic_weight = float(heuristic_weight)

        super().__init__(*args, **kwargs)

    def heuristic(self, state, goal):
        return self.heuristic_weight * super().heuristic(state, goal)

    def reset_statistics(self):
        super().reset_statistics()
        self.closest_state = None
        self.closest_position_error = math.inf
        self.closest_orientation_error = math.inf
        self.closest_ok_heading_position_error = math.inf

    def is_goal_reached(self, state, goal):
        position_error = state.distance_to(goal)
        orientation_error = state.orientation_difference(goal)

        if position_error < self.closest_position_error:
            self.closest_position_error = position_error
            self.closest_orientation_error = orientation_error
            self.closest_state = state

        if (
            orientation_error <= self.goal_orientation_tolerance
            and position_error < self.closest_ok_heading_position_error
        ):
            self.closest_ok_heading_position_error = position_error

        return super().is_goal_reached(state, goal)


class ObstacleAwareHybridAStar(DiagnosticHybridAStar):
    """
    Hybrid A* dengan heuristik sadar halangan:

        h = w * ( max(jarak_euclid, jarak_grid)
                  + R_rot * |selisih heading ke goal| )

    - jarak_grid : Dijkstra pada grid hunian (sekali per pencarian).
    - suku rotasi: biaya minimum untuk memutar kendaraan ke heading goal
                   (zero-turn dan translasi bersifat aditif, sehingga
                   suku ini batas bawah yang valid).

    Jika start tidak terjangkau pada grid hunian, pencarian berhenti
    segera (tanpa menghabiskan MAX_ITERATIONS).
    """

    def __init__(
        self,
        *args,
        grid_heuristic=None,
        steering_change_penalty=0.0,
        **kwargs,
    ):

        if (
            not isinstance(steering_change_penalty, (int, float))
            or not math.isfinite(steering_change_penalty)
            or steering_change_penalty < 0
        ):
            raise ValueError(
                "steering_change_penalty harus >= 0 dan finit."
            )

        self.steering_change_penalty = float(steering_change_penalty)
        self._steering_changed = False

        self.grid_heuristic = grid_heuristic
        self.grid_reachable = None
        self.grid_start_distance = math.inf
        self.grid_time = 0.0

        super().__init__(*args, **kwargs)

    def search(self, start, goal):

        if self.grid_heuristic is not None:

            t0 = time.perf_counter()

            self.grid_reachable = self.grid_heuristic.compute(
                (start.x, start.y),
                (goal.x, goal.y),
            )

            self.grid_time = time.perf_counter() - t0

            self.grid_start_distance = (
                self.grid_heuristic.start_distance
            )

            if not self.grid_reachable:

                self.reset_statistics()

                return None

        return super().search(start, goal)

    def validate_successor_steering(
        self,
        current_state,
        successor_state,
        primitive,
    ):

        validated_state, result = super().validate_successor_steering(
            current_state,
            successor_state,
            primitive,
        )

        # Tandai apakah primitive ini mengubah konfigurasi steering
        # (kendaraan harus berhenti dan menunggu transisi steering).
        self._steering_changed = False

        if (
            validated_state is not None
            and current_state.steering_angles is not None
            and validated_state.steering_angles is not None
        ):

            self._steering_changed = any(
                abs(a - b) > 1e-6
                for a, b in zip(
                    current_state.steering_angles,
                    validated_state.steering_angles,
                )
            )

        return validated_state, result

    def calculate_transition_cost(self, primitive):

        cost = super().calculate_transition_cost(primitive)

        if self._steering_changed:
            cost += self.steering_change_penalty

        return cost

    def heuristic(self, state, goal):

        if self.grid_heuristic is None:

            return super().heuristic(state, goal)

        base = self.grid_heuristic.distance(
            state.x,
            state.y,
            goal.x,
            goal.y,
        )

        heading_error = abs(
            (state.theta - goal.theta + math.pi)
            % (2.0 * math.pi)
            - math.pi
        )

        return self.heuristic_weight * (
            base
            + self.rotation_cost_radius * heading_error
        )


# ============================================================
# SIMULATION CONFIGURATION
# ============================================================

PROJECT_ROOT = Path(__file__).resolve().parent

# Leave as None to search common project locations automatically.
# Set an explicit Path here if your files are stored elsewhere.
CAMPUS_MAP_PATH = None
CAMPUS_NODES_PATH = None

CAMPUS_MAP_FILENAME = "campus_map.pgm"
CAMPUS_NODES_FILENAME = "campus_nodes.json"

CAMPUS_NEGATE = 0
CAMPUS_OCCUPIED_THRESHOLD = 0.65
CAMPUS_FREE_THRESHOLD = 0.196

# Use the same vehicle dimensions for checkpoint validation
# and collision checking.
VEHICLE_LENGTH = config.SIM_VEHICLE_LENGTH
VEHICLE_WIDTH = config.SIM_VEHICLE_WIDTH
SAFETY_MARGIN = 0.05

# Heading is not available in campus_nodes.json.
DEFAULT_HEADING = 0.0

STEERING_TRANSITION_TIME = 4.0

# Tangga toleransi goal: dicoba berurutan sampai ada path.
# (None, None) = toleransi asli (resolusi peta / 5 deg).
# Level > 0 melonggarkan syarat goal. Laporkan level yang berhasil
# di metodologi. Set False untuk hanya memakai toleransi asli.
ENABLE_GOAL_TOLERANCE_LADDER = False

GOAL_TOLERANCE_LADDER = [
    (None, None),
    (1.00, math.radians(15.0)),
    (2.00, math.radians(30.0)),
]

# ------------------------------------------------------------
# PARAMETER PENCARIAN (hasil analisis skala ruang pencarian)
# ------------------------------------------------------------
# Langkah primitive = PRIMITIVE_SPEED * PRIMITIVE_DURATION.
# Kecepatan tidak diubah (tetap 0.5 m/s) agar tidak melanggar
# batas kecepatan; durasi 2 s menghasilkan langkah 1.0 m.
# Rotasi per primitive zero-turn = rate * durasi = 15 deg/s * 2 s = 30 deg.
PRIMITIVE_SPEED = 0.5
PRIMITIVE_DURATION = 2.0
PRIMITIVE_ROTATION_RATE = math.radians(15.0)

# Primitive diagonal in-phase 4WS (semua roda dibelokkan searah):
# kendaraan bergeser menyamping tanpa mengubah heading. Per langkah
# 1.0 m pada 30 deg -> maju 0.87 m, geser 0.5 m. Kosongkan tuple
# untuk mematikan (kembali ke set primitive lama + crab_right).
PRIMITIVE_DIAGONAL_ANGLES = (math.radians(30.0),)

# Ukuran sel diskretisasi state (x, y) untuk closed set.
SEARCH_XY_RESOLUTION = 0.5
SEARCH_THETA_RESOLUTION = math.radians(15.0)
SEARCH_STEERING_RESOLUTION = math.radians(10.0)

# Toleransi goal (disamakan dengan ukuran sel diskretisasi).
GOAL_POSITION_TOLERANCE = 0.5
GOAL_ORIENTATION_TOLERANCE = math.radians(5.0)

# Weighted A*: f = g + w*h. Biaya path <= w kali optimal (batas teoretis).
HEURISTIC_WEIGHT = 1.2

# Penalti biaya (setara meter) setiap kali konfigurasi steering berganti.
# Acuan: STEERING_TRANSITION_TIME * PRIMITIVE_SPEED = 4 s * 0.5 m/s = 2 m.
STEERING_CHANGE_PENALTY = 1.0

# Faktor pengali biaya translasi per arah gerak (>= 1). Tanpa ini crab
# dan diagonal sama murahnya dengan maju, sehingga bila heading start
# tidak searah jalan planner memilih bergeser menyamping sepanjang rute
# alih-alih memutar bodi lalu maju. Nilai dipilih dari uji S1/S2
# margin 1 m (experiments/local_replan_timing.py):
#   crab     2.0 : roda 90 deg, gerak lateral murni, hanya untuk manuver.
#                  Cukup untuk mencegah crab sepanjang rute.
#   diagonal 1.1 : penalti kecil. Pada 1.3 iterasi replan lokal naik
#                  3-7x (heuristik jarak makin jauh di bawah biaya nyata)
#                  dan sebagian besar kasus melewati anggaran 0.5 s.
# forward/reverse/zero-turn tetap 1.0. Perlu dijustifikasi di skripsi.
MOTION_COST_FACTORS = {
    "crab_left": 2.0,
    "crab_right": 2.0,
    "diagonal_left": 1.1,
    "diagonal_right": 1.1,
}

# Heuristik sadar halangan (Dijkstra pada grid hunian).
USE_GRID_HEURISTIC = True
GRID_HEURISTIC_EXTRA_RADIUS = 15.0  # m, di luar jarak start-goal pada grid

_GRID_HEURISTIC_CACHE = {}
TRAJECTORY_SAMPLE_PERIOD = 0.1
MAX_ITERATIONS = 50000

SHOW_CHECKPOINT_LABELS = True

OUTPUT_FILE = (
    PROJECT_ROOT / "hybrid_astar_campus_trajectory_result.png"
)

# Initial steering configuration: FL, FR, RL, RR.
INITIAL_STEERING = (
    0.0,
    0.0,
    0.0,
    0.0,
)


# ============================================================
# CAMPUS FILE RESOLUTION AND ENVIRONMENT LOADING
# ============================================================

def resolve_campus_file(filename, explicit_path=None):
    """
    Resolve a campus data file without assuming one fixed data folder.
    """

    if explicit_path is not None:

        path = Path(explicit_path)

        if not path.is_absolute():
            path = PROJECT_ROOT / path

        if not path.exists():
            raise FileNotFoundError(
                f"File kampus tidak ditemukan: {path}"
            )

        return path.resolve()

    preferred_candidates = [
        PROJECT_ROOT / "environment" / filename,
        PROJECT_ROOT / "environment" / "maps" / filename,
        PROJECT_ROOT / "environment" / "data" / filename,
        PROJECT_ROOT / "maps" / filename,
        PROJECT_ROOT / "data" / filename,
        PROJECT_ROOT / filename,
    ]

    for candidate in preferred_candidates:

        if candidate.is_file():
            return candidate.resolve()

    excluded_directories = {
        ".git",
        ".venv",
        "venv",
        "__pycache__",
        "site-packages",
    }

    matches = []

    for candidate in PROJECT_ROOT.rglob(filename):

        if any(
            part in excluded_directories
            for part in candidate.parts
        ):
            continue

        if candidate.is_file():
            matches.append(candidate.resolve())

    # Remove duplicate paths while preserving order.
    matches = list(dict.fromkeys(matches))

    if len(matches) == 1:
        return matches[0]

    if len(matches) > 1:

        formatted = "\n".join(
            f"  - {item}"
            for item in matches
        )

        raise RuntimeError(
            f"Ditemukan lebih dari satu file '{filename}'. "
            "Tentukan path secara eksplisit pada bagian konfigurasi:\n"
            f"{formatted}"
        )

    raise FileNotFoundError(
        f"File '{filename}' tidak ditemukan di dalam project:\n"
        f"{PROJECT_ROOT}\n"
        "Atur CAMPUS_MAP_PATH dan CAMPUS_NODES_PATH "
        "pada bagian konfigurasi."
    )


def create_environment():

    map_path = resolve_campus_file(
        CAMPUS_MAP_FILENAME,
        CAMPUS_MAP_PATH,
    )

    nodes_path = resolve_campus_file(
        CAMPUS_NODES_FILENAME,
        CAMPUS_NODES_PATH,
    )

    campus_data = CampusData.load(
        map_path=map_path,
        nodes_path=nodes_path,
        negate=CAMPUS_NEGATE,
        occupied_thresh=CAMPUS_OCCUPIED_THRESHOLD,
        free_thresh=CAMPUS_FREE_THRESHOLD,
    )

    environment = campus_data.environment

    if environment.width <= 0 or environment.height <= 0:
        raise ValueError(
            "Dimensi occupancy grid kampus tidak valid."
        )

    print("\nCAMPUS MAP")

    print(f"  Map file      : {map_path}")
    print(f"  Nodes file    : {nodes_path}")

    print(
        f"  Grid size     : "
        f"{environment.width} x {environment.height} cells"
    )

    print(
        f"  Resolution    : "
        f"{environment.resolution:.4f} m/cell"
    )

    print(
        f"  Origin        : "
        f"({environment.origin_x:.3f}, "
        f"{environment.origin_y:.3f}) m"
    )

    print(
        f"  Checkpoints   : "
        f"{len(campus_data.checkpoints)}"
    )

    print(
        f"  Map dimension : "
        f"{environment.width * environment.resolution:.2f} m x "
        f"{environment.height * environment.resolution:.2f} m"
    )

    return campus_data


# ============================================================
# VEHICLE MODEL AND VALIDATION PIPELINE
# ============================================================

def create_vehicle_model():

    return VehicleModel(
        wheelbase=config.SIM_WHEELBASE,
        track_width=config.SIM_TRACK_WIDTH,
        wheel_radius=config.SIM_WHEEL_RADIUS,
        max_steering_angle=config.SIM_MAX_STEERING_ANGLE,
        max_steering_rate=config.SIM_MAX_STEERING_RATE,
        max_wheel_angular_speed=config.SIM_MAX_WHEEL_SPEED,
    )


def create_sequence_validator(vehicle_model):

    primitive_validator = MotionPrimitiveValidator(
        vehicle_model=vehicle_model,
        max_yaw_rate=config.SIM_MAX_YAW_RATE,
        max_translational_speed=(
            config.SIM_MAX_TRANSLATIONAL_SPEED
        ),
    )

    transition_validator = MotionPrimitiveTransitionValidator(
        max_steering_angle=config.SIM_MAX_STEERING_ANGLE,
        max_steering_rate=config.SIM_MAX_STEERING_RATE,
        require_vehicle_stopped=True,
    )

    return MotionPrimitiveSequenceValidator(
        primitive_validator=primitive_validator,
        transition_validator=transition_validator,
    )


def get_collision_check_step(environment):

    # Use half a map cell as the trajectory/primitive
    # collision sampling step.

    return max(
        environment.resolution / 2.0,
        0.01,
    )


# ============================================================
# INTERACTIVE CAMPUS CHECKPOINT SELECTION
# ============================================================

def create_checkpoint_validator(campus_data):

    """
    Create the same checkpoint validator used by route selection.
    """

    return CheckpointValidator(
        campus_data=campus_data,
        vehicle_length=VEHICLE_LENGTH,
        vehicle_width=VEHICLE_WIDTH,
        safety_margin=SAFETY_MARGIN,
        test_orientation=DEFAULT_HEADING,
    )


def print_valid_checkpoints(
    campus_data,
    valid_checkpoints
):

    print("\n" + "=" * 75)

    print(
        "                 AVAILABLE CAMPUS CHECKPOINTS"
    )

    print("=" * 75)

    print(
        f"{'ID':<8}"
        f"{'NAME':<35}"
        f"{'X (m)':<16}"
        f"{'Y (m)':<16}"
    )

    print("-" * 75)

    for checkpoint_id in sorted(valid_checkpoints):

        checkpoint = campus_data.get_checkpoint(
            checkpoint_id
        )

        print(
            f"{checkpoint.id:<8}"
            f"{checkpoint.description[:33]:<35}"
            f"{checkpoint.x:<16.3f}"
            f"{checkpoint.y:<16.3f}"
        )

    print("-" * 75)

    print(
        f"Total valid checkpoints: "
        f"{len(valid_checkpoints)}"
    )


def print_route(route, campus_data):

    start_checkpoint = campus_data.get_checkpoint(
        route.start_id
    )

    goal_checkpoint = campus_data.get_checkpoint(
        route.goal_id
    )

    print("\n" + "=" * 65)

    print(
        "                 SELECTED CAMPUS ROUTE"
    )

    print("=" * 65)

    print("\nSTART")

    print(f"  Checkpoint ID : {route.start_id}")
    print(f"  Name          : {start_checkpoint.description}")

    print(
        f"  X             : "
        f"{route.start_state.x:.3f} m"
    )

    print(
        f"  Y             : "
        f"{route.start_state.y:.3f} m"
    )

    print(
        f"  Heading       : "
        f"{route.start_state.theta:.3f} rad"
    )

    print("\nGOAL")

    print(f"  Checkpoint ID : {route.goal_id}")
    print(f"  Name          : {goal_checkpoint.description}")

    print(
        f"  X             : "
        f"{route.goal_state.x:.3f} m"
    )

    print(
        f"  Y             : "
        f"{route.goal_state.y:.3f} m"
    )

    print(
        f"  Heading       : "
        f"{route.goal_state.theta:.3f} rad"
    )

    print("\nROUTE INFORMATION")

    print(
        f"  Euclidean distance: "
        f"{route.euclidean_distance:.3f} m"
    )

    print("=" * 65)


def read_checkpoint_id(
    prompt,
    valid_checkpoints
):

    while True:

        user_input = input(prompt).strip()

        if user_input.lower() in (
            "q",
            "quit",
            "exit",
        ):

            print("\nRoute selection dibatalkan.")

            return None

        try:

            checkpoint_id = int(user_input)

        except ValueError:

            print(
                "[ERROR] Masukkan ID berupa bilangan bulat."
            )

            print(
                "        Ketik 'q' untuk keluar."
            )

            continue

        if checkpoint_id not in valid_checkpoints:

            print(
                f"[ERROR] Checkpoint ID {checkpoint_id} "
                "tidak tersedia atau tidak valid."
            )

            print(
                "        Silakan pilih ID dari daftar."
            )

            continue

        return checkpoint_id


def select_campus_route(
    campus_data,
    validator
):

    """
    Interactively select and validate a start-goal checkpoint pair.
    """

    valid_checkpoints = validator.get_valid_checkpoints()

    total_checkpoints = len(
        campus_data.checkpoints
    )

    print(
        f"[PASS] {len(valid_checkpoints)} valid checkpoints "
        f"from {total_checkpoints} total checkpoints"
    )

    if len(valid_checkpoints) < 2:

        print(
            "[ERROR] Tidak cukup checkpoint valid "
            "untuk membuat rute."
        )

        return None

    print_valid_checkpoints(
        campus_data,
        valid_checkpoints,
    )

    print("\nSelect start and goal checkpoint")

    print(
        "Ketik 'q' kapan saja untuk keluar."
    )

    while True:

        start_id = read_checkpoint_id(
            "\nEnter START checkpoint ID: ",
            valid_checkpoints,
        )

        if start_id is None:
            return None

        goal_id = read_checkpoint_id(
            "Enter GOAL checkpoint ID : ",
            valid_checkpoints,
        )

        if goal_id is None:
            return None

        if start_id == goal_id:

            print(
                "\n[ERROR] Start dan goal tidak boleh sama."
            )

            print(
                "Silakan masukkan pasangan checkpoint kembali."
            )

            continue

        try:

            route = build_campus_route(
                campus=campus_data,
                validator=validator,
                start_id=start_id,
                goal_id=goal_id,
                start_heading=DEFAULT_HEADING,
                goal_heading=DEFAULT_HEADING,
            )

        except (ValueError, KeyError) as error:

            print(f"\n[ERROR] {error}")

            print(
                "Silakan pilih pasangan checkpoint lain."
            )

            continue

        print_route(
            route,
            campus_data,
        )

        confirmation = input(
            "\nGunakan pasangan checkpoint ini? (y/n): "
        ).strip().lower()

        if confirmation == "y":

            print(
                "\n[PASS] Campus route selected successfully."
            )

            print(
                f"start_id = {route.start_id}"
            )

            print(
                f"goal_id  = {route.goal_id}"
            )

            print(
                "\nRoute configuration siap digunakan "
                "oleh Hybrid A*."
            )

            return route

        if confirmation == "n":

            print(
                "\n[INFO] Silakan pilih pasangan lain."
            )

            continue

        print(
            "\n[ERROR] Masukkan y atau n."
        )

        print(
            "[INFO] Pasangan tidak dikonfirmasi."
        )


def create_start_and_goal(route):

    """
    Transfer the selected route poses into planner-ready vehicle states.

    The route-selection module supplies pose and heading.
    The initial steering configuration is attached here because
    it is a simulation/vehicle state variable, not a checkpoint attribute.
    """

    route_start = route.start_state
    route_goal = route.goal_state

    start = VehicleState(
        x=route_start.x,
        y=route_start.y,
        theta=route_start.theta,
        steering_angles=INITIAL_STEERING,
    )

    goal = VehicleState(
        x=route_goal.x,
        y=route_goal.y,
        theta=route_goal.theta,
    )

    return start, goal


# ============================================================
# HYBRID A* PLANNER
# ============================================================

def create_planner(
    generator,
    checker,
    sequence_validator,
    environment,
    position_tolerance=None,
    orientation_tolerance=None,
    use_heuristic_cache=True,
):
    """
    use_heuristic_cache:
        True  -> heuristik grid dipakai ulang per peta (id environment).
        False -> heuristik dibangun ulang. WAJIB bila occupancy grid
                 diubah setelah planner pertama dibuat (mis. obstakel
                 dinamis dicap ke grid), karena cache berbasis id peta
                 tidak tahu isi grid berubah.
    """

    collision_check_step = get_collision_check_step(
        environment
    )

    if position_tolerance is None:
        position_tolerance = GOAL_POSITION_TOLERANCE

    if orientation_tolerance is None:
        orientation_tolerance = GOAL_ORIENTATION_TOLERANCE

    discretizer = StateDiscretizer(
        xy_resolution=SEARCH_XY_RESOLUTION,
        theta_resolution=SEARCH_THETA_RESOLUTION,
        steering_resolution=SEARCH_STEERING_RESOLUTION,
    )

    grid_heuristic = None

    if USE_GRID_HEURISTIC:

        # Erosi heuristik memakai radius lingkaran DALAM footprint
        # (setengah lebar + margin), bukan lingkaran luar (setengah
        # diagonal). Sel yang lebih dekat dari radius dalam pasti
        # bertabrakan untuk heading apa pun, jadi jarak pada grid ini
        # tetap batas bawah. Lingkaran luar menutup celah yang
        # sebenarnya bisa dilalui sejajar (mis. S2 kakak tingkat:
        # celah 2.8 m untuk mobil 1.2 m) sehingga heuristik mengira
        # tujuan ribuan meter jauhnya dan pencarian memutar blok.
        inflation_radius = min(
            checker.half_length,
            checker.half_width,
        )

        cache_key = (id(environment), round(inflation_radius, 6))

        grid_heuristic = (
            _GRID_HEURISTIC_CACHE.get(cache_key)
            if use_heuristic_cache
            else None
        )

        if grid_heuristic is None:

            grid_heuristic = GridDistanceHeuristic(
                environment,
                inflation_radius=inflation_radius,
                extra_radius=GRID_HEURISTIC_EXTRA_RADIUS,
            )

            if use_heuristic_cache:
                _GRID_HEURISTIC_CACHE[cache_key] = grid_heuristic

    return ObstacleAwareHybridAStar(
        grid_heuristic=grid_heuristic,
        steering_change_penalty=STEERING_CHANGE_PENALTY,
        heuristic_weight=HEURISTIC_WEIGHT,
        discretizer=discretizer,
        motion_generator=generator,
        collision_checker=checker,
        collision_check_step=collision_check_step,
        goal_position_tolerance=position_tolerance,
        goal_orientation_tolerance=orientation_tolerance,
        max_iterations=MAX_ITERATIONS,
        rotation_cost_radius=0.5,
        sequence_validator=sequence_validator,
        steering_transition_time=STEERING_TRANSITION_TIME,
        enable_steering_validation=True,
        motion_cost_factors=MOTION_COST_FACTORS,
    )


def print_search_diagnostics(planner):

    print("  Statistik :", planner.get_statistics())

    if getattr(planner, "grid_reachable", None) is False:

        print(
            "  Goal TIDAK terjangkau pada grid hunian "
            "(setelah erosi sebesar radius footprint). "
            "Periksa pasangan checkpoint atau posisi checkpoint "
            "terhadap tepi jalan."
        )

    elif getattr(planner, "grid_reachable", None):

        print(
            f"  Jarak lintasan grid start-goal: "
            f"{planner.grid_start_distance:.1f} m "
            f"(heuristik dihitung dalam {planner.grid_time:.2f} s)"
        )

    state = getattr(planner, "closest_state", None)

    if state is not None:

        print(
            f"  Pendekatan terdekat ke goal: "
            f"{planner.closest_position_error:.3f} m, "
            f"selisih heading "
            f"{math.degrees(planner.closest_orientation_error):.1f} deg, "
            f"di ({state.x:.3f}, {state.y:.3f}, "
            f"{math.degrees(state.theta):.1f} deg)"
        )

        print(
            f"  Terdekat dengan heading OK : "
            f"{planner.closest_ok_heading_position_error:.3f} m"
        )


def search_with_tolerance_ladder(
    start,
    goal,
    generator,
    checker,
    sequence_validator,
    environment,
):

    levels = (
        GOAL_TOLERANCE_LADDER
        if ENABLE_GOAL_TOLERANCE_LADDER
        else GOAL_TOLERANCE_LADDER[:1]
    )

    planner = None

    for index, (pos_tol, ori_tol) in enumerate(levels):

        planner = create_planner(
            generator,
            checker,
            sequence_validator,
            environment,
            position_tolerance=pos_tol,
            orientation_tolerance=ori_tol,
        )

        if index == 0:

            print(
                "  Parameter discretizer:",
                vars(planner.discretizer),
            )

        print(
            f"\n  [Level {index}] toleransi posisi "
            f"{planner.goal_position_tolerance:.3f} m, "
            f"toleransi orientasi "
            f"{math.degrees(planner.goal_orientation_tolerance):.1f} deg"
        )

        path = planner.search(start, goal)

        print_search_diagnostics(planner)

        if path is not None:

            if index > 0:

                print(
                    f"\n[WARNING] Path ditemukan hanya setelah "
                    f"toleransi goal dilonggarkan (level {index}). "
                    "Laporkan toleransi ini pada metodologi."
                )

            return planner, path

    return planner, None


# ============================================================
# BUILD AND VALIDATE TIME-PARAMETERIZED TRAJECTORY
# ============================================================

def build_trajectory(
    path,
    generator,
    sequence_validator
):

    builder = TrajectoryBuilder(
        motion_generator=generator,
        sequence_validator=sequence_validator,
        steering_transition_time=STEERING_TRANSITION_TIME,
        sample_period=TRAJECTORY_SAMPLE_PERIOD,
    )

    return builder.build(path)


def validate_trajectory(
    trajectory,
    vehicle_model,
    checker,
    environment
):

    validator = TrajectoryValidator(
        vehicle_model=vehicle_model,
        max_translational_speed=(
            config.SIM_MAX_TRANSLATIONAL_SPEED
        ),
        max_yaw_rate=config.SIM_MAX_YAW_RATE,
        collision_checker=checker,
        collision_check_step=(
            get_collision_check_step(environment)
        ),
    )

    return validator.validate(trajectory)


# ============================================================
# PLOT CAMPUS OCCUPANCY GRID AND CHECKPOINTS
# ============================================================

def plot_environment(
    ax,
    campus_data
):

    environment = campus_data.environment

    grid = environment.get_grid()

    # 0 = free
    # 1 = occupied
    # -1 = unknown

    display_grid = np.zeros(
        grid.shape,
        dtype=np.uint8,
    )

    display_grid[grid == 1] = 1
    display_grid[grid == -1] = 2

    cmap = ListedColormap([
        "white",
        "black",
        "lightgray",
    ])

    norm = BoundaryNorm(
        [-0.5, 0.5, 1.5, 2.5],
        cmap.N,
    )

    extent = (
        environment.origin_x,
        environment.origin_x
        + environment.width * environment.resolution,

        environment.origin_y,
        environment.origin_y
        + environment.height * environment.resolution,
    )

    ax.imshow(
        display_grid,
        origin="lower",
        extent=extent,
        cmap=cmap,
        norm=norm,
        interpolation="nearest",
        aspect="equal",
        zorder=0,
    )

    ax.set_xlim(
        extent[0],
        extent[1],
    )

    ax.set_ylim(
        extent[2],
        extent[3],
    )

    ax.set_xlabel("X position (m)")
    ax.set_ylabel("Y position (m)")

    ax.set_title(
        "Campus Occupancy Map and Hybrid A* Trajectory"
    )

    ax.grid(
        True,
        linestyle=":",
        linewidth=0.4,
        alpha=0.35,
    )


def plot_campus_checkpoints(
    ax,
    campus_data
):

    checkpoint_values = list(
        campus_data.checkpoints.values()
    )

    checkpoint_x = [
        item.x
        for item in checkpoint_values
    ]

    checkpoint_y = [
        item.y
        for item in checkpoint_values
    ]

    ax.scatter(
        checkpoint_x,
        checkpoint_y,
        marker="+",
        s=35,
        linewidths=1.0,
        color="tab:green",
        label="Campus checkpoints",
        zorder=2,
    )

    if SHOW_CHECKPOINT_LABELS:

        for checkpoint in checkpoint_values:

            ax.annotate(
                str(checkpoint.id),
                (checkpoint.x, checkpoint.y),
                xytext=(3, 3),
                textcoords="offset points",
                fontsize=6,
                color="darkgreen",
                alpha=0.85,
                zorder=2,
            )


# ============================================================
# PLOT HYBRID A* NODE PATH
# ============================================================

def plot_hybrid_astar_path(
    ax,
    path
):

    path_x = [
        node.state.x
        for node in path
    ]

    path_y = [
        node.state.y
        for node in path
    ]

    ax.plot(
        path_x,
        path_y,
        linestyle="--",
        color="gray",
        linewidth=1.5,
        marker="o",
        markersize=3,
        label="Hybrid A* nodes",
        zorder=3,
    )


# ============================================================
# PLOT TIME-COLOR-GRADIENT TRAJECTORY
# ============================================================

def plot_time_trajectory(
    ax,
    trajectory
):

    points = trajectory.points

    xy = np.asarray(
        [
            [point.x, point.y]
            for point in points
        ],
        dtype=float,
    )

    timestamps = np.asarray(
        [
            point.t
            for point in points
        ],
        dtype=float,
    )

    if len(xy) == 0:
        return

    if len(xy) == 1:

        ax.scatter(
            xy[:, 0],
            xy[:, 1],
            marker="o",
            label="Trajectory",
            zorder=4,
        )

        return

    segments = np.stack(
        [
            xy[:-1],
            xy[1:],
        ],
        axis=1,
    )

    time_min = float(timestamps[0])
    time_max = float(timestamps[-1])

    if time_max <= time_min:
        time_max = time_min + 1e-9

    line_collection = LineCollection(
        segments,
        cmap="viridis",
        linewidth=2.8,
        zorder=4,
    )

    line_collection.set_array(
        timestamps[:-1]
    )

    line_collection.set_clim(
        time_min,
        time_max,
    )

    ax.add_collection(
        line_collection
    )

    colorbar = ax.figure.colorbar(
        line_collection,
        ax=ax,
        pad=0.02,
    )

    colorbar.set_label(
        "Trajectory time (s)"
    )


# ============================================================
# VEHICLE FOOTPRINT VISUALIZATION
# ============================================================

def plot_vehicle_footprints(
    ax,
    trajectory,
    checker
):

    points = trajectory.points

    if not points:
        return

    selected = [
        (
            0,
            "Initial footprint",
            "tab:blue",
        ),
        (
            len(points) // 2,
            "Intermediate footprint",
            "tab:orange",
        ),
        (
            len(points) - 1,
            "Final footprint",
            "tab:red",
        ),
    ]

    plotted_indices = set()

    for point_index, label, color in selected:

        if point_index in plotted_indices:
            continue

        plotted_indices.add(point_index)

        point = points[point_index]

        corners = checker.get_vehicle_corners(
            point.x,
            point.y,
            point.theta,
        )

        ax.add_patch(
            Polygon(
                corners,
                closed=True,
                fill=False,
                edgecolor=color,
                linewidth=1.5,
                label=label,
                zorder=5,
            )
        )

        ax.plot(
            point.x,
            point.y,
            marker=".",
            color=color,
            markersize=7,
            zorder=6,
        )


# ============================================================
# START AND GOAL VISUALIZATION
# ============================================================

def plot_start_goal(
    ax,
    start,
    goal,
    start_checkpoint,
    goal_checkpoint
):

    ax.scatter(
        start.x,
        start.y,
        marker="o",
        s=105,
        color="tab:blue",
        edgecolors="black",
        label=f"Start (CP {start_checkpoint.id})",
        zorder=7,
    )

    ax.scatter(
        goal.x,
        goal.y,
        marker="*",
        s=180,
        color="tab:red",
        edgecolors="black",
        label=f"Goal (CP {goal_checkpoint.id})",
        zorder=7,
    )

    arrow_length = 0.5

    ax.arrow(
        start.x,
        start.y,
        arrow_length * math.cos(start.theta),
        arrow_length * math.sin(start.theta),
        head_width=0.12,
        length_includes_head=True,
        color="tab:blue",
        zorder=7,
    )

    ax.arrow(
        goal.x,
        goal.y,
        arrow_length * math.cos(goal.theta),
        arrow_length * math.sin(goal.theta),
        head_width=0.12,
        length_includes_head=True,
        color="tab:red",
        zorder=7,
    )

    ax.annotate(
        "START",
        (start.x, start.y),
        xytext=(0, -17),
        textcoords="offset points",
        fontsize=8,
        ha="center",
        color="tab:blue",
        fontweight="bold",
    )

    ax.annotate(
        "GOAL",
        (goal.x, goal.y),
        xytext=(0, 10),
        textcoords="offset points",
        fontsize=8,
        ha="center",
        color="tab:red",
        fontweight="bold",
    )


# ============================================================
# PLOT VELOCITY AND YAW-RATE PROFILE
# ============================================================

def plot_motion_profiles(
    ax,
    trajectory
):

    points = trajectory.points

    timestamps = np.asarray(
        [
            point.t
            for point in points
        ],
        dtype=float,
    )

    vx = np.asarray(
        [
            point.vx
            for point in points
        ],
        dtype=float,
    )

    vy = np.asarray(
        [
            point.vy
            for point in points
        ],
        dtype=float,
    )

    omega = np.asarray(
        [
            point.omega
            for point in points
        ],
        dtype=float,
    )

    speed = np.hypot(
        vx,
        vy,
    )

    ax.plot(
        timestamps,
        vx,
        label="Longitudinal velocity $v_x$",
        linewidth=1.6,
    )

    ax.plot(
        timestamps,
        vy,
        label="Lateral velocity $v_y$",
        linewidth=1.6,
    )

    ax.plot(
        timestamps,
        speed,
        linestyle="--",
        label="Translational speed",
        linewidth=1.6,
    )

    # Highlight steering transition intervals.

    for index in range(1, len(points)):

        if points[index].phase == "steering_transition":

            ax.axvspan(
                points[index - 1].t,
                points[index].t,
                color="orange",
                alpha=0.12,
            )

    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Body velocity (m/s)")

    ax.grid(
        True,
        linestyle=":",
        alpha=0.5,
    )

    # Secondary yaw-rate axis.

    yaw_axis = ax.twinx()

    yaw_axis.plot(
        timestamps,
        np.degrees(omega),
        color="tab:red",
        linewidth=1.5,
        label="Yaw rate",
    )

    yaw_axis.set_ylabel(
        "Yaw rate (deg/s)"
    )

    # Combine legends.

    lines_1, labels_1 = (
        ax.get_legend_handles_labels()
    )

    lines_2, labels_2 = (
        yaw_axis.get_legend_handles_labels()
    )

    ax.legend(
        lines_1 + lines_2,
        labels_1 + labels_2,
        loc="upper right",
        fontsize=8,
    )

    ax.set_title(
        "Trajectory Motion Profile"
    )


# ============================================================
# DISPLAY SEARCH AND TRAJECTORY INFORMATION
# ============================================================

def print_results(
    path,
    trajectory,
    planner,
    validation
):

    print("\n" + "=" * 72)

    print(
        "HYBRID A* CAMPUS TRAJECTORY RESULT"
    )

    print("=" * 72)

    print(
        "Path nodes:",
        len(path),
    )

    print(
        "Motion sequence:",
        [
            node.primitive.direction
            for node in path[1:]
        ],
    )

    print(
        "Search statistics:",
        planner.get_statistics(),
    )

    print("\nTRAJECTORY SUMMARY")

    for key, value in trajectory.get_summary().items():

        print(
            f"{key:35s}: {value}"
        )

    print("\nTRAJECTORY VALIDATION")

    print(
        "Valid:",
        validation["valid"],
    )

    print(
        "Fully validated:",
        validation["fully_validated"],
    )

    print(
        "Kinematically feasible:",
        validation["kinematically_feasible"],
    )

    print(
        "Collision evaluated:",
        validation["collision_evaluated"],
    )

    print(
        "Collision free:",
        validation["collision_free"],
    )

    print(
        "Dynamic feasibility:",
        validation["dynamic_feasibility_status"],
    )

    print(
        "Velocity discontinuities:",
        validation["has_velocity_discontinuities"],
    )

    if validation["violations"]:

        print("\nVALIDATION VIOLATIONS")

        for violation in validation["violations"]:

            print(
                "-",
                violation,
            )

    if validation["diagnostics"]:

        print("\nTRAJECTORY DIAGNOSTICS")

        for diagnostic in validation["diagnostics"]:

            print(
                "-",
                diagnostic,
            )

    print("=" * 72)


# ============================================================
# MAIN
# ============================================================

def main():

    print("=" * 72)

    print(
        "4WID-4WIS HYBRID A* CAMPUS ROUTE VISUALIZATION"
    )

    print("=" * 72)

    # --------------------------------------------------------
    # 1. Load campus occupancy map and checkpoint data.
    # --------------------------------------------------------

    print("\n[1] Loading campus map and checkpoints...")

    campus_data = create_environment()

    environment = campus_data.environment

    print(
        "[PASS] Campus data loaded successfully."
    )

    # --------------------------------------------------------
    # 2. Create vehicle model and motion generator.
    # --------------------------------------------------------

    print("\n[2] Creating vehicle model...")

    vehicle_model = create_vehicle_model()

    generator = MotionPrimitiveGenerator(
        speed=PRIMITIVE_SPEED,
        duration=PRIMITIVE_DURATION,
        rotation_rate=PRIMITIVE_ROTATION_RATE,
        diagonal_angles=PRIMITIVE_DIAGONAL_ANGLES,
    )

    sequence_validator = create_sequence_validator(
        vehicle_model
    )

    print(
        "[PASS] Vehicle model and motion generator created."
    )

    # --------------------------------------------------------
    # 3. Create collision checker.
    # --------------------------------------------------------

    print("\n[3] Creating collision checker...")

    checker = CollisionChecker(
        environment=environment,
        vehicle_length=VEHICLE_LENGTH,
        vehicle_width=VEHICLE_WIDTH,
        safety_margin=SAFETY_MARGIN,
    )

    print(
        "[PASS] Collision checker created."
    )

    # --------------------------------------------------------
    # 4. Validate checkpoints and select campus route.
    # --------------------------------------------------------

    print("\n[4] Validating campus checkpoints...")

    checkpoint_validator = create_checkpoint_validator(
        campus_data
    )

    route = select_campus_route(
        campus_data,
        checkpoint_validator,
    )

    if route is None:

        print(
            "\n[INFO] Visualisasi dibatalkan "
            "karena rute belum dipilih."
        )

        return

    # --------------------------------------------------------
    # 5. Prepare start and goal states.
    # --------------------------------------------------------

    start, goal = create_start_and_goal(
        route
    )

    start_checkpoint = campus_data.get_checkpoint(
        route.start_id
    )

    goal_checkpoint = campus_data.get_checkpoint(
        route.goal_id
    )

    # --------------------------------------------------------
    # 6. Create Hybrid A* planner.
    # --------------------------------------------------------

    print("\n[5] Creating Hybrid A* planner...")

    planner = create_planner(
        generator,
        checker,
        sequence_validator,
        environment,
    )

    print(
        "[PASS] Hybrid A* planner created."
    )

    # --------------------------------------------------------
    # 7. Execute Hybrid A* search.
    # --------------------------------------------------------

    print("\n[6] Running Hybrid A* search on campus map...")

    print(
        f"Start pose: "
        f"({start.x:.3f}, {start.y:.3f}, "
        f"{math.degrees(start.theta):.2f} deg)"
    )

    print(
        f"Goal pose : "
        f"({goal.x:.3f}, {goal.y:.3f}, "
        f"{math.degrees(goal.theta):.2f} deg)"
    )

    planner, path = search_with_tolerance_ladder(
        start,
        goal,
        generator,
        checker,
        sequence_validator,
        environment,
    )

    if path is None:

        print(
            "\nERROR: Hybrid A* could not find "
            "a path on the campus map."
        )

        print(
            "Search statistics:",
            planner.get_statistics(),
        )

        print(
            "Periksa pasangan checkpoint, "
            "occupancy threshold, orientasi awal/akhir, "
            "dan parameter motion primitive."
        )

        return

    print(
        f"[PASS] Path successfully found: "
        f"{len(path)} nodes."
    )

    # --------------------------------------------------------
    # 8. Build time-parameterized trajectory.
    # --------------------------------------------------------

    print(
        "\n[7] Building time-parameterized trajectory..."
    )

    trajectory = build_trajectory(
        path,
        generator,
        sequence_validator,
    )

    print(
        f"Trajectory samples: "
        f"{trajectory.sample_count}"
    )

    # --------------------------------------------------------
    # 9. Validate trajectory.
    # --------------------------------------------------------

    print(
        "\n[8] Validating trajectory..."
    )

    validation = validate_trajectory(
        trajectory,
        vehicle_model,
        checker,
        environment,
    )

    print_results(
        path,
        trajectory,
        planner,
        validation,
    )

    # --------------------------------------------------------
    # 10. Create visualization figure.
    # --------------------------------------------------------

    print(
        "\n[9] Creating trajectory visualization..."
    )

    fig = plt.figure(
        figsize=(14, 10),
        constrained_layout=True,
    )

    grid_spec = fig.add_gridspec(
        2,
        1,
        height_ratios=[3.2, 1.3],
    )

    ax_map = fig.add_subplot(
        grid_spec[0]
    )

    ax_profile = fig.add_subplot(
        grid_spec[1]
    )

    # --------------------------------------------------------
    # 11. Plot campus occupancy map.
    # --------------------------------------------------------

    plot_environment(
        ax_map,
        campus_data,
    )

    # --------------------------------------------------------
    # 12. Plot campus checkpoints.
    # --------------------------------------------------------

    plot_campus_checkpoints(
        ax_map,
        campus_data,
    )

    # --------------------------------------------------------
    # 13. Plot Hybrid A* path.
    # --------------------------------------------------------

    plot_hybrid_astar_path(
        ax_map,
        path,
    )

    # --------------------------------------------------------
    # 14. Plot time-parameterized trajectory.
    # --------------------------------------------------------

    plot_time_trajectory(
        ax_map,
        trajectory,
    )

    # --------------------------------------------------------
    # 15. Plot vehicle footprints.
    # --------------------------------------------------------

    plot_vehicle_footprints(
        ax_map,
        trajectory,
        checker,
    )

    # --------------------------------------------------------
    # 16. Plot selected start and goal.
    # --------------------------------------------------------

    plot_start_goal(
        ax_map,
        start,
        goal,
        start_checkpoint,
        goal_checkpoint,
    )

    ax_map.legend(
        loc="upper left",
        fontsize=7,
        framealpha=0.9,
    )

    # --------------------------------------------------------
    # 17. Plot motion profiles.
    # --------------------------------------------------------

    plot_motion_profiles(
        ax_profile,
        trajectory,
    )

    # --------------------------------------------------------
    # 18. Figure title.
    # --------------------------------------------------------

    fig.suptitle(
        "4WID-4WIS Hybrid A* Trajectory Planning on Campus Map",
        fontsize=14,
        fontweight="bold",
    )

    # --------------------------------------------------------
    # 19. Save visualization.
    # --------------------------------------------------------

    fig.savefig(
        OUTPUT_FILE,
        dpi=200,
        bbox_inches="tight",
    )

    print(
        f"\nVisualization saved to: {OUTPUT_FILE}"
    )

    # --------------------------------------------------------
    # 20. Display visualization.
    # --------------------------------------------------------

    plt.show()


if __name__ == "__main__":
    main()