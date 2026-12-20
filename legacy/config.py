
import math

# ==========================================
# CONFIGURATION - AUTONOMOUS VEHICLE
# ==========================================


# ==========================================
# SIMULATION ENVIRONMENT
# ==========================================

MAP_WIDTH = 100
MAP_HEIGHT = 100

GRID_RESOLUTION = 0.1


# ==========================================
# INITIAL AND GOAL POSITIONS
# ==========================================

# x, y, theta (rad)
START = (10, 10, 0.0)
GOAL = (85, 85, 0.0)


# ==========================================
# VEHICLE GEOMETRY
# ==========================================

# None means actual hardware data is unavailable.

VEHICLE_LENGTH = None
VEHICLE_WIDTH = None

WHEELBASE = None
TRACK_WIDTH = None
WHEEL_RADIUS = None


# ==========================================
# VEHICLE CONSTRAINTS
# ==========================================

MAX_STEERING_ANGLE = None
MAX_STEERING_RATE = None

# Maximum wheel angular speed (rad/s).
MAX_WHEEL_SPEED = None

# Maximum yaw rate (rad/s).
MAX_YAW_RATE = None

# Maximum translational speed (m/s).
MAX_TRANSLATIONAL_SPEED = None


# ==========================================
# TEMPORARY SIMULATION PARAMETERS
# ==========================================

USE_TEMPORARY_VEHICLE_PARAMETERS = True

if USE_TEMPORARY_VEHICLE_PARAMETERS:

    # Target: golf cart 4WS/4WIS, base +-1.2 m x 2.3 m.
    # Body size is the user's figure; every other value is an
    # ESTIMATE for a typical golf cart and must be replaced with
    # measured hardware data.

    SIM_VEHICLE_LENGTH = 2.30           # m (user figure)
    SIM_VEHICLE_WIDTH = 1.20            # m (user figure)

    SIM_WHEELBASE = 1.65                # m (estimate)
    SIM_TRACK_WIDTH = 1.00              # m (estimate)
    SIM_WHEEL_RADIUS = 0.23             # m (estimate, ~18 in tyre)

    # 90 deg is required for crab motion; zero-turn needs about
    # atan(WHEELBASE / TRACK_WIDTH) = 59 deg. Confirm the actuator range.
    SIM_MAX_STEERING_ANGLE = math.radians(90.0)     # assumption
    SIM_MAX_STEERING_RATE = math.radians(60.0)      # estimate

    SIM_MAX_WHEEL_SPEED = 20.0          # rad/s (~4.6 m/s at the rim)
    SIM_MAX_YAW_RATE = math.radians(30.0)           # estimate

    SIM_MAX_TRANSLATIONAL_SPEED = 4.0   # m/s (same cruise as senior's system)

else:

    SIM_VEHICLE_LENGTH = None
    SIM_VEHICLE_WIDTH = None

    SIM_WHEELBASE = None
    SIM_TRACK_WIDTH = None
    SIM_WHEEL_RADIUS = None

    SIM_MAX_STEERING_ANGLE = None
    SIM_MAX_STEERING_RATE = None

    SIM_MAX_WHEEL_SPEED = None
    SIM_MAX_YAW_RATE = None

    SIM_MAX_TRANSLATIONAL_SPEED = None


# ==========================================
# SIMULATION TIMING
# ==========================================

SIMULATION_DT = 0.10


# ==========================================
# REPRODUCIBILITY
# ==========================================

RANDOM_SEED = 42


# ==========================================
# PARAMETER STATUS
# ==========================================

PARAMETER_STATUS = "PROVISIONAL_SIMULATION"
