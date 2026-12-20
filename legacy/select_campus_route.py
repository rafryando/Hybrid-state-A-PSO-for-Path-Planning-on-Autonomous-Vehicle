
from pathlib import Path

from environment.campus_data import CampusData
from planning.checkpoint_validator import CheckpointValidator
from planning.route_selection import build_campus_route


HERE = Path(__file__).resolve().parent

MAP_PATH = HERE / "campus_map.pgm"
NODES_PATH = HERE / "campus_nodes.json"

# Parameter kendaraan sementara.
# Ganti dengan hasil pengukuran prototipe jika sudah tersedia.
VEHICLE_LENGTH = 0.40
VEHICLE_WIDTH = 0.30
SAFETY_MARGIN = 0.05

# Heading belum tersedia di campus_nodes.json.
# Untuk tahap ini gunakan 0 rad sebagai nilai awal.
DEFAULT_HEADING = 0.0


def print_valid_checkpoints(campus, valid_checkpoints):

    print("\n" + "=" * 75)
    print("                 AVAILABLE CAMPUS CHECKPOINTS")
    print("=" * 75)

    print(
        f"{'ID':<8}"
        f"{'NAME':<35}"
        f"{'X (m)':<16}"
        f"{'Y (m)':<16}"
    )

    print("-" * 75)

    for checkpoint_id in sorted(valid_checkpoints):

        checkpoint = campus.get_checkpoint(checkpoint_id)

        print(
            f"{checkpoint.id:<8}"
            f"{checkpoint.description[:33]:<35}"
            f"{checkpoint.x:<16.3f}"
            f"{checkpoint.y:<16.3f}"
        )

    print("-" * 75)
    print(f"Total valid checkpoints: {len(valid_checkpoints)}")


def print_route(route, campus):

    start = campus.get_checkpoint(route.start_id)
    goal = campus.get_checkpoint(route.goal_id)

    print("\n" + "=" * 65)
    print("                 SELECTED CAMPUS ROUTE")
    print("=" * 65)

    print("\nSTART")
    print(f"  Checkpoint ID : {route.start_id}")
    print(f"  Name          : {start.description}")
    print(f"  X             : {route.start_state.x:.3f} m")
    print(f"  Y             : {route.start_state.y:.3f} m")
    print(f"  Heading       : {route.start_state.theta:.3f} rad")

    print("\nGOAL")
    print(f"  Checkpoint ID : {route.goal_id}")
    print(f"  Name          : {goal.description}")
    print(f"  X             : {route.goal_state.x:.3f} m")
    print(f"  Y             : {route.goal_state.y:.3f} m")
    print(f"  Heading       : {route.goal_state.theta:.3f} rad")

    print("\nROUTE INFORMATION")
    print(
        f"  Euclidean distance: "
        f"{route.euclidean_distance:.3f} m"
    )

    print("=" * 65)


def read_checkpoint_id(prompt, valid_checkpoints):

    while True:

        user_input = input(prompt).strip()

        if user_input.lower() in ("q", "quit", "exit"):
            print("\nRoute selection dibatalkan.")
            return None

        try:
            checkpoint_id = int(user_input)

        except ValueError:
            print("[ERROR] Masukkan ID berupa bilangan bulat.")
            print("        Ketik 'q' untuk keluar.")
            continue

        if checkpoint_id not in valid_checkpoints:
            print(
                f"[ERROR] Checkpoint ID {checkpoint_id} "
                "tidak tersedia atau tidak valid."
            )
            print("        Silakan pilih ID dari daftar.")
            continue

        return checkpoint_id


def main():

    print("=" * 65)
    print("          INTERACTIVE CAMPUS ROUTE SELECTION")
    print("=" * 65)

    print("\n[1] Loading campus map and checkpoints...")

    campus = CampusData.load(
        map_path=MAP_PATH,
        nodes_path=NODES_PATH
    )

    print("[PASS] Campus data loaded")

    print("\n[2] Validating checkpoint positions...")

    validator = CheckpointValidator(
        campus_data=campus,
        vehicle_length=VEHICLE_LENGTH,
        vehicle_width=VEHICLE_WIDTH,
        safety_margin=SAFETY_MARGIN,
        test_orientation=DEFAULT_HEADING
    )

    valid_checkpoints = validator.get_valid_checkpoints()

    print(
        f"[PASS] {len(valid_checkpoints)} valid checkpoints "
        f"from {len(campus.checkpoints)} total checkpoints"
    )

    if len(valid_checkpoints) < 2:
        print("[ERROR] Tidak cukup checkpoint valid untuk membuat rute.")
        return

    print_valid_checkpoints(
        campus,
        valid_checkpoints
    )

    print("\n[3] Select start and goal")
    print("    Ketik 'q' kapan saja untuk keluar.")

    while True:

        start_id = read_checkpoint_id(
            "\nEnter START checkpoint ID: ",
            valid_checkpoints
        )

        if start_id is None:
            return

        goal_id = read_checkpoint_id(
            "Enter GOAL checkpoint ID : ",
            valid_checkpoints
        )

        if goal_id is None:
            return

        if start_id == goal_id:
            print(
                "\n[ERROR] Start dan goal tidak boleh sama."
            )
            print("Silakan masukkan pasangan checkpoint kembali.")
            continue

        try:

            route = build_campus_route(
                campus=campus,
                validator=validator,
                start_id=start_id,
                goal_id=goal_id,
                start_heading=DEFAULT_HEADING,
                goal_heading=DEFAULT_HEADING
            )

        except (ValueError, KeyError) as error:

            print(f"\n[ERROR] {error}")
            continue

        print_route(route, campus)

        confirmation = input(
            "\nGunakan pasangan checkpoint ini? (y/n): "
        ).strip().lower()

        if confirmation == "y":

            print("\n[PASS] Campus route selected successfully.")

            print("\nRoute configuration:")
            print(f"start_id = {route.start_id}")
            print(f"goal_id  = {route.goal_id}")

            print("\nVehicleState:")
            print(f"start_state = {route.start_state}")
            print(f"goal_state  = {route.goal_state}")

            print(
                "\nKonfigurasi rute siap digunakan "
                "oleh modul Hybrid A*."
            )

            break

        elif confirmation == "n":

            print("\n[INFO] Silakan pilih pasangan lain.")

        else:

            print("\n[ERROR] Masukkan y atau n.")
            print("[INFO] Pasangan tidak dikonfirmasi.")


if __name__ == "__main__":
    main()
