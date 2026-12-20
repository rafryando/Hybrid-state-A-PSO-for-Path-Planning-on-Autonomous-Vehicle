
from pathlib import Path

from environment.campus_data import CampusData
from planning.checkpoint_validator import CheckpointValidator


HERE = Path(__file__).resolve().parent

campus = CampusData.load(
    map_path=HERE / "campus_map.pgm",
    nodes_path=HERE / "campus_nodes.json"
)

validator = CheckpointValidator(
    campus_data=campus,
    vehicle_length=0.40,
    vehicle_width=0.30,
    safety_margin=0.05,
    test_orientation=0.0
)

results = validator.print_report()

print("\nDETAIL CHECKPOINT INVALID")
print("=" * 65)

for checkpoint_id, result in results.items():

    if not result.is_valid:

        print(
            f"ID {checkpoint_id}: "
            f"{result.description} | "
            f"Reason: {result.reason} | "
            f"Grid: ({result.col}, {result.row})"
        )

print("\nVALID CHECKPOINT IDs:")
print(
    sorted(
        checkpoint_id
        for checkpoint_id, result in results.items()
        if result.is_valid
    )
)
