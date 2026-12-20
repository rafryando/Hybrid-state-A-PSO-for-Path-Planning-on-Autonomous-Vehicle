"""
Benchmark batch Hybrid A* pada peta kampus.

Letakkan di folder yang sama dengan visualize_hybrid_astar_trajectory.py.
Hanya mengukur planner (tanpa TrajectoryBuilder/Validator) agar tidak
bergantung pada API yang belum diverifikasi.

Contoh:
    python benchmark_hybrid_astar.py --pairs 40 --max-distance 80 --seed 1
"""

import argparse
import csv
import math
import random
import statistics
import time

import visualize_hybrid_astar_trajectory as v

from planning.route_selection import build_campus_route
from planning.collision_checker import CollisionChecker
from planning.motion_primitives import MotionPrimitiveGenerator


def steering_group(primitive):
    """Forward dan reverse memakai konfigurasi steering yang sama.

    Primitive lain dikelompokkan per nama: diagonal 15 deg dan 30 deg
    memakai sudut roda berbeda sehingga pergantian di antara keduanya
    juga menuntut transisi steering.
    """

    if primitive.direction in ("forward", "reverse"):
        return "longitudinal"

    return primitive.name


def path_metrics(path):

    primitives = [
        node.primitive
        for node in path[1:]
        if node.primitive is not None
    ]

    changes = sum(
        1
        for i in range(1, len(primitives))
        if steering_group(primitives[i])
        != steering_group(primitives[i - 1])
    )

    length = sum(
        math.hypot(
            path[i].state.x - path[i - 1].state.x,
            path[i].state.y - path[i - 1].state.y,
        )
        for i in range(1, len(path))
    )

    # Estimasi waktu: durasi primitive + waktu transisi steering
    # setiap kali konfigurasi steering berganti (kendaraan berhenti).
    estimated_time = (
        sum(p.duration for p in primitives)
        + v.STEERING_TRANSITION_TIME * changes
    )

    return len(path), changes, length, estimated_time


def main():

    parser = argparse.ArgumentParser()
    parser.add_argument("--pairs", type=int, default=40)
    parser.add_argument("--max-distance", type=float, default=80.0)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument(
        "--out",
        default="benchmark_hybrid_astar_results.csv",
    )
    args = parser.parse_args()

    campus = v.create_environment()
    environment = campus.environment

    vehicle_model = v.create_vehicle_model()

    generator = MotionPrimitiveGenerator(
        speed=v.PRIMITIVE_SPEED,
        duration=v.PRIMITIVE_DURATION,
        rotation_rate=v.PRIMITIVE_ROTATION_RATE,
        diagonal_angles=v.PRIMITIVE_DIAGONAL_ANGLES,
    )

    sequence_validator = v.create_sequence_validator(vehicle_model)

    checker = CollisionChecker(
        environment=environment,
        vehicle_length=v.VEHICLE_LENGTH,
        vehicle_width=v.VEHICLE_WIDTH,
        safety_margin=v.SAFETY_MARGIN,
    )

    validator = v.create_checkpoint_validator(campus)

    valid_ids = sorted(validator.get_valid_checkpoints())

    candidates = []

    for a in valid_ids:

        ca = campus.get_checkpoint(a)

        for b in valid_ids:

            if a == b:
                continue

            cb = campus.get_checkpoint(b)

            distance = math.hypot(cb.x - ca.x, cb.y - ca.y)

            if distance <= args.max_distance:
                candidates.append((a, b, distance))

    random.seed(args.seed)

    if len(candidates) > args.pairs:
        candidates = random.sample(candidates, args.pairs)

    print(
        f"{len(candidates)} pasangan checkpoint "
        f"(jarak <= {args.max_distance} m) akan diuji."
    )

    rows = []

    for index, (a, b, distance) in enumerate(candidates, start=1):

        try:

            route = build_campus_route(
                campus=campus,
                validator=validator,
                start_id=a,
                goal_id=b,
                start_heading=v.DEFAULT_HEADING,
                goal_heading=v.DEFAULT_HEADING,
            )

        except (ValueError, KeyError):

            continue

        start, goal = v.create_start_and_goal(route)

        planner = v.create_planner(
            generator,
            checker,
            sequence_validator,
            environment,
        )

        t0 = time.perf_counter()

        path = planner.search(start, goal)

        elapsed = time.perf_counter() - t0

        stats = planner.get_statistics()

        row = {
            "start_id": a,
            "goal_id": b,
            "euclid_m": round(distance, 2),
            "found": path is not None,
            "iterations": stats["iterations"],
            "search_time_s": round(elapsed, 3),
            "collision_rejections": stats["collision_rejections"],
            "grid_detour_ratio": (
                round(planner.grid_start_distance / distance, 2)
                if math.isfinite(
                    getattr(planner, "grid_start_distance", math.inf)
                )
                else ""
            ),
            "closest_to_goal_m": round(
                getattr(planner, "closest_position_error", math.nan),
                3,
            ),
            "path_nodes": "",
            "steering_changes": "",
            "path_length_m": "",
            "length_ratio": "",
            "estimated_time_s": "",
            "final_error_m": "",
        }

        if path is not None:

            nodes, changes, length, est_time = path_metrics(path)

            row.update(
                path_nodes=nodes,
                steering_changes=changes,
                path_length_m=round(length, 2),
                length_ratio=round(length / distance, 3),
                estimated_time_s=round(est_time, 1),
                final_error_m=round(
                    path[-1].state.distance_to(goal),
                    3,
                ),
            )

        rows.append(row)

        print(
            f"[{index:3d}/{len(candidates)}] "
            f"{a:>4} -> {b:<4} "
            f"{'OK  ' if path else 'GAGAL'} "
            f"iter={row['iterations']:<6} "
            f"t={elapsed:6.2f}s"
        )

    if not rows:

        print("Tidak ada pasangan yang dapat diuji.")

        return

    with open(args.out, "w", newline="", encoding="utf-8") as handle:

        writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    solved = [r for r in rows if r["found"]]

    print("\n" + "=" * 60)
    print(f"Pasangan diuji : {len(rows)}")
    print(
        f"Berhasil       : {len(solved)} "
        f"({100.0 * len(solved) / len(rows):.1f}%)"
    )

    if solved:

        def med(key):
            return statistics.median(r[key] for r in solved)

        print(f"Median iterasi : {med('iterations'):.0f}")
        print(f"Median waktu   : {med('search_time_s'):.3f} s")
        print(f"Median rasio panjang/Euclid : {med('length_ratio'):.3f}")
        print(f"Median pergantian steering  : {med('steering_changes'):.1f}")
        print(f"Median estimasi waktu tempuh: {med('estimated_time_s'):.0f} s")
        print(f"Maks galat akhir ke goal    : "
              f"{max(r['final_error_m'] for r in solved):.3f} m")

    # Pasangan dengan jalur grid <= 1.6x Euclid mewakili tetangga jalan
    # (graf checkpoint tidak punya edge, sehingga adjacency tidak diketahui).
    near = [
        r for r in rows
        if r["grid_detour_ratio"] != ""
        and r["grid_detour_ratio"] <= 1.6
    ]

    if near:

        near_ok = [r for r in near if r["found"]]

        print(
            f"\nPasangan berdekatan di jalan (rasio jalur grid <= 1.6): "
            f"{len(near)}; berhasil {len(near_ok)} "
            f"({100.0 * len(near_ok) / len(near):.1f}%)"
        )

        if near_ok:

            print(
                f"  Median iterasi: "
                f"{statistics.median(r['iterations'] for r in near_ok):.0f}, "
                f"maks: {max(r['iterations'] for r in near_ok)}"
            )

    failed = [r for r in rows if not r["found"]]

    if failed:

        print("\nPasangan GAGAL (kirim daftar ini):")

        for r in failed:

            print(
                f"  {r['start_id']} -> {r['goal_id']} "
                f"(euclid {r['euclid_m']} m, "
                f"terdekat {r['closest_to_goal_m']} m, "
                f"rasio jalur grid {r['grid_detour_ratio']})"
            )

    print(f"\nHasil lengkap: {args.out}")


if __name__ == "__main__":
    main()
