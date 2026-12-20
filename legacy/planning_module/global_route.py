"""
Tingkat atas perencanaan global jarak jauh.

Hybrid A* langsung dari start ke goal ratusan meter kehabisan iterasi
(36 -> 26, +-700 m: gagal setelah 50.000 iterasi / 151 s). Graf checkpoint
kampus tidak punya edge, jadi tingkat atas memakai occupancy grid:

    1. Rute kasar = jalur terpendek pada grid (Dijkstra GridDistanceHeuristic,
       grid dierosi radius lingkaran dalam footprint).
    2. Subgoal tiap ~segment_length m sepanjang rute kasar, digeser ke
       TENGAH badan jalan (bukan menempel tepi) dengan heading = arah rute.
    3. Hybrid A* dijalankan per segmen; tiap segmen mulai tepat dari state
       akhir segmen sebelumnya sehingga rantai node tetap kontinu.
"""

import math

from planning.grid_heuristic import GridDistanceHeuristic


NEIGHBORS = (
    (1, 0), (-1, 0), (0, 1), (0, -1),
    (1, 1), (1, -1), (-1, 1), (-1, -1),
)


SNAP_RADIUS_M = 15.0


def coarse_grid_path(environment, inflation_radius, start_xy, goal_xy,
                     snap_radius=SNAP_RADIUS_M):
    """
    Jalur terpendek pada grid tererosi dari start ke goal (frame peta).
    Start/goal yang berada di luar area bebas (mis. koordinat checkpoint di
    halaman gedung) disambungkan ke sel bebas terdekat dalam snap_radius m.
    Return list (x, y) atau None bila tidak terjangkau.
    """

    heuristic = GridDistanceHeuristic(
        environment,
        inflation_radius=inflation_radius,
        extra_radius=0.0,
    )

    radius_cells = max(1, int(round(snap_radius / environment.resolution)))

    cell = heuristic._nearest_free_cell(
        *environment.world_to_grid(*start_xy), search_radius=radius_cells
    )
    goal_cell = heuristic._nearest_free_cell(
        *environment.world_to_grid(*goal_xy), search_radius=radius_cells
    )

    if cell is None or goal_cell is None:
        return None

    if not heuristic.compute(
        environment.grid_to_world(*cell), environment.grid_to_world(*goal_cell)
    ):
        return None

    field = heuristic.field

    if cell not in field:
        return None

    cells = [cell]
    guard = len(field) + 1

    # Turuni medan jarak (jarak ke goal) sampai sel goal.
    while cell != goal_cell and guard > 0:

        guard -= 1
        best, best_value = None, field[cell]

        for dc, dr in NEIGHBORS:
            nxt = (cell[0] + dc, cell[1] + dr)
            value = field.get(nxt)
            if value is not None and value < best_value:
                best, best_value = nxt, value

        if best is None:
            return None

        cell = best
        cells.append(cell)

    points = [environment.grid_to_world(c, r) for c, r in cells]
    points[0] = tuple(start_xy)
    points[-1] = tuple(goal_xy)

    return points


def arc_lengths(points):

    s = [0.0]
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        s.append(s[-1] + math.hypot(x1 - x0, y1 - y0))
    return s


def point_and_direction(points, s, target, window=5.0):
    """Titik pada polyline di jarak 'target' dan arah rata-rata +-window m."""

    def at(t):
        t = min(max(t, 0.0), s[-1])
        for i in range(len(points) - 1):
            if s[i + 1] >= t:
                seg = s[i + 1] - s[i]
                f = 0.0 if seg < 1e-9 else (t - s[i]) / seg
                return (points[i][0] + f * (points[i + 1][0] - points[i][0]),
                        points[i][1] + f * (points[i + 1][1] - points[i][1]))
        return points[-1]

    x, y = at(target)
    ax, ay = at(target - window)
    bx, by = at(target + window)

    return x, y, math.atan2(by - ay, bx - ax)


def center_on_road(checker, x, y, heading, max_offset=6.0, step=0.25):
    """
    Geser titik tegak lurus arah jalan ke tengah ruas bebas tempat footprint
    (dengan heading itu) tidak bertabrakan. Return (x, y) atau None.
    """

    nx, ny = -math.sin(heading), math.cos(heading)

    def free(offset):
        return not checker.is_pose_collision(
            x + nx * offset, y + ny * offset, heading
        )

    offsets = [i * step for i in range(-int(max_offset / step),
                                       int(max_offset / step) + 1)]

    # Ruas bebas yang memuat offset terdekat dengan 0.
    candidates = [o for o in offsets if free(o)]
    if not candidates:
        return None

    anchor = min(candidates, key=abs)
    low = high = anchor

    while low - step >= -max_offset and free(low - step):
        low -= step
    while high + step <= max_offset and free(high + step):
        high += step

    mid = (low + high) / 2.0

    return x + nx * mid, y + ny * mid


def feasible_goal(points, checker, heading, max_back=15.0, step=1.0):
    """
    Goal (ujung rute kasar) yang footprint-nya muat pada 'heading'.
    Bila titik goal asli bertabrakan (mis. koordinat checkpoint terlalu
    dekat tepi jalan), geser ke tengah jalan, lalu mundur sepanjang rute
    kasar sampai max_back m. Return (x, y, geser_m) atau None.
    """

    gx, gy = points[-1]

    if not checker.is_pose_collision(gx, gy, heading):
        return gx, gy, 0.0

    s = arc_lengths(points)
    back = 0.0

    while back <= max_back:

        x, y, _ = point_and_direction(points, s, s[-1] - back)
        placed = center_on_road(checker, x, y, heading)

        if placed is not None:
            return placed[0], placed[1], math.hypot(placed[0] - gx, placed[1] - gy)

        back += step

    return None


def select_subgoals(points, checker, segment_length):
    """
    Subgoal (x, y, arah_jalan) tiap ~segment_length m sepanjang rute kasar,
    tidak termasuk goal akhir. Subgoal yang tidak bisa ditengahkan dicoba
    digeser maju/mundur beberapa meter.
    """

    s = arc_lengths(points)
    total = s[-1]
    subgoals = []

    target = segment_length

    while target < total - 0.5 * segment_length:

        placed = None

        for shift in (0.0, 3.0, -3.0, 6.0, -6.0, 10.0, -10.0):

            x, y, heading = point_and_direction(points, s, target + shift)
            centered = center_on_road(checker, x, y, heading)

            if centered is not None:
                placed = (centered[0], centered[1], heading)
                break

        if placed is not None:
            subgoals.append(placed)

        target += segment_length

    return subgoals, total
