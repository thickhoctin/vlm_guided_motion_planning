"""Route planning utilities for CARLA."""
import math


def route_length_m(reference):
    return sum(
        math.hypot(
            b[0] - a[0],
            b[1] - a[1],
        )
        for a, b in zip(reference, reference[1:])
    )

def cross_track_distance_m(reference, x_m, y_m):
    """Shortest 2D distance from a point to a route polyline."""
    if len(reference) < 2:
        raise ValueError("Route requires at least two points")

    if not math.isfinite(x_m) or not math.isfinite(y_m):
        raise ValueError("Invalid ego coordinates")

    best = math.inf

    for a, b in zip(reference, reference[1:]):
        ax, ay = a[0], a[1]
        bx, by = b[0], b[1]

        dx = bx - ax
        dy = by - ay

        length_squared = dx * dx + dy * dy

        if length_squared <= 1e-12:
            continue

        t = (
            (x_m - ax) * dx
            + (y_m - ay) * dy
        ) / length_squared

        t = max(0.0, min(1.0, t))

        closest_x = ax + t * dx
        closest_y = ay + t * dy

        distance = math.hypot(
            x_m - closest_x,
            y_m - closest_y,
        )

        best = min(best, distance)

    if not math.isfinite(best):
        raise ValueError("Invalid route geometry")

    return best

def build_reference(
        start,
        speed_mps,
        distance_m=50.0,
        allow_junctions=False
):
    """Build a lane following reference"""
    location = start.transform.location

    route = [
        (location.x, location.y, speed_mps)
    ]
    current = start
    # Each waypoint is 2m ahead
    for _ in range(math.ceil(distance_m / 2.0)):
        successors = current.next(2.0)

        if not successors:
            break
        if not allow_junctions:
            if len(successors) != 1:
                break
            next_wp = successors[0]
            if next_wp.is_junction:
                break
        else:
            # Keep existing experimental junction behavior.
            current_yaw = current.transform.rotation.yaw

            def heading_change(wp):
                next_yaw = wp.transform.rotation.yaw
                difference = (next_yaw - current_yaw + 180.0) % 360 - 180.0
                return abs(difference)
            next_wp = min(successors, key=heading_change)
            if heading_change(next_wp) > 65.0:
                break
        location = next_wp.transform.location

        segment_m = math.hypot(
            location.x - route[-1][0],
            location.y - route[-1][1],
        )
        if not 0.5 <= segment_m <= 5.0:
            break
        route.append(
            (location.x, location.y, speed_mps)
        )
        current = next_wp
    return route

def summarize_trace(trace):
    from agents.navigation.local_planner import RoadOption
    if trace is None:
        raise RuntimeError("Empty trace")
    options = [ option for _, option in trace]
    has_left = RoadOption.LEFT in options
    has_right = RoadOption.RIGHT in options
    junction_ids = set(wp.get_junction().id for wp, _ in trace if wp.is_junction)
    return {
        "waypoint_count": len(trace),
        "junction_ids": sorted(junction_ids),
        "has_left": has_left,
        "has_right": has_right,
    }

def trace_to_reference(trace, speed_mps):
    if not trace:
        raise ValueError("Empty route trace")
    if not math.isfinite(speed_mps) or speed_mps <= 0:
        raise ValueError("Invalid target speed")
    reference = []
    for wp,_ in trace:
        location = wp.transform.location
        point = (location.x, location.y, speed_mps)
        if reference:
            gap = math.hypot(
                point[0] - reference[-1][0],
                point[1] - reference[-1][1],
            )
            if gap < 0.1:
                continue
        reference.append(point)
    if len(reference) < 2:
        raise ValueError("Route requires at least two distinct points")
    return reference
def validate_urban_route(
    trace,
    reference,
    *,
    target_m=1000.0,
    tolerance_m=50.0,
    min_junctions=2,
    max_gap_m=5.0,
):
    if not math.isfinite(target_m) or target_m <= 0.0:
        raise ValueError("Invalid target")
    if not math.isfinite(tolerance_m) or tolerance_m < 0.0:
        raise ValueError("Invalid tolerance")
    if type(min_junctions) is not int or min_junctions <= 0:
        raise ValueError("Invalid min junction")
    if not math.isfinite(max_gap_m) or max_gap_m <= 0.0:
        raise ValueError("Invalid max gap")
    if not trace or len(reference) < 2:
        return False, "Empty or degenerate route"
    length_m = route_length_m(reference)
    if abs(length_m - target_m) > tolerance_m or not math.isfinite(length_m):
        return False, "route length outside tolerance"
    gaps = [
        math.hypot(
            b[0] - a[0],
            b[1] - a[1],
        ) for a, b in zip(reference, reference[1:])
    ]
    if not gaps or any(
        not math.isfinite(gap) or gap <= 0 or gap > max_gap_m
        for gap in gaps
    ):
        return False, "Invalid waypoint spacing"
    summary = summarize_trace(trace)
    if len(summary["junction_ids"]) < min_junctions:
        return False, f"required at least {min_junctions} junctions"
    if not summary["has_left"] or not summary["has_right"]:
        return False, "Route must have both left and right turns"
    return True, "Route valid"

def find_urban_route(
    map_obj,
    speed_mps,
    target_m=1000.0,
    seed=42,
):
    import random
    import networkx as nx
    from collections import Counter
    # Internal search configuration
    tolerance_m = 50.0
    min_junctions = 2
    max_gap_m = 5.0
    max_attempts = 1000

    if not math.isfinite(speed_mps) or speed_mps <= 0.0:
        raise ValueError("Invalid speed")
    if not math.isfinite(target_m) or target_m < 0.0:
        raise ValueError("Invalid target")
    from agents.navigation.global_route_planner import GlobalRoutePlanner
    from agents.navigation.local_planner import RoadOption
    planner = GlobalRoutePlanner(map_obj, 2.0)
    spawns = list(map_obj.get_spawn_points())
    if len(spawns) < 2:
        raise RuntimeError("Map got less than 2 spawn point")
    # Generate origin, destination pair
    candidate_pairs = []
    for i, origin in enumerate(spawns):
        for j, destination in  enumerate(spawns):
            if i == j:
                continue
            direct_m = origin.location.distance(destination.location)
            if direct_m > target_m + tolerance_m:
                continue
            candidate_pairs.append((i, j))
    rng = random.Random(seed)
    rng.shuffle(candidate_pairs)
    rejection_counts = Counter()
    attempts = 0

    # Search for the route
    for origin_idx, destination_idx in candidate_pairs:
        if attempts >= max_attempts:
            break
        origin = spawns[origin_idx]
        destination = spawns[destination_idx]
        attempts += 1 
        try:
            trace = planner.trace_route(
                origin.location,
                destination.location,
            )
            reference = trace_to_reference(trace, speed_mps)
        except (nx.NetworkXNoPath, nx.NodeNotFound, KeyError, IndexError, ValueError) as exc:
            rejection_counts[type(exc).__name__] += 1
            continue
        # Validate the route
        valid, reason = validate_urban_route(
            trace,
            reference,
            target_m=target_m,
            tolerance_m=tolerance_m,
            min_junctions=min_junctions,
            max_gap_m=max_gap_m,
        )
        if not valid:
            rejection_counts[reason] += 1
            continue
        # Route found
        summary = summarize_trace(trace)
        length_m = route_length_m(reference)
        return origin, reference, trace
    raise RuntimeError(
        f"No suitable urban route found after {attempts} attempts. "
        f"Target={target_m:.1f}m, tolerance={tolerance_m:.1f}m. "
        f"Rejection counts: {rejection_counts.most_common(5)}"
    )



def find_turn_demo_route(map_obj, speed_mps, direction):
    """Find a CARLA route containing exactly one junction turn."""
    import networkx as nx
    from agents.navigation.global_route_planner import GlobalRoutePlanner
    from agents.navigation.local_planner import RoadOption

    if direction not in {"LEFT", "RIGHT"}:
        raise ValueError("TURN_DEMO must be LEFT or RIGHT")

    wanted = (
        RoadOption.LEFT if direction == "LEFT"
        else RoadOption.RIGHT
    )
    opposite = (
        RoadOption.RIGHT if direction == "LEFT"
        else RoadOption.LEFT
    )

    planner = GlobalRoutePlanner(map_obj, 2.0)
    spawns = map_obj.get_spawn_points()

    for origin in spawns:
        for destination in spawns:
            direct_m = origin.location.distance(
                destination.location
            )

            if not 40.0 <= direct_m <= 130.0:
                continue

            try:
                trace = planner.trace_route(
                    origin.location,
                    destination.location,
                )
            except (nx.NetworkXNoPath, KeyError, IndexError):
                continue

            if len(trace) < 30:
                continue

            options = [option for _, option in trace]

            if wanted not in options or opposite in options:
                continue

            if any(
                option in (
                    RoadOption.CHANGELANELEFT,
                    RoadOption.CHANGELANERIGHT,
                )
                for option in options
            ):
                continue

            # Exactly one physical junction on the route.
            junction_ids = {
                wp.get_junction().id
                for wp, _ in trace
                if wp.is_junction
            }

            if len(junction_ids) != 1:
                continue

            turn_indices = [
                i for i, option in enumerate(options)
                if option == wanted
            ]

            # Leave room before and after the turn.
            if (
                min(turn_indices) < 10
                or max(turn_indices) >= len(trace) - 10
            ):
                continue

            reference = []

            for wp, _ in trace:
                loc = wp.transform.location
                point = (loc.x, loc.y, speed_mps)

                if reference:
                    gap = math.hypot(
                        point[0] - reference[-1][0],
                        point[1] - reference[-1][1],
                    )

                    if gap < 0.1:
                        continue

                reference.append(point)

            gaps = [
                math.hypot(
                    b[0] - a[0],
                    b[1] - a[1],
                )
                for a, b in zip(
                    reference, reference[1:]
                )
            ]

            if not gaps or max(gaps) > 5.0:
                continue

            length_m = route_length_m(reference)

            if not 65.0 <= length_m <= 150.0:
                continue

            print(
                f"[TURN ROUTE] direction={direction} "
                f"length={length_m:.1f}m "
                f"waypoints={len(reference)} "
                f"junction_id={next(iter(junction_ids))}"
            )

            return origin, reference, trace

    raise RuntimeError(
        f"No suitable {direction} turn route found. "
        "Try the opposite direction or relax the "
        "route-length filters."
    )

