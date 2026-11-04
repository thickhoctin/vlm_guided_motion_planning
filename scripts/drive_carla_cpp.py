
import ctypes as ct
import math
import os
from pathlib import Path
import subprocess
import time
import json
import sys
import carla
from queue import Queue, Empty


ROOT = Path(__file__).resolve().parents[1]
LIBRARY = ROOT / "build" / "libvlm_carla_bridge.so"

DT = 0.05
SIMULATION_STEPS = int(
    os.environ.get("SIMULATION_STEPS", "500")
)
EXTENDED_ROUTE_M = float(
    os.environ.get("EXTENDED_ROUTE_M", "0")
)
STOP_BUFFER_M = 5.0
APPROACH_DECEL_MPS2 = 0.7
# STOPPED_SPEED_MPS = 0.15
STOP_STABLE_SPEED_MPS = 0.05
STOP_STABLE_TICKS = 20
MAX_STOP_ZONE_TICKS = 120

PLAYBACK_SPEED = 1.0
STOP_DISPLAY_SECONDS = 8.0
STOP_RESPONE_TIME_S = 0.6
STOP_ERROR_TOLERANCE_M = 0.5
# PLANNER_MODE = 2 # 0: baseline 1:shadow 2:planner steering
# Choose planner mode from cli
PLANNER_MODE = int(os.environ.get("PLANNER_MODE", "0"))
ACKERMANN_ACCEL_POLICY = os.environ.get("ACKERMANN_ACCEL_POLICY", "baseline")
OBSTACLE_SHADOW = (
    os.environ.get("OBSTACLE_SHADOW", "0") == "1"
)
TERMINAL_BRAKE_MODE = os.environ.get(
    "TERMINAL_BRAKE_MODE", "ackermann"
)

TERMINAL_BRAKE_FRACTION = float(
    os.environ.get("TERMINAL_BRAKE_FRACTION", "0.15")
)

MAX_TERMINAL_BRAKE_TICKS = 80

FIXED_STOP_ACCEL_LIMIT_MPS2 = 2.0

STEERING_RATE_RADPS = 0.4
LONGITUDINAL_FSM_SHADOW = (
    os.environ.get("LONGITUDINAL_FSM_SHADOW", "0") == "1"
)
LOG_VERBOSE = (
    os.environ.get("CARLA_LOG_LEVEL", "compact")
    == "verbose"
)
VLM_DECISION_PATH = os.environ.get("VLM_DECISION_PATH")
# Capture a fresh imag, run Qwen, then drive
VLM_ONESHOT = os.environ.get("VLM_ONESHOT", "0") == "1"
CARLA_SCENE = os.environ.get("CARLA_SCENE", "clear").lower()
DEMO_OBSTACLE_INDEX = 6 # 12m ahead
DEMO_STOP_ENDPOINT_INDEX = 5 # 10m ahead
MAX_CTE_M = float(os.environ.get("MAX_CTE_M", 1.5))
TURN_DEMO = os.environ.get("TURN_DEMO", "").upper()

# Keep the existing C++ backend as the default.
CONTROLLER_BACKEND = os.environ.get("CONTROLLER_BACKEND", "cpp").lower()
if CONTROLLER_BACKEND not in {"cpp", "carla_pid"}:
    raise ValueError("CONTROLLER_BACKEND must be cpp or carla_pid")

TARGET_SPEED_MPS = float(
    os.environ.get("TARGET_SPEED_MPS", "2.5")
)
USE_REAR_AXLE = os.environ.get(
    "USE_REAR_AXLE", "0"
) == "1"
CARLA_FAST_STEER = (
    os.environ.get("CARLA_FAST_STEER", "0") == "1"
)


class Observation(ct.Structure):
    _fields_ = [
        ("x_m", ct.c_double),
        ("y_m", ct.c_double),
        ("yaw_deg", ct.c_double),
        ("velocity_x_mps", ct.c_double),
        ("velocity_y_mps", ct.c_double),
        ("steering_rad_right", ct.c_double),
    ]


class Waypoint(ct.Structure):
    _fields_ = [
        ("x_m", ct.c_double),
        ("y_m", ct.c_double),
        ("speed_mps", ct.c_double),
    ]

class Obstacle(ct.Structure):
    _fields_ = [
        ("x_m", ct.c_double),
        ("y_m", ct.c_double),
        ("radius_m", ct.c_double),
    ]

class Config(ct.Structure):
    _fields_ = [
        ("rear_axle_offset_m", ct.c_double),
        ("wheelbase_m", ct.c_double),
        ("max_abs_steering_rad", ct.c_double),
        ("max_acceleration_mps2", ct.c_double),
        ("max_braking_mps2", ct.c_double),
        ("max_speed_mps", ct.c_double),
        ("steering_rate_radps", ct.c_double),
        ("lookahead_distance_m", ct.c_double),
        ("speed_gain", ct.c_double),
        ("dt_s", ct.c_double),
        ("stop_buffer_m", ct.c_double),
        ("approach_deceleration_mps2", ct.c_double),
        ("planner_shadow_enabled", ct.c_int),
        ("stop_respone_time_s", ct.c_double)
    ]


class Command(ct.Structure):
    _fields_ = [
        ("steer_rad_right", ct.c_double),
        ("steer_speed_radps", ct.c_double),
        ("speed_mps", ct.c_double),
        ("acceleration_mps2", ct.c_double),
        ("cross_track_error_m", ct.c_double),
        ("remaining_distance_m", ct.c_double),
        ("planner_shadow_status", ct.c_int),
        ("planner_selected_index", ct.c_int),
        ("planner_steer_rad_right", ct.c_double),
        ("planner_acceleration_mps2", ct.c_double),
        ("planner_control_applied", ct.c_int),
        ("planner_longitudinal_status", ct.c_int),
    ]

class StopRisk(ct.Structure):
    _fields_ = [
        ("status", ct.c_int),
        ("has_clearance", ct.c_int),
        ("clearance_m", ct.c_double),
        ("immediate_stop_distance_m", ct.c_double),
        ("required_stop_distance_m", ct.c_double),
    ]

class LongitudinalState(ct.Structure):
    _fields_ = [
        ("phase", ct.c_int),
        ("max_allowed_speed_mps", ct.c_double),
    ]


class LongitudinalInput(ct.Structure):
    _fields_ = [
        ("actual_speed_mps", ct.c_double),
        ("raw_target_speed_mps", ct.c_double),
        ("remaining_distance_m", ct.c_double),
        ("has_moved", ct.c_int),
        ("emergency_requested", ct.c_int),
    ]


class LongitudinalConfig(ct.Structure):
    _fields_ = [
        ("cruise_speed_mps", ct.c_double),
        ("approach_entry_margin_mps", ct.c_double),
        ("stop_buffer_m", ct.c_double),
        ("stop_tolerance_m", ct.c_double),
        ("capture_speed_mps", ct.c_double),
        ("capture_target_speed_mps", ct.c_double),
    ]

def should_capture_stop(
    vehicle_moved: bool,
    speed_mps: float,
    remaining_m: float,
    target_speed_mps: float
) -> bool:
    return (
        vehicle_moved
        and math.isfinite(speed_mps)
        and math.isfinite(remaining_m)
        and math.isfinite(target_speed_mps)
        and speed_mps < STOP_STABLE_SPEED_MPS
        and abs(remaining_m - STOP_BUFFER_M)
            <= STOP_ERROR_TOLERANCE_M
        and 0.0 <= target_speed_mps <= 0.5
    )

def load_vlm_maneuver(path: str) -> str:
    """Load a recorded VLM decision; fail closed."""

    try:
        record = json.loads(
            Path(path).read_text(encoding="utf-8")
        )
        decision = record["decision"]

        if decision["valid"] is not True:
            return "STOP"

        maneuver = decision["maneuver"]

        if maneuver not in {"KEEP_LANE", "STOP"}:
            return "STOP"

        return maneuver

    except (OSError, ValueError, KeyError, TypeError):
        return "STOP"

# Stable stop counter
def next_stop_streak(
    streak: int,
    speed_mps: float,
    target_speed_mps: float,
    remaining_m: float,
    vehicle_moved: bool
) -> int:
    # Never identify the initial stationary vehicle
    # as a successful stop.
    in_stop_zone = (
        vehicle_moved
        and target_speed_mps <= STOP_STABLE_SPEED_MPS
        and remaining_m <= STOP_BUFFER_M + 1.0
    )

    # Require consecutive slow observations.
    if in_stop_zone and speed_mps < STOP_STABLE_SPEED_MPS:
        return streak + 1

    return 0

def route_length_m(reference):
    return sum(
        math.hypot(
            b[0] - a[0],
            b[1] - a[1],
        )
        for a, b in zip(reference, reference[1:])
    )

def build_reference(start, speed_mps, distance_m=50.0, allow_junctions=False):
    """Build a Carla lane-following reference"""
    location = start.transform.location
    route = [
        (location.x, location.y, speed_mps)
    ]
    current = start

    for _ in range(math.ceil(distance_m/ 2.0)):
        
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
            # Experimental junction policy:
            # choose the road continuation with the
            # smallest heading change.
            current_yaw = current.transform.rotation.yaw
            def heading_change(wp):
                next_yaw = wp.transform.rotation.yaw
                difference = (
                    (next_yaw - current_yaw + 180.0) % 360
                ) - 180.0
                return abs(difference)
            next_wp = min(successors, key=heading_change,)
            # Reject a sharp reversal or unexpected turn.
            if heading_change(next_wp) > 65.0:
                break

        location = next_wp.transform.location
        segment_m = math.hypot(
            location.x - route[-1][0],
            location.y - route[-1][1],
        )
        if not 0.5 <= segment_m <= 5.0:
            break
        route.append((location.x, location.y, speed_mps))
        current = next_wp

    return route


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


def connect_or_launch_carla():
    host = os.environ.get("CARLA_HOST", "127.0.0.1")
    def try_connect():
        try:
            client = carla.Client(host, 2000)
            client.set_timeout(2.0)

            client.get_server_version()

            client.set_timeout(30.0)
            return client
        except(RuntimeError, OSError):
            return None
    client = try_connect()
    if client is not None:
        print("Carla: Server found")
        return client
    exe_path = os.environ.get("CARLA_EXE")
    if not exe_path:
        raise RuntimeError("CARLA_EXE is not configured.")
    
    executable = Path(exe_path).expanduser()

    if not executable.is_file():
        raise FileNotFoundError(executable)

    lauch_args = [
        str(executable),
        "-quality-level=Low",
        "-windowed",
        "-ResX=800"
        "-ResY=450",
        "-nosound"
    ]

    subprocess.Popen(
        lauch_args,
        cwd=str(executable.parent),
        stdin=subprocess.DEVNULL,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL
    )
    print("[CARLA] Windows simulator launched.")
    print("[CARLA] Checking server readiness...")

    # Wait for the simulator to start
    deadline = time.monotonic() + 120.0

    while time.monotonic() < deadline:
        time.sleep(2.0)
        client = try_connect()
        if client is not None:
            print("[CARLA] Server connected.")
            return client
    raise TimeoutError(
        "CARLA did not become ready. "
        "Check the Windows simulator window and "
        "confirm RPC port 2000 is reachable."
    )

def should_start_terminal_brake(
    vehicle_moved: bool,
    target_speed_mps: float,
    remaining_m: float,
) -> bool:
    # TODO 1:
    # Reject nonfinite or negative target speeds.
    if not math.isfinite(target_speed_mps) or target_speed_mps < 0.0:
        return False
    # TODO 2:
    # Reject nonfinite or negative remaining distances.
    if not math.isfinite(remaining_m) or remaining_m < 0.0:
        return False
    # TODO 3:
    # Return True only if:
    # - the vehicle has moved
    # - target speed <= STOP_STABLE_SPEED_MPS
    # - remaining distance <= STOP_BUFFER_M + 1.5
    return (vehicle_moved 
            and target_speed_mps <= STOP_STABLE_SPEED_MPS 
            and remaining_m <= STOP_BUFFER_M + 1.5)

# Demo route selection
def select_demo_route(
    reference: list,
    maneuver: str,
    obstacle_present: bool,
) -> tuple[list, str]:
    """Select a route for the recorded-decision demo."""

    if len(reference) < 12:
        raise ValueError("Route too short for demo")

    if maneuver not in {"KEEP_LANE", "STOP"}:
        raise ValueError("Unknown maneuver")

    if obstacle_present:
        # Simulator-ground-truth safety override:
        # never continue toward the known parked actor.
        if maneuver == "KEEP_LANE":
            return (
                reference[:DEMO_STOP_ENDPOINT_INDEX + 1],
                "ORACLE_OBSTACLE_GUARD",
            )

    if maneuver == "STOP":
        return (
            reference[:DEMO_STOP_ENDPOINT_INDEX + 1],
            "VLM_STOP",
        )

    return reference, "VLM_KEEP_LANE"


def longitudinal_body_gap_m(ego, obstacle) -> float:
    """Approximate front-to-rear gap along ego's heading.

    Intended for our straight-lane CARLA demo.
    """
    ego_transform = ego.get_transform()
    obstacle_transform = obstacle.get_transform()

    forward = ego_transform.get_forward_vector()

    ego_vertices = ego.bounding_box.get_world_vertices(
        ego_transform
    )
    obstacle_vertices = (
        obstacle.bounding_box.get_world_vertices(
            obstacle_transform
        )
    )

    def project(point):
        return point.x * forward.x + point.y * forward.y

    ego_front = max(project(v) for v in ego_vertices)
    obstacle_rear = min(
        project(v) for v in obstacle_vertices
    )

    return obstacle_rear - ego_front


def capture_demo_frame(world, ego, output_path: Path) -> int:
    """Capture one RGB frame from this CARLA simulation."""

    camera_bp = world.get_blueprint_library().find(
        "sensor.camera.rgb"
    )
    camera_bp.set_attribute("image_size_x", "640")
    camera_bp.set_attribute("image_size_y", "360")
    camera_bp.set_attribute("fov", "90")
    camera_bp.set_attribute("sensor_tick", "0.0")

    camera_pose = carla.Transform(
        carla.Location(x=1.5, y=0.0, z=2.4),
        carla.Rotation(pitch=-10.0),
    )

    camera = None
    frames = Queue()

    try:
        camera = world.spawn_actor(
            camera_bp, camera_pose, attach_to=ego
        )
        camera.listen(frames.put)

        # Advance exactly one synchronized simulation frame.
        expected_frame = world.tick()

        deadline = time.monotonic() + 20.0

        while time.monotonic() < deadline:
            try:
                image = frames.get(
                    timeout=max(0.01, deadline - time.monotonic())
                )
            except Empty:
                break

            if image.frame != expected_frame:
                continue

            output_path.parent.mkdir(
                parents=True, exist_ok=True
            )
            image.save_to_disk(str(output_path))

            print(
                f"[CAMERA] frame={image.frame} "
                f"image={output_path}"
            )

            return image.frame

        raise TimeoutError(
            f"No RGB image for frame {expected_frame}"
        )

    finally:
        if camera is not None:
            camera.stop()
            camera.destroy()


def main():
    demo_enabled = VLM_ONESHOT or bool(VLM_DECISION_PATH)
    vlm_maneuver = None

    if VLM_ONESHOT and VLM_DECISION_PATH:
        raise ValueError(
            "Choose either VLM_ONESHOT or VLM_DECISION_PATH"
        )

    if demo_enabled:
        if CARLA_SCENE not in {"clear", "blocked"}:
            raise ValueError("Invalid demo scene")

        if PLANNER_MODE != 0 or OBSTACLE_SHADOW:
            raise ValueError(
                "Demo requires PLANNER_MODE=0, "
                "OBSTACLE_SHADOW=0"
            )

        if not VLM_ONESHOT:
            record = json.loads(
                Path(VLM_DECISION_PATH).read_text()
            )

            expected = f"p224_{CARLA_SCENE}_rgb.png"

            if Path(record["image"]).name != expected:
                raise ValueError(
                    "Decision image/scenario mismatch"
                )

            vlm_maneuver = load_vlm_maneuver(
                VLM_DECISION_PATH
            )

            print(
                f"[VLM REPLAY] scene={CARLA_SCENE} "
                f"maneuver={vlm_maneuver}"
            )



    if TERMINAL_BRAKE_MODE not in {
        "ackermann", "direct_terminal"
    }:
        raise ValueError("Unknown terminal brake mode")

    if (
        not math.isfinite(TERMINAL_BRAKE_FRACTION)
        or not 0.0 < TERMINAL_BRAKE_FRACTION <= 0.5
    ):
        raise ValueError(
            "Terminal brake fraction must be in (0, 0.5]"
        )

    if ACKERMANN_ACCEL_POLICY not in {
        "baseline", "fixed_stop"
    }:
        raise ValueError(
            "Unknown Ackermann acceleration policy"
        )

    if not LIBRARY.exists():
        raise FileNotFoundError(
            f"Build the C++ bridge first: {LIBRARY}"
        )
    
    # Ctype function declarations
    library = ct.CDLL(str(LIBRARY))
    
    library.vlm_carla_control_step_with_obstacle_decision.argtypes = [
        ct.POINTER(Observation),
        ct.POINTER(Waypoint),
        ct.c_size_t,
        ct.POINTER(Config),
        ct.POINTER(Obstacle),
        ct.c_size_t,
        ct.POINTER(Command),
        ct.POINTER(ct.c_int),
    ]

    library.vlm_carla_control_step_with_obstacle_decision.restype = (
        ct.c_int
    )
    
    library.vlm_carla_control_step_with_obstacle_decision_and_risk.argtypes = [
        ct.POINTER(Observation),
        ct.POINTER(Waypoint),
        ct.c_size_t,
        ct.POINTER(Config),
        ct.POINTER(Obstacle),
        ct.c_size_t,
        ct.POINTER(Command),
        ct.POINTER(ct.c_int),
        ct.POINTER(StopRisk),
    ]

    library.vlm_carla_control_step_with_obstacle_decision_and_risk.restype = (
        ct.c_int
    )

    library.vlm_carla_control_step.argtypes = [
        ct.POINTER(Observation),
        ct.POINTER(Waypoint),
        ct.c_size_t,
        ct.POINTER(Config),
        ct.POINTER(Command),
    ]
    library.vlm_carla_control_step.restype = ct.c_int

    
    library.vlm_carla_control_step_with_obstacles.argtypes = [
        ct.POINTER(Observation),
        ct.POINTER(Waypoint),
        ct.c_size_t,
        ct.POINTER(Config),
        ct.POINTER(Obstacle),
        ct.c_size_t,
        ct.POINTER(Command),
    ]

    library.vlm_carla_control_step_with_obstacles.restype = (
        ct.c_int
    )

    library.vlm_carla_longitudinal_supervisor_step.argtypes = [
        ct.POINTER(LongitudinalState),
        ct.POINTER(LongitudinalInput),
        ct.POINTER(LongitudinalConfig),
        ct.POINTER(LongitudinalState),
    ]

    library.vlm_carla_longitudinal_supervisor_step.restype = (
        ct.c_int
    )


    # client = carla.Client(
    #     os.environ.get("CARLA_HOST", "127.0.0.1"), 2000
    # )
    # client.set_timeout(30.0)
    client = connect_or_launch_carla()
    # world = client.get_world()
    world = client.load_world(
        "Town01_Opt",
        reset_settings=True,
        map_layers=carla.MapLayer.NONE
        # (
        #     carla.MapLayer.Buildings
        #     | carla.MapLayer.StreetLights
        # ),
    )
    if demo_enabled:
        world.set_weather(carla.WeatherParameters.ClearNoon)

    if world.get_settings().synchronous_mode:
        raise RuntimeError(
            "CARLA is already in synchronous mode. "
            "Ensure no other client owns the ticks."
        )

    if len(world.get_actors().filter("vehicle.*")) > 0:
        raise RuntimeError(
            "Use an empty CARLA test world for this experiment."
        )

    original_settings = world.get_settings()
    vehicle = None
    settings_changed = False
    obstacle = None
    collision_sensor = None
    lane_sensor = None
    sensor_events = Queue()
    collision_count = 0
    lane_invasion_count = 0
    # sensor callback:
    def on_collision(event):
        location = event.transform.location
        sensor_events.put_nowait({
            "kind": "collision",
            "frame": event.frame,
            "timestamp": event.timestamp,
            "position":{
                "x": location.x,
                "y": location.y,
                "z": location.z
            },
            "object": event.other_actor.type_id
        })
    def on_lane_invasion(event):
            location = event.transform.location
            sensor_events.put_nowait({
                "kind": "lane_invasion",
                "frame": event.frame,
                "timestamp": event.timestamp,
                "markings":[
                    str(marking.type)
                    for marking in event.coressed_lane_markings
                ],
                "position":{
                    "x": location.x,
                    "y": location.y,
                    "z": location.z
                },
                "object": event.other_actor.type_id
            })
    

    try:
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = DT

        world.apply_settings(settings)
        settings_changed = True

        blueprint = world.get_blueprint_library().find(
            "vehicle.tesla.model3"
        )

        map_obj = world.get_map()

        reference = None
        turn_trace  = None
        if TURN_DEMO:
            spawn, proposed_route, turn_trace = find_turn_demo_route(
                map_obj,
                TARGET_SPEED_MPS,
                TURN_DEMO,
            )

            vehicle = world.try_spawn_actor(
                blueprint,
                spawn,
            )

            if vehicle is None:
                raise RuntimeError(
                    "Selected turn-route spawn point is occupied"
                )

            reference = proposed_route
        else:
            for spawn in map_obj.get_spawn_points():
                start_wp = map_obj.get_waypoint(
                    spawn.location,
                    project_to_road=True,
                    lane_type=carla.LaneType.Driving
                )

                if start_wp is None:
                    continue

                proposed_route = build_reference(
                    start_wp, TARGET_SPEED_MPS, distance_m=(
                        EXTENDED_ROUTE_M if EXTENDED_ROUTE_M > 0 else 50.0
                    ),
                    allow_junctions=EXTENDED_ROUTE_M > 0,
                )
                # if has less than 12 waypoint
                if len(proposed_route) < 12:
                    continue
                # check if the route pass the route test
                if EXTENDED_ROUTE_M > 0:
                    planned_m = route_length_m(proposed_route)
                    if planned_m < EXTENDED_ROUTE_M - 2.5:
                        continue

                vehicle = world.try_spawn_actor(
                    blueprint, spawn
                )

                if vehicle is not None:
                    reference = proposed_route
                    break
                if EXTENDED_ROUTE_M > 0:
                    z = vehicle.get_location().z + 0.3

                    for a, b in zip(reference, reference[1:]):
                        world.debug.draw_line(
                            carla.Location(x=a[0], y=a[1], z=z),
                            carla.Location(x=b[0], y=b[1], z=z),
                            thickness=0.08,
                            color=carla.Color(r=0, g=255, b=0),
                            life_time=400.0,
                        )
                # Audit the selected route before starting the drive.
                junction_ids = set()

                for x, y, _ in reference:
                    wp = map_obj.get_waypoint(
                        carla.Location(
                            x=x,
                            y=y,
                            z=vehicle.get_location().z,
                        ),
                        project_to_road=True,
                        lane_type=carla.LaneType.Driving,
                    )

                    if wp is not None and wp.is_junction:
                        junction = wp.get_junction()
                        if junction is not None:
                            junction_ids.add(junction.id)

                print(
                    "\n"
                    f"[ROUTE AUDIT] "
                    f"length={route_length_m(reference):.1f}m "
                    f"junctions={len(junction_ids)} "
                    f"junction_ids={sorted(junction_ids)}"
                )


        if vehicle is None:
            raise RuntimeError(
                "No suitable free spawn point found"
            )

        # Spawn a collision  sensor
        c_sensor_blueprint = world.get_blueprint_library().find(
                        "sensor.other.collision"
                    )
        collision_sensor = world.try_spawn_actor(
            c_sensor_blueprint,
            carla.Transform(),
            attach_to=vehicle
        )
        if collision_sensor is None:
            raise RuntimeError("No collison sensor is spawn")
        # Listen to event
        collision_sensor.listen(on_collision)
        
        if collision_sensor.is_listening():
            print("[COLLISION SENSOR] Listening \n")
        

        # Spawn a lane invasion sensor
        l_i_sensor_blueprint = world.get_blueprint_library().find(
            "sensor.other.lane_invasion"
        )
        lane_sensor = world.try_spawn_actor(
            l_i_sensor_blueprint,
            carla.Transform(),
            attach_to=vehicle
        )
        if lane_sensor is None:
            raise RuntimeError("No lane invasion sensor is spawn")
        # Lane sensor listen
        lane_sensor.listen(on_lane_invasion)
        
        if lane_sensor.is_listening():
            print("[LANE SENSOR] Listening \n")
        
        print(
            f"[COLLISION SENSOR] id={collision_sensor.id} "
            f"type={collision_sensor.type_id}"
        )

        if collision_sensor.type_id != "sensor.other.collision":
            raise RuntimeError(
                f"Unexpected sensor type: {collision_sensor.type_id}"
            )

        vehicle.set_autopilot(False)
        update_spectator(world, vehicle)
        
        pid = vehicle.get_ackermann_controller_settings()

        print(
            f"[PID SETTINGS] "
            f"speed=({pid.speed_kp}, {pid.speed_ki}, "
            f"{pid.speed_kd}) "
            f"accel=({pid.accel_kp}, {pid.accel_ki}, "
            f"{pid.accel_kd})"
        )

        print(
            f"[EXPERIMENT] planner_mode={PLANNER_MODE} "
            f"accel_policy={ACKERMANN_ACCEL_POLICY}"
        )
        world.tick()
        if demo_enabled:
            if CARLA_SCENE == "blocked":
                obstacle_x, obstacle_y, _ = reference[DEMO_OBSTACLE_INDEX]
                obstacle_wp = map_obj.get_waypoint(
                    carla.Location(
                        x=obstacle_x,
                        y=obstacle_y,
                        z=vehicle.get_location().z,
                    ),
                    project_to_road=True,
                    lane_type=carla.LaneType.Driving,
                )
                if obstacle_wp is None:
                    raise RuntimeError("No obstacle waypoint")
                obstacle_transform = obstacle_wp.transform
                obstacle_transform.location.z += 0.15
                obstacle = world.try_spawn_actor(
                    blueprint,
                    obstacle_transform
                )
                if obstacle is None:
                    raise RuntimeError("Obstacle spawn failed")
                obstacle.set_simulate_physics(False)
                print("[DEMO] Physical obstacle:", obstacle.id)
            if VLM_ONESHOT:
                image_path = (ROOT / "outputs" / "carla" / f"p224_{CARLA_SCENE}_rgb.png")
                frame_id = capture_demo_frame(world, vehicle, image_path)
                result_path = (ROOT / "outputs" / "vlm" / f"{image_path.stem}_decision.json")

                # prevent using old result
                result_path.unlink(missing_ok=True)
                print(
                    f"[VLM CHECKPOINT] frame={frame_id} "
                    "simulation advancement paused"
                )
                subprocess.run(
                    [
                        sys.executable,
                        "-u",
                        str(ROOT / "scripts" / "vlm_decision.py"),
                        str(image_path)
                    ],
                    cwd=ROOT,
                    check=True,
                    timeout=120,
                )
                if not result_path.is_file():
                    raise RuntimeError("VLM result file was not created")
                record = json.loads(result_path.read_text(encoding="utf-8"))
                # check if correct reference image
                if Path(record["image"]).resolve() != image_path.resolve():
                    raise RuntimeError( "VLM result references the wrong image")
                decision = record["decision"]
                if decision.get("valid") is not True:
                    raise RuntimeError("Invalid VLM output; aborting driving")
                ahead = decision.get("vehicle_ahead")
                if type(ahead) is not bool:
                    raise RuntimeError("Invalid vehicle_ahead field")
                expected_maneuver =("STOP" if ahead else "KEEP_LANE")
                # Check if the same maneuver
                if decision.get("maneuver") != expected_maneuver:
                    raise RuntimeError("Contradictory VLM decision")
                vlm_maneuver = load_vlm_maneuver(str(result_path))
                print(
                    f"[VLM CHECKPOINT] "
                    f"frame={frame_id} "
                    f"maneuver={vlm_maneuver} "
                    f"inference={record['generation_seconds']}s"
                )
            reference, decision_source = select_demo_route(
                reference,
                vlm_maneuver,
                obstacle is not None,
            )

            print(
                f"[DEMO] source={decision_source} "
                f"route_waypoints={len(reference)}"
            )

        RouteArray = Waypoint * len(reference)
        route = RouteArray(
            *[Waypoint(*item) for item in reference]
        )
        
        virtual_obstacles = None

        if OBSTACLE_SHADOW:
            # Existing route generation ensures at least
            # 12 waypoints, so index 6 is available.
            obstacle_x = reference[6][0]
            obstacle_y = reference[6][1]

            virtual_obstacles = (Obstacle * 1)(
                Obstacle(obstacle_x, obstacle_y, 0.6)
            )

            print(
                f"[VIRTUAL OBSTACLE] "
                f"x={obstacle_x:.2f} "
                f"y={obstacle_y:.2f} "
                f"radius=0.60"
            )
        
        # Calculate vehicle wheelbase
        physics_control = vehicle.get_physics_control()
        wheels = physics_control.wheels
        # Inspect CARLA's speed-dependent steering limits
        print(
            "[STEERING CURVE]",
            [
                (p.x, p.y)
                for p in physics_control.steering_curve
            ],
        )
        if len(wheels) != 4:
            raise RuntimeError(
                f"Expected 4 wheels, got {len(wheels)}"
            )

        fl, fr, rl, rr = wheels
        max_steering_limit = math.radians(fl.max_steer_angle )
        # Midpoint of front axle.
        front_x = (fl.position.x + fr.position.x) / 2.0
        front_y = (fl.position.y + fr.position.y) / 2.0

        # Midpoint of rear axle.
        rear_x = (rl.position.x + rr.position.x) / 2.0
        rear_y = (rl.position.y + rr.position.y) / 2.0

        # Wheel positions in the CARLA 0.9.x physics
        # representation are commonly expressed in cm.
        raw_wheelbase = math.hypot(
            front_x - rear_x,
            front_y - rear_y,
        )
        transform = vehicle.get_transform()
        origin = transform.location
        forward = transform.get_forward_vector()

        rear_axle_offset_m = (
            (origin.x - rear_x / 100.0) * forward.x +
            (origin.y - rear_y / 100.0) * forward.y
        )

        wheelbase_m = raw_wheelbase / 100.0
        front_ahead_m = (
            (front_x / 100.0 - origin.x) * forward.x
            + (front_y / 100.0 - origin.y) * forward.y
        )
        print(
            "\n"
            f"[GEOMETRY CHECK] "
            f"front_ahead={front_ahead_m:.3f}m "
            f"rear_behind={rear_axle_offset_m:.3f}m "
            f"sum={front_ahead_m + rear_axle_offset_m:.3f}m "
            f"wheelbase={wheelbase_m:.3f}m"
            "\n"
        )

        # Check wheelbase and rear axle offset
        if not 2.0 < wheelbase_m < 4.5:
            raise RuntimeError(
                f"Implausible wheelbase: {wheelbase_m:.3f}m. "
                "Check CARLA wheel-position units."
            )
        if not 0.5 < rear_axle_offset_m < 2.5:
            raise RuntimeError(
                "Unexpected rear-axle offset. "
                "Check wheel-coordinate frame and units."
            )
        tracking_offset_m = (
            rear_axle_offset_m if USE_REAR_AXLE else 0.0
        )

        print(
            f"[TRACKING GEOMETRY] "
            f"rear_axle_enabled={USE_REAR_AXLE} "
            f"offset={tracking_offset_m:.3f}m"
        )
            
        config = Config(
            tracking_offset_m,   # Temporary actor-origin reference
            wheelbase_m,   # Approximate wheelbase
            max_steering_limit,   # Steering limit
            3.0,   # Acceleration limit
            6.0,   # Braking limit
            30.0,  # Speed limit
            STEERING_RATE_RADPS,   # Disable steering-rate limit initially
            4.0,   # Lookahead distance
            1.0,   # Speed gain
            DT,
            STOP_BUFFER_M,
            APPROACH_DECEL_MPS2,
            PLANNER_MODE, # Enable shadow planner
            STOP_RESPONE_TIME_S
        )

        # Initialize PID after the first CARLA world.tick(), reusing
        # exactly the same turn_trace as the C++ route benchmark.
        pid_backend = None
        if CONTROLLER_BACKEND == "carla_pid":
            if not TURN_DEMO or turn_trace is None:
                raise RuntimeError(
                    "CARLA PID integration currently requires "
                    "TURN_DEMO=LEFT or TURN_DEMO=RIGHT"
                )
            from carla_pid_backend import CarlaPidBackend
            pid_backend = CarlaPidBackend(
                vehicle, map_obj, turn_trace, DT, TARGET_SPEED_MPS
            )
        print(
            f"[CONTROL BACKEND] {CONTROLLER_BACKEND} "
            f"cruise={TARGET_SPEED_MPS:.2f}m/s "
            f"tracking_offset={tracking_offset_m:.3f}m"
        )

        initial_location = vehicle.get_location()

        print("Vehicle:", vehicle.id)
        print("Route waypoints:", len(reference))
        print("C++ bridge:", LIBRARY)
        print("[VIEW] Switch to the CARLA window.")
        
        for remaining in range(5, 0, -1):
            print(f"[VIEW] Driving starts in {remaining}...", flush=True)
            time.sleep(1.0)

        drive_start_wall = time.perf_counter()

        # Tracking evaluation
        cross_track_errors = []
        stop_success = False

        # Observe the planner
        planner_applied_steps = 0
        controller_steps = 0

        # Steering stability metrics
        previous_command_steer = None
        previous_wheel_steer = None
        previous_control_source = None

        max_command_step_rad = 0.0
        max_wheel_step_rad = 0.0
        max_command_feedback_error_rad = 0.0

        sum_command_step_squared = 0.0
        command_step_count = 0
        control_source_switches = 0

        # Longitudinal dianostics
        longitudinal_counts = [0] * 5
        previous_longitudinal_status = None

        min_measured_accel = float("inf")
        max_measured_accel = -float("inf")
        measured_accel_count = 0

        # Stable stop dianostics:        
        stop_stable = False
        stop_success = False
        stop_streak = 0
        max_stop_streak = 0
        stop_zone_ticks = 0
        vehicle_moved = False

        stop_captured = False
        capture_remaining_m = None
        capture_location = None
        hold_steer_norm = 0.0

        severe_accel_ticks = 0
        zero_target_throttle_ticks = 0
        
        fsm_state = LongitudinalState(
            0,   # Cruise
            0.0
        )

        fsm_config = LongitudinalConfig(
            TARGET_SPEED_MPS,
            0.05,
            STOP_BUFFER_M,
            STOP_ERROR_TOLERANCE_M,
            STOP_STABLE_SPEED_MPS,
            0.5
        )

        fsm_phase_names = {
            0: "CRUISE",
            1: "STOP_APPROACH",
            2: "STOP_HOLD",
            3: "EMERGENCY_BRAKE",
        }

        fsm_transitions = 0
        fsm_restricted_ticks = 0
        fsm_premature_zero_ticks = 0
        fsm_errors = 0
        fsm_max_speed_reduction = 0.0

        print(
            "[FSM EXPERIMENT] "
            f"shadow_enabled={LONGITUDINAL_FSM_SHADOW}"
        )
        terminal_brake_active = False
        terminal_brake_ticks = 0
        terminal_brake_start_remaining = None
        terminal_brake_start_speed = None
        terminal_brake_start_location = None
        terminal_brake_steer = 0.0

        terminal_severe_ticks = 0
        terminal_positive_throttle_ticks = 0
        terminal_min_accel = float("inf")

        print(
            f"[BRAKE EXPERIMENT] "
            f"mode={TERMINAL_BRAKE_MODE} "
            f"fraction={TERMINAL_BRAKE_FRACTION:.2f}"
        )        
        obstacle_decision_names = {
            0: "NOT_EVALUATED",
            1: "CONTINUE",
            2: "AVOID",
            3: "STOP_REQUESTED",
            4: "PLANNER_ERROR",
        }

        obstacle_decision_counts = {
            code: 0 for code in obstacle_decision_names
        }

        previous_obstacle_decision = None

        stop_risk_names = {
            0: "NOT_EVALUATED",
            1: "NO_OBSTACLE_AHEAD",
            2: "CONTINUE",
            3: "BRAKE_REQUIRED",
            4: "INSUFFICIENT_DISTANCE",
            5: "ASSESSMENT_ERROR",
        }

        stop_risk_counts = {
            code: 0 for code in stop_risk_names
        }

        previous_stop_risk_status = None
        first_brake_required_step = None
        first_planner_stop_step = None

        distance_traveled_m = 0.0
        route_progress_idx = 0
        if turn_trace is not None:
            for (a, _), (b, _) in zip(
                turn_trace, turn_trace[1:]
            ):
                p1 = a.transform.location + carla.Location(z=0.3)
                p2 = b.transform.location + carla.Location(z=0.3)

                world.debug.draw_line(
                    p1,
                    p2,
                    thickness=0.10,
                    color=carla.Color(r=40, g=140, b=85),
                    life_time=180.0,
                )

            print("[TURN ROUTE] Green route drawn in CARLA")
        
        for step in range(SIMULATION_STEPS):
            transform = vehicle.get_transform()
            velocity = vehicle.get_velocity()
            
            # Maintain monotonic progress through a turning route.
            if TURN_DEMO:
                forward = transform.get_forward_vector()

                tracking_x = (
                    transform.location.x
                    - tracking_offset_m * forward.x
                )

                tracking_y = (
                    transform.location.y
                    - tracking_offset_m * forward.y
                )
                last_candidate = min(
                    len(reference),
                    route_progress_idx + 5,
                )

                nearest_idx = min(
                    range(route_progress_idx, last_candidate),
                    key=lambda i: (
                        (reference[i][0] - tracking_x) ** 2
                        + (reference[i][1] - tracking_y) ** 2
                    ),
                )

                route_progress_idx = nearest_idx

                # Keep one previous waypoint and all future waypoints.
                window_start = min(
                    max(0, route_progress_idx - 1),
                    len(reference) - 2,
                )

                active_reference = reference[window_start:]

                ActiveRouteArray = Waypoint * len(active_reference)
                active_route = ActiveRouteArray(
                    *(Waypoint(*point) for point in active_reference)
                )

                if step % 100 == 0:
                    print(
                        f"[ROUTE PROGRESS] step={step} "
                        f"index={route_progress_idx} "
                        f"window_start={window_start}"
                    )
            else:
                active_reference = reference
                active_route = route

            
            if stop_captured:
                # Once captured, never return to the
                # Ackermann speed controller in this run.
                vehicle.apply_control(
                    carla.VehicleControl(
                        throttle=0.0,
                        brake=1.0,
                        steer=hold_steer_norm,
                        hand_brake=False
                    )
                )

                world.tick()
                
                v = vehicle.get_velocity()
                speed_hold = math.hypot(v.x, v.y)

                loc = vehicle.get_location()
                drift_m = math.hypot(
                    loc.x - capture_location.x,
                    loc.y - capture_location.y
                )

                stable = (
                    speed_hold < STOP_STABLE_SPEED_MPS
                    and drift_m <= 0.05
                )

                stop_streak = (
                    stop_streak + 1 if stable else 0
                )

                max_stop_streak = max(
                    max_stop_streak, stop_streak
                )

                stop_zone_ticks += 1

                if stop_streak >= STOP_STABLE_TICKS:
                    stop_stable = True

                    capture_error_m = (
                        capture_remaining_m - STOP_BUFFER_M
                    )

                    # Conservative position check:
                    # account for movement since capture.
                    stop_success = (
                        abs(capture_error_m) + drift_m
                        <= STOP_ERROR_TOLERANCE_M
                    )

                    print(
                        f"[STOP SETTLED] step={step} "
                        f"stable_ticks={stop_streak} "
                        f"capture_error={capture_error_m:+.3f} "
                        f"drift={drift_m:.3f} "
                        f"target_met={stop_success}"
                    )
                    break

                if stop_zone_ticks >= MAX_STOP_ZONE_TICKS:
                    print(
                        f"[STOP HOLD TIMEOUT] "
                        f"longest_streak={max_stop_streak}"
                    )
                    break

                continue

            # CARLA returns physical wheel angles in degrees.
            # This average is an initial approximation.
            left_deg = vehicle.get_wheel_steer_angle(
                carla.VehicleWheelLocation.FL_Wheel
            )
            right_deg = vehicle.get_wheel_steer_angle(
                carla.VehicleWheelLocation.FR_Wheel
            )

            steering_right = math.radians(
                0.5 * (left_deg + right_deg)
            )
            
            # Debug early CARLA physics and controller feedback.
            forward = transform.get_forward_vector()

            forward_speed = (
                velocity.x * forward.x +
                velocity.y * forward.y
            )

            actual_control = vehicle.get_control()

            if step < 12 and LOG_VERBOSE: 
                print(
                    f"[DEBUG step={step:03d}] "
                    f"forward_speed={forward_speed:+.6f} m/s "
                    f"vx={velocity.x:+.6f} "
                    f"vy={velocity.y:+.6f} "
                    f"wheel_L={left_deg:+.3f} deg "
                    f"wheel_R={right_deg:+.3f} deg "
                    f"steering_feedback={steering_right:+.6f} rad "
                    f"throttle={actual_control.throttle:.3f} "
                    f"brake={actual_control.brake:.3f} "
                    f"hand_brake={actual_control.hand_brake} "
                    f"gear={actual_control.gear}",
                    flush=True
                )

            observation = Observation(
                transform.location.x,
                transform.location.y,
                transform.rotation.yaw,
                velocity.x,
                velocity.y,
                steering_right
            )
            # Ask the C++ controller what to do
            command = Command()

            
            obstacle_decision_code = ct.c_int(0)
            stop_risk = StopRisk()

            if OBSTACLE_SHADOW:
                status = (
                    library.vlm_carla_control_step_with_obstacle_decision_and_risk(
                        ct.byref(observation),
                        active_route,
                        len(active_reference),
                        ct.byref(config),
                        virtual_obstacles,
                        len(virtual_obstacles),
                        ct.byref(command),
                        ct.byref(obstacle_decision_code),
                        ct.byref(stop_risk),
                    )
                )
            else:
                status = library.vlm_carla_control_step(
                    ct.byref(observation),
                    active_route,
                    len(active_reference),
                    ct.byref(config),
                    ct.byref(command)
                )


            if status != 0:
                print(
                    f"Controller stopped at step {step}, "
                    f"status={status}"
                )
                break
            
            # Turning diagnostics: report route heading and
            # compare commanded steering with physical steering.
            if TURN_DEMO and 550 <= step <= 1600 and step % 20 == 0:
                j = min(route_progress_idx, len(reference) - 2)

                dx = reference[j + 1][0] - reference[j][0]
                dy = reference[j + 1][1] - reference[j][1]

                road_yaw = math.degrees(math.atan2(dy, dx))

                yaw_error = (
                    (road_yaw - transform.rotation.yaw + 180.0)
                    % 360.0
                ) - 180.0

                print(
                    f"[TURN TRACK] step={step} "
                    f"idx={j} "
                    f"cte={command.cross_track_error_m:+.3f}m "
                    f"yaw_error={yaw_error:+.1f}deg "
                    f"steer_cmd={command.steer_rad_right:+.3f}rad "
                    f"steer_actual={steering_right:+.3f}rad"
                )
            
            # Emergency guard for experimental long routes.
            cte = command.cross_track_error_m

            if (
                not math.isfinite(cte)
                or abs(cte) > MAX_CTE_M
            ):
                print(
                    f"[OFF_ROUTE_ABORT] step={step} "
                    f"cte={cte:.3f}m "
                    f"limit={MAX_CTE_M:.3f}m "
                    f"x={transform.location.x:.2f} "
                    f"y={transform.location.y:.2f}"
                )

                vehicle.apply_control(
                    carla.VehicleControl(
                        throttle=0.0,
                        brake=1.0,
                    )
                )

                world.tick()
                break

            if OBSTACLE_SHADOW:
                decision = obstacle_decision_code.value
                obstacle_decision_counts[decision] += 1

                if decision != previous_obstacle_decision:
                    obstacle = virtual_obstacles[0]

                    distance_to_obstacle = math.hypot(
                        transform.location.x - obstacle.x_m,
                        transform.location.y - obstacle.y_m
                    )

                    selected = (
                        command.planner_selected_index
                        if command.planner_shadow_status == 1
                        else "N/A"
                    )

                    print(
                        f"[OBSTACLE DECISION] "
                        f"step={step:03d} "
                        f"decision={obstacle_decision_names[decision]} "
                        f"planner_status={command.planner_shadow_status} "
                        f"distance={distance_to_obstacle:.2f}m "
                        f"selected={selected}"
                    )

                previous_obstacle_decision = decision                
                risk_status = stop_risk.status

                if risk_status not in stop_risk_names:
                    raise RuntimeError(
                        f"Unknown stopping-risk status: {risk_status}"
                    )

                stop_risk_counts[risk_status] += 1

                if (
                    risk_status in (3, 4)
                    and first_brake_required_step is None
                ):
                    first_brake_required_step = step

                if (
                    decision == 3
                    and first_planner_stop_step is None
                ):
                    first_planner_stop_step = step

                if risk_status != previous_stop_risk_status:
                    clearance = (
                        f"{stop_risk.clearance_m:.2f}m"
                        if stop_risk.has_clearance
                        else "N/A"
                    )

                    print(
                        f"[STOP RISK] step={step:03d} "
                        f"status={stop_risk_names[risk_status]} "
                        f"clearance={clearance} "
                        f"required={stop_risk.required_stop_distance_m:.2f}m "
                        f"immediate={stop_risk.immediate_stop_distance_m:.2f}m "
                        f"planner_decision={obstacle_decision_names[decision]}"
                    )

                previous_stop_risk_status = risk_status

            
            # The C++ metrics and the speed observation
            # now correspond to the SAME simulator frame.
            observed_speed = math.hypot(
                velocity.x, velocity.y
            )

            if observed_speed >= 0.5:
                vehicle_moved = True
            
            # P2.3D.4A.6B - Shadow-only FSM.
            # The actual CARLA control command remains unchanged.

            if LONGITUDINAL_FSM_SHADOW:
                fsm_input = LongitudinalInput(
                    observed_speed,
                    command.speed_mps,
                    command.remaining_distance_m,
                    int(vehicle_moved),
                    0  # No emergency trigger in this lesson
                )

                next_fsm_state = LongitudinalState()

                fsm_status = (
                    library.vlm_carla_longitudinal_supervisor_step(
                        ct.byref(fsm_state),
                        ct.byref(fsm_input),
                        ct.byref(fsm_config),
                        ct.byref(next_fsm_state)
                    )
                )

                if fsm_status != 0:
                    fsm_errors += 1
                    print(
                        f"[FSM ERROR] step={step:03d} "
                        f"status={fsm_status}"
                    )
                    # Do not overwrite the previous state.
                    # Existing CARLA driving remains unchanged.

                else:
                    previous_phase = fsm_state.phase

                    # Save the returned state for the next tick.
                    fsm_state = next_fsm_state

                    if fsm_state.phase != previous_phase:
                        fsm_transitions += 1

                    # This is how much the FSM would
                    # reduce the original target.
                    speed_reduction = max(
                        0.0,
                        command.speed_mps
                        - fsm_state.max_allowed_speed_mps
                    )

                    if speed_reduction > 1e-6:
                        fsm_restricted_ticks += 1

                    fsm_max_speed_reduction = max(
                        fsm_max_speed_reduction,
                        speed_reduction
                    )

                    # Warn if the FSM reaches zero speed
                    # before the final stopping tolerance.
                    premature_zero = (
                        fsm_state.phase == 1
                        and fsm_state.max_allowed_speed_mps
                            <= 1e-6
                        and command.remaining_distance_m
                            > STOP_BUFFER_M
                            + STOP_ERROR_TOLERANCE_M
                    )

                    if premature_zero:
                        fsm_premature_zero_ticks += 1

                    if (
                        (step % 10 == 0 and LOG_VERBOSE)
                        or fsm_state.phase != previous_phase
                    ):
                        print(
                            f"[FSM SHADOW] step={step:03d} "
                            f"phase="
                            f"{fsm_phase_names[fsm_state.phase]} "
                            f"raw={command.speed_mps:.3f} "
                            f"allowed="
                            f"{fsm_state.max_allowed_speed_mps:.3f} "
                            f"reduction={speed_reduction:.3f} "
                            f"remaining="
                            f"{command.remaining_distance_m:.3f} "
                            f"premature_zero={premature_zero}"
                        )

            direct_brake_stopped = (
                terminal_brake_active
                and observed_speed < STOP_STABLE_SPEED_MPS
            )

            if (
                direct_brake_stopped
                or should_capture_stop(
                    vehicle_moved,
                    observed_speed,
                    command.remaining_distance_m,
                    command.speed_mps
                )
            ):
                stop_captured = True
                capture_remaining_m = (
                    command.remaining_distance_m
                )
                capture_location = vehicle.get_location()

                # VehicleControl uses normalized steering,
                # unlike Ackermann's steering in radians.
                hold_steer_norm = vehicle.get_control().steer

                print(
                    f"[STOP CAPTURE] step={step} "
                    f"speed={observed_speed:.3f} "
                    f"remaining={capture_remaining_m:.3f}"
                )
                continue

            # if in_stop_zone:
            #     stop_zone_ticks += 1
            if terminal_brake_ticks >= MAX_TERMINAL_BRAKE_TICKS:
                print("[BRAKE TIMEOUT] Terminal stop not reached")
                break
            previous_streak = stop_streak

            stop_streak = next_stop_streak(
                stop_streak,
                observed_speed,
                command.speed_mps,
                command.remaining_distance_m,
                vehicle_moved
            )

            max_stop_streak = max(
                max_stop_streak, stop_streak
            )

            if previous_streak > 0 and stop_streak == 0:
                print(
                    f"[STOP RESET] step={step} "
                    f"speed={observed_speed:.3f}"
                )

            if stop_streak >= STOP_STABLE_TICKS:
                stop_stable = True

                stop_error_m = (
                    command.remaining_distance_m
                    - STOP_BUFFER_M
                )

                stop_success = (
                    abs(stop_error_m)
                    <= STOP_ERROR_TOLERANCE_M
                )

                print(
                    f"[STOP SETTLED] step={step} "
                    f"speed={observed_speed:.3f} "
                    f"stable_ticks={stop_streak}"
                )

                print(
                    f"[STOP ACCURACY] "
                    f"error={stop_error_m:+.3f}m "
                    f"target_met={stop_success}"
                )
                break

            if stop_zone_ticks >= MAX_STOP_ZONE_TICKS:
                print(
                    f"[STOP TIMEOUT] step={step} "
                    f"longest_streak={max_stop_streak}"
                )
                break

            longitudinal_status = (
                command.planner_longitudinal_status
            )

            longitudinal_counts[longitudinal_status] += 1

            if (
                (step % 10 == 0 and LOG_VERBOSE)
                or longitudinal_status != previous_longitudinal_status
            ):
                print(
                    f"[LONG DIAG] step={step:03d} "
                    f"status={longitudinal_status} "
                    f"actual_speed={forward_speed:.3f} "
                    f"target_speed={command.speed_mps:.3f} "
                    f"planner_accel="
                    f"{command.planner_acceleration_mps2:+.3f} "
                    f"baseline_accel="
                    f"{command.acceleration_mps2:+.3f}"
                )

            previous_longitudinal_status = (
                longitudinal_status
            )

            # Compare new steering command with the actual wheel-angle observation
            feedback_error = abs(command.steer_rad_right - steering_right)
            max_command_feedback_error_rad = max(max_command_feedback_error_rad, feedback_error)

            if previous_command_steer is not None:
                delta_command = (command.steer_rad_right - previous_command_steer)
                max_command_step_rad = max(max_command_step_rad, abs(delta_command))
                sum_command_step_squared += (delta_command ** 2)
                command_step_count += 1

            # Measure physical wheel angle changes
            if previous_wheel_steer is not None:
                delta_wheel = steering_right - previous_wheel_steer
                max_wheel_step_rad = max(max_wheel_step_rad, abs(delta_wheel))

            source = "PLANNER" if command.planner_control_applied == 1 else "PURE_PURSUIT"
            if previous_control_source is not None and source != previous_control_source:
                control_source_switches += 1
            previous_command_steer = (
                command.steer_rad_right
            )
            previous_wheel_steer = steering_right
            previous_control_source = source

            if step % 10 ==0 and LOG_VERBOSE:
                print(
                    f"[STEERING] step={step:03d} "
                    f"command={command.steer_rad_right:+.4f} "
                    f"feedback={steering_right:+.4f} "
                    f"error={feedback_error:.4f}rad"
                )
            # P2.3D.3A - Monitor steering authority.
            controller_steps += 1

            if command.planner_control_applied == 1:
                planner_applied_steps += 1

            if step % 10 ==0 and LOG_VERBOSE:
                source = (
                    "PLANNER"
                    if command.planner_control_applied == 1
                    else "PURE_PURSUIT"
                )

                print(
                    f"[ARBITER] step={step:03d} "
                    f"source={source} "
                    f"applied_steer="
                    f"{command.steer_rad_right:+.4f} "
                    f"planner_steer="
                    f"{command.planner_steer_rad_right:+.4f}"
                )

            # P2.3D.1 - Log shadow-planner decisions.
            # This does not change the vehicle control.

            if step % 10 ==0 and LOG_VERBOSE:
                if command.planner_shadow_status == 1:
                    print(
                        f"[PLANNER] step={step:03d} "
                        f"candidate={command.planner_selected_index} "
                        f"steer={command.planner_steer_rad_right:+.3f} "
                        f"accel={command.planner_acceleration_mps2:+.3f} "
                        f"| controller_steer="
                        f"{command.steer_rad_right:+.3f}"
                    )
                    print(
                        f"[STOP PROFILE] step={step:03d} "
                        f"actual={forward_speed:.2f}m/s "
                        f"target={command.speed_mps:.2f}m/s "
                        f"remaining={command.remaining_distance_m:.2f}m"
                    )

                elif command.planner_shadow_status == 2:
                    print(
                        f"[PLANNER] step={step:03d} "
                        "No feasible normal trajectory"
                    )

                elif command.planner_shadow_status == 3:
                    print(
                        f"[PLANNER] step={step:03d} "
                        "Shadow planning failed"
                    )

            
            # Experiment A keeps the exact old behavior.
            ackermann_acceleration = (
                command.acceleration_mps2
            )

            # Experiment B changes only the acceleration
            # magnitude when the requested speed is zero.
            if (
                ACKERMANN_ACCEL_POLICY == "fixed_stop"
                and command.speed_mps <= STOP_STABLE_SPEED_MPS
            ):
                ackermann_acceleration = (
                    FIXED_STOP_ACCEL_LIMIT_MPS2
                )

            # Record the C++ tracking metrics
            cross_track_errors.append(command.cross_track_error_m)

            # CONTROL CARLA, DECIDED DO DO IT DIRECTLY OR USE ACKERMANN
            # Decide once whether to start terminal braking.
            if (
                TERMINAL_BRAKE_MODE == "direct_terminal"
                and not terminal_brake_active
                and should_start_terminal_brake(
                    vehicle_moved,
                    command.speed_mps,
                    command.remaining_distance_m
                )
            ):
                terminal_brake_active = True
                terminal_brake_start_speed = observed_speed
                terminal_brake_start_remaining = (
                    command.remaining_distance_m
                )
                terminal_brake_start_location = (
                    vehicle.get_location()
                )

                # Direct VehicleControl uses normalized
                # steering, not an angle in radians.
                terminal_brake_steer = (
                    vehicle.get_control().steer
                )

                print(
                    f"[BRAKE START] step={step} "
                    f"speed={observed_speed:.3f} "
                    f"remaining="
                    f"{terminal_brake_start_remaining:.3f} "
                    f"brake={TERMINAL_BRAKE_FRACTION:.2f}"
                )

            if terminal_brake_active:
                # Direct actuator authority:
                # no simultaneous Ackermann command.
                vehicle.apply_control(
                    carla.VehicleControl(
                        throttle=0.0,
                        brake=TERMINAL_BRAKE_FRACTION,
                        steer=terminal_brake_steer,
                        hand_brake=False,
                        reverse=False
                    )
                )
                terminal_brake_ticks += 1

            else:
                if pid_backend is not None:
                    # C++ owns the speed envelope/diagnostics; its
                    # Pure Pursuit steering is NOT applied in PID mode.
                    pid_control = pid_backend.run_step(command.speed_mps)
                    vehicle.apply_control(pid_control)
                    if step % 100 == 0:
                        print(
                            f"[PID CONTROL] step={step} "
                            f"speed_cap={command.speed_mps:.3f}m/s "
                            f"steer_norm={pid_control.steer:+.3f} "
                            f"throttle={pid_control.throttle:.3f} "
                            f"brake={pid_control.brake:.3f} "
                            f"route_done={pid_backend.done}"
                        )
                else:
                    # Preserve the original baseline behavior.
                    vehicle.apply_ackermann_control(
                        carla.VehicleAckermannControl(
                            steer=command.steer_rad_right,
                            steer_speed=( 0.0 if TURN_DEMO and CARLA_FAST_STEER else
                            command.steer_speed_radps),
                            speed=command.speed_mps,
                            acceleration=ackermann_acceleration,
                            jerk=0.0
                        )
                    )


            world.tick()
            while True:
                try:
                    record = sensor_events.get_nowait()
                except Empty:
                    break
                kind = record["kind"]
                posision = record["position"]
                if kind == "collision":
                    collision_count += 1
                else:
                    lane_invasion_count += 1
                print(str(record))

            # P2.3C: Pace simulation for visual inspection.
            # Simulation time stays fixed at DT = 0.05 s.
            update_spectator(world, vehicle)
            new_location = vehicle.get_location()
            
            # Compare this tick's steering command with
            # wheel feedback after the simulator advances.
            if TURN_DEMO and 950 <= step <= 1600 and step % 20 == 0:
                fl_after = vehicle.get_wheel_steer_angle(
                    carla.VehicleWheelLocation.FL_Wheel
                )
                fr_after = vehicle.get_wheel_steer_angle(
                    carla.VehicleWheelLocation.FR_Wheel
                )

                actual_after = math.radians(
                    0.5 * (fl_after + fr_after)
                )

                print(
                    f"[STEER RESPONSE] step={step} "
                    f"requested={command.steer_rad_right:+.4f} "
                    f"before={steering_right:+.4f} "
                    f"after={actual_after:+.4f} "
                    f"error_after="
                    f"{command.steer_rad_right - actual_after:+.4f}"
                )

            distance_traveled_m += math.hypot(
                new_location.x - transform.location.x,
                new_location.y - transform.location.y,
            )
            target_wall_time = (
                drive_start_wall
                + (step + 1) * DT / PLAYBACK_SPEED
            )

            remaining_wait = (
                target_wall_time - time.perf_counter()
            )

            if remaining_wait > 0.0:
                time.sleep(remaining_wait)
            velocity_after = vehicle.get_velocity()
            forward_after = (
                vehicle.get_transform().get_forward_vector()
            )

            speed_after_forward = (
                velocity_after.x * forward_after.x
                + velocity_after.y * forward_after.y
            )

            measured_accel = (
                speed_after_forward - forward_speed
            ) / DT

            # Compare 2 accel measurements
            acceleration_world = vehicle.get_acceleration()
            forward_after = (vehicle.get_transform().get_forward_vector())
            acceleration_carla_forward = (
                acceleration_world.x * forward_after.x +
                acceleration_world.y * forward_after.y +
                acceleration_world.z * forward_after.z
            )
            actual_control_after = vehicle.get_control()
            simulation_dt = world.get_snapshot().timestamp.delta_seconds
             # Capture the whole braking region and any spikes.
            
            if terminal_brake_active:
                terminal_min_accel = min(
                    terminal_min_accel,
                    measured_accel
                )

                if abs(measured_accel) > 6.0:
                    terminal_severe_ticks += 1

                if actual_control_after.throttle > 0.01:
                    terminal_positive_throttle_ticks += 1

                if terminal_brake_active:
                    print(
                        f"[BRAKE SAMPLE] step={step} "
                        f"speed={speed_after_forward:.3f} "
                        f"remaining before ="
                        f"{command.remaining_distance_m:.3f} "
                        f"accel={measured_accel:+.3f} "
                        f"throttle="
                        f"{actual_control_after.throttle:.3f} "
                        f"brake="
                        f"{actual_control_after.brake:.3f}"
                    )

            # After computing measured_accel and actual_control_after
            if not math.isfinite(measured_accel):
                raise RuntimeError("Nonfinite acceleration")

            severe_accel = abs(measured_accel) > 6.0

            unexpected_throttle = (
                command.speed_mps <= STOP_STABLE_SPEED_MPS
                and abs(speed_after_forward) > 0.2
                and actual_control_after.throttle > 0.1
            )

            # Count every occurrence, even when not printed.
            severe_accel_ticks += int(severe_accel)
            zero_target_throttle_ticks += int(unexpected_throttle)

            approach_sample = (
                LONGITUDINAL_FSM_SHADOW
                and fsm_state.phase == 1
                and step % 10 == 0
            )

            report_longitudinal = (
                severe_accel
                or unexpected_throttle
                or approach_sample
                or (
                    LOG_VERBOSE
                    and (step % 10 == 0 or step >= 215)
                )
            )

            if report_longitudinal and LOG_VERBOSE:
                label = (
                    "ANOMALY" if severe_accel or unexpected_throttle
                    else "APPROACH"
                )

                print(
                    f"[{label}] step={step:03d} "
                    f"v={speed_after_forward:.3f} "
                    f"target={command.speed_mps:.3f} "
                    f"remaining={command.remaining_distance_m:.3f} "
                    f"accel={measured_accel:+.3f} "
                    f"throttle={actual_control_after.throttle:.3f} "
                    f"brake={actual_control_after.brake:.3f} "
                    f"severe={severe_accel} "
                    f"unexpected_throttle={unexpected_throttle}"
                )

            min_measured_accel = min(
                min_measured_accel, measured_accel
            )

            max_measured_accel = max(
                max_measured_accel, measured_accel
            )

            measured_accel_count += 1
            actual_speed = math.hypot(velocity_after.x, velocity_after.y)
            
            if step % 10 ==0 and LOG_VERBOSE:
                location = vehicle.get_location()
                velocity_now = vehicle.get_velocity()

                speed = math.sqrt(
                    velocity_now.x ** 2 +
                    velocity_now.y ** 2
                )

                print(
                    f"step={step:03d} "
                    f"speed={speed:.2f} m/s "
                    f"steer_cmd={command.steer_rad_right:.3f} "
                    f"x={location.x:.2f} "
                    f"y={location.y:.2f}"
                )
                print("\n")
                print(
                    f"[LONG RESPONSE] step={step:03d} "
                    f"accel_measured={measured_accel:+.3f} "
                    f"accel_commanded="
                    f"{command.acceleration_mps2:+.3f}"
                )

                forward = vehicle.get_transform().get_forward_vector()

                world.get_spectator().set_transform(
                    carla.Transform(
                        location + carla.Location(
                            x=-7.0 * forward.x,
                            y=-7.0 * forward.y,
                            z=3.0
                        ),
                        carla.Rotation(
                            pitch=-12.0,
                            yaw=vehicle.get_transform().rotation.yaw
                        )
                    )
                )

        final_location = vehicle.get_location()
        
        if OBSTACLE_SHADOW:
            summary = " ".join(
                f"{name}={obstacle_decision_counts[code]}"
                for code, name in obstacle_decision_names.items()
            )

            print(f"[OBSTACLE DECISION METRICS] {summary}")
            risk_summary = " ".join(
                f"{name}={stop_risk_counts[code]}"
                for code, name in stop_risk_names.items()
            )

            print(f"[STOP RISK METRICS] {risk_summary}")

            if (
                first_brake_required_step is not None
                and first_planner_stop_step is not None
            ):
                lead_time_s = (
                    first_planner_stop_step
                    - first_brake_required_step
                ) * DT

                print(
                    f"[EARLY DETECTION] "
                    f"risk_step={first_brake_required_step} "
                    f"planner_stop_step={first_planner_stop_step} "
                    f"lead_time={lead_time_s:.2f}s"
                )
            else:
                print(
                    "[EARLY DETECTION] "
                    "Comparison unavailable: one or both "
                    "transitions did not occur"
                )

        # P2.3C: Summarize tracking performance.
        if cross_track_errors:
            rmse = math.sqrt(
                sum(e * e for e in cross_track_errors)
                / len(cross_track_errors)
            )

            max_error = max(
                abs(e) for e in cross_track_errors
            )

            print(f"[METRICS] CTE RMSE: {rmse:.3f} m")
            print(f"[METRICS] Max |CTE|: {max_error:.3f} m")
        
        rms_command_step_rad = math.sqrt(
            sum_command_step_squared
            / max(1, command_step_count)
        )

        print(
            "[METRICS] Max command step: "
            f"{max_command_step_rad:.5f} rad"
        )

        print(
            "[METRICS] RMS command step: "
            f"{rms_command_step_rad:.5f} rad"
        )

        print(
            "[METRICS] Max physical wheel step: "
            f"{max_wheel_step_rad:.5f} rad"
        )

        print(
            "[METRICS] Max command-feedback difference: "
            f"{max_command_feedback_error_rad:.5f} rad"
        )

        print(
            "[METRICS] Controller-source switches: "
            f"{control_source_switches}"
        )

        print(
            "[METRICS] Configured per-tick rate bound: "
            f"{STEERING_RATE_RADPS * DT:.5f} rad"
        )

        print(f"[METRICS] Controlled stop: {stop_success}")
        print(
            f"[METRICS] Planner steering applied: "
            f"{planner_applied_steps}/{controller_steps} steps"
        )        
        print(
            "[METRICS] Longitudinal decisions "
            f"not_evaluated={longitudinal_counts[0]} "
            f"accepted={longitudinal_counts[1]} "
            f"rejected={longitudinal_counts[2]} "
            f"no_candidate={longitudinal_counts[3]} "
            f"error={longitudinal_counts[4]}"
        )
        
        print(
            "[METRICS] Stable stop: "
            f"{stop_stable}"
        )

        print(
            "[METRICS] Longest stop streak: "
            f"{max_stop_streak} ticks"
        )

        print(
            "[METRICS] Severe acceleration ticks: "
            f"{severe_accel_ticks}"
        )

        print(
            "[METRICS] Throttle while target zero: "
            f"{zero_target_throttle_ticks} ticks"
        )
        
        print(
            "[FSM METRICS] "
            f"transitions={fsm_transitions} "
            f"restricted_ticks={fsm_restricted_ticks} "
            f"premature_zero_ticks="
            f"{fsm_premature_zero_ticks} "
            f"max_speed_reduction="
            f"{fsm_max_speed_reduction:.3f} "
            f"errors={fsm_errors}"
        )


        if measured_accel_count:
            print(
                "[METRICS] Measured acceleration range: "
                f"{min_measured_accel:+.3f} to "
                f"{max_measured_accel:+.3f} m/s^2"
            )
        print(
            f"[ROUTE METRICS] "
            f"distance_traveled={distance_traveled_m:.2f}m "
            f"planned_length={route_length_m(reference):.2f}m"
        )
        print(
            f'[PID SAFETY SUMMARY] '
            f'collision events={collision_count} '
            f'lane invasion events={lane_invasion_count}'
        )

        # Existing code continues here.
        final_location = vehicle.get_location()

        displacement = math.hypot(
            final_location.x - initial_location.x,
            final_location.y - initial_location.y
        )
        
        if terminal_brake_active:
            terminal_distance = (
                terminal_brake_start_location.distance(
                    vehicle.get_location()
                )
            )

            print(
                f"[BRAKE SUMMARY] "
                f"start_speed={terminal_brake_start_speed:.3f} "
                f"start_remaining="
                f"{terminal_brake_start_remaining:.3f} "
                f"distance={terminal_distance:.3f} "
                f"ticks={terminal_brake_ticks} "
                f"min_accel={terminal_min_accel:+.3f} "
                f"severe_ticks={terminal_severe_ticks} "
                f"positive_throttle_ticks="
                f"{terminal_positive_throttle_ticks} "
                f"stop_success={stop_success}"
            )


        print(f"Vehicle displacement: {displacement:.2f} m")
        if obstacle is not None:
            gap = longitudinal_body_gap_m(
                vehicle, obstacle
            )

            print(
                f"[OBSTACLE CLEARANCE] "
                f"longitudinal_gap={gap:.3f}m"
            )
        if stop_success:
            print(
                f"[VIEW] Tesla stopped. "
                f"Keeping the scene visible for "
                f"{STOP_DISPLAY_SECONDS:.0f} seconds...",
                flush=True
            )

            time.sleep(STOP_DISPLAY_SECONDS)

    finally:
        if collision_sensor is not None:
            if collision_sensor.is_listening():
                collision_sensor.stop()
            collision_sensor.destroy()
        if lane_sensor is not None:
            if lane_sensor.is_listening():
                lane_sensor.stop()
            lane_sensor.destroy()
        if vehicle is not None:
            try:
                vehicle.apply_control(
                    carla.VehicleControl(
                        throttle=0.0, brake=1.0
                    )
                )
            finally:
                vehicle.destroy()

        if settings_changed:
            world.apply_settings(original_settings)
        if obstacle is not None:
            obstacle.destroy()
        

        print("Vehicle cleaned up; world settings restored.")


def update_spectator(world, vehicle):
    pose = vehicle.get_transform()
    forward = pose.get_forward_vector()
    location = pose.location

    spectator_position = carla.Location(
        x=location.x - 7.0 * forward.x,
        y=location.y - 7.0 * forward.y,
        z=location.z + 3.0
    )

    world.get_spectator().set_transform(
        carla.Transform(
            spectator_position,
            carla.Rotation(
                pitch=-12.0,
                yaw=pose.rotation.yaw
            )
        )
    )


if __name__ == "__main__":
    main()
