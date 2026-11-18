
import ctypes as ct
import math
import os
from pathlib import Path
import subprocess
import time
import json
import sys
import carla
from scripts.route_planning import (
    route_length_m, 
    build_reference,
    find_turn_demo_route,
    find_urban_route,
)
from scripts.cpp_bridge import (
    Observation,
    Waypoint,
    Obstacle,
    Config,
    Command,
    StopRisk,
    LongitudinalState,
    LongitudinalInput,
    LongitudinalConfig,
    load_cpp_bridge,
    run_cpp_control_step,
)
from scripts.carla_runtime import (
    connect_or_launch_carla,
    update_spectator,
)
from scripts.stop_logic import (
    StopThresholds,
    should_capture_stop,
    next_stop_streak,
    should_start_terminal_brake,
)
from scripts.vlm_demo import (
    load_vlm_maneuver,
    select_demo_route,
)
from scripts.sensor_manager import FrontCamera, SemanticLidar
from scripts.event_sensors import DrivingEventSensors
from scripts.transfuser_observation import (
    TransfuserShadowRecorder,
    tf_predicted_world_xy,
)
from scripts.control_actuator import (
    ActuationSettings,
    apply_drive_command,
)
from scripts.drive_metrics import (
    DriveReport,
    SteeringStats,
    LongitudinalStats,
    RouteStats,
    ShadowDecisionStats,
    TerminalBrakeStats,
    format_drive_report,
    longitudinal_body_gap_m,
    SteeringMetricsAccumulator,
    LongitudinalMetricsAccumulator,
)
from scripts.vehicle_setup import read_vehicle_geometry
from scripts.dashboard_stream import (
    LatestLidarPublisher,
    LatestRGBPublisher,
)


CARLA_MAP = os.environ.get("CARLA_MAP", "Town01_Opt")
URBAN_ROUTE = os.environ.get("URBAN_ROUTE", "0") == "1"
URBAN_SEED = int(os.environ.get("URBAN_SEED", "42"))
# Const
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
CAMERA_CAPTURE_ENABLED = (
    os.environ.get("CAMERA_CAPTURE_ENABLED", "0") == "1"
)
TF_SHADOW_LIVE = os.environ.get("TF_SHADOW_LIVE", "0") == "1"
TF_DRAW_WAYPOINTS = (
    os.environ.get("TF_DRAW_WAYPOINTS", "0") == "1"
)
TF_SHADOW_RECORD = (
    os.environ.get("TF_SHADOW_RECORD", "0") == "1"
    or TF_SHADOW_LIVE
)
CARLA_SCENE = os.environ.get("CARLA_SCENE", "clear").lower()
DEMO_OBSTACLE_INDEX = 25 # 50m ahead
DEMO_STOP_ENDPOINT_INDEX = 23 # 46m ahead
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
DASHBOARD = (
    os.environ.get("DASHBOARD", "0") == "1"
)

STOP_THRESHOLDS = StopThresholds(
    buffer_m=STOP_BUFFER_M,
    stable_speed_mps=STOP_STABLE_SPEED_MPS,
    error_tolerance_m=STOP_ERROR_TOLERANCE_M,
)
ACTUATION_SETTINGS = ActuationSettings(
    accel_policy=ACKERMANN_ACCEL_POLICY,
    stable_speed_mps=STOP_STABLE_SPEED_MPS,
    fixed_stop_accel_mps2=FIXED_STOP_ACCEL_LIMIT_MPS2,
    terminal_brake_fraction=TERMINAL_BRAKE_FRACTION,
    fast_steer=bool(TURN_DEMO) and CARLA_FAST_STEER,
)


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
    
    library = load_cpp_bridge(LIBRARY)    

    # client = carla.Client(
    #     os.environ.get("CARLA_HOST", "127.0.0.1"), 2000
    # )
    # client.set_timeout(30.0)
    client = connect_or_launch_carla()
    # world = client.get_world()
    world = client.load_world(
        CARLA_MAP,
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

    front_camera = None
    semantic_lidar = None
    lidar_publisher = None
    last_published_lidar_frame = -1
    event_sensors = None
    rgb_publisher = None
    last_published_rgb_frame = -1
    
    collision_count = 0
    lane_invasion_count = 0

    tf_shadow_recorder = None
    tf_live_process = None
    tf_live_log = None
    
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
        if URBAN_ROUTE:
            if TURN_DEMO or demo_enabled:
                raise ValueError(
                "URBAN_ROUTE cannot be combined with "
                "TURN_DEMO or the old VLM demo"
            )
            if CONTROLLER_BACKEND != "cpp":
                raise ValueError(
                    "Urban route currently requires the C++ controller"
                )
            spawn, proposed_route, turn_trace = find_urban_route(
                map_obj,
                TARGET_SPEED_MPS,
                target_m=EXTENDED_ROUTE_M,
                seed=URBAN_SEED,
            )
            vehicle = world.try_spawn_actor(
                blueprint,
                spawn
            )
            if vehicle is None:
                raise RuntimeError(
                    "Selected urban-route spawn is occupied"
                )

            reference = proposed_route
        elif TURN_DEMO:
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
        event_sensors = DrivingEventSensors(
            world,
            vehicle,
        )

        print(
            "[EVENT SENSORS] "
            "Collision and lane-invasion sensors attached"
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
        # Init camera
        if VLM_ONESHOT or CAMERA_CAPTURE_ENABLED or TF_SHADOW_RECORD or DASHBOARD:
            front_camera = FrontCamera(
                world,
                vehicle,
                max_frames=64,
            )
            print("[CAMERA] Persistent front camera attached")
        # Init Lidar
        if DASHBOARD:
            semantic_lidar = SemanticLidar(
                world,
                vehicle,
                max_frames=4,
            )
            print("[LIDAR] Semantic LiDAR attached", flush=True)

        world.tick()
        tf_navigation_reference = reference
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
                if front_camera is None:
                    raise RuntimeError("Front camera not initialized")

                # The driver owns this simulation tick.
                frame_id = world.tick()

                # Wait for the image from exactly this CARLA frame.
                frame = front_camera.buffer.wait_for(
                    frame_id,
                    timeout_s=20.0,
                )

                frame.save_rgb(image_path)

                print(
                    f"[CAMERA] frame={frame.frame_id} "
                    f"timestamp={frame.timestamp_s:.3f}s "
                    f"image={image_path}"
                )
                result_path = (ROOT / "outputs" / "vlm" / f"{image_path.stem}_decision.json")

                # prevent using old result
                result_path.unlink(missing_ok=True)
                print(
                    f"[VLM CHECKPOINT] frame={frame_id} "
                    "simulation advancement paused"
                )
                vlm_python = os.environ.get(
                    "VLM_PYTHON",
                    sys.executable,
                )
                subprocess.run(
                    [
                        vlm_python,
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
                stop_endpoint_index=DEMO_STOP_ENDPOINT_INDEX,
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
        
        geometry = read_vehicle_geometry(
            vehicle,
            use_rear_axle=USE_REAR_AXLE,
        )

        wheelbase_m = geometry.wheelbase_m
        max_steering_limit = geometry.max_steering_limit_rad
        rear_axle_offset_m = geometry.rear_axle_offset_m
        tracking_offset_m = geometry.tracking_offset_m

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
        # Timer before start
        # for remaining in range(5, 0, -1):
        #     print(f"[VIEW] Driving starts in {remaining}...", flush=True)
        #     time.sleep(1.0)

        # drive_start_wall = time.perf_counter()

        # Tracking evaluation
        steering_metrics = SteeringMetricsAccumulator()
        # Longitudinal dianostics
        longitudinal_metrics = LongitudinalMetricsAccumulator()

        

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

        # Init TF Recorder
        if TF_SHADOW_RECORD:
            if front_camera is None:
                raise RuntimeError("Front camera required for TransFuser")

            run_name = (
                f"run_{int(time.time() * 1000)}_{os.getpid()}"
            )

            tf_shadow_recorder = TransfuserShadowRecorder(
                run_dir=(
                    ROOT / "outputs" / "transfuser_shadow" / run_name
                ),
                reference_route=tf_navigation_reference,
                start_frame_id=world.get_snapshot().frame,
                sim_dt_s=DT,
                sample_every_frames=10,
                past_offset_frames=20,
                rear_axle_offset_m=rear_axle_offset_m,
            )

            print("[TF SHADOW] Observation recorder initialized")
            if TF_SHADOW_LIVE:
                raw_checkpoint = os.environ.get("TF_CHECKPOINT")
                if not raw_checkpoint:
                    raise ValueError("TF_SHADOW_LIVE = 1 requires TF_CHECKPOINT")
                checkpoint = Path(raw_checkpoint).expanduser()
                if not checkpoint.is_absolute():
                    checkpoint = ROOT / checkpoint
                if not checkpoint.is_file():
                    raise FileNotFoundError(checkpoint)
                log_path = tf_shadow_recorder.run_dir / "tf_live_worker.log"
                tf_live_log = log_path.open("w", encoding="utf-8")
                tf_live_process = subprocess.Popen(
                    [
                        sys.executable, "-u", "-m", "scripts.transfuser_live_shadow",
                        "--run-dir", str(tf_shadow_recorder.run_dir),
                        "--checkpoint", str(checkpoint.resolve()),
                        "--device", "cuda", "--follow",
                    ],
                    cwd=ROOT,
                    stdout=tf_live_log,
                    stderr=subprocess.STDOUT,
                )
                print(f"[TF LIVE] GPU worker launched; log={log_path}")
        # Init dashboard lidar recorder
        if DASHBOARD:
            if tf_shadow_recorder is not None:
                stream_dir = tf_shadow_recorder.run_dir
            else:
                stream_dir = (
                    ROOT
                    / "outputs"
                    / "dashboard"
                    / f"run_{int(time.time() * 1000)}_{os.getpid()}"
                )

            lidar_publisher = LatestLidarPublisher(
                stream_dir / "latest_lidar.bin"
            )

            print(
                f"[LIDAR STREAM] {lidar_publisher.path}",
                flush=True,
            )
            rgb_publisher = LatestRGBPublisher(
                stream_dir / "latest_rgb.bin"
            )
            print(f"[RGB STREAM] {rgb_publisher.path}")
        if os.environ.get("QWEN_SHADOW", "0") == "1":
            if not DASHBOARD:
                raise RuntimeError("QWEN_SHADOW requires DASHBOARD=1")
            ready_path = stream_dir / "qwen_ready"
            deadline = time.monotonic() + 90.0
            print("[QWEN] Waiting for worker readiness", flush=True)
            while not ready_path.is_file():
                if time.monotonic() >= deadline:
                    raise TimeoutError("Qwen worker startup timed out")
                time.sleep(0.1)
            print("[QWEN] Worker ready", flush=True)

        # Allow model init
        for remaining in range(12, 0, -1):
            if tf_live_process is not None:
                if tf_live_process.poll() is not None:
                    raise RuntimeError(
                        "TransFuser worker exited during startup. "
                        f"Inspect {tf_shadow_recorder.run_dir / 'tf_live_worker.log'}"
                    )
            print(
                f"[VIEW] Driving starts in {remaining}...",
                flush=True,
            )
            time.sleep(1.0)
        # Reset time
        drive_start_wall = time.perf_counter()

        # Start driving
        for step in range(SIMULATION_STEPS):
            transform = vehicle.get_transform()
            velocity = vehicle.get_velocity()
            
            # Maintain monotonic progress through a turning route.
            if TURN_DEMO or URBAN_ROUTE:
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

            status, command, obstacle_decision_code, stop_risk = (
                run_cpp_control_step(
                    library,
                    observation,
                    active_route,
                    config,
                    obstacle_shadow=OBSTACLE_SHADOW,
                    obstacles=virtual_obstacles,
                )
            )

            if status != 0:
                print(
                    f"Controller stopped at step {step}, "
                    f"status={status}"
                )
                break
            
            # Turning diagnostics: report route heading and
            # compare commanded steering with physical steering.
            if (TURN_DEMO or URBAN_ROUTE) and 550 <= step <= 1600 and step % 20 == 0:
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
                    virtual_obstacle = virtual_obstacles[0]

                    distance_to_obstacle = math.hypot(
                        transform.location.x - virtual_obstacle.x_m,
                        transform.location.y - virtual_obstacle.y_m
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
                    longitudinal_metrics.record_fsm_error()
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

                    speed_reduction, premature_zero = (
                        longitudinal_metrics.record_fsm_step(
                            previous_phase=previous_phase,
                            new_phase=fsm_state.phase,
                            requested_speed_mps=command.speed_mps,
                            allowed_speed_mps=fsm_state.max_allowed_speed_mps,
                            remaining_distance_m=command.remaining_distance_m,
                            stop_buffer_m=STOP_BUFFER_M,
                            stop_error_tolerance_m=STOP_ERROR_TOLERANCE_M,
                        )
                    )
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
                    command.speed_mps,
                    thresholds=STOP_THRESHOLDS,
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
                vehicle_moved,
                thresholds=STOP_THRESHOLDS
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

            status_changed = (
                longitudinal_metrics.record_longitudinal_status(longitudinal_status)
            )

            if (
                (step % 10 == 0 and LOG_VERBOSE) or status_changed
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


            feedback_error = steering_metrics.record_steering(
                command_steer_rad=command.steer_rad_right,
                wheel_steer_rad=steering_right,
                planner_applied=(command.planner_control_applied == 1),
            )
            if step % 10 ==0 and LOG_VERBOSE:
                print(
                    f"[STEERING] step={step:03d} "
                    f"command={command.steer_rad_right:+.4f} "
                    f"feedback={steering_right:+.4f} "
                    f"error={feedback_error:.4f}rad"
                )
            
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

            # Record the C++ tracking metrics
            steering_metrics.record_cte(command.cross_track_error_m)

            # CONTROL CARLA, DECIDED DO DO IT DIRECTLY OR USE ACKERMANN
            # Decide once whether to start terminal braking.
            if (
                TERMINAL_BRAKE_MODE == "direct_terminal"
                and not terminal_brake_active
                and should_start_terminal_brake(
                    vehicle_moved,
                    command.speed_mps,
                    command.remaining_distance_m,
                    thresholds=STOP_THRESHOLDS,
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

            # New control block:
            actuation_mode = apply_drive_command(
                vehicle,
                command,
                carla_api=carla,
                settings=ACTUATION_SETTINGS,
                terminal_brake_active=terminal_brake_active,
                terminal_brake_steer=terminal_brake_steer,
                pid_backend=pid_backend,
            )

            if actuation_mode == "direct_terminal":
                terminal_brake_ticks += 1
            driven_frame = world.tick()
            # Test lidar
            # if semantic_lidar is not None and step % 20 == 0:
            #     scan = semantic_lidar.buffer.latest()

            #     if scan is not None:
            #         print(
            #             f"[LIDAR] frame={scan.frame_id} "
            #             f"points={len(scan.raw_data) // 24} "
            #             f"timestamp={scan.timestamp_s:.3f}s",
            #             flush=True,
            #         )
            # Lidar publisher
            if lidar_publisher is not None and semantic_lidar is not None:
                scan = semantic_lidar.buffer.latest()

                if (
                    scan is not None
                    and scan.frame_id > last_published_lidar_frame
                    and scan.frame_id <= driven_frame
                ):
                    if lidar_publisher.publish(scan):
                        last_published_lidar_frame = scan.frame_id
            # Camera publisher
            if rgb_publisher is not None and front_camera is not None:
                frame = front_camera.buffer.latest()

                if (
                    frame is not None
                    and last_published_rgb_frame < frame.frame_id <= driven_frame
                ):
                    if rgb_publisher.publish(frame):
                        last_published_rgb_frame = frame.frame_id
            # Draw only the upcoming C++ reference route.
            if step % 10 == 0:
                ego = vehicle.get_location()
                draw_z = ego.z + 0.20

                nearest_idx = min(
                    range(len(reference) - 1),
                    key=lambda i: (
                        (reference[i][0] - ego.x) ** 2
                        + (reference[i][1] - ego.y) ** 2
                    ),
                )

                previous = carla.Location(
                    x=ego.x,
                    y=ego.y,
                    z=draw_z,
                )

                remaining_m = 30.0
                white = carla.Color(r=255, g=255, b=255)

                for x, y, _ in reference[nearest_idx + 1:]:
                    next_point = carla.Location(
                        x=x,
                        y=y,
                        z=draw_z,
                    )

                    length = math.hypot(
                        next_point.x - previous.x,
                        next_point.y - previous.y,
                    )

                    if length < 1e-4:
                        continue

                    if length > remaining_m:
                        ratio = remaining_m / length
                        next_point = carla.Location(
                            x=previous.x + ratio * (next_point.x - previous.x),
                            y=previous.y + ratio * (next_point.y - previous.y),
                            z=draw_z,
                        )
                        length = remaining_m

                    world.debug.draw_line(
                        previous,
                        next_point,
                        thickness=0.08,
                        color=white,
                        life_time=0.6,
                    )

                    remaining_m -= length
                    previous = next_point

                    if remaining_m <= 1e-4:
                        break
            if (
                tf_shadow_recorder is not None
                and tf_shadow_recorder.due(driven_frame)
            ):
                snapshot = world.get_snapshot()

                if snapshot.frame != driven_frame:
                    print("[TF SHADOW] Skipped: frame mismatch")
                else:
                    ego_pose = vehicle.get_transform()
                    ego_velocity = vehicle.get_velocity()

                    status = tf_shadow_recorder.capture(
                        buffer=front_camera.buffer,
                        frame_id=driven_frame,
                        timestamp_s=snapshot.timestamp.elapsed_seconds,
                        actor_x_m=ego_pose.location.x,
                        actor_y_m=ego_pose.location.y,
                        yaw_deg=ego_pose.rotation.yaw,
                        speed_mps=math.hypot(
                            ego_velocity.x,
                            ego_velocity.y,
                        ),
                    )
                    if status != "queued" and (LOG_VERBOSE or step % 100 == 0):
                        print(
                            f"[TF SHADOW] frame={driven_frame} "
                            f"status={status}"
                        )
            # Visualize Transfuser prediction
            if TF_SHADOW_LIVE and TF_DRAW_WAYPOINTS and tf_shadow_recorder is not None and step % 10 ==0:
                prediction_path = (
                    tf_shadow_recorder.run_dir / "latest_prediction.json"
                )
                if prediction_path.is_file():
                    try:
                        prediction = json.loads(prediction_path.read_text(encoding="utf-8"))
                        sim_time_s = world.get_snapshot().timestamp.elapsed_seconds
                        points = tf_predicted_world_xy(
                            prediction,
                            sim_time_s
                        )
                        color = carla.Color(r=255, g=0, b=0)
                        draw_z = vehicle.get_location().z + 0.45
                        locations = [
                            carla.Location(x=x, y=y, z=draw_z)
                            for x, y in points
                        ]
                        if locations:
                            ego = vehicle.get_location()

                            current_position = carla.Location(
                                x=ego.x,
                                y=ego.y,
                                z=draw_z,
                            )

                            world.debug.draw_line(
                                current_position,
                                locations[0],
                                thickness=0.08,
                                color=color,
                                life_time=0.65,
                            )

                        # Individual waypoint markers
                        for location in locations[::5]:
                            world.debug.draw_point(
                                location,
                                size=0.15,
                                color=color,
                                life_time=0.65,
                            )

                        # Connect consecutive waypoints
                        for start, end in zip(
                            locations,
                            locations[1:],
                        ):
                            world.debug.draw_line(
                                start,
                                end,
                                thickness=0.06,
                                color=color,
                                life_time=0.65,
                            )

                    except (OSError, ValueError, TypeError, KeyError) as exc:
                        print(f"[TF VIZ] Skipped prediction: {exc}")
            for record in event_sensors.drain():
                kind = record["kind"]

                if kind == "collision":
                    collision_count += 1

                elif kind == "lane_invasion":
                    lane_invasion_count += 1

                else:
                    raise RuntimeError(
                        f"Unknown sensor event: {kind}"
                    )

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
            severe_accel, unexpected_throttle = (
                longitudinal_metrics.record_acceleration(
                    measured_accel_mps2=measured_accel,
                    requested_speed_mps=command.speed_mps,
                    actual_forward_speed_mps=speed_after_forward,
                    throttle=actual_control_after.throttle,
                    stable_speed_mps=STOP_STABLE_SPEED_MPS,
                )
            )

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
        # Build the final metrics report.
        final_location = vehicle.get_location()

        displacement_m = math.hypot(
            final_location.x - initial_location.x,
            final_location.y - initial_location.y,
        )

        obstacle_gap_m = (
            longitudinal_body_gap_m(vehicle, obstacle)
            if obstacle is not None
            else None
        )

        shadow_stats = None
        if OBSTACLE_SHADOW:
            shadow_stats = ShadowDecisionStats(
                obstacle_decision_names=obstacle_decision_names,
                obstacle_decision_counts=obstacle_decision_counts,
                stop_risk_names=stop_risk_names,
                stop_risk_counts=stop_risk_counts,
                first_brake_required_step=first_brake_required_step,
                first_planner_stop_step=first_planner_stop_step,
                dt_s=DT,
            )

        brake_stats = None
        if terminal_brake_active:
            brake_stats = TerminalBrakeStats(
                start_speed_mps=terminal_brake_start_speed,
                start_remaining_m=terminal_brake_start_remaining,
                distance_m=terminal_brake_start_location.distance(
                    final_location
                ),
                ticks=terminal_brake_ticks,
                min_accel_mps2=terminal_min_accel,
                severe_ticks=terminal_severe_ticks,
                positive_throttle_ticks=terminal_positive_throttle_ticks,
                stop_success=stop_success,
            )

        report = DriveReport(
            steering=steering_metrics.snapshot(
                steering_rate_radps=STEERING_RATE_RADPS,
                dt_s=DT,
            ),
            longitudinal=longitudinal_metrics.snapshot(
                stop_success=stop_success,
                stop_stable=stop_stable,
                max_stop_streak=max_stop_streak,
            ),
            route=RouteStats(
                distance_traveled_m=distance_traveled_m,
                planned_length_m=route_length_m(reference),
                collision_count=collision_count,
                lane_invasion_count=lane_invasion_count,
                displacement_m=displacement_m,
                obstacle_gap_m=obstacle_gap_m,
            ),
            shadow=shadow_stats,
            terminal_brake=brake_stats,
        )

        for line in format_drive_report(report):
            print(line)

        if stop_success:
            print(
                f"[VIEW] Tesla stopped. "
                f"Keeping the scene visible for "
                f"{STOP_DISPLAY_SECONDS:.0f} seconds...",
                flush=True
            )

            time.sleep(STOP_DISPLAY_SECONDS)

    finally:
        # Close shadow recorder
        if tf_shadow_recorder is not None:
            tf_shadow_recorder.close()
        if tf_live_process is not None:
            # Tell the worker that the manifest is complete. This does not
            # affect any tick of CARLA's driving loop.
            (tf_shadow_recorder.run_dir / "producer_done").touch()
            try:
                worker_rc = tf_live_process.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                tf_live_process.terminate()
                try:
                    worker_rc = tf_live_process.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    tf_live_process.kill()
                    worker_rc = tf_live_process.wait()
            print(
                f"[TF LIVE] worker exit={worker_rc}; "
                f"log={tf_shadow_recorder.run_dir / 'tf_live_worker.log'}"
            )
        if tf_live_log is not None:
            tf_live_log.close()
        # Close camera publisher
        if rgb_publisher is not None:
            rgb_publisher.close()

            print(
                f"[RGB STREAM] errors={rgb_publisher.errors}",
                flush=True,
            )
        # Close camera
        if front_camera is not None:
            last_frame = front_camera.buffer.latest()

            if last_frame is not None:
                print(
                    "[CAMERA] Last captured frame:",
                    last_frame.frame_id,
                )

            front_camera.close()
        # Close collision and lane sensors
        if event_sensors is not None:
            event_sensors.close()
        # Close lidar publisher
        if lidar_publisher is not None:
            lidar_publisher.close()
            print(
                f"[LIDAR STREAM] errors={lidar_publisher.errors}",
                flush=True,
            )
        # Close lidar
        if semantic_lidar is not None:
            semantic_lidar.close()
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


if __name__ == "__main__":
    main()
