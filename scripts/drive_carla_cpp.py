
# import ctypes as ct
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
    cross_track_distance_m, 
    build_reference,
    find_turn_demo_route,
    find_urban_route,
)
from scripts.carla_runtime import (
    connect_or_launch_carla,
    update_spectator,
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

# from scripts.drive_metrics import (
#     DriveReport,
#     SteeringStats,
#     LongitudinalStats,
#     RouteStats,
#     ShadowDecisionStats,
#     format_drive_report,
#     longitudinal_body_gap_m,
#     SteeringMetricsAccumulator,
#     LongitudinalMetricsAccumulator,
# )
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

DT = 0.05
SIMULATION_STEPS = int(
    os.environ.get("SIMULATION_STEPS", "500")
)
EXTENDED_ROUTE_M = float(
    os.environ.get("EXTENDED_ROUTE_M", "0")
)
STOP_STABLE_SPEED_MPS = 0.05

PLAYBACK_SPEED = 1.0
STOP_DISPLAY_SECONDS = 8.0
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



TARGET_SPEED_MPS = float(
    os.environ.get("TARGET_SPEED_MPS", "2.5")
)
USE_REAR_AXLE = os.environ.get(
    "USE_REAR_AXLE", "0"
) == "1"

DASHBOARD = (
    os.environ.get("DASHBOARD", "0") == "1"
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
        
        geometry = read_vehicle_geometry(
            vehicle,
            use_rear_axle=USE_REAR_AXLE,
        )

        rear_axle_offset_m = geometry.rear_axle_offset_m
        tracking_offset_m = geometry.tracking_offset_m

        # CARLA PID is the only normal driving controller.
        from scripts.carla_pid_backend import CarlaPidBackend

        if turn_trace is None:
            raise RuntimeError(
                "CARLA PID requires a GlobalRoutePlanner trace"
            )

        pid_backend = CarlaPidBackend(
            vehicle=vehicle,
            map_obj=map_obj,
            route_trace=turn_trace,
            dt_s=DT,
            cruise_speed_mps=TARGET_SPEED_MPS,
        )

        print(
            f"[CONTROL BACKEND] carla_pid "
            f"cruise={TARGET_SPEED_MPS:.2f}m/s",
            flush=True,
        )

        initial_location = vehicle.get_location()

        print("Vehicle:", vehicle.id)
        print("Route waypoints:", len(reference))
        print("[VIEW] Switch to the CARLA window.")
        # Route completion monitoring only.
        # CARLA PID remains responsible for braking.
        stop_success = False
        stop_stable = False
        arrival_streak = 0
        max_stop_streak = 0

        ENDPOINT_TOLERANCE_M = 5.0
        ARRIVAL_CONFIRM_TICKS = 5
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
            
            # Track ego progress along the existing reference.
            # This no longer constructs C++ waypoint arrays.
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

            route_progress_idx = min(
                range(route_progress_idx, last_candidate),
                key=lambda i: (
                    (reference[i][0] - tracking_x) ** 2
                    + (reference[i][1] - tracking_y) ** 2
                ),
            )

            if step % 100 == 0:
                print(
                    f"[ROUTE PROGRESS] "
                    f"step={step} "
                    f"index={route_progress_idx}",
                    flush=True,
                )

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
            # Independent route-deviation monitor.
            window_start = max(0, route_progress_idx - 5)
            window_end = min(len(reference), route_progress_idx + 30)

            cte = cross_track_distance_m(
                reference[window_start:window_end],
                tracking_x,
                tracking_y,
            )

            if step % 100 == 0:
                print(
                    f"[PID TRACKING] "
                    f"step={step} "
                    f"cte={cte:.3f}m",
                    flush=True,
                )

            if cte > MAX_CTE_M:
                print(
                    f"[OFF_ROUTE_ABORT] "
                    f"step={step} "
                    f"cte={cte:.3f}m "
                    f"limit={MAX_CTE_M:.3f}m",
                    flush=True,
                )

                emergency_control = pid_backend.run_step(
                    0.0,
                    emergency_stop=True,
                )
                vehicle.apply_control(emergency_control)
                world.tick()
                break
            # CARLA PID: normal driving actuator
            control = pid_backend.run_step(TARGET_SPEED_MPS)

            vehicle.apply_control(control)

            if step % 50 == 0:
                print(
                    f"[CARLA PID] "
                    f"step={step} "
                    f"target={TARGET_SPEED_MPS:.2f}m/s "
                    f"throttle={control.throttle:.3f} "
                    f"brake={control.brake:.3f} "
                    f"steer={control.steer:.3f}",
                    flush=True,
                )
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
                    f"x={location.x:.2f} "
                    f"y={location.y:.2f}"
                )
                print("\n")
                print(
                    f"[LONG RESPONSE] step={step:03d} "
                    f"accel_measured={measured_accel:+.3f} "
                    f"accel_commanded="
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
            # Confirm route completion without overriding CARLA PID.
            goal = turn_trace[-1][0].transform.location

            goal_error_m = math.hypot(
                new_location.x - goal.x,
                new_location.y - goal.y,
            )

            velocity_now = vehicle.get_velocity()

            speed_now_mps = math.hypot(
                velocity_now.x,
                velocity_now.y,
            )

            arrived = (
                pid_backend.done
                and goal_error_m <= ENDPOINT_TOLERANCE_M
                and speed_now_mps < STOP_STABLE_SPEED_MPS
            )

            arrival_streak = arrival_streak + 1 if arrived else 0

            max_stop_streak = max(
                max_stop_streak,
                arrival_streak,
            )

            if arrival_streak >= ARRIVAL_CONFIRM_TICKS:
                stop_success = True
                stop_stable = True

                print(
                    f"[URBAN ROUTE COMPLETE] "
                    f"step={step} "
                    f"distance={distance_traveled_m:.1f}m "
                    f"goal_error={goal_error_m:.2f}m "
                    f"speed={speed_now_mps:.3f}m/s",
                    flush=True,
                )
                break
        # Build the final metrics report.
        final_location = vehicle.get_location()

        displacement_m = math.hypot(
            final_location.x - initial_location.x,
            final_location.y - initial_location.y,
        )
        print(
            "[ROUTE METRICS] "
            f"distance_traveled={distance_traveled_m:.2f}m "
            f"planned_length={route_length_m(reference):.2f}m "
            f"net_displacement={displacement_m:.2f}m "
            f"collision_events={collision_count} "
            f"lane_invasion_events={lane_invasion_count} "
            f"reached_goal={stop_success}",
            flush=True,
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
