import math
import os
from pathlib import Path
import subprocess
import time
import json
import sys
import carla
from collections import deque
from scripts.route_planning import (
    route_length_m,
    cross_track_distance_m, 
    find_urban_route,
)
from scripts.carla_runtime import (
    connect_or_launch_carla,
    update_spectator,
)
from scripts.sensor_manager import FrontCamera, SemanticLidar
from scripts.event_sensors import DrivingEventSensors
from scripts.transfuser_observation import (
    TransfuserShadowRecorder,
    tf_predicted_world_xy,
)

from scripts.vehicle_setup import read_vehicle_geometry
from scripts.dashboard_stream import (
    LatestLidarPublisher,
    LatestRGBPublisher,
)


CARLA_MAP = os.environ.get("CARLA_MAP", "Town10_Opt")
URBAN_SEED = int(os.environ.get("URBAN_SEED", "42"))
# Const
ROOT = Path(__file__).resolve().parents[1]
CARLA_XODR_PATH = os.environ.get("CARLA_XODR_PATH", "").strip()

DT = 0.05
SIMULATION_STEPS = int(
    os.environ.get("SIMULATION_STEPS", "12000")
)
EXTENDED_ROUTE_M = float(
    os.environ.get("EXTENDED_ROUTE_M", "700")
)
STOP_STABLE_SPEED_MPS = 0.05

PLAYBACK_SPEED = 1.0
STOP_DISPLAY_SECONDS = 8.0
LOG_VERBOSE = (
    os.environ.get("CARLA_LOG_LEVEL", "compact")
    == "verbose"
)
DASHBOARD = (
    os.environ.get("DASHBOARD", "0") == "1"
)
TF_SHADOW_LIVE = (DASHBOARD and os.environ.get("TF_SHADOW_LIVE", "0") == "1")
QWEN_SHADOW = (
    DASHBOARD
    and os.environ.get("QWEN_SHADOW", "0") == "1"
)
TF_DRAW_WAYPOINTS = (
    os.environ.get("TF_DRAW_WAYPOINTS", "0") == "1"
)

MAX_CTE_M = float(os.environ.get("MAX_CTE_M", 1.5))
TARGET_SPEED_MPS = float(
    os.environ.get("TARGET_SPEED_MPS", "2.5")
)
USE_REAR_AXLE = os.environ.get(
    "USE_REAR_AXLE", "0"
) == "1"

class PerceptionPipeline:
    def __init__(self, world, vehicle, reference, run_dir, *, dt_s, rear_axle_offset_m, enable_tf=False):
        self.world = world
        self.vehicle = vehicle
        self.run_dir = Path(run_dir)

        self.front_camera = None
        self.semantic_lidar = None
        self.rgb_publisher = None
        self.lidar_publisher = None
        self.tf_recorder = None

        self.last_rgb_frame = -1
        self.last_lidar_frame = -1

        self.pending_tf = deque(maxlen=64)
        self.closed = False

        self.run_dir.mkdir(
            parents=True, exist_ok=True
        )
        try:
            self.front_camera = FrontCamera(
                world, vehicle, max_frames=64
            )

            self.semantic_lidar = SemanticLidar(
                world, vehicle, max_frames=4
            )

            self.rgb_publisher = LatestRGBPublisher(
                self.run_dir / "latest_rgb.bin"
            )

            self.lidar_publisher = LatestLidarPublisher(
                self.run_dir / "latest_lidar.bin"
            )

            if enable_tf:
                self.tf_recorder = TransfuserShadowRecorder(
                    run_dir=self.run_dir,
                    reference_route=reference,
                    start_frame_id=world.get_snapshot().frame,
                    sim_dt_s=dt_s,
                    sample_every_frames=10,
                    past_offset_frames=20,
                    rear_axle_offset_m=rear_axle_offset_m,
                )

        except Exception:
            self.close()
            raise

        print(
            f"[PERCEPTION] Ready: {self.run_dir}",
            flush=True,
        )

    def publish(self, snapshot):
        frame_id = snapshot.frame

        rgb = self.front_camera.buffer.latest()
        lidar = self.semantic_lidar.buffer.latest()

        if rgb is not None:
            if self.last_rgb_frame < rgb.frame_id <= frame_id:
                if self.rgb_publisher.publish(rgb):
                    self.last_rgb_frame = rgb.frame_id

        if lidar is not None:
            if self.last_lidar_frame < lidar.frame_id <= frame_id:
                if self.lidar_publisher.publish(lidar):
                    self.last_lidar_frame = lidar.frame_id

        if self.tf_recorder is None:
            return

        if self.tf_recorder.due(frame_id):
            state = snapshot.find(self.vehicle.id)

            if state is not None:
                pose = state.get_transform()
                velocity = state.get_velocity()

                self.pending_tf.append({
                    "frame_id": frame_id,
                    "timestamp_s":
                        snapshot.timestamp.elapsed_seconds,
                    "actor_x_m": pose.location.x,
                    "actor_y_m": pose.location.y,
                    "yaw_deg": pose.rotation.yaw,
                    "speed_mps": math.hypot(
                        velocity.x,
                        velocity.y,
                    ),
                })

        if rgb is None:
            return

        while self.pending_tf:
            observation = self.pending_tf[0]

            if observation["frame_id"] > rgb.frame_id:
                break

            self.pending_tf.popleft()

            status = self.tf_recorder.capture(
                buffer=self.front_camera.buffer,
                timeout_s=0.0,
                **observation,
            )

            if status != "queued" and LOG_VERBOSE:
                print(f"[TF SHADOW] {status}")

    def close(self):
        if self.closed:
            return

        self.closed = True

        resources = (
            self.tf_recorder,
            self.rgb_publisher,
            self.lidar_publisher,
            self.front_camera,
            self.semantic_lidar,
        )

        for resource in resources:
            if resource is not None:
                try:
                    resource.close()
                except Exception as exc:
                    print(
                        f"[PERCEPTION CLEANUP] {exc}",
                        flush=True,
                    )

        (self.run_dir / "producer_done").touch()

        print("[PERCEPTION] Finished", flush=True)

def main():
    client = connect_or_launch_carla()

    if CARLA_XODR_PATH:
        xodr_path = Path(CARLA_XODR_PATH).expanduser()
        if not xodr_path.is_absolute():
            xodr_path = ROOT / xodr_path
        if not xodr_path.is_file():
            raise FileNotFoundError(xodr_path)
        client.set_timeout(60.0)
        parameters = carla.OpendriveGenerationParameters(
            vertex_distance=2.0,
            max_road_length=50.0,
            wall_height=0.0,
            additional_width=0.6,
            smooth_junctions=True,
            enable_mesh_visibility=True,
        )
        world = client.generate_opendrive_world(
            xodr_path.read_text(encoding="utf-8"),
            parameters,
            reset_settings=True,
        )
        print(
            f"[CARLA MAP] OpenDRIVE: {xodr_path.name}",
            flush=True,
        )
    else:    
        world = client.load_world(
            CARLA_MAP,
            reset_settings=True,
            map_layers=carla.MapLayer.NONE
            # (
            #     carla.MapLayer.Buildings
            #     | carla.MapLayer.StreetLights
            # ),
        )
        print(
            f"[CARLA MAP] Built-in: {CARLA_MAP}",
            flush=True,
        )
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

    perception = None
    event_sensors = None

    collision_count = 0
    lane_invasion_count = 0

    tf_live_process = None
    tf_live_log = None
    run_dir = None
    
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

        # Select one validated urban route.
        spawn, reference, urban_trace = find_urban_route(
            map_obj,
            TARGET_SPEED_MPS,
            target_m=EXTENDED_ROUTE_M,
            seed=URBAN_SEED,
        )

        vehicle = world.try_spawn_actor(
            blueprint,
            spawn,
        )

        if vehicle is None:
            raise RuntimeError(
                "Selected urban-route spawn is occupied"
            )

        print(
            f"[URBAN ROUTE] "
            f"length={route_length_m(reference):.1f}m "
            f"waypoints={len(reference)} "
            f"seed={URBAN_SEED}",
            flush=True,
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

        # # Init camera
        # if DASHBOARD:
        #     front_camera = FrontCamera(
        #         world,
        #         vehicle,
        #         max_frames=64,
        #     )
        #     print("[CAMERA] Persistent front camera attached")
        #     semantic_lidar = SemanticLidar(
        #         world,
        #         vehicle,
        #         max_frames=4,
        #     )
        #     print("[LIDAR] Semantic LiDAR attached", flush=True)

        world.tick()
        geometry = read_vehicle_geometry(
            vehicle,
            use_rear_axle=USE_REAR_AXLE,
        )

        rear_axle_offset_m = geometry.rear_axle_offset_m
        tracking_offset_m = geometry.tracking_offset_m

        # CARLA PID is the only normal driving controller.
        from scripts.carla_pid_backend import CarlaPidBackend

        if not urban_trace:
            raise RuntimeError(
                "CARLA PID requires a valid urban route trace"
            )

        pid_backend = CarlaPidBackend(
            vehicle=vehicle,
            map_obj=map_obj,
            route_trace=urban_trace,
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
        arrival_streak = 0

        ENDPOINT_TOLERANCE_M = 5.0
        ARRIVAL_CONFIRM_TICKS = 5

        distance_traveled_m = 0.0
        route_progress_idx = 0     
        for (a, _), (b, _) in zip(
            urban_trace, urban_trace[1:]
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

        print("[URBAN ROUTE] Reference drawn in CARLA")

        # One run directory for the entire perception pipeline.
        if DASHBOARD:
            run_name = f"run_{int(time.time() * 1000)}_{os.getpid()}"

            run_dir = (
                ROOT / "outputs" / "transfuser_shadow" / run_name
            )
            run_dir.mkdir(parents=True, exist_ok=False)

            print(f"[RUN DIR] {run_dir}", flush=True)

            perception = PerceptionPipeline(
                world=world,
                vehicle=vehicle,
                reference=reference,
                run_dir=run_dir,
                dt_s=DT,
                rear_axle_offset_m=rear_axle_offset_m,
                enable_tf=TF_SHADOW_LIVE,
            )

            # TransFuser: recording and live inference belong together.
            if TF_SHADOW_LIVE:
                # tf_shadow_recorder = TransfuserShadowRecorder(
                #     run_dir=run_dir,
                #     reference_route=reference,
                #     start_frame_id=world.get_snapshot().frame,
                #     sim_dt_s=DT,
                #     sample_every_frames=10,
                #     past_offset_frames=20,
                #     rear_axle_offset_m=rear_axle_offset_m,
                # )

                raw_checkpoint = os.environ.get("TF_CHECKPOINT")

                if not raw_checkpoint:
                    raise ValueError(
                        "TF_SHADOW_LIVE requires TF_CHECKPOINT"
                    )

                checkpoint = Path(raw_checkpoint).expanduser()

                if not checkpoint.is_absolute():
                    checkpoint = ROOT / checkpoint

                if not checkpoint.is_file():
                    raise FileNotFoundError(checkpoint)

                log_path = run_dir / "tf_live_worker.log"
                tf_live_log = log_path.open(
                    "w",
                    encoding="utf-8",
                )

                tf_live_process = subprocess.Popen(
                    [
                        sys.executable,
                        "-u",
                        "-m",
                        "scripts.transfuser_live_shadow",
                        "--run-dir",
                        str(run_dir),
                        "--checkpoint",
                        str(checkpoint.resolve()),
                        "--device",
                        "cuda",
                        "--follow",
                    ],
                    cwd=ROOT,
                    stdout=tf_live_log,
                    stderr=subprocess.STDOUT,
                )

                print(
                    f"[TF LIVE] GPU worker launched; log={log_path}",
                    flush=True,
                )

            # Qwen worker is currently launched by the external run.sh.
            if QWEN_SHADOW:
                ready_path = run_dir / "qwen_ready"
                deadline = time.monotonic() + 90.0

                print(
                    "[QWEN] Waiting for worker readiness",
                    flush=True,
                )

                while not ready_path.is_file():
                    if time.monotonic() >= deadline:
                        raise TimeoutError(
                            "Qwen worker startup timed out"
                        )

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
            driven_frame = world.tick()
            if perception is not None:
                perception.publish(world.get_snapshot())
            # Draw only the upcoming urban reference route.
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
            # if (
            #     tf_shadow_recorder is not None
            #     and tf_shadow_recorder.due(driven_frame)
            # ):
            #     snapshot = world.get_snapshot()

            #     if snapshot.frame != driven_frame:
            #         print("[TF SHADOW] Skipped: frame mismatch")
            #     else:
            #         ego_pose = vehicle.get_transform()
            #         ego_velocity = vehicle.get_velocity()

            #         status = tf_shadow_recorder.capture(
            #             buffer=front_camera.buffer,
            #             frame_id=driven_frame,
            #             timestamp_s=snapshot.timestamp.elapsed_seconds,
            #             actor_x_m=ego_pose.location.x,
            #             actor_y_m=ego_pose.location.y,
            #             yaw_deg=ego_pose.rotation.yaw,
            #             speed_mps=math.hypot(
            #                 ego_velocity.x,
            #                 ego_velocity.y,
            #             ),
            #         )
            #         if status != "queued" and (LOG_VERBOSE or step % 100 == 0):
            #             print(
            #                 f"[TF SHADOW] frame={driven_frame} "
            #                 f"status={status}"
            #             )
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

            distance_traveled_m += math.hypot(
                new_location.x - transform.location.x,
                new_location.y - transform.location.y,
            )
            # CARLA PID telemetry: command from this tick,
            # vehicle measurements after world.tick().
            if step % 50 == 0:
                observed_velocity = vehicle.get_velocity()

                actual_speed_mps = math.hypot(
                    observed_velocity.x,
                    observed_velocity.y,
                )

                print(
                    f"[DRIVE] "
                    f"step={step} "
                    f"frame={driven_frame} "
                    f"speed={actual_speed_mps:.2f}m/s "
                    f"target={TARGET_SPEED_MPS:.2f}m/s "
                    f"cte_pre_tick={cte:.3f}m "
                    f"distance={distance_traveled_m:.2f}m "
                    f"cmd_throttle={control.throttle:.3f} "
                    f"cmd_brake={control.brake:.3f} "
                    f"cmd_steer={control.steer:.3f}",
                    flush=True,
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
            # Confirm route completion without overriding CARLA PID.
            goal = urban_trace[-1][0].transform.location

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

            if arrival_streak >= ARRIVAL_CONFIRM_TICKS:
                stop_success = True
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
        if perception is not None:
            perception.close()

        # 5. Allow the TransFuser worker to finish.
        if tf_live_process is not None:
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
                f"log={run_dir / 'tf_live_worker.log'}",
                flush=True,
            )

        if tf_live_log is not None:
            tf_live_log.close()

        
        # # Close camera
        # if front_camera is not None:
        #     last_frame = front_camera.buffer.latest()

        #     if last_frame is not None:
        #         print(
        #             "[CAMERA] Last captured frame:",
        #             last_frame.frame_id,
        #         )

        #     front_camera.close()
        # # Close collision and lane sensors
        # if event_sensors is not None:
        #     event_sensors.close()
        # # Close lidar
        # if semantic_lidar is not None:
        #     semantic_lidar.close()
        # Destroy vehicle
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
        
        print("Vehicle cleaned up; world settings restored.")

def run_scenario_mode():
    connect_or_launch_carla()

    scenario_root = Path(
        os.environ.get(
            "SCENARIO_RUNNER_ROOT",
            str(ROOT.parent / "scenario_runner"),
        )
    ).resolve()

    run_dir = Path(
        os.environ["SCENARIO_RUN_DIR"]
    ).resolve()

    run_dir.mkdir(parents=True, exist_ok=True)

    command = [
        sys.executable,
        "-X", "faulthandler",
        "-u",
        str(scenario_root / "scenario_runner.py"),
        "--host", os.environ.get("CARLA_HOST", "127.0.0.1"),
        "--route", "srunner/data/routes_town10.xml",
        "--route-id", "0",
        "--agent", str(ROOT / "scripts/scenario_pid_agent.py"),
        "--sync",
        "--frameRate", "20",
        "--trafficManagerSeed", "42",
        "--timeout", "60",
        "--output",
        "--file",
        "--json",
        "--outputDir", str(run_dir),
    ]

    env = os.environ.copy()

    env["SCENARIO_RUN_DIR"] = str(run_dir)

    env["PYTHONPATH"] = os.pathsep.join([
        str(ROOT),
        str(scenario_root),
        env.get("PYTHONPATH", ""),
    ])

    result = subprocess.run(
        command,
        cwd=scenario_root,
        env=env,
    )

    print(f"[SCENARIO RUNNER] exit={result.returncode}")

    return result.returncode

if __name__ == "__main__":
    mode = os.environ.get("DRIVE_MODE", "standalone")

    if mode == "scenario":
        sys.exit(run_scenario_mode())

    elif mode == "standalone":
        main()

    else:
        raise ValueError(f"Unknown drive mode: {mode}")
