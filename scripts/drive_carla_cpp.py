
import ctypes as ct
import math
import os
from pathlib import Path
import subprocess
import time

import carla


ROOT = Path(__file__).resolve().parents[1]
LIBRARY = ROOT / "build" / "libvlm_carla_bridge.so"

DT = 0.05
SIMULATION_STEPS = 500
TARGET_SPEED_MPS = 2.5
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
FIXED_STOP_ACCEL_LIMIT_MPS2 = 2.0

STEERING_RATE_RADPS = 0.4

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


def build_reference(start, speed_mps):
    """Build a short lane-following reference, avoiding junctions."""
    location = start.transform.location

    route = [
        (location.x, location.y, speed_mps)
    ]
    current = start

    for i in range(25):
        next_waypoints = current.next(2.0)

        if len(next_waypoints) != 1:
            break

        next_wp = next_waypoints[0]

        if next_wp.is_junction:
            print(f"Junction detected at iteration {i}")
            print(f"Next waypoint {len(next_waypoints)}")
            break

        current = next_wp
        location = current.transform.location

        route.append(
            (location.x, location.y, speed_mps)
        )

    return route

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


def main():
    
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

    library = ct.CDLL(str(LIBRARY))

    library.vlm_carla_control_step.argtypes = [
        ct.POINTER(Observation),
        ct.POINTER(Waypoint),
        ct.c_size_t,
        ct.POINTER(Config),
        ct.POINTER(Command),
    ]
    library.vlm_carla_control_step.restype = ct.c_int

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
    )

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

        for spawn in map_obj.get_spawn_points():
            start_wp = map_obj.get_waypoint(
                spawn.location,
                project_to_road=True,
                lane_type=carla.LaneType.Driving
            )

            if start_wp is None:
                continue

            proposed_route = build_reference(
                start_wp, TARGET_SPEED_MPS
            )

            if len(proposed_route) < 12:
                continue

            vehicle = world.try_spawn_actor(
                blueprint, spawn
            )

            if vehicle is not None:
                reference = proposed_route
                break

        if vehicle is None:
            raise RuntimeError(
                "No suitable free spawn point found"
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

        RouteArray = Waypoint * len(reference)
        route = RouteArray(
            *[Waypoint(*item) for item in reference]
        )

        config = Config(
            0.0,   # Temporary actor-origin reference
            2.8,   # Approximate wheelbase
            0.6,   # Steering limit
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

        for step in range(SIMULATION_STEPS):
            transform = vehicle.get_transform()
            velocity = vehicle.get_velocity()
            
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

            if step < 12:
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

            status = library.vlm_carla_control_step(
                ct.byref(observation),
                route,
                len(reference),
                ct.byref(config),
                ct.byref(command)
            )

            if status != 0:
                print(
                    f"Controller stopped at step {step}, "
                    f"status={status}"
                )
                break

            
            # The C++ metrics and the speed observation
            # now correspond to the SAME simulator frame.
            observed_speed = math.hypot(
                velocity.x, velocity.y
            )

            if observed_speed >= 0.5:
                vehicle_moved = True

            
            if should_capture_stop(
                vehicle_moved,
                observed_speed,
                command.remaining_distance_m,
                command.speed_mps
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
                step % 10 == 0
                or longitudinal_status
                    != previous_longitudinal_status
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

            if step % 10 == 0:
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

            if step % 10 == 0:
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

            if step % 10 == 0:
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
            vehicle.apply_ackermann_control(
                carla.VehicleAckermannControl(
                    steer=command.steer_rad_right,
                    steer_speed=command.steer_speed_radps,
                    speed=command.speed_mps,
                    acceleration=ackermann_acceleration,
                    jerk=0.0
                )
            )

            world.tick()
            # P2.3C: Pace simulation for visual inspection.
            # Simulation time stays fixed at DT = 0.05 s.
            update_spectator(world, vehicle)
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
            report_longitudinal = (
                step % 10 == 0
                or step >= 215
                or abs(measured_accel) > 6.0
            )

            if report_longitudinal:
                print(
                    f"[LONG PHYS] step={step:03d} "
                    f"dt={simulation_dt:.3f} "
                    f"v_before={forward_speed:+.3f} "
                    f"v_after={speed_after_forward:+.3f} "
                    f"dvdt={measured_accel:+.3f} "
                    f"carla_accel="
                    f"{acceleration_carla_forward:+.3f} "
                    f"target_speed={command.speed_mps:.3f} "
                    f"ack_accel_limit="
                    f"{abs(ackermann_acceleration):.3f} "
                    f"throttle={actual_control_after.throttle:.3f} "
                    f"brake={actual_control_after.brake:.3f}"
                )
            if not math.isfinite(measured_accel):
                raise RuntimeError(
                    "Nonfinite measured vehicle acceleration"
                )
            
            if abs(measured_accel) > 6.0:
                severe_accel_ticks += 1

            if (
                command.speed_mps <= STOP_STABLE_SPEED_MPS
                and abs(speed_after_forward) > 0.2
                and actual_control_after.throttle > 0.1
            ):
                zero_target_throttle_ticks += 1

            min_measured_accel = min(
                min_measured_accel, measured_accel
            )

            max_measured_accel = max(
                max_measured_accel, measured_accel
            )

            measured_accel_count += 1
            actual_speed = math.hypot(velocity_after.x, velocity_after.y)
            
            if step % 10 == 0:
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


        if measured_accel_count:
            print(
                "[METRICS] Measured acceleration range: "
                f"{min_measured_accel:+.3f} to "
                f"{max_measured_accel:+.3f} m/s^2"
            )


        # Existing code continues here.
        final_location = vehicle.get_location()

        displacement = math.hypot(
            final_location.x - initial_location.x,
            final_location.y - initial_location.y
        )
        displacement = math.hypot(
            final_location.x - initial_location.x,
            final_location.y - initial_location.y
        )

        print(f"Vehicle displacement: {displacement:.2f} m")
        if stop_success:
            print(
                f"[VIEW] Tesla stopped. "
                f"Keeping the scene visible for "
                f"{STOP_DISPLAY_SECONDS:.0f} seconds...",
                flush=True
            )

            time.sleep(STOP_DISPLAY_SECONDS)

    finally:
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
