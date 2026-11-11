"""Python interface to the existing C++ CARLA bridge."""

import ctypes as ct
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LIBRARY = ROOT / "build" / "libvlm_carla_bridge.so"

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

def load_cpp_bridge(library_path: Path):
    if not library_path.exists():
        raise FileNotFoundError(
            f"Build the C++ bridge first: {library_path}"
        )

    library = ct.CDLL(str(library_path))

    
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

    return library

def run_cpp_control_step(
    library,
    observation: Observation,
    route,
    config: Config,
    *,
    obstacle_shadow: bool = False,
    obstacles=None,
):
    """Call one C++ controller entry point; never control CARLA."""

    command = Command()
    obstacle_decision_code = ct.c_int(0)
    stop_risk = StopRisk()

    if obstacle_shadow:
        if obstacles is None:
            raise ValueError("Shadow mode requires an obstacle array")

        status = library.vlm_carla_control_step_with_obstacle_decision_and_risk(
            ct.byref(observation),
            route,
            len(route),
            ct.byref(config),
            obstacles,
            len(obstacles),
            ct.byref(command),
            ct.byref(obstacle_decision_code),
            ct.byref(stop_risk),
        )
    else:
        status = library.vlm_carla_control_step(
            ct.byref(observation),
            route,
            len(route),
            ct.byref(config),
            ct.byref(command),
        )

    return status, command, obstacle_decision_code, stop_risk
