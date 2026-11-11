from __future__ import annotations

from dataclasses import dataclass, field
from math import sqrt, isfinite
from typing import Mapping, Sequence

@dataclass(frozen=True)
class SteeringStats:
    cross_track_errors: Sequence[float]
    max_command_step_rad: float
    sum_command_step_squared: float
    command_step_count: int
    max_wheel_step_rad: float
    max_command_feedback_error_rad: float
    control_source_switches: int
    steering_rate_radps: float
    dt_s: float
    planner_applied_steps: int
    controller_steps: int

@dataclass(frozen=True)
class LongitudinalStats:
    stop_success: bool
    longitudinal_counts: Sequence[int]
    stop_stable: bool
    max_stop_streak: int
    severe_accel_ticks: int
    zero_target_throttle_ticks: int
    fsm_transitions: int
    fsm_restricted_ticks: int
    fsm_premature_zero_ticks: int
    fsm_max_speed_reduction: float
    fsm_errors: int
    measured_accel_count: int
    min_measured_accel: float
    max_measured_accel: float

@dataclass(frozen=True)
class RouteStats:
    distance_traveled_m: float
    planned_length_m: float
    collision_count: int
    lane_invasion_count: int
    displacement_m: float
    obstacle_gap_m: float | None = None

@dataclass(frozen=True)
class ShadowDecisionStats:
    obstacle_decision_names: Mapping[int, str]
    obstacle_decision_counts: Mapping[int, int]
    stop_risk_names: Mapping[int, str]
    stop_risk_counts: Mapping[int, int]
    first_brake_required_step: int | None
    first_planner_stop_step: int | None
    dt_s: float

@dataclass(frozen=True)
class TerminalBrakeStats:
    start_speed_mps: float
    start_remaining_m: float
    distance_m: float
    ticks: int
    min_accel_mps2: float
    severe_ticks: int
    positive_throttle_ticks: int
    stop_success: bool

@dataclass(frozen=True)
class DriveReport:
    steering: SteeringStats
    longitudinal: LongitudinalStats
    route: RouteStats
    shadow: ShadowDecisionStats | None = None
    terminal_brake: TerminalBrakeStats | None = None

@dataclass
class SteeringMetricsAccumulator:
    """Collect steering diagnostics without controlling the vehicle."""

    cross_track_errors: list[float] = field(default_factory=list)
    previous_command_steer: float | None = None
    previous_wheel_steer: float | None = None
    previous_control_source: str | None = None

    max_command_step_rad: float = 0.0
    max_wheel_step_rad: float = 0.0
    max_command_feedback_error_rad: float = 0.0
    sum_command_step_squared: float = 0.0
    command_step_count: int = 0
    control_source_switches: int = 0
    planner_applied_steps: int = 0
    controller_steps: int = 0

    def record_steering(self, command_steer_rad: float, wheel_steer_rad: float, planner_applied: bool,) -> float:
        """Record one controller evaluation; return command-feedback error."""
        error = abs(command_steer_rad - wheel_steer_rad)
        self.max_command_feedback_error_rad = max(
            self.max_command_feedback_error_rad, error
        )

        if self.previous_command_steer is not None:
            delta = command_steer_rad - self.previous_command_steer
            self.max_command_step_rad = max(
                self.max_command_step_rad, abs(delta)
            )
            self.sum_command_step_squared += delta * delta
            self.command_step_count += 1

        if self.previous_wheel_steer is not None:
            wheel_delta = wheel_steer_rad - self.previous_wheel_steer
            self.max_wheel_step_rad = max(
                self.max_wheel_step_rad, abs(wheel_delta)
            )

        source = "PLANNER" if planner_applied else "PURE_PURSUIT"
        if (
            self.previous_control_source is not None
            and source != self.previous_control_source
        ):
            self.control_source_switches += 1

        self.previous_command_steer = command_steer_rad
        self.previous_wheel_steer = wheel_steer_rad
        self.previous_control_source = source
        self.controller_steps += 1
        if planner_applied:
            self.planner_applied_steps += 1

        return error

    def record_cte(self, cross_track_error_m: float) -> None:
        self.cross_track_errors.append(cross_track_error_m)

    def snapshot(self, *, steering_rate_radps: float, dt_s: float) -> SteeringStats:
        """Return a report snapshot unaffected by later measurements."""
        return SteeringStats(
            cross_track_errors=tuple(self.cross_track_errors),
            max_command_step_rad=self.max_command_step_rad,
            sum_command_step_squared=self.sum_command_step_squared,
            command_step_count=self.command_step_count,
            max_wheel_step_rad=self.max_wheel_step_rad,
            max_command_feedback_error_rad=(
                self.max_command_feedback_error_rad
            ),
            control_source_switches=self.control_source_switches,
            steering_rate_radps=steering_rate_radps,
            dt_s=dt_s,
            planner_applied_steps=self.planner_applied_steps,
            controller_steps=self.controller_steps,
        )

def longitudinal_body_gap_m(ego, obstacle) ->float:
    """Front to rear body gap"""
    ego_transform = ego.get_transform()
    obstacle_transform = obstacle.get_transform()
    forward = ego_transform.get_forward_vector()
    ego_vertices = ego.bounding_box.get_world_vertices(ego_transform)
    obstacle_vertices = obstacle.bounding_box.get_world_vertices(obstacle_transform)

    def project(point):
        return point.x * forward.x + point.y * forward.y
    ego_front = max(project(v) for v in ego_vertices)
    obstacle_rear = min(project(v) for v in obstacle_vertices)
    return obstacle_rear - ego_front

def format_drive_report(report: DriveReport)->list[str]:
    lines: list[str] = []
    s = report.steering
    lon = report.longitudinal
    route = report.route

    if report.shadow is not None:
        shadow = report.shadow
        summary = " ".join(
            f"{name}={shadow.obstacle_decision_counts[code]}"
            for code, name in shadow.obstacle_decision_names.items()
        )
        lines.append(f"[OBSTACLE DECISION METRICS] {summary}")
        risk_summary = " ".join(
            f"{name}={shadow.stop_risk_counts[code]}"
            for code, name in shadow.stop_risk_names.items()
        )
        lines.append(f"[STOP RISK METRICS] {risk_summary}")
        if (
            shadow.first_brake_required_step is not None
            and shadow.first_planner_stop_step is not None
        ):
            lead_time_s = (
                shadow.first_planner_stop_step - shadow.first_brake_required_step
            ) * shadow.dt_s
            lines.append(
                "[EARLY DETECTION] "
                f"risk_step={shadow.first_brake_required_step} "
                f"planner_stop_step={shadow.first_planner_stop_step} "
                f"lead_time={lead_time_s:.2f}s"
            )
        else:
            lines.append(
                "[EARLY DETECTION] Comparison unavailable: "
                "one or both transitions did not occur"
            )

    if s.cross_track_errors:
        rmse = sqrt(sum(e * e for e in s.cross_track_errors) / len(s.cross_track_errors))
        max_error = max(abs(e) for e in s.cross_track_errors)
        lines.append(f"[METRICS] CTE RMSE: {rmse:.3f} m")
        lines.append(f"[METRICS] Max |CTE|: {max_error:.3f} m")

    rms_command_step_rad = sqrt(s.sum_command_step_squared / max(1, s.command_step_count))
    lines.extend([
        f"[METRICS] Max command step: {s.max_command_step_rad:.5f} rad",
        f"[METRICS] RMS command step: {rms_command_step_rad:.5f} rad",
        f"[METRICS] Max physical wheel step: {s.max_wheel_step_rad:.5f} rad",
        f"[METRICS] Max command-feedback difference: {s.max_command_feedback_error_rad:.5f} rad",
        f"[METRICS] Controller-source switches: {s.control_source_switches}",
        f"[METRICS] Configured per-tick rate bound: {s.steering_rate_radps * s.dt_s:.5f} rad",
        f"[METRICS] Controlled stop: {lon.stop_success}",
        f"[METRICS] Planner steering applied: {s.planner_applied_steps}/{s.controller_steps} steps",
    ])

    if len(lon.longitudinal_counts) != 5:
        raise ValueError("Expected five longitudinal decision counters")
    counts = lon.longitudinal_counts
    lines.append(
        "[METRICS] Longitudinal decisions "
        f"not_evaluated={counts[0]} "
        f"accepted={counts[1]} "
        f"rejected={counts[2]} "
        f"no_candidate={counts[3]} "
        f"error={counts[4]}"
    )
    lines.extend([
        f"[METRICS] Stable stop: {lon.stop_stable}",
        f"[METRICS] Longest stop streak: {lon.max_stop_streak} ticks",
        f"[METRICS] Severe acceleration ticks: {lon.severe_accel_ticks}",
        f"[METRICS] Throttle while target zero: {lon.zero_target_throttle_ticks} ticks",
        "[FSM METRICS] "
        f"transitions={lon.fsm_transitions} "
        f"restricted_ticks={lon.fsm_restricted_ticks} "
        f"premature_zero_ticks={lon.fsm_premature_zero_ticks} "
        f"max_speed_reduction={lon.fsm_max_speed_reduction:.3f} "
        f"errors={lon.fsm_errors}",
    ])

    if lon.measured_accel_count:
        lines.append(
            "[METRICS] Measured acceleration range: "
            f"{lon.min_measured_accel:+.3f} to {lon.max_measured_accel:+.3f} m/s^2"
        )
    lines.extend([
        "[ROUTE METRICS] "
        f"distance_traveled={route.distance_traveled_m:.2f}m "
        f"planned_length={route.planned_length_m:.2f}m",
        "[PID SAFETY SUMMARY] "
        f"collision events={route.collision_count} "
        f"lane invasion events={route.lane_invasion_count}",
    ])

    if report.terminal_brake is not None:
        brake = report.terminal_brake
        lines.append(
            "[BRAKE SUMMARY] "
            f"start_speed={brake.start_speed_mps:.3f} "
            f"start_remaining={brake.start_remaining_m:.3f} "
            f"distance={brake.distance_m:.3f} "
            f"ticks={brake.ticks} "
            f"min_accel={brake.min_accel_mps2:+.3f} "
            f"severe_ticks={brake.severe_ticks} "
            f"positive_throttle_ticks={brake.positive_throttle_ticks} "
            f"stop_success={brake.stop_success}"
        )

    lines.append(f"Vehicle displacement: {route.displacement_m:.2f} m")
    if route.obstacle_gap_m is not None:
        lines.append(f"[OBSTACLE CLEARANCE] longitudinal_gap={route.obstacle_gap_m:.3f}m")
    return lines

@dataclass
class LongitudinalMetricsAccumulator:
    longitudinal_counts: list[int] = field(default_factory=lambda:[0] * 5)
    previous_longitudinal_status: int | None = None
    fsm_transitions: int = 0
    fsm_restricted_ticks: int = 0
    fsm_max_speed_reduction: float = 0.0
    fsm_errors:int = 0
    fsm_premature_zero_ticks: int = 0
    severe_accel_ticks: int = 0
    zero_target_throttle_ticks:int = 0

    measured_accel_count: int = 0
    min_measured_accel: float = float("inf")
    max_measured_accel: float = -float("inf")
    def record_longitudinal_status(self, status:int) -> bool:
        if type(status) is not int or not 0 <= status < 5:
            raise ValueError("Invalid longitudinal status")
        changed = status != self.previous_longitudinal_status

        self.longitudinal_counts[status] += 1
        self.previous_longitudinal_status = status
        return changed

    def record_fsm_error(self) -> None:
        "count an unsuccesful FSM call"
        self.fsm_errors += 1

    def record_fsm_step(self, *, previous_phase:int, new_phase:int, requested_speed_mps: float, 
                        allowed_speed_mps:float, remaining_distance_m:float, stop_buffer_m:float, stop_error_tolerance_m:float
    )-> tuple[float, bool]:
        if new_phase!= previous_phase:
            self.fsm_transitions += 1
        speed_reduction = max(0.0, requested_speed_mps - allowed_speed_mps)
        if speed_reduction > 1e-6:
            self.fsm_restricted_ticks += 1
        self.fsm_max_speed_reduction = max(self.fsm_max_speed_reduction, speed_reduction)
        premature_zero = (new_phase == 1 
                          and allowed_speed_mps <= 1e-6
                          and remaining_distance_m > stop_buffer_m + stop_error_tolerance_m)
        if premature_zero:
            self.fsm_premature_zero_ticks += 1
        return speed_reduction, premature_zero

    def record_acceleration(self, *, measured_accel_mps2: float, requested_speed_mps: float,
                            actual_forward_speed_mps:float, throttle:float, stable_speed_mps: float
                            ) -> tuple[bool, bool]:
        if not isfinite(measured_accel_mps2):
            raise RuntimeError("Nonfinite acceleration")

        severe_accel = abs(measured_accel_mps2) > 6.0
        unexpected_throttle = (
            requested_speed_mps <= stable_speed_mps
            and abs(actual_forward_speed_mps) > 0.2
            and throttle > 0.1
        )

        self.severe_accel_ticks += int(severe_accel)
        self.zero_target_throttle_ticks += int(unexpected_throttle)
        self.min_measured_accel = min(self.min_measured_accel, measured_accel_mps2)
        self.max_measured_accel = max(self.max_measured_accel, measured_accel_mps2)
        self.measured_accel_count += 1

        return severe_accel, unexpected_throttle
    
    def snapshot(
        self,
        *,
        stop_success: bool,
        stop_stable: bool,
        max_stop_streak: int,
    ) -> LongitudinalStats:
        """Create a stable snapshot of longitudinal measurements."""

        return LongitudinalStats(
            stop_success=stop_success,
            longitudinal_counts=tuple(self.longitudinal_counts),
            stop_stable=stop_stable,
            max_stop_streak=max_stop_streak,
            severe_accel_ticks=self.severe_accel_ticks,
            zero_target_throttle_ticks=self.zero_target_throttle_ticks,
            fsm_transitions=self.fsm_transitions,
            fsm_restricted_ticks=self.fsm_restricted_ticks,
            fsm_premature_zero_ticks=self.fsm_premature_zero_ticks,
            fsm_max_speed_reduction=self.fsm_max_speed_reduction,
            fsm_errors=self.fsm_errors,
            measured_accel_count=self.measured_accel_count,
            min_measured_accel=self.min_measured_accel,
            max_measured_accel=self.max_measured_accel,
        )

        

    

    