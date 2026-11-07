"""Select and apply exactly one CARLA vehicle command per driving tick.
"""

from dataclasses import dataclass
from math import isfinite

@dataclass(frozen=True)
class ActuationSettings:
    accel_policy: str = "baseline"
    stable_speed_mps: float = 0.05
    fixed_stop_accel_mps2:float = 2.0
    terminal_brake_fraction:float = 0.15
    fast_steer:bool = False

    def __post_init__(self)->None:
        if self.accel_policy not in {"baseline", "fixed_stop"}:
            raise ValueError("Unknown Ackermann acceleration policy")
        if not isfinite(self.stable_speed_mps) or self.stable_speed_mps < 0:
            raise ValueError("Invalid stable-speed threshold")
        if not isfinite(self.fixed_stop_accel_mps2) or self.fixed_stop_accel_mps2 <= 0:
            raise ValueError("Invalid fixed-stop acceleration")
        if not isfinite(self.terminal_brake_fraction) or not 0 < self.terminal_brake_fraction <= 0.5:
            raise ValueError("Terminal brake fraction must lie in (0, 0.5]")
def apply_drive_command(vehicle, command, *, carla_api, settings: ActuationSettings, terminal_brake_active:bool,
                        terminal_brake_steer:float, pid_backend=None,) ->str:
    """Apply one command and report which actuator handle it"""
    if terminal_brake_active:
        vehicle.apply_control(
            carla_api.VehicleControl(
                throttle=0.0,
                brake=settings.terminal_brake_fraction,
                steer=terminal_brake_steer,
                hand_brake=False,
                reverse=False,
            )
        )
        return "direct_terminal"
    if pid_backend is not None:
        control = pid_backend.run_step(command.speed_mps)
        vehicle.apply_control(control)
        return "carla_pid"
    acceleration = command.acceleration_mps2
    if settings.accel_policy == "fixed_stop" and command.speed_mps <= settings.stable_speed_mps:
        acceleration = settings.fixed_stop_accel_mps2
    vehicle.apply_ackermann_control(
        carla_api.VehicleAckermannControl(
            steer=command.steer_rad_right,
            steer_speed=0.0 if settings.fast_steer else command.steer_speed_radps,
            speed=command.speed_mps,
            acceleration=acceleration,
            jerk=0.0
        )
    )
    return "cpp_ackermann"