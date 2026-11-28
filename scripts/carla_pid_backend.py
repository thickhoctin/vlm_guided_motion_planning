"""CARLA 0.9.16 LocalPlanner backend for the VLM motion-planning demo.

The existing C++ bridge may still calculate speed limits, route metrics, and
planning diagnostics. Only one control backend should command the vehicle on
any simulation tick.

This module deliberately does not claim to provide a certified safety layer:
obstacle avoidance, full-footprint curb clearance, and traffic-rule handling
require separate validation.
"""

import math
from types import SimpleNamespace

import carla
from agents.navigation.local_planner import LocalPlanner
from agents.navigation.controller import (
    VehiclePIDController,
)
from scripts.transfuser_control import (
    TrajectoryPoint,
    estimate_tf_speed,
    select_tf_target,
)


class CarlaPidBackend:
    """Follow an existing CARLA GlobalRoutePlanner trace with native PID."""

    def __init__(self, vehicle, map_obj, route_trace, dt_s, cruise_speed_mps):
        if not route_trace or len(route_trace) < 2:
            raise ValueError("CARLA PID requires a nonempty global route trace")
        if not math.isfinite(dt_s) or dt_s <= 0.0:
            raise ValueError("Invalid fixed simulation timestep")
        if not math.isfinite(cruise_speed_mps) or cruise_speed_mps <= 0.0:
            raise ValueError("Invalid cruise speed")

        self.cruise_speed_mps = float(cruise_speed_mps)
        self.emergency_stop_latched = False
        self.planner = LocalPlanner(
            vehicle,
            opt_dict={
                "dt": dt_s,
                # CARLA LocalPlanner expects target speed in km/h.
                "target_speed": self.cruise_speed_mps * 3.6,
                "follow_speed_limits": False,
            },
            map_inst=map_obj,
        )
        self.planner.set_global_plan(
            route_trace,
            stop_waypoint_creation=True,
            clean_queue=True,
        )

    @property
    def done(self):
        return self.planner.done()

    def run_step(self, allowed_speed_mps, *, emergency_stop=False):
        """Return VehicleControl for *one* simulator tick.

        allowed_speed_mps comes from the C++ speed envelope and is capped by
        the fixed cruise target. emergency_stop is a priority override for a
        separately validated stop decision; callers must not use shadow-only
        diagnostics as a stop authorization.
        """
        if not math.isfinite(allowed_speed_mps) or allowed_speed_mps < 0.0:
            raise ValueError("Nonfinite or negative C++ speed target")
        if emergency_stop:
            self.emergency_stop_latched = True

        if self.emergency_stop_latched or self.planner.done():
            return carla.VehicleControl(throttle=0.0, brake=1.0, steer=0.0)

        target = min(self.cruise_speed_mps, allowed_speed_mps)
        if target <= 0.01:
            return carla.VehicleControl(throttle=0.0, brake=1.0, steer=0.0)

        self.planner.set_speed(target * 3.6)
        return self.planner.run_step(debug=False)

class TransfuserPidBackend:
    def __init__(self, vehicle, dt_s: float, *, max_speed_mps:float = 3.0, lookahead_m: float = 3.0):
        if not math.isfinite(dt_s) or not math.isfinite(max_speed_mps) or not math.isfinite(lookahead_m):
            raise ValueError("Non-finite TF parameters")
        if dt_s <= 0.0 or max_speed_mps <= 0.0 or lookahead_m <= 0.0:
            raise ValueError("Parameters must be positive")
        self.vehicle = vehicle
        self.max_speed_mps = max_speed_mps
        self.lookahead_m = lookahead_m
        self.controller = VehiclePIDController(
            vehicle,
            args_lateral={
                "K_P":1.95,
                "K_I":0.05,
                "K_D":0.2,
                "dt": dt_s
            },
            args_longitudinal={
                "K_P":1.0,
                "K_I":0.05,
                "K_D":0.0,
                "dt": dt_s
            },
        )
        # Diagnostics
        self.last_target_speed_mps = None
        self.last_reason = "INITIALIZING"
    @staticmethod
    def stop_control() -> carla.VehicleControl:
        return carla.VehicleControl(
            throttle=0.0,
            brake=1.0,
            steer=0.0,
        )
    def run_step(self, trajectory: list[TrajectoryPoint],) ->carla.VehicleControl:
        # Diagnotic
        self.last_target_speed_mps = None
        try:
            target_speed_mps = estimate_tf_speed(trajectory, max_speed_mps=self.max_speed_mps)
        except ValueError:
            self.last_reason = "INVALID_TRAJECTORY"
            return self.stop_control()
        self.last_target_speed_mps = target_speed_mps
        if target_speed_mps <= 0.05:
            self.last_reason = "MODEL_STOP"
            return self.stop_control()
        pose = self.vehicle.get_transform()
        try:
            target = select_tf_target(
                trajectory, 
                pose.location.x, 
                pose.location.y, 
                pose.rotation.yaw, 
                lookahead_m=self.lookahead_m)
        except ValueError:
            self.last_reason = "NO_FORWARD_TARGET"
            return self.stop_control()
        waypoint = SimpleNamespace(
            transform=carla.Transform(
                carla.Location(
                    x=target.x_m,
                    y=target.y_m,
                    z=pose.location.z,
                )
            )
        )
        control = self.controller.run_step(
            target_speed_mps * 3.6,
            waypoint
        )
        if (control.throttle < 0.0 or control.throttle > 1.0 
        or control.brake < 0.0 or control.brake > 1.0 
        or control.steer < -1.0 or control.steer > 1.0
        or not all(math.isfinite(v) for v in(control.throttle, control.brake, control.steer))):
           self.last_reason = "INVALID_CONTROL"
           return self.stop_control()
        self.last_reason = "TRACKING"
        return control