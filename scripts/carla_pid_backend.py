"""CARLA 0.9.16 LocalPlanner backend for the VLM motion-planning demo.

The existing C++ bridge may still calculate speed limits, route metrics, and
planning diagnostics. Only one control backend should command the vehicle on
any simulation tick.

This module deliberately does not claim to provide a certified safety layer:
obstacle avoidance, full-footprint curb clearance, and traffic-rule handling
require separate validation.
"""

import math

import carla
from agents.navigation.local_planner import LocalPlanner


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
