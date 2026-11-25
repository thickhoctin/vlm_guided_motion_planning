import math
import carla
import json
import os
from pathlib import Path

from srunner.autoagents.autonomous_agent import AutonomousAgent
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from scripts.carla_runtime import update_spectator

from scripts.carla_pid_backend import CarlaPidBackend
from scripts.route_planning import (
    trace_to_reference,
    route_length_m,
)
from scripts.event_sensors import DrivingEventSensors
from scripts.drive_carla_cpp import (
    PerceptionPipeline,
    DASHBOARD,
    TF_SHADOW_LIVE,
)

from scripts.vehicle_setup import read_vehicle_geometry

class ScenarioPidAgent(AutonomousAgent):
    def setup(self, path_to_config_file):
        self.pid = None
        self.route_world = None
        self.cruise_speed_mps = 30.0 / 3.6
        self.event_sensors = None
        self.perception = None
    def sensors(self):
        return []
    def set_global_plan(self, global_plan_gps, global_plan_world_coord):
        super().set_global_plan(global_plan_gps, global_plan_world_coord)
        self.route_world = list(global_plan_world_coord)
    def run_step(self, input_data, timestamp):
        if self.pid is None:
            
            ego = CarlaDataProvider.get_hero_actor()
            if ego is None:
                return carla.VehicleControl(brake=1.0)
            world = CarlaDataProvider.get_world()
            self.world = world
            self.ego = ego
            self.event_sensors  = DrivingEventSensors(
                world, ego
            )
            map_obj = CarlaDataProvider.get_map()
            if not self.route_world:
                raise RuntimeError("Missing route")
            trace = []
            for transform, option in self.route_world:
                wp = map_obj.get_waypoint(
                    transform.location,
                    project_to_road=True,
                    lane_type=carla.LaneType.Driving,
                )
                if wp is None:
                    raise RuntimeError("Route projection failed")
                error = math.hypot(
                    wp.transform.location.x - transform.location.x,
                    wp.transform.location.y - transform.location.y,
                )
                if error > 1.0:
                    raise RuntimeError(f"Projection error: {error:.2f}m")
                trace.append((wp,option))
            reference = trace_to_reference(trace, self.cruise_speed_mps)
            self.pid = CarlaPidBackend(
                vehicle=ego,
                map_obj=map_obj,
                route_trace=trace,
                dt_s=world.get_settings().fixed_delta_seconds,
                cruise_speed_mps=self.cruise_speed_mps,
            )
            print(
                f"[PID AGENT] Vehicle={ego.id} "
                f"waypoints={len(trace)} "
                f"length={route_length_m(reference):.2f}m",
                flush=True,
            )
            if DASHBOARD:
                geometry = read_vehicle_geometry(ego)

                self.perception = PerceptionPipeline(
                    world=world,
                    vehicle=ego,
                    reference=reference,
                    run_dir=Path(os.environ["SCENARIO_RUN_DIR"]),
                    dt_s=world.get_settings().fixed_delta_seconds,
                    rear_axle_offset_m=geometry.rear_axle_offset_m,
                    enable_tf=TF_SHADOW_LIVE,
                )
        if self.event_sensors is not None:
            for event in self.event_sensors.drain():
                print(
                    "[DRIVING EVENT]",
                    json.dumps(event),
                    flush=True,
                )
        
        if self.perception is not None:
            self.perception.publish(
                self.perception.world.get_snapshot()
            )
        update_spectator(self.world, self.ego)
        return self.pid.run_step(self.cruise_speed_mps)
    def destroy(self):
        if self.perception is not None:
            self.perception.close()
            self.perception = None
        if self.event_sensors is not None:
            for event in self.event_sensors.drain():
                print("[DRIVING EVENT]", json.dumps(event))
            self.event_sensors.close()
            self.event_sensors = None
        self.pid = None