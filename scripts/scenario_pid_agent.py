import math
import carla
import json
import os
from pathlib import Path
import time

from srunner.autoagents.autonomous_agent import AutonomousAgent
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from scripts.carla_runtime import update_spectator

from scripts.carla_pid_backend import (
    CarlaPidBackend,
    TransfuserPidBackend,
)
from scripts.route_planning import (
    trace_to_reference,
    route_length_m,
)
from scripts.transfuser_control import read_tf_trajectory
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
        self.tf_active = (
            os.environ.get("TF_ACTIVE_CONTROL","0") == "1"
        )
        self.tf_backend = None
        self.tf_prediction_path = None
        self.last_step_wall_s = None
        if self.tf_active and not TF_SHADOW_LIVE:
            raise RuntimeError(
                "Active TransFuser requires TF_SHADOW_LIVE=1 "
                "and DASHBOARD=1"
            )
    def sensors(self):
        return []
    def set_global_plan(self, global_plan_gps, global_plan_world_coord):
        super().set_global_plan(global_plan_gps, global_plan_world_coord)
        self.route_world = list(global_plan_world_coord)
    def run_tf_control(self, snapshot):
        current_sim_time_s = snapshot.timestamp.elapsed_seconds
        try:
            frame_id, age_s, trajectory = read_tf_trajectory(
                self.tf_prediction_path,
                current_sim_time_s,
                snapshot.frame,
                max_age_s=1.0,
            )
        except ValueError as exc:
            if snapshot.frame % 20 == 0:
                print(
                    f"[TF WAIT] {exc}",
                    flush=True,
                )
            return self.tf_backend.stop_control()
        control = self.tf_backend.run_step(trajectory)
        # Diagnostic code
        if snapshot.frame % 20 == 0:
            velocity = self.ego.get_velocity()

            actual_speed = math.hypot(
                velocity.x,
                velocity.y,
            )

            print(
                f"[TF CONTROL] "
                f"frame={snapshot.frame} "
                f"prediction={frame_id} "
                f"age={age_s:.3f}s "
                f"actual_speed={actual_speed:.3f}m/s "
                f"target_speed={self.tf_backend.last_target_speed_mps} "
                f"reason={self.tf_backend.last_reason} "
                f"throttle={control.throttle:.3f} "
                f"brake={control.brake:.3f} "
                f"steer={control.steer:.3f}",
                flush=True,
            )

        return control
    def pace_tf_step(self):
        now = time.monotonic()
        if self.last_step_wall_s is not None:
            elapsed = now - self.last_step_wall_s

            remaining = self.dt_s - elapsed
            if remaining > 0.0:
                time.sleep(remaining)
        self.last_step_wall_s = time.monotonic()
    def run_step(self, input_data, timestamp):
        if self.pid is None:
            
            ego = CarlaDataProvider.get_hero_actor()
            if ego is None:
                return carla.VehicleControl(brake=1.0)
            world = CarlaDataProvider.get_world()
            self.world = world
            self.ego = ego
            self.dt_s = world.get_settings().fixed_delta_seconds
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
                if self.tf_active:
                    self.tf_backend = TransfuserPidBackend(
                        vehicle=ego,
                        dt_s=self.dt_s,
                        max_speed_mps=3.0,
                        lookahead_m=3.0,
                    )
                    self.tf_prediction_path = self.perception.run_dir / "latest_prediction.json"
                    print(
                        "[CONTROL MODE] TRANSFUSER ACTIVE",
                        flush=True,
                    )
        if self.event_sensors is not None:
            for event in self.event_sensors.drain():
                print(
                    "[DRIVING EVENT]",
                    json.dumps(event),
                    flush=True,
                )
        if self.tf_active:
            self.pace_tf_step()
        snapshot = self.world.get_snapshot()
        if self.perception is not None:
            self.perception.publish(
                self.perception.world.get_snapshot()
            )
        
        update_spectator(self.world, self.ego)
        if self.tf_active:
            return self.run_tf_control(snapshot=snapshot)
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