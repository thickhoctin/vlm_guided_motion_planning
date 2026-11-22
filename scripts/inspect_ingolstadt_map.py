from pathlib import Path
import carla
from scripts.carla_runtime import connect_or_launch_carla

def main():
    path = (
        Path(__file__).resolve().parents[1] 
        / "data/maps/savenow_lod3/models/road-network/opendrive"
        / "2021-04-22_HD21_529_Intersections_CityHall_Ingolstadt_offset.xodr"
    )
    if not path.is_file():
        raise FileNotFoundError(path)

    client = connect_or_launch_carla()
    client.set_timeout(60.0)

    xodr = path.read_text(encoding="utf-8")

    parameters = carla.OpendriveGenerationParameters(
        vertex_distance=2.0,
        max_road_length=50.0,
        wall_height=0.0,
        additional_width=0.6,
        smooth_junctions=True,
        enable_mesh_visibility=True,
    )
    print("[MAP] Generating Ingolstadt OpenDRIVE world...", flush=True)
    world = client.generate_opendrive_world(
        xodr,
        parameters,
        reset_settings=True,
    )
    carla_map = world.get_map()
    spawn_points = carla_map.get_spawn_points()
    waypoints = carla_map.generate_waypoints(5.0)
    driving_wps = [
        wp for wp in waypoints
        if wp.lane_type == carla.LaneType.Driving
    ]
    junction_ids = [
        wp.get_junction().id
        for wp in driving_wps
        if wp.is_junction
    ]
    traffic_lights = world.get_actors().filter("traffic.traffic_light*")
    print("[MAP] Name:", carla_map.name)
    print("[MAP] Spawn points:", len(spawn_points))
    print("[MAP] Driving waypoints:", len(driving_wps))
    print("[MAP] Driving junctions:", len(junction_ids))
    print("[MAP] Traffic-light actors:", len(traffic_lights))

    if spawn_points:
        start = spawn_points[0]
    elif driving_wps:
        start = driving_wps[0].transform
    else:
        raise RuntimeError("No drivable waypoints found")

    spectator = world.get_spectator()
    spectator.set_transform(
        carla.Transform(
            start.location + carla.Location(z=40.0),
            carla.Rotation(
                pitch=-85.0,
                yaw=start.rotation.yaw,
            )
        )
    )
    print(
        "[MAP] Spectator positioned at:",
        start.location,
    )
    print("[MAP] Import complete")

if __name__ == "__main__":
    main()