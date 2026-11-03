import os
import time
import carla
from pathlib import Path
from queue import Queue, Full, Empty
from drive_carla_cpp import connect_or_launch_carla

# Connect to our running CARLA server
host = os.environ.get("CARLA_HOST", "127.0.0.1")
client = connect_or_launch_carla()

#
SCENE = os.environ.get("CARLA_SCENE", "clear").lower()

if SCENE not in {"clear", "blocked"}:
    raise ValueError("CARLA_SCENE must be clear or blocked")


world = client.load_world("Town01_Opt",
                          carla.MapLayer.Buildings | carla.MapLayer.StreetLights
                          )
print(world.get_map().name)

# Select vehicle type and candidate locations
blueprint = world.get_blueprint_library().find(
    "vehicle.tesla.model3"
)
spawn_points = world.get_map().get_spawn_points()

vehicle = None
camera = None
obstacle = None

try:
    # Try spawn points until we find a free one.

    map_obj = world.get_map()

    for spawn_point in spawn_points:
        # Find the lane containing the ego spawn point.
        ego_wp = map_obj.get_waypoint(
            spawn_point.location,
            project_to_road=True,
            lane_type=carla.LaneType.Driving,
        )

        if ego_wp is None or ego_wp.is_junction:
            continue

        # Find one unambiguous road continuation.
        future = ego_wp.next(12.0)

        if len(future) != 1 or future[0].is_junction:
            continue

        vehicle = world.try_spawn_actor(
            blueprint, spawn_point
        )

        if vehicle is None:
            continue

        if SCENE == "blocked":
            # TODO 1:
            # Take the transform of future[0].
            obstacle_transform = future[0].transform

            # Lift slightly to avoid ground penetration.
            obstacle_transform.location.z += 0.15

            # TODO 2:
            # Spawn another real vehicle actor.
            obstacle = world.try_spawn_actor(
                blueprint, obstacle_transform
            )

            if obstacle is None:
                vehicle.destroy()
                vehicle = None
                continue

            # Keep the obstacle stationary.
            obstacle.set_simulate_physics(False)

            print("[OBSTACLE] Spawned:", obstacle.id)
            print("[OBSTACLE] Location:",
                  obstacle.get_location())

        break

    if vehicle is None:
        raise RuntimeError("No suitable spawn point")
    physics_control = vehicle.get_physics_control()
    
    # print(f"Radius: {vehicle.get_physics_control().wheels.radius} cm")
    wheels = vehicle.get_physics_control().wheels
    for name, wheel in zip(
        ("FL", "FR", "RL", "RR"), wheels
    ):
        print(
            f"[WHEEL] {name} "
            f"max_steer={wheel.max_steer_angle:.2f}deg"
        )


    print("Vehicle ID:", vehicle.id)
    print("Vehicle transform:", vehicle.get_transform())

    # Move the spectator camera above our vehicle.
    position = vehicle.get_location()
    # spectator = world.get_spectator()

    # Wait for the simulator to update actor states.
    world.wait_for_tick()
    # Third persion chase camera
    pose = vehicle.get_transform()
    forwad = pose.get_forward_vector()

    spectator_position = carla.Location(
        x=pose.location.x - 7.0 * forwad.x,
        y=pose.location.y - 7.0 * forwad.y,
        z=pose.location.z + 3.0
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

    # Setup camera
    camera_bp = world.get_blueprint_library().find(
        "sensor.camera.rgb"
    )
    camera_bp.set_attribute("image_size_x", "640")
    camera_bp.set_attribute("image_size_y", "360")
    camera_bp.set_attribute("fov", "90")
    camera_bp.set_attribute("sensor_tick", "0.5")

    camera_transform = carla.Transform(
        carla.Location(
            x = 1.5,
            y = 0.0,
            z = 2.4,
        ),
        carla.Rotation(pitch=-10.0)
    )
    camera = world.spawn_actor(
        camera_bp,
        camera_transform,
        attach_to=vehicle
    )
    frames = Queue(maxsize=1)
    def on_image(image):
        try:
            frames.put_nowait(image)
        except Full:
            pass # only one image

    camera.listen(on_image)
    print("Waiting for RGB image...")
    try:
        image = frames.get(timeout=30.0)
    except Empty:
        raise RuntimeError("Camera produced no image within 30 seconds")

    output_dir = Path("outputs/carla")
    output_dir.mkdir(parents=True, exist_ok=True)
    output_path = output_dir / f"{SCENE}_rgb.png"

    image.save_to_disk(str(output_path))
    print("Saved:", output_path)
    print("Frame:", image.frame)
    print("Timestamp:", image.timestamp)
    print("Resolution:", image.width, "x", image.height)
    print("Raw bytes:", len(image.raw_data))
    print("Camera ID: ", camera.id)
    print("Vehicle spawned. Observe the CARLA window.")
    time.sleep(15)

finally:
    # Always clean up actors created by this script.
    if camera is not None:
        camera.stop()
        camera.destroy()
        print("Camera destroyed")
    if vehicle is not None:
        vehicle.destroy()
        print("Vehicle destroyed.")
    if obstacle is not None:
        obstacle.destroy()
        print("Obstacle destroyed")