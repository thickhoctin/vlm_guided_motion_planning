import os
import subprocess
import time
from pathlib import Path

import carla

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
        "-ResX=800",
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