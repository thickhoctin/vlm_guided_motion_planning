import carla
import os

host = os.environ.get("CARLA_HOST","127.0.0.1")

client = carla.Client(host, 2000)
client.set_timeout(10.0)

print("Server version:", client.get_server_version())

world = client.get_world()
print("Loaded map:", world.get_map().name)
