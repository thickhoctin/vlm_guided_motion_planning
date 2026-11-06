"""Collision and lane-invasion diagnostics; never advances CARLA or drives."""

from queue import Empty, Queue


class DrivingEventSensors:
    """Own two CARLA event sensors and expose their records to the main loop."""

    def __init__(self, world, vehicle):
        import carla

        self._events = Queue()
        self._sensors = []
        self._closed = False

        try:
            blueprints = world.get_blueprint_library()
            for kind, callback in (
                ("sensor.other.collision", self._on_collision),
                ("sensor.other.lane_invasion", self._on_lane_invasion),
            ):
                sensor = world.try_spawn_actor(
                    blueprints.find(kind),
                    carla.Transform(),
                    attach_to=vehicle,
                )
                if sensor is None:
                    raise RuntimeError(f"Cannot spawn {kind}")

                # Record immediately so partial initialization can clean up.
                self._sensors.append(sensor)
                if sensor.type_id != kind:
                    raise RuntimeError(f"Unexpected sensor type: {sensor.type_id}")
                sensor.listen(callback)
        except Exception:
            self.close()
            raise
    def _on_collision(self, event):
        if self._closed:
            return
        loc = event.transform.location
        self._events.put_nowait({
            "kind": "collision",
            "frame": event.frame,
            "timestamp": event.timestamp,
            "position": {"x": loc.x, "y": loc.y, "z": loc.z},
            "object": event.other_actor.type_id,
        })

    def _on_lane_invasion(self, event):
        if self._closed:
            return
        loc = event.transform.location
        self._events.put_nowait({
            "kind": "lane_invasion",
            "frame": event.frame,
            "timestamp": event.timestamp,
            "markings": [str(marking.type) for marking in event.crossed_lane_markings],
            "position": {"x": loc.x, "y": loc.y, "z": loc.z},
        })

    def drain(self) -> list[dict]:
        """Return all records currently available without blocking the driver."""
        records = []
        while True:
            try:
                records.append(self._events.get_nowait())
            except Empty:
                return records

    def close(self) -> None:
        """Best-effort, idempotent cleanup even after partial initialization."""
        if self._closed:
            return
        self._closed = True
        for sensor in reversed(self._sensors):
            try:
                if sensor.is_listening():
                    sensor.stop()
            except Exception as exc:
                print(f"[EVENT SENSOR] Warning while stopping: {exc}")
            try:
                sensor.destroy()
            except Exception as exc:
                print(f"[EVENT SENSOR] Warning while destroying: {exc}")
        self._sensors.clear()