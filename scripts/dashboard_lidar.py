import numpy as np


SEMANTIC_POINT_DTYPE = np.dtype([
    ("x", "<f4"),
    ("y", "<f4"),
    ("z", "<f4"),
    ("cos_incidence", "<f4"),
    ("object_id", "<u4"),
    ("semantic_tag", "<u4"),
])

def decode_semantic_lidar(raw_data: bytes) -> np.ndarray:
    """Decode CARLA semantic LiDAR's 24-byte point records."""
    point_size = SEMANTIC_POINT_DTYPE.itemsize
    if len(raw_data) % point_size != 0:
        raise ValueError("Invalid Semantic LiDAR byte count")
    points = np.frombuffer(
        raw_data,
        dtype=SEMANTIC_POINT_DTYPE,
    )
    # Check for finite points
    for field in ("x", "y", "z", "cos_incidence"):
        if not np.isfinite(points[field]).all():
            raise ValueError(f"Non-finite LiDAR field: {field}")
    return points

def to_bev_coordinates(points: np.ndarray):
    right_m = points["y"]
    forward_m = points["x"]
    return right_m, forward_m