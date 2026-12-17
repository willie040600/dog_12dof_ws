"""Depth image -> a thinned point cloud in the camera's optical frame (spec 2026-12-17). numpy only: no ROS.

Optical frame: x right, y down, z along the optical axis; a depth pixel holds z. One pixel per STRIDE x STRIDE block is
kept: at 2 m the points are 3-4 cm apart, finer than the 5 cm costmap voxels, and 640x480 becomes 80x60 points.
"""
import numpy as np

STRIDE = 8
MIN_RANGE, MAX_RANGE = 0.1, 3.5  # m of depth kept; MAX_RANGE covers the voxel layer's 2.5 m raytrace range


def depth_to_points(depth, K, stride=STRIDE, min_range=MIN_RANGE, max_range=MAX_RANGE):
    """(N, 3) float32 points of a (height, width) depth image in metres, K = the 3x3 intrinsics row by row;
    pixels that are not finite or outside [min_range, max_range] are dropped."""
    depth = np.asarray(depth, dtype=np.float32)
    fx, cx, fy, cy = K[0], K[2], K[4], K[5]
    start = stride // 2
    v, u = np.mgrid[start:depth.shape[0]:stride, start:depth.shape[1]:stride]
    z = depth[v, u]
    ok = np.isfinite(z) & (z >= min_range) & (z <= max_range)
    z, u, v = z[ok], u[ok], v[ok]
    return np.stack(((u - cx) * z / fx, (v - cy) * z / fy, z), axis=1).astype(np.float32)


def decode_depth(encoding, width, height, step, data, bigendian):
    """A sensor_msgs/Image depth in metres as a (height, width) float32 array: 32FC1 (metres) or 16UC1 (millimetres,
    as most depth cameras send it); None for any other encoding."""
    kinds = {'32FC1': ('f4', 4, 1.0), '16UC1': ('u2', 2, 0.001)}
    if encoding not in kinds:
        return None
    kind, size, scale = kinds[encoding]
    rows = np.frombuffer(bytes(data), dtype=('>' if bigendian else '<') + kind).reshape(height, step // size)
    return (rows[:, :width] * scale).astype(np.float32)
