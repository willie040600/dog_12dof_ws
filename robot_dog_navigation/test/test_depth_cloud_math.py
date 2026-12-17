import struct

import numpy as np
import pytest

from robot_dog_navigation.depth_cloud_math import STRIDE, decode_depth, depth_to_points

K = (100.0, 0.0, 40.0, 0.0, 100.0, 30.0, 0.0, 0.0, 1.0)  # fx = fy = 100, cx = 40, cy = 30


def test_pixel_to_point():
    depth = np.full((60, 80), np.nan, dtype=np.float32)
    depth[30, 40] = 2.0   # on the optical axis
    depth[10, 60] = 1.5   # right of and above the axis
    points = depth_to_points(depth, K, stride=1)
    assert points.dtype == np.float32 and points.shape == (2, 3)
    points = sorted(points.tolist(), key=lambda p: p[2])
    assert points[0] == pytest.approx([(60 - 40) * 1.5 / 100, (10 - 30) * 1.5 / 100, 1.5])
    assert points[1] == pytest.approx([0.0, 0.0, 2.0])


def test_invalid_and_out_of_range_dropped():
    depth = np.array([[np.nan, np.inf, -np.inf, 0.0, 0.05, 1.0, 3.4, 3.6]], dtype=np.float32)
    points = depth_to_points(depth, K, stride=1, min_range=0.1, max_range=3.5)
    assert sorted(points[:, 2].tolist()) == pytest.approx([1.0, 3.4])


def test_stride_keeps_one_pixel_per_block():
    depth = np.full((480, 640), 2.0, dtype=np.float32)
    points = depth_to_points(depth, (465.0, 0.0, 320.0, 0.0, 465.0, 240.0, 0.0, 0.0, 1.0))
    assert STRIDE == 8 and len(points) == (480 // 8) * (640 // 8)


def test_decode_32fc1_with_row_padding():
    rows = [[1.0, 2.0], [3.0, 4.0]]
    data = b''.join(struct.pack('<2f', *r) + b'\0' * 4 for r in rows)   # step 12: 4 bytes of padding per row
    depth = decode_depth('32FC1', 2, 2, 12, data, bigendian=False)
    assert depth.tolist() == rows


def test_decode_16uc1_millimetres():
    data = struct.pack('<4H', 1000, 2500, 0, 65535)
    depth = decode_depth('16UC1', 2, 2, 4, data, bigendian=False)
    assert depth[0].tolist() == [1.0, 2.5] and depth[1, 0] == 0.0


def test_decode_unknown_encoding():
    assert decode_depth('rgb8', 1, 1, 3, b'\0\0\0', bigendian=False) is None
