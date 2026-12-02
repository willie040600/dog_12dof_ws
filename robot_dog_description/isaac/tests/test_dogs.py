import math

import pytest

from robot_dog_sim.dogs import DOG2_SPAWN, Dog, dogs, to_spawn_frame, topic, yaw_quat_wxyz


def yaw_of(q):
    w, x, y, z = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def test_one_dog_is_todays_dog():
    assert dogs(1) == [Dog(1, '/World/robot_dog', '', '/ROS', (0.0, 0.0), 0.0)]


def test_two_dogs():
    first, second = dogs(2)
    assert first == dogs(1)[0]
    assert second.prim == '/World/robot_dog_2' and second.topic_prefix == '/dog2' and second.graph_root == '/ROS/dog2'
    assert second.spawn_xy == (-1.5, 2.0) and second.spawn_yaw == pytest.approx(-math.pi / 2)
    assert DOG2_SPAWN == (-1.5, 2.0, -math.pi / 2)


def test_bad_count():
    for n in (0, 3):
        with pytest.raises(ValueError):
            dogs(n)


def test_topic_names():
    first, second = dogs(2)
    assert topic(first, '/scan') == '/scan'
    assert topic(second, '/camera/image_raw') == '/dog2/camera/image_raw'


def test_to_spawn_frame_identity_for_dog1():
    q = yaw_quat_wxyz(0.3)
    pos, quat = to_spawn_frame((1.0, -2.0, 0.25), q, (0.0, 0.0), 0.0)
    assert pos == pytest.approx((1.0, -2.0, 0.25)) and quat == pytest.approx(q)


def test_to_spawn_frame_at_spawn_is_origin():
    pos, quat = to_spawn_frame((-1.5, 2.0, 0.3), yaw_quat_wxyz(-math.pi / 2), (-1.5, 2.0), -math.pi / 2)
    assert pos == pytest.approx((0.0, 0.0, 0.3), abs=1e-9)
    assert quat == pytest.approx((1.0, 0.0, 0.0, 0.0), abs=1e-9)


def test_to_spawn_frame_forward_is_plus_x():
    pos, _ = to_spawn_frame((-1.5, 1.0, 0.3), yaw_quat_wxyz(-math.pi / 2), (-1.5, 2.0), -math.pi / 2)
    assert pos == pytest.approx((1.0, 0.0, 0.3), abs=1e-9)
    pos, _ = to_spawn_frame((-0.5, 2.0, 0.3), yaw_quat_wxyz(0.0), (-1.5, 2.0), -math.pi / 2)  # world +x = its left
    assert pos == pytest.approx((0.0, 1.0, 0.3), abs=1e-9)


def test_to_spawn_frame_wraps_yaw():
    _, quat = to_spawn_frame((0.0, 0.0, 0.0), yaw_quat_wxyz(math.pi / 2 + 0.1), (-1.5, 2.0), -math.pi / 2)
    assert math.cos(yaw_of(quat)) == pytest.approx(math.cos(math.pi + 0.1))
    assert math.sin(yaw_of(quat)) == pytest.approx(math.sin(math.pi + 0.1))
    assert math.sqrt(sum(v * v for v in quat)) == pytest.approx(1.0)


def test_to_spawn_frame_keeps_tilt():
    # a small roll stays a roll of the same size in the spawn frame
    roll = (math.cos(0.05), math.sin(0.05), 0.0, 0.0)
    _, quat = to_spawn_frame((0.0, 0.0, 0.0), roll, (0.0, 0.0), math.pi / 2)
    w, x, y, z = quat
    assert math.sqrt(x * x + y * y) == pytest.approx(math.sin(0.05))
