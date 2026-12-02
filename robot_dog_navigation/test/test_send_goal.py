import math

import pytest

from robot_dog_navigation.send_goal import parse


def test_send_goal_parse():
    assert parse(['1.0', '2.0']) == ('', 1.0, 2.0, 0.0)
    ns, x, y, yaw = parse(['--ns', 'dog2', '1', '2', '90'])
    assert (ns, x, y) == ('dog2', 1.0, 2.0) and yaw == pytest.approx(math.pi / 2)


def test_send_goal_needs_x_and_y():
    with pytest.raises(SystemExit):
        parse(['1.0'])
