import dataclasses
import os

import yaml

from robot_dog_navigation.leg_odometry_math import LegConfig

CONFIG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'leg_odometry.yaml')


def test_leg_odometry_yaml_matches_the_defaults():
    """config/leg_odometry.yaml is the file to edit; the dataclass defaults must be the same numbers."""
    with open(CONFIG) as f:
        params = yaml.safe_load(f)['/**']['ros__parameters']
    assert params == dataclasses.asdict(LegConfig())
    assert all(isinstance(params[name], type(value)) for name, value in dataclasses.asdict(LegConfig()).items())
