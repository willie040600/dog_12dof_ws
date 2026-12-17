import dataclasses
import os

import yaml

from robot_dog_navigation.odom_drift_math import DriftConfig

CONFIG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'odom_drift.yaml')


def test_drift_yaml_matches_the_defaults():
    """config/odom_drift.yaml is the file to edit; the dataclass defaults must be the same numbers."""
    with open(CONFIG) as f:
        params = yaml.safe_load(f)['/**']['ros__parameters']
    assert params == dataclasses.asdict(DriftConfig())
    assert all(isinstance(params[name], type(value)) for name, value in dataclasses.asdict(DriftConfig()).items())
