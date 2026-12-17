import dataclasses
import os

import yaml

from robot_dog_navigation.sensor_noise_math import NoiseConfig

CONFIG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'sensor_noise.yaml')


def test_sensor_noise_yaml_matches_the_defaults():
    """config/sensor_noise.yaml is the file to edit; the dataclass defaults must be the same numbers."""
    with open(CONFIG) as f:
        params = yaml.safe_load(f)['/**']['ros__parameters']
    assert params == dataclasses.asdict(NoiseConfig())
    assert all(isinstance(params[name], type(value)) for name, value in dataclasses.asdict(NoiseConfig()).items())
