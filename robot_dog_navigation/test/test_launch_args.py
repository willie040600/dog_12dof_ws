import pytest

from robot_dog_navigation.launch_args import drift_seed, params_files, resolve_odom, resolve_slam


def test_slam_auto():
    assert resolve_slam('1', 'auto') is True
    assert resolve_slam('2', 'auto') is False
    assert resolve_slam('1', 'false') is False
    assert resolve_slam('1', 'True') is True
    assert resolve_slam('2', 'False') is False


def test_two_dogs_refuse_slam():
    with pytest.raises(ValueError, match='只支援定位模式'):
        resolve_slam('2', 'True')


def test_bad_values():
    for dogs, slam in (('3', 'auto'), ('0', 'auto'), ('1', 'maybe')):
        with pytest.raises(ValueError):
            resolve_slam(dogs, slam)


def test_params_files():
    assert params_files('1', '/s') == ['/s/config/nav2_params.yaml']
    assert params_files('2', '/s') == ['/s/config/nav2_params_dog1.yaml', '/s/config/nav2_params_dog2.yaml']


def test_resolve_odom():
    assert resolve_odom('ideal') == 'ideal'
    assert resolve_odom(' Drift ') == 'drift'
    assert resolve_odom('LEGS') == 'legs'
    for bad in ('real', ''):
        with pytest.raises(ValueError, match='只能是 ideal、drift 或 legs'):
            resolve_odom(bad)


def test_drift_seed():
    assert drift_seed('', 1) == 1
    assert drift_seed('dog2', 1) == 2
    assert drift_seed('', 7) == 7
    assert drift_seed('dog2', 7) == 8
    with pytest.raises(ValueError):
        drift_seed('dog3', 1)
