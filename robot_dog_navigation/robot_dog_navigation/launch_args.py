"""nav.launch.py's choices for one or two dogs (spec 2026-12-02, 4). Plain Python."""
import os

TWO_DOGS_NO_SLAM = '兩隻狗只支援定位模式（slam:=False），因為 slam_toolbox 會讓兩隻各建一張地圖。'


def resolve_slam(dogs, slam):
    """slam 'auto' | 'True' | 'False' (any case) for dogs '1' | '2' -> bool; auto is True for one dog, False for two."""
    if dogs not in ('1', '2'):
        raise ValueError('dogs:=%s：只能是 1 或 2' % dogs)
    value = slam.strip().lower()
    if value not in ('auto', 'true', 'false'):
        raise ValueError('slam:=%s：只能是 auto、True 或 False' % slam)
    if value == 'auto':
        return dogs == '1'
    if dogs == '2' and value == 'true':
        raise ValueError(TWO_DOGS_NO_SLAM)
    return value == 'true'


def params_files(dogs, share):
    """The Nav2 parameter file of each dog, first dog first."""
    config = os.path.join(share, 'config')
    if dogs == '1':
        return [os.path.join(config, 'nav2_params.yaml')]
    return [os.path.join(config, 'nav2_params_dog1.yaml'), os.path.join(config, 'nav2_params_dog2.yaml')]


def resolve_odom(odom):
    """odom 'ideal' | 'drift' | 'legs' (any case) -> that name (specs 2026-12-17: drift, leg odometry)."""
    value = odom.strip().lower()
    if value not in ('ideal', 'drift', 'legs'):
        raise ValueError('odom:=%s：只能是 ideal、drift 或 legs' % odom)
    return value


def drift_seed(namespace, base):
    """The drift's random seed of the dog in `namespace` ('' first dog, 'dog2' second): the second dog drifts differently."""
    if namespace not in ('', 'dog2'):
        raise ValueError('namespace:=%s：只能是空字串或 dog2' % namespace)
    return base + (1 if namespace == 'dog2' else 0)
