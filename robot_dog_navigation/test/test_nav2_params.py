import copy
import math
import os
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(HERE, '..', 'config')
sys.path.insert(0, CONFIG)
sys.path.insert(0, os.path.join(HERE, '..', '..', 'robot_dog_description', 'isaac'))

import make_nav2_params as gen  # noqa: E402
from robot_dog_navigation.nav_goals import clearance, load_truth, reachable  # noqa: E402
from robot_dog_sim.dogs import DOG2_SPAWN  # noqa: E402

BASE = gen.build()
DOG1 = gen.for_dog(BASE, '', '/peer_scan', None)
DOG2 = gen.for_dog(BASE, '/dog2', '/dog2/peer_scan', gen.DOG2_START)


def costmap(p, name):
    return p[name][name]['ros__parameters']


def monitor(p):
    return p['collision_monitor']['ros__parameters']


def without_peer(p):
    p = copy.deepcopy(p)
    for name in ('local_costmap', 'global_costmap'):
        c = costmap(p, name)
        c['plugins'].remove('peer_layer')
        del c['peer_layer']
    m = monitor(p)
    m['observation_sources'].remove('peer')
    del m['peer']
    return p


def topics(node, path=()):
    """(path, value) of every string under a key ending in 'topic'."""
    if isinstance(node, dict):
        for k, v in node.items():
            if isinstance(v, str) and k.endswith('topic'):
                yield path + (k,), v
            else:
                yield from topics(v, path + (k,))
    elif isinstance(node, list):
        for i, v in enumerate(node):
            yield from topics(v, path + (i,))


def load(name):
    with open(os.path.join(CONFIG, name)) as f:
        return yaml.safe_load(f)


def test_single_dog_file_is_unchanged():
    assert load('nav2_params.yaml') == BASE


def test_dog1_only_adds_the_peer():
    assert without_peer(DOG1) == BASE


def test_peer_layer_in_both_costmaps():
    for params, topic in ((DOG1, '/peer_scan'), (DOG2, '/dog2/peer_scan')):
        for name in ('local_costmap', 'global_costmap'):
            c = costmap(params, name)
            assert c['plugins'].index('peer_layer') == c['plugins'].index('inflation_layer') - 1
            layer = c['peer_layer']
            assert layer['plugin'] == 'nav2_costmap_2d::ObstacleLayer' and layer['observation_sources'] == 'peer'
            assert layer['peer']['topic'] == topic and layer['peer']['data_type'] == 'LaserScan'
            assert layer['peer']['clearing'] and layer['peer']['marking'] and layer['peer']['inf_is_valid']


def test_inf_beams_clear_but_never_mark():
    # Nav2 turns an inf range into range_max - eps; if that were within obstacle_max_range every empty beam would
    # mark a point (measured live: a 3 m ring of obstacles around the dog, no plan to the second bedroom)
    from robot_dog_navigation.peer_math import RANGE_MAX, SCAN_RANGE_MAX
    for params in (DOG1, DOG2):
        for name in ('local_costmap', 'global_costmap'):
            peer = costmap(params, name)['peer_layer']['peer']
            assert peer['obstacle_max_range'] == RANGE_MAX == 3.0
            assert peer['raytrace_max_range'] == SCAN_RANGE_MAX > RANGE_MAX + 0.1


def test_collision_monitor_sees_the_peer():
    for params, topic in ((DOG1, '/peer_scan'), (DOG2, '/dog2/peer_scan')):
        m = monitor(params)
        assert 'peer' in m['observation_sources']
        assert m['peer']['type'] == 'scan' and m['peer']['topic'] == topic and m['peer']['enabled']


def test_dog2_topics_all_under_dog2():
    absolute = [(path, value) for path, value in topics(DOG2) if value.startswith('/')]
    assert absolute, 'expected absolute topics (the costmap scan sources)'
    assert all(value.startswith('/dog2/') for _, value in absolute), absolute


def test_dog1_topics_unchanged():
    assert dict(topics(without_peer(DOG1))) == dict(topics(BASE))


def test_dog2_starts_at_its_spawn():
    pose = DOG2['amcl']['ros__parameters']['initial_pose']
    assert pose == {'x': -1.5, 'y': 2.0, 'z': 0.0, 'yaw': -math.pi / 2}
    assert gen.DOG2_START == DOG2_SPAWN
    assert DOG1['amcl']['ros__parameters']['initial_pose'] == BASE['amcl']['ros__parameters']['initial_pose']


def test_dog2_spawn_is_free():
    body = load_truth('apartment_body')
    x, y, _ = gen.DOG2_START
    assert reachable(body, x, y)
    assert clearance(body, x, y) >= 0.5
    assert math.hypot(x, y) >= 2.0


def test_committed_files_match_the_generator():
    assert load('nav2_params_dog1.yaml') == DOG1
    assert load('nav2_params_dog2.yaml') == DOG2


def test_lateral_odom_speed_reaches_mppi():
    # controller_server zeroes odom speeds below min_*_velocity_threshold before MPPI and the goal checker see them;
    # the Nav2 default 0.5 for y is above this Omni model's vy_max, so MPPI always started its rollouts at vy = 0
    for params in (BASE, DOG1, DOG2):
        ctrl = params['controller_server']['ros__parameters']
        assert ctrl['min_y_velocity_threshold'] == ctrl['min_x_velocity_threshold'] == 0.001
        assert ctrl['min_y_velocity_threshold'] < ctrl['FollowPath']['vy_max']


def test_depth_cloud_in_the_local_voxel_layer_only():
    # the camera sees what passes under the LiDAR (0.31 m up, the body is 0.27 m tall); the global costmap's 2D
    # ObstacleLayer would clear those marks again with every LiDAR beam that passes over them
    for params, topic in ((BASE, '/camera/depth/points'), (DOG1, '/camera/depth/points'),
                          (DOG2, '/dog2/camera/depth/points')):
        voxel = costmap(params, 'local_costmap')['voxel_layer']
        assert voxel['observation_sources'].split() == ['scan', 'depth']
        depth = voxel['depth']
        assert depth['topic'] == topic and depth['data_type'] == 'PointCloud2'
        assert depth['marking'] and depth['clearing']
        glob = costmap(params, 'global_costmap')['obstacle_layer']
        assert glob['observation_sources'] == 'scan'


def test_depth_floor_clears_but_never_marks():
    # observation_buffer keeps a source's points between its min and max height for marking AND clearing, and the
    # voxel layer then skips points below its own min_obstacle_height when marking: a source minimum under the floor
    # keeps the rays to the floor, which clear what stood there; the layer minimum keeps the floor itself unmarked
    voxel = costmap(BASE, 'local_costmap')['voxel_layer']
    depth = voxel['depth']
    assert depth['min_obstacle_height'] < 0.0 < voxel['min_obstacle_height'] == 0.05
    # a dog fits under tables and chair seats: the camera ignores what is higher than the dog plus a margin
    assert depth['max_obstacle_height'] == 0.40
    top = voxel['origin_z'] + voxel['z_resolution'] * voxel['z_voxels']
    assert top >= depth['max_obstacle_height']
    assert depth['obstacle_max_range'] == 2.0 and depth['raytrace_max_range'] == 2.5
    from robot_dog_navigation.depth_cloud_math import MAX_RANGE
    assert MAX_RANGE >= depth['raytrace_max_range']
