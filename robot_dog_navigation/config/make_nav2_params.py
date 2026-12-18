"""Generate nav2_params.yaml from Jazzy's nav2_bringup defaults plus robot_dog's changes (spec 6.3-6.4).

Also nav2_params_dog1.yaml and nav2_params_dog2.yaml for two dogs (spec 2026-12-02, 4): the same values, the other
dog as an obstacle layer and a collision_monitor source, and for the second dog every absolute topic under /dog2 and
AMCL starting at its spawn point. One file cannot serve both: Jazzy's costmap nodes live in <ns>/local_costmap, so a
relative source topic would resolve to /local_costmap/scan_filtered.

Every change from the defaults is in this file; regenerate after a Nav2 upgrade:
    python3 robot_dog_navigation/config/make_nav2_params.py
"""
import copy
import math
import os

import yaml

NAV2 = '/opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml'
SLAM = '/opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_async.yaml'
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, 'nav2_params.yaml')

FOOTPRINT = '[[0.22, 0.16], [0.22, -0.16], [-0.22, -0.16], [-0.22, 0.16]]'  # body + splayed feet (m)
LASER_MAX = 15.0  # robot_dog_sim.robot_spec.LIDAR_RANGE
DOG2_START = (-1.5, 2.0, -math.pi / 2)  # robot_dog_sim.dogs.DOG2_SPAWN (world = map)
PEER_RANGE = 3.0   # m; peer_math.RANGE_MAX: the virtual scan's farthest hit, the peer layer's marking range
PEER_SCAN_MAX = 3.5  # m; peer_math.SCAN_RANGE_MAX: its range_max and clearing range, above the marking range so
                     # the inf beams (range_max - eps in Nav2) clear without marking


def walk(node, fn):
    if isinstance(node, dict):
        for k in list(node):
            fn(node, k)
            walk(node[k], fn)
    elif isinstance(node, list):
        for v in node:
            walk(v, fn)


def common(d, k):
    if k in ('robot_base_frame', 'base_frame_id', 'base_frame', 'global_frame_id') and d[k] == 'base_link':
        d[k] = 'base_footprint'
    if k == 'use_sim_time':
        d[k] = True
    if k == 'transform_tolerance':
        d[k] = 0.5


def add_depth_source(voxel):
    """The camera's depth cloud (depth_cloud_node) next to the LiDAR scan in the local costmap's voxel layer, for what
    passes under the LiDAR (0.31 m up; the body is 0.27 m tall).
    A source's height band keeps points for marking AND clearing; the layer's own minimum then skips the points below
    it when marking. So the source minimum is under the floor (rays to the floor stay, and they clear what stood
    there) and the layer minimum above it (the floor itself is never marked). The source maximum is the dog's height
    plus a margin: table tops and chair seats the dog walks under must not become walls."""
    voxel['min_obstacle_height'] = 0.05
    voxel['observation_sources'] = 'scan depth'
    voxel['depth'] = {'topic': '/camera/depth/points', 'data_type': 'PointCloud2', 'marking': True, 'clearing': True,
                      'min_obstacle_height': -0.05, 'max_obstacle_height': 0.40, 'obstacle_min_range': 0.0,
                      'obstacle_max_range': 2.0, 'raytrace_min_range': 0.0, 'raytrace_max_range': 2.5}


def build():
    """nav2_params.yaml (one dog) as a dict."""
    p = yaml.safe_load(open(NAV2))
    p.pop('loopback_simulator', None)
    walk(p, common)

    amcl = p['amcl']['ros__parameters']
    amcl.update(robot_model_type='nav2_amcl::OmniMotionModel', scan_topic='scan_filtered', laser_max_range=LASER_MAX,
                set_initial_pose=True, initial_pose={'x': 0.0, 'y': 0.0, 'z': 0.0, 'yaw': 0.0},
                # /odom comes from the simulator's ground truth: with the default 0.2 the particles spread so much
                # that AMCL settled 0.32-0.36 m off in the apartment's master bedroom (the map there is within 2 cm)
                alpha1=0.05, alpha2=0.05, alpha3=0.05, alpha4=0.05, alpha5=0.05)

    ctrl = p['controller_server']['ros__parameters']
    ctrl['controller_frequency'] = 20.0
    # controller_server zeroes odom speeds below these before MPPI (its rollouts' first state) and the goal checker
    # see them; Nav2's 0.5 for y suits a diff-drive base and was above vy_max, so MPPI never saw the dog move sideways
    ctrl['min_y_velocity_threshold'] = ctrl['min_x_velocity_threshold']
    ctrl['general_goal_checker'].update(xy_goal_tolerance=0.10, yaw_goal_tolerance=0.25)
    mppi = ctrl['FollowPath']
    # walk head first: sideways only slowly, for the last few cm at a goal (DiffDrive, with no sidestep at all, got
    # stuck 0.2-0.3 m beside a goal it had overshot); no TwirlingCritic, which made crabbing cheaper than turning;
    # small vy_std, else the samples sit at the vy limit and the dog crabs ~8 deg while cruising
    mppi.update(motion_model='Omni', vx_max=0.5, vx_min=-0.1, vy_max=0.1, vy_std=0.05, wz_max=0.8)
    # MPPI's ax/ay/az limits stay at Nav2's 3.0 / 3.0 / 3.5 although velocity_smoother passes commands on at 1.0 / 1.0 /
    # 2.0: matching them (2026-12-17) made nav_eval 70% slower (92 s -> 157 s for the five goals), sideways 4% -> 10%,
    # and 3 "failed to make progress" instead of 1 (README, "速度與加速度")

    for name in ('local_costmap', 'global_costmap'):
        c = p[name][name]['ros__parameters']
        c.pop('robot_radius', None)
        c['footprint'] = FOOTPRINT
        # steep fall-off (MPPI's recommendation): the apartment's 0.8 m doorways are within 0.40 m of a jamb
        # everywhere, and with the default 3.0 every way through cost so much that MPPI stopped in front of them
        c['inflation_layer'].update(inflation_radius=0.35, cost_scaling_factor=10.0)
        layer = c['voxel_layer'] if 'voxel_layer' in c else c['obstacle_layer']
        layer['scan']['topic'] = '/scan_filtered'
        if 'voxel_layer' in c:
            add_depth_source(layer)

    vs = p['velocity_smoother']['ros__parameters']
    vs.update(max_velocity=[0.5, 0.1, 0.8], min_velocity=[-0.1, -0.1, -0.8], max_accel=[1.0, 1.0, 2.0],
              max_decel=[-1.0, -1.0, -2.0], deadband_velocity=[0.0, 0.0, 0.0])

    p['collision_monitor']['ros__parameters']['scan']['topic'] = '/scan_filtered'

    slam = yaml.safe_load(open(SLAM))['slam_toolbox']['ros__parameters']
    slam.update(use_sim_time=True, base_frame='base_footprint', odom_frame='odom', map_frame='map',
                scan_topic='/scan_filtered', max_laser_range=LASER_MAX, resolution=0.05, mode='mapping')
    p['slam_toolbox'] = {'ros__parameters': slam}
    return p


def _prefix_topics(node, prefix):
    if isinstance(node, dict):
        for k, v in node.items():
            if isinstance(v, str) and k.endswith('topic') and v.startswith('/'):
                node[k] = prefix + v
            else:
                _prefix_topics(v, prefix)
    elif isinstance(node, list):
        for v in node:
            _prefix_topics(v, prefix)


def for_dog(base, prefix, peer_topic, start):
    """The parameters of one of two dogs: base with every absolute topic under prefix, the other dog (peer_topic) as
    a costmap layer and a collision_monitor source, and AMCL starting at start = (x, y, yaw) unless it is None."""
    p = copy.deepcopy(base)
    _prefix_topics(p, prefix)
    for name in ('local_costmap', 'global_costmap'):
        c = p[name][name]['ros__parameters']
        c['plugins'].insert(c['plugins'].index('inflation_layer'), 'peer_layer')
        # its own layer, so the virtual scan's clearing beams never clear what the LiDAR marked
        c['peer_layer'] = {'plugin': 'nav2_costmap_2d::ObstacleLayer', 'enabled': True, 'observation_sources': 'peer',
                           'peer': {'topic': peer_topic, 'data_type': 'LaserScan', 'marking': True, 'clearing': True,
                                    'inf_is_valid': True, 'raytrace_max_range': PEER_SCAN_MAX,
                                    'obstacle_max_range': PEER_RANGE, 'raytrace_min_range': 0.0,
                                    'obstacle_min_range': 0.0, 'max_obstacle_height': 2.0}}
    m = p['collision_monitor']['ros__parameters']
    m['observation_sources'] = list(m['observation_sources']) + ['peer']
    m['peer'] = {'type': 'scan', 'topic': peer_topic, 'min_height': 0.15, 'max_height': 2.0, 'enabled': True}
    if start is not None:
        x, y, yaw = start
        p['amcl']['ros__parameters']['initial_pose'] = {'x': x, 'y': y, 'z': 0.0, 'yaw': yaw}
    return p


def write(path, params, what):
    with open(path, 'w') as f:
        f.write('# Generated by make_nav2_params.py from Jazzy nav2_bringup + slam_toolbox defaults%s; edit that script.\n'
                % what)
        yaml.safe_dump(params, f, sort_keys=False, default_flow_style=None, width=120)
    print('wrote', path)


def main():
    base = build()
    write(OUT, base, '')
    write(os.path.join(HERE, 'nav2_params_dog1.yaml'), for_dog(base, '', '/peer_scan', None), ' (first of two dogs)')
    write(os.path.join(HERE, 'nav2_params_dog2.yaml'), for_dog(base, '/dog2', '/dog2/peer_scan', DOG2_START),
          ' (second of two dogs, under /dog2)')


if __name__ == '__main__':
    main()
