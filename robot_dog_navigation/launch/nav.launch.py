"""robot_dog navigation (ROS side): bridge (TF, scan filter) + Nav2 with slam_toolbox or AMCL, and RViz on request.

Start robot_dog_description/isaac/robot_dog_nav_sim.py first, then
    ros2 launch robot_dog_navigation nav.launch.py [slam:=auto|True|False] [map:=<yaml>] [rviz:=true|false] [dogs:=1|2]
                                                   [odom:=ideal|drift|legs]
slam:=True builds the map while navigating; slam:=False localizes with AMCL on `map` (default maps/apartment.yaml);
auto (default) is True for one dog and False for two.
dogs:=2 (with the simulator's --dogs 2, spec 2026-12-02): a second Nav2 under /dog2 on the same map, and
peer_obstacles, so each dog avoids the other. Two dogs only localize: slam:=True is refused.
odom:=drift (spec 2026-12-17) feeds Nav2 a drifting odometry like a real dog's (settings: config/odom_drift.yaml)
instead of the simulator's true one; odom:=legs feeds it the leg odometry (joints and IMU with noise, spec 2026-12-17).
Evaluation still reads the true /odom_gt. Default ideal.
rviz:=true also opens RViz for the first dog (off by default, to save resources).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from robot_dog_navigation.launch_args import params_files, resolve_odom, resolve_slam


def dogs_and_nav2(context):
    share = get_package_share_directory('robot_dog_navigation')
    nav2 = get_package_share_directory('nav2_bringup')
    dogs = LaunchConfiguration('dogs').perform(context)
    try:
        slam = resolve_slam(dogs, LaunchConfiguration('slam').perform(context))
    except ValueError as e:
        raise RuntimeError(str(e)) from None
    odom = LaunchConfiguration('odom').perform(context)
    try:
        resolve_odom(odom)
    except ValueError as e:
        raise RuntimeError(str(e)) from None
    map_yaml = LaunchConfiguration('map').perform(context)
    files = params_files(dogs, share)
    first = LaunchConfiguration('params_file').perform(context) if dogs == '1' else files[0]

    def bridge(namespace):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'bridge.launch.py')),
                                        launch_arguments={'namespace': namespace, 'odom': odom}.items())

    def bringup(params, **extra):
        args = {'slam': str(slam), 'map': map_yaml, 'params_file': params, 'use_sim_time': 'true', 'autostart': 'true'}
        args.update(extra)
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'bringup_launch.py')),
                                        launch_arguments=args.items())

    actions = [bridge(''), bringup(first)]
    if dogs == '2':
        actions += [bridge('dog2'), bringup(files[1], namespace='dog2', use_namespace='true'),
                    Node(package='robot_dog_navigation', executable='peer_obstacles_node', output='screen')]
    return actions


def generate_launch_description():
    share = get_package_share_directory('robot_dog_navigation')
    return LaunchDescription([
        DeclareLaunchArgument('slam', default_value='auto',
                              description='auto: True for one dog, False for two; True: slam_toolbox; False: AMCL on map'),
        DeclareLaunchArgument('map', default_value=os.path.join(share, 'maps', 'apartment.yaml')),
        DeclareLaunchArgument('params_file', default_value=os.path.join(share, 'config', 'nav2_params.yaml'),
                              description='Nav2 parameters of a single dog (two dogs use their own files)'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('odom', default_value='ideal', description='ideal: the true odometry; drift: a drifting one; legs: the leg odometry'),
        DeclareLaunchArgument('dogs', default_value='1', description='1, or 2 with the simulator started with --dogs 2'),
        OpaqueFunction(function=dogs_and_nav2),
        Node(package='rviz2', executable='rviz2', arguments=['-d', os.path.join(share, 'rviz', 'nav.rviz')],
             parameters=[{'use_sim_time': True}], condition=IfCondition(LaunchConfiguration('rviz')), output='screen'),
    ])
