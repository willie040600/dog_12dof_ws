"""ROS side of the Isaac Sim navigation mode: robot_state_publisher, odom_footprint, scan_ground_filter, depth_cloud.

Start robot_dog_description/isaac/robot_dog_nav_sim.py first (it publishes /clock, /joint_states, /odom_gt,
/scan, /imu, /camera/*), then:  ros2 launch robot_dog_navigation bridge.launch.py [namespace:=dog2]
namespace:=dog2 is the second dog (spec 2026-12-02): its topics and its own TF tree on /dog2/tf, /dog2/tf_static.
odom:=drift makes /odom and the odom -> base_footprint TF drift like real leg odometry (spec 2026-12-17);
the settings are config/odom_drift.yaml, and /odom_gt stays the truth.
odom:=legs feeds them from the leg odometry instead (leg_odom.launch.py: noisy sensors, joints and IMU only).
"""
import os

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from robot_dog_navigation.launch_args import drift_seed, resolve_odom

TF = [('/tf', 'tf'), ('/tf_static', 'tf_static')]  # in the root namespace this is /tf, as before


def odom_footprint(context):
    share = get_package_share_directory('robot_dog_navigation')
    namespace = LaunchConfiguration('namespace').perform(context)
    try:
        mode = resolve_odom(LaunchConfiguration('odom').perform(context))
    except ValueError as e:
        raise RuntimeError(str(e)) from None
    parameters = [{'use_sim_time': True}]
    actions = []
    if mode == 'drift':
        settings = os.path.join(share, 'config', 'odom_drift.yaml')
        with open(settings) as f:
            base_seed = yaml.safe_load(f)['/**']['ros__parameters']['seed']
        parameters += [settings, {'drift': True, 'seed': drift_seed(namespace, base_seed)}]  # later entries win
    elif mode == 'legs':
        parameters += [{'legs': True}]
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'leg_odom.launch.py')),
                                                launch_arguments={'namespace': namespace}.items()))
    actions.append(Node(package='robot_dog_navigation', executable='odom_footprint_node', namespace=namespace, remappings=TF,
                        parameters=parameters))
    return actions


def generate_launch_description():
    urdf = os.path.join(get_package_share_directory('robot_dog_description'), 'urdf', 'robot_dog.urdf.xacro')
    robot_description = xacro.process_file(urdf, mappings={'sim_mode': 'none'}).toxml()
    sim_time = {'use_sim_time': True}
    ns = LaunchConfiguration('namespace')
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='', description="'' for the first dog, dog2 for the second"),
        DeclareLaunchArgument('odom', default_value='ideal', description='ideal: the true odometry; drift: a drifting one; legs: the leg odometry'),
        Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=ns, remappings=TF,
             parameters=[{'robot_description': robot_description}, sim_time]),
        OpaqueFunction(function=odom_footprint),
        Node(package='robot_dog_navigation', executable='scan_ground_filter_node', namespace=ns, remappings=TF,
             parameters=[sim_time]),
        # camera/depth/image_raw -> camera/depth/points for the local costmap (nothing without a camera)
        Node(package='robot_dog_navigation', executable='depth_cloud_node', namespace=ns, parameters=[sim_time]),
    ])
