"""The leg odometry's two nodes: sensor_noise_node (noisy /imu and /joint_states) and leg_odom_node (/legs_odom).

ros2 launch robot_dog_navigation leg_odom.launch.py [namespace:=dog2]
bridge.launch.py odom:=legs starts this itself; started alone it only watches (nothing feeds /odom), which is how the
estimator is measured against the truth while Nav2 still runs on the true odometry.
"""
import os

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from robot_dog_navigation.launch_args import drift_seed


def leg_odom_nodes(context):
    share = get_package_share_directory('robot_dog_navigation')
    namespace = LaunchConfiguration('namespace').perform(context)
    urdf = os.path.join(get_package_share_directory('robot_dog_description'), 'urdf', 'robot_dog.urdf.xacro')
    robot_description = xacro.process_file(urdf, mappings={'sim_mode': 'none'}).toxml()
    noise = os.path.join(share, 'config', 'sensor_noise.yaml')
    with open(noise) as f:
        base_seed = yaml.safe_load(f)['/**']['ros__parameters']['seed']
    sim_time = {'use_sim_time': True}
    return [
        Node(package='robot_dog_navigation', executable='sensor_noise_node', namespace=namespace,
             parameters=[sim_time, noise, {'seed': drift_seed(namespace, base_seed)}]),   # later entries win
        Node(package='robot_dog_navigation', executable='leg_odom_node', namespace=namespace,
             parameters=[sim_time, os.path.join(share, 'config', 'leg_odometry.yaml'), {'robot_description': robot_description}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='', description="'' for the first dog, dog2 for the second"),
        OpaqueFunction(function=leg_odom_nodes),
    ])
