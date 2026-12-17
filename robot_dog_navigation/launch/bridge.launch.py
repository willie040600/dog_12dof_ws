"""ROS side of the Isaac Sim navigation mode: robot_state_publisher, odom_footprint, scan_ground_filter, depth_cloud.

Start robot_dog_description/isaac/robot_dog_nav_sim.py first (it publishes /clock, /joint_states, /odom_gt,
/scan, /imu, /camera/*), then:  ros2 launch robot_dog_navigation bridge.launch.py [namespace:=dog2]
namespace:=dog2 is the second dog (spec 2026-12-02): its topics and its own TF tree on /dog2/tf, /dog2/tf_static.
"""
import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

TF = [('/tf', 'tf'), ('/tf_static', 'tf_static')]  # in the root namespace this is /tf, as before


def generate_launch_description():
    urdf = os.path.join(get_package_share_directory('robot_dog_description'), 'urdf', 'robot_dog.urdf.xacro')
    robot_description = xacro.process_file(urdf, mappings={'sim_mode': 'none'}).toxml()
    sim_time = {'use_sim_time': True}
    ns = LaunchConfiguration('namespace')
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='', description="'' for the first dog, dog2 for the second"),
        Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=ns, remappings=TF,
             parameters=[{'robot_description': robot_description}, sim_time]),
        Node(package='robot_dog_navigation', executable='odom_footprint_node', namespace=ns, remappings=TF,
             parameters=[sim_time]),
        Node(package='robot_dog_navigation', executable='scan_ground_filter_node', namespace=ns, remappings=TF,
             parameters=[sim_time]),
        # camera/depth/image_raw -> camera/depth/points for the local costmap (nothing without a camera)
        Node(package='robot_dog_navigation', executable='depth_cloud_node', namespace=ns, parameters=[sim_time]),
    ])
