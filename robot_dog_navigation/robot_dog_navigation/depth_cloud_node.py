"""The camera's depth image as a thinned point cloud for the local costmap (spec 2026-12-17).

The 2D LiDAR sits 0.31 m up and the body is 0.27 m tall, so anything lower (a plant pot, shoes, a low stool) passes
under its beams. The camera sees it: this node turns camera/depth/image_raw (32FC1 metres, or 16UC1 millimetres) and
camera/camera_info into camera/depth/points (sensor_msgs/PointCloud2 in the image's frame, with the image's stamp),
one point per 8x8 pixels; the local costmap's voxel layer does the transform, the height band and the clearing.
Without a camera (the simulator's --no-camera) it publishes nothing and the costmap goes on with the LiDAR alone.
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32

from robot_dog_navigation.depth_cloud_math import STRIDE, decode_depth, depth_to_points


class DepthCloud(Node):
    def __init__(self):
        super().__init__('depth_cloud')
        self.stride = self.declare_parameter('stride', STRIDE).value
        self.K, self.warned = None, set()
        self.pub = self.create_publisher(PointCloud2, 'camera/depth/points', 2)
        self.create_subscription(CameraInfo, 'camera/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, 'camera/depth/image_raw', self.on_depth, qos_profile_sensor_data)

    def on_info(self, msg):
        self.K = tuple(msg.k)

    def _warn_once(self, key, text):
        if key not in self.warned:
            self.warned.add(key)
            self.get_logger().warning(text)

    def on_depth(self, msg):
        if self.K is None:
            self._warn_once('info', 'no camera_info yet: depth images are dropped until it comes')
            return
        depth = decode_depth(msg.encoding, msg.width, msg.height, msg.step, msg.data, bool(msg.is_bigendian))
        if depth is None:
            self._warn_once(msg.encoding, 'depth encoding %s is not 32FC1 or 16UC1: dropped' % msg.encoding)
            return
        self.pub.publish(create_cloud_xyz32(msg.header, depth_to_points(depth, self.K, stride=self.stride)))


def main():
    rclpy.init()
    node = DepthCloud()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
