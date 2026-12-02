"""Each dog sees the other one as an obstacle (spec 2026-12-02, 4).

The LiDARs scan above the dogs' bodies, so this node reads both dogs' map -> base_footprint (the first dog's TF on
/tf, the second's on /dog2/tf) and publishes, for each, a virtual 360-degree scan of the other (peer_math):
/peer_scan for the first dog, /dog2/peer_scan for the second, frame base_footprint, 10 Hz.
No pose of the other dog yet: an all-clear scan. Its pose older than 1 s: the last pose, with a warning. So once a dog
has a pose of its own, its scan never stops and collision_monitor never stops it for a source without data. A dog
with no pose of its own (before its AMCL is up) gets no scan: there is no frame to put it in, and it is not
navigating then anyway.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException

from robot_dog_navigation.peer_math import BEAMS, SCAN_RANGE_MAX, PeerTracker, virtual_scan

DOGS = ((1, ''), (2, '/dog2'))  # (index, topic prefix)
PERIOD = 0.1  # s


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class PeerObstacles(Node):
    def __init__(self):
        super().__init__('peer_obstacles', parameter_overrides=[Parameter('use_sim_time', value=True)])
        dynamic = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
        static = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.buffers, self.trackers, self.pubs = {}, {}, {}
        for index, prefix in DOGS:
            buf = self.buffers[index] = Buffer()
            self.create_subscription(TFMessage, prefix + '/tf', lambda m, b=buf: self._tf(b, m, False), dynamic)
            self.create_subscription(TFMessage, prefix + '/tf_static', lambda m, b=buf: self._tf(b, m, True), static)
            self.trackers[index] = PeerTracker()
            self.pubs[index] = self.create_publisher(LaserScan, prefix + '/peer_scan', 10)
        self.create_timer(PERIOD, self._tick)

    @staticmethod
    def _tf(buf, msg, static):
        for t in msg.transforms:
            if static:
                buf.set_transform_static(t, 'peer_obstacles')
            else:
                buf.set_transform(t, 'peer_obstacles')

    def _pose(self, index):
        """((x, y, yaw), stamp msg) of the dog in its map, or None."""
        try:
            tf = self.buffers[index].lookup_transform('map', 'base_footprint', Time())
        except TransformException:
            return None
        p, q = tf.transform.translation, tf.transform.rotation
        return (p.x, p.y, yaw_of(q)), tf.header.stamp

    def _tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        poses = {index: self._pose(index) for index, _ in DOGS}
        for index, _ in DOGS:
            if poses[index] is not None:
                stamp = poses[index][1]
                self.trackers[index].update(poses[index][0][:2], stamp.sec + stamp.nanosec * 1e-9)
        for index, _ in DOGS:
            other = 2 if index == 1 else 1
            message = self.trackers[other].change(now)
            if message:
                self.get_logger().warn('dog%d：%s（dog%d）' % (index, message, other))
            if poses[index] is None:  # no pose of its own yet: nothing to put the scan in
                continue
            own, stamp = poses[index]
            scan = LaserScan()
            scan.header.frame_id, scan.header.stamp = 'base_footprint', stamp
            scan.angle_increment = 2.0 * math.pi / BEAMS
            scan.angle_min = -math.pi
            scan.angle_max = -math.pi + (BEAMS - 1) * scan.angle_increment
            scan.range_min, scan.range_max = 0.0, SCAN_RANGE_MAX
            scan.ranges = virtual_scan(own, self.trackers[other].current(now)[0])
            self.pubs[index].publish(scan)


def main():
    rclpy.init()
    node = PeerObstacles()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
