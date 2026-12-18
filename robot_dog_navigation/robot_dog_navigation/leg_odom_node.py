"""Leg odometry: /legs_odom (odom -> base_footprint, planar) and /legs/base_lin_vel from the noisy joints and IMU (spec 2026-12-17).

Reads /joint_states_noisy (positions, velocities and the efforts: which feet stand comes from the calf torque) and /imu_noisy (sensor_noise_node) and the latest /odom_gt, only for the start pose (the first one, and after a clock restart: a pose from the same time)
(on the real dog that start is AMCL's initial pose). The method and its settings (config/leg_odometry.yaml)
are in leg_odometry_math.py. odom_footprint_node turns /legs_odom into /odom and the TF when odom:=legs.
"""
import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState

from robot_dog_navigation.dataclass_params import declare_dataclass
from robot_dog_navigation.joint_state_check import joint_state_problem
from robot_dog_navigation.footprint_math import rpy_to_quat, split_footprint
from robot_dog_navigation.leg_kinematics_math import load_legs
from robot_dog_navigation.leg_odometry_math import LegConfig, LegOdometry, stale_input


class LegOdomNode(Node):
    def __init__(self):
        super().__init__('leg_odom_node')
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.footprint_frame = self.declare_parameter('footprint_frame', 'base_footprint').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        urdf = self.declare_parameter('robot_description', '').value
        if not urdf:
            raise ValueError('leg_odom_node needs the robot_description parameter (the URDF text)')
        self.odo = LegOdometry(load_legs(urdf), declare_dataclass(self, LegConfig))
        self.truth = None      # (stamp in s, (x, y, yaw)) of the latest /odom_gt
        self.max_gap = self.odo.config.max_gap
        self.imu = None        # the latest /imu_noisy
        self.pub = self.create_publisher(Odometry, 'legs_odom', 10)
        self.vel_pub = self.create_publisher(TwistStamped, 'legs/base_lin_vel', 10)
        self.create_subscription(Odometry, 'odom_gt', self.on_gt, 10)
        self.create_subscription(Imu, 'imu_noisy', self.on_imu, 10)
        self.create_subscription(JointState, 'joint_states_noisy', self.on_joints, 10)

    def on_gt(self, msg):
        p, o, s = msg.pose.pose.position, msg.pose.pose.orientation, msg.header.stamp
        self.truth = (s.sec + s.nanosec * 1e-9, split_footprint((p.x, p.y, p.z), (o.x, o.y, o.z, o.w))[0])

    def on_imu(self, msg):
        self.imu = msg

    def on_joints(self, msg):
        if self.imu is None:
            return
        stamp = msg.header.stamp
        t = stamp.sec + stamp.nanosec * 1e-9
        stale = stale_input(t, self.truth[0] if self.truth else None, self.imu.header.stamp.sec + self.imu.header.stamp.nanosec * 1e-9,
                            self.max_gap, truth_needed=self.odo.needs_truth(t))
        if stale:
            self.get_logger().warning('the latest /%s is missing or not from the same time as /joint_states_noisy (the sensor stopped, or the clock jumped?): message dropped'
                                      % ('odom_gt' if stale == 'odom_gt' else 'imu_noisy'), throttle_duration_sec=5.0)
            return
        problem = joint_state_problem(msg.name, msg.position, msg.velocity, msg.effort)
        if problem:
            self.get_logger().warning('/joint_states_noisy is not consistent (%s): message dropped' % problem, throttle_duration_sec=5.0)
            return
        if len(msg.effort) != len(msg.name):
            self.get_logger().warning('/joint_states_noisy has no joint efforts: the leg odometry needs the calf torque to tell which feet stand; message dropped', throttle_duration_sec=5.0)
            return
        o, g = self.imu.orientation, self.imu.angular_velocity
        restarts = self.odo.restarts
        try:
            s = self.odo.update(t, dict(zip(msg.name, msg.position)),
                                dict(zip(msg.name, msg.velocity)), dict(zip(msg.name, msg.effort)), (o.x, o.y, o.z, o.w), (g.x, g.y, g.z), self.truth[1] if self.truth else (0.0, 0.0, 0.0))
        except KeyError as e:
            self.get_logger().warning('joint %s is missing from /joint_states_noisy: message dropped' % e, throttle_duration_sec=5.0)
            return
        if self.odo.restarts != restarts:
            self.get_logger().warning('the clock went back (simulator restarted?): the leg odometry starts over from the true pose')
        if self.odo.lost_contact:
            self.get_logger().warning('no foot has stood for more than hold_time: the leg odometry is not integrating (is the dog lifted, or do the calf efforts read zero?)', throttle_duration_sec=5.0)
        out = Odometry()
        out.header.stamp = stamp
        out.header.frame_id = self.odom_frame
        out.child_frame_id = self.footprint_frame
        out.pose.pose.position.x, out.pose.pose.position.y = s.x, s.y
        q = rpy_to_quat(0.0, 0.0, s.yaw)
        out.pose.pose.orientation.x, out.pose.pose.orientation.y = q[0], q[1]
        out.pose.pose.orientation.z, out.pose.pose.orientation.w = q[2], q[3]
        out.twist.twist.linear.x, out.twist.twist.linear.y, out.twist.twist.angular.z = s.vx, s.vy, s.wz
        self.pub.publish(out)
        vel = TwistStamped()
        vel.header.stamp = stamp
        vel.header.frame_id = self.base_frame
        vel.twist.linear.x, vel.twist.linear.y, vel.twist.linear.z = self.odo.body_velocity
        self.vel_pub.publish(vel)


def main():
    rclpy.init()
    node = LegOdomNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
