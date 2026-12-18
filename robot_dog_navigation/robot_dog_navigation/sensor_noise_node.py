"""/imu and /joint_states with noise, as /imu_noisy and /joint_states_noisy (spec 2026-12-17, leg odometry).

Only leg_odom_node reads these; robot_state_publisher, the policy and the evaluators keep the true topics.
The noise model and its settings (config/sensor_noise.yaml) are in sensor_noise_math.py.
"""
import copy

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState

from robot_dog_navigation.dataclass_params import declare_dataclass
from robot_dog_navigation.joint_state_check import joint_state_problem
from robot_dog_navigation.sensor_noise_math import NoiseConfig, SensorNoise


class SensorNoiseNode(Node):
    def __init__(self):
        super().__init__('sensor_noise_node')
        config = declare_dataclass(self, NoiseConfig)
        self.noise = SensorNoise(config)
        self.get_logger().info('sensor noise: seed %d, starting z gyro bias %.2e rad/s' % (config.seed, self.noise.bias))
        self.imu_pub = self.create_publisher(Imu, 'imu_noisy', 10)
        self.joint_pub = self.create_publisher(JointState, 'joint_states_noisy', 10)
        self.create_subscription(Imu, 'imu', self.on_imu, 10)
        self.create_subscription(JointState, 'joint_states', self.on_joints, 10)

    def on_imu(self, msg):
        o, g, s = msg.orientation, msg.angular_velocity, msg.header.stamp
        q, gyro = self.noise.imu(s.sec + s.nanosec * 1e-9, (o.x, o.y, o.z, o.w), (g.x, g.y, g.z))
        out = copy.deepcopy(msg)
        out.orientation.x, out.orientation.y, out.orientation.z, out.orientation.w = q
        out.angular_velocity.x, out.angular_velocity.y, out.angular_velocity.z = gyro
        self.imu_pub.publish(out)

    def on_joints(self, msg):
        problem = joint_state_problem(msg.name, msg.position, msg.velocity, msg.effort)
        if problem:
            self.get_logger().warning('/joint_states is not consistent (%s): message dropped, no noise added' % problem, throttle_duration_sec=5.0)
            return
        out = copy.deepcopy(msg)
        out.position, out.velocity = self.noise.joints(msg.position, msg.velocity)
        if len(msg.effort):
            out.effort = self.noise.efforts(msg.effort)
        self.joint_pub.publish(out)


def main():
    rclpy.init()
    node = SensorNoiseNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
