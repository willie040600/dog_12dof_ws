"""Navigation mode: the trained policy walks robot_dog in Isaac Sim, driven by /cmd_vel (spec 5).

Runs the policy in lockstep with physics (stepping.Lockstep + policy_runner.PolicyRunner) and exposes
the robot to ROS 2 like a wheeled base:
  subscribes /cmd_vel (geometry_msgs/Twist; zero after 0.5 s without messages, clipped to training ranges)
  publishes  /clock /joint_states /imu /scan /camera/image_raw /camera/camera_info
             /odom_gt (nav_msgs/Odometry odom -> base_link, ground truth; twist in base_link)
No TF: robot_dog_navigation's bridge.launch.py publishes it from /odom_gt and /joint_states.
--dogs 2 adds a second dog with the same sensors under /dog2 (spec 2026-12-02); its odom starts at its spawn point.

  source /opt/ros/jazzy/setup.bash
  cd ~/IsaacLab && uv run --extra isaacsim python <path>/robot_dog_nav_sim.py [--headless] [--no-camera] [--hold] [--dogs 2]
"""
import argparse
import glob
import os
import sys
import tempfile
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from robot_dog_sim.robot_spec import (CAMERA_HFOV, CAMERA_SIZE, CAMERA_XYZ, DEFAULT_URDF, IMU_XYZ,  # noqa: E402
                                      LASER_XYZ, LIDAR_RANGE)
from robot_dog_sim.util import log, require_ros_jazzy, sim_time_to_stamp, try_step  # noqa: E402

policies = sorted(glob.glob(os.path.join(HERE, 'policies', '*', 'policy.json')))
parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
parser.add_argument('--policy', default=os.path.dirname(policies[-1]) if policies else None,
                    help='folder with policy.pt + policy.json (default: last one under isaac/policies/)')
parser.add_argument('--world', help='USD to load instead of the apartment (gets the same collision and friction, not shifted)')
parser.add_argument('--usd-dir', default=os.path.join(tempfile.gettempdir(), 'robot_dog_isaac_usd'))
parser.add_argument('--headless', action='store_true')
parser.add_argument('--no-camera', action='store_true')
parser.add_argument('--hold', action='store_true',
                    help='freeze the standing pose after 0.3 s of zero command (default: the policy keeps standing;\n'
                         'freezing it made the dog lurch when it had just stopped)')
parser.add_argument('--max-frames', type=int, default=0, help='exit after this many cycles (0: run until closed)')
parser.add_argument('--dogs', type=int, choices=(1, 2), default=1,
                    help='2: a second dog under /dog2, spawned in the master bedroom (default 1)')
args, _ = parser.parse_known_args()
require_ros_jazzy()
if not args.policy:
    log('no policy found under %s/policies; pass --policy' % HERE)
    raise SystemExit(1)

from isaacsim import SimulationApp  # noqa: E402  must start before any other omni import

simulation_app = SimulationApp({'headless': args.headless})

from isaacsim.core.experimental.prims import Articulation  # noqa: E402

from robot_dog_sim import apartment, kit, ros_graph, sensors, world  # noqa: E402
from robot_dog_sim.command_buffer import CommandBuffer  # noqa: E402
from robot_dog_sim.dogs import dogs, to_spawn_frame, topic  # noqa: E402
from robot_dog_sim.observations import quat_rotate_inverse_wxyz  # noqa: E402
from robot_dog_sim.policy_meta import load_policy_meta  # noqa: E402
from robot_dog_sim.policy_runner import PolicyRunner  # noqa: E402
from robot_dog_sim.robot import (apply_policy_dof_settings, author_policy_physics, convert_urdf,  # noqa: E402
                                 load_robot, robot_parts)
from robot_dog_sim.stepping import Lockstep  # noqa: E402

kit.enable_extensions()
stage = kit.new_stage(simulation_app)


def make_ros_node(robots, lock):
    """One node for all dogs: each dog's /cmd_vel feeds its own buffer; returns (rclpy, node, executor, Odometry)
    and sets robot['odom_pub'] for every dog."""
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry

    from rclpy.executors import SingleThreadedExecutor

    rclpy.init()
    node = rclpy.create_node('robot_dog_nav_sim')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    for robot in robots:
        buffer = robot['buffer']
        node.create_subscription(Twist, topic(robot['dog'], '/cmd_vel'), lambda m, b=buffer: b.update(
            (m.linear.x, m.linear.y, m.angular.z), lock.sim_time), 10)
        robot['odom_pub'] = node.create_publisher(Odometry, topic(robot['dog'], '/odom_gt'), 10)
    return rclpy, node, executor, Odometry


def odom_message(Odometry, runner, t, dog):
    """Ground truth in the dog's odom frame: the world for the first dog, its spawn frame for the second."""
    msg = Odometry()
    msg.header.stamp.sec, msg.header.stamp.nanosec = sim_time_to_stamp(t)
    msg.header.frame_id, msg.child_frame_id = 'odom', 'base_link'
    p, q = to_spawn_frame(runner.base_pos.tolist(), runner.base_quat.tolist(), dog.spawn_xy, dog.spawn_yaw)  # q wxyz
    msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = p
    o = msg.pose.pose.orientation
    o.w, o.x, o.y, o.z = q
    v = quat_rotate_inverse_wxyz(runner.base_quat, runner.lin_vel_w).tolist()
    w = quat_rotate_inverse_wxyz(runner.base_quat, runner.ang_vel_w).tolist()
    msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z = v
    msg.twist.twist.angular.x, msg.twist.twist.angular.y, msg.twist.twist.angular.z = w
    return msg


def add_dog(dog, usd_path, meta):
    """The dog's prim, physics and sensors on the stage (before the timeline plays); None if it cannot navigate."""
    root = load_robot(stage, simulation_app, usd_path, meta['spawn_height'], dog.prim, dog.spawn_xy, dog.spawn_yaw)
    art_prim, base, joints = robot_parts(root)
    author_policy_physics(root, art_prim, meta)
    art_path, base_path = art_prim.GetPath().pathString, base.GetPath().pathString
    graph_root = dog.graph_root
    try_step('joint states -> %s' % topic(dog, '/joint_states'), lambda: ros_graph.joint_state_graph(
        stage, art_path, topic(dog, '/joint_states'), graph_root=graph_root))
    try_step('IMU -> %s' % topic(dog, '/imu'), lambda: ros_graph.imu_graph(
        stage, sensors.create_imu(stage, base_path, IMU_XYZ), topic=topic(dog, '/imu'), graph_root=graph_root))
    lidar = []
    if not try_step('LiDAR -> %s' % topic(dog, '/scan'), lambda: lidar.extend(sensors.create_lidar(
            stage, base_path, LASER_XYZ, LIDAR_RANGE, prefix=dog.topic_prefix))) or lidar[1] != 'laser_scan':
        log('navigation needs a 2D LiDAR on %s (got %s); exiting' % (topic(dog, '/scan'), lidar[2] if lidar else 'none'))
        return None
    try_step('LiDAR graph', lambda: ros_graph.lidar_graph(stage, *lidar, graph_root=graph_root))
    if args.no_camera:
        log('camera disabled (--no-camera)')
    else:
        try_step('camera -> %s' % topic(dog, '/camera/image_raw'), lambda: ros_graph.camera_graph(
            stage, sensors.create_camera(stage, base_path, CAMERA_XYZ, CAMERA_HFOV, CAMERA_SIZE), CAMERA_SIZE,
            topic=topic(dog, '/camera/image_raw'), info_topic=topic(dog, '/camera/camera_info'),
            depth_topic=topic(dog, '/camera/depth/image_raw'), frame_skip=2, graph_root=graph_root))
    return {'dog': dog, 'art_path': art_path}


def main():
    policy_dir = os.path.abspath(os.path.expanduser(args.policy))
    meta = load_policy_meta(os.path.join(policy_dir, 'policy.json'))
    log('policy %s (%s)' % (os.path.basename(policy_dir), meta['checkpoint']))
    if args.world:
        log('world %s: %d collision meshes' % (args.world, world.usd_world(stage, meta, args.world)))
    else:
        log('apartment: %d collision meshes' % world.apartment_world(stage, meta))
        if not args.headless:
            try_step('viewport start view', lambda: world.set_view(apartment.VIEW_EYE, apartment.VIEW_TARGET))
    usd_path = convert_urdf(DEFAULT_URDF, args.usd_dir)
    try_step('clock', lambda: ros_graph.clock_graph(stage))
    robots = []
    for dog in dogs(args.dogs):
        robot = add_dog(dog, usd_path, meta)
        if robot is None:
            return 1
        robots.append(robot)

    lock = Lockstep(simulation_app, meta['sim_dt'], meta['decimation'])
    for robot in robots:
        dog = robot['dog']
        articulation = Articulation(robot['art_path'])
        robot['runner'] = PolicyRunner(meta, os.path.join(policy_dir, 'policy.pt'), articulation, hold=args.hold)
        apply_policy_dof_settings(articulation, meta, robot['runner'].dof_indices, dog.spawn_xy, dog.spawn_yaw)
        robot['buffer'] = CommandBuffer(meta['command_ranges'])
        robot['fallen'] = False
    rclpy, node, executor, Odometry = make_ros_node(robots, lock)
    log('running: /cmd_vel in, /odom_gt out')
    for robot in robots[1:]:
        dog = robot['dog']
        log('dog%d: %s in, %s out' % (dog.index, topic(dog, '/cmd_vel'), topic(dog, '/odom_gt')))

    def pre_physics():
        for robot in robots:
            robot['runner'].pre_physics()

    frames = 0
    while simulation_app.is_running() and (args.max_frames <= 0 or frames < args.max_frames):
        for _ in range(20 * len(robots)):  # handle every /cmd_vel received since the last cycle; buffers keep the newest
            executor.spin_once(timeout_sec=0.0)
        t = lock.sim_time
        for robot in robots:
            runner, dog = robot['runner'], robot['dog']
            runner.policy_step(robot['buffer'].get(t), t)
            robot['odom_pub'].publish(odom_message(Odometry, runner, t, dog))
            if runner.fallen and not robot['fallen']:
                log('%sFALLEN at t=%.2f s' % ('' if dog.index == 1 else 'dog%d ' % dog.index, t))
            robot['fallen'] = runner.fallen
        lock.step(pre_physics)
        frames += 1
    node.destroy_node()
    rclpy.shutdown()
    return 0


exit_code = 1
try:
    exit_code = main()
except Exception:
    traceback.print_exc()  # close() ends the process with _exit(), so print before it
finally:
    simulation_app.close(exit_code=exit_code)
