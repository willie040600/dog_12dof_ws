"""Send one dog a Nav2 goal and wait for the result (spec 2026-12-02, 4).

    ros2 run robot_dog_navigation send_goal [--ns dog2] x y [yaw_deg]
x, y in the map frame (m); yaw in degrees (default 0). Ctrl+C cancels the goal. Exit code 0 when it arrived.
"""
import argparse
import math
import sys
import time


def parse(argv):
    """(namespace, x, y, yaw in rad) from the command line."""
    parser = argparse.ArgumentParser(prog='send_goal', description=__doc__.split('\n')[0])
    parser.add_argument('--ns', default='', help="the dog's namespace: '' for the first dog, dog2 for the second")
    parser.add_argument('x', type=float)
    parser.add_argument('y', type=float)
    parser.add_argument('yaw_deg', type=float, nargs='?', default=0.0)
    args = parser.parse_args(argv)
    return args.ns, args.x, args.y, math.radians(args.yaw_deg)


def main(argv=None):
    import rclpy
    from nav2_simple_commander.robot_navigator import BasicNavigator
    from rclpy.parameter import Parameter
    from rclpy.utilities import remove_ros_args

    from robot_dog_navigation.nav_eval import make_pose

    ns, x, y, yaw = parse(remove_ros_args(sys.argv)[1:] if argv is None else argv)
    rclpy.init()
    nav = BasicNavigator(node_name='send_goal', namespace=ns)
    nav.set_parameters([Parameter('use_sim_time', value=True)])
    code = 1
    try:
        if not nav.goToPose(make_pose(nav, x, y, yaw)):
            print('Nav2 拒絕了這個目標', flush=True)
            return 1
        while not nav.isTaskComplete():
            time.sleep(0.1)
        result = nav.getResult().name
        print(result, flush=True)
        code = 0 if result == 'SUCCEEDED' else 1
    except KeyboardInterrupt:
        nav.cancelTask()
        print('CANCELED', flush=True)
    finally:
        nav.destroy_node()
        rclpy.try_shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
