"""The robot behind the tools: goals to Nav2, the pose from TF (spec 2026-11-10, 5.3). Needs rclpy."""
import threading
import time

import rclpy
from builtin_interfaces.msg import Duration
from nav2_msgs.action import NavigateToPose, Spin
from nav2_simple_commander.robot_navigator import BasicNavigator
from lifecycle_msgs.srv import GetState
from rclpy.logging import LoggingSeverity
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from robot_dog_agent.nav_calls import wait_future
from robot_dog_agent.robot import CANCELED, NavResult, Nav2NotUp, turn_in_place
from robot_dog_navigation.nav_eval import make_pose, sim_seconds, yaw_of

PROGRESS_PERIOD = 2.0  # s of wall time between on_progress calls
POSE_WAIT = 5.0        # s of wall time to wait for map->base_footprint
HEADING_SLACK = 0.1    # rad; a heading this close to the wanted one is left alone
LOCALIZATION_WAIT = 60.0  # the same at start-up, when AMCL / slam_toolbox may still be coming up
NAV2_ANSWER_WAIT = 2.0    # s of wall time for bt_navigator to say whether it is active, before asking again
SEND_WAIT = 10.0   # s of wall time for Nav2 to take a goal (BasicNavigator waits for ever: a dead Nav2 would hold
CANCEL_WAIT = 5.0  # the shared Nav2 lock for good); and for it to take a cancel


class Nav2Robot:
    """Blocks until Nav2 is active and the robot is localized (AMCL or slam_toolbox, whichever is running).

    timeout: sim seconds a navigation may take before it is canceled.
    namespace: '' for the first dog, 'dog2' for the second (its Nav2 under /dog2, its TF on /dog2/tf).
    nav_lock: shared by robots in one process. BasicNavigator spins its node on rclpy's global executor, which two
        threads must not do at once, so every call that spins holds it; they are all short.
    wait_nav2: wall seconds to wait for Nav2 before Nav2NotUp (None: for ever, as before).
    own_rclpy: False when other parts of the process use rclpy too: a failed start then leaves it up.
    """

    def __init__(self, timeout=120.0, namespace='', nav_lock=None, wait_nav2=None, own_rclpy=True):
        # no rclpy SIGINT handler: Ctrl+C must reach go_to as KeyboardInterrupt instead of shutting rclpy down
        if not rclpy.ok():  # the window starts rclpy itself, for the camera
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.timeout, self.namespace, self.wait_nav2 = timeout, namespace, wait_nav2
        self._nav_lock = nav_lock or threading.Lock()
        self._cancel = threading.Event()
        self.node = self._tf_node = self._listener = None
        suffix = '_' + namespace if namespace else ''
        try:
            self.node = BasicNavigator(node_name='basic_navigator' + suffix, namespace=namespace)
            self.node.set_parameters([Parameter('use_sim_time', value=True)])
            self.tf_buffer = Buffer()
            # own node for TF: BasicNavigator spins itself, so a listener thread on it would put it in two executors.
            # TransformListener always subscribes /tf and /tf_static: for a namespaced dog they are remapped
            remap = [] if not namespace else ['--ros-args', '-r', '/tf:=/%s/tf' % namespace,
                                              '-r', '/tf_static:=/%s/tf_static' % namespace]
            self._tf_node = rclpy.create_node('robot_dog_agent_tf' + suffix, cli_args=remap or None,
                                              use_global_arguments=not namespace,
                                              parameter_overrides=[Parameter('use_sim_time', value=True)])
            self._listener = TransformListener(self.tf_buffer, self._tf_node, spin_thread=True)
            # 'robot_localization' = do not wait for AMCL the BasicNavigator way: that publishes an initial pose at
            # the origin, which throws AMCL off whenever the chat starts with the dog somewhere else.
            # Its INFO lines ("... service not available, waiting...") are the only sign of life while Nav2 is not up
            self._wait_for_nav2()
            self.node.get_logger().set_level(LoggingSeverity.WARN)  # from here on they would clutter the chat
            self.pose(wait=LOCALIZATION_WAIT)
        except BaseException:
            self.close(shutdown=own_rclpy)  # else the TF thread keeps the process alive after the error
            raise

    def _wait_for_nav2(self):
        """Until bt_navigator is active. BasicNavigator.waitUntilNav2Active waits for each answer without a time
        limit, and the first answer can be lost while DDS is still matching the new client (measured when the server
        restarted: "failed to send response ... timeout"), which left it waiting for ever."""
        client = self.node.create_client(GetState, 'bt_navigator/get_state')
        deadline = None if self.wait_nav2 is None else time.monotonic() + self.wait_nav2
        try:
            while True:
                if deadline is not None and time.monotonic() > deadline:
                    raise Nav2NotUp('等不到%s的 Nav2（%.0f 秒）' % (' /' + self.namespace if self.namespace else '',
                                                               self.wait_nav2))
                if not client.wait_for_service(timeout_sec=1.0):
                    self.node.get_logger().info('bt_navigator/get_state service not available, waiting...')
                    continue
                future = client.call_async(GetState.Request())
                with self._nav_lock:
                    rclpy.spin_until_future_complete(self.node, future, timeout_sec=NAV2_ANSWER_WAIT)
                if future.done() and future.result() is not None and future.result().current_state.label == 'active':
                    return
                if not future.done():  # lost or late: ask again
                    client.remove_pending_request(future)
                time.sleep(0.5)
        finally:
            self.node.destroy_client(client)

    def _now(self):
        """Sim seconds now, from the TF node, which its own thread spins all the time. BasicNavigator's node is
        spun only while it waits for something, so its clock is stale (0 before the first /clock) when a command
        starts: a navigation measured from it timed out at once once the simulator had run for 120 s."""
        return sim_seconds(self._tf_node)

    def cancel(self):
        """From any thread: end the navigation under way and refuse every one after it, until clear_cancel()."""
        self._cancel.set()

    def clear_cancel(self):
        """The robot may move again (the window calls this when the next command starts)."""
        self._cancel.clear()

    def pose(self, wait=POSE_WAIT):
        """wait: wall seconds to wait for the transform; 0 = look once (safe from the UI thread)."""
        deadline = time.monotonic() + wait
        while True:
            try:
                tf = self.tf_buffer.lookup_transform('map', 'base_footprint', Time()).transform
                return tf.translation.x, tf.translation.y, yaw_of(tf.rotation)
            except TransformException:
                if time.monotonic() > deadline:
                    raise RuntimeError('no transform from map to base_footprint yet')
                time.sleep(0.05)

    def go_to(self, x, y, yaw, on_progress=None):
        nav = self.node
        t0 = self._now()
        angle = turn_in_place(self.pose(), x, y, yaw)
        if angle is not None:
            # a turn on the spot: Nav2's spin ends about 5 deg past the angle (measured); a goal at the same
            # position stops as soon as it is within the goal checker's 0.25 rad, about 12 deg short
            if abs(angle) < HEADING_SLACK / 5.0:
                return NavResult('reached', '', 0.0)
            return self._wait(lambda: self._spin_goal(angle, 30), t0, None)
        result = self._wait(lambda: self._pose_goal(make_pose(nav, x, y, yaw)), t0, on_progress)
        if result.status != 'reached':
            return result
        # Nav2 stops turning once the heading is inside its 0.25 rad tolerance (measured: up to 0.37 rad off in
        # truth); turn the rest of the way. A trim that fails (no room to spin) still leaves the dog at the place
        pose = self.pose()
        rest = turn_in_place(pose, pose[0], pose[1], yaw)
        if abs(rest) > HEADING_SLACK:
            trim = self._wait(lambda: self._spin_goal(rest, 15), t0, None)
            if trim.status == 'canceled':
                return trim
        return NavResult('reached', '', self._now() - t0)

    def _spin_for(self, future, timeout):
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)

    def _send(self, client, goal):
        """BasicNavigator's goToPose / spin, but waiting for Nav2 only so long and holding the lock only briefly."""
        nav, end = self.node, time.monotonic() + SEND_WAIT
        while not client.wait_for_server(timeout_sec=1.0):
            if time.monotonic() > end:
                return False
        future = client.send_goal_async(goal, nav._feedbackCallback)
        if not wait_future(self._spin_for, future, self._nav_lock, SEND_WAIT):
            return False
        handle = future.result()
        if handle is None or not handle.accepted:
            return False
        nav.goal_handle, nav.result_future = handle, handle.get_result_async()
        return True

    def _pose_goal(self, pose):
        goal = NavigateToPose.Goal()
        goal.pose = pose
        return self._send(self.node.nav_to_pose_client, goal)

    def _spin_goal(self, angle, allowance):
        goal = Spin.Goal()
        goal.target_yaw = float(angle)
        goal.time_allowance = Duration(sec=int(allowance))
        return self._send(self.node.spin_client, goal)

    def _cancel_task(self):
        """BasicNavigator's cancelTask with a time limit."""
        nav = self.node
        if nav.result_future and nav.goal_handle is not None:
            wait_future(self._spin_for, nav.goal_handle.cancel_goal_async(), self._nav_lock, CANCEL_WAIT)

    def _locked(self, call):
        """call() holding the Nav2 lock (it spins the BasicNavigator node; see nav_lock)."""
        with self._nav_lock:
            return call()

    def _done(self, nav):
        done = self._locked(nav.isTaskComplete)  # spins for up to 0.1 s
        time.sleep(0.005)  # let the other dog's thread take the lock in between
        return done

    def _wait(self, send, t0, on_progress):
        """Send a task with send() -> accepted and wait for it to end; the NavResult counts sim time from t0."""
        nav = self.node
        nav.feedback = None  # BasicNavigator keeps the last task's feedback, which may be of another type
        if self._cancel.is_set():  # Stop came before this started: while waiting for the model, or a step ago
            return NavResult('canceled', CANCELED, self._now() - t0)
        if not send():
            return NavResult('failed', 'Nav2 did not take the goal', self._now() - t0)
        last, ended = time.monotonic(), None
        try:
            while not self._done(nav):
                if ended is None and self._cancel.is_set():
                    ended = ('canceled', CANCELED)
                    self._cancel_task()
                if ended is None and self._now() - t0 > self.timeout:
                    ended = ('timeout', 'no arrival within %.0f s' % self.timeout)
                    self._cancel_task()
                if on_progress and ended is None and time.monotonic() - last >= PROGRESS_PERIOD:
                    last = time.monotonic()
                    feedback = nav.getFeedback()
                    if getattr(feedback, 'distance_remaining', None) is not None:
                        on_progress(feedback.distance_remaining)
        except KeyboardInterrupt:
            ended = ('canceled', CANCELED)
            self._cancel_task()
            end = time.monotonic() + CANCEL_WAIT
            while not self._done(nav) and time.monotonic() < end:
                pass
        except BaseException:
            self._cancel_task()  # never leave the dog walking with nobody watching
            raise
        elapsed = self._now() - t0
        if ended:
            return NavResult(ended[0], ended[1], elapsed)
        status = self._locked(nav.getResult).name  # SUCCEEDED / CANCELED / FAILED / UNKNOWN
        if status == 'SUCCEEDED':
            return NavResult('reached', '', elapsed)
        return NavResult('failed', 'Nav2 status %s' % status, elapsed)

    def close(self, shutdown=True):
        """Also after a start-up that failed half-way: whatever exists is torn down. shutdown=False leaves rclpy up
        (another robot in the same process still uses it)."""
        if self._listener is not None:
            self._listener.unregister()  # stop its spin thread before rclpy shuts down (else a traceback at exit)
        for node in (self._tf_node, self.node):
            if node is not None:
                node.destroy_node()
        self._listener = self._tf_node = self.node = None
        if shutdown:
            rclpy.try_shutdown()
