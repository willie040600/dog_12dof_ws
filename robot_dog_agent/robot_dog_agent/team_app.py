"""Two dogs that search together, in the team window (spec 2026-12-05).

    ros2 run robot_dog_agent team [--model …] [--vision-model …] [--search auto|fixed] [--no-robot]
Needs GEMINI_API_KEY, the simulator with --dogs 2 and nav.launch.py dogs:=2 (unless --no-robot).
Run it instead of gui or phone, not with them: they would all drive Nav2.
"""
import argparse
import os
import signal
import sys
import tempfile
import threading
import time

from robot_dog_agent import chat, places, tools
from robot_dog_agent.agent import Agent
from robot_dog_agent.objects import MEMORY_PATH, ObjectMemory
from robot_dog_agent.robot import FakeRobot, Nav2NotUp
from robot_dog_agent.team import Dog, Event, Mission, TeamSession, interruptible_sleep
from robot_dog_agent.team_tools import (FINDER_TOOLS, PARTNER_TOOLS, PLANNER_TOOLS, RESPONDER_TOOLS,
                                        SUMMARY_TOOLS)

TEAM_TOOLS = PLANNER_TOOLS + RESPONDER_TOOLS + FINDER_TOOLS + PARTNER_TOOLS + SUMMARY_TOOLS
DOG2_START = (-1.5, 2.0, -1.5707963267948966)  # robot_dog_sim.dogs.DOG2_SPAWN
WAIT = 60.0  # s for the second dog's simulator topics and for each Nav2
READY = '可以開始了：說「幫我找 X」讓兩隻一起找；「狗2 …」只叫狗2；其他句子給狗1。'
NO_SIM_DOG2 = '模擬器沒有第二隻狗：請用 robot_dog_nav_sim.py --dogs 2 開模擬器。'
NO_NAV2_DOG2 = 'nav.launch.py 沒有第二隻狗的 Nav2：請用 ros2 launch robot_dog_navigation nav.launch.py dogs:=2。'
NO_NAV2 = '等不到%s的 Nav2：nav.launch.py 開了嗎？'
NOT_LOCALIZED = '%s的 Nav2 起來了，但還沒有定位好（%s）。請確認 nav.launch.py 正常執行。'


def start_failure(error, key):
    """What to tell the user when the dog `key` could not start: Nav2 never came up, or no pose."""
    name = '狗1' if key == 'dog1' else '狗2'
    if isinstance(error, Nav2NotUp):
        return NO_NAV2_DOG2 if key == 'dog2' else NO_NAV2 % name
    return NOT_LOCALIZED % (name, error)
TEAM_INSTRUCTION = """你是公寓裡的機器狗「%s」，夥伴是「%s」。你們一起幫使用者找東西。
你只能透過工具說話：每個工具的 message 就是你說的話，用繁體中文，一兩句，像對隊友說話；地點名稱和座標由程式補上，不要自己寫。
每次只用提示裡說的那個工具。"""
EXTRACT = '從這句話取出使用者要找的東西，只回答東西的名稱（繁體中文，例如：洗衣機），不要其他文字：%s'


def team_instruction(key):
    me, partner = ('狗1', '狗2') if key == 'dog1' else ('狗2', '狗1')
    return TEAM_INSTRUCTION % (me, partner)


def create(args, api_key, make_llm=None, memory_path=None):
    """(window, session, feeds to close at the end), with the dogs starting in the background. A QApplication must
    exist. make_llm(system_instruction, declarations) -> model (default: what --llm asks for, see chat.make_client)."""
    from robot_dog_agent.team_gui import TeamWindow
    session = TeamSession({}, {}, None, state='starting')
    log = lambda text, key=None: session.on_event(Event('log', key, None, text))  # noqa: E731
    stop_sleep = interruptible_sleep(session.stop_event)  # Stop ends a client's wait between retries
    make_llm = make_llm or (lambda system, decls: chat.make_client(args, api_key, system, decls, say=log,
                                                                   sleep=stop_sleep))
    # --no-robot has no eyes: its memory goes to a scratch file, not the real dogs' memory
    memory = ObjectMemory(memory_path or (os.path.join(tempfile.gettempdir(), 'robot_dog_team_objects.json')
                                          if args.no_robot else MEMORY_PATH))
    truth = places.load_body_truth()
    feeds, frames, paths, latest_map, parts = [], [None, None], [None, None], None, {}
    if args.no_robot:
        from robot_dog_agent.map_view import load_saved_map
        saved = load_saved_map() + (1,)
        latest_map = lambda: saved  # noqa: E731

        def make_robots():
            return FakeRobot(), FakeRobot(DOG2_START), {}
    else:
        import rclpy
        from rclpy.signals import SignalHandlerOptions

        from robot_dog_agent.camera_feed import CameraFeed
        from robot_dog_agent.map_feed import MapFeed
        if not rclpy.ok():
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        cam1 = CameraFeed()
        cam2 = CameraFeed('/dog2/camera/image_raw', '/dog2/camera/depth/image_raw', '/dog2/camera/camera_info',
                          node_name='robot_dog_agent_camera_dog2')
        map1 = MapFeed()
        map2 = MapFeed('/dog2/map', '/dog2/plan', node_name='robot_dog_agent_map_dog2')
        feeds = [cam1, cam2, map1, map2]
        frames, paths, latest_map = [cam1.latest, cam2.latest], [map1.latest_path, map2.latest_path], map1.latest_map

        def make_robots():
            from robot_dog_agent.eyes import Eyes
            from robot_dog_agent.nav2_robot import Nav2Robot
            probe = rclpy.create_node('robot_dog_agent_team_probe')
            try:
                end = time.monotonic() + WAIT
                while probe.count_publishers('/dog2/odom_gt') == 0:
                    if time.monotonic() > end:
                        raise RuntimeError(NO_SIM_DOG2)
                    time.sleep(0.5)
            finally:
                probe.destroy_node()
            lock = threading.Lock()
            try:
                r1 = Nav2Robot(nav_lock=lock, wait_nav2=WAIT, own_rclpy=False)
            except RuntimeError as e:
                raise RuntimeError(start_failure(e, 'dog1')) from None
            try:
                r2 = Nav2Robot(namespace='dog2', nav_lock=lock, wait_nav2=WAIT, own_rclpy=False)
            except RuntimeError as e:
                r1.close(shutdown=False)
                raise RuntimeError(start_failure(e, 'dog2')) from None
            eyes = {}
            for key, robot, cam in (('dog1', r1, cam1), ('dog2', r2, cam2)):
                vision = chat.make_client(args, api_key, '', [], vision=True, say=lambda text, k=key: log(text, k),
                                          sleep=stop_sleep)
                eyes[key] = Eyes(lambda c=cam, r=robot: c.snapshot(r.tf_buffer), vision.ask_image, memory,
                                  chat.box_order(args))
            return r1, r2, eyes

    window = TeamWindow(session, latest_frames=tuple(frames), latest_map=latest_map, latest_paths=tuple(paths),
                        objects=lambda: [(i.name, i.x, i.y) for i in memory.items])
    session.on_event = window.events.emit

    def start():
        try:
            r1, r2, eyes = make_robots()
        except RuntimeError as e:
            log(str(e))
            return session.set_state('failed')
        except Exception as e:  # only the class name: a message could quote the key
            log('啟動失敗（%s）' % type(e).__name__)
            return session.set_state('failed')
        robots = {'dog1': r1, 'dog2': r2}
        parts['robots'] = robots
        agents, dogs = {}, {}
        for key, robot in robots.items():
            box = tools.Toolbox(robot, truth, eyes=eyes.get(key),
                                on_progress=lambda distance, k=key: session.progress(k, distance),
                                make_planner=chat.planner_for(args, latest_map))
            with_eyes = key in eyes

            def on_call(call, result, k=key):
                log(tools.tool_line(call.name, call.args, result).strip(), k)
            agents[key] = Agent(make_llm(tools.system_instruction(with_eyes), tools.declarations(with_eyes)), box,
                                on_call=on_call)
            dogs[key] = Dog(key, '狗1' if key == 'dog1' else '狗2', robot, box,
                            make_llm(team_instruction(key), TEAM_TOOLS))
        extractor = make_llm('你從使用者的話裡取出要找的東西的名稱。', [])

        def extract(text):
            try:
                answer = extractor.send(text=EXTRACT % text).text.strip()
            finally:
                extractor.reset()
            return answer.strip('「」"\'。 ') or None
        session.robots, session.agents = robots, agents
        plan_both = chat.planner_for(args, latest_map, dogs=('dog1', 'dog2'))
        session.new_mission = lambda emit: Mission(dogs['dog1'], dogs['dog2'], memory, truth, emit, extract,
                                                   make_planner=plan_both)
        log(READY)  # before idle: whoever waits for idle finds the line there
        session.set_state('idle')
    threading.Thread(target=start, daemon=True).start()
    window.team_parts = parts
    return window, session, feeds


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--model', default=chat.DEFAULT_MODEL, help='Gemini model id')
    parser.add_argument('--vision-model', default=chat.VISION_MODEL, help='Gemini model id for the camera pictures')
    parser.add_argument('--no-robot', action='store_true', help='two stand-in robots: no ROS, no simulator, no camera')
    chat.add_llm_arguments(parser)
    chat.add_search_argument(parser)
    args, _ = parser.parse_known_args(argv)
    api_key, problem = chat.api_key_for(args)
    if problem:
        print(problem)
        return 2
    from PyQt5.QtWidgets import QApplication
    app = QApplication.instance() or QApplication(sys.argv[:1])
    window, session, feeds = create(args, api_key)
    signal.signal(signal.SIGINT, lambda *_: window.close())
    window.show()
    app.exec_()
    window.close()
    if not window.clean_shutdown:
        os._exit(1)  # a background command would not end (waiting for Nav2 or the model)
    for robot in window.team_parts.get('robots', {}).values():
        robot.close(shutdown=False) if not args.no_robot else robot.close()  # rclpy last, after the feeds
    for feed in feeds:
        feed.close()
    if not args.no_robot:
        import rclpy
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
