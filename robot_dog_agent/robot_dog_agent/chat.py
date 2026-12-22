"""Talk to the robot dog in the terminal (spec 2026-11-10, 5.3).

    ros2 run robot_dog_agent chat [--model gemini-3.5-flash-lite] [--no-robot] [--llm local]
Needs GEMINI_API_KEY (not with --llm local: a llama-server on this computer, see local_llm.py), and Isaac Sim with
nav.launch.py running unless --no-robot (a stand-in robot that arrives at once: no ROS, for trying the
conversation). Ctrl+C during a navigation cancels it; exit ends the chat.
"""
import argparse
import functools
import os
import sys

from robot_dog_agent import places, tools
from robot_dog_agent.agent import Agent
from robot_dog_agent.gemini import GeminiClient, GeminiError
from robot_dog_agent.local_llm import LocalClient
from robot_dog_agent.robot import FakeRobot
from robot_dog_agent.viewpoints import planner_maker

VISION_MODEL = 'gemini-3.5-flash-lite'  # for the pictures (gemini.GeminiClient.ask_image)
DEFAULT_MODEL = 'gemini-3.5-flash-lite'  # gemini-3.6-flash: only 20 requests per day on the free tier
LOCAL_URL = 'http://127.0.0.1:8080/v1'   # llama-server's default address for --llm local
LOCAL_MODEL = 'bonsai'                   # llama-server serves its one model under any name
NO_KEY = """找不到環境變數 GEMINI_API_KEY。
1. 到 https://aistudio.google.com/ 申請 API key（免費額度就夠用）。
2. 在 ~/.bashrc 加一行：export GEMINI_API_KEY=你的key
3. 開一個新的終端機，再執行一次。"""
BAD_KEY = """環境變數 GEMINI_API_KEY 的格式不對：裡面有空白、引號或非英文的字元。
請檢查 ~/.bashrc 的那一行，應該是：export GEMINI_API_KEY=你的key（等號兩邊沒有空白，key 不加引號以外的東西）。"""


def usable_key(raw):
    """The API key without surrounding whitespace, or None when it cannot be one (never echoed anywhere)."""
    key = (raw or '').strip()
    if not key or not all(33 <= ord(c) <= 126 and c not in '"\'' for c in key):  # printable ASCII, no quotes
        return None
    return key


def add_llm_arguments(parser):
    """--llm and --local-url: which model answers (Gemini, or a llama-server on this computer)."""
    parser.add_argument('--llm', choices=('gemini', 'local'), default='gemini',
                        help='gemini: Google\'s cloud model (needs GEMINI_API_KEY); local: a llama-server on this computer')
    parser.add_argument('--local-url', default=LOCAL_URL, help='address of the llama-server for --llm local')


def add_search_argument(parser):
    """--search: how find_object, survey and the team choose where to look."""
    parser.add_argument('--search', choices=('auto', 'fixed'), default='auto',
                        help='auto: the dog chooses on its map where to look next; fixed: from the 8 preset places')


def planner_for(args, latest_map, dogs=('dog1',)):
    """The make_planner of Toolbox and Mission for these arguments: None with --search fixed."""
    return None if getattr(args, 'search', 'auto') == 'fixed' else planner_maker(latest_map, dogs)


def api_key_for(args):
    """(Gemini key, None) or (None, the message to print). --llm local needs no key: (None, None)."""
    if getattr(args, 'llm', 'gemini') == 'local':
        return None, None
    raw = os.environ.get('GEMINI_API_KEY')
    key = usable_key(raw)
    if key:
        return key, None
    return None, BAD_KEY if (raw or '').strip() else NO_KEY


def make_client(args, api_key, system_instruction, declarations, vision=False, **kw):
    """The model client the arguments ask for; kw are say= and sleep=. vision: the one that reads the camera pictures
    (a Gemini model of its own; a local server has just the one model)."""
    if getattr(args, 'llm', 'gemini') == 'local':
        return LocalClient(getattr(args, 'local_url', LOCAL_URL), LOCAL_MODEL, system_instruction, declarations, **kw)
    model = getattr(args, 'vision_model', VISION_MODEL) if vision else args.model
    return GeminiClient(api_key, model, system_instruction, declarations, **kw)


def box_order(args):
    """How the chosen model writes a box in a picture: Gemini [ymin, xmin, ymax, xmax], a Qwen-based local model
    [x1, y1, x2, y2] (vision.detection_prompt)."""
    return 'xyxy' if getattr(args, 'llm', 'gemini') == 'local' else 'yxyx'


def make_eyes(args, snap, ask_image, memory):
    """The Eyes for the chosen model. A local one is asked again when it does not see the target: its answers differ
    from time to time, and asking the same picture again costs next to nothing (Gemini: a request each time)."""
    from robot_dog_agent.eyes import Eyes
    return Eyes(snap, ask_image, memory, box_order(args), ask_again=getattr(args, 'llm', 'gemini') == 'local')


def llm_factory(args, api_key):
    """The make_llm of build_agent for these arguments."""
    return lambda system, decls, say: make_client(args, api_key, system, decls, say=say)


def build_agent(robot, api_key, model, say=print, on_call=None, on_progress=None, eyes=None, on_note=None,
                make_llm=None, make_planner=None):
    """An Agent on Gemini that drives `robot`; progress and tool calls are reported through say.

    on_progress(distance) takes the progress instead of say (the window shows it in its status bar).
    eyes (eyes.Eyes) adds the camera tools; on_note(text) hears what a long tool is doing.
    make_llm(system_instruction, declarations, say) -> the model, in place of a GeminiClient on `model`.
    make_planner: how the camera tools choose where to look (planner_for); None: from the preset places.
    """
    def show_call(call, result):
        say(tools.tool_line(call.name, call.args, result))
        if on_call:
            on_call(call, result)

    def show_progress(distance):
        if distance > 0.0:  # 0: Nav2 has no path (yet)
            say('  剩 %.1f m' % distance)

    toolbox = tools.Toolbox(robot, places.load_body_truth(), on_progress=on_progress or show_progress, eyes=eyes,
                            on_note=on_note, make_planner=make_planner)
    with_eyes = eyes is not None
    make_llm = make_llm or (lambda system, decls, say: GeminiClient(api_key, model, system, decls, say=say))
    llm = make_llm(tools.system_instruction(with_eyes), tools.declarations(with_eyes), say)
    return Agent(llm, toolbox, on_call=show_call)


def run_chat(agent, read=input, say=print):
    """Read commands until exit / end of input and print the agent's answers."""
    while True:
        try:
            line = read('你> ').strip()
        except (EOFError, KeyboardInterrupt):
            return
        if line.lower() in ('exit', 'quit'):
            return
        if not line:
            continue
        try:
            say('狗> %s' % agent.ask(line))
        except GeminiError as e:
            say('[錯誤] %s' % e)
        except KeyboardInterrupt:
            say('（已取消）')
        except Exception as e:  # keep the chat alive; only the class name, a message could quote the key
            say('[錯誤] 程式內部錯誤（%s），這一句沒有完成。' % type(e).__name__)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--model', default=DEFAULT_MODEL, help='Gemini model id')
    parser.add_argument('--no-robot', action='store_true', help='a stand-in robot: no ROS, no simulator')
    add_llm_arguments(parser)
    args, _ = parser.parse_known_args(argv)
    api_key, problem = api_key_for(args)
    if problem:
        print(problem)
        return 2
    if args.no_robot:
        robot = FakeRobot()
    else:
        from robot_dog_agent.nav2_robot import Nav2Robot  # needs rclpy
        print('等 Nav2 啟動…（要先開好 Isaac Sim 和 nav.launch.py；Ctrl+C 取消）', flush=True)
        try:
            robot = Nav2Robot()
        except RuntimeError as e:
            print('[錯誤] Nav2 啟動了，但機器狗還沒有定位（%s）。請確認 nav.launch.py 正常執行。' % e)
            return 1
        except KeyboardInterrupt:
            print('（已取消）')
            return 130
    try:
        say = functools.partial(print, flush=True)  # progress must show at once, also through a pipe
        say('可以去的地方：' + '、'.join('%s（%s）' % (p.name, p.id) for p in places.PLACES))
        say('Ctrl+C 可以中斷導航；輸入 exit 結束。')
        run_chat(build_agent(robot, api_key, args.model, say=say, make_llm=llm_factory(args, api_key)), say=say)
    finally:
        if not args.no_robot:
            robot.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
