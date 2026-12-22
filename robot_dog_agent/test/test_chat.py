import argparse

from robot_dog_agent import chat
from robot_dog_agent.agent import Agent, Call
from robot_dog_agent.gemini import GeminiError
from robot_dog_agent.map_view import load_saved_map
from robot_dog_agent.robot import FakeRobot


class FakeAgent:
    """Answers ask() with the given strings in turn; an exception in the list is raised instead."""

    def __init__(self, answers=()):
        self.answers, self.asked = list(answers), []

    def ask(self, text):
        self.asked.append(text)
        answer = self.answers.pop(0) if self.answers else '好'
        if isinstance(answer, BaseException):
            raise answer
        return answer


def run(lines, answers=()):
    """run_chat fed with `lines` (an exception in the list is raised by read); returns (agent, what was said)."""
    agent, said, lines = FakeAgent(answers), [], list(lines)

    def read(prompt):
        line = lines.pop(0)
        if isinstance(line, BaseException):
            raise line
        return line

    chat.run_chat(agent, read=read, say=said.append)
    return agent, said


def test_blank_lines_are_not_sent():
    agent, _ = run(['', '   ', '去廚房', 'exit'])
    assert agent.asked == ['去廚房']


def test_reply_is_printed():
    _, said = run(['去廚房', 'exit'], ['到了'])
    assert said == ['狗> 到了']


def test_exit_words_and_end_of_input():
    for last in ('exit', 'quit', ' EXIT ', EOFError(), KeyboardInterrupt()):
        agent, _ = run(['哈囉', last, '不該被讀到'])
        assert agent.asked == ['哈囉'], last


def test_errors_do_not_end_the_chat():
    agent, said = run(['一', '二', 'exit'], [GeminiError('被限流'), '好'])
    assert agent.asked == ['一', '二'] and said == ['[錯誤] 被限流', '狗> 好']


def test_ctrl_c_during_a_command():
    agent, said = run(['一', '二', 'exit'], [KeyboardInterrupt(), '好'])
    assert agent.asked == ['一', '二'] and said == ['（已取消）', '狗> 好']


def test_main_without_a_key(monkeypatch, capsys):
    monkeypatch.delenv('GEMINI_API_KEY', raising=False)
    assert chat.main(['--no-robot']) == 2
    out = capsys.readouterr().out
    assert 'GEMINI_API_KEY' in out and 'aistudio.google.com' in out and '.bashrc' in out


def test_default_model_has_a_usable_free_quota():
    # gemini-3.6-flash allows 20 requests per day on the free tier (measured 2026-11-10): eight commands
    assert chat.DEFAULT_MODEL == 'gemini-3.5-flash-lite'


def test_build_agent_with_the_fake_robot():
    said = []
    agent = chat.build_agent(FakeRobot(), 'k', 'gemini-3.6-flash', say=said.append)
    assert isinstance(agent, Agent) and agent.llm.api_key == 'k' and agent.llm.model == 'gemini-3.6-flash'
    assert agent.toolbox.call('get_pose', {})['status'] == 'ok'
    agent.toolbox.on_progress(1.234)
    agent.toolbox.on_progress(0.0)      # Nav2 has no path (yet): nothing worth showing
    assert said == ['  剩 1.2 m']


def test_tool_calls_are_shown():
    said = []
    agent = chat.build_agent(FakeRobot(), 'k', 'm', say=said.append)
    agent.on_call(Call('c1', 'go_to_place', {'place': 'kitchen'}), {'status': 'blocked', 'reason': 'on an obstacle'})
    assert said == ['  [工具] go_to_place {"place": "kitchen"} → blocked（on an obstacle）']


# --- final review ---

def test_unexpected_errors_do_not_end_the_chat():
    agent, said = run(['一', '二', 'exit'], [ValueError('some detail'), '好'])
    assert agent.asked == ['一', '二']
    assert said == ['[錯誤] 程式內部錯誤（ValueError），這一句沒有完成。', '狗> 好']


def test_usable_key():
    assert chat.usable_key('  abc-123_x\r\n') == 'abc-123_x'
    assert chat.usable_key('AQ.Ab8-x_y') == 'AQ.Ab8-x_y'     # real keys contain dots
    for bad in (None, '', '   ', 'ab c', 'ab\tc', 'abc\x00', 'ab鑰c', '"abc"'):
        assert chat.usable_key(bad) is None, bad


def test_main_with_a_malformed_key_does_not_show_it(monkeypatch, capsys):
    monkeypatch.setenv('GEMINI_API_KEY', 'my secret key')
    assert chat.main(['--no-robot']) == 2
    out = capsys.readouterr().out
    assert 'secret' not in out and 'GEMINI_API_KEY' in out



# --- plan 6 ---

def test_build_agent_hands_progress_to_a_callback():
    said, seen = [], []
    agent = chat.build_agent(FakeRobot(), 'k', 'm', say=said.append, on_progress=seen.append)
    agent.toolbox.on_progress(1.234)
    agent.toolbox.on_progress(0.0)
    assert seen == [1.234, 0.0] and said == []


# --- a local model instead of Gemini ---

import io  # noqa: E402

from robot_dog_agent.gemini import GeminiClient  # noqa: E402
from robot_dog_agent.local_llm import LocalClient  # noqa: E402


def llm_args(*argv):
    parser = argparse.ArgumentParser()
    chat.add_llm_arguments(parser)
    parser.add_argument('--model', default=chat.DEFAULT_MODEL)
    return parser.parse_args(list(argv))


def test_gemini_stays_the_default():
    args = llm_args()
    assert args.llm == 'gemini' and args.local_url == chat.LOCAL_URL
    client = chat.make_client(args, 'k', 'sys', [])
    assert isinstance(client, GeminiClient) and client.api_key == 'k' and client.model == chat.DEFAULT_MODEL


def test_the_vision_client_uses_the_vision_model():
    args = argparse.Namespace(llm='gemini', model='a', vision_model='b')
    assert chat.make_client(args, 'k', '', [], vision=True).model == 'b'
    assert chat.make_client(args, 'k', '', []).model == 'a'


def test_local_makes_a_local_client_for_the_chat_and_for_the_pictures():
    args = llm_args('--llm', 'local', '--local-url', 'http://127.0.0.1:9999/v1')
    for vision in (False, True):
        client = chat.make_client(args, None, 'sys', [], vision=vision)
        assert isinstance(client, LocalClient) and client.url == 'http://127.0.0.1:9999/v1/chat/completions'


def test_make_client_hands_say_and_sleep_on():
    said, slept = [], []
    args = llm_args('--llm', 'local')
    client = chat.make_client(args, None, '', [], say=said.append, sleep=slept.append)
    assert client.say == said.append and client.sleep == slept.append


def test_build_agent_takes_the_model_from_make_llm():
    made = []

    def make_llm(system, decls, say):
        made.append((system, [d['name'] for d in decls]))
        return LocalClient(chat.LOCAL_URL, 'bonsai', system, decls, say=say)
    agent = chat.build_agent(FakeRobot(), None, None, make_llm=make_llm)
    assert isinstance(agent.llm, LocalClient) and made and 'go_to_place' in made[0][1]


def test_api_key_for_needs_no_key_with_a_local_model(monkeypatch):
    monkeypatch.delenv('GEMINI_API_KEY', raising=False)
    assert chat.api_key_for(llm_args('--llm', 'local')) == (None, None)
    key, problem = chat.api_key_for(llm_args())
    assert key is None and problem == chat.NO_KEY
    monkeypatch.setenv('GEMINI_API_KEY', 'my secret key')
    key, problem = chat.api_key_for(llm_args())
    assert key is None and problem == chat.BAD_KEY and 'secret' not in problem
    monkeypatch.setenv('GEMINI_API_KEY', ' good-key \n')
    assert chat.api_key_for(llm_args()) == ('good-key', None)


def test_main_with_a_local_model_needs_no_gemini_key(monkeypatch, capsys):
    monkeypatch.delenv('GEMINI_API_KEY', raising=False)
    monkeypatch.setattr('sys.stdin', io.StringIO('exit\n'))
    assert chat.main(['--no-robot', '--llm', 'local']) == 0
    assert 'GEMINI_API_KEY' not in capsys.readouterr().out


def test_llm_factory_is_what_build_agent_takes():
    args = llm_args('--llm', 'local')
    agent = chat.build_agent(FakeRobot(), None, None, make_llm=chat.llm_factory(args, None))
    assert isinstance(agent.llm, LocalClient)
    gemini_args = llm_args()
    agent = chat.build_agent(FakeRobot(), 'k', None, make_llm=chat.llm_factory(gemini_args, 'k'))
    assert isinstance(agent.llm, GeminiClient) and agent.llm.model == chat.DEFAULT_MODEL


def test_box_order_follows_the_model():
    assert chat.box_order(llm_args()) == 'yxyx'                 # Gemini: [ymin, xmin, ymax, xmax]
    assert chat.box_order(llm_args('--llm', 'local')) == 'xyxy'  # the Qwen family: [x1, y1, x2, y2]


def test_the_eyes_follow_the_model():
    local, gemini = (chat.make_eyes(a, None, None, None) for a in (llm_args('--llm', 'local'), llm_args()))
    assert (local.box_order, local.ask_again) == ('xyxy', True)
    assert (gemini.box_order, gemini.ask_again) == ('yxyx', False)  # asking again costs a request there


def test_search_argument():
    parser = argparse.ArgumentParser()
    chat.add_search_argument(parser)
    assert parser.parse_args([]).search == 'auto' and parser.parse_args(['--search', 'fixed']).search == 'fixed'
    maps = [None]
    make = chat.planner_for(parser.parse_args([]), lambda: maps[0])
    assert make() is None
    maps[0] = load_saved_map() + (1,)
    assert make().next_view('dog1', (0.0, 0.0, 0.0))
    assert chat.planner_for(parser.parse_args(['--search', 'fixed']), lambda: maps[0]) is None


def test_build_agent_passes_the_planner_on():
    make = lambda: None  # noqa: E731
    agent = chat.build_agent(FakeRobot(), None, 'm', make_llm=lambda system, decls, say: None, make_planner=make)
    assert agent.toolbox.make_planner is make
