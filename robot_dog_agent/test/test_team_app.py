import argparse
import os
import subprocess
import sys
import time

import pytest

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')   # before PyQt5 is imported: no window appears

from PyQt5.QtWidgets import QApplication  # noqa: E402

from robot_dog_agent import team_app  # noqa: E402
from robot_dog_agent.agent import Call, Reply  # noqa: E402

APP = QApplication.instance() or QApplication([])
HERE = os.path.dirname(os.path.abspath(__file__))


class ScriptedLLM:
    def __init__(self, replies=()):
        self.replies, self.sends = list(replies), []

    def send(self, text=None, results=None):
        self.sends.append((text, results))
        return self.replies.pop(0) if self.replies else Reply('', [])

    def reset(self):
        pass


def args(**kw):
    return argparse.Namespace(**{'model': 'm', 'vision_model': 'm', 'no_robot': True, **kw})


def wait_idle(session, seconds=5.0):
    end = time.monotonic() + seconds
    while time.monotonic() < end and session.state != 'idle':
        APP.processEvents()
        time.sleep(0.02)
    APP.processEvents()
    return session.state == 'idle'


def test_no_key_exits_2(capsys, monkeypatch):
    monkeypatch.delenv('GEMINI_API_KEY', raising=False)
    assert team_app.main(['--no-robot']) == 2
    assert 'GEMINI_API_KEY' in capsys.readouterr().out


def test_no_robot_window_starts(tmp_path):
    window, session, feeds = team_app.create(args(), 'k', make_llm=lambda system, tools: ScriptedLLM(),
                                             memory_path=str(tmp_path / 'objects.json'))
    try:
        assert wait_idle(session)
        window.refresh_map()
        assert window.map_widget.has_map
        assert window.map_widget.pose == (0.0, 0.0, 0.0) and window.map_widget.pose2[:2] == (-1.5, 2.0)
        assert '可以開始了' in window.timeline.toPlainText()
    finally:
        window.close()


def test_no_robot_routes_dog2_command(tmp_path):
    def make_llm(system, tools):
        return ScriptedLLM([Reply('', [Call('1', 'go_to_place', {'place': 'kitchen'})]), Reply('到廚房了', [])])
    window, session, feeds = team_app.create(args(), 'k', make_llm=make_llm, memory_path=str(tmp_path / 'o.json'))
    try:
        assert wait_idle(session)
        assert session.submit('狗2，去廚房')
        time.sleep(0.05)
        assert wait_idle(session)
        assert session.robots['dog2'].goals and session.robots['dog1'].goals == []
        assert '狗2 → 你：到廚房了' in window.timeline.toPlainText()
    finally:
        window.close()


def test_module_does_not_import_ros():
    env = dict(os.environ, PYTHONPATH=os.pathsep.join([os.path.join(HERE, '..'),
                                                       os.path.join(HERE, '..', '..', 'robot_dog_navigation'),
                                                       os.environ.get('PYTHONPATH', '')]))
    out = subprocess.run([sys.executable, '-c', 'import sys, robot_dog_agent.team_app; '
                          'print(sorted(m for m in ("rclpy", "robot_dog_agent.gui") if m in sys.modules))'],
                         env=env, capture_output=True, text=True, timeout=60)
    assert out.returncode == 0, out.stderr
    assert out.stdout.strip() == '[]'


def test_start_failure_messages():
    from robot_dog_agent.robot import Nav2NotUp
    assert team_app.start_failure(Nav2NotUp('x'), 'dog2') == team_app.NO_NAV2_DOG2
    m = team_app.start_failure(RuntimeError('no transform from map to base_footprint yet'), 'dog2')
    assert '狗2' in m and '定位' in m and 'no transform' in m
    m1 = team_app.start_failure(Nav2NotUp('x'), 'dog1')
    assert 'Nav2' in m1 and '狗1' in m1


def test_main_with_a_local_model_needs_no_gemini_key(monkeypatch, tmp_path):
    monkeypatch.delenv('GEMINI_API_KEY', raising=False)
    seen = {}
    monkeypatch.setattr(team_app, 'create', lambda args, key: seen.update(llm=args.llm, key=key) or (_ for _ in ()).throw(
        SystemExit(0)))
    with pytest.raises(SystemExit):
        team_app.main(['--no-robot', '--llm', 'local'])
    assert seen == {'llm': 'local', 'key': None}


def test_the_default_models_follow_the_llm_argument(monkeypatch, tmp_path):
    made = []
    monkeypatch.setattr(team_app.chat, 'make_client',
                        lambda a, key, system, decls, **kw: made.append((a.llm, key, kw.keys())) or ScriptedLLM())
    window, session, feeds = team_app.create(args(llm='local'), None, memory_path=str(tmp_path / 'o.json'))
    try:
        assert wait_idle(session)
        assert made and all(m[0] == 'local' and m[1] is None and {'say', 'sleep'} <= set(m[2]) for m in made)
    finally:
        window.close()


def test_the_dogs_choose_where_to_look_unless_search_is_fixed(tmp_path):
    for given, chooses in (({}, True), ({'search': 'auto'}, True), ({'search': 'fixed'}, False)):
        window, session, _ = team_app.create(args(**given), 'k', make_llm=lambda system, tools: ScriptedLLM(),
                                             memory_path=str(tmp_path / 'o.json'))
        try:
            assert wait_idle(session)
            mission = session.new_mission(lambda event: None)
            boxes = [d.toolbox for d in mission.dogs.values()]
            assert all((made.make_planner is not None) == chooses for made in [mission] + boxes), given
            if chooses:
                planner = mission.make_planner()  # from the map of the window, for both dogs
                assert planner.next_view('dog1', (0.0, 0.0, 0.0)) and planner.next_view('dog2', (-1.5, 2.0, 0.0))
        finally:
            window.close()
