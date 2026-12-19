import json
import math
import threading
import time

from robot_dog_agent import places
from robot_dog_agent.agent import Call, Reply
from robot_dog_agent.objects import ObjectMemory
from robot_dog_agent.robot import FakeRobot
from robot_dog_agent.team import Budget, Dog, Event, Mission, route
from robot_dog_agent.team_tools import MEET_MAX, MEET_MIN, POINT_IDS
from robot_dog_agent.tools import Toolbox
from robot_dog_agent.vision import Seen

TRUTH = places.load_body_truth()
TOOL_NAMES = ('propose_split', 'counter_split', 'accept_split', 'report_found', 'go_to_partner', 'tell_user')
SPLIT1 = (['master_bedroom', 'second_bedroom', 'entrance', 'living_room'],
          ['start', 'dining_table', 'kitchen', 'bathroom_door'])


class AutoLLM:
    """Calls the tool the prompt asks for (the one named last: what the partner said comes before the instruction,
    and these fakes' own messages contain tool names), then answers the result with text."""

    def __init__(self, split=SPLIT1, delay=0.0):
        self.split, self.delay, self.sends, self.resets = split, delay, [], 0

    def send(self, text=None, results=None):
        self.sends.append((text, results))
        time.sleep(self.delay)
        if results is not None:
            return Reply('好。', [])
        found = [(text.rfind(n), n) for n in TOOL_NAMES if text and n in text]
        name = max(found)[1] if found else None
        if name is None:
            return Reply('（沒有工具可用）', [])
        args = {'message': '%s 的話' % name}
        if name in ('propose_split', 'counter_split'):
            mine, yours = self.split
            args.update(mine=list(mine), yours=list(yours))
        return Reply('', [Call('c%d' % len(self.sends), name, args)])

    def reset(self):
        self.resets += 1


class ScriptedLLM:
    """Answers each send with the next scripted Reply; then empty text."""

    def __init__(self, replies):
        self.replies, self.sends, self.resets = list(replies), [], 0

    def send(self, text=None, results=None):
        self.sends.append((text, results))
        return self.replies.pop(0) if self.replies else Reply('', [])

    def reset(self):
        self.resets += 1


class SpotEyes:
    """Sees the things listed for the observation point the robot stands on; remembers them like the real Eyes."""

    def __init__(self, memory, robot, sightings, on_look=None):
        self.memory, self.robot, self.sightings, self.on_look, self.looks = memory, robot, sightings, on_look, 0

    def look(self, target=None):
        self.looks += 1
        if self.on_look:
            self.on_look(self.looks)
        x, y, _ = self.robot.pose()
        here = next((p.id for p in places.PLACES if math.hypot(p.x - x, p.y - y) < 0.05), None)
        seen = [s for s in self.sightings.get(here, []) if target is None or s.name == target]
        for s in seen:
            self.memory.add(s)
        return seen


WASHER = Seen('洗衣機', 2.5, -1.1, 1.0, 0.6)


def team(tmp_path, llm1=None, llm2=None, sight1=None, sight2=None, budget=None, on_look2=None):
    memory = ObjectMemory(str(tmp_path / 'objects.json'))
    r1, r2 = FakeRobot((0.0, 0.0, 0.0)), FakeRobot((-1.5, 2.0, -math.pi / 2))
    t1 = Toolbox(r1, TRUTH, eyes=SpotEyes(memory, r1, sight1 or {}))
    t2 = Toolbox(r2, TRUTH, eyes=SpotEyes(memory, r2, sight2 or {}, on_look2))
    d1 = Dog('dog1', '狗1', r1, t1, llm1 or AutoLLM())
    d2 = Dog('dog2', '狗2', r2, t2, llm2 or AutoLLM())
    events = []
    extracted = []

    def extract(text):
        extracted.append(text)
        return '洗衣機' if '洗衣機' in text else ('腳踏車' if '腳踏車' in text else None)
    m = Mission(d1, d2, memory, TRUTH, events.append, extract, budget=budget)
    return m, d1, d2, memory, events


def says(events):
    return [(e.speaker, e.listener, e.text) for e in events if e.kind == 'say']


def test_route():
    assert route('幫我找遙控器') == ('search', '幫我找遙控器')
    assert route('洗衣機在哪') == ('search', '洗衣機在哪')
    assert route('狗2，去廚房') == ('dog2', '去廚房')
    assert route('dog2 go to the kitchen') == ('dog2', 'go to the kitchen')
    assert route('去廚房') == ('dog1', '去廚房')


def test_budget():
    b = Budget(2)
    assert b.spend() and b.spend() and not b.spend() and b.used == 2


def test_full_mission_timeline(tmp_path):
    m, d1, d2, memory, events = team(tmp_path, sight2={'kitchen': [WASHER]})
    m.run('幫我找洗衣機')
    assert events[0] == Event('user', 'you', None, '幫我找洗衣機')
    s = says(events)
    assert s[0][:2] == ('dog1', 'dog2') and '（狗1：主臥室、次臥室、玄關、客廳西側；狗2：' in s[0][2]
    assert s[1][:2] == ('dog2', 'dog1') and 'accept_split' in s[1][2]
    found = [x for x in s if 'report_found' in x[2]]
    assert len(found) == 1 and found[0][:2] == ('dog2', 'dog1') and '（洗衣機，(2.50, -1.10)）' in found[0][2]
    coming = [x for x in s if 'go_to_partner' in x[2]]
    assert len(coming) == 1 and coming[0][:2] == ('dog1', 'dog2')
    assert s[-1][:2] == ('dog2', 'you') and 'tell_user' in s[-1][2]
    assert s.index(found[0]) < s.index(coming[0]) < len(s) - 1
    x2, y2, _ = d2.robot.pose()
    x1, y1, _ = d1.robot.goals[-1]
    assert MEET_MIN - 1e-6 <= math.hypot(x1 - x2, y1 - y2) <= MEET_MAX + 1e-6
    assert d1.llm.resets == 1 and d2.llm.resets == 1


def test_template_reports_between_points(tmp_path):
    m, _, _, _, events = team(tmp_path, sight2={'kitchen': [WASHER]})
    m.run('幫我找洗衣機')
    s = says(events)
    assert any(x[0] == 'dog1' and x[1] == 'dog2' and x[2].endswith('沒有。') for x in s)


def test_requests_within_budget(tmp_path):
    m, d1, d2, _, _ = team(tmp_path, sight2={'kitchen': [WASHER]})
    m.run('幫我找洗衣機')
    assert len(d1.llm.sends) + len(d2.llm.sends) + 1 <= 14 and m.budget.used <= 14


def test_bad_split_falls_back(tmp_path):
    bad = AutoLLM(split=(list(POINT_IDS[:6]), list(POINT_IDS[6:])))
    m, d1, d2, _, events = team(tmp_path, llm1=bad, sight1={'kitchen': [WASHER]}, sight2={'kitchen': [WASHER]})
    m.run('幫我找洗衣機')
    assert any(e.kind == 'log' and '預設分法' in e.text for e in events)
    assert any(e.kind == 'say' and '洗衣機' in e.text for e in events)


def test_second_counter_is_ignored(tmp_path):
    counter = (['start', 'dining_table', 'kitchen', 'bathroom_door'],
               ['master_bedroom', 'second_bedroom', 'entrance', 'living_room'])
    llm1 = ScriptedLLM([Reply('', [Call('a', 'propose_split', {'mine': SPLIT1[0], 'yours': SPLIT1[1], 'message': '提案'})]),
                        Reply('好', []),
                        Reply('', [Call('b', 'counter_split', {'mine': counter[0][:3], 'yours': counter[1] + counter[0][3:],
                                                               'message': '再改'})]),
                        Reply('好', [])])
    llm2 = ScriptedLLM([Reply('', [Call('c', 'counter_split', {'mine': counter[0], 'yours': counter[1], 'message': '我想改'})]),
                        Reply('好', [])])
    m, d1, d2, _, events = team(tmp_path, llm1=llm1, llm2=llm2)
    m.run('幫我找洗衣機')
    assert any(e.kind == 'log' and '維持' in e.text for e in events)
    # dog1's first proposal stands: dog1 searched its own four points
    visited1 = {p.id for p in places.PLACES for g in d1.robot.goals if math.hypot(g[0] - p.x, g[1] - p.y) < 1e-6}
    assert visited1 == set(SPLIT1[0])


def test_text_only_reply_is_not_speech(tmp_path):
    llm1 = ScriptedLLM([Reply('我覺得我們應該分工', [])])
    m, _, _, _, events = team(tmp_path, llm1=llm1, sight2={'kitchen': [WASHER]})
    m.run('幫我找洗衣機')
    assert not any(e.kind == 'say' and '我覺得我們應該分工' in e.text for e in events)
    assert any(e.kind == 'log' and '我覺得我們應該分工' in e.text for e in events)


def test_both_find_at_once_one_wins(tmp_path):
    m, d1, d2, _, events = team(tmp_path, sight1={'master_bedroom': [WASHER]}, sight2={'kitchen': [WASHER]},
                                llm1=AutoLLM(delay=0.01), llm2=AutoLLM(delay=0.01))
    m.run('幫我找洗衣機')
    assert len([e for e in events if e.kind == 'say' and 'report_found' in e.text]) == 1
    assert len([e for e in events if e.kind == 'say' and 'go_to_partner' in e.text]) == 1


def test_partner_stops_searching(tmp_path):
    # dog 2 takes a while per picture, so dog 1 surely finds it first, as on the real robots
    m, d1, d2, _, events = team(tmp_path, sight1={'master_bedroom': [WASHER]}, on_look2=lambda n: time.sleep(0.02))
    m.run('幫我找洗衣機')
    points2 = {p.id for g in d2.robot.goals for p in places.PLACES if math.hypot(g[0] - p.x, g[1] - p.y) < 1e-6}
    assert len(points2) <= 2


def test_nothing_found_summary(tmp_path):
    m, d1, d2, _, events = team(tmp_path)
    m.run('幫我找腳踏車')
    told = [e for e in events if e.kind == 'say' and e.listener == 'you']
    assert len(told) == 1 and '查過' in told[0].text and '主臥室' in told[0].text and '廚房' in told[0].text


def test_memory_hit_confirms_without_split(tmp_path):
    m, d1, d2, memory, events = team(tmp_path, sight2={})
    memory.add(WASHER)
    # whoever goes there sees it: both eyes see the washer wherever they stand
    for d in (d1, d2):
        d.toolbox.eyes.sightings = {None: [WASHER], **{p: [WASHER] for p in POINT_IDS}}
    m.run('幫我找洗衣機')
    assert not any('propose_split' in (t or '') for t, _ in d1.llm.sends)
    assert any(e.kind == 'say' and e.listener == 'you' for e in events)


def test_memory_hit_wrong_is_removed(tmp_path):
    m, d1, d2, memory, events = team(tmp_path)
    memory.add(WASHER)
    m.run('幫我找洗衣機')
    assert memory.items == [] or all(i.name != '洗衣機' for i in memory.items)
    assert any('propose_split' in (t or '') for t, _ in d1.llm.sends)


def test_no_meeting_spot_says_so(tmp_path, monkeypatch):
    from robot_dog_agent import team as team_mod
    monkeypatch.setattr(team_mod, 'meeting_spot', lambda *a: None)
    m, d1, d2, _, events = team(tmp_path, sight2={'kitchen': [WASHER]})
    goals_before = []
    m.run('幫我找洗衣機')
    assert any(e.kind in ('say', 'log') and '沒有地方' in e.text for e in events)


def test_stop_while_waiting_for_the_model(tmp_path):
    slow = AutoLLM(delay=0.3)
    m, d1, d2, _, events = team(tmp_path, llm1=slow, sight2={'kitchen': [WASHER]})
    t = threading.Thread(target=m.run, args=('幫我找洗衣機',))
    t.start()
    time.sleep(0.1)
    m.stop()
    t.join(5)
    assert not t.is_alive()
    assert d1.robot.goals == [] and d2.robot.goals == []
    assert any(e.kind == 'log' and '已停止' in e.text for e in events)


def test_budget_exhausted_uses_defaults(tmp_path):
    m, d1, d2, _, events = team(tmp_path, sight2={'kitchen': [WASHER]}, budget=Budget(3))
    m.run('幫我找洗衣機')
    assert m.budget.used <= 3
    assert any(e.kind == 'log' and '預設' in e.text for e in events)
    assert d1.robot.goals  # the partner still walked over by default


class FakeAgent:
    def __init__(self, reply='好的'):
        self.asked, self.reply = [], reply

    def ask(self, text):
        self.asked.append(text)
        return self.reply


def sync(fn):
    fn()

    class Done:
        def join(self, timeout=None):
            pass

        def is_alive(self):
            return False
    return Done()


def session(tmp_path, missions=None):
    from robot_dog_agent.team import TeamSession
    r1, r2 = FakeRobot(), FakeRobot((-1.5, 2.0, 0.0))
    agents = {'dog1': FakeAgent('狗1 好'), 'dog2': FakeAgent('狗2 好')}
    ran = missions if missions is not None else []

    class FakeMission:
        def __init__(self, emit):
            self.emit = emit

        def run(self, text):
            ran.append(text)

        def stop(self):
            ran.append('stop')
    s = TeamSession({'dog1': r1, 'dog2': r2}, agents, FakeMission, run=sync)
    events = []
    s.on_event = events.append
    return s, agents, ran, events, (r1, r2)


def test_session_routes_dog2_command(tmp_path):
    s, agents, ran, events, _ = session(tmp_path)
    assert s.submit('狗2，去廚房')
    assert agents['dog2'].asked == ['去廚房'] and agents['dog1'].asked == [] and ran == []
    assert Event('say', 'dog2', 'you', '狗2 好') in events
    assert s.state == 'idle'


def test_session_search_runs_a_mission(tmp_path):
    s, agents, ran, events, _ = session(tmp_path)
    assert s.submit('幫我找洗衣機')
    assert ran == ['幫我找洗衣機'] and agents['dog1'].asked == []
    states = [e.text for e in events if e.kind == 'state' and e.speaker is None]
    assert states == ['busy', 'idle']


def test_session_refuses_while_busy_and_clears_cancel(tmp_path):
    s, _, _, _, (r1, r2) = session(tmp_path)
    s.state = 'busy'
    assert not s.submit('去廚房')
    s.state = 'idle'
    r1.cancel(); r2.cancel()
    s.submit('去廚房')
    assert not r1._cancel and not r2._cancel


def test_session_stop_cancels_both(tmp_path):
    s, _, _, _, (r1, r2) = session(tmp_path)
    s.state = 'busy'
    s.stop()
    assert r1._cancel and r2._cancel


def test_session_pose_before_robots_is_none():
    from robot_dog_agent.team import TeamSession
    s = TeamSession({}, {}, None, state='starting')
    assert s.pose('dog1') is None and s.pose('dog2') is None


# --- review fixes -------------------------------------------------------------------------------------------------

def test_stop_just_before_the_meeting_walk_holds(tmp_path, monkeypatch):
    from robot_dog_agent import team as team_mod
    m, d1, d2, _, events = team(tmp_path, sight2={'kitchen': [WASHER]})
    real = team_mod.meeting_spot

    def stop_then_spot(*a):
        m.stop()  # Stop pressed while the spot is being worked out
        return real(*a)
    monkeypatch.setattr(team_mod, 'meeting_spot', stop_then_spot)
    goals_before = []
    m.run('幫我找洗衣機')
    x2, y2, _ = d2.robot.pose()
    assert not any(MEET_MIN - 1e-6 <= math.hypot(g[0] - x2, g[1] - y2) <= MEET_MAX + 1e-6 for g in d1.robot.goals[-1:])
    assert any(e.kind == 'log' and '已停止' in e.text for e in events)


def test_extract_failure_is_explained(tmp_path):
    m, d1, d2, _, events = team(tmp_path)

    def broken(text):
        raise RuntimeError('quota')
    m.extract_target = broken
    m.run('幫我找洗衣機')
    assert any(e.kind == 'log' and '出錯' in e.text for e in events)


def test_a_dead_search_thread_is_not_called_searched(tmp_path, monkeypatch):
    m, d1, d2, _, events = team(tmp_path)

    def dies(*a, **k):
        raise RuntimeError('no transform from map to base_footprint yet')
    monkeypatch.setattr(d2.toolbox, 'search', dies)
    m.run('幫我找腳踏車')
    told = [e for e in events if e.kind == 'say' and e.listener == 'you'][-1].text
    assert '沒辦法' in told and '狗2' in told


def test_failing_eyes_are_not_called_not_found(tmp_path):
    m, d1, d2, _, events = team(tmp_path)
    for d in (d1, d2):
        d.toolbox.eyes.look = lambda target=None: (_ for _ in ()).throw(RuntimeError('vision quota used up'))
    m.run('幫我找腳踏車')
    told = [e for e in events if e.kind == 'say' and e.listener == 'you'][-1].text
    assert '沒辦法' in told and 'vision quota used up' in told
    assert not any('你們都沒找到' in (t or '') for d in (d1, d2) for t, _ in d.llm.sends)


def test_memory_kept_when_the_dog_could_not_get_there(tmp_path, monkeypatch):
    m, d1, d2, memory, events = team(tmp_path)
    memory.add(WASHER)
    for d in (d1, d2):
        monkeypatch.setattr(d.toolbox, '_go_near', lambda pose, item: {'status': 'failed', 'reason': 'no path'})
    m.run('幫我找洗衣機')
    assert [i.name for i in memory.items] == ['洗衣機']
    assert any(e.kind == 'log' and '沒辦法確認' in e.text for e in events)


def test_dogs_hear_each_other(tmp_path):
    m, d1, d2, _, events = team(tmp_path, sight2={'kitchen': [WASHER]})
    m.run('幫我找洗衣機')
    prompts2 = [t for t, _ in d2.llm.sends if t]
    prompts1 = [t for t, _ in d1.llm.sends if t]
    assert any('propose_split 的話' in p and 'kitchen' in p and '離你' in p for p in prompts2)
    assert any('report_found 的話' in p for p in prompts1)


def test_dog1_hears_the_counter(tmp_path):
    counter = (['start', 'dining_table', 'kitchen'], ['master_bedroom', 'second_bedroom', 'entrance', 'living_room',
                                                       'bathroom_door'])
    llm2 = ScriptedLLM([Reply('', [Call('c', 'counter_split', {'mine': counter[0], 'yours': counter[1],
                                                               'message': '我少跑一點好嗎'})]), Reply('好', [])])
    m, d1, d2, _, events = team(tmp_path, llm2=llm2)
    m.run('幫我找洗衣機')
    assert any('我少跑一點好嗎' in (t or '') for t, _ in d1.llm.sends)


def test_finder_does_not_claim_to_stand_by_it_when_it_could_not(tmp_path, monkeypatch):
    m, d1, d2, _, events = team(tmp_path, sight2={'kitchen': [WASHER]})
    real = d2.toolbox._go_near
    monkeypatch.setattr(d2.toolbox, '_go_near', lambda pose, item: {'status': 'blocked', 'reason': 'no room'})
    m.run('幫我找洗衣機')
    assert not any('站在它旁邊' in (t or '') for t, _ in d2.llm.sends)
    assert not any(e.kind == 'say' and '站在它旁邊' in e.text for e in events)


def test_session_reports_a_mission_that_crashes(tmp_path):
    from robot_dog_agent.team import TeamSession

    class Crashing:
        def __init__(self, emit):
            pass

        def run(self, text):
            raise ValueError('boom')
    s = TeamSession({'dog1': FakeRobot(), 'dog2': FakeRobot()}, {}, Crashing, run=sync)
    events = []
    s.on_event = events.append
    s.submit('幫我找洗衣機')
    assert any(e.kind == 'log' and '出錯' in e.text and 'ValueError' in e.text for e in events)
    assert s.state == 'idle'


def test_a_turn_ending_with_unsent_results_starts_the_dog_afresh(tmp_path):
    bad = {'mine': list(POINT_IDS[:6]), 'yours': list(POINT_IDS[6:]), 'message': '分'}
    llm1 = ScriptedLLM([Reply('', [Call(str(i), 'propose_split', bad)]) for i in range(4)])
    m, d1, d2, _, events = team(tmp_path, llm1=llm1)
    m.run('幫我找腳踏車')
    assert len([s for s in llm1.sends if s[0] and 'propose_split' in s[0]]) == 1
    assert llm1.resets >= 2  # once after the turn (its last results were never sent), once at the end


def test_budget_ending_after_calls_starts_the_dog_afresh(tmp_path):
    m, d1, d2, _, events = team(tmp_path, budget=Budget(2))  # the extract, then propose_split's call: no room for results
    m.run('幫我找腳踏車')
    assert d1.llm.resets >= 2


def test_each_line_is_said_once(tmp_path):
    two = lambda name, msg: Reply('', [Call('a', name, {'message': msg}), Call('b', name, {'message': msg})])  # noqa: E731
    llm2 = ScriptedLLM([two('accept_split', '好'), Reply('', []),
                        two('report_found', '找到了'), Reply('', []),
                        two('tell_user', '在這裡'), Reply('', [])])
    llm1 = AutoLLM()
    m, d1, d2, _, events = team(tmp_path, llm1=llm1, llm2=llm2, sight2={'kitchen': [WASHER]})
    m.run('幫我找洗衣機')
    texts = [e.text for e in events if e.kind == 'say']
    for line in ('好', '找到了（洗衣機', '在這裡（洗衣機'):
        assert len([t for t in texts if t.startswith(line)]) == 1, (line, texts)


def test_go_to_partner_walks_once(tmp_path, monkeypatch):
    from robot_dog_agent import team as team_mod
    monkeypatch.setattr(team_mod, 'meeting_spot', lambda *a: None)
    llm1 = ScriptedLLM([Reply('', [Call('p', 'propose_split', {'mine': SPLIT1[0], 'yours': SPLIT1[1], 'message': '分'})]),
                        Reply('', []),
                        Reply('', [Call('g', 'go_to_partner', {'message': '來了'})]),
                        Reply('', [Call('h', 'go_to_partner', {'message': '來了'})]),
                        Reply('', [Call('i', 'go_to_partner', {'message': '來了'})]),
                        Reply('', [])])
    m, d1, d2, _, events = team(tmp_path, llm1=llm1, sight2={'kitchen': [WASHER]})
    m.run('幫我找洗衣機')
    assert len([e for e in events if '沒有地方可以站' in e.text]) == 1


def test_photos_stay_within_32_after_a_memory_check(tmp_path):
    m, d1, d2, memory, events = team(tmp_path)
    memory.add(WASHER)                      # remembered, but nobody sees it any more
    m.run('幫我找洗衣機')
    assert d1.toolbox.eyes.looks + d2.toolbox.eyes.looks <= 32
    assert d1.toolbox.eyes.looks + d2.toolbox.eyes.looks >= 28  # the search still used what was left


def test_stop_is_logged_at_once(tmp_path):
    slow = AutoLLM(delay=0.6)
    m, d1, d2, _, events = team(tmp_path, llm1=slow)
    t = threading.Thread(target=m.run, args=('幫我找洗衣機',))
    t.start()
    time.sleep(0.1)
    m.stop()
    assert any(e.kind == 'log' and e.text == '已停止' for e in events)  # before the model answers
    t.join(5)
    assert len([e for e in events if e.kind == 'log' and e.text == '已停止']) == 1


def test_retry_waits_end_on_stop():
    from robot_dog_agent.team import Stopped, interruptible_sleep
    event = threading.Event()
    sleep = interruptible_sleep(event)
    sleep(0.01)  # not stopped: just waits
    threading.Timer(0.1, event.set).start()
    t0 = time.monotonic()
    try:
        sleep(5.0)
        raise AssertionError('should have been interrupted')
    except Stopped:
        pass
    assert time.monotonic() - t0 < 1.0


def test_session_stop_event(tmp_path):
    s, _, _, _, _ = session(tmp_path)
    s.state = 'busy'
    s.stop()
    assert s.stop_event.is_set()
    s.state = 'idle'
    s.submit('去廚房')
    assert not s.stop_event.is_set()


def test_session_single_dog_command_stopped(tmp_path):
    from robot_dog_agent.team import Stopped, TeamSession

    class StoppedAgent:
        def ask(self, text):
            raise Stopped()
    s = TeamSession({'dog1': FakeRobot(), 'dog2': FakeRobot()}, {'dog1': StoppedAgent()}, None, run=sync)
    events = []
    s.on_event = events.append
    s.submit('去廚房')
    assert any(e.kind == 'log' and '已停止' in e.text for e in events) and s.state == 'idle'


def states(events, key):
    return [e.text for e in events if e.kind == 'state' and e.speaker == key]


def test_status_shows_split_pictures_and_waiting(tmp_path):
    m, d1, d2, _, events = team(tmp_path, on_look2=lambda n: time.sleep(0.01))
    m.run('幫我找腳踏車')
    for key in ('dog1', 'dog2'):
        assert '分工中' in states(events, key)
        assert any('第 1 張照片' in t for t in states(events, key))
    assert '等待夥伴' in states(events, 'dog1')


def test_found_thing_is_a_target_on_the_map(tmp_path):
    m, d1, d2, _, events = team(tmp_path, sight2={'kitchen': [WASHER]})
    m.run('幫我找洗衣機')
    targets = [json.loads(e.text) for e in events if e.kind == 'target']
    assert targets[0] == [2.5, -1.1] and targets[-1] is None


def test_session_progress_keeps_the_activity(tmp_path):
    s, _, _, events, _ = session(tmp_path)
    s._emit(Event('state', 'dog2', None, '走向狗1'))
    s.progress('dog2', 1.23)
    assert events[-1] == Event('state', 'dog2', None, '走向狗1，剩 1.2 m')
    s.progress('dog2', 0.0)  # no path yet: nothing to add
    assert events[-1] == Event('state', 'dog2', None, '走向狗1，剩 1.2 m')


# --- a dog that is done waits where it is out of the other one's way (2026-12-18) ---

END_IN_KITCHEN = (['start', 'living_room', 'entrance', 'kitchen'],      # dog 1's last point, the kitchen, is the aisle
                  ['master_bedroom', 'second_bedroom', 'dining_table', 'bathroom_door'])


def test_a_dog_that_is_done_leaves_the_kitchen_aisle(tmp_path):
    m, d1, d2, _, events = team(tmp_path, llm1=AutoLLM(END_IN_KITCHEN), on_look2=lambda n: time.sleep(0.01))
    m.run('幫我找腳踏車')
    x, y, _ = d1.robot.pose()
    assert not places.blocks_a_way(TRUTH, x, y)
    assert any(math.hypot(g[0] - 2.5, g[1] + 0.6) < 1e-6 for g in d1.robot.goals)   # it did go to the kitchen first
    assert '等待夥伴' in states(events, 'dog1')


def test_the_dog_that_is_done_stays_when_it_blocks_nothing(tmp_path):
    split = (['master_bedroom', 'living_room', 'entrance', 'start'], ['second_bedroom', 'dining_table', 'kitchen', 'bathroom_door'])
    m, d1, d2, _, events = team(tmp_path, llm1=AutoLLM(split), on_look2=lambda n: time.sleep(0.01))
    d1.robot.goals.clear()
    m.run('幫我找腳踏車')
    last = d1.robot.goals[-1]
    assert d1.robot.pose() == last                       # no walk after the last point of its list


def test_the_dog_that_is_done_keeps_away_from_the_partners_points_still_to_visit(tmp_path):
    asked, aside_done = [], threading.Event()
    m, d1, d2, _, events = team(tmp_path, llm1=AutoLLM(END_IN_KITCHEN),
                                on_look2=lambda n: aside_done.wait(2.0))      # dog 2 has not finished a point yet
    real = d1.toolbox.step_aside

    def spy(keep_away=()):
        asked.append(sorted(keep_away))
        try:
            return real(keep_away=keep_away)
        finally:
            aside_done.set()
    d1.toolbox.step_aside = spy
    m.run('幫我找腳踏車')
    points2 = sorted((p.x, p.y) for p in places.PLACES if p.id in END_IN_KITCHEN[1])
    assert asked == [points2]


def test_a_failing_step_aside_does_not_break_the_mission(tmp_path):
    m, d1, d2, _, events = team(tmp_path, llm1=AutoLLM(END_IN_KITCHEN), on_look2=lambda n: time.sleep(0.01))

    def broken(keep_away=()):
        raise RuntimeError('no pose')
    d1.toolbox.step_aside = broken
    m.run('幫我找腳踏車')
    assert any(e.kind == 'say' and e.listener == 'you' and '查過' in e.text for e in events)


def test_nobody_steps_aside_when_the_thing_was_found(tmp_path):
    m, d1, d2, _, events = team(tmp_path, llm1=AutoLLM(END_IN_KITCHEN), sight1={'kitchen': [WASHER]},
                                on_look2=lambda n: time.sleep(0.02))   # dog 1 finds it long before dog 2 is done
    asked = []
    d1.toolbox.step_aside = d2.toolbox.step_aside = lambda keep_away=(): asked.append(1)
    m.run('幫我找洗衣機')
    assert asked == []
