"""Two dogs that choose themselves where to look (spec 2026-12-22); the split into preset points is in test_team.py."""
import json
import math
import re
import threading
import time

import pytest

from robot_dog_agent import places, tools
from robot_dog_agent.map_view import load_saved_map
from robot_dog_agent.objects import ObjectMemory
from robot_dog_agent.robot import FakeRobot, NavResult
from robot_dog_agent.team import MAX_PHOTOS, Dog, Mission
from robot_dog_agent.team_tools import MEET_MAX, MEET_MIN
from robot_dog_agent.tools import Toolbox
from robot_dog_agent.viewpoints import planner_maker
from robot_dog_agent.vision import Seen
from test_team import AutoLLM, says
from test_tools import ConeEyes

TRUTH = places.load_body_truth()
SAVED_MAP = load_saved_map()
WASHER = Seen('洗衣機', 5.75, 0.8, 1.0, 0.6)
STARTS = {'dog1': (0.0, 0.0, 0.0), 'dog2': (-1.5, 2.0, -math.pi / 2)}


@pytest.fixture(autouse=True)
def quick_polls(monkeypatch):
    monkeypatch.setattr(tools, 'WAIT_POLL', 0.01)


class SlowEyes(ConeEyes):
    """A picture takes a moment, so both dogs get to work; looks(): the pictures of both, in order."""

    def look(self, target=None):
        time.sleep(0.01)
        return super().look(target)


def team(tmp_path, thing=WASHER, latest_map=lambda: SAVED_MAP + (1,), robots=None, fail=()):
    memory = ObjectMemory(str(tmp_path / 'objects.json'))
    dogs, events = {}, []
    for key, name in (('dog1', '狗1'), ('dog2', '狗2')):
        robot = (robots or {}).get(key) or FakeRobot(STARTS[key])
        dogs[key] = Dog(key, name, robot, Toolbox(robot, TRUTH, eyes=SlowEyes(memory, robot, thing, fail)), AutoLLM())
    m = Mission(dogs['dog1'], dogs['dog2'], memory, TRUTH, events.append, lambda text: '洗衣機',
                make_planner=planner_maker(latest_map, dogs=('dog1', 'dog2')))
    return m, dogs, events


def pictures(dogs):
    return {key: dog.toolbox.eyes.poses for key, dog in dogs.items()}


def test_finds_the_thing_meets_and_tells_the_user(tmp_path):
    m, dogs, events = team(tmp_path)
    m.run('幫我找洗衣機')
    s = says(events)
    prompts = [t for d in dogs.values() for t, _ in d.llm.sends if t]
    assert not any('propose_split' in p or 'accept_split' in p for p in prompts)
    assert all(json.loads(e.text) == {} for e in events if e.kind == 'zones')
    found = [x for x in s if 'report_found' in x[2]]
    assert len(found) == 1 and '（洗衣機，(5.75, 0.80)）' in found[0][2]
    finder, partner = found[0][0], found[0][1]
    assert s[-1][:2] == (finder, 'you') and 'tell_user' in s[-1][2]
    (x1, y1, _), (x2, y2, _) = dogs[finder].robot.pose(), dogs[partner].robot.goals[-1]
    assert MEET_MIN - 1e-6 <= math.hypot(x1 - x2, y1 - y2) <= MEET_MAX + 1e-6
    assert sum(map(len, pictures(dogs).values())) <= MAX_PHOTOS


def test_both_dogs_search_and_say_where_they_go(tmp_path):
    m, dogs, events = team(tmp_path, thing=None)
    m.run('幫我找洗衣機')
    p = pictures(dogs)
    assert min(len(p['dog1']), len(p['dog2'])) >= 8
    for key in dogs:
        lines = [t for speaker, listener, t in says(events) if speaker == key and listener != 'you']
        assert lines[0].startswith('我先去看') and lines[0].endswith('附近。') and len(lines) >= 3
        assert all(a != b for a, b in zip(lines, lines[1:]))  # only when it changes to another part


def test_the_two_dogs_do_not_take_the_same_picture(tmp_path):
    m, dogs, _ = team(tmp_path, thing=None)
    m.run('幫我找洗衣機')
    p = pictures(dogs)
    for x, y, yaw in p['dog1']:
        assert not any(math.hypot(x - a, y - b) < 0.3 and abs(places.wrap(yaw - c)) < 0.3 for a, b, c in p['dog2'])


def test_not_found_with_the_pictures_used_up_does_not_say_there_is_none(tmp_path):
    m, dogs, events = team(tmp_path, thing=None)
    m.run('幫我找洗衣機')
    assert sum(map(len, pictures(dogs).values())) == MAX_PHOTOS
    speaker, listener, text = says(events)[-1]
    assert listener == 'you' and '拍了 32 張照片' in text and '附近' in text and '還有地方沒看' in text
    prompt = [t for d in dogs.values() for t, _ in d.llm.sends if t][-1]
    assert '不能說一定沒有' in prompt


def test_not_found_after_everything_was_seen(tmp_path, monkeypatch):
    monkeypatch.setattr('robot_dog_agent.team.MAX_PHOTOS', 200)
    m, dogs, events = team(tmp_path, thing=None)
    m.run('幫我找洗衣機')
    assert 32 < sum(map(len, pictures(dogs).values())) < 200 and '還有地方沒看' not in says(events)[-1][2]


def test_a_dog_is_out_of_the_way_before_its_partner_stops_waiting_for_it(tmp_path, monkeypatch):
    """The partner may be waiting for this very dog to leave the aisle: finish() first would end its search too."""
    m, dogs, events = team(tmp_path, thing=None)
    order, make = [], m.make_planner

    def making():
        planner = make()
        finish = planner.finish
        planner.finish = lambda key: (order.append(('finish', key)), finish(key))
        return planner
    m.make_planner = making
    for key, dog in dogs.items():
        monkeypatch.setattr(dog.toolbox, 'step_aside',
                            lambda keep_away=(), k=key: order.append(('aside', k)) or {'status': 'ok', 'moved': False})
    m.run('幫我找洗衣機')
    assert [what for what, _ in order].count('aside') == 1 and {k for w, k in order if w == 'finish'} == {'dog1', 'dog2'}
    first = next(k for w, k in order if w == 'aside')
    assert order.index(('aside', first)) < order.index(('finish', first))


def test_one_dog_that_lost_its_pose_does_not_hold_up_the_other(tmp_path):
    lost = FakeRobot(STARTS['dog2'])
    m, dogs, events = team(tmp_path, thing=None, robots={'dog2': lost})
    look = dogs['dog2'].toolbox.eyes.look

    def look_then_lose(target=None):
        seen = look(target)
        lost.pose_error = 'no transform'
        return seen
    dogs['dog2'].toolbox.eyes.look = look_then_lose
    worker = threading.Thread(target=m.run, args=('幫我找洗衣機',), daemon=True)
    worker.start()
    worker.join(30.0)
    assert not worker.is_alive() and len(pictures(dogs)['dog1']) > 16
    assert says(events)[-1][1] == 'you' and '狗2沒辦法搜尋：no transform' in says(events)[-1][2]


def test_a_dog_that_cannot_get_anywhere_is_reported(tmp_path):
    stuck = FakeRobot(STARTS['dog2'], results=[NavResult('failed', 'no path', 1.0)] * 200)
    m, dogs, events = team(tmp_path, thing=None, robots={'dog2': stuck})
    m.run('幫我找洗衣機')
    text = says(events)[-1][2]
    assert '狗2沒辦法搜尋' in text and 'no path' in text and int(re.search(r'走不到的位置 (\d+) 個', text)[1]) >= 4
    assert len(pictures(dogs)['dog1']) == MAX_PHOTOS  # the other one goes on


def test_stop_ends_the_search(tmp_path):
    m, dogs, events = team(tmp_path, thing=None)
    worker = threading.Thread(target=m.run, args=('幫我找洗衣機',), daemon=True)
    worker.start()
    time.sleep(0.4)
    m.stop()
    worker.join(5.0)
    assert not worker.is_alive() and any(e.text == '已停止' for e in events)
    assert sum(map(len, pictures(dogs).values())) < MAX_PHOTOS


def test_the_pictures_of_the_memory_check_count(tmp_path):
    m, dogs, events = team(tmp_path, thing=None)
    m.memory.add(Seen('洗衣機', 0.0, -0.75, 1.0, 0.6))  # remembered, but it is not there any more
    m.run('幫我找洗衣機')
    assert sum(map(len, pictures(dogs).values())) == MAX_PHOTOS


def test_without_a_map_yet_the_dogs_split_the_preset_places(tmp_path):
    m, dogs, events = team(tmp_path, thing=None, latest_map=lambda: None)
    m.run('幫我找洗衣機')
    assert any(e.kind == 'log' and '預設地點' in e.text for e in events)
    assert any('propose_split' in t for t, _ in dogs['dog1'].llm.sends if t)
