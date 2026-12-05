import math

import numpy as np

from robot_dog_agent import places
from robot_dog_agent.team_tools import (FINDER_TOOLS, MEET_MAX, MEET_MIN, PARTNER_TOOLS, PLANNER_TOOLS, POINT_IDS,
                                        RESPONDER_TOOLS, SUMMARY_TOOLS, check_split, default_split, found_facts,
                                        meeting_spot, split_facts)

TRUTH = places.load_body_truth()


def test_valid_split():
    assert check_split(list(POINT_IDS[:4]), list(POINT_IDS[4:])) is None
    assert check_split(list(POINT_IDS[:3]), list(POINT_IDS[3:])) is None
    assert check_split(list(POINT_IDS[:5]), list(POINT_IDS[5:])) is None


def test_bad_splits():
    assert check_split(list(POINT_IDS[:4]), list(POINT_IDS[4:7]))            # one missing
    assert check_split(list(POINT_IDS[:5]), list(POINT_IDS[4:]))             # one twice
    assert check_split(list(POINT_IDS[:4]), list(POINT_IDS[4:7]) + ['moon'])  # unknown
    assert check_split(list(POINT_IDS[:6]), list(POINT_IDS[6:]))             # 6/2
    assert check_split(list(POINT_IDS[:2]), list(POINT_IDS[2:]))             # 2/6
    assert check_split('kitchen', [])                                          # not lists


def test_default_split_is_4_4_by_distance():
    mine, yours = default_split((-1.5, 2.0, 0.0), (2.5, -0.6, 0.0))
    assert len(mine) == len(yours) == 4 and sorted(mine + yours) == sorted(POINT_IDS)
    assert 'master_bedroom' in mine and 'kitchen' in yours
    assert check_split(mine, yours) is None


def test_split_facts_short_names():
    assert split_facts(['master_bedroom'], ['kitchen']) == '（狗1：主臥室；狗2：廚房）'


def test_found_facts():
    assert found_facts('洗衣機', 2.9, 0.4) == '（洗衣機，(2.90, 0.40)）'


def test_meeting_spot_distance_and_facing():
    finder = (2.5, -0.6)
    spot = meeting_spot(TRUTH, finder, (0.0, 0.0))
    assert spot is not None
    x, y, yaw = spot
    d = math.hypot(x - finder[0], y - finder[1])
    assert MEET_MIN - 1e-9 <= d <= MEET_MAX + 1e-9 and (MEET_MIN, MEET_MAX) == (0.8, 1.2)
    assert places.check_target(TRUTH, x, y) is None
    assert abs(places.wrap(yaw - math.atan2(finder[1] - y, finder[0] - x))) < 1e-6


def test_meeting_spot_none_when_cramped():
    grid, res, origin = TRUTH
    walls = np.full_like(grid, 100)
    assert meeting_spot((walls, res, origin), (2.5, -0.6), (0.0, 0.0)) is None


def test_declarations_have_message():
    tools = PLANNER_TOOLS + RESPONDER_TOOLS + FINDER_TOOLS + PARTNER_TOOLS + SUMMARY_TOOLS
    assert [t['name'] for t in tools] == ['propose_split', 'accept_split', 'counter_split', 'report_found',
                                          'go_to_partner', 'tell_user']
    for t in tools:
        assert t['type'] == 'function'
        assert t['parameters']['properties']['message']['type'] == 'string'
        assert 'message' in t['parameters']['required']
    for t in (PLANNER_TOOLS[0], RESPONDER_TOOLS[1]):
        for key in ('mine', 'yours'):
            prop = t['parameters']['properties'][key]
            assert prop['type'] == 'array' and prop['items']['enum'] == list(POINT_IDS)
