"""What the two dogs say to each other and the checks around it (spec 2026-12-05, 3 and 4). Plain Python.

Every sentence a dog's model says is the `message` argument of one of these tools, so what the timeline shows is
always tied to an action; the program adds the facts (which points, where the thing is) from the arguments.
"""
import math

from robot_dog_agent import places

POINT_IDS = tuple(p.id for p in places.PLACES)
MIN_POINTS, MAX_POINTS = 3, 5  # observation points per dog
MEET_MIN, MEET_MAX = 0.8, 1.2  # m from the dog that found the thing
MEET_RADII = (0.8, 1.0, 1.2)
MEET_ANGLES = 24


def short_name(point_id):
    return places.find_place(point_id).name.split('（')[0]


def check_split(mine, yours):
    """None when every point goes to exactly one dog and each has 3-5 of them; else the reason, in Chinese."""
    if not isinstance(mine, list) or not isinstance(yours, list):
        return '分工要是兩份觀察點清單'
    unknown = [p for p in mine + yours if p not in POINT_IDS]
    if unknown:
        return '沒有這些觀察點：%s' % '、'.join(map(str, unknown))
    twice = sorted({p for p in mine + yours if (mine + yours).count(p) > 1})
    if twice:
        return '這些觀察點分給了兩次：%s' % '、'.join(short_name(p) for p in twice)
    missing = [p for p in POINT_IDS if p not in mine + yours]
    if missing:
        return '這些觀察點沒有人負責：%s' % '、'.join(short_name(p) for p in missing)
    if not (MIN_POINTS <= len(mine) <= MAX_POINTS and MIN_POINTS <= len(yours) <= MAX_POINTS):
        return '每隻要負責 %d～%d 個觀察點（現在是 %d 和 %d）' % (MIN_POINTS, MAX_POINTS, len(mine), len(yours))
    return None


def default_split(pose1, pose2):
    """(dog 1's points, dog 2's points), four each: the ones relatively nearer to dog 1 go to dog 1."""
    def edge(place):
        return math.hypot(place.x - pose1[0], place.y - pose1[1]) - math.hypot(place.x - pose2[0], place.y - pose2[1])
    order = sorted(places.PLACES, key=edge)
    return [p.id for p in order[:4]], [p.id for p in order[4:]]


def split_facts(ids1, ids2):
    return '（狗1：%s；狗2：%s）' % ('、'.join(short_name(p) for p in ids1), '、'.join(short_name(p) for p in ids2))


def found_facts(name, x, y):
    return '（%s，(%.2f, %.2f)）' % (name, x, y)


def meeting_spot(truth, finder_xy, partner_xy):
    """(x, y, yaw) 0.8-1.2 m from the finder, standable, with nothing between, facing it; nearest the partner. Or None."""
    best = None
    for radius in MEET_RADII:
        for k in range(MEET_ANGLES):
            a = 2.0 * math.pi * k / MEET_ANGLES
            x, y = finder_xy[0] + radius * math.cos(a), finder_xy[1] + radius * math.sin(a)
            if places.check_target(truth, x, y) is not None or not places.clear_line(truth, (x, y), finder_xy):
                continue
            d = math.hypot(x - partner_xy[0], y - partner_xy[1])
            if best is None or d < best[0]:
                best = (d, x, y)
    if best is None:
        return None
    _, x, y = best
    return x, y, math.atan2(finder_xy[1] - y, finder_xy[0] - x)


def _message(extra=None, required=()):
    props = {'message': {'type': 'string',
                         'description': 'What you say, in Traditional Chinese, one or two short sentences, as to a '
                                        'teammate. Do not list place names or coordinates: the program adds them.'}}
    props.update(extra or {})
    return {'type': 'object', 'properties': props, 'required': ['message'] + list(required)}


_POINTS = {'type': 'array', 'items': {'type': 'string', 'enum': list(POINT_IDS)}}
_SPLIT = {'mine': dict(_POINTS, description='the observation points you will search'),
          'yours': dict(_POINTS, description='the observation points your partner will search')}

PLANNER_TOOLS = [
    {'type': 'function', 'name': 'propose_split',
     'description': 'Propose who searches which observation points: every point to exactly one of you, 3 to 5 each.',
     'parameters': _message(_SPLIT, ('mine', 'yours'))}]
RESPONDER_TOOLS = [
    {'type': 'function', 'name': 'accept_split', 'description': "Agree to your partner's split.",
     'parameters': _message()},
    {'type': 'function', 'name': 'counter_split',
     'description': 'Propose a different split instead (only once). mine: your points, yours: your partner\'s.',
     'parameters': _message(_SPLIT, ('mine', 'yours'))}]
FINDER_TOOLS = [
    {'type': 'function', 'name': 'report_found', 'description': 'Tell your partner you found the thing.',
     'parameters': _message()}]
PARTNER_TOOLS = [
    {'type': 'function', 'name': 'go_to_partner',
     'description': 'Answer your partner and walk over to meet them next to the thing.',
     'parameters': _message()}]
SUMMARY_TOOLS = [
    {'type': 'function', 'name': 'tell_user', 'description': 'Tell the person how the search went.',
     'parameters': _message()}]
