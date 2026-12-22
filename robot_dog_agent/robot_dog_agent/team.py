"""Two dogs search together (spec 2026-12-05, 3 and 4). Plain Python: robots, toolboxes and models come in.

A mission: both dogs walk to wherever there is most left to see and share what they have looked at, so nobody splits
the apartment beforehand (viewpoints.ViewPlanner, spec 2026-12-22); the first to find the thing tells the other, which
walks over to meet it, and the finder tells the person. Without a planner (--search fixed, or no map yet) the dogs'
models first agree on a split of the preset places (propose / accept or counter once). The models only talk at those
moments, and only through tool calls whose `message` is what the timeline shows (team_tools); everything else falls
back to plain defaults.
"""
import json
import math
import re
import threading
import time
from collections import namedtuple

from robot_dog_agent import places
from robot_dog_agent.budget import Budget
from robot_dog_agent.team_tools import (check_split, default_split, found_facts, meeting_spot, short_name,
                                        split_facts)
from robot_dog_agent.tools import NO_MAP

Event = namedtuple('Event', 'kind speaker listener text')  # kind: user / say / log / state / zones / target
Dog = namedtuple('Dog', 'key name robot toolbox llm')       # key 'dog1' | 'dog2', name '狗1' | '狗2'

MAX_REQUESTS = 14   # text requests to the models per mission (the client's own retries do not count)
TURN_SENDS = 4      # sends in one turn of one dog's model
LOOKS_PER_POINT = 4
MAX_PHOTOS = 32     # pictures per mission, the memory check included
NAMES = {'dog1': '狗1', 'dog2': '狗2', 'you': '你'}
DOG2_PREFIX = re.compile(r'^\s*(狗2|dog2)[\s，,、:：]*', re.IGNORECASE)


def route(text):
    """('search', text) for a thing to find, ('dog2', rest) for the second dog, else ('dog1', text)."""
    m = DOG2_PREFIX.match(text)
    if m:
        return 'dog2', text[m.end():].strip()
    if '找' in text or '在哪' in text:
        return 'search', text
    return 'dog1', text


class Stopped(BaseException):
    """The user pressed Stop. A BaseException, so the handlers of model and tool errors let it through."""


def interruptible_sleep(event):
    """A sleep for GeminiClient's retry waits that ends with Stopped as soon as event is set (Stop pressed)."""
    def sleep(seconds):
        if event.wait(seconds):
            raise Stopped()
    return sleep


class Mission:
    def __init__(self, dog1, dog2, memory, truth, emit, extract_target, budget=None, clock=time.monotonic,
                 make_planner=None):
        """make_planner() -> a new viewpoints.ViewPlanner for 'dog1' and 'dog2', or None while there is no map."""
        self.dogs = {'dog1': dog1, 'dog2': dog2}
        self.memory, self.truth, self.emit, self.extract_target = memory, truth, emit, extract_target
        self.budget = budget or Budget(MAX_REQUESTS)
        self.clock = clock
        self.make_planner = make_planner
        self.zones = {}
        self.photos_left = MAX_PHOTOS
        self._stopped = False
        self._stop_logged = False

    # --- helpers -------------------------------------------------------------------------------------------------

    def stop(self):
        """Cancel everything; after this the mission makes no more moves."""
        self._stopped = True
        for dog in self.dogs.values():
            dog.robot.cancel()
        if not self._stop_logged:  # at once: a model answer or a retry wait may hold the mission a while longer
            self._stop_logged = True
            self._log('已停止')

    def _check(self):
        if self._stopped:
            raise Stopped()

    def _say(self, speaker, listener, text):
        self.emit(Event('say', speaker, listener, text))

    def _log(self, text, speaker=None):
        self.emit(Event('log', speaker, None, text))

    def _state(self, dog, text):
        self.emit(Event('state', dog.key, None, text))

    def _partner(self, dog):
        return self.dogs['dog2' if dog.key == 'dog1' else 'dog1']

    def _turn(self, dog, prompt, handlers):
        """One turn of the dog's model: up to TURN_SENDS sends; handlers {tool: fn(args) -> result} are the only
        tools it may use now. True when a handler reported 'ok'."""
        text, results, acted = prompt, None, False
        for _ in range(TURN_SENDS):
            self._check()
            if not self.budget.spend():
                self._log('模型請求用完了（%d 次），改用預設做法' % self.budget.limit, dog.key)
                self._drop_unanswered(dog, results)
                return acted
            try:
                reply = dog.llm.send(text=text, results=results)
            except Exception as e:  # the message of a client error is written for the user; others: the class only
                self._log('%s 的模型出錯：%s' % (dog.name, e if type(e).__name__ == 'GeminiError' else type(e).__name__),
                          dog.key)
                dog.llm.reset()
                return acted
            results = None
            self._check()
            if not reply.calls:
                if reply.text.strip() and not acted:
                    self._log('%s 沒有用工具回答（不算數）：%s' % (dog.name, reply.text.strip()), dog.key)
                return acted
            results = []
            for call in reply.calls:
                handler = handlers.get(call.name)
                if handler is None:
                    result = {'status': 'error', 'reason': '現在只能用：%s' % '、'.join(handlers)}
                else:
                    result = handler(call.args if isinstance(call.args, dict) else {})
                    acted = acted or result.get('status') in ('ok', 'reached')
                results.append((call, result))
            text = None
        self._drop_unanswered(dog, results)
        return acted

    @staticmethod
    def _drop_unanswered(dog, results):
        """The conversation ends in tool calls whose results were never sent: the server would refuse its next turn
        (HTTP 400, which the client answers with a silent, uncounted resend), so start this dog's next turn afresh."""
        if results is not None:
            dog.llm.reset()

    @staticmethod
    def _message(args):
        m = args.get('message')
        return m.strip() if isinstance(m, str) and m.strip() else None

    # --- the mission ---------------------------------------------------------------------------------------------

    def run(self, text):
        self.emit(Event('user', 'you', None, text))
        try:
            self._run(text)
        except Stopped:
            pass
        except Exception as e:  # the message of a client error is written for the user; others: the class only
            self._log('出錯了，任務中止：%s' % (e if type(e).__name__ == 'GeminiError' else type(e).__name__))
        finally:
            if self._stopped and not self._stop_logged:
                self._stop_logged = True
                self._log('已停止')
            for dog in self.dogs.values():
                dog.llm.reset()
            self.zones = {}
            self.emit(Event('zones', None, None, json.dumps({})))
            self.emit(Event('target', None, None, json.dumps(None)))

    def _run(self, text):
        self._check()
        target = None
        if self.budget.spend():
            target = self.extract_target(text)
        self._check()
        if not target:
            self._log('聽不懂要找什麼，請說「幫我找 X」')
            return
        found = self._from_memory(target)
        if found is None:
            planner = self.make_planner() if self.make_planner else None
            if self.make_planner and planner is None:
                self._log(NO_MAP)
            split = self._split(target) if planner is None else None
            found, results, last = self._search(target, split, planner)
            if found is None:
                self._summary_not_found(target, results, last)
                return
        self._meet(target, *found)

    def _from_memory(self, target):
        """(finder, name, x, y) when a remembered target is there again; it is forgotten when it is not."""
        for item in [i for i in self.memory.items if i.name == target]:
            self._check()
            dog = min(self.dogs.values(), key=lambda d: math.hypot(item.x - d.robot.pose()[0], item.y - d.robot.pose()[1]))
            self._say(dog.key, self._partner(dog).key, '我記得%s在 (%.2f, %.2f)，我先過去看看。' % (target, item.x, item.y))
            self._state(dog, '確認記憶中的%s' % target)
            went = dog.toolbox._go_near(dog.robot.pose(), item)
            self._check()
            if went['status'] != 'reached':
                self._log('沒辦法確認記憶中的%s：走不過去（%s），先不刪除，改成分頭找' % (target, went.get('reason', went['status'])),
                          dog.key)
                continue
            seen, status = dog.toolbox._look_four_ways(target, min(LOOKS_PER_POINT, self.photos_left))
            self.photos_left -= len(seen)
            self._check()
            if status == 'found':
                return dog, item.name, item.x, item.y, True
            if status != 'done':
                self._log('沒辦法確認記憶中的%s：照片一直失敗，先不刪除，改成分頭找' % target, dog.key)
                continue
            self.memory.remove(item.id)
            self._say(dog.key, self._partner(dog).key, '%s不在記得的地方，我們分頭找吧。' % target)
        return None

    def _split(self, target):
        d1, d2 = self.dogs['dog1'], self.dogs['dog2']
        for dog in (d1, d2):
            self._state(dog, '分工中')
        p1, p2 = d1.robot.pose(), d2.robot.pose()
        def point_lines(me, other, other_name):
            return '\n'.join('%s：%s，離你 %.1f m、離%s %.1f m' % (
                p.id, short_name(p.id), math.hypot(p.x - me[0], p.y - me[1]), other_name,
                math.hypot(p.x - other[0], p.y - other[1])) for p in places.PLACES)
        lines = point_lines(p1, p2, '狗2')
        proposal, heard = {}, {}

        def propose(args):
            mine, yours = args.get('mine'), args.get('yours')
            reason = check_split(mine, yours)
            if reason:
                return {'status': 'error', 'reason': reason}
            if proposal:
                return {'status': 'error', 'reason': '已經提過分法了'}
            proposal.update(dog1=list(mine), dog2=list(yours))
            heard['dog1'] = self._message(args) or '這樣分工好嗎？'
            self._say('dog1', 'dog2', heard['dog1'] + split_facts(mine, yours))
            return {'status': 'ok'}
        self._turn(d1, '我們要一起找「%s」。你是狗1，夥伴是狗2。你在 (%.2f, %.2f)，狗2 在 (%.2f, %.2f)。觀察點：\n%s\n'
                       '請用 propose_split 提出分工：每個點剛好分給一隻，每隻 3～5 個，並用 message 跟狗2 說一句話。'
                   % (target, p1[0], p1[1], p2[0], p2[1], lines), {'propose_split': propose})
        if not proposal:
            mine, yours = default_split(p1, p2)
            proposal.update(dog1=mine, dog2=yours)
            self._log('狗1 沒有提出合規的分工，用預設分法' + split_facts(mine, yours))
            heard['dog1'] = '我們照距離分工吧。'
            self._say('dog1', 'dog2', heard['dog1'] + split_facts(mine, yours))

        answer = {}

        def accept(args):
            if answer:
                return {'status': 'error', 'reason': '已經說過了'}
            answer['kind'] = 'accept'
            self._say('dog2', 'dog1', self._message(args) or '好。')
            return {'status': 'ok'}

        def counter(args):
            if answer:
                return {'status': 'error', 'reason': '只能回應一次'}
            mine, yours = args.get('mine'), args.get('yours')  # mine: dog 2's points
            reason = check_split(yours, mine)
            if reason:
                return {'status': 'error', 'reason': reason}
            answer.update(kind='counter', dog1=list(yours), dog2=list(mine))
            heard['dog2'] = self._message(args) or '我想這樣分。'
            self._say('dog2', 'dog1', heard['dog2'] + split_facts(yours, mine))
            return {'status': 'ok'}
        self._turn(d2, '我們要一起找「%s」。你是狗2，夥伴是狗1。狗1 對你說：「%s」\n分工：你負責 %s；狗1 負責 %s。觀察點：\n%s\n'
                       '同意就呼叫 accept_split，並用 message 回一句話；想改分法可以修改一次（mine 是你的點，yours 是狗1 的點）。'
                   % (target, heard['dog1'], '、'.join(short_name(p) for p in proposal['dog2']),
                      '、'.join(short_name(p) for p in proposal['dog1']), point_lines(p2, p1, '狗1')),
                   {'accept_split': accept, 'counter_split': counter})
        final = {'dog1': proposal['dog1'], 'dog2': proposal['dog2']}
        if answer.get('kind') == 'counter':
            agreed = {}

            def accept1(args):
                if agreed:
                    return {'status': 'error', 'reason': '已經說過了'}
                agreed['yes'] = True
                self._say('dog1', 'dog2', self._message(args) or '好，就照你說的。')
                return {'status': 'ok'}

            def counter1(args):
                return {'status': 'error', 'reason': '只能修改一次，不能再改'}
            self._turn(d1, '狗2 對你說：「%s」它想改分法：你負責 %s，它負責 %s。同意就呼叫 accept_split，並用 message 回一句話。'
                       % (heard['dog2'], '、'.join(short_name(p) for p in answer['dog1']),
                          '、'.join(short_name(p) for p in answer['dog2'])),
                       {'accept_split': accept1, 'counter_split': counter1})
            if agreed:
                final = {'dog1': answer['dog1'], 'dog2': answer['dog2']}
            else:
                self._log('狗1 沒有同意修改，維持原案' + split_facts(final['dog1'], final['dog2']))
        elif not answer:
            self._log('狗2 沒有回應，照狗1 的分法')
        self.zones = final
        self.emit(Event('zones', None, None, json.dumps(final)))
        return final

    def photo_caps(self, split):
        """Pictures each dog may take: 4 per point, shared out by points when fewer are left (memory check)."""
        n1, n2 = len(split['dog1']), len(split['dog2'])
        want = {'dog1': LOOKS_PER_POINT * n1, 'dog2': LOOKS_PER_POINT * n2}
        left = max(self.photos_left, 0)
        if want['dog1'] + want['dog2'] <= left:
            return want
        cap1 = left * n1 // max(n1 + n2, 1)
        return {'dog1': cap1, 'dog2': left - cap1}

    def _search(self, target, split, planner=None):
        """(found or None, results by dog key, key of the dog that finished last). The dogs go where the planner sends
        them, or without one each through its own points of the split."""
        found, results, order, lock = [], {}, [], threading.Lock()

        def other_found(dog):
            return self._stopped or (found and found[0].key != dog.key)

        def on_found(dog):
            with lock:
                if not found:
                    found.append(dog)
                    self._partner(dog).robot.cancel()  # stop its walk or turn now, not after the next point
        if planner is None:
            look_for, still_to_visit = self._point_search(target, split, other_found, on_found)
        else:
            look_for, still_to_visit = self._view_search(target, planner, other_found, on_found)

        def one(dog):
            self._state(dog, '搜尋 %s' % target)
            try:
                results[dog.key] = look_for(dog)
            except Exception as e:  # e.g. the dog lost its pose: its points were not searched
                results[dog.key] = {'status': 'error', 'reason': str(e) or type(e).__name__, 'checked': [],
                                    'unreachable': []}
            with lock:
                order.append(dog.key)
                first_done = len(order) == 1
            if first_done and not found and not self._stopped:
                self._step_aside(dog, still_to_visit(self._partner(dog)))
                self._state(dog, '等待夥伴')
            if planner is not None:  # only now: until it is out of the way the partner may be waiting for it
                planner.finish(dog.key)
        threads = [threading.Thread(target=one, args=(d,), daemon=True) for d in self.dogs.values()]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        self._check()
        for dog in self.dogs.values():
            dog.robot.clear_cancel()
        if not found:
            return None, results, order[-1]
        finder = found[0]
        r = results[finder.key]
        beside = r.get('status') == 'reached'  # the walk next to it may fail (no room, Nav2) after it was seen
        return (finder, r.get('name', target), r.get('object_x'), r.get('object_y'), beside), results, order[-1]

    def _point_search(self, target, split, other_found, on_found):
        """(look_for(dog) -> its result, still_to_visit(dog) -> [(x, y)]) for a search from the preset places."""
        caps = self.photo_caps(split)
        visited = {'dog1': set(), 'dog2': set()}   # the points each dog is done with, found or not

        def look_for(dog):
            partner = self._partner(dog)

            def on_point(point_id, outcome):
                visited[dog.key].add(point_id)
                if outcome == 'found':
                    return on_found(dog)
                if other_found(dog):
                    return
                line = '%s沒有。' if outcome == 'not_here' else '%s走不到，跳過。'
                self._say(dog.key, partner.key, line % short_name(point_id))

            def on_look(point_id, n):
                if not other_found(dog):
                    self._state(dog, '搜尋 %s：%s（第 %d 張照片）' % (target, short_name(point_id), n))
            return dog.toolbox.search(target, split[dog.key], should_stop=lambda: other_found(dog), on_point=on_point,
                                      looks_per_point=LOOKS_PER_POINT, max_looks=caps[dog.key], on_look=on_look)

        def still_to_visit(dog):
            return [(p.x, p.y) for p in map(places.find_place, split[dog.key]) if p.id not in visited[dog.key]]
        return look_for, still_to_visit

    def _view_search(self, target, planner, other_found, on_found):
        """The same two functions for a search from the views the planner chooses."""
        photos = Budget(max(self.photos_left, 0))
        going = {}  # the named place near each dog's view, to say so only when that changes

        def look_for(dog):
            partner = self._partner(dog)

            def partner_pose():
                try:
                    return partner.robot.pose(wait=0)
                except RuntimeError:  # it lost its pose: Nav2 still keeps this dog clear of it
                    return None

            def on_view(place_id):
                if other_found(dog):
                    return
                if place_id is None:
                    return self._state(dog, '等%s讓開' % partner.name)
                self._state(dog, '搜尋 %s：去%s' % (target, places.around(place_id)))
                if going.get(dog.key) != place_id:
                    line = '還沒看到，我換去看%s。' if dog.key in going else '我先去看%s。'
                    going[dog.key] = place_id
                    self._say(dog.key, partner.key, line % places.around(place_id))

            def on_look(place_id, n):
                if not other_found(dog):
                    self._state(dog, '搜尋 %s：%s（第 %d 張照片）' % (target, places.around(place_id), n))
            return dog.toolbox.explore(target, planner, photos, key=dog.key, partner=partner_pose,
                                       should_stop=lambda: other_found(dog), on_view=on_view, on_look=on_look,
                                       on_found=lambda: on_found(dog))

        def still_to_visit(dog):
            spot = planner.claimed(dog.key)
            return [spot] if spot else []
        return look_for, still_to_visit

    def _step_aside(self, dog, partner_spots):
        """A dog that is done waits for the other one; the other one may need the way it stands in (the kitchen aisle is
        the only one between the two halves of the apartment), so it first walks to a spot that is out of the way
        and away from the spots (x, y) its partner still has to visit. Never fails the search: staying put is allowed."""
        try:
            self._state(dog, '讓開通道')
            dog.toolbox.step_aside(keep_away=partner_spots)
        except Exception as e:  # e.g. the dog lost its pose
            self._log('%s沒能讓開通道：%s' % (dog.name, str(e) or type(e).__name__), dog.key)

    def _meet(self, target, finder, name, x, y, beside):
        partner = self._partner(finder)
        facts = found_facts(name, x, y)
        where = '你現在站在它旁邊' if beside else '但你走不到它旁邊，現在停在看得到它的地方'
        self._state(finder, '找到%s' % name)
        self.emit(Event('target', None, None, json.dumps([round(x, 3), round(y, 3)])))
        told = {}

        def report(args):
            if told:
                return {'status': 'error', 'reason': '已經說過了'}
            told['message'] = self._message(args) or '找到了！'
            self._say(finder.key, partner.key, told['message'] + facts)
            return {'status': 'ok'}
        self._turn(finder, '你找到「%s」了，在 (%.2f, %.2f)，%s。請呼叫 report_found，用 message 告訴%s。'
                   % (name, x, y, where, partner.name), {'report_found': report})
        if not told:
            told['message'] = '找到了！'
            self._say(finder.key, partner.key, told['message'] + facts)
        walked = {}

        def walk(args):
            if walked:
                return {'status': 'error', 'reason': '已經說過了'}
            walked['yes'] = True
            self._say(partner.key, finder.key, self._message(args) or '收到，我過去。')
            return self._walk_to(partner, finder)
        self._turn(partner, '%s對你說：「%s」它找到「%s」了，在 (%.2f, %.2f)。請呼叫 go_to_partner，用 message 回一句話，'
                            '然後你會走過去會合。' % (finder.name, told['message'], name, x, y), {'go_to_partner': walk})
        if not walked:
            self._log('%s 沒有回應，用預設做法走過去會合' % partner.name, partner.key)
            self._walk_to(partner, finder)
        self._check()
        said = {}

        def tell(args):
            if said:
                return {'status': 'error', 'reason': '已經說過了'}
            said['yes'] = True
            self._say(finder.key, 'you', (self._message(args) or '找到了。') + facts)
            return {'status': 'ok'}
        self._turn(finder, '請呼叫 tell_user，用 message 告訴使用者找到了「%s」，以及你們現在在哪裡。' % name,
                   {'tell_user': tell})
        if not said:
            self._say(finder.key, 'you', ('%s找到了，我站在它旁邊。' if beside else '%s找到了，但我走不到它旁邊。') % name
                      + facts)
        self._state(finder, '待命')
        self._state(partner, '待命')

    def _walk_to(self, partner, finder):
        self._check()
        fx, fy, _ = finder.robot.pose()
        spot = meeting_spot(self.truth, (fx, fy), partner.robot.pose()[:2])
        if spot is None:
            self._say(partner.key, finder.key, '你旁邊沒有地方可以站，我在這裡等你。')
            return {'status': 'blocked', 'reason': 'no room to stand near the partner'}
        self._state(partner, '走向%s' % finder.name)
        # no clear_cancel here: a Stop pressed while the spot was worked out must hold (the search cleared both dogs)
        return partner.toolbox._navigate(partner.robot.pose(), spot)

    def _summary_not_found(self, target, results, last):
        dog = self.dogs[last]
        failed = {key: r.get('reason') or r.get('status') for key, r in results.items()
                  if r.get('status') in ('error', 'canceled')}
        checked = list(dict.fromkeys(p for r in results.values() for p in r['checked']))
        views = [r for r in results.values() if 'out_of_photos' in r]  # results of Toolbox.explore
        out_of_photos = any(r['out_of_photos'] for r in views)
        if views:
            facts = '（拍了 %d 張照片，看過：%s；走不到的位置 %d 個' % (
                sum(r['looks'] for r in views), '、'.join(map(places.around, checked)) or '無', sum(r['unreachable'] for r in views))
        else:
            facts = '（查過：%s；走不到：%s' % ('、'.join(map(short_name, checked)) or '無', '、'.join(
                short_name(p) for r in results.values() for p in r['unreachable']) or '無')
        facts += ''.join('；%s沒辦法搜尋：%s' % (NAMES[key], why) for key, why in failed.items()) + '）'
        if failed:
            situation = '有一隻沒辦法完成搜尋（%s），所以不能說都沒有' % '；'.join(
                '%s：%s' % (NAMES[key], why) for key, why in failed.items())
            default = '這次沒辦法找完，%s。' % '、'.join('%s沒辦法搜尋' % NAMES[key] for key in failed)
        elif views and not any(r['looks'] for r in views):
            situation = '一張照片都沒拍到，因為地圖上沒有你們走得到又看得到東西的位置，所以不能說沒有'
            default = '這次沒辦法找，地圖上沒有可以去看的位置。'
        elif out_of_photos:
            facts = facts[:-1] + '；照片用完了，還有地方沒看）'
            situation = '看過的地方都沒有，但照片用完了，還有地方沒看，所以不能說一定沒有'
            default = '看過的地方都沒有%s，但是還沒看完。' % target
        else:
            situation, default = '你們都沒找到', '我們都沒找到%s。' % target
        said = {}

        def tell(args):
            if said:
                return {'status': 'error', 'reason': '已經說過了'}
            said['yes'] = True
            self._say(dog.key, 'you', (self._message(args) or default) + facts)
            return {'status': 'ok'}
        self._turn(dog, '找「%s」的結果：%s。請呼叫 tell_user，用 message 告訴使用者。' % (target, situation),
                   {'tell_user': tell})
        if not said:
            self._say(dog.key, 'you', default + facts)
        for d in self.dogs.values():
            self._state(d, '待命')


def in_thread(fn):
    thread = threading.Thread(target=fn, daemon=True)
    thread.start()
    return thread


class TeamSession:
    """One command at a time for the team window, run off the UI thread; everything is told to on_event(Event).
    robots {key: robot}; agents {key: agent.Agent} for commands to one dog; new_mission(emit) -> Mission.
    State changes go out as Event('state', None, None, 'busy' | 'idle' | 'starting' | 'failed')."""

    def __init__(self, robots, agents, new_mission, run=in_thread, state='idle'):
        self.robots, self.agents, self.new_mission, self._run = robots, agents, new_mission, run
        self.on_event = lambda event: None
        self.state, self._mission, self._job = state, None, None
        self._activity = {}  # each dog's last status line, which progress() adds the remaining distance to
        self.stop_event = threading.Event()  # set by Stop: ends the model clients' retry waits (interruptible_sleep)

    def _emit(self, event):
        if event.kind == 'state' and event.speaker in ('dog1', 'dog2'):
            self._activity[event.speaker] = event.text
        self.on_event(event)

    def progress(self, key, distance):
        """Toolbox on_progress of the dog `key`: its status line with the metres left (0: Nav2 has no path yet)."""
        if distance > 0.0 and key in self._activity:
            self.on_event(Event('state', key, None, '%s，剩 %.1f m' % (self._activity[key], distance)))

    def set_state(self, state):
        self.state = state
        self._emit(Event('state', None, None, state))

    def submit(self, text):
        """Start a command; False when there is nothing to send or the team is not idle."""
        text = text.strip()
        if not text or self.state != 'idle':
            return False
        for robot in self.robots.values():
            robot.clear_cancel()  # a Stop left over from the last command must not hit this one
        self.stop_event.clear()
        kind, rest = route(text)
        self.set_state('busy')

        def job():
            try:
                if kind == 'search':
                    try:
                        self._mission = self.new_mission(self._emit)
                        self._mission.run(text)
                    except Exception as e:
                        message = str(e) if type(e).__name__ == 'GeminiError' else type(e).__name__
                        self._emit(Event('log', None, None, '出錯了：%s' % message))
                else:
                    self._emit(Event('user', 'you', None, text))
                    self._emit(Event('state', kind, None, '執行：%s' % (rest or text)))
                    try:
                        reply = self.agents[kind].ask(rest or text)
                        self._emit(Event('say', kind, 'you', reply))
                    except Stopped:
                        self._emit(Event('log', kind, None, '已停止'))
                    except Exception as e:
                        message = str(e) if type(e).__name__ == 'GeminiError' else type(e).__name__
                        self._emit(Event('log', kind, None, '出錯了：%s' % message))
            finally:
                self._mission = None
                if kind != 'search':
                    self._emit(Event('state', kind, None, '待命'))
                self.set_state('idle')
        self._job = self._run(job)
        return True

    def stop(self):
        if self.state != 'busy':
            return
        self.stop_event.set()
        mission = self._mission
        if mission is not None:
            mission.stop()
        for robot in self.robots.values():
            robot.cancel()

    def pose(self, key):
        """(x, y, yaw) of the dog now, or None (not started yet, or no transform); never waits."""
        robot = self.robots.get(key)
        if robot is None:
            return None
        try:
            return robot.pose(wait=0)
        except (RuntimeError, TypeError):
            return None

    def shutdown(self, timeout=10.0):
        """Cancel and wait for the running command; False when it did not end in time."""
        self.stop()
        for robot in self.robots.values():
            robot.cancel()
        if self._job is not None:
            self._job.join(timeout)
            if self._job.is_alive():
                return False
        return True
