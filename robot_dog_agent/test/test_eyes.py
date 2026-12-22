import numpy as np
import pytest

from robot_dog_agent.eyes import Eyes
from robot_dog_agent.objects import ObjectMemory
from robot_dog_agent.vision import Snapshot, transform_matrix

K = np.array([[466.0, 0.0, 320.0], [0.0, 466.0, 240.0], [0.0, 0.0, 1.0]])
OPTICAL = transform_matrix((0.178, 0.0, 0.28), (-0.5, 0.5, -0.5, 0.5))
ANSWER = '[{"label": "沙發", "box_2d": [375, 375, 625, 625]}]'


def picture():
    depth = np.full((480, 640), 2.0, np.float32)
    return Snapshot(bytes(640 * 480 * 3), 640, 480, depth, K, OPTICAL)


def eyes(tmp_path, answer=ANSWER, snap=picture):
    asked = []

    def ask_image(prompt, jpeg):
        asked.append((prompt, jpeg))
        if isinstance(answer, BaseException):
            raise answer
        return answer
    return Eyes(snap, ask_image, ObjectMemory(str(tmp_path / 'objects.json')), picture_wait=0.0), asked


def test_look_sends_the_picture_and_remembers(tmp_path):
    e, asked = eyes(tmp_path)
    (seen,) = e.look()
    assert seen.name == '沙發' and abs(seen.x - 2.178) < 1e-6 and abs(seen.y) < 1e-6
    assert [i.name for i in e.memory.items] == ['沙發']
    prompt, jpeg = asked[0]
    assert jpeg[:2] == b'\xff\xd8' and 'box_2d' in prompt


def test_look_without_a_picture(tmp_path):
    e, _ = eyes(tmp_path, snap=lambda: None)
    with pytest.raises(RuntimeError, match='no camera image yet'):
        e.look()


def test_look_tries_again_when_the_picture_is_late(tmp_path):
    # with two cameras in one process the depth image can lag the colour image for a second: wait for the next pair
    calls = []

    def late():
        calls.append(1)
        return picture() if len(calls) >= 3 else None
    e, asked = eyes(tmp_path, snap=late)
    (seen,) = e.look()
    assert seen.name == '沙發' and len(calls) == 3 and len(asked) == 1


def test_look_gives_up_after_the_tries(tmp_path):
    calls = []
    e, _ = eyes(tmp_path, snap=lambda: calls.append(1))
    with pytest.raises(RuntimeError, match='no camera image yet'):
        e.look()
    assert len(calls) == e.picture_tries


def test_look_waits_between_tries(tmp_path, monkeypatch):
    sleeps = []
    monkeypatch.setattr('robot_dog_agent.eyes.time.sleep', sleeps.append)
    e = Eyes(lambda: None, lambda p, j: '[]', ObjectMemory(str(tmp_path / 'objects.json')), picture_tries=3, picture_wait=0.4)
    with pytest.raises(RuntimeError):
        e.look()
    assert sleeps == [0.4, 0.4]                          # between the tries, not after the last one


def test_look_with_a_target_uses_it_in_the_prompt(tmp_path):
    e, asked = eyes(tmp_path)
    e.look(target='洗衣機')
    assert '洗衣機' in asked[0][0]


def test_look_lets_model_errors_through(tmp_path):
    e, _ = eyes(tmp_path, answer=ValueError('quota'))
    with pytest.raises(ValueError, match='quota'):
        e.look()
    assert e.memory.items == []


def test_an_x_first_model_is_asked_and_read_in_its_order(tmp_path):
    asked = []

    def ask_image(prompt, jpeg):
        asked.append(prompt)
        return '[{"label": "沙發", "bbox_2d": [375, 375, 625, 625]}]'
    e = Eyes(picture, ask_image, ObjectMemory(str(tmp_path / 'objects.json')), box_order='xyxy')
    (seen,) = e.look('沙發')
    assert 'bbox_2d' in asked[0] and abs(seen.x - 2.178) < 1e-6


@pytest.mark.parametrize('answers, asks, found', [
    ([ANSWER], 1, True),                        # a yes is taken at once, as before
    (['[]', '[]'], 2, False),                   # two times no: there is none
    (['[]', ANSWER, ANSWER], 3, True),          # the no was a slip
    (['[]', ANSWER, '[]'], 3, False),           # the yes was one
    (['sorry, I cannot', ANSWER, ANSWER], 3, True),  # an answer that cannot be read is no no
])
def test_a_no_about_the_target_is_asked_again(tmp_path, answers, asks, found):
    # a local model sometimes overlooks what it finds in the same picture the next time (README: 13% of 360 answers)
    left, pictures = list(answers), []

    def ask_image(prompt, jpeg):
        pictures.append((prompt, jpeg))
        return left.pop(0)
    snaps = []
    e = Eyes(lambda: snaps.append(1) or picture(), ask_image, ObjectMemory(str(tmp_path / 'objects.json')), ask_again=True)
    assert [s.name for s in e.look(target='沙發')] == (['沙發'] if found else [])
    assert len(pictures) == asks and len(set(pictures)) == 1 and len(snaps) == 1  # the same question, the same picture
    assert len(e.memory.items) == (1 if found else 0)


def test_only_a_target_is_asked_for_again_and_only_when_told_to(tmp_path):
    for target, again in ((None, True), ('沙發', False)):
        asked = []
        e = Eyes(picture, lambda p, j: asked.append(1) or '[]', ObjectMemory(str(tmp_path / 'objects.json')), ask_again=again)
        assert e.look(target) == [] and len(asked) == 1
