import json
import os

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')   # before PyQt5 is imported: no window appears

from PyQt5.QtWidgets import QApplication  # noqa: E402

from robot_dog_agent.team import Event  # noqa: E402
from robot_dog_agent.team_gui import NO_CAMERA, TeamWindow  # noqa: E402

APP = QApplication.instance() or QApplication([])
RED = bytes([255, 0, 0])


class FakeSession:
    def __init__(self):
        self.state, self.submitted, self.stops, self.shutdowns = 'idle', [], 0, 0
        self.poses = {'dog1': (0.0, 0.0, 0.0), 'dog2': (-1.5, 2.0, -1.57)}

    def submit(self, text):
        self.submitted.append(text)
        return True

    def stop(self):
        self.stops += 1

    def shutdown(self):
        self.shutdowns += 1
        return True

    def pose(self, key):
        return self.poses[key]


def window(**kw):
    session = FakeSession()
    w = TeamWindow(session, **kw)
    return w, session


def test_say_line_format_and_colour():
    w, _ = window()
    w.on_event(Event('say', 'dog2', 'dog1', '找到了'))
    w.on_event(Event('say', 'dog1', 'you', '好'))
    w.on_event(Event('user', 'you', None, '幫我找洗衣機'))
    text, html = w.timeline.toPlainText(), w.timeline.toHtml()
    assert '狗2 → 狗1：找到了' in text and '狗1 → 你：好' in text and '你：幫我找洗衣機' in text
    assert '#8e24aa' in html and '#1565c0' in html and '#90caf9' in html


def test_log_lines_are_grey_and_indented():
    w, _ = window()
    w.on_event(Event('log', 'dog2', None, 'look_around → 沒看到'))
    w.on_event(Event('log', None, None, '已停止'))
    text, html = w.timeline.toPlainText(), w.timeline.toHtml()
    assert '[狗2] look_around → 沒看到' in text and '已停止' in text and '#888888' in html


def test_state_updates_status_lines():
    w, _ = window()
    w.on_event(Event('state', 'dog1', None, '搜尋 洗衣機'))
    w.on_event(Event('state', 'dog2', None, '走向狗1'))
    assert '搜尋 洗衣機' in w.status1.text() and '狗1' in w.status1.text()
    assert '走向狗1' in w.status2.text()


def test_input_locked_while_busy_stop_enabled():
    w, session = window()
    w.on_event(Event('state', None, None, 'busy'))
    assert not w.input.isEnabled() and not w.send_button.isEnabled() and w.stop_button.isEnabled()
    w.stop_button.click()
    assert session.stops == 1
    w.on_event(Event('state', None, None, 'idle'))
    assert w.input.isEnabled() and not w.stop_button.isEnabled()


def test_two_cameras_and_no_camera_text():
    frames = [None, None]
    w, _ = window(latest_frames=(lambda: frames[0], lambda: frames[1]))
    w.refresh_frames()
    assert w.camera1.text() == NO_CAMERA and w.camera2.text() == NO_CAMERA
    import time
    frames[0] = (2, 1, RED * 2, time.monotonic())
    w.refresh_frames()
    assert w.camera1.pixmap() is not None and not w.camera1.pixmap().isNull()
    assert w.camera2.text() == NO_CAMERA


def test_zones_event_sets_map_zones():
    w, _ = window()
    w.on_event(Event('zones', None, None, json.dumps({'dog1': ['master_bedroom'], 'dog2': ['kitchen']})))
    assert w.map_widget.zones == {'master_bedroom': 'dog1', 'kitchen': 'dog2'}
    w.on_event(Event('zones', None, None, json.dumps({})))
    assert w.map_widget.zones == {}


def test_send_goes_to_the_session():
    w, session = window()
    w.on_event(Event('state', None, None, 'idle'))
    w.input.setText('幫我找洗衣機')
    w.send_button.click()
    assert session.submitted == ['幫我找洗衣機'] and w.input.text() == ''


def test_map_follows_both_poses():
    w, _ = window()
    w.refresh_map()
    assert w.map_widget.pose == (0.0, 0.0, 0.0) and w.map_widget.pose2 == (-1.5, 2.0, -1.57)


def test_target_event_draws_the_found_thing():
    w, _ = window()
    w.on_event(Event('target', None, None, json.dumps([2.5, -1.1])))
    assert w.map_widget.target == (2.5, -1.1)
    w.on_event(Event('target', None, None, json.dumps(None)))
    assert w.map_widget.target is None
