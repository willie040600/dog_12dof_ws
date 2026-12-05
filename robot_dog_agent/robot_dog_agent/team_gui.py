"""The team window, layout A (spec 2026-12-05, 5): two cameras on the left, the map and one timeline on the right.

Qt only (no ROS): the app feeds it frames, the map, paths and Events from team.TeamSession.
"""
import html
import json
import time

from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QImage, QPixmap
from PyQt5.QtWidgets import (QHBoxLayout, QLabel, QLineEdit, QMainWindow, QPushButton, QSizePolicy, QTextEdit,
                             QVBoxLayout, QWidget)

from robot_dog_agent.map_widget import MapWidget

NO_CAMERA = '沒有相機畫面'
FRAME_PERIOD_MS, MAP_PERIOD_MS = 100, 500
STALE_AFTER = 3.0  # s; an older frame is not shown
NAMES = {'you': '你', 'dog1': '狗1', 'dog2': '狗2'}
COLOURS = {'you': '#90caf9', 'dog1': '#1565c0', 'dog2': '#8e24aa'}
GREY = '#888888'
STATE_TEXT = {'starting': '啟動中…', 'failed': '啟動失敗', 'busy': '處理中…', 'idle': '待命'}


class TeamWindow(QMainWindow):
    events = pyqtSignal(object)  # team.Event, from any thread

    def __init__(self, session, latest_frames=(None, None), latest_map=None, latest_paths=(None, None),
                 objects=None, clock=time.monotonic):
        super().__init__()
        self.session, self.latest_frames, self.latest_map = session, latest_frames, latest_map
        self.latest_paths, self.objects, self.clock = latest_paths, objects, clock
        self.clean_shutdown, self._closed, self._map_version, self._shown = None, False, None, [None, None]
        self.setWindowTitle('機器狗小隊')
        self.setMinimumSize(1200, 760)

        self.camera1, self.camera2 = self._camera(), self._camera()
        self.status1, self.status2 = QLabel(), QLabel()
        for key, label in (('dog1', self.status1), ('dog2', self.status2)):
            label.setStyleSheet('color: %s; font-weight: bold;' % COLOURS[key])
            label.setText('● %s %s' % (NAMES[key], STATE_TEXT['idle']))
        left = QVBoxLayout()
        for camera, status in ((self.camera1, self.status1), (self.camera2, self.status2)):
            left.addWidget(camera, 1)
            left.addWidget(status)

        self.map_widget = MapWidget()
        self.timeline = QTextEdit()
        self.timeline.setReadOnly(True)
        self.input = QLineEdit()
        self.input.setPlaceholderText('對兩隻狗說話，例如：幫我找洗衣機、狗2 去廚房')
        self.input.returnPressed.connect(self._send)
        self.send_button = QPushButton('送出')
        self.send_button.clicked.connect(self._send)
        self.stop_button = QPushButton('全部停止')
        self.stop_button.setMinimumHeight(40)
        self.stop_button.setStyleSheet('QPushButton:enabled { background: #c62828; color: white; font-weight: bold; }')
        self.stop_button.clicked.connect(lambda: self.session.stop())
        entry = QHBoxLayout()
        entry.addWidget(self.input, 1)
        entry.addWidget(self.send_button)
        right = QVBoxLayout()
        right.addWidget(self.map_widget, 3)
        right.addWidget(self.timeline, 2)
        right.addLayout(entry)
        right.addWidget(self.stop_button)
        columns = QHBoxLayout()
        columns.addLayout(left, 2)
        columns.addLayout(right, 3)
        central = QWidget()
        central.setLayout(columns)
        self.setCentralWidget(central)

        self.events.connect(self.on_event)
        self._apply_state(getattr(session, 'state', 'idle'))
        self._timers = []
        for period, slot in ((FRAME_PERIOD_MS, self.refresh_frames), (MAP_PERIOD_MS, self.refresh_map)):
            timer = QTimer(self)
            timer.timeout.connect(slot)
            timer.start(period)
            self._timers.append(timer)

    @staticmethod
    def _camera():
        label = QLabel(NO_CAMERA)
        label.setAlignment(Qt.AlignCenter)
        label.setMinimumSize(360, 270)
        label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        label.setStyleSheet('background: #202020; color: #c0c0c0;')
        return label

    def _send(self):
        if self.session.submit(self.input.text()):
            self.input.clear()

    def _apply_state(self, state):
        idle = state == 'idle'
        for widget in (self.input, self.send_button):
            widget.setEnabled(idle)
        self.stop_button.setEnabled(state == 'busy')
        if idle:
            self.input.setFocus()

    def _line(self, colour, text, indent=False):
        style = 'color: %s;%s' % (colour, ' margin-left: 18px;' if indent else '')
        self.timeline.append('<div style="%s">%s</div>' % (style, html.escape(text)))
        bar = self.timeline.verticalScrollBar()
        bar.setValue(bar.maximum())

    def on_event(self, event):
        """A team.Event, in the main thread."""
        if self._closed:
            return
        if event.kind == 'user':
            self._line(COLOURS['you'], '你：%s' % event.text)
        elif event.kind == 'say':
            self._line(COLOURS.get(event.speaker, GREY),
                       '%s → %s：%s' % (NAMES.get(event.speaker, event.speaker), NAMES.get(event.listener, event.listener),
                                       event.text))
        elif event.kind == 'log':
            prefix = '[%s] ' % NAMES[event.speaker] if event.speaker in ('dog1', 'dog2') else ''
            self._line(GREY, prefix + event.text, indent=True)
        elif event.kind == 'state':
            if event.speaker is None:
                self._apply_state(event.text)
                if event.text in ('idle', 'failed', 'starting'):
                    for key, label in (('dog1', self.status1), ('dog2', self.status2)):
                        label.setText('● %s %s' % (NAMES[key], STATE_TEXT[event.text]))
            else:
                label = self.status1 if event.speaker == 'dog1' else self.status2
                label.setText('● %s %s' % (NAMES[event.speaker], event.text))
        elif event.kind == 'target':
            where = json.loads(event.text or 'null')
            self.map_widget.set_target(tuple(where) if where else None)
        elif event.kind == 'zones':
            split = json.loads(event.text or '{}')
            self.map_widget.set_zones({p: key for key, points in split.items() for p in points})

    def refresh_frames(self):
        if self._closed:
            return
        for i, (camera, latest) in enumerate(((self.camera1, self.latest_frames[0]),
                                              (self.camera2, self.latest_frames[1]))):
            frame = latest() if latest else None
            if frame is not None:
                width, height, rgb, stamp = frame
                if self.clock() - stamp <= STALE_AFTER and len(rgb) == width * height * 3:
                    if stamp != self._shown[i]:
                        image = QImage(rgb, width, height, width * 3, QImage.Format_RGB888).copy()
                        camera.setPixmap(QPixmap.fromImage(image).scaled(camera.size(), Qt.KeepAspectRatio,
                                                                          Qt.SmoothTransformation))
                        self._shown[i] = stamp
                    continue
            self._shown[i] = None
            if camera.text() != NO_CAMERA:
                camera.setText(NO_CAMERA)

    def refresh_map(self):
        if self._closed:
            return
        latest = self.latest_map() if self.latest_map else None
        if latest is not None and latest[3] != self._map_version:
            self.map_widget.set_map(*latest[:3])
            self._map_version = latest[3]
        self.map_widget.set_pose(self.session.pose('dog1'))
        self.map_widget.set_pose2(self.session.pose('dog2'))
        busy = getattr(self.session, 'state', 'idle') == 'busy'
        for i, setter in enumerate((self.map_widget.set_path, self.map_widget.set_path2)):
            path = self.latest_paths[i]() if self.latest_paths[i] else None
            setter(path[0] if busy and path is not None else [])
        if self.objects:
            self.map_widget.set_objects(self.objects())

    def closeEvent(self, event):
        if not self._closed:
            self._closed = True
            for timer in self._timers:
                timer.stop()
            self.clean_shutdown = self.session.shutdown()
        event.accept()
