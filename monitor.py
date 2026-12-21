#!/usr/bin/python3
"""Observe IK commands only. No motor port, publisher or service calls."""
import csv
import math
import sys
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import rclpy
from rclpy.qos import qos_profile_sensor_data
from dynamixel_hardware_msgs.msg import DynamixelControlMsgs
from PyQt5.QtCore import Qt, QTimer, QPointF
from PyQt5.QtGui import QColor, QPainter, QPen
from PyQt5.QtWidgets import (QApplication, QWidget, QVBoxLayout, QHBoxLayout,
    QLabel, QPushButton, QDoubleSpinBox, QTableWidget, QTableWidgetItem, QHeaderView)

IDS = range(10, 23)


class Trace(QWidget):
    def __init__(self):
        super().__init__()
        self.points = deque(maxlen=4000)
        self.now = 0

    def paintEvent(self, event):
        p = QPainter(self)
        p.fillRect(self.rect(), QColor('#11293d'))
        if not self.points:
            return
        lo = min(v for _, v, _ in self.points)
        hi = max(v for _, v, _ in self.points)
        scale = max(5, hi - lo)
        prev = None
        for t, v, alert in self.points:
            point = QPointF(self.width() * (1 + (t-self.now)/5),
                            self.height() * (.5 - .82*(v-(hi+lo)/2)/scale))
            if prev is not None:
                p.setPen(QPen(QColor('#ff865f' if alert else '#51dfce'), 2))
                p.drawLine(prev, point)
            prev = point


class Monitor(QWidget):
    def __init__(self, demo=False):
        super().__init__()
        self.demo = demo
        self.setWindowTitle('ROBIT  /  Motor Monitor')
        self.resize(980, 680)
        self.setStyleSheet('QWidget{background:#0b1c2b;color:#e1edf6;font-size:14px}'
            'QPushButton,QDoubleSpinBox,QHeaderView::section{background:#23445c;padding:6px;border:0}'
            'QPushButton:hover{background:#326686} QTableWidget{gridline-color:#23445c}')
        layout = QVBoxLayout(self)
        heading = QLabel(('DEMO   •   가상 데이터' if demo else 'LIVE   •   /dynamixel_control')
                         + '     |     목표 각도 명령   ·   ID 10–22')
        heading.setStyleSheet('font-size:19px;font-weight:bold;color:#51dfce;padding:8px')
        layout.addWidget(heading)
        bar = QHBoxLayout()
        layout.addLayout(bar)
        bar.addWidget(QLabel('샘플 간 변화 표시 기준'))
        self.threshold = QDoubleSpinBox()
        self.threshold.setRange(.1, 360)
        self.threshold.setValue(5)
        self.threshold.setSuffix(' °')
        bar.addWidget(self.threshold)
        bar.addStretch()
        self.record = QPushButton('CSV 기록 시작')
        self.record.clicked.connect(self.toggle)
        reset = QPushButton('최대값 초기화')
        reset.clicked.connect(self.reset)
        bar.addWidget(reset)
        bar.addWidget(self.record)
        self.status = QLabel()
        layout.addWidget(self.status)
        self.table = QTableWidget(13, 6)
        self.table.setHorizontalHeaderLabels(['ID','목표 °','|Δ| °','최대 |Δ| °','최대 시 Δt ms','최근 5초 · 행별 자동 축척'])
        self.table.verticalHeader().hide()
        self.table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.table.setSelectionMode(QTableWidget.NoSelection)
        self.table.verticalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.horizontalHeader().setStretchLastSection(True)
        self.traces = []
        for i, mid in enumerate(IDS):
            for j in range(5):
                item = QTableWidgetItem(str(mid) if not j else '—')
                item.setTextAlignment(Qt.AlignCenter)
                self.table.setItem(i,j,item)
            trace = Trace()
            self.traces.append(trace)
            self.table.setCellWidget(i,5,trace)
        layout.addWidget(self.table)
        self.event = QLabel()
        self.path = QLabel('실제 관절각은 측정하지 않습니다. 주황색은 기준 이상인 변화입니다.')
        self.path.setWordWrap(True)
        layout.addWidget(self.event)
        layout.addWidget(self.path)
        self.file = self.last = None
        self.invalid = 0
        self.start = time.monotonic()
        self.reset()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(50)

    def reset(self):
        self.peaks = [(0,0)]*13
        self.event.setText('최근 급변 기록 없음')

    def toggle(self):
        try:
            if self.file:
                f, self.file = self.file, None
                self.record.setText('CSV 기록 시작')
                f.close()
                return
            folder = Path.home()/'motor_monitor_logs'
            folder.mkdir(exist_ok=True)
            name = ('demo_' if self.demo else 'live_') + datetime.now().strftime('%Y%m%d_%H%M%S_%f.csv')
            self.file = (folder/name).open('x', newline='', buffering=1)
            self.writer = csv.writer(self.file)
            self.writer.writerow(['unix_s','dt_ms','threshold_deg','alert_ids']+
                                 [f'id{i}_deg' for i in IDS]+[f'id{i}_delta_deg' for i in IDS])
            self.path.setText(str(folder/name))
            self.record.setText('기록 종료')
        except OSError as err:
            self.path.setText(str(err))
            if self.file:
                self.toggle()

    def receive(self, msg):
        self.sample([math.degrees(m.goal_position) for m in msg.motor_control])

    def sample(self, values):
        now = time.monotonic()
        if len(values)!=13 or not all(map(math.isfinite, values)):
            self.invalid += 1
            self.last = None
            self.status.setText('명령 형식 오류 • 유효한 목표 각도 13개 필요')
            return
        self.dt = (now-self.last)*1000 if self.last is not None else 0
        self.delta = [abs(a-b) for a,b in zip(values,self.values)] if self.last is not None else [0]*13
        self.values, self.last = values, now
        alerts = []
        limit = self.threshold.value()
        for i,d in enumerate(self.delta):
            if d > self.peaks[i][0]:
                self.peaks[i] = (d,self.dt)
            if d >= limit:
                alerts.append(str(i+10))
            self.traces[i].points.append((now,values[i],d>=limit))
        if alerts:
            self.event.setText(f'최근 급변   {datetime.now():%H:%M:%S.%f}   ID {", ".join(alerts)}   |   최대 {max(self.delta):.2f}°   /   {self.dt:.1f} ms')
        if self.file:
            try:
                self.writer.writerow([time.time(),self.dt,limit,' '.join(alerts)]+values+self.delta)
            except OSError as err:
                self.toggle()
                self.path.setText(str(err))

    def refresh(self):
        now = time.monotonic()
        if self.last is None:
            if not self.invalid:
                self.status.setText('명령 수신 대기 중')
            return
        age = now-self.last
        state = '수신 중' if age < .5 else '수신 중단'
        self.status.setText(f'{state}   •   최근 수신 {age:.2f}초 전   |   Δt {self.dt:.1f} ms   |   형식 오류 {self.invalid}회')
        for i,tr in enumerate(self.traces):
            while tr.points and tr.points[0][0] < now-5:
                tr.points.popleft()
            tr.now = now
            tr.update()
            for j,v in enumerate((self.values[i], self.delta[i], *self.peaks[i]),1):
                item = self.table.item(i,j)
                item.setText(f'{v:.2f}')
                item.setForeground(QColor('#ff865f' if j in (2,3) and v>=self.threshold.value() else '#e1edf6'))

    def simulate(self):
        t = time.monotonic()-self.start
        self.sample([10*math.sin(t*2+i*.3)+(18 if i==14 and 2<t%5<3 else 0) for i in IDS])


def main():
    app = QApplication([sys.argv[0]])
    demo = '--demo' in sys.argv
    window = Monitor(demo)
    timer = QTimer()
    if demo:
        timer.timeout.connect(window.simulate)
        timer.start(10)
    else:
        rclpy.init()
        node = rclpy.create_node('motor_monitor')
        node.create_subscription(DynamixelControlMsgs, '/dynamixel_control',
                                 window.receive, qos_profile_sensor_data)
        def poll():
            if rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0)
            else:
                app.quit()
        timer.timeout.connect(poll)
        timer.start(1)
    window.show()
    app.exec_()
    if window.file:
        window.toggle()
    if not demo:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
