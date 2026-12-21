#!/usr/bin/python3
"""Observe commands and feedback. No motor port, publisher or service calls."""
import csv
import math
import sys
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import rclpy
from rclpy.qos import qos_profile_sensor_data
from dynamixel_hardware_msgs.msg import DynamixelControlMsgs, MotorTelemetry
from PyQt5.QtCore import Qt, QTimer, QPointF
from PyQt5.QtGui import QColor, QPainter, QPen
from PyQt5.QtWidgets import (QApplication, QWidget, QVBoxLayout, QHBoxLayout,
    QComboBox, QLabel, QPushButton, QDoubleSpinBox, QTableWidget, QTableWidgetItem, QHeaderView)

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
        self.resize(1490, 710)
        self.setStyleSheet('QWidget{background:#0b1c2b;color:#e1edf6;font-size:14px}'
            'QPushButton,QDoubleSpinBox,QHeaderView::section{background:#23445c;padding:6px;border:0}'
            'QPushButton:hover{background:#326686} QTableWidget{gridline-color:#23445c}')
        layout = QVBoxLayout(self)
        heading = QLabel(('DEMO   •   가상 데이터' if demo else 'LIVE   •   /dynamixel_control')
                         + '     |     명령과 모터 실측   ·   ID 10–22')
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
        self.metric = QComboBox()
        self.metric.addItems(['명령 °','내부 목표 °','실제 °','전류 mA','전압 V','추종 오차 °'])
        self.metric.currentIndexChanged.connect(self.clear_graph)
        bar.addWidget(self.metric)
        bar.addStretch()
        self.record = QPushButton('CSV 기록 시작')
        self.record.clicked.connect(self.toggle)
        reset = QPushButton('극값 초기화')
        reset.clicked.connect(self.reset)
        bar.addWidget(reset)
        bar.addWidget(self.record)
        self.status = QLabel()
        layout.addWidget(self.status)
        self.table = QTableWidget(13, 15)
        self.table.setHorizontalHeaderLabels(['ID','명령 °','|Δ| °','최대 Δ °','Δt ms',
            '내부 목표 °','실제 °','오차 °','전류 mA','최대 |mA|','전압 V','최저 V','온도 °C','오류','최근 5초'])
        self.table.verticalHeader().hide()
        self.table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.table.setSelectionMode(QTableWidget.NoSelection)
        self.table.verticalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.horizontalHeader().setStretchLastSection(True)
        self.table.horizontalHeader().setDefaultSectionSize(89)
        self.table.setColumnWidth(0, 45)
        self.table.setColumnWidth(14, 205)
        self.traces = []
        for i, mid in enumerate(IDS):
            for j in range(14):
                item = QTableWidgetItem(str(mid) if not j else '—')
                item.setTextAlignment(Qt.AlignCenter)
                self.table.setItem(i,j,item)
            trace = Trace()
            self.traces.append(trace)
            self.table.setCellWidget(i,14,trace)
        layout.addWidget(self.table)
        self.event = QLabel()
        self.path = QLabel('오차 = 내부 목표 − 실제. 그래프는 행별 자동 축척. 주황색은 명령 급변 또는 오류입니다.')
        self.path.setWordWrap(True)
        layout.addWidget(self.event)
        layout.addWidget(self.path)
        self.file = self.last = None
        self.feedback = {}
        self.rx = None
        self.health = QLabel()
        layout.addWidget(self.health)
        self.invalid = 0
        self.start = time.monotonic()
        self.reset()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(50)

    def reset(self):
        self.high = {}
        self.low = {}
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
            self.file = (folder/name).open('x', newline='', buffering=65536)
            self.writer = csv.writer(self.file)
            self.writer.writerow(['unix_s','monotonic_ns','source','read_ros_ns','id',
                'command_deg','delta_deg','dt_ms','alert','goal_deg','actual_deg','error_deg',
                'current_ma','voltage_v','temperature_c','error_status','velocity_rad_s'])
            self.path.setText(str(folder/name))
            self.record.setText('기록 종료')
        except OSError as err:
            self.path.setText(str(err))
            if self.file:
                self.toggle()

    def clear_graph(self):
        for tr in self.traces:
            tr.points.clear()

    def log_rows(self, rows):
        if self.file:
            try:
                self.writer.writerows(rows)
                self.file.flush()
            except OSError as err:
                self.toggle()
                self.path.setText(str(err))

    def telemetry(self, msg):
        fields = (msg.goal_rad, msg.position_rad, msg.current_ma, msg.voltage_v,
                  msg.temperature_c, msg.error_status, msg.velocity_rad_s)
        if (not msg.ids or len(set(msg.ids)) != len(msg.ids)
                or any(len(f) != len(msg.ids) for f in fields)):
            self.feedback.clear()
            self.rx = None
            self.invalid += 1
            return
        stamp = msg.header.stamp
        self.update_feedback(zip(msg.ids, *fields), stamp.sec*10**9 + stamp.nanosec)

    def update_feedback(self, samples, stamp):
        now = time.monotonic()
        prefix = [time.time(), time.monotonic_ns(), 'motor', stamp]
        self.feedback = {}
        rows = []
        for mid, g, a, current, volts, temp, err, speed in samples:
            if mid not in IDS:
                continue
            goal, actual = math.degrees(g), math.degrees(a)
            diff = goal - actual
            if math.isfinite(current):
                self.high[mid] = max(self.high.get(mid, 0), abs(current))
            self.low[mid] = min(self.low.get(mid, volts), volts)
            self.feedback[mid] = (goal, actual, diff, current, self.high.get(mid, math.nan),
                                  volts, self.low[mid], temp, err)
            k = self.metric.currentIndex()
            value = (None, goal, actual, current, volts, diff)[k]
            if k and math.isfinite(value):
                self.traces[mid-10].points.append((now, value, bool(err)))
            rows.append(prefix + [mid, '', '', '', '', goal, actual, diff, current,
                                  volts, temp, err, speed])
        self.rx = now if self.feedback else None
        self.log_rows(rows)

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
            if self.metric.currentIndex() == 0:
                self.traces[i].points.append((now,values[i],d>=limit))
        if alerts:
            self.event.setText(f'최근 급변   {datetime.now():%H:%M:%S.%f}   ID {", ".join(alerts)}   |   최대 {max(self.delta):.2f}°   /   {self.dt:.1f} ms')
        prefix = [time.time(), time.monotonic_ns(), 'command', '']
        self.log_rows([prefix + [mid, values[i], self.delta[i], self.dt,
                       int(self.delta[i] >= limit)] + ['']*8 for i, mid in enumerate(IDS)])

    def refresh(self):
        now = time.monotonic()
        live = self.last is not None and now-self.last < .5
        fresh = self.rx is not None and now-self.rx < .5
        cmd = f'명령 Δt {self.dt:.1f} ms' if live else '명령 대기 또는 중단'
        self.status.setText(f'{cmd}   |   형식 오류 {self.invalid}회')
        info = (f'실측 {len(self.feedback)}/13  •  {now-self.rx:.3f}초 전'
                if fresh else '실측 대기 또는 중단  •  /motor_telemetry 및 status_every 확인')
        self.health.setText(info)
        for i, mid in enumerate(IDS):
            vals = self.feedback.get(mid) if fresh else None
            for j in range(5,14):
                item = self.table.item(i,j)
                v = vals[j-5] if vals else math.nan
                item.setText('—' if not math.isfinite(v) else
                             (f'0x{v:02X}' if j == 13 else f'{v:.2f}'))
                item.setForeground(QColor('#ff865f' if vals and vals[-1] else '#e1edf6'))
            if not live:
                for j in (1,2):
                    self.table.item(i,j).setText('—')
        for i,tr in enumerate(self.traces):
            while tr.points and tr.points[0][0] < now-5:
                tr.points.popleft()
            tr.now = now
            tr.update()
            if not live:
                continue
            for j,v in enumerate((self.values[i], self.delta[i], *self.peaks[i]),1):
                item = self.table.item(i,j)
                item.setText(f'{v:.2f}')
                item.setForeground(QColor('#ff865f' if j in (2,3) and v>=self.threshold.value() else '#e1edf6'))

    def simulate(self):
        t = time.monotonic()-self.start
        self.sample([10*math.sin(t*2+i*.3)+(18 if i==14 and 2<t%5<3 else 0) for i in IDS])


        self.update_feedback(((mid, math.radians(v), math.radians(v-1),
            500*math.sin(t*2+mid), 12+.2*math.sin(t), 32, 0, 0)
            for mid,v in zip(IDS,self.values)), '')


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
        node.create_subscription(MotorTelemetry, '/motor_telemetry',
                                 window.telemetry, qos_profile_sensor_data)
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
