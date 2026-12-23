"""只读边界采集。单独创建 ROS 上下文，退出时只销毁本窗口的订阅。"""

from pathlib import Path
from time import monotonic

import rclpy
from nav_msgs.msg import Odometry
from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import (
    QComboBox,
    QDialog,
    QFileDialog,
    QFormLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPushButton,
    QVBoxLayout,
)
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from tracking_interfaces.msg import VehicleState

from .site_monitor import Recording


class Recorder(QDialog):
    def __init__(
        self, parent=None, output=Path('maps/site_01/raw/boundary.csv'), kind='state', topic=None
    ):
        super().__init__(parent)
        self.setWindowTitle('FR-07  |  采集边界')
        self.setMinimumWidth(640)
        self.setStyleSheet("""
            QWidget {background:white; color:#18334b; font:14px "Noto Sans CJK SC"}
            QLineEdit, QComboBox {padding:6px; border:1px solid #cbd8e1; border-radius:5px}
            QPushButton {padding:8px 12px; border:1px solid #ccd9df; border-radius:6px; font-weight:bold}
            QPushButton:hover {background:#e5f4f2}
            QPushButton#primary:enabled {background:#007f73; color:white; border-color:#007f73}
            QPushButton:disabled {color:#93a1ab; background:#f1f4f6}
        """)
        self.recording = None
        self.context = self.node = self.executor = None
        self.refresh_at = 0.0
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.poll)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(22, 22, 22, 22)
        layout.setSpacing(16)
        layout.addWidget(QLabel('<b>遥控绕场一圈</b>　只读定位，不发送控制指令'))
        form = QFormLayout()
        self.kind = QComboBox()
        self.kind.addItems(['tracking_interfaces/msg/VehicleState', 'nav_msgs/msg/Odometry'])
        self.kind.setCurrentIndex(int(kind == 'odom'))
        self.topic = QLineEdit(topic or ('/odom' if kind == 'odom' else '/vehicle/state'))
        self.kind.currentIndexChanged.connect(self.set_default_topic)
        form.addRow('消息类型', self.kind)
        form.addRow('定位话题', self.topic)
        self.file = QLineEdit(str(output))
        self.browse = QPushButton('选择文件')
        self.browse.clicked.connect(self.choose)
        row = QHBoxLayout()
        row.addWidget(self.file)
        row.addWidget(self.browse)
        form.addRow('保存位置', row)
        layout.addLayout(form)
        layout.addWidget(QLabel('请确认位置为固定坐标系中的后轴中心，单位为米。回到起点附近后保存。'))
        self.status = QLabel('等待开始')
        self.status.setWordWrap(True)
        self.status.setMinimumHeight(78)
        self.status.setStyleSheet('background:#edf6f5; color:#00685f; padding:10px')
        layout.addWidget(self.status)
        self.start = QPushButton('开始采集')
        self.start.setObjectName('primary')
        self.start.clicked.connect(self.toggle)
        self.save = QPushButton('保存并结束')
        self.save.setEnabled(False)
        self.save.setObjectName('primary')
        self.save.clicked.connect(self.complete)
        cancel = QPushButton('退出')
        cancel.clicked.connect(self.reject)
        actions = QHBoxLayout()
        for button in (self.start, self.save, cancel):
            actions.addWidget(button)
        layout.addLayout(actions)

    def set_default_topic(self, index):
        if self.topic.text() in ('/odom', '/vehicle/state'):
            self.topic.setText('/odom' if index else '/vehicle/state')

    def choose(self):
        name, _ = QFileDialog.getSaveFileName(
            self,
            '另选新文件',
            self.file.text(),
            'CSV (*.csv)',
            options=QFileDialog.DontConfirmOverwrite,
        )
        if name:
            self.file.setText(name)

    def toggle(self):
        if not self.recording:
            self.output = Path(self.file.text().strip()).expanduser()
            if self.output.suffix.lower() != '.csv':
                self.status.setText('请指定以 .csv 结尾的新文件')
                return
            try:
                self.recording = Recording(self.output)
                self.context = Context()
                rclpy.init(args=[], context=self.context)
                self.node = rclpy.create_node('gps_recorder', context=self.context)
                self.executor = SingleThreadedExecutor(context=self.context)
                self.executor.add_node(self.node)
                msg = Odometry if self.kind.currentIndex() else VehicleState
                self.node.create_subscription(
                    msg,
                    self.topic.text().strip(),
                    self.recording.update,
                    QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT),
                )
            except (OSError, RuntimeError, ValueError) as exc:
                self.cleanup()
                self.status.setText(str(exc))
                return
            for widget in (self.kind, self.topic, self.file, self.browse):
                widget.setEnabled(False)
            self.timer.start(10)
        self.recording.active = not self.recording.active
        self.start.setText('暂停' if self.recording.active else '继续采集')
        self.status.setText(self.recording.summary())

    def poll(self):
        # 排空短时积压，限制每次占用 GUI 线程的时间。
        deadline = monotonic() + 0.004
        # Humble 的非阻塞 spin_once 在耗尽上一轮回调时可能空返一次。
        idle = 0
        try:
            while monotonic() < deadline and idle < 2:
                last = self.recording.received
                self.executor.spin_once(timeout_sec=0)
                idle = idle + 1 if last == self.recording.received else 0
        except (OSError, RuntimeError) as exc:
            self.timer.stop()
            self.start.setEnabled(False)
            self.save.setEnabled(False)
            self.status.setText(f'采集失败，退出后请检查临时文件。{exc}')
            return
        if monotonic() >= self.refresh_at:
            self.status.setText(self.recording.summary())
            self.refresh_at = monotonic() + 0.1
            self.save.setEnabled(self.recording.count >= 4)

    def cleanup(self):
        self.timer.stop()
        if self.executor:
            self.executor.shutdown()
            self.executor = None
        if self.node:
            self.node.destroy_node()
            self.node = None
        if self.context and self.context.ok():
            self.context.shutdown()
        if self.recording:
            self.recording.finish(False)
            self.recording = None

    def complete(self):
        self.timer.stop()
        try:
            message = self.recording.finish(True)
        except OSError as exc:
            self.start.setEnabled(False)
            self.save.setEnabled(False)
            self.status.setText(f'保存失败，请检查临时文件。{exc}')
            return
        self.recording = None
        self.cleanup()
        QMessageBox.information(self, '边界已保存', message)
        self.accept()

    def reject(self):
        self.timer.stop()
        if self.recording and self.recording.count:
            QMessageBox.information(self, '采集中止', f'已采样数据保留在 {self.recording.partial}')
        self.cleanup()
        super().reject()
