"""只读记录米制定位，或显示人工对准起点所需的距离与转角。"""

import argparse
import csv
import math
import os
import time
from pathlib import Path
from select import select

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from tracking_control.keyboard_controller import terminal_input
from tracking_interfaces.msg import VehicleState
from tracking_planning.site import load_site_path, start_error

HEADER = ['t', 'frame_id', 'x', 'y', 'z', 'yaw', 'v', 'delta_actual', 'localization_valid']


def measurement(msg):
    frame = msg.header.frame_id.strip()
    if not frame:
        raise ValueError('消息缺少坐标系 frame_id')
    if isinstance(msg, Odometry):
        pose = msg.pose.pose
        xyz = pose.position
        q = pose.orientation
        norm = math.hypot(q.x, q.y, q.z, q.w)
        if not math.isfinite(norm) or abs(norm - 1) > 0.01:
            raise ValueError('定位四元数无效')
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), norm**2 - 2 * (q.y**2 + q.z**2))
        v, steering = msg.twist.twist.linear.x, math.nan
    else:
        if not msg.localization_valid:
            raise ValueError('定位无效')
        xyz = msg
        yaw = msg.yaw
        v, steering = (
            (msg.longitudinal_velocity, msg.steering_angle)
            if msg.chassis_valid
            else (math.nan, math.nan)
        )
    if not all(map(math.isfinite, (xyz.x, xyz.y, xyz.z, yaw))):
        raise ValueError('定位或航向含无效数值')
    ts = msg.header.stamp
    return (f'{ts.sec}.{ts.nanosec:09d}', frame, xyz.x, xyz.y, xyz.z, yaw, v, steering, 1)


def alignment(path, row):
    _, frame, x, y, _, yaw, *_ = row
    if frame != path.origin['source_frame']:
        raise ValueError(f'当前定位坐标系 {frame} 与采集坐标系不符')
    ox, oy, _ = path.origin['origin_xyz_m']
    return start_error(path.xy, x - ox, y - oy, yaw)


class Monitor:
    def __init__(self, path=None):
        self.path = path
        self.frame = self.first = self.last = None
        self.count = 0
        self.writer = None
        self.active = False
        self.received = -math.inf
        self.status = ''

    def update(self, msg):
        self.received = time.monotonic()
        try:
            row = measurement(msg)
            _, frame, x, y, z, yaw, *_ = row
            if self.path is not None:
                distance, error = alignment(self.path, row)
                self.status = f'距起点 {distance:.3f} m　航向误差 {math.degrees(error):+.2f}°'
            else:
                if self.frame is not None and frame != self.frame:
                    raise ValueError('检测到坐标系变化')
                if self.active:
                    self.writer.writerow(row)
                    self.frame = frame
                    self.count += 1
                    if self.first is None:
                        self.first = (x, y)
                    self.last = (x, y)
                self.status = f'{frame}  XYZ(m) {x:.3f} {y:.3f} {z:.3f}　航向 {math.degrees(yaw):+.2f}°'
        except ValueError as exc:
            self.status = f'跳过本帧 · {exc}'

    def summary(self):
        text = self.status if time.monotonic() - self.received < 1 else '等待定位消息，暂无新数据'
        if self.path is None:
            gap = f'首尾距离 {math.dist(self.first, self.last):.2f} m' if self.count else ''
            text = f'{"采集中" if self.active else "暂停"}　{self.count} 点　{gap}　{text}'
        return text

    def display(self):
        print('\r\033[K' + self.summary(), end='', flush=True)


def options(description):
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument(
        '--type',
        choices=['state', 'odom'],
        default='state',
        help='state 对应 VehicleState，odom 对应 nav_msgs/Odometry',
    )
    parser.add_argument('--topic', help='定位话题，默认 /vehicle/state 或 /odom')
    return parser


def watch(args, monitor):
    kind, default = (VehicleState, '/vehicle/state') if args.type == 'state' else (Odometry, '/odom')
    topic = args.topic or default
    print(f'只读订阅 {topic}  {kind.__name__}，不发控制指令', flush=True)
    rclpy.init(args=[])
    node = rclpy.create_node('align_start' if monitor.path else 'gps_recorder')
    try:
        node.create_subscription(kind, topic, monitor.update, qos_profile_sensor_data)
        with terminal_input() as fd:
            refresh = 0
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.05)
                if select([fd], [], [], 0)[0]:
                    key = os.read(fd, 1).lower()
                    if key in (b'q', b''):
                        return False
                    if monitor.path is None:
                        if key == b's' and monitor.count >= 4:
                            return True
                        if key == b's':
                            print('\n有效点不足，至少需要四个点')
                        if key in (b'r', b'p'):
                            monitor.active = key == b'r'
                if time.monotonic() >= refresh:
                    monitor.display()
                    refresh = time.monotonic() + 0.25
    except KeyboardInterrupt:
        pass
    finally:
        print()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return False


class Recording(Monitor):
    """两种界面共用相同的原始记录与防覆盖规则。"""

    def __init__(self, output):
        super().__init__()
        self.output = output
        self.partial = output.with_suffix('.csv.partial')
        if output.exists() or self.partial.exists():
            raise FileExistsError(f'已有记录或临时文件，请更换路径或先备份 {output} 和 {self.partial}')
        output.parent.mkdir(parents=True, exist_ok=True)
        self.stream = self.partial.open('x', newline='', buffering=1)
        self.writer = csv.writer(self.stream)
        self.writer.writerow(HEADER)

    def finish(self, save):
        self.stream.close()
        if save:
            # 只在目标不存在时创建，避免覆盖其他进程的采集结果。
            os.link(self.partial, self.output)
            self.partial.unlink()
            return f'已保存 {self.count} 点到 {self.output}，请在编辑器检查边界'
        if self.count:
            return f'采集已中止，保留 {self.partial}'
        self.partial.unlink(missing_ok=True)
        return '没有采集到数据'


def record():
    parser = options('记录一圈空旷场地边界，定位必须是固定坐标系下的后轴中心，单位为米')
    parser.add_argument('--output', type=Path, default=Path('maps/site_01/raw/boundary.csv'))
    parser.add_argument('--gui', action='store_true', help='打开图形采集窗口')
    args = parser.parse_args()
    if args.gui:
        from PyQt5.QtWidgets import QApplication

        from .recorder_window import Recorder

        app = QApplication([])
        window = Recorder(None, args.output, args.type, args.topic)
        window.show()
        return app.exec_()
    try:
        monitor = Recording(args.output)
    except OSError as exc:
        parser.error(str(exc))
    print('R 开始或继续　P 暂停　S 保存退出　Q 中止并保留已采样的临时文件')
    save = False
    try:
        save = watch(args, monitor)
    finally:
        print(monitor.finish(save))


def align():
    parser = options('人工遥控到起点，只显示偏差，绝不自动切入控制')
    parser.add_argument('--trajectory', required=True, type=Path, help='目标轨迹 YAML')
    args = parser.parse_args()
    path = load_site_path(args.trajectory)
    ox, oy, _ = path.origin['origin_xyz_m']
    x, y = path.xy[0]
    print(f'原定位系目标 XY ({x + ox:.3f}, {y + oy:.3f}) m　航向 {math.degrees(path.start_yaw):+.2f}°')
    print('误差为目标减当前航向，正值需要逆时针调整　Q 退出')
    watch(args, Monitor(path))
