"""键盘控制公共节点。只读写项目内部的 VehicleState 和 ControlCommand。"""
from contextlib import contextmanager
import math
import os
from select import select
import sys
import termios
import time
import tty

import rclpy
from rclpy.node import Node

from tracking_interfaces.msg import ControlCommand, VehicleState


SPEED = 0.2
ANGLE = math.radians(10)
KEY_TIMEOUT = 0.35  # 仅终端。普通 TTY 没有松键事件。
STATE_TIMEOUT = 0.5  # 独立联调时的本机接收超时，非厂家协议参数。


class Keys:
    """窗口用小写表示按下、大写表示松开。终端依靠按键重复刷新有效期。"""

    def __init__(self, window):
        self.window = window
        self.held = {}
        self.escape = b''
        self.quit = False

    def update(self, data, now):
        for byte in data:
            key = chr(byte)
            if not self.window:
                # 方向键的 ESC [ A 等序列可能跨两次 read。
                if byte == 27:
                    self.escape = b'\x1b'
                    continue
                if self.escape == b'\x1b' and key in '[O':
                    self.escape += bytes([byte])
                    continue
                if self.escape:
                    key = {'A': 'w', 'B': 's', 'C': 'd', 'D': 'a'}.get(key, key)
                    self.escape = b''
                key = key.lower()
            if key == 'q':
                self.quit = True
            elif key == ' ':
                self.held.clear()
            elif key in 'WASD':
                self.held.pop(key.lower(), None)
            elif key in 'wasd':
                if not self.window:
                    self.held.pop(dict(w='s', s='w', a='d', d='a')[key], None)
                self.held[key] = now

        if self.quit:
            return 0.0, 0.0
        if not self.window:
            self.held = {k: t for k, t in self.held.items() if now - t < KEY_TIMEOUT}
        v = ('w' in self.held) - ('s' in self.held)
        turn = ('a' in self.held) - ('d' in self.held)
        return v * SPEED, turn * ANGLE


@contextmanager
def terminal_input():
    fd = sys.stdin.fileno()
    if not os.isatty(fd):
        raise RuntimeError('请在交互终端运行键盘控制节点')
    saved = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        yield fd
    finally:
        termios.tcsetattr(fd, termios.TCSAFLUSH, saved)


class KeyboardController(Node):
    def __init__(self, fd, window=False):
        super().__init__('keyboard_controller')
        self.fd = fd
        self.keys = Keys(window)
        self.publisher = self.create_publisher(ControlCommand, 'vehicle/command', 1)
        self.create_subscription(VehicleState, 'vehicle/state', self.receive, 1)
        self.last_display = -math.inf
        self.last_target = None
        self.last_state = None
        self.last_received = -math.inf

    def read_keys(self, now):
        data = b''
        if select([self.fd], [], [], 0)[0]:
            data = os.read(self.fd, 1024) or b'q'
        return self.keys.update(data, now)

    def publish(self, state, v, angle, status):
        cmd = ControlCommand(header=state.header, step=state.step, state_step=state.step,
                             status=status, target_velocity=v, target_steering_angle=angle,
                             command_step=state.step if status == ControlCommand.TRACKING else -1)
        self.publisher.publish(cmd)

    def receive(self, state):
        now = time.monotonic()
        self.last_received = now
        self.last_state = state
        v, angle = self.read_keys(now)
        status = ControlCommand.TRACKING
        if self.keys.quit:
            status = ControlCommand.FINISHED
        elif not (state.localization_valid and state.chassis_valid
                  and all(map(math.isfinite, (state.x, state.y, state.yaw,
                                              state.longitudinal_velocity)))):
            self.keys.held.clear()
            v = angle = 0.0
            status = ControlCommand.FAULT
        self.publish(state, v, angle, status)

        if now - self.last_display >= 0.2 or (v, angle, status) != self.last_target:
            label = '状态无效，指令归零  ' if status == ControlCommand.FAULT else ''
            print(f'{label}步 {state.step:5d}  XYZ(m) {state.x:+.3f} {state.y:+.3f} {state.z:+.3f}  '
                  f'航向 {math.degrees(state.yaw):+.2f}°  '
                  f'速度 {v:+.2f}/{state.longitudinal_velocity:+.3f} m/s  '
                  f'转角 {math.degrees(angle):+.0f}/{math.degrees(state.steering_angle):+.2f}°',
                  flush=True)
            self.last_display = now
            self.last_target = v, angle, status

    def poll_terminal(self):
        """独立运行时，断流或还没收到第一帧也能响应 Q，丢弃离线输入。"""
        now = time.monotonic()
        self.read_keys(now)
        if self.keys.quit or now - self.last_received > STATE_TIMEOUT:
            self.keys.held.clear()
            if self.last_state is not None:
                status = ControlCommand.FINISHED if self.keys.quit else ControlCommand.FAULT
                self.publish(self.last_state, 0.0, 0.0, status)
                self.last_state = None
                if not self.keys.quit:
                    print('状态接收超时，已请求归零，等待新状态', flush=True)


def main():
    rclpy.init()
    node = None
    try:
        with terminal_input() as fd:
            node = KeyboardController(fd)
            print('等待 vehicle/state，速度和转角按目标/反馈显示。'
                  'W/S 前后  A/D 左右  空格归零  Q 退出', flush=True)
            while rclpy.ok() and not node.keys.quit:
                rclpy.spin_once(node, timeout_sec=0.02)
                if not node.keys.quit:
                    node.poll_terminal()
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
