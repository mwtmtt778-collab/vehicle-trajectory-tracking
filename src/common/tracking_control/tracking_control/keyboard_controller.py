"""键盘控制算法。按键决定目标速度和前轮转角，ROS 收发由 ControlNode 负责。"""
from contextlib import contextmanager
import math
import os
from select import select
import sys
import termios
import time
import tty

from .controller_base import ControllerResult, State


SPEED = 0.2
ANGLE = math.radians(10)
KEY_TIMEOUT = 0.35  # 仅终端。普通 TTY 没有松键事件。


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


class KeyboardController:
    def __init__(self, fd, window=False):
        self.fd = fd
        self.keys = Keys(window)
        self.last_display = -math.inf
        self.last_target = None

    @property
    def quit(self):
        return self.keys.quit

    def poll(self):
        data = b''
        if select([self.fd], [], [], 0)[0]:
            data = os.read(self.fd, 1024) or b'q'
        return self.keys.update(data, time.monotonic())

    def clear(self):
        self.keys.held.clear()
        self.keys.escape = b''

    def command(self, state: State) -> ControllerResult:
        velocity, angle = self.poll()
        return ControllerResult(velocity, angle, done=self.quit)

    def display(self, state, v, angle, fault):
        now = time.monotonic()
        if now - self.last_display >= 0.2 or (v, angle, fault) != self.last_target:
            label = '状态无效，指令归零  ' if fault else ''
            print(f'{label}步 {state.step:5d}  XYZ(m) {state.x:+.3f} {state.y:+.3f} {state.z:+.3f}  '
                  f'航向 {math.degrees(state.yaw):+.2f}°  '
                  f'速度 {v:+.2f}/{state.longitudinal_velocity:+.3f} m/s  '
                  f'转角 {math.degrees(angle):+.0f}/{math.degrees(state.steering_angle):+.2f}°',
                  flush=True)
            self.last_display = now
            self.last_target = v, angle, fault
