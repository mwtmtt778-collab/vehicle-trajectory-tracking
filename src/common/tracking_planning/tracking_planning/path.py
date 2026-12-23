"""米制闭合轨迹。默认八字起点为原点，起始切线指向 +X。"""
import math

import numpy as np


def figure_eight(scale=18.0):
    t = np.linspace(-np.pi / 2, 3 * np.pi / 2, 8001)
    x = scale * np.cos(t) / (1 + np.sin(t)**2)
    y = x * np.sin(t)
    return np.column_stack((x - y, x + y)) / np.sqrt(2)


class ReferencePath:
    def __init__(self, xy, *, stop_at_end=False, origin=None):
        self.stop_at_end = stop_at_end
        self.origin = origin
        self.frame_id = origin['frame_id'] if origin else None
        self.start_yaw = None
        self.xy = xy
        d = np.diff(xy, axis=0)
        lengths = np.linalg.norm(d, axis=1)
        if not np.all(lengths > 0):
            raise ValueError('轨迹中存在重复点或无效坐标')
        self.s = np.r_[0., np.cumsum(lengths)]
        self.heading = np.unwrap(np.arctan2(d[:, 1], d[:, 0]))
        self.i = 0

    def match(self, x, y, yaw):
        # 仅在上一匹配点附近搜索，避免八字交叉处跳到另一段。
        lo = max(0, self.i - 10)
        diff = self.xy[lo:self.i + 81] - [x, y]
        self.i = lo + int(np.argmin(np.sum(diff**2, axis=1)))
        h = self.heading[self.i % len(self.heading)]
        dx, dy = -diff[self.i - lo]
        lateral = dy * math.cos(h) - dx * math.sin(h)
        heading = math.remainder(yaw - h, 2 * math.pi)
        return lateral, heading, self.i == len(self.xy) - 1

    def target(self, distance):
        s = (self.s[self.i] + distance) % self.s[-1]
        return np.array([np.interp(s, self.s, axis) for axis in self.xy.T])
