"""固定场地坐标系下的闭合参考线。YAML 是几何参数，点表从同一采样器生成。"""

import math
from dataclasses import asdict, dataclass, fields
from pathlib import Path

import numpy as np
import yaml
from scipy.interpolate import CubicSpline

from .path import ReferencePath, figure_eight

SHAPES = ('circle', 'rounded_rectangle', 'figure_eight')
MIN_RADIUS = 0.66 / math.tan(math.radians(25))  # 本工程 FR-07 低速几何模型
RESOLUTION = 0.01


@dataclass(frozen=True)
class Shape:
    kind: str
    x: float = 0.0
    y: float = 0.0
    rotation_deg: float = 0.0
    start_fraction: float = 0.0
    reverse: bool = False
    radius: float = 5.0
    length: float = 16.0
    width: float = 10.0
    corner_radius: float = 3.0
    scale: float = 10.0

    def parameters(self):
        common = ('kind', 'x', 'y', 'rotation_deg', 'start_fraction', 'reverse')
        sizes = {
            'circle': ('radius',),
            'rounded_rectangle': ('length', 'width', 'corner_radius'),
            'figure_eight': ('scale',),
        }
        return {k: v for k, v in asdict(self).items() if k in common + sizes[self.kind]}

    def check(self):
        if self.kind not in SHAPES or type(self.reverse) is not bool:
            raise ValueError('轨迹类型或方向无效')
        if not all(math.isfinite(getattr(self, f.name)) for f in fields(self) if f.name != 'kind'):
            raise ValueError('轨迹参数必须是有限数值')
        if not 0 <= self.start_fraction < 1:
            raise ValueError('起点比例应在 0 到 1 之间，不含 1')
        if min(self.radius, self.corner_radius, self.scale) <= 0:
            raise ValueError('半径和尺度必须为正')
        if self.kind == 'rounded_rectangle' and 2 * self.corner_radius > min(self.length, self.width):
            raise ValueError('圆角半径不能超过短边的一半')

    @property
    def min_radius(self):
        return {
            'circle': self.radius,
            'rounded_rectangle': self.corner_radius,
            'figure_eight': self.scale / 3,
        }[self.kind]


def _rounded(s, length, width, radius):
    """从下边中点出发，切线向右，按弧长逐段计算直线和四个相切圆弧。"""
    a, b = length / 2 - radius, width / 2 - radius
    # 从下边左端起计，平移 a 到下边中点。
    s = (s + a) % (4 * (a + b) + 2 * math.pi * radius)
    xy = np.empty((len(s), 2))
    offset = 0.0
    for j, (d, center) in enumerate(
        ((2 * a, (a, -b)), (2 * b, (a, b)), (2 * a, (-a, b)), (2 * b, (-a, -b)))
    ):
        theta = j * math.pi / 2
        tangent = np.array([math.cos(theta), math.sin(theta)])
        outward = np.array([tangent[1], -tangent[0]])
        mask = (s >= offset) & (s < offset + d)
        xy[mask] = center + radius * outward + (s[mask, None] - offset - d) * tangent
        offset += d
        end = offset + math.pi * radius / 2
        mask = (s >= offset) & ((s < end) if j < 3 else True)
        phi = theta - math.pi / 2 + (s[mask] - offset) / radius
        xy[mask] = center + radius * np.column_stack((np.cos(phi), np.sin(phi)))
        offset = end
    return xy


def sample(shape, resolution=RESOLUTION):
    """点按行驶顺序排列，末点精确重复起点。正向圆/圆角矩形逆时针。"""
    shape.check()
    if shape.kind == 'circle':
        length = math.tau * shape.radius
    elif shape.kind == 'rounded_rectangle':
        length = 2 * (shape.length + shape.width) + (math.tau - 8) * shape.corner_radius
    else:
        base = figure_eight(shape.scale)
        base[-1] = base[0]
        arc = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(base, axis=0), axis=1))]
        length = arc[-1]
    n = max(100, math.ceil(length / resolution))
    if n > 200000:
        raise ValueError('轨迹过长，请检查米制坐标和尺寸')
    s = (shape.start_fraction + (-1 if shape.reverse else 1) * np.arange(n) / n) % 1
    if shape.kind == 'circle':
        xy = shape.radius * np.column_stack((np.cos(math.tau * s), np.sin(math.tau * s)))
    elif shape.kind == 'rounded_rectangle':
        xy = _rounded(s * length, shape.length, shape.width, shape.corner_radius)
    else:
        xy = CubicSpline(arc, base, bc_type='periodic')(s * length)
    theta = math.radians(shape.rotation_deg)
    c, t = math.cos(theta), math.sin(theta)
    xy = xy @ np.array([[c, t], [-t, c]]) + (shape.x, shape.y)
    return np.vstack((xy, xy[0]))


def point_table(xy):
    """各列为点序号、xyz、累计弧长、切线航向、左正有符号曲率。平面 z=0。"""
    segments = np.diff(xy, axis=0)
    ds = np.linalg.norm(segments, axis=1)
    headings = np.arctan2(segments[:, 1], segments[:, 0])
    turns = headings - np.roll(headings, 1)
    turns = np.arctan2(np.sin(turns), np.cos(turns))
    h = headings - turns / 2
    k = 2 * turns / (ds + np.roll(ds, 1))
    return np.column_stack(
        (
            np.arange(len(xy)),
            xy,
            np.zeros(len(xy)),
            np.r_[0.0, np.cumsum(ds)],
            np.unwrap(np.r_[h, h[0]]),
            np.r_[k, k[0]],
        )
    )


def start_error(xy, x, y, yaw):
    """距离 m、需要转动的角度 rad。正数表示车辆需逆时针转。"""
    dx, dy = xy[0] - [x, y]
    tx, ty = xy[1] - xy[-2]
    return math.hypot(dx, dy), math.remainder(math.atan2(ty, tx) - yaw, math.tau)


def read_shape(filename):
    data = yaml.safe_load(Path(filename).read_text(encoding='utf-8'))
    if data['version'] != 1 or data['frame_id'] != 'experiment_map' or data['laps'] != 1:
        raise ValueError('需要版本 1、experiment_map 坐标系、单圈轨迹')
    if data.get('sample_step_m') != RESOLUTION:
        raise ValueError('轨迹文件的采样步长与当前版本不一致')
    shape = Shape(**data['trajectory'])
    shape.check()
    return shape, float(data['margin_m'])


def load_site_path(filename):
    """重新验证边界。手动修改 YAML 也不能绕过几何检查。"""
    from .boundary import Boundary

    filename = Path(filename)
    folder = filename.parent.parent
    shape, margin = read_shape(filename)
    boundary = Boundary.from_site(folder)
    xy = sample(shape)
    boundary.validate(shape, margin, xy)
    path = ReferencePath(xy, stop_at_end=True, origin=boundary.origin)
    # 点表与仿真使用同一切线，避免在 8 字交点选错分支。
    tx, ty = xy[1] - xy[-2]
    path.start_yaw = math.atan2(ty, tx)
    return path
