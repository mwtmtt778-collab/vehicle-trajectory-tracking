"""空旷场地的有序边界、净距检查和保守尺寸推荐。"""

import csv
import math
from io import StringIO
from pathlib import Path

import cv2
import numpy as np
import yaml

from .site import MIN_RADIUS, SHAPES, Shape, sample


def _check_simple(xy):
    """检查非相邻线段相交，包括重叠。避免凸包把凹陷区域填平。"""
    a, b = xy[:-1], xy[1:]
    low, high = np.minimum(a, b), np.maximum(a, b)

    def side(u, v, w):
        p, q = v - u, w - u
        return p[..., 0] * q[..., 1] - p[..., 1] * q[..., 0]

    for i in range(len(a) - 2):
        end = len(a) if i else len(a) - 1
        j = slice(i + 2, end)
        ids = (
            np.flatnonzero(
                (low[j, 0] <= high[i, 0])
                & (low[j, 1] <= high[i, 1])
                & (high[j, 0] >= low[i, 0])
                & (high[j, 1] >= low[i, 1])
            )
            + i
            + 2
        )
        if not len(ids):
            continue
        p, q = a[ids], b[ids]
        if np.any(
            (side(a[i], b[i], p) * side(a[i], b[i], q) <= 0)
            & (side(p, q, a[i]) * side(p, q, b[i]) <= 0)
        ):
            raise ValueError('边界自交或重叠，请检查闭合处和重复绕行')


class Boundary:
    def __init__(self, filename, origin=None):
        self.source = Path(filename)
        self.content = self.source.read_bytes()
        points, frames = [], set()
        with StringIO(self.content.decode('utf-8-sig'), newline='') as stream:
            reader = csv.DictReader(stream)
            if not {'x', 'y'} <= set(reader.fieldnames or []):
                raise ValueError('CSV 需要局部米制 x,y 列，不接受原始经纬度')
            for row in reader:
                if (row.get('localization_valid', '1') or '').strip().lower() not in (
                    '1',
                    'true',
                    'yes',
                ):
                    continue
                try:
                    x, y = float(row['x']), float(row['y'])
                    z = float(row.get('z') or 0)
                except (ValueError, TypeError):
                    continue
                if math.isfinite(x) and math.isfinite(y):
                    points.append((x, y, z if math.isfinite(z) else 0.0))
                    frames.add(row.get('frame_id') or 'odom')
        if len(points) < 4 or len(frames) != 1:
            raise ValueError('至少需要四个有效点，且坐标系必须一致')
        raw = np.array(points)
        frame = frames.pop()
        if origin is None:
            cx, cy = (raw[:, :2].min(axis=0) + raw[:, :2].max(axis=0)) / 2
            origin = {
                'frame_id': 'experiment_map',
                'source_frame': frame,
                'origin_xyz_m': [float(cx), float(cy), float(np.median(raw[:, 2]))],
                'origin_yaw_rad': 0.0,
            }
        if (
            origin['source_frame'] != frame
            or origin['frame_id'] != 'experiment_map'
            or origin['origin_yaw_rad'] != 0.0
        ):
            raise ValueError('边界与已保存的场地坐标系不一致')
        xyz = np.asarray(origin['origin_xyz_m'], dtype=float)
        if xyz.shape != (3,) or not np.all(np.isfinite(xyz)):
            raise ValueError('场地原点必须包含三个有效坐标')
        self.origin = origin
        self.raw = raw[:, :2] - xyz[:2]
        keep = [self.raw[0]]
        for point in self.raw[1:]:
            if math.dist(point, keep[-1]) >= 0.05:
                keep.append(point)
        if len(keep) < 4:
            raise ValueError('去掉停车重复点后边界不足')
        gap = math.dist(keep[0], keep[-1])
        if gap > 1.5:
            raise ValueError(f'边界首尾距离 {gap:.2f} m 超过 1.5 m，请补采闭合段')
        if gap < 0.05:
            keep.pop()
        self.xy = np.array(keep + [keep[0]])
        lengths = np.linalg.norm(np.diff(self.xy, axis=0), axis=1)
        if len(keep) > 10 and lengths.max() > max(2.0, 6 * np.median(lengths)):
            raise ValueError(f'相邻点最大跳变 {lengths.max():.2f} m，请检查漏采或定位跳变')
        if len(keep) > 12000:
            raise ValueError('边界超过 12000 个有效点，请检查采集范围或降采样')
        _check_simple(self.xy)
        self.contour = self.xy[:-1].astype('float32')
        self.area = cv2.contourArea(self.contour)
        if self.area < 1:
            raise ValueError('边界面积过小，请检查单位和轨迹闭合情况')

    @classmethod
    def from_site(cls, folder):
        folder = Path(folder)
        origin = yaml.safe_load((folder / 'map_origin.yaml').read_text(encoding='utf-8'))
        return cls(folder / 'raw/boundary.csv', origin)

    def distances(self, points):
        return np.array([cv2.pointPolygonTest(self.contour, tuple(p), True) for p in points])

    def clearance(self, xy):
        # 到边界的有符号距离为 1-Lipschitz。减半个弦长覆盖两个采样点之间的整段。
        distances = self.distances(xy)
        ds = np.linalg.norm(np.diff(xy, axis=0), axis=1)
        return np.minimum(distances[:-1], distances[1:]) - ds / 2

    def validate(self, shape, margin, xy):
        if not math.isfinite(margin) or margin < 0:
            raise ValueError('边界余量需要是非负数')
        if shape.min_radius < MIN_RADIUS:
            raise ValueError(f'最小半径低于 FR-07 几何下限 {MIN_RADIUS:.2f} m')
        clearance = float(self.clearance(xy).min())
        if clearance < margin:
            raise ValueError(f'边界净距下限 {clearance:.2f} m，要求至少 {margin:g} m')
        return clearance

    def recommend(self, margin, vertical=None):
        """以内部网格点为候选，沿 X 或 Y 轴拟合。为可编辑初值，不声称全局最优。"""
        if not math.isfinite(margin) or margin < 0:
            raise ValueError('边界余量无效')
        low, high = self.xy.min(axis=0), self.xy.max(axis=0)
        grid = (
            np.array(np.meshgrid(*[np.linspace(lo, hi, 31) for lo, hi in zip(low, high)]))
            .reshape(2, -1)
            .T
        )

        def best_center(candidates):
            distance = self.distances(candidates)
            # 矩形长边上可能有整排等距最优点，优先选靠近场地中心的位置。
            best = candidates[distance == distance.max()]
            return best[np.linalg.norm(best - (low + high) / 2, axis=1).argmin()], float(distance.max())

        center, radius = best_center(grid)
        for size in (0.02, 0.004, 0.0008):
            offsets = np.arange(-2, 3) * size
            grid = center + np.array(np.meshgrid(offsets, offsets)).reshape(2, -1).T * (high - low)
            center, radius = best_center(grid)
        r = radius - margin - 0.05
        if r <= 0.1:
            raise ValueError('场地容不下推荐轨迹，请检查采集单位或调整余量')
        span_x, span_y = high - low
        if vertical is None:
            vertical = span_y > span_x
        angle = 90.0 if vertical else 0.0
        ratio = span_y / span_x if vertical else span_x / span_y
        aspect = max(1.25, min(2.2, float(ratio)))
        x, y = map(float, center)
        result = {'circle': Shape('circle', x, y, radius=r)}
        for kind in SHAPES[1:]:
            lo, hi = 0.0, math.dist(low, high)
            for _ in range(14):
                scale = (lo + hi) / 2
                if kind == 'rounded_rectangle':
                    shape = Shape(
                        kind,
                        x,
                        y,
                        angle,
                        length=scale * aspect,
                        width=scale,
                        corner_radius=0.28 * scale,
                    )
                else:
                    shape = Shape(kind, x, y, angle - 45, scale=scale)
                if self.clearance(sample(shape, 0.12)).min() >= margin + 0.02:
                    result[kind] = shape
                    lo = scale
                else:
                    hi = scale
            if kind not in result:
                raise ValueError('尺寸推荐失败，请检查边界')
        return result
