"""编辑器与批处理共用的场地读写。只在全部轨迹通过检查后更新文件。"""

from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import yaml
from tracking_planning.boundary import Boundary
from tracking_planning.site import RESOLUTION, SHAPES, point_table, read_shape, sample

LABELS = {'circle': '圆形', 'rounded_rectangle': '圆角矩形', 'figure_eight': '8 字型'}


def open_design(source, folder, margin=None):
    raw = folder / 'raw/boundary.csv'
    if source is None:
        source = raw
    if not source.is_file():
        raise ValueError(f'找不到边界 {source}，请用 --input 指定 CSV 文件')
    if raw.exists() and raw.read_bytes() != source.read_bytes():
        raise ValueError('此目录已有其他场地，请选择新的输出目录')
    if (folder / 'map_origin.yaml').exists():
        boundary = Boundary.from_site(folder)
        shapes = {}
        margins = set()
        for kind in SHAPES:
            shape, saved = read_shape(folder / f'trajectories/{kind}.yaml')
            if shape.kind != kind:
                raise ValueError(f'{kind} 文件中的轨迹类型有误')
            shapes[kind] = shape
            margins.add(saved)
        if len(margins) != 1:
            raise ValueError('三份轨迹的场地余量不一致')
        return boundary, shapes, margins.pop() if margin is None else margin
    boundary = Boundary(source)
    margin = 2.0 if margin is None else margin
    return boundary, boundary.recommend(margin), margin


def plot(filename, boundary, kind=None, table=None):
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure

    fig = Figure(figsize=(8, 7), dpi=130, constrained_layout=True)
    FigureCanvasAgg(fig)
    if table is None:
        ax = fig.subplots()
    else:
        ax, curve = fig.subplots(2, 1, gridspec_kw={'height_ratios': [4, 1]})
        curve.plot(table[:, 4], table[:, 6], color='#097d73')
        curve.set(xlabel='s (m)', ylabel='Curvature (1/m)')
        curve.grid(alpha=0.2)
    ax.fill(*boundary.xy.T, color='#edf7f4')
    ax.plot(*boundary.xy.T, color='#44617b', label='Boundary', lw=1.3)
    ax.scatter(*boundary.raw.T, color='#44617b', s=5)
    if table is not None:
        ax.plot(*table[:, 1:3].T, color='#008779', lw=2, label='Reference')
        x, y, yaw = table[0, [1, 2, 5]]
        ax.scatter(x, y, color='#ee7835', s=50, zorder=4, label='Start')
        ax.quiver(
            x,
            y,
            np.cos(yaw),
            np.sin(yaw),
            angles='xy',
            color='#ee7835',
            scale=12,
            width=0.008,
            zorder=5,
        )
    ax.set_aspect('equal')
    ax.set(xlabel='X (m)', ylabel='Y (m)', title=(kind or 'site boundary').replace('_', ' ').title())
    ax.grid(alpha=0.23)
    ax.legend(loc='upper right')
    fig.savefig(filename)


def export(folder, boundary, shapes, margin):
    raw = folder / 'raw/boundary.csv'
    content = boundary.source.read_bytes()
    if content != boundary.content or (raw.exists() and raw.read_bytes() != content):
        raise ValueError('原始边界已变化或目标场地不同，请重新打开数据')
    tables = {}
    for kind in SHAPES:
        shape = shapes[kind]
        try:
            xy = sample(shape)
            boundary.validate(shape, margin, xy)
            tables[kind] = point_table(xy)
        except ValueError as exc:
            raise ValueError(f'{LABELS[kind]} · {exc}') from exc
    folder.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=folder) as tmp:
        root = Path(tmp)
        for name in ('trajectories', 'points', 'figures'):
            (root / name).mkdir()
        if not raw.exists():
            (root / 'raw').mkdir()
            (root / 'raw/boundary.csv').write_bytes(content)
        (root / 'map_origin.yaml').write_text(yaml.safe_dump(boundary.origin, sort_keys=False))
        plot(root / 'figures/boundary.png', boundary)
        for kind, table in tables.items():
            data = {
                'version': 1,
                'frame_id': 'experiment_map',
                'laps': 1,
                'margin_m': margin,
                'trajectory': shapes[kind].parameters(),
                'sample_step_m': RESOLUTION,
                'start': {
                    'x': float(table[0, 1]),
                    'y': float(table[0, 2]),
                    'yaw_rad': float(table[0, 5]),
                },
                'points_csv': f'../points/{kind}.csv',
            }
            (root / f'trajectories/{kind}.yaml').write_text(yaml.safe_dump(data, sort_keys=False))
            np.savetxt(
                root / f'points/{kind}.csv',
                table,
                delimiter=',',
                comments='',
                header='index,x,y,z,s,heading,curvature',
                fmt=['%d'] + ['%.10f'] * 6,
            )
            plot(root / f'figures/{kind}.png', boundary, kind, table)
        for file in root.glob('**/*'):
            if file.is_file():
                dest = folder / file.relative_to(root)
                dest.parent.mkdir(exist_ok=True)
                file.replace(dest)
