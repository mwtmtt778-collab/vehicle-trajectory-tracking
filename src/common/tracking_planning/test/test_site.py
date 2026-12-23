import math
from dataclasses import replace

import numpy as np
import pytest
from tracking_planning.boundary import Boundary
from tracking_planning.path import ReferencePath
from tracking_planning.site import SHAPES, Shape, point_table, sample, start_error


@pytest.mark.parametrize('kind', SHAPES)
@pytest.mark.parametrize('reverse', [True, False])
def test_closed_ordered_lap(kind, reverse):
    shape = Shape(kind, x=3, y=-7, rotation_deg=40, start_fraction=0.137, reverse=reverse)
    xy = sample(shape)
    table = point_table(xy)
    assert np.allclose(xy[0], xy[-1])
    assert np.all(np.diff(table[:, 4]) > 0)
    assert np.max(np.diff(table[:, 4])) <= 0.010001
    assert np.allclose(table[:, 0], np.arange(len(table)))
    assert np.max(np.abs(np.diff(table[:, 5]))) < 0.01
    assert np.max(np.abs(table[:, 6])) == pytest.approx(1 / shape.min_radius, rel=0.0001)
    if kind == 'figure_eight':
        assert table[:, 6].min() < 0 < table[:, 6].max()
        assert table[-1, 5] - table[0, 5] == pytest.approx(0.0, abs=1e-6)
    else:
        turn = -math.tau if reverse else math.tau
        assert table[-1, 5] - table[0, 5] == pytest.approx(turn)
    path = ReferencePath(xy)
    for i in [*range(0, len(xy) - 1, 8), len(xy) - 1]:
        _, _, done = path.match(*xy[i], table[i, 5])
        assert path.i == i
        assert done == (i == len(xy) - 1)


def test_signed_start_across_wrap():
    xy = sample(Shape('circle', rotation_deg=91))
    dist, angle = start_error(xy, *(xy[0] + [3, 4]), math.radians(179))
    assert dist == pytest.approx(5.0)
    assert math.degrees(angle) == pytest.approx(2.0)


@pytest.mark.parametrize(
    'points,reason',
    [
        ([(0, 0), (9, 9), (0, 9), (9, 0), (0, 0)], '自交'),
        ([(0, 0), (19, 0), (19, 20), (0, 18)], '首尾'),
    ],
)
def test_reject_bad_boundary(tmp_path, points, reason):
    file = tmp_path / 'boundary.csv'
    np.savetxt(file, points, delimiter=',', header='x,y', comments='')
    with pytest.raises(ValueError, match=reason):
        Boundary(file)


def test_concave_boundary(tmp_path):
    file = tmp_path / 'source.csv'
    points = np.array(
        [(0, 0), (40, 0), (40, 32), (23, 32), (23, 16), (16, 16), (16, 32), (0, 32), (0, 0)]
    )
    np.savetxt(file, points + [10000, 20000], delimiter=',', header='x,y', comments='')
    b = Boundary(file)
    assert b.origin['origin_xyz_m'] == [10020, 20016, 0]
    assert b.distances([[0.0, 7.0]])[0] < 0
    for sh in b.recommend(1.0).values():
        assert b.validate(sh, 1.0, sample(sh)) >= 1.0
    sh = Shape('circle', radius=8)
    with pytest.raises(ValueError, match='净距'):
        b.validate(sh, 0, sample(sh))
    small = replace(sh, radius=1.0)
    with pytest.raises(ValueError, match='最小半径'):
        b.validate(small, 0, sample(small))
    with pytest.raises(ValueError, match='短边'):
        sample(Shape('rounded_rectangle', corner_radius=6))
