import math
from dataclasses import replace

import numpy as np
import pytest
import yaml
from nav_msgs.msg import Odometry
from tracking_control.controller_base import approach_speed
from tracking_interfaces.msg import VehicleState
from tracking_planning.site import SHAPES, load_site_path
from tracking_tools.site_design import export, open_design
from tracking_tools.site_monitor import alignment, measurement


def test_site_round_trip(tmp_path):
    source = tmp_path / 'edge.csv'
    source.write_text(
        'x,y,z,frame_id\n100,200,4,map\n140,200,4,map\n140,230,4,map\n100,230,4,map\n100,200,4,map\n'
    )
    folder = tmp_path / 'site'
    b, shapes, m = open_design(source, folder)
    shapes['figure_eight'] = replace(shapes['figure_eight'], reverse=True, start_fraction=0.2)
    export(folder, b, shapes, m)
    assert len(list((folder / 'figures').glob('*.png'))) == 4
    assert open_design(None, folder)[1] == shapes
    for kind in SHAPES:
        file = folder / f'trajectories/{kind}.yaml'
        path = load_site_path(file)
        points = np.loadtxt(folder / f'points/{kind}.csv', delimiter=',', skiprows=1)
        assert np.allclose(points[:, 1:3], path.xy)
        assert np.allclose(points[:, 4], path.s)
        assert approach_speed(path, 2.0) == 2.0
        path.i = len(path.xy) - 2
        assert 0 < approach_speed(path, 2.0) < 0.2
        path.i += 1
        assert approach_speed(path, 2.0) == 0.0
        msg = VehicleState(
            x=float(path.xy[0, 0]) + 120.0,
            y=float(path.xy[0, 1]) + 215.0,
            yaw=path.start_yaw - 0.2,
            localization_valid=True,
        )
        msg.header.frame_id = 'map'
        assert alignment(path, measurement(msg)) == pytest.approx((0.0, 0.2))
        msg.header.frame_id = 'odom'
        with pytest.raises(ValueError, match='坐标系'):
            alignment(path, measurement(msg))
    data = yaml.safe_load(file.read_text())
    data['trajectory']['x'] = 200
    file.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match='净距'):
        load_site_path(file)
    source.write_text('changed')
    with pytest.raises(ValueError, match='变化'):
        export(folder, b, shapes, m)


def test_invalid_state_and_odom_yaw():
    msg = VehicleState()
    msg.header.frame_id = 'map'
    with pytest.raises(ValueError, match='定位无效'):
        measurement(msg)
    msg = Odometry()
    msg.header.frame_id = 'odom'
    msg.pose.pose.orientation.w = 0.0
    with pytest.raises(ValueError, match='四元数'):
        measurement(msg)
    msg.pose.pose.orientation.z = math.sin(-0.35)
    msg.pose.pose.orientation.w = math.cos(-0.35)
    assert measurement(msg)[5] == pytest.approx(-0.7)


def test_editor_interactions(tmp_path, monkeypatch):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    from PyQt5.QtCore import QPoint, Qt
    from PyQt5.QtTest import QTest
    from PyQt5.QtWidgets import QApplication
    from tracking_tools.editor_window import Editor

    app = QApplication.instance() or QApplication([])
    source = tmp_path / 'boundary.csv'
    source.write_text('x,y\n0,0\n40,0\n40,30\n0,30\n0,0\n')
    folder = tmp_path / 'site'
    window = Editor(folder, *open_design(source, folder))
    window.show()
    app.processEvents()
    view = window.view
    assert window.shape.x == pytest.approx(0)
    center = view.rect().center()
    QTest.mouseClick(view, Qt.RightButton, pos=center + QPoint(0, -130))
    assert window.shape.start_fraction == pytest.approx(0.25, abs=0.002)
    window.tabs.setCurrentIndex(1)
    assert window.kind == 'rounded_rectangle'
    assert window.shape.rotation_deg == 0
    window.orientation.setCurrentIndex(1)
    assert window.shape.rotation_deg == 90
    assert not view.bad.any()
    window.orientation.setCurrentIndex(0)
    QTest.mousePress(view, Qt.LeftButton, pos=center)
    QTest.mouseRelease(view, Qt.LeftButton, pos=center + QPoint(120, 100))
    assert view.bad.any()
    window.fit()
    assert not view.bad.any()
    window.reverse.click()
    assert window.shape.reverse
    window.tabs.setCurrentIndex(2)
    assert window.shape.rotation_deg == -45
    window.orientation.setCurrentIndex(1)
    assert window.shape.rotation_deg == 45
    assert not view.bad.any()
    window.tabs.setCurrentIndex(0)
    assert window.shape.start_fraction == pytest.approx(0.25, abs=0.002)
    window.close()


def test_edit_dimensions_and_save(tmp_path, monkeypatch):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    from PyQt5.QtCore import QPoint, Qt
    from PyQt5.QtTest import QTest
    from PyQt5.QtWidgets import QApplication, QMessageBox
    from tracking_tools.editor_window import Editor

    app = QApplication.instance() or QApplication([])
    source = tmp_path / 'boundary.csv'
    source.write_text('x,y\n0,0\n40,0\n40,30\n0,30\n0,0\n')
    folder = tmp_path / 'site'
    window = Editor(folder, *open_design(source, folder))
    monkeypatch.setattr(QMessageBox, 'warning', lambda parent, title, text: pytest.fail(text))
    window.show()
    for tab, key, text in [(0, 'radius', '9.5'), (2, 'scale', '10.2')]:
        window.tabs.setCurrentIndex(tab)
        app.processEvents()
        edit = window.inputs[key].lineEdit()
        edit.setFocus()
        QTest.mouseDClick(edit, Qt.LeftButton, pos=QPoint(6, 12))
        QTest.keyClicks(edit, text)
        assert getattr(window.shape, key) == float(text)
        assert not window.view.bad.any()
        QTest.keyClick(edit, Qt.Key_Return)
    window.save()
    window.close()
    _, saved, _ = open_design(None, folder)
    assert saved['circle'].radius == 9.5
    assert saved['figure_eight'].scale == 10.2


def test_record_pause_and_protect_existing_file(tmp_path):
    from tracking_tools.site_monitor import Recording

    out = tmp_path / 'raw/boundary.csv'
    recording = Recording(out)
    msg = VehicleState(localization_valid=True)
    msg.header.frame_id = 'local'
    for i in range(6):
        msg.x = float(i)
        recording.active = i != 2
        recording.update(msg)
    recording.finish(True)
    assert recording.count == 5
    assert not recording.partial.exists()
    lines = out.read_text().splitlines()
    assert [float(line.split(',')[2]) for line in lines[1:]] == [0.0, 1.0, 3.0, 4.0, 5.0]
    with pytest.raises(FileExistsError):
        Recording(out)
