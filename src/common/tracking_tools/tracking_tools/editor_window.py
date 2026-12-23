"""离线轨迹编辑。只在用户启动采集时创建只读 ROS 订阅。"""

import math
from dataclasses import replace
from pathlib import Path

import numpy as np
import yaml
from PyQt5.QtCore import QEvent, QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QFont, QPainter, QPainterPath, QPen, QPolygonF
from PyQt5.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QFormLayout,
    QHBoxLayout,
    QLabel,
    QMessageBox,
    QPushButton,
    QTabBar,
    QVBoxLayout,
    QWidget,
)
from tracking_planning.site import MIN_RADIUS, SHAPES, sample

from .site_design import LABELS, export, open_design

TEAL, AMBER, RED, INK = '#00897e', '#e77b26', '#ce3845', '#18334b'
SIZES = {
    'radius': '半径',
    'length': '总长',
    'width': '总宽',
    'corner_radius': '圆角半径',
    'scale': '尺度',
}
FIELDS = {'x': '中心 X', 'y': '中心 Y', 'rotation_deg': '旋转角', **SIZES, 'start_fraction': '起点位置'}


class ParameterBox(QDoubleSpinBox):
    """双击替换完整数字，避免只选中小数点或整数部分。"""

    def __init__(self):
        super().__init__()
        self.lineEdit().installEventFilter(self)
        self.setToolTip('双击替换数字，输入后自动重画。↑ ↓ 微调')

    def eventFilter(self, watched, event):
        if watched is self.lineEdit() and event.type() == QEvent.MouseButtonDblClick:
            self.selectAll()
            return True
        return super().eventFilter(watched, event)


class MapView(QWidget):
    def __init__(self, editor):
        super().__init__()
        self.editor = editor
        self.setMinimumSize(480, 350)
        self.setCursor(Qt.OpenHandCursor)
        self.drag = None
        self.route = None

    def screen(self, points):
        return points * np.array([self.factor, -self.factor]) + [self.width() / 2, self.height() / 2]

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor('#f5f8fb'))
        boundary = self.editor.boundary
        w, h = self.width(), self.height()
        mx, my = np.max(np.abs(boundary.xy), axis=0)
        self.factor = min((w - 96) / (2 * mx), (h - 86) / (2 * my))
        p.setFont(QFont('Noto Sans CJK SC', 9))
        path = QPainterPath()
        path.addPolygon(QPolygonF([QPointF(*v) for v in self.screen(boundary.xy)]))
        path.closeSubpath()
        p.fillPath(path, QColor('#ffffff'))
        p.save()
        p.setClipPath(path)
        band = QPen(QColor('#fce9d2'), 2 * self.editor.margin * self.factor)
        band.setJoinStyle(Qt.RoundJoin)
        if self.editor.margin:
            p.strokePath(path, band)
        p.restore()
        unit = next(v * 10**n for n in range(-2, 6) for v in (1, 2, 5) if v * 10**n * self.factor >= 55)
        for axis, size in enumerate([w, h]):
            count = int((size / 2 - 34) / self.factor / unit)
            for j in range(-count, count + 1):
                a = size / 2 + j * unit * self.factor
                p.setPen(QPen(QColor('#d1dce4' if j == 0 else '#e7edf2'), 1))
                if axis:
                    p.drawLine(QPointF(0, a), QPointF(w, a))
                    box = QRectF(2, a - 10, 36, 20)
                else:
                    p.drawLine(QPointF(a, 0), QPointF(a, h))
                    box = QRectF(a - 25, h - 25, 50, 20)
                p.setPen(QColor('#70849a'))
                p.drawText(box, Qt.AlignCenter, f'{(-j if axis else j) * unit:g}')
        p.setPen(QColor(INK))
        p.drawText(14, 19, 'Y / m')
        p.drawText(w - 51, h - 28, 'X / m')
        p.strokePath(path, QPen(QColor('#54718c'), 1.6))
        p.setPen(Qt.NoPen)
        p.setBrush(QColor('#54718c'))
        for v in self.screen(boundary.xy[:: max(1, len(boundary.xy) // 70)]):
            p.drawEllipse(QPointF(*v), 2.4, 2.4)
        if self.route is None:
            return
        pts = self.screen(self.route)
        p.setBrush(Qt.NoBrush)
        p.setPen(QPen(QColor(TEAL), 3))
        stride = max(1, len(pts) // 1200)
        p.drawPolyline(QPolygonF([QPointF(*v) for v in pts[::stride]] + [QPointF(*pts[-1])]))
        p.setPen(QPen(QColor(RED), 4, Qt.SolidLine, Qt.RoundCap))
        for i in np.flatnonzero(self.bad):
            p.drawLine(QPointF(*pts[i]), QPointF(*pts[i + 1]))
        for frac in (0.09, 0.31, 0.62, 0.84):
            i = int(frac * (len(pts) - 1))
            v = pts[i + 1] - pts[i - 1]
            v /= np.linalg.norm(v)
            normal = np.array([-v[1], v[0]])
            p.setPen(Qt.NoPen)
            p.setBrush(QColor(TEAL if not self.bad[i] else RED))
            p.drawPolygon(
                QPolygonF(
                    [QPointF(*(pts[i] + v * a + normal * b)) for a, b in ((10, 0), (-6, 6), (-6, -6))]
                )
            )
        sh = self.editor.shape
        c = QPointF(*self.screen(np.array([sh.x, sh.y])))
        p.setPen(QPen(QColor(TEAL), 1.6))
        p.setBrush(QColor('white'))
        p.drawEllipse(c, 9, 9)
        for v in (QPointF(5, 0), QPointF(0, 5)):
            p.drawLine(c - v, c + v)
        s = QPointF(*pts[0])
        p.setPen(QPen(QColor('white'), 2))
        p.setBrush(QColor(AMBER))
        p.drawEllipse(s, 7, 7)
        p.setPen(Qt.NoPen)
        tangent = pts[1] - pts[-2]
        tangent /= np.linalg.norm(tangent)
        normal = np.array([-tangent[1], tangent[0]])
        p.drawPolygon(
            QPolygonF(
                [QPointF(*(pts[0] + tangent * a + normal * b)) for a, b in ((27, 0), (11, 6), (11, -6))]
            )
        )
        dx = -60 if tangent[0] > 0.35 or s.x() > w - 65 else 13
        rect = QRectF(s.x() + dx, s.y() - 32, 47, 24)
        p.drawRoundedRect(rect, 5, 5)
        p.setPen(Qt.white)
        p.drawText(rect, Qt.AlignCenter, '起点')

    def mousePressEvent(self, event):
        if event.button() == Qt.RightButton and self.route is not None:
            click = np.array([event.x(), event.y()])
            i = np.argmin(np.linalg.norm(self.screen(self.route[:-1]) - click, axis=1))
            sh = self.editor.shape
            fraction = (sh.start_fraction + (-1 if sh.reverse else 1) * i / (len(self.route) - 1)) % 1
            self.editor.inputs['start_fraction'].setValue(100 * fraction)
        elif event.button() == Qt.LeftButton:
            self.drag = event.pos(), self.editor.shape
            self.setCursor(Qt.ClosedHandCursor)

    def mouseMoveEvent(self, event):
        if self.drag:
            pos, sh = self.drag
            delta = event.pos() - pos
            self.editor.move_center(sh.x + delta.x() / self.factor, sh.y - delta.y() / self.factor)

    def mouseReleaseEvent(self, event):
        self.mouseMoveEvent(event)
        self.drag = None
        self.setCursor(Qt.OpenHandCursor)


def button(title, action, primary=False):
    widget = QPushButton(title)
    widget.clicked.connect(action)
    if primary:
        widget.setObjectName('save')
    return widget


class Editor(QWidget):
    def __init__(self, folder, boundary, shapes, margin):
        super().__init__()
        self.folder, self.boundary, self.shapes = folder, boundary, shapes
        self.setWindowTitle('FR-07  |  场地与参考轨迹')
        self.resize(1130, 718)
        self.setStyleSheet("""
            QWidget {font: 14px "Noto Sans CJK SC"; color:#18334b; background:white}
            QLabel#title {font-size:21px; font-weight:bold}
            QDoubleSpinBox, QComboBox {border:1px solid #cbd8e1; padding:3px; border-radius:5px; min-width:132px}
            QPushButton {padding:8px 16px; border:1px solid #ccd9df; border-radius:6px; font-weight:bold}
            QPushButton:hover {background:#e5f4f2}
            QPushButton#save {color:white;background:#007f73;border-color:#007f73}
            QPushButton#save:hover {background:#00655e}
            QTabBar::tab {padding:9px 26px;color:#61768a;border-bottom:3px solid #e4ebef}
            QTabBar::tab:selected {color:#007f73;border-color:#007f73;font-weight:bold}
        """)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(20, 15, 20, 14)
        layout.setSpacing(9)
        top = QHBoxLayout()
        layout.addLayout(top)
        title = QLabel('FR-07    /    场地轨迹设计')
        title.setObjectName('title')
        top.addWidget(title)
        self.info = QLabel()
        top.addWidget(self.info)
        top.addStretch()
        top.addWidget(button('采集边界', self.record_boundary))
        top.addWidget(button('导入边界', self.open_file))
        top.addWidget(button('导出三条轨迹', self.save, True))
        row = QHBoxLayout()
        layout.addLayout(row, 1)
        left = QVBoxLayout()
        row.addLayout(left, 1)
        self.tabs = QTabBar()
        for kind in SHAPES:
            self.tabs.addTab(LABELS[kind])
        self.tabs.setExpanding(False)
        left.addWidget(self.tabs)
        self.view = MapView(self)
        left.addWidget(self.view, 1)
        left.addWidget(
            QLabel(
                '  <font color="#54718c">● 采集边界</font>&nbsp;&nbsp;&nbsp;&nbsp;'
                '<font color="#c8802f">■ 预留区域</font>&nbsp;&nbsp;&nbsp;&nbsp;'
                '<font color="#00897e">━ 参考轨迹</font>&nbsp;&nbsp;&nbsp;&nbsp;'
                '<font color="#ce3845">━ 净距不足</font>&nbsp;&nbsp;&nbsp;&nbsp;左键拖动平移　·　右键选起点'
            )
        )
        side = QVBoxLayout()
        row.addSpacing(14)
        row.addLayout(side)
        side.setSpacing(7)
        side.addWidget(QLabel('<b>轨迹参数</b>　 ·　 单圈，逆时针为正'))
        form = QFormLayout()
        form.setSpacing(6)
        side.addLayout(form)
        self.inputs = {}
        for key, name in {**FIELDS, 'margin': '边界余量'}.items():
            spin = ParameterBox()
            spin.setKeyboardTracking(True)
            spin.setButtonSymbols(QDoubleSpinBox.NoButtons)
            spin.setDecimals(3)
            spin.setRange(
                -1000 if key in ('x', 'y', 'rotation_deg') else 0,
                99.999 if key == 'start_fraction' else 1000,
            )
            spin.setSuffix({'rotation_deg': ' °', 'start_fraction': ' %'}.get(key, ' m'))
            spin.setSingleStep(1 if key in ('rotation_deg', 'start_fraction') else 0.1)
            self.inputs[key] = spin
            form.addRow(name, spin)
            spin.valueChanged.connect(self.edit)
        self.orientation = QComboBox()
        self.orientation.addItems(['横向  /  X 轴', '竖向  /  Y 轴'])
        self.orientation.setToolTip('切换方向时按边界余量重新推荐中心与尺寸')
        self.orientation.currentIndexChanged.connect(self.set_orientation)
        form.insertRow(2, '排列方向', self.orientation)
        self.reverse = QCheckBox('反向绕行')
        self.reverse.clicked.connect(self.edit)
        side.addWidget(self.reverse)
        side.addWidget(button('重置为推荐尺寸和位置', self.fit))
        side.addSpacing(2)
        side.addWidget(QLabel('<b>几何检查</b>'))
        self.metrics = QLabel()
        self.metrics.setMinimumHeight(110)
        self.metrics.setStyleSheet('background:#f0f6f7;padding:10px;border-radius:6px')
        side.addWidget(self.metrics)
        self.status = QLabel()
        self.status.setFixedWidth(258)
        self.status.setWordWrap(True)
        side.addWidget(self.status)
        side.addStretch()
        self.destination = QLabel()
        layout.addWidget(self.destination)
        self.form = form
        self.tabs.currentChanged.connect(self.refresh)
        self.set_site(margin)

    @property
    def kind(self):
        return SHAPES[self.tabs.currentIndex()]

    @property
    def shape(self):
        return self.shapes[self.kind]

    @property
    def margin(self):
        return self.inputs['margin'].value()

    def set_site(self, margin):
        self.info.setText(
            f'　{self.folder.name}　·　{self.boundary.area:.1f} m²　·　{len(self.boundary.raw)} 个定位点'
        )
        self.destination.setText(f'输出目录　{self.folder.resolve()}')
        self.assign('margin', margin)
        self.refresh()

    def assign(self, key, value):
        spin = self.inputs[key]
        spin.blockSignals(True)
        spin.setValue(value)
        spin.blockSignals(False)

    def refresh(self):
        params = self.shape.parameters()
        show_axis = self.kind != 'circle'
        self.orientation.setVisible(show_axis)
        self.form.labelForField(self.orientation).setVisible(show_axis)
        if show_axis:
            # 原八字的出发切线为 +X，连接两端的轴线与 X 轴相差 45°。
            angle = (self.shape.rotation_deg + (45 if self.kind == 'figure_eight' else 0)) % 180
            self.orientation.blockSignals(True)
            self.orientation.setPlaceholderText(f'原方向 {angle:.1f}°')
            self.orientation.setCurrentIndex({0.0: 0, 90.0: 1}.get(angle, -1))
            self.orientation.blockSignals(False)
            params.pop('rotation_deg')
        for key in FIELDS:
            spin = self.inputs[key]
            spin.setVisible(key in params)
            self.form.labelForField(spin).setVisible(key in params)
            if key in params:
                self.assign(key, params[key] * (100 if key == 'start_fraction' else 1))
        self.reverse.setChecked(self.shape.reverse)
        self.redraw()

    def move_center(self, x, y):
        self.assign('x', x)
        self.assign('y', y)
        self.shapes[self.kind] = replace(
            self.shape, x=self.inputs['x'].value(), y=self.inputs['y'].value()
        )
        self.redraw()

    def edit(self):
        key = next((k for k, v in self.inputs.items() if v == self.sender()), 'reverse')
        if key != 'margin':
            value = self.reverse.isChecked() if key == 'reverse' else self.inputs[key].value()
            if key == 'start_fraction':
                value /= 100
            self.shapes[self.kind] = replace(self.shape, **{key: value})
        self.redraw()

    def redraw(self):
        self.destination.setText(f'输出目录　{self.folder.resolve()}')
        self.view.route = None
        self.metrics.setText('请调整几何参数')
        try:
            xy = sample(self.shape)
            clearance = self.boundary.clearance(xy)
            self.view.route, self.view.bad = xy, clearance < self.margin
            length = np.linalg.norm(np.diff(xy, axis=0), axis=1).sum()
            yaw = math.degrees(math.atan2(*(xy[1] - xy[-2])[::-1]))
            self.metrics.setText(
                f'全长　　　 {length:.2f} m\n净距下限　 {clearance.min():.3f} m\n'
                f'最小半径　 {self.shape.min_radius:.2f} m\n'
                f'起点 XY　   {xy[0, 0]:.2f}, {xy[0, 1]:.2f} m\n起点航向　 {yaw:+.2f}°'
            )
            if self.shape.min_radius < MIN_RADIUS:
                raise ValueError(f'转弯半径过小，模型下限 {MIN_RADIUS:.2f} m')
            if self.view.bad.any():
                raise ValueError(
                    f'净距不足 {self.margin - clearance.min():.3f} m，请缩小尺寸或平移轨迹'
                )
            self.status.setStyleSheet('color:' + TEAL)
            self.status.setText('✓  当前轨迹通过几何检查')
        except ValueError as exc:
            self.status.setStyleSheet('color:' + RED)
            self.status.setText(str(exc))
        self.view.update()

    def set_orientation(self, index):
        if index >= 0:
            self.fit()

    def fit(self):
        index = self.orientation.currentIndex()
        vertical = None if self.kind == 'circle' or index < 0 else index == 1
        try:
            proposed = self.boundary.recommend(self.margin, vertical)[self.kind]
            self.shapes[self.kind] = replace(
                proposed, reverse=self.shape.reverse, start_fraction=self.shape.start_fraction
            )
        except ValueError as exc:
            QMessageBox.warning(self, '暂时无法推荐', str(exc))
        self.refresh()

    def record_boundary(self):
        from .recorder_window import Recorder

        dialog = Recorder(self)
        if dialog.exec_():
            self.destination.setText(f'已采集　{dialog.output}　当前设计未更改，可用“导入边界”打开')

    def open_file(self):
        source, _ = QFileDialog.getOpenFileName(self, '选择米制边界', '', 'CSV (*.csv)')
        if not source:
            return
        folder = Path(source).parent
        if folder.name == 'raw' and Path(source).name == 'boundary.csv':
            folder = folder.parent
        dest = QFileDialog.getExistingDirectory(self, '选择场地输出目录', str(folder))
        if dest:
            try:
                self.boundary, self.shapes, margin = open_design(Path(source), Path(dest))
                self.folder = Path(dest)
                self.set_site(margin)
            except (ValueError, OSError, KeyError, TypeError, yaml.YAMLError) as exc:
                QMessageBox.warning(self, '导入失败', str(exc))

    def save(self):
        try:
            export(self.folder, self.boundary, self.shapes, self.margin)
            self.destination.setText(f'✓  已导出三条轨迹和四张图　{self.folder.resolve()}')
        except (ValueError, OSError, RuntimeError) as exc:
            QMessageBox.warning(self, '导出失败', str(exc))
