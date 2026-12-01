#!/usr/bin/env python3
"""2.5D 导航地图交互式可视化 P 图工具（.pgm + .yaml + .terrain.bin 三图层联动编辑器）。

启动方式：
    python3 src/tool/fix_map/terrain_editor.py [map/rmuc2027.pgm]
"""

from __future__ import annotations

import math
from pathlib import Path
import sys
from typing import List, Optional, Tuple

import numpy as np
from PyQt5.QtCore import QEvent, QPoint, QPointF, QRectF, Qt, pyqtSignal
from PyQt5.QtGui import (
    QColor,
    QFont,
    QImage,
    QKeySequence,
    QPainter,
    QPen,
    QPixmap,
)
from PyQt5.QtWidgets import (
    QAbstractSpinBox,
    QAction,
    QApplication,
    QButtonGroup,
    QCheckBox,
    QComboBox,
    QDialog,
    QDoubleSpinBox,
    QFileDialog,
    QFrame,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QRadioButton,
    QScrollArea,
    QShortcut,
    QSlider,
    QSpinBox,
    QStatusBar,
    QToolBar,
    QVBoxLayout,
    QWidget,
)

# 允许直接作为脚本运行（含中文目录名）
_THIS_DIR = Path(__file__).resolve().parent
if str(_THIS_DIR) not in sys.path:
    sys.path.insert(0, str(_THIS_DIR))

from terrain_io import (  # noqa: E402
    CELL_FREE,
    CELL_OCCUPIED,
    CELL_UNKNOWN,
    ConsistencyReport,
    MapBundle,
    PGM_FREE,
    PGM_OCCUPIED,
    PGM_UNKNOWN,
    RenderOptions,
    TURBO_RGB_LUT,
    UndoStack,
    apply_mask_edit,
    apply_ramp_edit,
    bresenham_line,
    brush_mask,
    flood_fill_mask,
    interpolate_missing_ground,
    polygon_mask,
    rect_mask,
    render_composite_rgba,
)

TOOL_BRUSH = "brush"
TOOL_ERASER = "eraser"
TOOL_RECT = "rect"
TOOL_POLY = "poly"
TOOL_FLOOD = "flood"
TOOL_RAMP = "ramp"
TOOL_EYEDROPPER = "eyedropper"
TOOL_INPAINT = "inpaint"

DARK_STYLESHEET = """
QMainWindow, QWidget {
    background-color: #1e1f22;
    color: #e2e4e9;
    font-size: 12px;
}
QToolBar {
    background-color: #26282e;
    border-bottom: 1px solid #393b44;
    spacing: 6px;
    padding: 4px;
}
QGroupBox {
    border: 1px solid #3a3d47;
    border-radius: 5px;
    margin-top: 8px;
    padding-top: 6px;
    font-weight: bold;
    color: #bfc5d4;
}
QGroupBox::title {
    subcontrol-origin: margin;
    left: 8px;
    padding: 0 4px;
}
QPushButton {
    background-color: #2e313a;
    border: 1px solid #454957;
    border-radius: 4px;
    padding: 5px 8px;
    color: #e6e8ee;
}
QPushButton:hover {
    background-color: #3a3e4a;
}
QPushButton:checked {
    background-color: #2f6feb;
    border-color: #58a6ff;
    color: #ffffff;
    font-weight: bold;
}
QDoubleSpinBox, QSpinBox, QComboBox {
    background-color: #2a2c34;
    border: 1px solid #454957;
    border-radius: 3px;
    padding: 2px 5px;
    color: #f0f2f6;
}
QStatusBar {
    background-color: #26282e;
    border-top: 1px solid #393b44;
    color: #d8dce6;
}
"""


class ColorbarWidget(QWidget):
    """右侧伪彩色高度标尺，直观显示 ground_z 色带对应的世界系米值。"""

    def __init__(self, parent: Optional[QWidget] = None):
        super().__init__(parent)
        self._vmin = -0.3
        self._vmax = 1.0
        self.setMinimumHeight(42)
        self.setMaximumHeight(46)

    def set_range(self, vmin: float, vmax: float) -> None:
        self._vmin = vmin
        self._vmax = vmax
        self.update()

    def paintEvent(self, _event) -> None:
        p = QPainter(self)
        w = max(20, self.width() - 12)
        x0 = 6
        bar_h = 16
        y0 = 4

        bar_rgb = TURBO_RGB_LUT.reshape((1, 256, 3))
        img = QImage(bar_rgb.data, 256, 1, 256 * 3, QImage.Format_RGB888)
        p.drawImage(QRectF(x0, y0, w, bar_h), img)
        p.setPen(QPen(QColor(110, 115, 130), 1))
        p.drawRect(QRectF(x0, y0, w, bar_h))

        p.setPen(QColor(215, 220, 232))
        font = QFont()
        font.setPointSize(9)
        p.setFont(font)
        mid = 0.5 * (self._vmin + self._vmax)
        text_y = y0 + bar_h + 2
        text_h = 16
        p.drawText(QRectF(x0, text_y, w, text_h), Qt.AlignLeft | Qt.AlignVCenter, f"{self._vmin:.2f}m")
        p.drawText(QRectF(x0, text_y, w, text_h), Qt.AlignHCenter | Qt.AlignVCenter, f"{mid:.2f}m")
        p.drawText(QRectF(x0, text_y, w, text_h), Qt.AlignRight | Qt.AlignVCenter, f"{self._vmax:.2f}m")


class Terrain3DCanvas(QWidget):
    """纯 NumPy + QPainter 轻量交互式 3D 点云透视视图（不依赖 matplotlib Axes3D）。"""

    def __init__(self, parent: Optional[QWidget] = None):
        super().__init__(parent)
        self.setMinimumSize(640, 440)
        self._pts_xyz = np.empty((0, 3), dtype=np.float32)
        self._pts_rgb = np.empty((0, 3), dtype=np.uint8)
        self._pts_is_oh = np.empty((0,), dtype=bool)
        self._center = np.zeros(3, dtype=np.float32)
        self._extent = 10.0

        self._yaw = math.radians(-42.0)
        self._pitch = math.radians(34.0)
        self._dist = 24.0
        self._pan = QPointF(0.0, 0.0)
        self._z_scale = 3.0
        self._show_overhang = True

        self._drag_mode: Optional[str] = None
        self._last_pos = QPoint()

    def load_bundle(self, bundle: MapBundle) -> Tuple[int, int]:
        gz_ok = np.isfinite(bundle.ground_z)
        oh_ok = np.isfinite(bundle.overhang_min_z)

        gz_rc = np.argwhere(gz_ok)
        step = max(1, len(gz_rc) // 25000)
        gz_rc = gz_rc[::step]
        oh_rc = np.argwhere(oh_ok)

        xyz_parts: List[np.ndarray] = []
        rgb_parts: List[np.ndarray] = []
        oh_flags: List[np.ndarray] = []

        if len(gz_rc) > 0:
            ix = (bundle.nx - 1 - gz_rc[:, 0]).astype(np.float32)
            iy = gz_rc[:, 1].astype(np.float32)
            wx = (ix + 0.5) * np.float32(bundle.resolution) + np.float32(bundle.origin_x)
            wy = (iy + 0.5) * np.float32(bundle.resolution) + np.float32(bundle.origin_y)
            wz = bundle.ground_z[gz_rc[:, 0], gz_rc[:, 1]].astype(np.float32)
            xyz_parts.append(np.column_stack((wx, wy, wz)))

            vmin, vmax = bundle.ground_range()
            norm = np.clip((wz - np.float32(vmin)) / np.float32(max(1e-6, vmax - vmin)), 0.0, 1.0)
            rgb_parts.append(TURBO_RGB_LUT[(norm * 255.0).astype(np.uint8)])
            oh_flags.append(np.zeros(len(gz_rc), dtype=bool))

        if len(oh_rc) > 0:
            ix = (bundle.nx - 1 - oh_rc[:, 0]).astype(np.float32)
            iy = oh_rc[:, 1].astype(np.float32)
            wx = (ix + 0.5) * np.float32(bundle.resolution) + np.float32(bundle.origin_x)
            wy = (iy + 0.5) * np.float32(bundle.resolution) + np.float32(bundle.origin_y)
            wz = bundle.overhang_min_z[oh_rc[:, 0], oh_rc[:, 1]].astype(np.float32)
            xyz_parts.append(np.column_stack((wx, wy, wz)))
            oh_rgb = np.empty((len(oh_rc), 3), dtype=np.uint8)
            oh_rgb[:] = (255, 70, 235)
            rgb_parts.append(oh_rgb)
            oh_flags.append(np.ones(len(oh_rc), dtype=bool))

        if xyz_parts:
            self._pts_xyz = np.vstack(xyz_parts)
            self._pts_rgb = np.vstack(rgb_parts)
            self._pts_is_oh = np.concatenate(oh_flags)
            mins = self._pts_xyz.min(axis=0)
            maxs = self._pts_xyz.max(axis=0)
            self._center = 0.5 * (mins + maxs)
            self._extent = max(1.0, float(np.linalg.norm(maxs[:2] - mins[:2])))
        else:
            self._pts_xyz = np.empty((0, 3), dtype=np.float32)
            self._pts_rgb = np.empty((0, 3), dtype=np.uint8)
            self._pts_is_oh = np.empty((0,), dtype=bool)
            self._center = np.zeros(3, dtype=np.float32)
            self._extent = 10.0

        self.reset_camera()
        return len(gz_rc), len(oh_rc)

    def reset_camera(self) -> None:
        self._yaw = math.radians(-42.0)
        self._pitch = math.radians(34.0)
        self._dist = max(4.0, self._extent * 1.15)
        self._pan = QPointF(0.0, 0.0)
        self.update()

    def set_z_scale(self, scale: float) -> None:
        self._z_scale = max(0.2, float(scale))
        self.update()

    def set_show_overhang(self, show: bool) -> None:
        self._show_overhang = bool(show)
        self.update()

    def mousePressEvent(self, event) -> None:
        if event.button() == Qt.LeftButton:
            self._drag_mode = "orbit"
            self._last_pos = event.pos()
        elif event.button() in (Qt.RightButton, Qt.MiddleButton):
            self._drag_mode = "pan"
            self._last_pos = event.pos()

    def mouseMoveEvent(self, event) -> None:
        if self._drag_mode is None:
            return
        d = event.pos() - self._last_pos
        self._last_pos = event.pos()
        if self._drag_mode == "orbit":
            self._yaw += d.x() * 0.008
            self._pitch = max(math.radians(-85.0), min(math.radians(85.0), self._pitch + d.y() * 0.008))
        elif self._drag_mode == "pan":
            self._pan += QPointF(d.x(), d.y())
        self.update()

    def mouseReleaseEvent(self, _event) -> None:
        self._drag_mode = None

    def wheelEvent(self, event) -> None:
        delta = event.angleDelta().y()
        if delta == 0:
            return
        factor = 0.88 if delta > 0 else 1.14
        self._dist = max(1.5, min(self._extent * 6.0, self._dist * factor))
        self.update()

    def _project_points(self, pts: np.ndarray, w: int, h: int) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        rel = pts - self._center
        rel = rel.copy()
        rel[:, 2] *= np.float32(self._z_scale)

        cy, sy = math.cos(self._yaw), math.sin(self._yaw)
        cp, sp = math.cos(self._pitch), math.sin(self._pitch)

        x1 = cy * rel[:, 0] - sy * rel[:, 1]
        y1 = sy * rel[:, 0] + cy * rel[:, 1]
        z1 = rel[:, 2]

        # 相机看向原点，depth 越大越远
        y2 = cp * y1 - sp * z1
        z2 = sp * y1 + cp * z1
        depth = np.float32(self._dist) + y2

        focal = np.float32(min(w, h) * 0.95)
        safe_depth = np.maximum(depth, np.float32(0.2))
        sx = (x1 * focal / safe_depth) + np.float32(w * 0.5 + self._pan.x())
        sy_px = (-z2 * focal / safe_depth) + np.float32(h * 0.5 + self._pan.y())
        return sx, sy_px, depth

    def paintEvent(self, _event) -> None:
        w, h = max(1, self.width()), max(1, self.height())
        img_buf = np.full((h, w, 3), 24, dtype=np.uint8)

        if len(self._pts_xyz) > 0:
            if self._show_overhang:
                pts = self._pts_xyz
                cols = self._pts_rgb
                is_oh = self._pts_is_oh
            else:
                keep = ~self._pts_is_oh
                pts = self._pts_xyz[keep]
                cols = self._pts_rgb[keep]
                is_oh = self._pts_is_oh[keep]

            if len(pts) > 0:
                sx, sy_px, depth = self._project_points(pts, w, h)
                ix = np.rint(sx).astype(np.int32)
                iy = np.rint(sy_px).astype(np.int32)
                vis = (depth > 0.25) & (ix >= 1) & (ix < w - 1) & (iy >= 1) & (iy < h - 1)
                if np.any(vis):
                    ix = ix[vis]
                    iy = iy[vis]
                    d_vis = depth[vis]
                    c_vis = cols[vis]
                    oh_vis = is_oh[vis]
                    # 远到近画（Painter's order）
                    order = np.argsort(-d_vis)
                    ix = ix[order]
                    iy = iy[order]
                    c_vis = c_vis[order]
                    oh_vis = oh_vis[order]

                    # 地面点 2x2，悬空点 3x3（更醒目）
                    img_buf[iy, ix] = c_vis
                    img_buf[iy, ix + 1] = c_vis
                    img_buf[iy + 1, ix] = c_vis
                    img_buf[iy + 1, ix + 1] = c_vis
                    if np.any(oh_vis):
                        ox, oy, oc = ix[oh_vis], iy[oh_vis], c_vis[oh_vis]
                        for dy in (-1, 0, 1):
                            for dx in (-1, 0, 1):
                                img_buf[oy + dy, ox + dx] = oc

        p = QPainter(self)
        qimg = QImage(img_buf.data, w, h, w * 3, QImage.Format_RGB888)
        p.drawImage(0, 0, qimg)

        # 绘制中心参考三轴（X 红 / Y 绿 / Z 蓝）
        axis_len = max(0.5, self._extent * 0.12)
        axes = np.array(
            [
                self._center,
                self._center + np.array([axis_len, 0.0, 0.0], dtype=np.float32),
                self._center + np.array([0.0, axis_len, 0.0], dtype=np.float32),
                self._center + np.array([0.0, 0.0, axis_len / max(0.2, self._z_scale)], dtype=np.float32),
            ],
            dtype=np.float32,
        )
        ax_x, ax_y, ax_d = self._project_points(axes, w, h)
        if np.all(ax_d > 0.25):
            o_pt = QPointF(float(ax_x[0]), float(ax_y[0]))
            for idx, (label, color) in enumerate(
                [("X", QColor(255, 90, 90)), ("Y", QColor(90, 235, 110)), ("Z", QColor(90, 175, 255))],
                start=1,
            ):
                e_pt = QPointF(float(ax_x[idx]), float(ax_y[idx]))
                p.setPen(QPen(color, 2.0))
                p.drawLine(o_pt, e_pt)
                p.drawText(e_pt + QPointF(4, -4), label)

        p.setPen(QColor(185, 192, 208))
        p.drawText(10, 20, f"左键旋转 | 右键/中键平移 | 滚轮缩放 | Z 轴夸张: {self._z_scale:.1f}x")


class Terrain3DPreviewDialog(QDialog):
    """非阻塞 2.5D 交互预览窗口，可在 2D 编辑同时对照查看台阶、斜坡与悬空净空。"""

    def __init__(self, get_bundle_fn, parent: Optional[QWidget] = None):
        super().__init__(parent)
        self._get_bundle = get_bundle_fn
        self.setWindowTitle("2.5D 地形 3D 交互预览")
        self.resize(900, 620)

        lay = QVBoxLayout(self)
        bar = QHBoxLayout()
        bar.addWidget(QLabel("Z 轴缩放:"))
        self.sld_z = QSlider(Qt.Horizontal)
        self.sld_z.setRange(10, 100)
        self.sld_z.setValue(30)
        self.sld_z.setFixedWidth(160)
        self.lbl_z = QLabel("3.0x")
        bar.addWidget(self.sld_z)
        bar.addWidget(self.lbl_z)

        self.chk_oh = QCheckBox("显示悬空点 (品红)")
        self.chk_oh.setChecked(True)
        bar.addWidget(self.chk_oh)

        btn_refresh = QPushButton("刷新数据")
        btn_reset = QPushButton("重置视角")
        bar.addStretch(1)
        bar.addWidget(btn_refresh)
        bar.addWidget(btn_reset)
        lay.addLayout(bar)

        self.view3d = Terrain3DCanvas()
        lay.addWidget(self.view3d, 1)

        self.lbl_info = QLabel("")
        self.lbl_info.setStyleSheet("color: #aab2c4;")
        lay.addWidget(self.lbl_info)

        self.sld_z.valueChanged.connect(self._on_z_changed)
        self.chk_oh.toggled.connect(self.view3d.set_show_overhang)
        btn_refresh.clicked.connect(self.refresh_from_bundle)
        btn_reset.clicked.connect(self.view3d.reset_camera)

    def _on_z_changed(self, val: int) -> None:
        scale = val / 10.0
        self.lbl_z.setText(f"{scale:.1f}x")
        self.view3d.set_z_scale(scale)

    def refresh_from_bundle(self) -> None:
        bundle = self._get_bundle()
        if bundle is None:
            return
        n_gz, n_oh = self.view3d.load_bundle(bundle)
        self.setWindowTitle(f"2.5D 地形 3D 预览 — {bundle.terrain_path.name}")
        self.lbl_info.setText(f"已显示抽样地面点: {n_gz} | 悬空点: {n_oh} | 提示：2D 修改后点「刷新数据」即可同步")


class TerrainCanvas(QWidget):
    """像素级最近邻缩放画布：支持滚轮缩放、中键/空格平移、硬边笔刷/选区预览。"""

    hover_changed = pyqtSignal(int, int)  # (row, col)，越界发 (-1, -1)
    zoom_changed = pyqtSignal(float)
    stroke_started = pyqtSignal()
    brush_step = pyqtSignal(int, int, int, int, bool)  # r0, c0, r1, c1, is_right_erase
    rect_finished = pyqtSignal(int, int, int, int)
    poly_finished = pyqtSignal(list)
    flood_clicked = pyqtSignal(int, int)
    ramp_finished = pyqtSignal(int, int, int, int)
    eyedropper_clicked = pyqtSignal(int, int)

    def __init__(self, parent: Optional[QWidget] = None):
        super().__init__(parent)
        self.setMouseTracking(True)
        self.setFocusPolicy(Qt.StrongFocus)

        self._pixmap: Optional[QPixmap] = None
        self._rgba_ref: Optional[np.ndarray] = None  # 保持 QImage 底层内存存活
        self._img_h = 0
        self._img_w = 0

        self._zoom = 2.0
        self._pan = QPointF(20.0, 20.0)

        self._tool = TOOL_BRUSH
        self._brush_radius = 2
        self._brush_square = False

        self._space_down = False
        self._panning = False
        self._pan_last = QPoint()

        self._drawing = False
        self._draw_right_erase = False
        self._last_cell: Optional[Tuple[int, int]] = None
        self._drag_start: Optional[Tuple[int, int]] = None
        self._hover_cell: Optional[Tuple[int, int]] = None
        self._poly_pts: List[Tuple[int, int]] = []

    def set_tool(self, tool: str) -> None:
        self._tool = tool
        if tool != TOOL_POLY:
            self._poly_pts.clear()
        self._drawing = False
        self._drag_start = None
        self.update()

    def set_brush(self, radius: int, square: bool) -> None:
        self._brush_radius = max(0, int(radius))
        self._brush_square = bool(square)
        self.update()

    def set_image_rgba(self, rgba: np.ndarray) -> None:
        h, w, _ = rgba.shape
        self._rgba_ref = np.ascontiguousarray(rgba)
        qimg = QImage(self._rgba_ref.data, w, h, w * 4, QImage.Format_RGBA8888)
        self._pixmap = QPixmap.fromImage(qimg)
        self._img_h, self._img_w = h, w
        self.update()

    def fit_view(self) -> None:
        if self._img_w <= 0 or self._img_h <= 0:
            return
        vw = max(1, self.width() - 24)
        vh = max(1, self.height() - 24)
        self._zoom = max(0.25, min(40.0, min(vw / self._img_w, vh / self._img_h)))
        ox = (self.width() - self._img_w * self._zoom) * 0.5
        oy = (self.height() - self._img_h * self._zoom) * 0.5
        self._pan = QPointF(ox, oy)
        self.zoom_changed.emit(self._zoom)
        self.update()

    def cancel_active_tool(self) -> None:
        self._poly_pts.clear()
        self._drawing = False
        self._drag_start = None
        self.update()

    def finish_polygon(self) -> None:
        if self._tool == TOOL_POLY and len(self._poly_pts) >= 3:
            pts = list(self._poly_pts)
            self._poly_pts.clear()
            self.poly_finished.emit(pts)
            self.update()

    def _widget_to_cell(self, pos: QPointF) -> Tuple[int, int]:
        col = int(math.floor((pos.x() - self._pan.x()) / self._zoom))
        row = int(math.floor((pos.y() - self._pan.y()) / self._zoom))
        return row, col

    def _cell_center_widget(self, row: int, col: int) -> QPointF:
        return QPointF(self._pan.x() + (col + 0.5) * self._zoom, self._pan.y() + (row + 0.5) * self._zoom)

    def _in_bounds(self, row: int, col: int) -> bool:
        return 0 <= row < self._img_h and 0 <= col < self._img_w

    def wheelEvent(self, event) -> None:
        if self._pixmap is None:
            return
        delta = event.angleDelta().y()
        if delta == 0:
            return
        factor = 1.18 if delta > 0 else (1.0 / 1.18)
        old_zoom = self._zoom
        new_zoom = max(0.3, min(48.0, old_zoom * factor))
        cursor = QPointF(event.pos())
        # 以鼠标为中心缩放
        img_pt = (cursor - self._pan) / old_zoom
        self._zoom = new_zoom
        self._pan = cursor - img_pt * new_zoom
        self.zoom_changed.emit(self._zoom)
        self.update()

    def keyPressEvent(self, event) -> None:
        if event.key() == Qt.Key_Space:
            self._space_down = True
            self.setCursor(Qt.OpenHandCursor)
            return
        if event.key() in (Qt.Key_Return, Qt.Key_Enter):
            self.finish_polygon()
            return
        if event.key() == Qt.Key_Escape:
            self.cancel_active_tool()
            return
        super().keyPressEvent(event)

    def keyReleaseEvent(self, event) -> None:
        if event.key() == Qt.Key_Space:
            self._space_down = False
            if not self._panning:
                self.unsetCursor()
            return
        super().keyReleaseEvent(event)

    def mousePressEvent(self, event) -> None:
        if self._pixmap is None:
            return
        if event.button() == Qt.MiddleButton or (self._space_down and event.button() == Qt.LeftButton):
            self._panning = True
            self._pan_last = event.pos()
            self.setCursor(Qt.ClosedHandCursor)
            return

        row, col = self._widget_to_cell(QPointF(event.pos()))

        # 任意工具下 Alt + 左键 = 快捷吸管
        if event.button() == Qt.LeftButton and (event.modifiers() & Qt.AltModifier):
            if self._in_bounds(row, col):
                self.eyedropper_clicked.emit(row, col)
            return

        if self._tool == TOOL_POLY:
            if event.button() == Qt.LeftButton and self._in_bounds(row, col):
                self._poly_pts.append((row, col))
                self.update()
            elif event.button() == Qt.RightButton:
                self.finish_polygon()
            return

        if self._tool == TOOL_EYEDROPPER:
            if event.button() == Qt.LeftButton and self._in_bounds(row, col):
                self.eyedropper_clicked.emit(row, col)
            return

        if self._tool == TOOL_FLOOD:
            if event.button() == Qt.LeftButton and self._in_bounds(row, col):
                self.flood_clicked.emit(row, col)
            return

        if self._tool in (TOOL_RECT, TOOL_RAMP):
            if event.button() == Qt.LeftButton:
                r_clamped = max(0, min(self._img_h - 1, row))
                c_clamped = max(0, min(self._img_w - 1, col))
                self._drawing = True
                self._drag_start = (r_clamped, c_clamped)
                self._hover_cell = (r_clamped, c_clamped)
                self.update()
            elif event.button() == Qt.RightButton:
                self.cancel_active_tool()
            return

        # 画笔 / 橡皮 / 补洞刷：左键涂抹，右键快捷擦除
        if self._tool in (TOOL_BRUSH, TOOL_ERASER, TOOL_INPAINT) and event.button() in (
            Qt.LeftButton,
            Qt.RightButton,
        ):
            self._drawing = True
            self._draw_right_erase = (event.button() == Qt.RightButton) or (self._tool == TOOL_ERASER)
            self._last_cell = (row, col)
            self.stroke_started.emit()
            self.brush_step.emit(row, col, row, col, self._draw_right_erase)
            return

    def mouseDoubleClickEvent(self, event) -> None:
        if self._tool == TOOL_POLY and event.button() == Qt.LeftButton:
            self.finish_polygon()
            return
        super().mouseDoubleClickEvent(event)

    def mouseMoveEvent(self, event) -> None:
        if self._panning:
            delta = event.pos() - self._pan_last
            self._pan_last = event.pos()
            self._pan += QPointF(delta)
            self.update()
            return

        if self._pixmap is None:
            return
        row, col = self._widget_to_cell(QPointF(event.pos()))
        if self._in_bounds(row, col):
            self._hover_cell = (row, col)
            self.hover_changed.emit(row, col)
        else:
            self._hover_cell = None
            self.hover_changed.emit(-1, -1)

        if self._drawing and self._tool in (TOOL_BRUSH, TOOL_ERASER, TOOL_INPAINT):
            r0, c0 = self._last_cell if self._last_cell is not None else (row, col)
            self._last_cell = (row, col)
            self.brush_step.emit(r0, c0, row, col, self._draw_right_erase)
        else:
            self.update()

    def mouseReleaseEvent(self, event) -> None:
        if self._panning and event.button() in (Qt.MiddleButton, Qt.LeftButton):
            self._panning = False
            self.setCursor(Qt.OpenHandCursor if self._space_down else Qt.ArrowCursor)
            return

        if not self._drawing:
            return

        row, col = self._widget_to_cell(QPointF(event.pos()))
        r_clamped = max(0, min(self._img_h - 1, row))
        c_clamped = max(0, min(self._img_w - 1, col))

        if self._tool == TOOL_RECT and self._drag_start is not None:
            r0, c0 = self._drag_start
            self._drawing = False
            self._drag_start = None
            self.rect_finished.emit(r0, c0, r_clamped, c_clamped)
            self.update()
            return

        if self._tool == TOOL_RAMP and self._drag_start is not None:
            r0, c0 = self._drag_start
            self._drawing = False
            self._drag_start = None
            self.ramp_finished.emit(r0, c0, r_clamped, c_clamped)
            self.update()
            return

        self._drawing = False
        self._last_cell = None
        self.update()

    def paintEvent(self, _event) -> None:
        p = QPainter(self)
        p.fillRect(self.rect(), QColor(24, 25, 29))
        if self._pixmap is None:
            p.setPen(QColor(145, 150, 165))
            p.drawText(self.rect(), Qt.AlignCenter, "点击左上角「打开地图」加载 .pgm / .yaml / .terrain.bin")
            return

        # 最近邻像素清晰渲染（禁止 SmoothPixmapTransform）
        p.setRenderHint(QPainter.SmoothPixmapTransform, False)
        target = QRectF(self._pan.x(), self._pan.y(), self._img_w * self._zoom, self._img_h * self._zoom)
        p.drawPixmap(target, self._pixmap, QRectF(0, 0, self._img_w, self._img_h))

        # 地图外框
        p.setPen(QPen(QColor(95, 102, 120), 1))
        p.drawRect(target)

        # 高倍缩放下显示像素网格线
        if self._zoom >= 8.0:
            p.setPen(QPen(QColor(255, 255, 255, 38), 1))
            vis_c0 = max(0, int(math.floor(-self._pan.x() / self._zoom)))
            vis_c1 = min(self._img_w, int(math.ceil((self.width() - self._pan.x()) / self._zoom)))
            vis_r0 = max(0, int(math.floor(-self._pan.y() / self._zoom)))
            vis_r1 = min(self._img_h, int(math.ceil((self.height() - self._pan.y()) / self._zoom)))
            y_top = self._pan.y() + vis_r0 * self._zoom
            y_bot = self._pan.y() + vis_r1 * self._zoom
            for c in range(vis_c0, vis_c1 + 1):
                x = self._pan.x() + c * self._zoom
                p.drawLine(QPointF(x, y_top), QPointF(x, y_bot))
            x_left = self._pan.x() + vis_c0 * self._zoom
            x_right = self._pan.x() + vis_c1 * self._zoom
            for r in range(vis_r0, vis_r1 + 1):
                y = self._pan.y() + r * self._zoom
                p.drawLine(QPointF(x_left, y), QPointF(x_right, y))

        # 画笔轮廓预览
        if self._hover_cell is not None and self._tool in (TOOL_BRUSH, TOOL_ERASER, TOOL_INPAINT):
            hr, hc = self._hover_cell
            pen_color = QColor(255, 95, 95, 220) if self._tool == TOOL_ERASER else QColor(255, 255, 120, 220)
            p.setPen(QPen(pen_color, 1.5))
            d = (2 * self._brush_radius + 1) * self._zoom
            x = self._pan.x() + (hc - self._brush_radius) * self._zoom
            y = self._pan.y() + (hr - self._brush_radius) * self._zoom
            if self._brush_square or self._brush_radius == 0:
                p.drawRect(QRectF(x, y, d, d))
            else:
                p.drawEllipse(QRectF(x, y, d, d))

        # 矩形橡皮筋
        if self._drawing and self._tool == TOOL_RECT and self._drag_start is not None and self._hover_cell is not None:
            r0, c0 = self._drag_start
            r1, c1 = self._hover_cell
            ra, rb = min(r0, r1), max(r0, r1)
            ca, cb = min(c0, c1), max(c0, c1)
            p.setPen(QPen(QColor(80, 220, 255), 1.8, Qt.DashLine))
            p.drawRect(
                QRectF(
                    self._pan.x() + ca * self._zoom,
                    self._pan.y() + ra * self._zoom,
                    (cb - ca + 1) * self._zoom,
                    (rb - ra + 1) * self._zoom,
                )
            )

        # 斜坡预览线
        if self._drawing and self._tool == TOOL_RAMP and self._drag_start is not None and self._hover_cell is not None:
            p0 = self._cell_center_widget(*self._drag_start)
            p1 = self._cell_center_widget(*self._hover_cell)
            p.setPen(QPen(QColor(255, 200, 60), 2.0, Qt.DashLine))
            p.drawLine(p0, p1)
            p.setBrush(QColor(255, 200, 60))
            p.drawEllipse(p0, 4.0, 4.0)
            p.drawEllipse(p1, 4.0, 4.0)

        # 多边形顶点与连线预览
        if self._tool == TOOL_POLY and self._poly_pts:
            p.setPen(QPen(QColor(110, 255, 140), 1.8))
            pts_w = [self._cell_center_widget(r, c) for (r, c) in self._poly_pts]
            for i in range(len(pts_w) - 1):
                p.drawLine(pts_w[i], pts_w[i + 1])
            if self._hover_cell is not None:
                p.setPen(QPen(QColor(110, 255, 140, 170), 1.2, Qt.DashLine))
                p.drawLine(pts_w[-1], self._cell_center_widget(*self._hover_cell))
            p.setBrush(QColor(110, 255, 140))
            for pt in pts_w:
                p.drawEllipse(pt, 3.5, 3.5)


class TerrainEditorWindow(QMainWindow):
    """主窗口：左工具栏 + 中央画布 + 右侧三图层参数面板 + 底部探针状态栏。"""

    def __init__(self, initial_map: Optional[Path] = None):
        super().__init__()
        self.setWindowTitle("MA_2027 2.5D 地图可视化编辑器 (.pgm + .terrain.bin)")
        self.resize(1380, 860)

        self.bundle: Optional[MapBundle] = None
        self.undo_stack = UndoStack(max_steps=50)
        self.render_opts = RenderOptions()
        self.consistency: Optional[ConsistencyReport] = None
        self.active_layer = "ground"
        self.active_tool = TOOL_BRUSH
        self._preview_3d_dlg: Optional[Terrain3DPreviewDialog] = None

        self._build_toolbar()
        self._build_body()
        self._build_shortcuts()
        app = QApplication.instance()
        if app is not None:
            app.installEventFilter(self)

        self.status_bar = QStatusBar()
        self.setStatusBar(self.status_bar)
        self.status_bar.showMessage("就绪 | 提示：Alt+左键任意工具可快速吸取高度，中键/空格+左键平移，滚轮缩放")

        if initial_map is not None and initial_map.exists():
            self.load_map(initial_map)

    # ---------- UI 构建 ----------

    def _build_toolbar(self) -> None:
        tb = QToolBar("主操作")
        tb.setMovable(False)
        self.addToolBar(tb)

        def add_act(text: str, slot, shortcut: Optional[str] = None, tip: str = "") -> QAction:
            act = QAction(text, self)
            if shortcut:
                act.setShortcut(QKeySequence(shortcut))
            if tip:
                act.setToolTip(tip)
            act.triggered.connect(slot)
            tb.addAction(act)
            return act

        add_act("打开地图", self.on_open_dialog, "Ctrl+O", "打开 .pgm / .yaml / .terrain.bin")
        add_act("保存 (Ctrl+S)", self.on_save, "Ctrl+S", "原子写回 .pgm 与 .terrain.bin（首次保存自动留 .bak）")
        add_act("另存为", self.on_save_as, "Ctrl+Shift+S", "另存为新三件套 .pgm/.yaml/.terrain.bin")
        tb.addSeparator()
        self.act_undo = add_act("撤销", self.on_undo, "Ctrl+Z", "撤销上一步编辑")
        self.act_redo = add_act("重做", self.on_redo, "Ctrl+Y", "重做")
        tb.addSeparator()
        # 单键快捷键由 eventFilter 统一分发，避免在数值输入框打字时抢占 0/1/2/3 等按键
        add_act("适应窗口 (0)", self.on_fit_view, None, "快捷键: 0")
        add_act("一键补洞 (H)", self.on_auto_fill_holes, None, "快捷键: H — 为全部 FREE 且缺失 ground_z 的格做邻域中位数补洞")
        add_act("一致性体检 (C)", self.on_check_consistency, None, "快捷键: C — 检测 FREE 缺地面 / 悬空倒挂 / 低净空 / 墙体残余悬空")
        add_act("3D 预览 (V)", self.on_preview_3d, None, "快捷键: V — 打开交互式 2.5D 地面与悬空 3D 预览窗口")

    def _build_body(self) -> None:
        central = QWidget()
        root_lay = QHBoxLayout(central)
        root_lay.setContentsMargins(6, 6, 6, 6)
        root_lay.setSpacing(6)

        # ---- 左侧工具面板 ----
        left_box = QGroupBox("绘图工具")
        left_box.setFixedWidth(132)
        left_lay = QVBoxLayout(left_box)
        left_lay.setSpacing(6)

        self.tool_group = QButtonGroup(self)
        self.tool_buttons = {}
        tools = [
            (TOOL_BRUSH, "画笔 [B]"),
            (TOOL_ERASER, "橡皮擦 [E]"),
            (TOOL_RECT, "矩形填充 [R]"),
            (TOOL_POLY, "多边形 [P]"),
            (TOOL_FLOOD, "魔棒填充 [G]"),
            (TOOL_RAMP, "两点斜坡 [L]"),
            (TOOL_INPAINT, "补洞刷 [M]"),
            (TOOL_EYEDROPPER, "吸管 [I]"),
        ]
        for tid, label in tools:
            btn = QPushButton(label)
            btn.setCheckable(True)
            btn.clicked.connect(lambda _chk, t=tid: self.select_tool(t))
            self.tool_group.addButton(btn)
            self.tool_buttons[tid] = btn
            left_lay.addWidget(btn)
        self.tool_buttons[TOOL_BRUSH].setChecked(True)

        tip_lbl = QLabel(
            "操作提示:\n"
            "• 左键绘制\n"
            "• 右键快捷擦除\n"
            "• Alt+左键 吸管\n"
            "• 多边形: 右键/\n  双击/Enter闭合\n"
            "• [ / ] 调笔刷\n"
            "• 中键/空格平移\n"
            "• 滚轮缩放"
        )
        tip_lbl.setStyleSheet("color: #9ba3b4; font-size: 11px;")
        tip_lbl.setWordWrap(True)
        left_lay.addSpacing(8)
        left_lay.addWidget(tip_lbl)
        left_lay.addStretch(1)

        # ---- 中央画布 ----
        self.canvas = TerrainCanvas()
        self.canvas.hover_changed.connect(self.on_hover_cell)
        self.canvas.zoom_changed.connect(lambda _z: self._refresh_status_hint())
        self.canvas.stroke_started.connect(self.on_stroke_started)
        self.canvas.brush_step.connect(self.on_brush_step)
        self.canvas.rect_finished.connect(self.on_rect_finished)
        self.canvas.poly_finished.connect(self.on_poly_finished)
        self.canvas.flood_clicked.connect(self.on_flood_clicked)
        self.canvas.ramp_finished.connect(self.on_ramp_finished)
        self.canvas.eyedropper_clicked.connect(self.on_eyedropper_clicked)

        # ---- 右侧属性面板（可滚动） ----
        right_scroll = QScrollArea()
        right_scroll.setWidgetResizable(True)
        right_scroll.setFixedWidth(315)
        right_scroll.setFrameShape(QFrame.NoFrame)

        right_panel = QWidget()
        right_lay = QVBoxLayout(right_panel)
        right_lay.setContentsMargins(2, 0, 4, 0)
        right_lay.setSpacing(6)

        # 1. 当前编辑图层与画笔值
        grp_edit = QGroupBox("1. 当前编辑图层与数值")
        g1 = QVBoxLayout(grp_edit)

        self.rb_pgm = QRadioButton("PGM 2D 占据层 [1]")
        self.rb_ground = QRadioButton("ground_z 地面高度层 [2]")
        self.rb_overhang = QRadioButton("overhang_min_z 悬空下沿层 [3]")
        self.rb_ground.setChecked(True)
        self.rb_pgm.toggled.connect(lambda c: c and self.select_layer("pgm"))
        self.rb_ground.toggled.connect(lambda c: c and self.select_layer("ground"))
        self.rb_overhang.toggled.connect(lambda c: c and self.select_layer("overhang"))
        g1.addWidget(self.rb_pgm)
        g1.addWidget(self.rb_ground)
        g1.addWidget(self.rb_overhang)

        # PGM 选项
        row_pgm = QHBoxLayout()
        row_pgm.addWidget(QLabel("PGM 状态:"))
        self.cmb_pgm_val = QComboBox()
        self.cmb_pgm_val.addItem("FREE 可通行 (254)", PGM_FREE)
        self.cmb_pgm_val.addItem("OCCUPIED 障碍 (0)", PGM_OCCUPIED)
        self.cmb_pgm_val.addItem("UNKNOWN 未知 (205)", PGM_UNKNOWN)
        row_pgm.addWidget(self.cmb_pgm_val, 1)
        g1.addLayout(row_pgm)

        # ground_z 高度值
        row_gz = QHBoxLayout()
        row_gz.addWidget(QLabel("地面高度 (m):"))
        self.spn_ground_z = QDoubleSpinBox()
        self.spn_ground_z.setRange(-20.0, 20.0)
        self.spn_ground_z.setDecimals(3)
        self.spn_ground_z.setSingleStep(0.01)
        self.spn_ground_z.setValue(0.0)
        row_gz.addWidget(self.spn_ground_z, 1)
        g1.addLayout(row_gz)

        # overhang_min_z 高度值 + 相对/绝对模式
        self.chk_oh_relative = QCheckBox("悬空按相对地面写入 (ground_z + 净空)")
        self.chk_oh_relative.setChecked(True)
        g1.addWidget(self.chk_oh_relative)

        row_oh = QHBoxLayout()
        row_oh.addWidget(QLabel("悬空高度/净空 (m):"))
        self.spn_overhang_z = QDoubleSpinBox()
        self.spn_overhang_z.setRange(-20.0, 20.0)
        self.spn_overhang_z.setDecimals(3)
        self.spn_overhang_z.setSingleStep(0.01)
        self.spn_overhang_z.setValue(0.25)
        row_oh.addWidget(self.spn_overhang_z, 1)
        g1.addLayout(row_oh)

        right_lay.addWidget(grp_edit)

        # 2. 笔刷与工具参数
        grp_tool = QGroupBox("2. 工具参数（硬边无抗锯齿）")
        g2 = QVBoxLayout(grp_tool)

        row_rad = QHBoxLayout()
        row_rad.addWidget(QLabel("笔刷/斜坡半宽(格):"))
        self.spn_radius = QSpinBox()
        self.spn_radius.setRange(0, 40)
        self.spn_radius.setValue(2)
        self.spn_radius.valueChanged.connect(self._sync_canvas_brush)
        row_rad.addWidget(self.spn_radius)
        g2.addLayout(row_rad)

        self.chk_square = QCheckBox("方形笔刷（取消为圆形）")
        self.chk_square.toggled.connect(self._sync_canvas_brush)
        g2.addWidget(self.chk_square)

        self.chk_area_erase = QCheckBox("区域工具(矩形/多边形/魔棒)执行擦除置空")
        self.chk_area_erase.setToolTip("勾选后，矩形/多边形/魔棒将选区清空为 NaN / +inf / UNKNOWN")
        g2.addWidget(self.chk_area_erase)

        row_tol = QHBoxLayout()
        row_tol.addWidget(QLabel("魔棒高度容差 (m):"))
        self.spn_flood_tol = QDoubleSpinBox()
        self.spn_flood_tol.setRange(0.0, 5.0)
        self.spn_flood_tol.setDecimals(3)
        self.spn_flood_tol.setSingleStep(0.01)
        self.spn_flood_tol.setValue(0.03)
        row_tol.addWidget(self.spn_flood_tol)
        g2.addLayout(row_tol)

        self.chk_ramp_auto = QCheckBox("斜坡自动吸取起终点 ground_z")
        self.chk_ramp_auto.setChecked(True)
        g2.addWidget(self.chk_ramp_auto)

        row_ramp = QHBoxLayout()
        row_ramp.addWidget(QLabel("起点Z:"))
        self.spn_ramp_z0 = QDoubleSpinBox()
        self.spn_ramp_z0.setRange(-20.0, 20.0)
        self.spn_ramp_z0.setDecimals(3)
        self.spn_ramp_z0.setSingleStep(0.02)
        self.spn_ramp_z0.setValue(0.0)
        row_ramp.addWidget(self.spn_ramp_z0)
        row_ramp.addWidget(QLabel("终点Z:"))
        self.spn_ramp_z1 = QDoubleSpinBox()
        self.spn_ramp_z1.setRange(-20.0, 20.0)
        self.spn_ramp_z1.setDecimals(3)
        self.spn_ramp_z1.setSingleStep(0.02)
        self.spn_ramp_z1.setValue(0.20)
        row_ramp.addWidget(self.spn_ramp_z1)
        g2.addLayout(row_ramp)

        right_lay.addWidget(grp_tool)

        # 3. 联动保护
        grp_sync = QGroupBox("3. PGM ↔ Terrain 联动")
        g3 = QVBoxLayout(grp_sync)
        self.chk_sync_occ = QCheckBox("涂 OCCUPIED 时清空 ground_z/overhang")
        self.chk_sync_occ.setChecked(True)
        self.chk_sync_free = QCheckBox("涂 FREE 时自动邻域中位数补 ground_z")
        self.chk_sync_free.setChecked(True)
        self.chk_ground_only_free = QCheckBox("仅允许在 FREE 格上修改 ground_z")
        self.chk_ground_only_free.setChecked(False)
        g3.addWidget(self.chk_sync_occ)
        g3.addWidget(self.chk_sync_free)
        g3.addWidget(self.chk_ground_only_free)
        right_lay.addWidget(grp_sync)

        # 4. 图层显示与伪彩色标尺
        grp_view = QGroupBox("4. 图层显示与透明度")
        g4 = QVBoxLayout(grp_view)

        self.chk_show_pgm = QCheckBox("显示 PGM 底图")
        self.chk_show_pgm.setChecked(True)
        self.sld_pgm_alpha = self._make_alpha_slider(100)
        g4.addWidget(self.chk_show_pgm)
        g4.addWidget(self.sld_pgm_alpha)

        self.chk_show_ground = QCheckBox("显示 ground_z 高度伪彩色")
        self.chk_show_ground.setChecked(True)
        self.sld_ground_alpha = self._make_alpha_slider(72)
        g4.addWidget(self.chk_show_ground)
        g4.addWidget(self.sld_ground_alpha)

        self.colorbar = ColorbarWidget()
        g4.addWidget(self.colorbar)

        self.chk_contours = QCheckBox("叠加等高线（间隔 0.05m）")
        g4.addWidget(self.chk_contours)

        self.chk_auto_range = QCheckBox("色阶自动适配数据范围")
        self.chk_auto_range.setChecked(True)
        g4.addWidget(self.chk_auto_range)

        row_rng = QHBoxLayout()
        row_rng.addWidget(QLabel("Min:"))
        self.spn_vmin = QDoubleSpinBox()
        self.spn_vmin.setRange(-20.0, 20.0)
        self.spn_vmin.setDecimals(2)
        self.spn_vmin.setSingleStep(0.05)
        self.spn_vmin.setValue(-0.30)
        row_rng.addWidget(self.spn_vmin)
        row_rng.addWidget(QLabel("Max:"))
        self.spn_vmax = QDoubleSpinBox()
        self.spn_vmax.setRange(-20.0, 20.0)
        self.spn_vmax.setDecimals(2)
        self.spn_vmax.setSingleStep(0.05)
        self.spn_vmax.setValue(1.00)
        row_rng.addWidget(self.spn_vmax)
        g4.addLayout(row_rng)

        self.chk_show_oh = QCheckBox("显示 overhang_min_z 悬空层")
        self.chk_show_oh.setChecked(True)
        self.sld_oh_alpha = self._make_alpha_slider(80)
        g4.addWidget(self.chk_show_oh)
        g4.addWidget(self.sld_oh_alpha)

        self.chk_oh_clearance_view = QCheckBox("悬空切为净空视图（红<阈值 / 青>=阈值）")
        g4.addWidget(self.chk_oh_clearance_view)

        row_clr = QHBoxLayout()
        row_clr.addWidget(QLabel("净空阈值 (m):"))
        self.spn_min_clr = QDoubleSpinBox()
        self.spn_min_clr.setRange(0.05, 5.0)
        self.spn_min_clr.setDecimals(2)
        self.spn_min_clr.setSingleStep(0.02)
        self.spn_min_clr.setValue(0.24)
        row_clr.addWidget(self.spn_min_clr)
        g4.addLayout(row_clr)

        self.chk_show_consistency = QCheckBox("高亮显示一致性体检异常格")
        g4.addWidget(self.chk_show_consistency)

        for w_sig in (
            self.chk_show_pgm.toggled,
            self.chk_show_ground.toggled,
            self.chk_contours.toggled,
            self.chk_auto_range.toggled,
            self.chk_show_oh.toggled,
            self.chk_oh_clearance_view.toggled,
            self.chk_show_consistency.toggled,
            self.sld_pgm_alpha.valueChanged,
            self.sld_ground_alpha.valueChanged,
            self.sld_oh_alpha.valueChanged,
            self.spn_vmin.valueChanged,
            self.spn_vmax.valueChanged,
            self.spn_min_clr.valueChanged,
        ):
            w_sig.connect(self._on_view_option_changed)

        right_lay.addWidget(grp_view)
        right_lay.addStretch(1)
        right_scroll.setWidget(right_panel)

        root_lay.addWidget(left_box)
        root_lay.addWidget(self.canvas, 1)
        root_lay.addWidget(right_scroll)
        self.setCentralWidget(central)
        self._sync_canvas_brush()

    def _make_alpha_slider(self, init_pct: int) -> QSlider:
        s = QSlider(Qt.Horizontal)
        s.setRange(0, 100)
        s.setValue(init_pct)
        return s

    def _build_shortcuts(self) -> None:
        sc = QShortcut(QKeySequence("Ctrl+Shift+Z"), self)
        sc.activated.connect(self.on_redo)
        self._single_key_actions = {
            Qt.Key_B: lambda: self.select_tool(TOOL_BRUSH),
            Qt.Key_E: lambda: self.select_tool(TOOL_ERASER),
            Qt.Key_R: lambda: self.select_tool(TOOL_RECT),
            Qt.Key_P: lambda: self.select_tool(TOOL_POLY),
            Qt.Key_G: lambda: self.select_tool(TOOL_FLOOD),
            Qt.Key_L: lambda: self.select_tool(TOOL_RAMP),
            Qt.Key_M: lambda: self.select_tool(TOOL_INPAINT),
            Qt.Key_I: lambda: self.select_tool(TOOL_EYEDROPPER),
            Qt.Key_1: lambda: self.rb_pgm.setChecked(True),
            Qt.Key_2: lambda: self.rb_ground.setChecked(True),
            Qt.Key_3: lambda: self.rb_overhang.setChecked(True),
            Qt.Key_BracketLeft: lambda: self.spn_radius.setValue(max(0, self.spn_radius.value() - 1)),
            Qt.Key_BracketRight: lambda: self.spn_radius.setValue(min(40, self.spn_radius.value() + 1)),
            Qt.Key_0: self.on_fit_view,
            Qt.Key_H: self.on_auto_fill_holes,
            Qt.Key_C: self.on_check_consistency,
            Qt.Key_V: self.on_preview_3d,
        }

    def eventFilter(self, obj, event) -> bool:
        if event.type() == QEvent.KeyPress and self.isActiveWindow():
            fw = QApplication.focusWidget()
            mod = event.modifiers() & (Qt.ControlModifier | Qt.AltModifier | Qt.MetaModifier | Qt.ShiftModifier)
            if not isinstance(fw, (QAbstractSpinBox, QLineEdit)) and mod == Qt.NoModifier:
                fn = self._single_key_actions.get(event.key())
                if fn is not None:
                    fn()
                    return True
        return super().eventFilter(obj, event)

    # ---------- 加载 / 保存 ----------

    def load_map(self, path: Path) -> None:
        try:
            bundle = MapBundle.load(path)
        except Exception as e:
            QMessageBox.critical(self, "加载失败", f"无法加载地图:\n{e}")
            return

        self.bundle = bundle
        self.undo_stack.clear()
        self.consistency = None
        self.chk_show_consistency.setChecked(False)
        self._update_title()
        self.refresh_canvas()
        self.canvas.fit_view()
        msg = (
            f"已加载 {bundle.pgm_path.name} ({bundle.nx}x{bundle.ny}, res={bundle.resolution}m) | "
            f"伴随 .terrain.bin: {'已加载' if bundle.has_terrain_file else '不存在（已新建空白 2.5D 图层）'}"
        )
        self.status_bar.showMessage(msg)

    def on_open_dialog(self) -> None:
        if not self._confirm_discard_if_dirty():
            return
        start_dir = str(self.bundle.pgm_path.parent) if self.bundle else str(Path.cwd())
        fname, _ = QFileDialog.getOpenFileName(
            self,
            "打开 2.5D 地图（.pgm / .yaml / .terrain.bin）",
            start_dir,
            "地图文件 (*.pgm *.yaml *.yml *.terrain.bin);;所有文件 (*)",
        )
        if fname:
            self.load_map(Path(fname))

    def on_save(self) -> None:
        if self.bundle is None:
            return
        try:
            pgm_p, ter_p = self.bundle.save(make_backup=True, write_yaml=False)
        except Exception as e:
            QMessageBox.critical(self, "保存失败", str(e))
            return
        self._update_title()
        self.status_bar.showMessage(f"已原子保存: {pgm_p.name} + {ter_p.name}（首次修改已自动保留 .bak 备份）")

    def on_save_as(self) -> None:
        if self.bundle is None:
            return
        start_dir = str(self.bundle.pgm_path.parent)
        fname, _ = QFileDialog.getSaveFileName(
            self,
            "另存为新地图（自动同步写出 .pgm + .yaml + .terrain.bin）",
            start_dir,
            "PGM 地图 (*.pgm)",
        )
        if not fname:
            return
        if not any(fname.endswith(ext) for ext in (".pgm", ".yaml", ".yml", ".terrain.bin")):
            fname = fname + ".pgm"
        try:
            pgm_p, ter_p = self.bundle.save(target_stem_path=Path(fname), make_backup=True, write_yaml=True)
        except Exception as e:
            QMessageBox.critical(self, "另存失败", str(e))
            return
        self._update_title()
        self.status_bar.showMessage(f"已另存为: {pgm_p.name} + {ter_p.name} + .yaml")

    def _confirm_discard_if_dirty(self) -> bool:
        if self.bundle is None or not self.bundle.dirty:
            return True
        ret = QMessageBox.question(
            self,
            "未保存修改",
            "当前地图有未保存的修改，是否先保存再继续？",
            QMessageBox.Save | QMessageBox.Discard | QMessageBox.Cancel,
        )
        if ret == QMessageBox.Save:
            self.on_save()
            return not self.bundle.dirty
        return ret == QMessageBox.Discard

    def closeEvent(self, event) -> None:
        if self._confirm_discard_if_dirty():
            if self._preview_3d_dlg is not None:
                self._preview_3d_dlg.close()
            app = QApplication.instance()
            if app is not None:
                app.removeEventFilter(self)
            event.accept()
        else:
            event.ignore()

    # ---------- 工具 / 图层状态 ----------

    def select_tool(self, tool: str) -> None:
        self.active_tool = tool
        if tool in self.tool_buttons:
            self.tool_buttons[tool].setChecked(True)
        self.canvas.set_tool(tool)
        if tool == TOOL_RAMP:
            self.status_bar.showMessage("两点斜坡工具（作用于 ground_z）：左键从斜坡起点拖至终点")
        elif tool == TOOL_INPAINT:
            self.status_bar.showMessage("补洞刷（作用于 ground_z）：左键补 NaN 洞，按住 Shift+左键覆盖中位数去噪，右键擦为 NaN")

    def select_layer(self, layer: str) -> None:
        self.active_layer = layer

    def _sync_canvas_brush(self) -> None:
        self.canvas.set_brush(self.spn_radius.value(), self.chk_square.isChecked())

    def _on_view_option_changed(self) -> None:
        self.render_opts.show_pgm = self.chk_show_pgm.isChecked()
        self.render_opts.pgm_alpha = self.sld_pgm_alpha.value() / 100.0
        self.render_opts.show_ground = self.chk_show_ground.isChecked()
        self.render_opts.ground_alpha = self.sld_ground_alpha.value() / 100.0
        self.render_opts.show_contours = self.chk_contours.isChecked()
        self.render_opts.ground_auto_range = self.chk_auto_range.isChecked()
        self.render_opts.ground_vmin = self.spn_vmin.value()
        self.render_opts.ground_vmax = self.spn_vmax.value()
        self.render_opts.show_overhang = self.chk_show_oh.isChecked()
        self.render_opts.overhang_alpha = self.sld_oh_alpha.value() / 100.0
        self.render_opts.overhang_clearance_mode = self.chk_oh_clearance_view.isChecked()
        self.render_opts.min_clearance_m = self.spn_min_clr.value()
        self.render_opts.show_consistency = self.chk_show_consistency.isChecked()
        if self.render_opts.show_consistency and self.bundle is not None:
            self.consistency = self.bundle.check_consistency(self.render_opts.min_clearance_m)
        self.refresh_canvas()

    def refresh_canvas(self) -> None:
        if self.bundle is None:
            return
        if self.render_opts.show_consistency:
            self.consistency = self.bundle.check_consistency(self.render_opts.min_clearance_m)
        rgba, (vmin, vmax) = render_composite_rgba(self.bundle, self.render_opts, self.consistency)
        self.colorbar.set_range(vmin, vmax)
        self.canvas.set_image_rgba(rgba)
        self._update_title()

    def _update_title(self) -> None:
        if self.bundle is None:
            self.setWindowTitle("MA_2027 2.5D 地图可视化编辑器")
            return
        star = " *" if self.bundle.dirty else ""
        self.setWindowTitle(f"2.5D 地图编辑器 — {self.bundle.pgm_path.name}{star}")

    def _refresh_status_hint(self) -> None:
        if self.bundle is None:
            return
        self.status_bar.showMessage(f"缩放: {self.canvas._zoom * 100:.0f}%")

    # ---------- 画布交互回调 ----------

    def _edit_kwargs(self, erase: bool) -> dict:
        return {
            "pgm_value": int(self.cmb_pgm_val.currentData()),
            "height_value": (
                self.spn_overhang_z.value() if self.active_layer == "overhang" else self.spn_ground_z.value()
            ),
            "erase": erase,
            "overhang_relative": self.chk_oh_relative.isChecked(),
            "sync_occ_clear_terrain": self.chk_sync_occ.isChecked(),
            "sync_free_fill_ground": self.chk_sync_free.isChecked(),
            "restrict_ground_to_free": self.chk_ground_only_free.isChecked(),
        }

    def on_stroke_started(self) -> None:
        if self.bundle is not None:
            self.undo_stack.push(self.bundle.snapshot())

    def on_brush_step(self, r0: int, c0: int, r1: int, c1: int, is_erase: bool) -> None:
        if self.bundle is None:
            return
        pts = bresenham_line(r0, c0, r1, c1)
        m = brush_mask((self.bundle.nx, self.bundle.ny), pts, self.spn_radius.value(), self.chk_square.isChecked())
        if self.active_tool == TOOL_INPAINT:
            if is_erase:
                apply_mask_edit(self.bundle, m, "ground", **self._edit_kwargs(True))
            else:
                # 补洞刷：对选区内 NaN（或按住 Shift 覆盖去噪）做邻域中位数填充
                overwrite = bool(QApplication.keyboardModifiers() & Qt.ShiftModifier)
                interpolate_missing_ground(self.bundle, target_mask=m, max_radius=8, overwrite_existing=overwrite)
        else:
            apply_mask_edit(self.bundle, m, self.active_layer, **self._edit_kwargs(is_erase))
        self.refresh_canvas()

    def on_rect_finished(self, r0: int, c0: int, r1: int, c1: int) -> None:
        if self.bundle is None:
            return
        self.undo_stack.push(self.bundle.snapshot())
        m = rect_mask((self.bundle.nx, self.bundle.ny), r0, c0, r1, c1)
        erase = self.chk_area_erase.isChecked()
        changed = apply_mask_edit(self.bundle, m, self.active_layer, **self._edit_kwargs(erase))
        self.refresh_canvas()
        action = "擦除" if erase else "填充"
        self.status_bar.showMessage(f"矩形{action}完成：修改 {changed} 格")

    def on_poly_finished(self, pts: List[Tuple[int, int]]) -> None:
        if self.bundle is None:
            return
        self.undo_stack.push(self.bundle.snapshot())
        m = polygon_mask((self.bundle.nx, self.bundle.ny), pts)
        erase = self.chk_area_erase.isChecked()
        changed = apply_mask_edit(self.bundle, m, self.active_layer, **self._edit_kwargs(erase))
        self.refresh_canvas()
        action = "擦除" if erase else "填充"
        self.status_bar.showMessage(f"多边形{action}完成（{len(pts)} 顶点）：修改 {changed} 格")

    def on_flood_clicked(self, row: int, col: int) -> None:
        if self.bundle is None:
            return
        m = flood_fill_mask(self.bundle, self.active_layer, row, col, tol_m=self.spn_flood_tol.value(), connectivity=4)
        if not np.any(m):
            return
        self.undo_stack.push(self.bundle.snapshot())
        erase = self.chk_area_erase.isChecked()
        changed = apply_mask_edit(self.bundle, m, self.active_layer, **self._edit_kwargs(erase))
        self.refresh_canvas()
        action = "擦除" if erase else "填充"
        self.status_bar.showMessage(f"魔棒连通域{action}完成：修改 {changed} 格")

    def on_ramp_finished(self, r0: int, c0: int, r1: int, c1: int) -> None:
        if self.bundle is None:
            return
        z0 = self.spn_ramp_z0.value()
        z1 = self.spn_ramp_z1.value()
        if self.chk_ramp_auto.isChecked():
            g0 = float(self.bundle.ground_z[r0, c0])
            g1 = float(self.bundle.ground_z[r1, c1])
            if math.isfinite(g0):
                z0 = g0
                self.spn_ramp_z0.setValue(z0)
            if math.isfinite(g1):
                z1 = g1
                self.spn_ramp_z1.setValue(z1)
        self.undo_stack.push(self.bundle.snapshot())
        changed = apply_ramp_edit(
            self.bundle,
            r0,
            c0,
            r1,
            c1,
            z0,
            z1,
            half_width_cells=self.spn_radius.value(),
            restrict_ground_to_free=self.chk_ground_only_free.isChecked(),
        )
        self.refresh_canvas()
        self.status_bar.showMessage(f"斜坡插值完成：{z0:.3f}m -> {z1:.3f}m，修改 {changed} 格")

    def on_eyedropper_clicked(self, row: int, col: int) -> None:
        if self.bundle is None or not self.bundle.in_bounds(row, col):
            return
        gz = float(self.bundle.ground_z[row, col])
        oh = float(self.bundle.overhang_min_z[row, col])
        st = self.bundle.cell_state_at(row, col)

        if self.active_layer == "pgm":
            target = PGM_FREE if st == CELL_FREE else (PGM_OCCUPIED if st == CELL_OCCUPIED else PGM_UNKNOWN)
            idx = self.cmb_pgm_val.findData(target)
            if idx >= 0:
                self.cmb_pgm_val.setCurrentIndex(idx)
            self.status_bar.showMessage(f"吸管吸取 PGM 像素值: {target}")
        elif self.active_layer == "ground":
            if math.isfinite(gz):
                self.spn_ground_z.setValue(gz)
                self.status_bar.showMessage(f"吸管吸取 ground_z = {gz:.4f} m")
            else:
                self.status_bar.showMessage("该格 ground_z 为 NaN（无地面高度）")
        elif self.active_layer == "overhang":
            if math.isfinite(oh):
                if self.chk_oh_relative.isChecked() and math.isfinite(gz):
                    clr = oh - gz
                    self.spn_overhang_z.setValue(clr)
                    self.status_bar.showMessage(f"吸管吸取相对净空 = {clr:.4f} m（绝对 {oh:.4f} m）")
                else:
                    self.spn_overhang_z.setValue(oh)
                    self.status_bar.showMessage(f"吸管吸取绝对 overhang_min_z = {oh:.4f} m")
            else:
                self.status_bar.showMessage("该格无悬空（overhang_min_z = +inf）")

    def on_hover_cell(self, row: int, col: int) -> None:
        if self.bundle is None or not self.bundle.in_bounds(row, col):
            return
        ix, iy = self.bundle.row_col_to_grid(row, col)
        wx, wy = self.bundle.row_col_to_world(row, col)
        px = int(self.bundle.pgm[row, col])
        st = self.bundle.cell_state_at(row, col)
        st_name = "FREE" if st == CELL_FREE else ("OCC" if st == CELL_OCCUPIED else "UNK")
        gz = float(self.bundle.ground_z[row, col])
        oh = float(self.bundle.overhang_min_z[row, col])
        gz_s = f"{gz:.3f}m" if math.isfinite(gz) else "NaN"
        oh_s = f"{oh:.3f}m" if math.isfinite(oh) else "+inf"
        clr_s = f"{oh - gz:.3f}m" if (math.isfinite(gz) and math.isfinite(oh)) else "-"
        self.status_bar.showMessage(
            f"格(ix={ix}, iy={iy}) | 像素(row={row}, col={col}) | 世界({wx:.2f}, {wy:.2f})m | "
            f"PGM:{st_name}({px}) | ground_z:{gz_s} | overhang:{oh_s} | 净空:{clr_s} | 缩放:{self.canvas._zoom * 100:.0f}%"
        )

    # ---------- 顶部快捷功能 ----------

    def on_undo(self) -> None:
        if self.bundle is not None and self.undo_stack.undo(self.bundle):
            self.refresh_canvas()
            self.status_bar.showMessage("已撤销")

    def on_redo(self) -> None:
        if self.bundle is not None and self.undo_stack.redo(self.bundle):
            self.refresh_canvas()
            self.status_bar.showMessage("已重做")

    def on_fit_view(self) -> None:
        self.canvas.fit_view()

    def on_auto_fill_holes(self) -> None:
        if self.bundle is None:
            return
        self.undo_stack.push(self.bundle.snapshot())
        filled = interpolate_missing_ground(self.bundle, target_mask=None, max_radius=8, overwrite_existing=False)
        self.refresh_canvas()
        self.status_bar.showMessage(f"一键邻域中位数补洞完成：共填充 {filled} 个 FREE 缺失格")

    def on_check_consistency(self) -> None:
        if self.bundle is None:
            return
        report = self.bundle.check_consistency(self.spn_min_clr.value())
        self.consistency = report
        self.chk_show_consistency.setChecked(True)
        self.refresh_canvas()
        QMessageBox.information(
            self,
            "2.5D 一致性体检结果",
            report.summary_text(self.spn_min_clr.value())
            + "\n\n图例：金黄=FREE缺地面 | 亮红=悬空<=地面 | 橙红=低净空 | 紫=障碍残余悬空",
        )

    def on_preview_3d(self) -> None:
        if self.bundle is None:
            return
        if self._preview_3d_dlg is None:
            self._preview_3d_dlg = Terrain3DPreviewDialog(lambda: self.bundle, parent=self)
        self._preview_3d_dlg.refresh_from_bundle()
        self._preview_3d_dlg.show()
        self._preview_3d_dlg.raise_()
        self._preview_3d_dlg.activateWindow()


def main() -> int:
    app = QApplication(sys.argv)
    app.setStyleSheet(DARK_STYLESHEET)

    initial: Optional[Path] = None
    if len(sys.argv) > 1:
        initial = Path(sys.argv[1]).expanduser().resolve()
    else:
        default_map = _THIS_DIR.parents[2] / "map" / "rmuc2027.pgm"
        if default_map.exists():
            initial = default_map

    win = TerrainEditorWindow(initial_map=initial)
    win.show()
    return app.exec_()


if __name__ == "__main__":
    raise SystemExit(main())
