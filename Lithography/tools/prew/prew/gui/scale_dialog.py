"""Optional isotropic scale of the front-image canvas.

Alignment does not need this. One pixels-per-mm is valid when the reference
view is orthographic and the pixels are square (a scan, or a square-on photo).
An oblique photo has no single scale; this dialog does not remove perspective.
"""
from __future__ import annotations

import math

from PySide6.QtWidgets import (QDialog, QDialogButtonBox, QDoubleSpinBox, QFormLayout, QHBoxLayout,
                               QLabel, QMessageBox, QPushButton, QVBoxLayout)

from .. import registration as R
from ..models import Side
from ..project import Project, ProjectError
from .pick_view import PickView


class ScaleDialog(QDialog):
    def __init__(self, project: Project, parent=None):
        super().__init__(parent)
        self.project = project
        reg = project.registration
        if reg is None:
            raise ValueError("Register the images, or import an aligned pair, before setting a scale.")
        self.setWindowTitle("Physical scale (optional)")
        self.resize(980, 720)
        self.clicks: list[tuple[float, float]] = []

        note = QLabel(
            "This converts canvas pixels into millimetres. It does not move either image. "
            "One scale for both axes is right when the front view is square-on and the pixels are square: "
            "a flatbed scan, or a photo taken straight down. An oblique photo does not have one scale; "
            "this will not straighten perspective. "
            "Scanner pixels per mm = DPI ÷ 25.4.")
        note.setWordWrap(True)

        self._ready = reg.pixels_per_mm is not None
        self.ppmm = QDoubleSpinBox()
        self.ppmm.setRange(1e-4, 1e6)
        self.ppmm.setDecimals(4)
        self.ppmm.setValue(reg.pixels_per_mm if reg.pixels_per_mm else 1.0)
        self.xmin, self.ymin = QDoubleSpinBox(), QDoubleSpinBox()
        for s in (self.xmin, self.ymin):
            s.setRange(-1e6, 1e6)
            s.setDecimals(4)
            s.setSuffix(" mm")
        self.xmin.setValue(0.0 if reg.xmin is None else reg.xmin)
        self.ymin.setValue(0.0 if reg.ymin is None else reg.ymin)

        self.length = QDoubleSpinBox()
        self.length.setRange(1e-4, 1e6)
        self.length.setDecimals(4)
        self.length.setSuffix(" mm")
        self.length.setValue(10.0)
        self.distance_lbl = QLabel("Click the two ends of a known length on the front image.")
        self.distance_lbl.setWordWrap(True)
        use = QPushButton("Use this distance")
        use.clicked.connect(self._use_distance)
        self.size_lbl = QLabel()
        self.size_lbl.setWordWrap(True)

        self.view = PickView()
        fronts = project.repo.images(Side.FRONT)
        if fronts:
            # Clicks are canvas pixels. With the front as reference, aligned_path
            # is the raw front image; that image is the canvas.
            self.view.set_image(project.aligned_path(fronts[0]), False)
            self.view.picked.connect(self._picked)
        else:
            self.view.hide()

        form = QFormLayout()
        form.addRow("Pixels per mm", self.ppmm)
        form.addRow("Left edge", self.xmin)
        form.addRow("Bottom edge", self.ymin)
        origin = QLabel(
            "Origin is the bottom-left corner of the canvas unless you move it. "
            "+X is right, +Y is up. Distances do not use the origin; the cursor readout and stored coordinates do.")
        origin.setWordWrap(True)

        self.ppmm.valueChanged.connect(self._edited)
        self.xmin.valueChanged.connect(self._show_size)
        self.ymin.valueChanged.connect(self._show_size)

        bb = QDialogButtonBox(QDialogButtonBox.StandardButton.Cancel)
        bb.addButton("Apply scale", QDialogButtonBox.ButtonRole.AcceptRole)
        clear = bb.addButton("Remove scale", QDialogButtonBox.ButtonRole.ResetRole)
        bb.accepted.connect(self._apply)
        bb.rejected.connect(self.reject)
        clear.clicked.connect(self._clear)

        lay = QVBoxLayout(self)
        lay.addWidget(note)
        lay.addWidget(self.view, 1)
        lay.addWidget(self.distance_lbl)
        dist = QHBoxLayout()
        dist.addWidget(QLabel("True length"))
        dist.addWidget(self.length)
        dist.addWidget(use)
        lay.addLayout(dist)
        lay.addLayout(form)
        lay.addWidget(origin)
        lay.addWidget(self.size_lbl)
        lay.addWidget(bb)
        self._show_size()

    def _picked(self, x: float, y: float) -> None:
        reg = self.project.registration
        if not (0 <= x <= reg.width and 0 <= y <= reg.height):
            self.distance_lbl.setText("Click on the front image.")
            return
        if len(self.clicks) >= 2:
            self.clicks.clear()
        self.clicks.append((x, y))
        color = "#ffeb3b"
        self.view.set_marks([(px, py, str(i + 1), color) for i, (px, py) in enumerate(self.clicks)])
        self._show_distance()

    def _pixel_distance(self) -> float | None:
        if len(self.clicks) < 2:
            return None
        (x0, y0), (x1, y1) = self.clicks
        return math.hypot(x1 - x0, y1 - y0)

    def _show_distance(self) -> None:
        d = self._pixel_distance()
        if d is None:
            self.distance_lbl.setText("Click the two ends of a known length on the front image.")
            return
        self.distance_lbl.setText(f"Pixel distance: {d:.3f} px. Enter the true length and use it, or type pixels per mm.")

    def _use_distance(self) -> None:
        d = self._pixel_distance()
        if d is None:
            self.distance_lbl.setText("Click two points on the front image first.")
            return
        try:
            self.ppmm.setValue(R.pixels_per_mm_from_length(d, self.length.value()))
        except R.RegistrationError as e:
            QMessageBox.warning(self, "Scale", str(e))
            return
        self._ready = True
        self._show_size()

    def _edited(self) -> None:
        self._ready = True
        self._show_size()

    def _show_size(self) -> None:
        if not self._ready:
            self.size_lbl.setText("No scale yet. Type pixels per mm, or click two points of known length.")
            return
        reg = self.project.registration
        ppmm = self.ppmm.value()
        self.size_lbl.setText(
            f"At {ppmm:.4f} px/mm the canvas is {reg.width / ppmm:.3f} × {reg.height / ppmm:.3f} mm.")

    def _apply(self) -> None:
        if not self._ready:
            QMessageBox.information(self, "Scale", "Type pixels per mm, or calibrate from a known length, first.")
            return
        try:
            self.project.set_scale(self.ppmm.value(), self.xmin.value(), self.ymin.value())
        except (ProjectError, R.RegistrationError) as e:
            QMessageBox.warning(self, "Scale", str(e))
            return
        self.accept()

    def _clear(self) -> None:
        try:
            self.project.clear_scale()
        except ProjectError as e:
            QMessageBox.warning(self, "Scale", str(e))
            return
        self.accept()
