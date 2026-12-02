"""Pick matching points and warp the back image onto the front.

No millimetre entry here. A homography is fixed by pixel correspondences.
Scale is a separate, optional step (see scale_dialog.py).
"""
from __future__ import annotations

import math

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (QApplication, QCheckBox, QDialog, QDialogButtonBox, QHBoxLayout,
                               QLabel, QMessageBox, QPushButton, QSplitter, QTableWidget,
                               QTableWidgetItem, QVBoxLayout, QWidget)

from .. import extraction as X
from .. import imaging
from .. import registration as R
from ..models import ControlPoint, Side
from ..project import Project
from .pick_view import PickView


class RegistrationDialog(QDialog):
    HEADERS = ["On", "#", "Front x", "Front y", "Back x", "Back y", "Residual px", "LOO px"]

    def __init__(self, project: Project, parent=None):
        super().__init__(parent)
        self.project = project
        self.setWindowTitle("Register back onto front")
        self.resize(1400, 900)
        fi, bi = project.repo.images(Side.FRONT), project.repo.images(Side.BACK)
        if not fi or not bi:
            raise ValueError("Import at least one front and one back image first.")
        self.f_img, self.b_img = fi[0], bi[0]
        self.points = project.repo.control_points()
        self.stage, self.pending = "front", None

        self.front, self.back = PickView(), PickView()
        self.mirror = QCheckBox(
            "Show the back mirrored left-right. View only — the fit uses the raw pixels you click, "
            "and a flip of the board is already part of that homography.")
        reg = project.registration
        self.mirror.setChecked(reg.mirror_back if reg and reg.method == "homography" else True)
        self.mirror.toggled.connect(self._reload_images)
        self.front.picked.connect(self._pick_front)
        self.back.picked.connect(self._pick_back)

        self.status = QLabel(
            "Manual: click a landmark on FRONT, then the same physical spot on BACK — "
            "or use Auto-Find below to seed points automatically, then review LOO error."
        )
        self.status.setWordWrap(True)
        self.summary = QLabel()
        self.summary.setWordWrap(True)
        self.table = QTableWidget(0, len(self.HEADERS))
        self.table.setHorizontalHeaderLabels(self.HEADERS)
        self.table.itemChanged.connect(self._table_edited)

        auto_row = QHBoxLayout()
        b_auto_kp = QPushButton("Auto-Find Points (Keypoints)")
        b_auto_kp.setToolTip("Automatically match corners/features across front and back using AKAZE/ORB + RANSAC")
        b_auto_kp.clicked.connect(lambda: self._run_auto("keypoints"))
        b_auto_via = QPushButton("Auto-Find Points (Through-Hole Vias)")
        b_auto_via.setToolTip("Detect through-hole vias on both sides and align via constellations using RANSAC")
        b_auto_via.clicked.connect(lambda: self._run_auto("vias"))
        auto_row.addWidget(b_auto_kp)
        auto_row.addWidget(b_auto_via)
        auto_row.addStretch(1)

        undo, clear = QPushButton("Undo last"), QPushButton("Clear all")
        undo.clicked.connect(self._undo)
        clear.clicked.connect(self._clear)
        right = QVBoxLayout()
        right.addWidget(QLabel("Pairs (uncheck a bad click to leave it out of the fit)"))
        right.addWidget(self.table, 1)
        row = QHBoxLayout()
        row.addWidget(undo)
        row.addWidget(clear)
        right.addLayout(row)
        right.addWidget(self.summary)
        side = QWidget()
        side.setLayout(right)
        side.setMaximumWidth(520)
        views = QSplitter()
        views.addWidget(self._pane(self.front, "FRONT — reference, not resampled"))
        views.addWidget(self._pane(self.back, "BACK — warped onto the front"))
        top = QHBoxLayout()
        top.addWidget(views, 1)
        top.addWidget(side)
        bb = QDialogButtonBox(QDialogButtonBox.StandardButton.Cancel)
        self.apply_btn = bb.addButton("Apply registration", QDialogButtonBox.ButtonRole.AcceptRole)
        bb.accepted.connect(self._apply)
        bb.rejected.connect(self.reject)
        lay = QVBoxLayout(self)
        lay.addWidget(self.status)
        lay.addLayout(auto_row)
        lay.addWidget(self.mirror)
        lay.addLayout(top, 1)
        lay.addWidget(bb)
        self._reload_images()

    def _run_auto(self, mode: str) -> None:
        QApplication.setOverrideCursor(Qt.CursorShape.WaitCursor)
        try:
            f_arr = imaging.load_rgba(self.project.image_path(self.f_img))
            b_arr = imaging.load_rgba(self.project.image_path(self.b_img))
            if mode == "vias":
                cfg = X.ExtractionConfig()
                fv = [(v.x_px, v.y_px) for v in X.detect_vias(f_arr, Side.FRONT, cfg)]
                bv = [(v.x_px, v.y_px) for v in X.detect_vias(b_arr, Side.BACK, cfg)]
                rep = R.auto_align_vias(
                    fv, bv,
                    (self.f_img.width, self.f_img.height),
                    (self.b_img.width, self.b_img.height),
                    mirror_back=self.mirror.isChecked(),
                )
            else:
                rep = R.auto_align_images(f_arr, b_arr, mirror_back=None)
        except (R.RegistrationError, ValueError, OSError) as e:
            QApplication.restoreOverrideCursor()
            QMessageBox.warning(self, "Auto-Find Points", str(e))
            return
        finally:
            QApplication.restoreOverrideCursor()

        self.points = list(rep.control_points)
        self.pending, self.stage = None, "front"
        self.mirror.blockSignals(True)
        self.mirror.setChecked(rep.mirror_back)
        self.mirror.blockSignals(False)
        self.status.setText(
            f"Auto-Find ({rep.method}): {rep.inlier_count} RANSAC inliers -> "
            f"{len(self.points)} spread pairs loaded. Review LOO error or uncheck outliers, then click Apply."
        )
        self._reload_images()

    @staticmethod
    def _pane(view: PickView, caption: str) -> QWidget:
        w = QWidget()
        box = QVBoxLayout(w)
        box.setContentsMargins(0, 0, 0, 0)
        box.addWidget(QLabel(caption))
        box.addWidget(view, 1)
        return w

    def _reload_images(self) -> None:
        self.front.set_image(self.project.image_path(self.f_img), False)
        self.back.set_image(self.project.image_path(self.b_img), self.mirror.isChecked())
        self._redraw()

    def _bx(self, raw_x: float) -> float:
        """Raw back x ↔ displayed x. The mirror is its own inverse."""
        return self.b_img.width - raw_x if self.mirror.isChecked() else raw_x

    def _on_image(self, x: float, y: float, width: int, height: int) -> bool:
        return 0 <= x <= width and 0 <= y <= height

    def _redraw(self) -> None:
        fm = [(p.front_x, p.front_y, str(i + 1), "#ff5252" if p.enabled else "#777777")
              for i, p in enumerate(self.points)]
        bm = [(self._bx(p.back_x), p.back_y, str(i + 1), "#ff5252" if p.enabled else "#777777")
              for i, p in enumerate(self.points)]
        if self.pending:
            fm.append((*self.pending, "?", "#ffeb3b"))
        self.front.set_marks(fm)
        self.back.set_marks(bm)
        self._refit()

    def _pick_front(self, x, y):
        if not self._on_image(x, y, self.f_img.width, self.f_img.height):
            self.status.setText("Click on the front image.")
            return
        if self.stage != "front":
            self.status.setText("Now click the same physical point on the BACK.")
            return
        self.pending, self.stage = (x, y), "back"
        self.status.setText("Now click the same physical point on the BACK.")
        self._redraw()

    def _pick_back(self, x, y):
        if not self._on_image(x, y, self.b_img.width, self.b_img.height):
            self.status.setText("Click on the back image.")
            return
        if self.stage != "back":
            self.status.setText("Click the FRONT point first.")
            return
        self.points.append(ControlPoint(None, *self.pending, self._bx(x), y))
        self.pending, self.stage = None, "front"
        self.status.setText(
            f"{len(self.points)} pairs. Four determine a homography; six or more let you check it.")
        self._redraw()

    def _undo(self):
        if self.pending:
            self.pending, self.stage = None, "front"
        elif self.points:
            self.points.pop()
        self._redraw()

    def _clear(self):
        self.points.clear()
        self.pending, self.stage = None, "front"
        self._redraw()

    def _table_edited(self, item: QTableWidgetItem) -> None:
        if item.column() != 0:
            return
        self.points[item.row()].enabled = item.checkState() == Qt.CheckState.Checked
        self._redraw()

    def _refit(self) -> None:
        enabled = [p for p in self.points if p.enabled]
        fit = None
        msg = (f"{len(enabled)} enabled pair(s). A homography needs at least {R.MIN_POINTS} "
               "(6 or more if you want a real accuracy check).")
        if len(enabled) >= R.MIN_POINTS:
            fpx = [[p.front_x, p.front_y] for p in enabled]
            bpx = [[p.back_x, p.back_y] for p in enabled]
            try:
                fit = R.fit_back_to_front(fpx, bpx)
                msg = "\n".join([
                    f"Correspondence error in front pixels: RMS {fit.rms_px:.3f}, max {fit.max_px:.3f}.",
                    *R.correspondence_warnings(fit, fpx, bpx),
                    f"Canvas is the front image ({self.f_img.width}×{self.f_img.height} px). "
                    "The front is not resampled. The back is warped onto it; "
                    "anything that falls outside the front frame is clipped.",
                ])
            except R.RegistrationError as e:
                msg = f"⚠ {e}"
        self.summary.setText(msg)
        self._fill_table(fit, enabled)
        self.apply_btn.setEnabled(fit is not None)

    def _fill_table(self, fit, enabled) -> None:
        idx = {id(p): k for k, p in enumerate(enabled)}
        self.table.blockSignals(True)
        self.table.setRowCount(len(self.points))
        for i, p in enumerate(self.points):
            chk = QTableWidgetItem()
            chk.setFlags(Qt.ItemFlag.ItemIsUserCheckable | Qt.ItemFlag.ItemIsEnabled)
            chk.setCheckState(Qt.CheckState.Checked if p.enabled else Qt.CheckState.Unchecked)
            vals = [f"{p.front_x:.1f}", f"{p.front_y:.1f}", f"{p.back_x:.1f}", f"{p.back_y:.1f}"]
            if fit is not None and p.enabled:
                k = idx[id(p)]
                vals.append(f"{fit.residuals_px[k]:.3f}")
                loo = None if fit.loo_px is None else float(fit.loo_px[k])
                vals.append("—" if loo is None or not math.isfinite(loo) else f"{loo:.3f}")
            else:
                vals.extend(("—", "—"))
            cells = [chk, QTableWidgetItem(str(i + 1)), *(QTableWidgetItem(v) for v in vals)]
            for c, it in enumerate(cells):
                if c != 0:
                    it.setFlags(Qt.ItemFlag.ItemIsEnabled)
                self.table.setItem(i, c, it)
        self.table.blockSignals(False)
        self.table.resizeColumnsToContents()

    def _apply(self) -> None:
        try:
            res = R.register(self.points, (self.f_img.width, self.f_img.height),
                             (self.b_img.width, self.b_img.height), self.mirror.isChecked())
        except R.RegistrationError as e:
            QMessageBox.warning(self, "Cannot register", str(e))
            return
        old = self.project.registration
        if old and self.project.has_annotations() and not R.same_canvas(old, res.registration):
            if QMessageBox.question(
                    self, "Annotations stay where they are",
                    "These annotations were placed on a different canvas. "
                    "They keep their pixel positions, so they may no longer sit on the board. Continue?"
            ) != QMessageBox.StandardButton.Yes:
                return
        self.project.apply_registration(res.registration, self.points)
        self.accept()
