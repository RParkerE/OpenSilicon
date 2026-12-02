"""Zoom/pan image view. A press-release without movement is a pick."""
from __future__ import annotations

from PySide6.QtCore import QPointF, Qt, Signal
from PySide6.QtGui import QBrush, QColor, QImage, QPainter, QPen, QPixmap
from PySide6.QtWidgets import QGraphicsEllipseItem, QGraphicsScene, QGraphicsSimpleTextItem, QGraphicsView

CLICK_SLOP_PX = 4


class PickView(QGraphicsView):
    picked = Signal(float, float)

    def __init__(self):
        super().__init__()
        self.sc, self.width_px = QGraphicsScene(self), 0
        self.setScene(self.sc)
        self.setDragMode(QGraphicsView.DragMode.ScrollHandDrag)
        self.setTransformationAnchor(QGraphicsView.ViewportAnchor.AnchorUnderMouse)
        self.setRenderHint(QPainter.RenderHint.Antialiasing)
        self._press = QPointF()
        self._marks: list = []

    def set_image(self, path, mirror: bool) -> None:
        img = QImage(str(path))
        self.width_px = img.width()
        if mirror:
            img = img.flipped(Qt.Orientation.Horizontal) if hasattr(img, "flipped") else img.mirrored(True, False)
        self.sc.clear()
        self._marks.clear()
        self.sc.addPixmap(QPixmap.fromImage(img))
        self.sc.setSceneRect(self.sc.itemsBoundingRect())
        self.fitInView(self.sc.sceneRect(), Qt.AspectRatioMode.KeepAspectRatio)

    def set_marks(self, marks: list[tuple[float, float, str, str]]) -> None:
        for m in self._marks:
            self.sc.removeItem(m)
        self._marks.clear()
        for x, y, text, color in marks:
            d = QGraphicsEllipseItem(-5, -5, 10, 10)
            d.setFlag(d.GraphicsItemFlag.ItemIgnoresTransformations)
            d.setPen(QPen(QColor(color), 2))
            d.setBrush(QBrush(Qt.BrushStyle.NoBrush))
            d.setPos(x, y)
            t = QGraphicsSimpleTextItem(text, d)
            t.setBrush(QBrush(QColor("#ffeb3b")))
            t.setPos(7, -16)
            self.sc.addItem(d)
            self._marks.append(d)

    def wheelEvent(self, e):
        f = 1.2 if e.angleDelta().y() > 0 else 1 / 1.2
        self.scale(f, f)

    def mousePressEvent(self, e):
        self._press = e.position()
        super().mousePressEvent(e)

    def _scene_pos(self, viewport_pos: QPointF) -> QPointF:
        inv, ok = self.viewportTransform().inverted()
        return inv.map(viewport_pos) if ok else self.mapToScene(viewport_pos.toPoint())

    def mouseReleaseEvent(self, e):
        super().mouseReleaseEvent(e)
        if e.button() == Qt.MouseButton.LeftButton and (e.position() - self._press).manhattanLength() < CLICK_SLOP_PX:
            p = self._scene_pos(e.position())
            self.picked.emit(p.x(), p.y())
