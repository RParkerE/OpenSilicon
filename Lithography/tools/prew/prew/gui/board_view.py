"""Single registered canvas: image layers (opacity/blend/wipe) + annotation overlay."""
from __future__ import annotations

import math
from pathlib import Path as FsPath

from PySide6.QtCore import QPointF, QRectF, Qt, Signal
from PySide6.QtGui import QBrush, QColor, QPainter, QPainterPath, QPen, QPixmap
from PySide6.QtWidgets import (QGraphicsEllipseItem, QGraphicsItem, QGraphicsPathItem,
                               QGraphicsPixmapItem, QGraphicsRectItem, QGraphicsScene,
                               QGraphicsSimpleTextItem, QGraphicsView)

from ..models import Confidence, Net, Node, NodeType, Path, Side
from ..geometry import hit_test_paths

BLEND_MODES = {
    "Normal": QPainter.CompositionMode.CompositionMode_SourceOver,
    "Multiply": QPainter.CompositionMode.CompositionMode_Multiply,
    "Screen": QPainter.CompositionMode.CompositionMode_Screen,
    "Difference": QPainter.CompositionMode.CompositionMode_Difference,
    "Lighten": QPainter.CompositionMode.CompositionMode_Lighten,
}
_PEN_STYLE = {
    Confidence.CONFIRMED: Qt.PenStyle.SolidLine, Confidence.LIKELY: Qt.PenStyle.DashLine,
    Confidence.POSSIBLE: Qt.PenStyle.DotLine, Confidence.UNKNOWN: Qt.PenStyle.DashDotLine,
    Confidence.REJECTED: Qt.PenStyle.DashLine,
}
_TYPE_COLOR = {NodeType.VIA: "#00e676", NodeType.THROUGH_HOLE: "#00e676",
               NodeType.MOUNTING_HOLE: "#b0bec5", NodeType.JUNCTION: "#ffffff"}
DEFAULT_NODE_COLOR = "#40c4ff"
DEFAULT_PATH_COLOR = "#ffcc00"
_NODE_RADIUS_PX = 5.5
_TRACE_WIDTH_PX = 3.0
_TRACE_HIGHLIGHT_WIDTH_PX = 6.0
_OTHER_SIDE_OPACITY = 0.30
_REJECTED_OPACITY = 0.35
_ZOOM_FACTOR = 1.15
_LABEL_BG_COLOR = QColor(16, 18, 22, 200)


def _node_symbol_path(node_type: NodeType, r: float = _NODE_RADIUS_PX) -> QPainterPath:
    """Distinct on-screen marker geometry per PCB feature class."""
    path = QPainterPath()
    if node_type in (NodeType.VIA, NodeType.THROUGH_HOLE):
        path.addEllipse(QPointF(0, 0), r + 1.0, r + 1.0)
        path.addEllipse(QPointF(0, 0), r * 0.45, r * 0.45)
        path.setFillRule(Qt.FillRule.OddEvenFill)
    elif node_type is NodeType.TESTPOINT:
        path.moveTo(0, -(r + 1.0))
        path.lineTo(r + 1.0, 0)
        path.lineTo(0, r + 1.0)
        path.lineTo(-(r + 1.0), 0)
        path.closeSubpath()
    elif node_type is NodeType.MOUNTING_HOLE:
        path.addEllipse(QPointF(0, 0), r + 1.5, r + 1.5)
        arm = r + 4.0
        path.moveTo(-arm, 0); path.lineTo(arm, 0)
        path.moveTo(0, -arm); path.lineTo(0, arm)
    elif node_type is NodeType.JUNCTION:
        path.addEllipse(QPointF(0, 0), r * 0.6, r * 0.6)
    else:
        # PIN / PAD / CONNECTOR_PIN / COMPONENT_PIN
        path.addRect(QRectF(-r, -r, 2 * r, 2 * r))
    return path


class LayerItem(QGraphicsPixmapItem):
    """Image layer with blend mode and optional wipe (reveal only left `wipe` fraction)."""

    def __init__(self, pix: QPixmap, side: Side):
        super().__init__(pix)
        self.side = side
        self.wipe: float | None = None
        self.mode = BLEND_MODES["Normal"]
        self.setTransformationMode(Qt.TransformationMode.SmoothTransformation)

    def paint(self, painter, option, widget=None):
        painter.save()
        if self.wipe is not None:
            r = self.boundingRect()
            painter.setClipRect(QRectF(r.x(), r.y(), r.width() * self.wipe, r.height()))
        painter.setCompositionMode(self.mode)
        super().paint(painter, option, widget)
        painter.restore()


class NodeItem(QGraphicsPathItem):
    """Constant on-screen size hardware symbol; drag (select mode) emits node_moved on release."""

    def __init__(self, node: Node, color: str, view: "BoardView", net_name: str = ""):
        super().__init__(_node_symbol_path(node.type))
        self.node_id, self._view, self._moved = node.id, view, False
        self.setPos(node.x_px, node.y_px)
        self.setFlags(QGraphicsItem.GraphicsItemFlag.ItemIgnoresTransformations
                      | QGraphicsItem.GraphicsItemFlag.ItemIsSelectable
                      | QGraphicsItem.GraphicsItemFlag.ItemSendsGeometryChanges)
        fill = Qt.BrushStyle.NoBrush if node.type is NodeType.MOUNTING_HOLE else QBrush(QColor(color))
        self.setBrush(fill)
        outline = "#ffffff" if node.confidence is Confidence.CONFIRMED else "#101010"
        self.setPen(QPen(QColor(outline), 1.6, _PEN_STYLE[node.confidence]))
        self.setZValue(8)
        self.setData(0, "annotation")
        caption = node.label or ""
        if net_name:
            caption = f"{caption} ({net_name})" if caption else net_name
        if caption:
            t = QGraphicsSimpleTextItem(caption, self)
            t.setBrush(QBrush(QColor(color)))
            t.setPos(9, -18)
            rect = t.boundingRect().adjusted(-3, -1, 3, 1)
            bg = QGraphicsRectItem(rect, self)
            bg.setPos(9, -18)
            bg.setBrush(QBrush(_LABEL_BG_COLOR))
            bg.setPen(QPen(QColor(color), 0.75))
            bg.setZValue(-1)

    def itemChange(self, change, value):
        if change == QGraphicsItem.GraphicsItemChange.ItemPositionHasChanged:
            self._moved = True
        return super().itemChange(change, value)

    def mouseReleaseEvent(self, e):
        super().mouseReleaseEvent(e)
        if self._moved:
            self._moved = False
            self._view.node_moved.emit(self.node_id, self.pos().x(), self.pos().y())


class BoardView(QGraphicsView):
    canvas_clicked = Signal(float, float)
    finish_requested = Signal()
    cancel_requested = Signal()
    undo_point_requested = Signal()
    cursor_moved = Signal(float, float)
    object_selected = Signal(str, int)       # ('node'|'path', id) or ('', 0)
    node_moved = Signal(int, float, float)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.scene_obj = QGraphicsScene(self)
        self.setScene(self.scene_obj)
        self.setRenderHint(QPainter.RenderHint.Antialiasing)
        self.setTransformationAnchor(QGraphicsView.ViewportAnchor.AnchorUnderMouse)
        self.setResizeAnchor(QGraphicsView.ViewportAnchor.AnchorUnderMouse)
        self.setBackgroundBrush(QBrush(QColor("#17191d")))
        self.setMouseTracking(True)
        self.mode = "select"
        self.layers: dict[int, LayerItem] = {}
        self._node_items: dict[int, NodeItem] = {}
        self._path_items: dict[int, QGraphicsPathItem] = {}
        self._path_geom: list[tuple[int, list[tuple[float, float]], Side]] = []
        self._extra: list[QGraphicsItem] = []
        self._panning, self._last = False, QPointF()
        self._interactive_side: Side | None = None
        self.scene_obj.selectionChanged.connect(self._on_selection)
        self.set_mode("select")

    # ---- layers -------------------------------------------------------
    def set_layers(self, entries: list[tuple[int, Side, FsPath]], size: tuple[int, int] | None) -> None:
        for it in self.layers.values():
            self.scene_obj.removeItem(it)
        self.layers.clear()
        for z, (iid, side, path) in enumerate(entries):
            item = LayerItem(QPixmap(str(path)), side)
            item.setZValue(z)
            self.scene_obj.addItem(item)
            self.layers[iid] = item
        if size:
            self.scene_obj.setSceneRect(QRectF(0, 0, *size))
        elif self.layers:
            self.scene_obj.setSceneRect(next(iter(self.layers.values())).boundingRect())

    def set_layer(self, iid: int, visible: bool, opacity: float, blend: str) -> None:
        it = self.layers.get(iid)
        if it:
            it.setVisible(visible)
            it.setOpacity(opacity)
            it.mode = BLEND_MODES.get(blend, BLEND_MODES["Normal"])
            it.update()

    def set_wipe(self, side: Side | None, fraction: float) -> None:
        for it in self.layers.values():
            it.wipe = fraction if side is not None and it.side is side else None
            it.update()

    def fit(self) -> None:
        self.fitInView(self.scene_obj.sceneRect(), Qt.AspectRatioMode.KeepAspectRatio)

    # ---- annotations --------------------------------------------------
    def refresh_annotations(self, nodes: list[Node], paths: list[Path], nets: list[Net],
                            active: Side, show_other: bool, show_rejected: bool = True) -> None:
        self.scene_obj.blockSignals(True)
        for it in [i for i in self.scene_obj.items() if i.data(0) == "annotation"]:
            self.scene_obj.removeItem(it)
        self._node_items.clear(); self._path_items.clear(); self._path_geom.clear()
        self._interactive_side = active
        color = {n.id: n.color for n in nets}
        net_names = {n.id: n.name for n in nets}
        for p in paths:
            if len(p.points) < 2 or (p.side is not active and not show_other) \
                    or (p.status is Confidence.REJECTED and not show_rejected):
                continue
            path = QPainterPath(QPointF(*p.points[0]))
            for xy in p.points[1:]:
                path.lineTo(QPointF(*xy))
            item = QGraphicsPathItem(path)
            pen = QPen(QColor(color.get(p.net_id, DEFAULT_PATH_COLOR)), _TRACE_WIDTH_PX,
                       _PEN_STYLE[p.status], Qt.PenCapStyle.RoundCap, Qt.PenJoinStyle.RoundJoin)
            pen.setCosmetic(True)
            item.setPen(pen)
            item.setZValue(5)
            item.setData(0, "annotation")
            item.setOpacity(
                _OTHER_SIDE_OPACITY if p.side is not active
                else (_REJECTED_OPACITY if p.status is Confidence.REJECTED else 1.0))
            self.scene_obj.addItem(item)
            self._path_items[p.id] = item
            if p.side is active:
                self._path_geom.append((p.id, p.points, p.side))
        for n in nodes:
            if (n.side is not active and not show_other) or (n.confidence is Confidence.REJECTED and not show_rejected):
                continue
            c = color.get(n.net_id) or _TYPE_COLOR.get(n.type, DEFAULT_NODE_COLOR)
            item = NodeItem(n, c, self, net_name=net_names.get(n.net_id, ""))
            mine = n.side is active
            item.setOpacity(1.0 if mine and n.confidence is not Confidence.REJECTED else _OTHER_SIDE_OPACITY)
            item.setEnabled(mine)
            item.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIsMovable, mine and self.mode == "select")
            self.scene_obj.addItem(item)
            self._node_items[n.id] = item
        self.scene_obj.blockSignals(False)

    def highlight(self, kind: str, id_: int) -> None:
        self.scene_obj.blockSignals(True)
        self.scene_obj.clearSelection()
        for pid, it in self._path_items.items():
            pen = it.pen()
            pen.setWidthF(_TRACE_HIGHLIGHT_WIDTH_PX if (kind == "path" and pid == id_) else _TRACE_WIDTH_PX)
            it.setPen(pen)
        if kind == "node" and id_ in self._node_items:
            self._node_items[id_].setSelected(True)
        self.scene_obj.blockSignals(False)

    def set_overlay(self, points: list[tuple[float, float]], color: str = "#ffffff") -> None:
        """Dashed rubber-band polyline for trace-in-progress / measurement."""
        for it in self._extra:
            self.scene_obj.removeItem(it)
        self._extra.clear()
        if not points:
            return
        path = QPainterPath(QPointF(*points[0]))
        for xy in points[1:]:
            path.lineTo(QPointF(*xy))
        item = QGraphicsPathItem(path)
        pen = QPen(QColor(color), 2, Qt.PenStyle.DashLine); pen.setCosmetic(True)
        item.setPen(pen); item.setZValue(20)
        self.scene_obj.addItem(item); self._extra.append(item)
        for x, y in points:
            d = QGraphicsEllipseItem(-3, -3, 6, 6)
            d.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIgnoresTransformations)
            d.setBrush(QBrush(QColor(color))); d.setPos(x, y); d.setZValue(21)
            self.scene_obj.addItem(d); self._extra.append(d)

    # ---- interaction --------------------------------------------------
    def _scene_pos(self, viewport_pos: QPointF) -> QPointF:
        inv, ok = self.viewportTransform().inverted()
        return inv.map(viewport_pos) if ok else self.mapToScene(viewport_pos.toPoint())

    @staticmethod
    def _is_node_item(item: QGraphicsItem | None) -> bool:
        while item is not None:
            if isinstance(item, NodeItem):
                return True
            item = item.parentItem()
        return False

    def pixel_radius(self, screen_px: float = 10.0) -> float:
        t = self.transform()
        scale = math.hypot(t.m11(), t.m12())
        return screen_px / max(scale, 1e-9)

    def focus_point(self, x: float, y: float, span_px: float = 240.0) -> None:
        """Zoom and center the viewport on canvas coordinate ``(x, y)``."""
        half = max(20.0, span_px * 0.5)
        self.fitInView(QRectF(x - half, y - half, 2.0 * half, 2.0 * half),
                       Qt.AspectRatioMode.KeepAspectRatio)
        self.centerOn(x, y)

    def set_mode(self, mode: str) -> None:
        self.mode = mode
        self.setDragMode(QGraphicsView.DragMode.ScrollHandDrag if mode == "select"
                         else QGraphicsView.DragMode.NoDrag)
        self.viewport().setCursor(Qt.CursorShape.OpenHandCursor if mode == "select" else Qt.CursorShape.CrossCursor)
        for n in self._node_items.values():
            n.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIsMovable, mode == "select" and n.isEnabled())

    def wheelEvent(self, e):
        f = _ZOOM_FACTOR if e.angleDelta().y() > 0 else 1.0 / _ZOOM_FACTOR
        self.scale(f, f)

    def mousePressEvent(self, e):
        if e.button() == Qt.MouseButton.MiddleButton:
            self._panning, self._last = True, e.position()
            self.viewport().setCursor(Qt.CursorShape.ClosedHandCursor)
            e.accept(); return
        p = self._scene_pos(e.position())
        if self.mode != "select":
            if e.button() == Qt.MouseButton.LeftButton:
                self.canvas_clicked.emit(p.x(), p.y())
            elif e.button() == Qt.MouseButton.RightButton:
                self.finish_requested.emit()
            e.accept(); return
        if e.button() == Qt.MouseButton.LeftButton and not self._is_node_item(self.itemAt(e.position().toPoint())):
            hit = hit_test_paths(((i, pts) for i, pts, _ in self._path_geom), p.x(), p.y(), self.pixel_radius(6))
            self.object_selected.emit(*(("path", hit) if hit is not None else ("", 0)))
        super().mousePressEvent(e)

    def mouseMoveEvent(self, e):
        if self._panning:
            d = e.position() - self._last
            self._last = e.position()
            self.horizontalScrollBar().setValue(self.horizontalScrollBar().value() - int(d.x()))
            self.verticalScrollBar().setValue(self.verticalScrollBar().value() - int(d.y()))
            e.accept(); return
        p = self._scene_pos(e.position())
        self.cursor_moved.emit(p.x(), p.y())
        super().mouseMoveEvent(e)

    def mouseReleaseEvent(self, e):
        if self._panning and e.button() == Qt.MouseButton.MiddleButton:
            self._panning = False
            self.set_mode(self.mode)
            e.accept(); return
        super().mouseReleaseEvent(e)

    def keyPressEvent(self, e):
        k = e.key()
        if k in (Qt.Key.Key_Return, Qt.Key.Key_Enter):
            self.finish_requested.emit()
        elif k == Qt.Key.Key_Escape:
            self.cancel_requested.emit()
        elif k == Qt.Key.Key_Backspace:
            self.undo_point_requested.emit()
        else:
            super().keyPressEvent(e)

    def _on_selection(self) -> None:
        for it in self.scene_obj.selectedItems():
            if isinstance(it, NodeItem):
                self.object_selected.emit("node", it.node_id)
                return
