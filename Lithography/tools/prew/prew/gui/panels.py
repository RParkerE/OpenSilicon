"""Side panels: Board View, Auto Tools, Bench Checks Triage, Board Items, and Inspector."""
from __future__ import annotations

from PySide6.QtCore import Qt, Signal
from PySide6.QtGui import QBrush, QColor
from PySide6.QtWidgets import (QCheckBox, QComboBox, QFormLayout, QFrame, QGroupBox, QHBoxLayout,
                               QLabel, QLineEdit, QMessageBox, QPlainTextEdit, QPushButton,
                               QScrollArea, QSlider, QTreeWidget, QTreeWidgetItem, QVBoxLayout,
                               QWidget)

from .. import connectivity as C
from ..models import ANY_EVIDENCE, Confidence, ImageRecord, Side
from ..project import Project
from .board_view import BLEND_MODES

_PRI_COLORS = {
    "P0": QColor("#b91c1c"),
    "P1": QColor("#c2410c"),
    "P2": QColor("#a16207"),
    "P3": QColor("#1d4ed8"),
}


class LayersPanel(QWidget):
    """Controls board image visibility, opacity, blend modes, and front/back wipe."""
    changed = Signal()
    wipe_changed = Signal(object, float)     # (Side | None, fraction)

    def __init__(self):
        super().__init__()
        self.rows: dict[int, tuple[ImageRecord, QCheckBox, QSlider, QComboBox]] = {}
        self._lay = QVBoxLayout(self)

        hint = QLabel("Switch views quickly while tracing or checking cross-side alignment.")
        hint.setWordWrap(True)
        hint.setStyleSheet("color: #64748b; font-size: 11px;")
        self._lay.addWidget(hint)

        quick = QHBoxLayout()
        for text, tip, fn in (
            ("Front Only", "Show front imagery at 100%", lambda: self._only(Side.FRONT)),
            ("Back Only", "Show back imagery at 100%", lambda: self._only(Side.BACK)),
            ("X-Ray Overlay", "Blend front + translucent back to inspect through-hole alignment", self._overlay),
        ):
            b = QPushButton(text)
            b.setToolTip(tip)
            b.clicked.connect(fn)
            quick.addWidget(b)
        self._lay.addLayout(quick)

        self._rows_box = QVBoxLayout()
        self._lay.addLayout(self._rows_box)

        wipe_box = QGroupBox("Alignment Wipe Check")
        wl = QVBoxLayout(wipe_box)
        self.wipe_chk = QCheckBox("Split screen: reveal BACK left of slider")
        self.wipe = QSlider(Qt.Orientation.Horizontal)
        self.wipe.setRange(0, 100)
        self.wipe.setValue(50)
        self.wipe_chk.toggled.connect(self._wipe)
        self.wipe.valueChanged.connect(self._wipe)
        wl.addWidget(self.wipe_chk)
        wl.addWidget(self.wipe)
        self._lay.addWidget(wipe_box)
        self._lay.addStretch(1)

    def set_images(self, images: list[ImageRecord]) -> None:
        while self._rows_box.count():
            w = self._rows_box.takeAt(0).widget()
            if w:
                w.deleteLater()
        self.rows.clear()
        seen: set[Side] = set()
        for img in images:
            box = QWidget()
            v = QVBoxLayout(box)
            v.setContentsMargins(0, 4, 0, 4)
            chk = QCheckBox(f"[{img.side.value.upper()}] {img.label or img.filename}")
            first = img.side not in seen
            seen.add(img.side)
            chk.setChecked(first)
            sl = QSlider(Qt.Orientation.Horizontal)
            sl.setRange(0, 100)
            sl.setValue(100 if img.side is Side.FRONT else 50)
            bl = QComboBox()
            bl.addItems(BLEND_MODES)
            row = QHBoxLayout()
            row.addWidget(sl, 1)
            row.addWidget(bl)
            v.addWidget(chk)
            v.addLayout(row)
            for sig in (chk.toggled, sl.valueChanged, bl.currentIndexChanged):
                sig.connect(lambda *_: self.changed.emit())
            self._rows_box.addWidget(box)
            self.rows[img.id] = (img, chk, sl, bl)

    def state(self) -> list[tuple[int, bool, float, str]]:
        return [(i, c.isChecked(), s.value() / 100.0, b.currentText())
                for i, (_, c, s, b) in self.rows.items()]

    def _only(self, side: Side) -> None:
        for img, chk, *_ in self.rows.values():
            chk.blockSignals(True)
            chk.setChecked(img.side is side)
            chk.blockSignals(False)
        self.changed.emit()

    def _overlay(self) -> None:
        firsts: set[Side] = set()
        for img, chk, *_ in self.rows.values():
            chk.blockSignals(True)
            chk.setChecked(img.side not in firsts)
            chk.blockSignals(False)
            firsts.add(img.side)
        self.changed.emit()

    def _wipe(self, *_):
        self.wipe_changed.emit(Side.BACK if self.wipe_chk.isChecked() else None, self.wipe.value() / 100.0)


class AutomationPanel(QWidget):
    """Dedicated home for every automated CV & connectivity assistant, grouped by task."""
    auto_align_requested = Signal(str)     # 'keypoints' | 'vias'
    manual_align_requested = Signal()
    auto_extract_requested = Signal(str)   # 'both' | 'front' | 'back'
    auto_trace_mode_requested = Signal()
    propagate_nets_requested = Signal()
    bench_pack_requested = Signal()

    def __init__(self):
        super().__init__()
        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        inner = QWidget()
        lay = QVBoxLayout(inner)

        intro = QLabel(
            "<b>Automated Lab Assistants</b><br>"
            "<span style='color:#64748b'>All automated outputs are tagged <code>cv-auto</code> and "
            "capped below <i>confirmed</i> so human multimeter checks stay distinct.</span>"
        )
        intro.setWordWrap(True)
        lay.addWidget(intro)

        # Card 1: Alignment
        c1 = self._card(
            "1. Align Sides (Front ↔ Back)",
            "Helps align raw scans/photos before tracing. Use <b>Keypoints</b> for similar bare boards, "
            "or <b>Via Constellations</b> when front &amp; back silkscreen/parts differ.",
        )
        r1 = QHBoxLayout()
        b_kp = QPushButton("Auto-Align (Keypoints)")
        b_kp.clicked.connect(lambda: self.auto_align_requested.emit("keypoints"))
        b_via = QPushButton("Auto-Align (Vias)")
        b_via.clicked.connect(lambda: self.auto_align_requested.emit("vias"))
        r1.addWidget(b_kp)
        r1.addWidget(b_via)
        c1.layout().addLayout(r1)
        b_man = QPushButton("Open Fiducial Picker (Review / Manual)…")
        b_man.clicked.connect(self.manual_align_requested.emit)
        c1.layout().addWidget(b_man)
        lay.addWidget(c1)

        # Card 2: Seed Auto-Trace
        c2 = self._card(
            "2. Copper Following (Single-Click Auto-Trace)",
            "Helps trace individual copper tracks fast: activate <b>Auto-Trace [A]</b>, then "
            "click once directly on a copper trace or via to flood-fill, thin, and snap endpoints.",
        )
        b_at = QPushButton("Activate Auto-Trace Tool [A]")
        b_at.setStyleSheet("font-weight: 600;")
        b_at.clicked.connect(self.auto_trace_mode_requested.emit)
        c2.layout().addWidget(b_at)
        lay.addWidget(c2)

        # Card 3: Board-Wide Feature Seeding
        c3 = self._card(
            "3. Board-Wide Seeding (Vias, Pads & Traces)",
            "Helps bootstrap a new board by detecting candidate vias, bright metallic pads, "
            "copper centerlines, and cross-side via pairs across the whole image.",
        )
        r3 = QHBoxLayout()
        self.extract_side_cb = QComboBox()
        self.extract_side_cb.addItems(["both", "front", "back"])
        b_ext = QPushButton("Run Auto-Extract & Import")
        b_ext.clicked.connect(lambda: self.auto_extract_requested.emit(self.extract_side_cb.currentText()))
        r3.addWidget(self.extract_side_cb)
        r3.addWidget(b_ext, 1)
        c3.layout().addLayout(r3)
        lay.addWidget(c3)

        # Card 4: Net Propagation
        c4 = self._card(
            "4. Net Naming (Connectivity Propagation)",
            "Helps label nodes in bulk: copies net names onto unassigned pins/vias inside "
            "clean, single-net copper islands (skips shorted or ambiguous islands).",
        )
        b_prop = QPushButton("Propagate Unambiguous Nets")
        b_prop.clicked.connect(self.propagate_nets_requested.emit)
        c4.layout().addWidget(b_prop)
        lay.addWidget(c4)

        # Card 5: Lab Handoff
        c5 = self._card(
            "5. Publication & Tech Handoff",
            "Generates HTML Lab Dashboard, 7-sheet ODS workbook, KiCad .net, SPICE .cir, "
            "Open Checks checklist, and annotated overlay PNGs in one folder.",
        )
        b_pack = QPushButton("Publish Full Lab Bench Pack…")
        b_pack.clicked.connect(self.bench_pack_requested.emit)
        c5.layout().addWidget(b_pack)
        lay.addWidget(c5)

        lay.addStretch(1)
        scroll.setWidget(inner)
        outer.addWidget(scroll)

    @staticmethod
    def _card(title: str, desc: str) -> QGroupBox:
        box = QGroupBox(title)
        v = QVBoxLayout(box)
        lbl = QLabel(desc)
        lbl.setWordWrap(True)
        lbl.setStyleSheet("color: #475569; font-size: 11px;")
        v.addWidget(lbl)
        return box


class TriagePanel(QWidget):
    """Live, clickable Open Checks Queue for Bench Techs, Engineers, and Lab Leads."""
    focus_requested = Signal(str, object, object, str)   # (side, x_px|None, y_px|None, first_entity_ref)

    def __init__(self):
        super().__init__()
        lay = QVBoxLayout(self)
        self.kpi = QLabel("Open a project to see live bench checks.")
        self.kpi.setWordWrap(True)
        self.kpi.setStyleSheet("padding: 6px; background: #f1f5f9; border-radius: 4px; font-size: 11px;")
        lay.addWidget(self.kpi)

        filters = QHBoxLayout()
        self.pri_cb = QComboBox()
        self.pri_cb.addItems(["All Pri", "P0", "P1", "P2", "P3"])
        self.role_cb = QComboBox()
        self.role_cb.addItems(["All Roles", "Bench Tech", "Engineer", "Lab Lead"])
        self.search = QLineEdit()
        self.search.setPlaceholderText("Filter checks…")
        filters.addWidget(self.pri_cb)
        filters.addWidget(self.role_cb)
        lay.addLayout(filters)
        lay.addWidget(self.search)

        hint = QLabel("Double-click any check to jump directly to its location on the board.")
        hint.setWordWrap(True)
        hint.setStyleSheet("color: #64748b; font-size: 11px;")
        lay.addWidget(hint)

        self.tree = QTreeWidget()
        self.tree.setHeaderLabels(["Pri", "Role", "Check / Probe Action"])
        self.tree.setRootIsDecorated(False)
        self.tree.setAlternatingRowColors(True)
        lay.addWidget(self.tree, 1)

        self._checks: tuple[C.BenchCheck, ...] = ()
        for sig in (self.pri_cb.currentIndexChanged, self.role_cb.currentIndexChanged, self.search.textChanged):
            sig.connect(self._render)
        self.tree.itemDoubleClicked.connect(self._on_double_click)

    def rebuild(self, project: Project) -> C.BenchTriageReport:
        report = C.build_bench_triage(project.repo, ANY_EVIDENCE)
        self._checks = report.checks
        m = report.metrics
        self.kpi.setText(
            f"<b>Confirmed:</b> {m.node_confirmation_pct:.0f}% ({m.confirmed_nodes}/{m.total_nodes - m.rejected_nodes}) · "
            f"<b>Nets:</b> {m.clean_nets}/{m.total_nets} clean<br>"
            f"<b>Open:</b> P0={m.open_p0} · P1={m.open_p1} · P2={m.open_p2} · P3={m.open_p3}"
        )
        self._render()
        return report

    def _render(self, *_) -> None:
        pri = self.pri_cb.currentText()
        role = self.role_cb.currentText()
        q = self.search.text().strip().lower()
        self.tree.clear()
        for c in self._checks:
            if pri != "All Pri" and c.priority != pri:
                continue
            if role != "All Roles" and c.role != role:
                continue
            summary = f"{c.title} — {c.action}"
            if q and q not in summary.lower() and q not in c.category.lower():
                continue
            it = QTreeWidgetItem([c.priority, c.role, c.title])
            it.setToolTip(2, c.action)
            it.setForeground(0, QBrush(_PRI_COLORS.get(c.priority, QColor("#334155"))))
            first_ref = c.entity_refs[0] if c.entity_refs else ""
            it.setData(0, Qt.ItemDataRole.UserRole, (c.side, c.x_px, c.y_px, first_ref))
            self.tree.addTopLevelItem(it)
        self.tree.resizeColumnToContents(0)
        self.tree.resizeColumnToContents(1)

    def _on_double_click(self, item: QTreeWidgetItem, _col: int) -> None:
        data = item.data(0, Qt.ItemDataRole.UserRole)
        if data:
            self.focus_requested.emit(*data)


class ObjectsPanel(QWidget):
    """Searchable inventory of Nets, Pins/Nodes, Traces, and Via Pairs."""
    selected = Signal(str, int)
    activated = Signal(str, int)

    def __init__(self):
        super().__init__()
        lay = QVBoxLayout(self)
        self.filter = QLineEdit()
        self.filter.setPlaceholderText("Search RefDes, net, confidence…")
        self.tree = QTreeWidget()
        self.tree.setHeaderHidden(True)
        lay.addWidget(self.filter)
        lay.addWidget(self.tree)
        self.filter.textChanged.connect(self._apply_filter)
        self.tree.itemSelectionChanged.connect(self._sel)
        self.tree.itemDoubleClicked.connect(self._dbl)

    def rebuild(self, project: Project) -> None:
        r = project.repo
        self.tree.blockSignals(True)
        self.tree.clear()
        nets = r.nets()
        nodes = r.nodes()
        paths = r.paths()
        vias = r.via_pairs()
        names = {n.id: n.name for n in nets}
        groups = {
            "Nets": QTreeWidgetItem(self.tree, [f"Nets ({len(nets)})"]),
            "Nodes": QTreeWidgetItem(self.tree, [f"Nodes ({len(nodes)})"]),
            "Traces": QTreeWidgetItem(self.tree, [f"Traces ({len(paths)})"]),
            "Via pairs": QTreeWidgetItem(self.tree, [f"Via pairs ({len(vias)})"]),
        }

        def add(group, text, kind, id_):
            it = QTreeWidgetItem(groups[group], [text])
            it.setData(0, Qt.ItemDataRole.UserRole, (kind, id_))

        for n in nets:
            add("Nets", f"{n.name} [{n.status.value}]", "net", n.id)
        for n in nodes:
            add("Nodes",
                f"{n.side.value[0].upper()} {n.type.value} {n.label} ({n.x_px:.0f},{n.y_px:.0f}) "
                f"[{n.confidence.value}]" + (f" · {names[n.net_id]}" if n.net_id in names else ""),
                "node", n.id)
        for p in paths:
            add("Traces",
                f"{p.side.value[0].upper()} trace #{p.id} · {len(p.points)} pts [{p.status.value}]"
                + (f" · {names[p.net_id]}" if p.net_id in names else ""),
                "path", p.id)
        for v in vias:
            add("Via pairs", f"pair #{v.id}: nodes {v.front_node_id}↔{v.back_node_id} [{v.confidence.value}]",
                "via", v.id)
        self.tree.expandAll()
        self.tree.blockSignals(False)
        self._apply_filter(self.filter.text())

    def _apply_filter(self, text: str) -> None:
        t = text.lower()
        for i in range(self.tree.topLevelItemCount()):
            g = self.tree.topLevelItem(i)
            for j in range(g.childCount()):
                g.child(j).setHidden(bool(t) and t not in g.child(j).text(0).lower())

    def _sel(self) -> None:
        for it in self.tree.selectedItems():
            d = it.data(0, Qt.ItemDataRole.UserRole)
            if d:
                self.selected.emit(*d)
                return

    def _dbl(self, item: QTreeWidgetItem, _col: int) -> None:
        d = item.data(0, Qt.ItemDataRole.UserRole)
        if d:
            self.activated.emit(*d)


class PropertiesPanel(QWidget):
    """Inspector with 1-click lab verdict buttons (Confirm / Possible / Reject)."""
    changed = Signal()

    def __init__(self):
        super().__init__()
        self.project: Project | None = None
        self.kind, self.id = "", 0
        self.title = QLabel("Click a pin, via, or trace on the board to inspect it.")
        self.title.setWordWrap(True)
        self.title.setStyleSheet("font-weight: 600;")

        # 1-click bench verification bar
        quick = QHBoxLayout()
        b_ok = QPushButton("✓ Confirm")
        b_ok.setToolTip("Mark as physically verified (CONFIRMED) and save immediately")
        b_ok.setStyleSheet("background: #dcfce7; color: #166534; font-weight: 600;")
        b_pos = QPushButton("? Possible")
        b_pos.setToolTip("Mark as unverified hypothesis (POSSIBLE) and save")
        b_rej = QPushButton("✗ Reject")
        b_rej.setToolTip("Archive as disproven (REJECTED) — keeps audit trail")
        b_rej.setStyleSheet("background: #fee2e2; color: #991b1b;")
        b_ok.clicked.connect(lambda: self._quick_status(Confidence.CONFIRMED))
        b_pos.clicked.connect(lambda: self._quick_status(Confidence.POSSIBLE))
        b_rej.clicked.connect(self._reject)
        for b in (b_ok, b_pos, b_rej):
            quick.addWidget(b)

        self.label = QLineEdit()
        self.conf = QComboBox()
        self.conf.addItems([c.value for c in Confidence])
        self.net = QComboBox()
        self.evidence = QLineEdit()
        self.evidence.setPlaceholderText("e.g. DMM 0.2Ω, datasheet p.14")
        self.notes = QPlainTextEdit()
        self.notes.setMaximumHeight(90)
        self.form = QFormLayout()
        for text, w in (("Label / name", self.label), ("Confidence", self.conf), ("Net", self.net),
                        ("Evidence", self.evidence), ("Notes", self.notes)):
            self.form.addRow(text, w)

        apply_b, del_b = QPushButton("Save Changes"), QPushButton("Delete…")
        apply_b.clicked.connect(self.apply)
        del_b.clicked.connect(self._delete)
        row = QHBoxLayout()
        row.addWidget(apply_b, 1)
        row.addWidget(del_b)

        lay = QVBoxLayout(self)
        lay.addWidget(self.title)
        lay.addLayout(quick)
        lay.addLayout(self.form)
        lay.addLayout(row)
        lay.addStretch(1)
        self.setEnabled(False)

    def _quick_status(self, conf: Confidence) -> None:
        self.conf.setCurrentText(conf.value)
        self.apply()

    def _visible(self, label: bool, net: bool, evidence: bool, notes: bool) -> None:
        for row, v in enumerate((label, True, net, evidence, notes)):
            self.form.setRowVisible(row, v)

    def show_object(self, kind: str, id_: int) -> None:
        self.kind, self.id = kind, id_
        if not self.project or not kind:
            self.title.setText("Click a pin, via, or trace on the board to inspect it.")
            self.setEnabled(False)
            return
        r = self.project.repo
        self.net.clear()
        self.net.addItem("(none)", None)
        for n in r.nets():
            self.net.addItem(n.name, n.id)
        obj = {"node": r.get_node, "path": r.get_path, "net": r.get_net}.get(kind, lambda i: None)(id_)
        if kind == "via":
            obj = next((v for v in r.via_pairs() if v.id == id_), None)
        if obj is None:
            self.setEnabled(False)
            return
        self.setEnabled(True)
        self.title.setText(f"{kind.upper()} #{id_}" + (f" · {obj.type.value}" if kind == "node" else ""))
        conf = obj.status if kind in ("path", "net") else obj.confidence
        self.conf.setCurrentText(conf.value)
        self.label.setText(getattr(obj, "label", "") or getattr(obj, "name", ""))
        self.evidence.setText(getattr(obj, "evidence", ""))
        self.notes.setPlainText(getattr(obj, "notes", ""))
        self.net.setCurrentIndex(max(0, self.net.findData(getattr(obj, "net_id", None))))
        self._visible(kind in ("node", "net"), kind in ("node", "path"), kind in ("node", "path"),
                      kind in ("node", "path", "net"))

    def apply(self) -> None:
        if not self.project or not self.kind:
            return
        r, c = self.project.repo, Confidence(self.conf.currentText())
        notes, ev, net = self.notes.toPlainText(), self.evidence.text(), self.net.currentData()
        if self.kind == "node":
            r.update_node(self.id, label=self.label.text(), confidence=c, net_id=net, evidence=ev, notes=notes)
        elif self.kind == "path":
            r.update_path(self.id, status=c, net_id=net, evidence=ev, notes=notes)
        elif self.kind == "net":
            r.update_net(self.id, name=self.label.text() or "net", status=c, notes=notes)
        elif self.kind == "via":
            r.update_via_pair(self.id, c)
        self.changed.emit()

    def _reject(self) -> None:
        self.conf.setCurrentText(Confidence.REJECTED.value)
        self.apply()

    def _delete(self) -> None:
        if not self.kind or QMessageBox.question(
                self, "Delete", "Delete permanently? Prefer '✗ Reject' to keep the evidence audit trail.") \
                != QMessageBox.StandardButton.Yes:
            return
        r = self.project.repo
        {"node": r.delete_node, "path": r.delete_path, "net": r.delete_net, "via": r.delete_via_pair}[self.kind](self.id)
        self.kind = ""
        self.changed.emit()
