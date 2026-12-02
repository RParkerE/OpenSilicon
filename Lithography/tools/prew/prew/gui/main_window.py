"""Main window: workflow-guided UX separating Manual Tracing from Automated Assistants."""
from __future__ import annotations

from pathlib import Path as FsPath
import re

from PySide6.QtCore import Qt
from PySide6.QtGui import QAction, QActionGroup, QKeySequence
from PySide6.QtWidgets import (QApplication, QCheckBox, QComboBox, QDialog, QDialogButtonBox,
                               QDockWidget, QDoubleSpinBox, QFileDialog, QFormLayout, QFrame,
                               QGroupBox, QHBoxLayout, QInputDialog, QLabel, QLineEdit,
                               QMainWindow, QMessageBox, QPlainTextEdit, QPushButton, QScrollArea,
                               QTabWidget, QVBoxLayout, QWidget)

from .. import connectivity as C
from .. import export
from .. import extraction as X
from .. import imaging
from .. import registration as R
from ..geometry import format_length, polyline_length, snap_point, to_length
from ..models import (ANY_EVIDENCE, CONFIRMED_ONLY, LIKELY_OR_BETTER, Confidence, NodeType, Side)
from ..project import DB_NAME, Project, ProjectError
from ..registration import canvas_to_mm
from .board_view import BoardView
from .panels import AutomationPanel, LayersPanel, ObjectsPanel, PropertiesPanel, TriagePanel
from .registration_dialog import RegistrationDialog
from .scale_dialog import ScaleDialog

IMG_FILTER = "Images (*.png *.jpg *.jpeg *.tif *.tiff *.webp)"
NODE_TOOL_TYPES = [t for t in NodeType if t not in (NodeType.VIA, NodeType.THROUGH_HOLE)]

_MODE_HINTS = {
    "select": "SELECT [Q] — Click any pin, via, or trace to inspect/confirm; drag nodes to move; drag background to pan.",
    "node": "PLACE PIN / PAD [N] — Click on the board to place a component pin, pad, testpoint, or junction.",
    "pair": "PLACE VIA PAIR [V] — Click once to drop a linked Front↔Back through-hole via.",
    "trace": "MANUAL TRACE [T] — Click copper waypoints (snaps to pins/vias). Enter or Right-click finishes · Backspace undoes · Esc cancels.",
    "auto_trace": "AUTO-TRACE [A] — Click ONCE directly on a copper trace or via; PREW flood-fills, thins, and snaps the trace automatically (cv-auto).",
    "measure": "MEASURE [M] — Click points to measure distance/length in px & mm. Enter finishes; click again to start a new measurement.",
}


class _NewProjectDialog(QDialog):
    """Name + location in one step; optionally use the chosen folder itself."""

    def __init__(self, parent):
        super().__init__(parent)
        self.setWindowTitle("New project")
        self.name = QLineEdit("my_board")
        self.loc = QLineEdit(str(FsPath.home()))
        browse = QPushButton("Browse…")
        browse.clicked.connect(lambda: self.loc.setText(
            QFileDialog.getExistingDirectory(self, "Location", self.loc.text()) or self.loc.text()))
        self.in_place = QCheckBox("Use this folder itself (no new subfolder)")
        row = QHBoxLayout()
        row.addWidget(self.loc, 1)
        row.addWidget(browse)
        form = QFormLayout(self)
        form.addRow("Project name", self.name)
        form.addRow("Location", row)
        form.addRow("", self.in_place)
        bb = QDialogButtonBox(QDialogButtonBox.StandardButton.Ok | QDialogButtonBox.StandardButton.Cancel)
        bb.accepted.connect(self._ok)
        bb.rejected.connect(self.reject)
        form.addRow(bb)
        self.resize(560, 140)

    def _ok(self) -> None:
        if self.name.text().strip() and FsPath(self.loc.text()).is_dir():
            self.accept()
        else:
            QMessageBox.warning(self, "New project", "Enter a name and an existing location folder.")

    def values(self) -> tuple[str, str, bool]:
        return self.name.text().strip(), self.loc.text(), self.in_place.isChecked()


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("PREW — PCB Reverse Engineering Workbench")
        self.resize(1640, 960)
        self.project: Project | None = None
        self.mode = "select"
        self.trace_pts: list[tuple[float, float]] = []
        self.trace_snaps: list[int | None] = []
        self.trace_side: Side | None = None
        self.measure_pts: list[tuple[float, float]] = []
        self.measure_done = False
        self._mode_actions: dict[str, QAction] = {}
        self._rgba_cache: dict[tuple[Side, int], object] = {}

        # Central area: Guided Workflow Bar + Active Mode Hint + Canvas
        self.view = BoardView()
        central = QWidget()
        c_lay = QVBoxLayout(central)
        c_lay.setContentsMargins(0, 0, 0, 0)
        c_lay.setSpacing(0)
        c_lay.addWidget(self._build_workflow_bar())
        self.mode_banner = QLabel(_MODE_HINTS["select"])
        self.mode_banner.setStyleSheet(
            "background: #eff6ff; color: #1e3a8a; border-bottom: 1px solid #bfdbfe; "
            "padding: 5px 10px; font-size: 12px;"
        )
        c_lay.addWidget(self.mode_banner)
        c_lay.addWidget(self.view, 1)
        self.setCentralWidget(central)

        # Left Dock: Tracing & Automation (Manual Trace | Auto Tools | Board View)
        self.layers = LayersPanel()
        self.auto_panel = AutomationPanel()
        self._build_tools_panel()
        self.left_tabs = QTabWidget()
        self.left_tabs.addTab(self.tools_w, "Manual Trace")
        self.left_tabs.addTab(self.auto_panel, "Auto Tools")
        self.left_tabs.addTab(self.layers, "Board View")

        # Right Dock: Inspector & Checks (Bench Checks | Inspector | Board Items)
        self.triage_panel = TriagePanel()
        self.props = PropertiesPanel()
        self.objects = ObjectsPanel()
        self.right_tabs = QTabWidget()
        self.right_tabs.addTab(self.triage_panel, "Bench Checks")
        self.right_tabs.addTab(self.props, "Inspector")
        self.right_tabs.addTab(self.objects, "Board Items")

        for title, w, area in (
            ("Tracing & Automation", self.left_tabs, Qt.DockWidgetArea.LeftDockWidgetArea),
            ("Inspector & Checks", self.right_tabs, Qt.DockWidgetArea.RightDockWidgetArea),
        ):
            d = QDockWidget(title, self)
            d.setWidget(w)
            self.addDockWidget(area, d)

        self._build_menus_and_toolbar()
        self.statusBar().showMessage("Start at Step 1: File → New / Open project, or click Step 1 above.")

        # Signal wiring
        v = self.view
        v.canvas_clicked.connect(self.on_click)
        v.finish_requested.connect(self.finish)
        v.cancel_requested.connect(self.cancel)
        v.undo_point_requested.connect(self.undo_point)
        v.cursor_moved.connect(self.on_cursor)
        v.object_selected.connect(self.on_selected)
        v.node_moved.connect(self.on_node_moved)

        self.layers.changed.connect(self.apply_layer_state)
        self.layers.wipe_changed.connect(self.view.set_wipe)

        self.auto_panel.auto_align_requested.connect(self.run_auto_align)
        self.auto_panel.manual_align_requested.connect(self.register_dialog)
        self.auto_panel.auto_extract_requested.connect(self.run_auto_extract)
        self.auto_panel.auto_trace_mode_requested.connect(lambda: self.set_mode("auto_trace"))
        self.auto_panel.propagate_nets_requested.connect(self.propagate)
        self.auto_panel.bench_pack_requested.connect(self.export_bench_pack)

        self.triage_panel.focus_requested.connect(self.focus_triage_item)
        self.objects.selected.connect(self.on_selected)
        self.objects.activated.connect(self.focus_object)
        self.props.changed.connect(self.refresh_all)
        self.props.project = None
        self._update_workflow_bar()

    # ---- UI construction ----------------------------------------------
    def _build_workflow_bar(self) -> QWidget:
        bar = QFrame()
        bar.setStyleSheet(
            "QFrame { background: #0f172a; color: #f8fafc; border-bottom: 1px solid #334155; }"
            "QPushButton { background: #1e293b; color: #f8fafc; border: 1px solid #475569; "
            "border-radius: 4px; padding: 4px 10px; font-size: 12px; }"
            "QPushButton:hover { background: #334155; }"
        )
        lay = QHBoxLayout(bar)
        lay.setContentsMargins(8, 5, 8, 5)
        lay.setSpacing(6)

        self.step_images_btn = QPushButton("1. Load Images")
        self.step_images_btn.setToolTip("Import raw front/back images or an already-aligned pair")
        self.step_images_btn.clicked.connect(self._step_images_clicked)

        self.step_align_btn = QPushButton("2. Align & Scale")
        self.step_align_btn.setToolTip("Open Front↔Back Registration (with Auto-Find + manual fiducials)")
        self.step_align_btn.clicked.connect(self.register_dialog)

        self.step_scale_btn = QPushButton("Scale (mm)")
        self.step_scale_btn.setToolTip("Calibrate physical pixels/mm scale against an IC pitch or ruler")
        self.step_scale_btn.clicked.connect(self.scale_dialog)

        self.step_side_btn = QPushButton("3. Tracing: FRONT [Tab]")
        self.step_side_btn.setToolTip("Click or press Tab to flip between FRONT and BACK tracing")
        self.step_side_btn.clicked.connect(self.toggle_side)

        self.step_checks_btn = QPushButton("4. Bench Checks")
        self.step_checks_btn.setToolTip("Jump to the live prioritized Open Checks queue")
        self.step_checks_btn.clicked.connect(lambda: self.right_tabs.setCurrentWidget(self.triage_panel))

        self.step_export_btn = QPushButton("5. Publish Pack…")
        self.step_export_btn.setToolTip("Export HTML Dashboard, ODS workbook, KiCad .net, SPICE .cir & overlays")
        self.step_export_btn.clicked.connect(self.export_bench_pack)

        for w in (self.step_images_btn, QLabel("→"), self.step_align_btn, self.step_scale_btn,
                  QLabel("→"), self.step_side_btn, QLabel("→"), self.step_checks_btn,
                  QLabel("→"), self.step_export_btn):
            if isinstance(w, QLabel):
                w.setStyleSheet("color: #64748b; border: none;")
            lay.addWidget(w)
        lay.addStretch(1)
        return bar

    def _build_tools_panel(self) -> None:
        self.tools_w = QWidget()
        outer = QVBoxLayout(self.tools_w)
        outer.setContentsMargins(0, 0, 0, 0)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        inner = QWidget()
        lay = QVBoxLayout(inner)

        # Group 1: Active Tracing Cockpit
        g_trace = QGroupBox("Active Tracing Setup")
        f1 = QFormLayout(g_trace)
        self.side_cb = QComboBox()
        self.side_cb.addItems([s.value for s in Side])
        self.net_cb = QComboBox()
        new_net = QPushButton("+ New Net…")
        new_net.clicked.connect(self.new_net)
        net_row = QHBoxLayout()
        net_row.addWidget(self.net_cb, 1)
        net_row.addWidget(new_net)

        self.conf_cb = QComboBox()
        self.conf_cb.addItems([c.value for c in Confidence if c is not Confidence.REJECTED])
        self.conf_cb.setCurrentText(Confidence.POSSIBLE.value)

        self.node_type_cb = QComboBox()
        self.node_type_cb.addItems([t.value for t in NODE_TOOL_TYPES])
        self.pair_type_cb = QComboBox()
        self.pair_type_cb.addItems([NodeType.VIA.value, NodeType.THROUGH_HOLE.value])

        self.prompt_label_chk = QCheckBox("Ask for label on every click")
        self.prompt_label_chk.setChecked(True)
        self.prompt_label_chk.setToolTip(
            "Uncheck for rapid-fire placement using the Auto-Label counter below (e.g. V1, V2, V3…)"
        )
        self.auto_label_edit = QLineEdit("V1")
        self.auto_label_edit.setPlaceholderText("e.g. V1 or U1.1")
        self.auto_label_edit.setToolTip("Next label used when 'Ask for label' is unchecked (auto-increments)")

        f1.addRow("Active side (Tab)", self.side_cb)
        f1.addRow("Active net", net_row)
        f1.addRow("Default confidence", self.conf_cb)
        f1.addRow("Pin/Pad tool [N]", self.node_type_cb)
        f1.addRow("Via pair tool [V]", self.pair_type_cb)
        f1.addRow("", self.prompt_label_chk)
        f1.addRow("Rapid label next", self.auto_label_edit)
        lay.addWidget(g_trace)

        # Group 2: Snapping & Visibility
        g_snap = QGroupBox("Snapping & Canvas Visibility")
        f2 = QFormLayout(g_snap)
        self.snap_node = QCheckBox("Snap to pins & vias")
        self.snap_node.setChecked(True)
        self.snap_end = QCheckBox("Snap to trace endpoints")
        self.snap_end.setChecked(True)
        self.snap_grid = QCheckBox("Snap to grid")
        self.grid_px = QDoubleSpinBox()
        self.grid_px.setRange(1, 10000)
        self.grid_px.setValue(10)
        self.grid_px.setSuffix(" px")
        self.show_other = QCheckBox("Show opposite side (dimmed)")
        self.show_other.setChecked(True)
        self.show_rej = QCheckBox("Show rejected items")
        self.show_rej.setChecked(True)
        f2.addRow("", self.snap_node)
        f2.addRow("", self.snap_end)
        f2.addRow("", self.snap_grid)
        f2.addRow("Grid spacing", self.grid_px)
        f2.addRow("", self.show_other)
        f2.addRow("", self.show_rej)
        lay.addWidget(g_snap)

        # Group 3: Always-visible Quick Reference
        g_keys = QGroupBox("Tracing Shortcuts")
        kv = QVBoxLayout(g_keys)
        keys_lbl = QLabel(
            "<b>Q</b> Select/Move · <b>N</b> Pin/Pad · <b>V</b> Via Pair<br>"
            "<b>T</b> Manual Trace · <b>A</b> Auto-Trace Click · <b>M</b> Measure<br>"
            "<b>Tab</b> Flip Front/Back · <b>F</b> Fit Board · <b>Del</b> Delete<br>"
            "<b>Enter / Right-Click</b> Finish trace · <b>Backspace</b> Undo point"
        )
        keys_lbl.setWordWrap(True)
        keys_lbl.setStyleSheet("color: #334155; font-size: 11px;")
        kv.addWidget(keys_lbl)
        lay.addWidget(g_keys)

        lay.addStretch(1)
        scroll.setWidget(inner)
        outer.addWidget(scroll)

        self.side_cb.currentIndexChanged.connect(self._side_changed)
        self.show_other.toggled.connect(self.refresh_all)
        self.show_rej.toggled.connect(self.refresh_all)

    def _act(self, menu, text, fn, shortcut=None):
        a = QAction(text, self)
        a.triggered.connect(lambda *_: fn())
        if shortcut:
            a.setShortcut(QKeySequence(shortcut))
        menu.addAction(a)
        return a

    def _build_menus_and_toolbar(self) -> None:
        mb = self.menuBar()

        # File
        f = mb.addMenu("&File")
        self._act(f, "New project…", self.new_project, "Ctrl+N")
        self._act(f, "Open project…", self.open_dialog, "Ctrl+O")
        f.addSeparator()
        self._act(f, "Import raw front/back images…", self.import_image)
        self._act(f, "Import already-aligned front/back pair…", self.import_aligned)
        f.addSeparator()
        self._act(f, "Publish full Lab Bench Pack…", self.export_bench_pack)
        exp = f.addMenu("Export single format")
        self._act(exp, "Lab Dashboard (.html)…", self.export_html_dashboard)
        self._act(exp, "ODS Pinout Workbook (.ods)…", self.export_ods)
        self._act(exp, "KiCad Netlist (.net)…", self.export_kicad)
        self._act(exp, "SPICE Netlist (.cir)…", self.export_spice)
        self._act(exp, "JSON Backup (.json)…", self.export_json)
        self._act(exp, "CSV Tables folder…", self.export_csv)
        self._act(exp, "Connectivity GraphML (.graphml)…", self.export_graphml)
        f.addSeparator()
        self._act(f, "Import PREW JSON annotations…", self.import_json)
        self._act(f, "Import legacy workbench DB / viewer JSON…", self.import_legacy)
        f.addSeparator()
        self._act(f, "Quit", self.close, "Ctrl+Q")

        # Setup (Alignment & Calibration)
        r = mb.addMenu("&Setup")
        self._act(r, "Register Front↔Back (Fiducial Picker)…", self.register_dialog)
        self._act(r, "Auto-Align Front↔Back (Keypoints RANSAC)", lambda: self.run_auto_align("keypoints"))
        self._act(r, "Auto-Align Front↔Back (Through-Hole Vias RANSAC)", lambda: self.run_auto_align("vias"))
        r.addSeparator()
        self._act(r, "Set physical scale (px/mm)…", self.scale_dialog)

        # Automate
        au = mb.addMenu("&Automate")
        self._act(au, "Single-Click Seed Auto-Trace mode", lambda: self.set_mode("auto_trace"))
        self._act(au, "Auto-Extract Vias, Pads & Traces (both sides)…", lambda: self.run_auto_extract("both"))
        self._act(au, "Propagate nets into clean islands…", self.propagate)

        # Analyze
        t = mb.addMenu("&Analyze")
        self._act(t, "Show Bench Triage & Open Checks Report", self.triage_report)
        t.addSeparator()
        self._act(t, "Validate connectivity (all evidence)", lambda: self.validate(ANY_EVIDENCE))
        self._act(t, "Validate connectivity (likely or better)", lambda: self.validate(LIKELY_OR_BETTER))
        self._act(t, "Validate connectivity (confirmed only)", lambda: self.validate(CONFIRMED_ONLY))
        t.addSeparator()
        self._act(t, "Trace length report", self.length_report)
        self._act(t, "Feature count report", self.feature_report)

        # View
        v = mb.addMenu("&View")
        self._act(v, "Fit board to screen", lambda: self.view.fit(), "F")
        self._act(v, "Flip Front / Back side", self.toggle_side, "Tab")

        # Grouped Toolbar: Manual Tracing | Automated Assist | Navigation
        tb = self.addToolBar("Tracing Tools")
        tb.setMovable(False)
        grp = QActionGroup(self)

        manual_lbl = QLabel("  MANUAL: ")
        manual_lbl.setStyleSheet("color: #475569; font-weight: 700; font-size: 11px;")
        tb.addWidget(manual_lbl)

        for text, mode, key, tip in (
            ("Select [Q]", "select", "Q", _MODE_HINTS["select"]),
            ("Pin/Pad [N]", "node", "N", _MODE_HINTS["node"]),
            ("Via Pair [V]", "pair", "V", _MODE_HINTS["pair"]),
            ("Trace [T]", "trace", "T", _MODE_HINTS["trace"]),
            ("Measure [M]", "measure", "M", _MODE_HINTS["measure"]),
        ):
            a = QAction(text, self)
            a.setCheckable(True)
            a.setShortcut(key)
            a.setToolTip(tip)
            a.setActionGroup(grp)
            a.triggered.connect(lambda _=False, m=mode: self.set_mode(m))
            tb.addAction(a)
            a.setChecked(mode == "select")
            self._mode_actions[mode] = a

        tb.addSeparator()
        auto_lbl = QLabel("  AUTO: ")
        auto_lbl.setStyleSheet("color: #1d4ed8; font-weight: 700; font-size: 11px;")
        tb.addWidget(auto_lbl)

        a_auto = QAction("Auto-Trace Click [A]", self)
        a_auto.setCheckable(True)
        a_auto.setShortcut("A")
        a_auto.setToolTip(_MODE_HINTS["auto_trace"])
        a_auto.setActionGroup(grp)
        a_auto.triggered.connect(lambda _=False: self.set_mode("auto_trace"))
        tb.addAction(a_auto)
        self._mode_actions["auto_trace"] = a_auto

        tb.addSeparator()
        a_fit = QAction("Fit [F]", self)
        a_fit.setToolTip("Zoom to fit the entire board")
        a_fit.triggered.connect(lambda *_: self.view.fit())
        tb.addAction(a_fit)

        d = QAction("Delete selected", self)
        d.setShortcut(QKeySequence.StandardKey.Delete)
        d.triggered.connect(lambda: self.props._delete())
        self.addAction(d)

    # ---- workflow stepper helpers ------------------------------------
    def _step_images_clicked(self) -> None:
        if not self.project:
            self.open_dialog()
        else:
            self.import_image()

    def _update_workflow_bar(self, triage: C.BenchTriageReport | None = None) -> None:
        if not self.project:
            self.step_images_btn.setText("1. Open / Create Project")
            self.step_align_btn.setText("2. Align Sides")
            self.step_scale_btn.setText("Scale (mm)")
            self.step_side_btn.setText(f"3. Side: {self.active_side().value.upper()} [Tab]")
            self.step_checks_btn.setText("4. Bench Checks")
            return

        r = self.project.repo
        n_f = len(r.images(Side.FRONT))
        n_b = len(r.images(Side.BACK))
        self.step_images_btn.setText(
            f"1. Images ✓ ({n_f}F/{n_b}B)" if (n_f and n_b) else f"1. Load Images ({n_f}F/{n_b}B)"
        )
        reg = self.project.registration
        if reg is None:
            self.step_align_btn.setText("2. Align Sides (needed)")
        elif reg.rms_back is not None:
            self.step_align_btn.setText(f"2. Aligned ✓ ({reg.rms_back:.1f} px)")
        else:
            self.step_align_btn.setText("2. Pre-Aligned ✓")

        if reg and reg.has_mm and reg.pixels_per_mm:
            self.step_scale_btn.setText(f"{reg.pixels_per_mm:.2f} px/mm ✓")
        else:
            self.step_scale_btn.setText("Set Scale (mm)")

        self.step_side_btn.setText(f"3. Side: {self.active_side().value.upper()} [Tab]")
        if triage is not None:
            m = triage.metrics
            urgent = m.open_p0 + m.open_p1
            if m.total_open_checks == 0:
                self.step_checks_btn.setText("4. Checks ✓ (0 open)")
                self.right_tabs.setTabText(0, "Bench Checks ✓")
            elif urgent > 0:
                self.step_checks_btn.setText(f"4. Checks ⚠ ({urgent} urgent / {m.total_open_checks})")
                self.right_tabs.setTabText(0, f"Bench Checks ({m.total_open_checks})")
            else:
                self.step_checks_btn.setText(f"4. Checks ({m.total_open_checks} open)")
                self.right_tabs.setTabText(0, f"Bench Checks ({m.total_open_checks})")

    # ---- project lifecycle -------------------------------------------
    def new_project(self) -> None:
        dlg = _NewProjectDialog(self)
        if dlg.exec() != QDialog.DialogCode.Accepted:
            return
        name, parent, in_place = dlg.values()
        self._guard(lambda: self._create_and_prompt(FsPath(parent), name, in_place))

    def _create_and_prompt(self, parent: FsPath, name: str, in_place: bool) -> None:
        self.set_project(Project.create(parent, name, in_place=in_place))
        self.statusBar().showMessage(f"Created {self.project.root}")
        if QMessageBox.question(self, "Import images", "Project created. Import board images now?") \
                == QMessageBox.StandardButton.Yes:
            self.import_image()

    def open_dialog(self) -> None:
        d = QFileDialog.getExistingDirectory(self, "Open project folder (or create one in it)")
        if d:
            self.open_project(FsPath(d))

    def open_project(self, root: FsPath) -> None:
        root = FsPath(root)
        folder = root.parent if root.is_file() else root
        if not (folder / DB_NAME).is_file() and root.is_dir():
            if QMessageBox.question(
                    self, "No project here",
                    f"{folder} has no {DB_NAME}.\nCreate a new project in this folder? "
                    "Existing files are left untouched.") != QMessageBox.StandardButton.Yes:
                return
            self._guard(lambda: self._create_and_prompt(folder, folder.name, True))
            return
        self._guard(lambda: self.set_project(Project.open(root)))

    def set_project(self, project: Project) -> None:
        if self.project:
            self.project.close()
        self.project = project
        self.props.project = project
        self._rgba_cache.clear()
        self.setWindowTitle(f"PREW — {project.repo.project_info().name}")
        self.reload_layers()

    def _guard(self, fn) -> None:
        try:
            fn()
        except (ProjectError, R.RegistrationError, ValueError, OSError, KeyError) as e:
            QMessageBox.warning(self, "Error", str(e))

    def _need_project(self) -> bool:
        if not self.project:
            self.statusBar().showMessage("Open or create a project first (Step 1).")
        return self.project is not None

    # ---- imagery ------------------------------------------------------
    def reload_layers(self) -> None:
        if not self.project:
            return
        self._rgba_cache.clear()
        QApplication.setOverrideCursor(Qt.CursorShape.WaitCursor)
        try:
            imgs = self.project.repo.images()
            entries = [(i.id, i.side, self.project.aligned_path(i)) for i in imgs]
            reg = self.project.registration
            self.layers.set_images(imgs)
            self.view.set_layers(entries, (reg.width, reg.height) if reg else None)
            self.apply_layer_state()
            self.view.fit()
        finally:
            QApplication.restoreOverrideCursor()
        self.refresh_all()
        if imgs and not self.project.registration:
            self.statusBar().showMessage(
                "Images loaded. Next: click '2. Align & Scale' (or Auto Tools → Auto-Align) to register sides.")

    def apply_layer_state(self) -> None:
        for iid, vis, op, blend in self.layers.state():
            self.view.set_layer(iid, vis, op, blend)

    def import_image(self) -> None:
        if not self._need_project():
            return
        paths, _ = QFileDialog.getOpenFileNames(self, "Import image(s) — one side at a time", "", IMG_FILTER)
        if not paths:
            return
        names = " ".join(FsPath(p).name.lower() for p in paths)
        guess = 1 if ("back" in names or "bottom" in names) and "front" not in names else 0
        side, ok = QInputDialog.getItem(self, "Side", f"Which side are these {len(paths)} image(s)?",
                                        [s.value for s in Side], guess, False)
        if ok:
            def run():
                for p in paths:
                    self.project.import_image(FsPath(p), Side(side))
                self.reload_layers()
            self._guard(run)

    def import_aligned(self) -> None:
        if not self._need_project():
            return
        f, _ = QFileDialog.getOpenFileName(self, "FRONT aligned image", "", IMG_FILTER)
        b, _ = QFileDialog.getOpenFileName(self, "BACK aligned image (same size)", "", IMG_FILTER) if f else ("", "")
        if not (f and b):
            return
        scale, ok = QInputDialog.getDouble(
            self, "Scale",
            "Pixels per mm (0 = leave unset).\n"
            "One scale is right only if these images are already square-on. "
            "You can set or change it later under Setup → Set physical scale.",
            0.0, 0.0, 5000.0, 3)
        if ok:
            self._guard(lambda: (self.project.import_prealigned_pair(FsPath(f), FsPath(b), scale or None),
                                 self.reload_layers()))

    def register_dialog(self) -> None:
        if not self._need_project():
            return
        reg = self.project.registration
        if reg and reg.method == "prealigned":
            QMessageBox.information(
                self, "Registration",
                "These images already share one pixel grid. Picking pairs replaces that with a "
                "homography: the front stays as it is, and the back is warped onto it.")
        try:
            dlg = RegistrationDialog(self.project, self)
        except ValueError as e:
            QMessageBox.warning(self, "Register", str(e))
            return
        if dlg.exec() == QDialog.DialogCode.Accepted:
            self.reload_layers()

    def scale_dialog(self) -> None:
        if not self._need_project():
            return
        if self.project.registration is None:
            QMessageBox.information(
                self, "Scale",
                "Register the two sides, or import an already-aligned pair, before setting a scale.")
            return
        try:
            dlg = ScaleDialog(self.project, self)
        except ValueError as e:
            QMessageBox.warning(self, "Scale", str(e))
            return
        if dlg.exec() == QDialog.DialogCode.Accepted:
            self.refresh_all()

    # ---- automated CV workflows --------------------------------------
    def run_auto_align(self, mode: str = "keypoints") -> None:
        """One-click RANSAC alignment (opens review confirmation before overwriting)."""
        if not self._need_project():
            return
        f_rec = self.project.primary_image(Side.FRONT)
        b_rec = self.project.primary_image(Side.BACK)
        if f_rec is None or b_rec is None:
            QMessageBox.warning(self, "Auto-Align", "Import both a front and back image first.")
            return
        QApplication.setOverrideCursor(Qt.CursorShape.WaitCursor)
        try:
            f_arr = imaging.load_rgba(self.project.image_path(f_rec))
            b_arr = imaging.load_rgba(self.project.image_path(b_rec))
            if mode == "vias":
                cfg = X.ExtractionConfig()
                fv = [(v.x_px, v.y_px) for v in X.detect_vias(f_arr, Side.FRONT, cfg)]
                bv = [(v.x_px, v.y_px) for v in X.detect_vias(b_arr, Side.BACK, cfg)]
                rep = R.auto_align_vias(fv, bv, (f_rec.width, f_rec.height), (b_rec.width, b_rec.height))
            else:
                rep = R.auto_align_images(f_arr, b_arr, mirror_back=None)
        except (R.RegistrationError, ValueError, OSError) as e:
            QApplication.restoreOverrideCursor()
            QMessageBox.warning(self, "Auto-Align failed", str(e))
            return
        finally:
            QApplication.restoreOverrideCursor()

        fit = rep.result.fit
        msg = (
            f"Method: {rep.method} (mirror_back={rep.mirror_back})\n"
            f"Matched: {rep.inlier_count} RANSAC inliers -> {len(rep.control_points)} spread control points\n"
            f"Residual: RMS {fit.rms_px:.3f} px (max {fit.max_px:.3f} px)\n\n"
            "Apply this registration to the project?"
        )
        if QMessageBox.question(self, "Apply Auto-Alignment?", msg) == QMessageBox.StandardButton.Yes:
            self.project.apply_registration(rep.result.registration, rep.control_points)
            self.reload_layers()
            self.statusBar().showMessage(f"Auto-aligned via {rep.method} (RMS {fit.rms_px:.2f} px).")

    def run_auto_extract(self, side_opt: str = "both") -> None:
        """One-click board-wide CV extraction of candidate vias, pads, traces & via pairs."""
        if not self._need_project():
            return
        if self.project.registration is None:
            QMessageBox.information(self, "Auto-Extract", "Align the board (Step 2) before running feature extraction.")
            return
        sides = [Side.FRONT, Side.BACK] if side_opt == "both" else [Side(side_opt)]
        cfg = X.ExtractionConfig()
        reg = self.project.registration
        ppmm = self.project.pixels_per_mm
        QApplication.setOverrideCursor(Qt.CursorShape.WaitCursor)
        try:
            results: dict[Side, X.ExtractionResult] = {}
            for side in sides:
                rgba = self._aligned_rgba(side)
                if rgba is None:
                    continue
                results[side] = X.extract_board_features(rgba, side=side, config=cfg, pixels_per_mm=ppmm, registration=reg)
            matches: list[X.ViaMatch] = []
            if Side.FRONT in results and Side.BACK in results:
                matches = X.match_cross_side_vias(
                    results[Side.FRONT].vias, results[Side.BACK].vias,
                    max_offset_px=cfg.via_match_max_offset_px, pixels_per_mm=ppmm,
                )
        finally:
            QApplication.restoreOverrideCursor()

        if not results:
            QMessageBox.warning(self, "Auto-Extract", "No aligned imagery found for the chosen side(s).")
            return

        summary_lines = [
            f"• {s.value.upper()}: {len(res.vias)} vias, {len(res.pads)} pads, {len(res.traces)} traces"
            for s, res in results.items()
        ]
        if matches:
            summary_lines.append(f"• Cross-side matched via pairs: {len(matches)}")
        summary_lines.append("\nImport all candidates tagged 'cv-auto' (capped below confirmed)?")
        if QMessageBox.question(self, "Import CV Candidates?", "\n".join(summary_lines)) == QMessageBox.StandardButton.Yes:
            counts = X.import_extraction_to_project(
                self.project,
                front=results.get(Side.FRONT),
                back=results.get(Side.BACK),
                via_matches=matches,
            )
            self.refresh_all()
            self.statusBar().showMessage(f"Imported cv-auto candidates: {counts}")

    def _aligned_rgba(self, side: Side):
        if not self.project or not self.project.registration:
            return None
        key = (side, self.project.registration.revision)
        if key in self._rgba_cache:
            return self._rgba_cache[key]
        rec = self.project.primary_image(side)
        if rec is None:
            return None
        p = self.project.aligned_path(rec)
        if not p.is_file():
            return None
        arr = imaging.load_rgba(p)
        self._rgba_cache[key] = arr
        return arr

    # ---- annotation & tracing tools ----------------------------------
    def active_side(self) -> Side:
        return Side(self.side_cb.currentText())

    def toggle_side(self) -> None:
        self.side_cb.setCurrentText(self.active_side().other.value)

    def _side_changed(self) -> None:
        if self.trace_pts and self.trace_side is not self.active_side():
            self.statusBar().showMessage("Finish the current trace (Enter) before switching sides.")
            self.side_cb.blockSignals(True)
            self.side_cb.setCurrentText(self.trace_side.value)
            self.side_cb.blockSignals(False)
            return
        self.refresh_all()

    def set_mode(self, mode: str) -> None:
        self.cancel()
        self.mode = mode
        # BoardView treats auto_trace like a click tool (crosshair cursor, no drag).
        self.view.set_mode("select" if mode == "select" else mode)
        if mode in self._mode_actions:
            self._mode_actions[mode].setChecked(True)
        hint = _MODE_HINTS.get(mode, "")
        self.mode_banner.setText(hint)
        if mode == "auto_trace":
            self.mode_banner.setStyleSheet(
                "background: #dbeafe; color: #1e3a8a; border-bottom: 1px solid #93c5fd; "
                "padding: 5px 10px; font-size: 12px; font-weight: 600;"
            )
        else:
            self.mode_banner.setStyleSheet(
                "background: #eff6ff; color: #1e3a8a; border-bottom: 1px solid #bfdbfe; "
                "padding: 5px 10px; font-size: 12px;"
            )
        self.statusBar().showMessage(hint)

    def new_net(self) -> None:
        if not self._need_project():
            return
        name, ok = QInputDialog.getText(self, "New net", "Net name:")
        if ok and name.strip():
            nid = self.project.create_net(name.strip())
            self.refresh_all()
            self.net_cb.setCurrentIndex(self.net_cb.findData(nid))

    def _next_label(self) -> tuple[str, bool]:
        if self.prompt_label_chk.isChecked():
            label, ok = QInputDialog.getText(self, "Label", "Label (e.g. U1.14 / V-023):")
            return label.strip(), ok
        cur = self.auto_label_edit.text().strip() or "N1"
        m = re.match(r"^(.*?)(\d+)$", cur)
        if m:
            prefix, num = m.group(1), m.group(2)
            nxt = f"{prefix}{int(num) + 1:0{len(num)}d}"
        else:
            nxt = f"{cur}2"
        self.auto_label_edit.setText(nxt)
        return cur, True

    def on_click(self, x: float, y: float) -> None:
        p = self.project
        if not p or not p.registration:
            self.statusBar().showMessage("Align the board (Step 2) or import an aligned pair before annotating.")
            return
        side, r = self.active_side(), p.repo
        grid = self.grid_px.value() if self.snap_grid.isChecked() else None
        radius = self.view.pixel_radius(10)
        conf = Confidence(self.conf_cb.currentText())

        if self.mode in ("node", "pair"):
            s = snap_point(x, y, radius=radius, grid=grid, snap_nodes=False, snap_endpoints=False)
            label, ok = self._next_label()
            if not ok:
                return
            if self.mode == "node":
                p.create_node(NodeType(self.node_type_cb.currentText()), side, s.x, s.y, label, conf,
                              self.net_cb.currentData())
            else:
                p.create_via_pair(NodeType(self.pair_type_cb.currentText()), side, s.x, s.y, label, conf)
            self.refresh_all()

        elif self.mode == "trace":
            nodes = [(n.id, n.x_px, n.y_px) for n in r.nodes(side) if n.confidence is not Confidence.REJECTED]
            ends = [(q.id, *pt) for q in r.paths(side)
                    if q.status is not Confidence.REJECTED and q.points
                    for pt in (q.points[0], q.points[-1])]
            s = snap_point(x, y, radius=radius, nodes=nodes, endpoints=ends, grid=grid,
                           snap_nodes=self.snap_node.isChecked(), snap_endpoints=self.snap_end.isChecked())
            self.trace_side = side
            self.trace_pts.append((s.x, s.y))
            self.trace_snaps.append(s.ref_id if s.kind == "node" else None)
            self.view.set_overlay(self.trace_pts)
            self.statusBar().showMessage(
                f"{side.value} trace: {len(self.trace_pts)} points ({s.kind} snap). Enter/Right-click to finish."
            )

        elif self.mode == "auto_trace":
            rgba = self._aligned_rgba(side)
            if rgba is None:
                self.statusBar().showMessage(f"No aligned {side.value} image available for Auto-Trace.")
                return
            active_nodes = [n for n in r.nodes(side) if n.confidence is not Confidence.REJECTED and n.id is not None]
            snap_targets = [(str(n.id), n.x_px, n.y_px, 14.0) for n in active_nodes]
            traces = X.auto_trace_from_seed(
                rgba, (x, y), side=side,
                pixels_per_mm=p.pixels_per_mm,
                registration=p.registration,
                snap_targets=snap_targets,
            )
            if not traces:
                self.statusBar().showMessage(
                    "Auto-Trace: no bounded copper trace found at that click (try clicking directly on copper)."
                )
                return
            net_id = self.net_cb.currentData()
            created = 0
            for tr in traces:
                s_id = int(tr.start_feature) if tr.start_feature and tr.start_feature.isdigit() else None
                e_id = int(tr.end_feature) if tr.end_feature and tr.end_feature.isdigit() else None
                status = Confidence.LIKELY if (s_id is not None and e_id is not None) else Confidence.POSSIBLE
                p.create_path(side, list(tr.points), net_id, status, s_id, e_id, evidence="cv-auto:seed")
                created += 1
            self.refresh_all()
            self.statusBar().showMessage(
                f"Auto-Trace saved {created} trace segment(s) on {side.value} (tagged cv-auto:seed)."
            )

        elif self.mode == "measure":
            if self.measure_done:
                self.measure_pts, self.measure_done = [], False
            self.measure_pts.append((x, y))
            self.view.set_overlay(self.measure_pts, "#ffd740")
            self._show_measure()

    def _show_measure(self) -> None:
        L = to_length(polyline_length(self.measure_pts), self.project.pixels_per_mm)
        self.statusBar().showMessage(f"{len(self.measure_pts)} points · {format_length(L)}")

    def finish(self) -> None:
        if self.mode == "trace" and self.trace_pts:
            if len(self.trace_pts) < 2:
                self.statusBar().showMessage("A trace needs at least two points.")
                return
            self.project.create_path(self.trace_side, self.trace_pts, self.net_cb.currentData(),
                                     Confidence(self.conf_cb.currentText()),
                                     self.trace_snaps[0], self.trace_snaps[-1])
            self.cancel()
            self.refresh_all()
            self.statusBar().showMessage("Trace saved. Press Tab to flip sides and continue from a via.")
        elif self.mode == "measure" and self.measure_pts:
            self.measure_done = True

    def cancel(self) -> None:
        self.trace_pts, self.trace_snaps, self.trace_side = [], [], None
        self.measure_pts, self.measure_done = [], False
        self.view.set_overlay([])

    def undo_point(self) -> None:
        for pts in (self.trace_pts, self.measure_pts):
            if pts and (pts is self.measure_pts) == (self.mode == "measure"):
                pts.pop()
                if pts is self.trace_pts:
                    self.trace_snaps.pop()
                    self.view.set_overlay(pts)
                else:
                    self.view.set_overlay(pts, "#ffd740")
                return

    def on_cursor(self, x: float, y: float) -> None:
        if self.project and self.project.registration and self.mode not in ("trace", "measure"):
            mm = canvas_to_mm(self.project.registration, x, y)
            self.statusBar().showMessage(
                f"x={x:.1f} y={y:.1f} px" + (f"   ({mm[0]:.3f}, {mm[1]:.3f}) mm" if mm else "")
            )

    def on_selected(self, kind: str, id_: int) -> None:
        self.props.show_object(kind, id_)
        self.view.highlight(kind, id_)
        if kind:
            self.right_tabs.setCurrentWidget(self.props)

    def focus_object(self, kind: str, id_: int) -> None:
        if not self.project:
            return
        r = self.project.repo
        if kind == "node" and (n := r.get_node(id_)):
            self.side_cb.setCurrentText(n.side.value)
            self.view.focus_point(n.x_px, n.y_px)
        elif kind == "path" and (p := r.get_path(id_)) and p.points:
            self.side_cb.setCurrentText(p.side.value)
            mid = p.points[len(p.points) // 2]
            self.view.focus_point(mid[0], mid[1])
        elif kind == "via":
            vp = next((v for v in r.via_pairs() if v.id == id_), None)
            if vp and (n := r.get_node(vp.front_node_id)):
                self.view.focus_point(n.x_px, n.y_px)
        self.on_selected(kind, id_)

    def focus_triage_item(self, side: str, x_px, y_px, entity_ref: str) -> None:
        if not self.project:
            return
        if side in (Side.FRONT.value, Side.BACK.value) and self.active_side().value != side:
            self.side_cb.setCurrentText(side)
        if x_px is not None and y_px is not None:
            self.view.focus_point(float(x_px), float(y_px))
        if ":" in entity_ref:
            k, raw_id = entity_ref.split(":", 1)
            if raw_id.isdigit():
                kind_map = {"node": "node", "path": "path", "net": "net", "via_pair": "via"}
                if k in kind_map:
                    self.on_selected(kind_map[k], int(raw_id))

    def on_node_moved(self, node_id: int, x: float, y: float) -> None:
        self.project.move_node(node_id, x, y)
        self.refresh_all()
        self.view.highlight("node", node_id)

    # ---- refresh ------------------------------------------------------
    def refresh_all(self) -> None:
        if not self.project:
            self._update_workflow_bar(None)
            return
        r = self.project.repo
        nets = r.nets()
        cur = self.net_cb.currentData()
        self.net_cb.blockSignals(True)
        self.net_cb.clear()
        self.net_cb.addItem("(no net)", None)
        for n in nets:
            self.net_cb.addItem(n.name, n.id)
        self.net_cb.setCurrentIndex(max(0, self.net_cb.findData(cur)))
        self.net_cb.blockSignals(False)
        self.view.refresh_annotations(r.nodes(), r.paths(), nets, self.active_side(),
                                      self.show_other.isChecked(), self.show_rej.isChecked())
        self.objects.rebuild(self.project)
        triage = self.triage_panel.rebuild(self.project)
        self._update_workflow_bar(triage)
        if self.props.kind:
            self.props.show_object(self.props.kind, self.props.id)

    # ---- analysis -----------------------------------------------------
    def _text(self, title: str, text: str) -> None:
        d = QDialog(self)
        d.setWindowTitle(title)
        d.resize(780, 540)
        box = QPlainTextEdit(text)
        box.setReadOnly(True)
        box.setLineWrapMode(QPlainTextEdit.LineWrapMode.NoWrap)
        lay = QVBoxLayout(d)
        lay.addWidget(box)
        d.exec()

    def triage_report(self) -> None:
        if self._need_project():
            triage = C.build_bench_triage(self.project.repo, ANY_EVIDENCE)
            self._text("Lab Triage & Open Checks Queue", triage.format_markdown())

    def validate(self, include) -> None:
        if self._need_project():
            self._text("Connectivity validation", export.connectivity_report(self.project.repo, include))

    def propagate(self) -> None:
        if not self._need_project():
            return
        r = self.project.repo
        G = C.build_graph(r.nodes(), r.paths(), r.via_pairs(), LIKELY_OR_BETTER)
        m = C.propagate_nets(G)
        if m and QMessageBox.question(
                self, "Propagate nets",
                f"Assign nets to {len(m)} unassigned node(s) that sit in single-net islands "
                "of likely/confirmed copper?") == QMessageBox.StandardButton.Yes:
            with r.transaction():
                for nid, net in m.items():
                    r.update_node(nid, net_id=net)
            self.refresh_all()
        elif not m:
            QMessageBox.information(self, "Propagate nets", "Nothing to propagate.")

    def length_report(self) -> None:
        if self._need_project():
            self._text("Trace lengths", export.length_report(self.project.repo, self.project.pixels_per_mm))

    def feature_report(self) -> None:
        if self._need_project():
            self._text("Feature count", export.feature_report(self.project.repo))

    # ---- export / import ---------------------------------------------
    def export_json(self) -> None:
        if self._need_project():
            p, _ = QFileDialog.getSaveFileName(self, "Export JSON", "prew_export.json", "JSON (*.json)")
            if p:
                self._guard(lambda: export.export_json(self.project.repo, FsPath(p)))

    def export_csv(self) -> None:
        if self._need_project():
            d = QFileDialog.getExistingDirectory(self, "Export CSV to folder")
            if d:
                self._guard(lambda: export.export_csv(self.project.repo, FsPath(d)))

    def export_graphml(self) -> None:
        if self._need_project():
            p, _ = QFileDialog.getSaveFileName(self, "Export GraphML", "connectivity.graphml", "GraphML (*.graphml)")
            if p:
                self._guard(lambda: export.export_graphml(self.project.repo, FsPath(p)))

    def export_ods(self) -> None:
        if self._need_project():
            default_name = f"{self.project.repo.project_info().name}_pinout.ods"
            p, _ = QFileDialog.getSaveFileName(self, "Export ODS workbook", default_name,
                                               "OpenDocument Spreadsheet (*.ods)")
            if p:
                self._guard(lambda: (
                    export.export_ods(self.project.repo, FsPath(p)),
                    self.statusBar().showMessage(f"Exported ODS workbook to {p}"),
                ))

    def export_kicad(self) -> None:
        if self._need_project():
            default_name = f"{self.project.repo.project_info().name}.net"
            p, _ = QFileDialog.getSaveFileName(self, "Export KiCad netlist", default_name, "KiCad Netlist (*.net)")
            if p:
                self._guard(lambda: (
                    export.export_kicad_netlist(self.project.repo, FsPath(p)),
                    self.statusBar().showMessage(f"Exported KiCad netlist to {p}"),
                ))

    def export_spice(self) -> None:
        if self._need_project():
            default_name = f"{self.project.repo.project_info().name}.cir"
            p, _ = QFileDialog.getSaveFileName(self, "Export SPICE netlist", default_name, "SPICE Netlist (*.cir)")
            if p:
                self._guard(lambda: (
                    export.export_spice_netlist(self.project.repo, FsPath(p)),
                    self.statusBar().showMessage(f"Exported SPICE netlist to {p}"),
                ))

    def export_html_dashboard(self) -> None:
        if self._need_project():
            default_name = f"{self.project.repo.project_info().name}_dashboard.html"
            p, _ = QFileDialog.getSaveFileName(self, "Export Lab Dashboard", default_name, "HTML (*.html)")
            if p:
                self._guard(lambda: (
                    export.export_html_dashboard(self.project.repo, FsPath(p)),
                    self.statusBar().showMessage(f"Exported Lab Dashboard to {p}"),
                ))

    def export_bench_pack(self) -> None:
        if self._need_project():
            d = QFileDialog.getExistingDirectory(self, "Export full Lab Bench Pack to folder")
            if d:
                self._guard(lambda: (
                    export.export_bench_pack(self.project, FsPath(d)),
                    self.statusBar().showMessage(f"Published Lab Bench Pack to {d}"),
                ))

    def import_json(self) -> None:
        if not self._need_project():
            return
        p, _ = QFileDialog.getOpenFileName(self, "PREW JSON", "", "JSON (*.json)")
        if p:
            import json
            self._guard(lambda: (export.restore_annotations(self.project, json.loads(FsPath(p).read_text("utf-8"))),
                                 self.refresh_all()))

    def import_legacy(self) -> None:
        if not self._need_project():
            return
        p, _ = QFileDialog.getOpenFileName(self, "Legacy file", "", "Legacy (*.sqlite3 *.db *.json)")
        if not p:
            return

        def run():
            path = FsPath(p)
            res = export.import_viewer_json(self.project, path) if path.suffix == ".json" else \
                export.import_workbench_db(self.project, path)
            self.refresh_all()
            self.statusBar().showMessage(f"Imported {res}")
        self._guard(run)

    def closeEvent(self, e) -> None:
        if self.project:
            self.project.close()
        super().closeEvent(e)
