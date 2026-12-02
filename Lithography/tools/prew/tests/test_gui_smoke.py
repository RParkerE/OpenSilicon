"""Headless GUI smoke test: drives the real MainWindow through the full workflow."""
import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import pytest

pytest.importorskip("PySide6")
from PySide6.QtWidgets import QApplication, QMessageBox

from prew import export as reports
from prew.gui.main_window import MainWindow
from prew.gui.registration_dialog import RegistrationDialog
from prew.models import Confidence, NodeType, Side


@pytest.fixture(scope="module")
def app():
    return QApplication.instance() or QApplication([])


def test_full_workflow(app, tmp_path, images, monkeypatch):
    from prew.project import Project
    win = MainWindow()
    win.show()
    win.set_project(Project.create(tmp_path, "smoke"))
    win.project.import_prealigned_pair(*images, pixels_per_mm=10.0)
    win.reload_layers()
    assert len(win.view.layers) == 2 and win.view.sceneRect().width() == 200

    # annotate through the same handlers the UI uses
    win.mode = "pair"
    monkeypatch.setattr("prew.gui.main_window.QInputDialog.getText", lambda *a, **k: ("V1", True))
    win.on_click(100, 60)
    win.mode = "node"; win.on_click(20, 60)
    nets = win.project.repo.nodes()
    pad = next(n for n in nets if n.type is NodeType.PIN)
    via_f = next(n for n in nets if n.type is NodeType.VIA and n.side is Side.FRONT)
    win.mode = "trace"
    win.on_click(21, 61)             # snaps to pin
    win.on_click(60, 60)
    win.on_click(101, 61)            # snaps to via
    win.finish()
    path = win.project.repo.paths()[0]
    assert (path.start_node_id, path.end_node_id) == (pad.id, via_f.id)
    assert path.points[0] == (pad.x_px, pad.y_px)

    win.on_selected("node", pad.id)
    assert win.props.isEnabled()
    win.props.conf.setCurrentText("confirmed"); win.props.apply()
    assert win.project.repo.get_node(pad.id).confidence is Confidence.CONFIRMED

    win.on_node_moved(via_f.id, 105, 62)
    assert win.project.repo.get_path(path.id).points[-1] == (105, 62)

    win.mode = "measure"; win.on_click(0, 0); win.on_click(30, 40)
    assert "50.0 px = 5.000 mm" in win.statusBar().currentMessage()

    assert "Graph:" in reports.connectivity_report(win.project.repo)
    win.close()


def test_registration_dialog_asks_for_clicks_only(app, tmp_path, images):
    from PySide6.QtWidgets import QDoubleSpinBox

    from prew.models import ControlPoint, Side
    from prew.project import Project
    p = Project.create(tmp_path, "reg")
    p.import_image(images[0], Side.FRONT); p.import_image(images[1], Side.BACK)
    dlg = RegistrationDialog(p)
    assert dlg.findChildren(QDoubleSpinBox) == []
    dlg.points = [ControlPoint(None, x * 10, 120 - y * 10, 200 - x * 10, 120 - y * 10)
                  for x, y in [(0, 0), (20, 0), (20, 12), (0, 12), (10, 6), (5, 3)]]
    dlg._redraw()
    shown = " ".join((dlg.windowTitle(), dlg.status.text(), dlg.summary.text(), dlg.mirror.text()))
    assert "mm" not in shown.lower()
    assert dlg.apply_btn.isEnabled() and "front pixels" in dlg.summary.text()
    dlg._apply()
    reg = p.registration
    assert reg.method == "homography" and reg.mirror_back
    assert (reg.width, reg.height) == (200, 120) and reg.pixels_per_mm is None
    assert len(p.repo.control_points()) == 6
    p.close()


def test_scale_dialog_is_a_separate_step(app, tmp_path, images, monkeypatch):
    from prew.gui.scale_dialog import ScaleDialog
    from prew.models import ControlPoint, Side
    from prew.project import Project
    from prew import registration as R
    monkeypatch.setattr(QMessageBox, "information", staticmethod(lambda *a, **k: None))
    p = Project.create(tmp_path, "scale")
    p.import_image(images[0], Side.FRONT); p.import_image(images[1], Side.BACK)
    pts = [ControlPoint(None, x * 10, 120 - y * 10, 200 - x * 10, 120 - y * 10)
           for x, y in [(0, 0), (20, 0), (20, 12), (0, 12)]]
    p.apply_registration(R.register(pts, (200, 120), (200, 120)).registration, pts)
    dlg = ScaleDialog(p)
    assert dlg._ready is False
    dlg.xmin.setValue(4)                       # an origin alone is not a scale
    dlg._apply()
    assert p.registration.pixels_per_mm is None and dlg.result() != dlg.DialogCode.Accepted
    dlg.xmin.setValue(0)
    dlg.clicks = [(0.0, 60.0), (100.0, 60.0)]
    dlg.length.setValue(10)
    dlg._use_distance()
    assert dlg.ppmm.value() == pytest.approx(10)          # 100 px over 10 mm
    dlg._apply()
    assert p.registration.pixels_per_mm == pytest.approx(10)
    assert p.registration.xmin == 0 and p.registration.ymax == pytest.approx(12)
    p.close()


def test_new_and_open_flows(app, tmp_path, images, monkeypatch):
    import prew.gui.main_window as mw
    answers = {"q": QMessageBox.StandardButton.Yes}
    monkeypatch.setattr(mw.QMessageBox, "question", staticmethod(lambda *a, **k: answers["q"]))
    monkeypatch.setattr(mw.QFileDialog, "getOpenFileNames", staticmethod(lambda *a, **k: ([str(images[0])], "")))
    monkeypatch.setattr(mw.QInputDialog, "getItem", staticmethod(lambda *a, **k: ("front", True)))
    win = MainWindow()
    folder = tmp_path / "plain"; folder.mkdir()
    win.open_project(folder)                                     # plain folder -> offered a new project, no error
    assert win.project and (folder / "project.sqlite3").exists()
    assert len(win.project.repo.images()) == 1                   # and images imported in the same flow
    win.close()


def test_ux_workflow_auto_trace_rapid_labels_and_triage(app, tmp_path):
    import cv2
    import numpy as np
    from prew import imaging
    from prew.project import Project

    # Build a clean synthetic green PCB with a horizontal bright copper trace for single-click auto-trace.
    img = np.zeros((160, 240, 4), dtype=np.uint8)
    img[:, :, :3] = (24, 96, 42)
    img[:, :, 3] = 255
    cv2.line(img, (30, 80), (200, 80), (110, 200, 120, 255), thickness=5)
    f_path, b_path = tmp_path / "f.png", tmp_path / "b.png"
    imaging.save_rgba(img, f_path)
    imaging.save_rgba(img, b_path)

    win = MainWindow()
    win.show()
    # Verify clear, workflow-oriented tab names separating Manual vs Auto tools.
    left_names = [win.left_tabs.tabText(i) for i in range(win.left_tabs.count())]
    right_names = [win.right_tabs.tabText(i) for i in range(win.right_tabs.count())]
    assert left_names == ["Manual Trace", "Auto Tools", "Board View"]
    assert right_names[1:] == ["Inspector", "Board Items"]
    assert "Bench Checks" in right_names[0]

    proj = Project.create(tmp_path, "ux_board")
    proj.import_prealigned_pair(f_path, b_path, pixels_per_mm=10.0)
    win.set_project(proj)
    assert "Aligned" in win.step_align_btn.text()
    assert "10.00 px/mm" in win.step_scale_btn.text()

    # Rapid-fire auto-increment placement without modal dialogs!
    win.prompt_label_chk.setChecked(False)
    win.auto_label_edit.setText("U1.1")
    win.set_mode("node")
    win.on_click(30.5, 80.5)
    win.on_click(200.5, 80.5)
    labels = [n.label for n in proj.repo.nodes()]
    assert labels == ["U1.1", "U1.2"]
    assert win.auto_label_edit.text() == "U1.3"

    # Single-click Seed Auto-Trace mode connects the two pins automatically!
    win.set_mode("auto_trace")
    assert "AUTO-TRACE" in win.mode_banner.text()
    win.on_click(115.5, 80.5)
    paths = proj.repo.paths()
    assert len(paths) >= 1
    assert paths[0].evidence == "cv-auto:seed"
    assert paths[0].start_node_id is not None and paths[0].end_node_id is not None

    # Live Triage panel updates and clicking/focusing jumps straight to an entity & opens Inspector!
    assert win.triage_panel.tree.topLevelItemCount() >= 1
    first_node = proj.repo.nodes()[0]
    win.focus_triage_item("front", first_node.x_px, first_node.y_px, f"node:{first_node.id}")
    assert win.right_tabs.currentWidget() is win.props
    # 1-click quick Confirm verdict!
    win.props._quick_status(Confidence.CONFIRMED)
    assert proj.repo.get_node(first_node.id).confidence is Confidence.CONFIRMED
    win.close()

