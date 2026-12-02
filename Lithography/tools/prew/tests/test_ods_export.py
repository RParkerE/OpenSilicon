"""Tests for research-grade OpenDocument Spreadsheet (.ods) pin mapping & trace export."""
import xml.etree.ElementTree as ET
import zipfile

import pytest

from prew import export, registration as R
from prew.models import Confidence, ControlPoint, NodeType, Side
from prew.ods_export import export_ods
from tests.test_connectivity import board

NS = {
    "office": "urn:oasis:names:tc:opendocument:xmlns:office:1.0",
    "table": "urn:oasis:names:tc:opendocument:xmlns:table:1.0",
    "text": "urn:oasis:names:tc:opendocument:xmlns:text:1.0",
    "manifest": "urn:oasis:names:tc:opendocument:xmlns:manifest:1.0",
    "config": "urn:oasis:names:tc:opendocument:xmlns:config:1.0",
}
T_NS = NS["table"]
O_NS = NS["office"]


def _read_sheets(ods_path):
    with zipfile.ZipFile(ods_path) as zf:
        root = ET.fromstring(zf.read("content.xml"))
    sheets = {}
    for tbl in root.findall(".//table:table", NS):
        name = tbl.attrib[f"{{{T_NS}}}name"]
        rows = []
        for row in tbl.findall(".//table:table-row", NS):
            vals = []
            for cell in row.findall("table:table-cell", NS):
                txt = "\n".join("".join(p.itertext()) for p in cell.findall("text:p", NS))
                vals.append({
                    "text": txt,
                    "style": cell.attrib.get(f"{{{T_NS}}}style-name", ""),
                    "type": cell.attrib.get(f"{{{O_NS}}}value-type", ""),
                    "value": cell.attrib.get(f"{{{O_NS}}}value"),
                    "formula": cell.attrib.get(f"{{{T_NS}}}formula"),
                })
            rows.append(vals)
        sheets[name] = rows
    return sheets


def test_ods_package_conforms_to_odf_spec(project, tmp_path):
    board(project)
    out = export.export_ods(project.repo, tmp_path / "pinout")
    assert out.suffix == ".ods" and out.exists()

    with zipfile.ZipFile(out) as zf:
        infos = zf.infolist()
        # ODF 1.2 §3.3: mimetype must be first entry and stored uncompressed
        assert infos[0].filename == "mimetype"
        assert infos[0].compress_type == zipfile.ZIP_STORED
        assert zf.read("mimetype") == b"application/vnd.oasis.opendocument.spreadsheet"

        names = set(zf.namelist())
        assert {"META-INF/manifest.xml", "meta.xml", "styles.xml", "settings.xml", "content.xml"} <= names
        for xml_name in ("META-INF/manifest.xml", "meta.xml", "styles.xml", "settings.xml", "content.xml"):
            ET.fromstring(zf.read(xml_name))

        settings = ET.fromstring(zf.read("settings.xml"))
        frozen = [el.text for el in settings.findall(".//config:config-item", NS)
                  if el.attrib.get(f"{{{NS['config']}}}name") == "VerticalSplitPosition"]
        assert frozen and any(int(v) == 3 for v in frozen)


def test_ods_pin_mapping_natural_sort_connections_and_mm(project, tmp_path, images):
    project.import_image(images[0], Side.FRONT)
    project.import_image(images[1], Side.BACK)
    pts = [ControlPoint(None, x * 10, 120 - y * 10, 200 - x * 10, 120 - y * 10, label=f"FID{i+1}")
           for i, (x, y) in enumerate([(0, 0), (20, 0), (20, 12), (0, 12), (10, 6), (5, 3)])]
    project.apply_registration(R.register(pts, (200, 120), (200, 120)).registration, pts)
    project.set_scale(10.0)

    fcs = project.create_net("FCS+", Confidence.CONFIRMED)
    gnd = project.create_net("GND", Confidence.CONFIRMED)
    p10 = project.create_node(NodeType.COMPONENT_PIN, Side.FRONT, 20.0, 40.0, "U1.10",
                              Confidence.CONFIRMED, fcs, "continuity", "Focus+")
    p2 = project.create_node(NodeType.COMPONENT_PIN, Side.FRONT, 10.0, 40.0, "U1.2",
                             Confidence.LIKELY, gnd, "visual")
    cn = project.create_node(NodeType.CONNECTOR_PIN, Side.BACK, 120.0, 40.0, "CN1003.43",
                             Confidence.CONFIRMED, fcs, "continuity")
    project.create_via_pair(NodeType.VIA, Side.FRONT, 70.0, 40.0, "V1", Confidence.CONFIRMED)
    vp = project.repo.via_pairs()[0]
    project.move_node(vp.back_node_id, 72.0, 41.0)  # simulate 2.24 px residual offset

    project.create_path(Side.FRONT, [(20.0, 40.0), (70.0, 40.0)], fcs, Confidence.CONFIRMED, p10, vp.front_node_id)
    project.create_path(Side.BACK, [(72.0, 41.0), (120.0, 40.0)], fcs, Confidence.CONFIRMED, vp.back_node_id, cn)
    project.create_path(Side.FRONT, [(10.0, 40.0), (10.0, 90.0)], gnd, Confidence.POSSIBLE, p2, None)

    out = export_ods(project.repo, tmp_path / "uj240_pinout.ods")
    sheets = _read_sheets(out)
    assert list(sheets.keys()) == [
        "Overview", "Pin Mapping", "Netlist", "Trace Definitions",
        "Via Pairs", "Validation & Checks", "Registration",
    ]

    # Pin Mapping: natural sort puts CN1003.43 first, then U1.2 before U1.10 (NOT U1.10 before U1.2)
    pin_rows = sheets["Pin Mapping"][3:]
    labels = [r[2]["text"] for r in pin_rows]
    assert labels.index("U1.2") < labels.index("U1.10")
    row_u10 = next(r for r in pin_rows if r[2]["text"] == "U1.10")
    assert row_u10[1]["text"] == "U1"                    # parsed RefDes
    assert row_u10[5]["text"] == "FCS+"                  # Net
    assert "CN1003.43" in row_u10[6]["text"]             # graph-derived cross-side connection!
    assert float(row_u10[11]["value"]) == pytest.approx(2.0)   # x_mm = 20 / 10
    assert float(row_u10[12]["value"]) == pytest.approx(8.0)   # y_mm = (120 - 40) / 10
    assert row_u10[13]["style"] == "badge_confirmed"

    # Netlist: live OpenFormula total row and per-net front+back formula
    net_rows = sheets["Netlist"][3:]
    row_fcs = next(r for r in net_rows if r[1]["text"] == "FCS+")
    assert row_fcs[4]["text"] == "OK"
    assert row_fcs[10]["formula"].startswith("of:=")
    assert float(row_fcs[11]["value"]) == pytest.approx((50.0 + (48.0**2 + 1.0**2) ** 0.5) / 10.0, rel=1e-3)
    assert net_rows[-1][0]["text"] == "TOTAL"
    assert net_rows[-1][6]["formula"].startswith("of:=SUM(")

    # Trace Definitions: closed vs open attachment & polyline coordinates + SUM footer
    tr_rows = sheets["Trace Definitions"][3:]
    atts = {r[5]["text"] for r in tr_rows[:-1]}
    assert {"Closed", "End open"} <= atts
    assert tr_rows[-1][0]["text"] == "TOTAL"
    assert tr_rows[-1][1]["formula"].startswith("of:=SUM(")

    # Via Pairs: dx=2.0, dy=1.0, offset=sqrt(5) px & average footer
    vp_rows = sheets["Via Pairs"][3:]
    assert float(vp_rows[0][7]["value"]) == pytest.approx(2.0)
    assert float(vp_rows[0][8]["value"]) == pytest.approx(1.0)
    assert float(vp_rows[0][9]["value"]) == pytest.approx(5.0 ** 0.5, rel=1e-3)
    assert vp_rows[-1][1]["formula"].startswith("of:=AVERAGE(")

    # Validation & Checks: flags the dangling trace on GND
    val_rows = sheets["Validation & Checks"][3:]
    assert any(r[2]["text"] == "DANGLING_PATH" for r in val_rows)

    # Registration: all 6 control points archived with finite residuals and LOO
    reg_rows = sheets["Registration"][3:]
    assert len(reg_rows) == 6
    assert reg_rows[0][2]["text"] == "FID1"
    assert float(reg_rows[0][7]["value"]) < 1e-3
    assert float(reg_rows[0][8]["value"]) < 1e-3


def test_ods_empty_project_and_exclude_rejected(project, tmp_path):
    # Empty unregistered project exports cleanly with zero errors
    empty_ods = export_ods(project.repo, tmp_path / "empty.ods")
    sheets = _read_sheets(empty_ods)
    assert len(sheets) == 7
    assert "No structural connectivity issues" in sheets["Validation & Checks"][3][0]["text"]

    # include_rejected=False omits rejected nodes/traces from Pin Mapping & Trace Definitions
    b = board(project)
    project.repo.update_node(b["D"], confidence=Confidence.REJECTED)
    project.repo.update_path(b["t3"], status=Confidence.REJECTED)
    filtered = export_ods(project.repo, tmp_path / "filtered.ods", include_rejected=False)
    fsheets = _read_sheets(filtered)
    pin_labels = [r[2]["text"] for r in fsheets["Pin Mapping"][3:]]
    assert "D" not in pin_labels
    assert len(fsheets["Trace Definitions"][3:]) == 4  # 3 kept traces + 1 TOTAL footer
