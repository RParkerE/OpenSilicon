"""Tests for automated registration, seed auto-trace, bench triage, EDA/HTML exports, and CLI."""
from __future__ import annotations

import json
import math

import cv2
import numpy as np
import pytest

from prew import cli, connectivity as C, export as E, extraction as X, imaging, registration as R
from prew.models import Confidence, NodeType, Side
from prew.project import Project


def _textured_pcb(w: int = 320, h: int = 240, seed: int = 7) -> np.ndarray:
    """Create a rich synthetic PCB image with plenty of corners for AKAZE/ORB testing."""
    rng = np.random.default_rng(seed)
    img = np.zeros((h, w, 4), dtype=np.uint8)
    img[:, :, 0] = 28
    img[:, :, 1] = 92
    img[:, :, 2] = 44
    img[:, :, 3] = 255
    # High-contrast silkscreen/copper grid, IC footprints, and fiducials.
    for _ in range(45):
        x0 = int(rng.integers(15, w - 35))
        y0 = int(rng.integers(15, h - 35))
        rw = int(rng.integers(8, 28))
        rh = int(rng.integers(8, 24))
        col = tuple(int(c) for c in rng.integers(130, 245, size=3)) + (255,)
        cv2.rectangle(img, (x0, y0), (x0 + rw, y0 + rh), col, thickness=2)
        cv2.circle(img, (x0 + rw // 2, y0 + rh // 2), 3, (240, 230, 180, 255), thickness=-1)
    for _ in range(30):
        x1, y1 = int(rng.integers(10, w - 10)), int(rng.integers(10, h - 10))
        x2, y2 = int(rng.integers(10, w - 10)), int(rng.integers(10, h - 10))
        cv2.line(img, (x1, y1), (x2, y2), (180, 220, 175, 255), thickness=2)
    return img


def test_auto_align_images_detects_mirror_and_recovers_transform():
    front = _textured_pcb(320, 240, seed=42)
    h, w = front.shape[:2]
    # Simulate a slightly rotated/shifted back capture that is horizontally mirrored.
    ang = math.radians(3.5)
    c, s = math.cos(ang), math.sin(ang)
    cx, cy = w / 2.0, h / 2.0
    M = np.array([
        [c, -s, cx - c * cx + s * cy + 5.0],
        [s,  c, cy - s * cx - c * cy - 4.0],
        [0.0, 0.0, 1.0],
    ], dtype=np.float64)
    # Create back_mirrored = warp(front, inv(M)), then un-mirror horizontally to make raw back scan.
    back_mirrored = cv2.warpPerspective(front, np.linalg.inv(M), (w, h), borderValue=(28, 92, 44, 255))
    back_raw = cv2.flip(back_mirrored, 1)

    report = R.auto_align_images(front, back_raw, mirror_back=None)
    assert report.mirror_back is True
    assert report.inlier_count >= 10
    assert len(report.control_points) >= 6
    assert report.result.fit.rms_px < 1.5
    assert report.result.fit.loo_px is not None
    assert float(np.nanmax(report.result.fit.loo_px)) < 2.5


def test_auto_align_vias_matches_mirrored_constellation_with_outliers():
    w, h = 400, 300
    front_vias = [
        (45.0, 40.0), (110.0, 52.0), (195.0, 38.0), (310.0, 48.0),
        (60.0, 135.0), (165.0, 160.0), (275.0, 140.0), (355.0, 175.0),
        (50.0, 250.0), (150.0, 265.0), (260.0, 245.0), (345.0, 260.0),
    ]
    # Map front -> mirrored back via small rotation + shift, then reflect x -> w - x for raw back.
    ang = math.radians(-2.5)
    c, s = math.cos(ang), math.sin(ang)
    back_raw = []
    for fx, fy in front_vias:
        mx = c * (fx - 200.0) - s * (fy - 150.0) + 206.0
        my = s * (fx - 200.0) + c * (fy - 150.0) + 147.0
        back_raw.append((w - mx, my))
    # Add 2 false-positive distractor vias on each side.
    front_noisy = front_vias + [(12.0, 12.0), (388.0, 288.0)]
    back_noisy = back_raw + [(15.0, 290.0), (390.0, 10.0)]

    report = R.auto_align_vias(front_noisy, back_noisy, (w, h), (w, h), mirror_back=True)
    assert report.method == "via_constellation_ransac"
    assert report.inlier_count >= 10
    assert report.result.fit.rms_px < 1.0


def test_auto_trace_from_seed_and_cv_import(project):
    h, w = 180, 260
    img = np.zeros((h, w, 4), dtype=np.uint8)
    img[:, :, :3] = (24, 96, 42)
    img[:, :, 3] = 255
    # Draw an L-shaped bright copper trace from (40, 60) -> (180, 60) -> (180, 130).
    pts_draw = np.array([[40, 60], [180, 60], [180, 130]], dtype=np.int32)
    cv2.polylines(img, [pts_draw], False, (105, 195, 118, 255), thickness=5)

    targets = [("P-F001", 40.5, 60.5, 10.0), ("P-F002", 180.5, 130.5, 10.0)]
    traces = X.auto_trace_from_seed(img, (110.5, 60.5), Side.FRONT, snap_targets=targets)
    assert len(traces) >= 1
    longest = max(traces, key=lambda t: t.length.px)
    assert longest.length.px > 140.0
    assert {longest.start_feature, longest.end_feature} == {"P-F001", "P-F002"}
    assert longest.confidence is Confidence.LIKELY

    # Verify import_extraction_to_project tags cv-auto and never promotes to CONFIRMED.
    res = X.ExtractionResult(side=Side.FRONT, vias=[], pads=[], traces=traces)
    counts = X.import_extraction_to_project(project, front=res)
    assert counts["traces"] == len(traces)
    for p in project.repo.paths():
        assert p.evidence == "cv-auto"
        assert p.status is not Confidence.CONFIRMED


def test_bench_triage_eda_exports_and_bench_pack(project, tmp_path):
    # Create aligned dummy images so bench-pack also exercises overlay rendering.
    front_path = tmp_path / "front.png"
    back_path = tmp_path / "back.png"
    imaging.save_rgba(_textured_pcb(200, 140, seed=1), front_path)
    imaging.save_rgba(_textured_pcb(200, 140, seed=2), back_path)
    project.import_prealigned_pair(front_path, back_path, pixels_per_mm=10.0)

    n_gnd = project.create_net("GND", Confidence.CONFIRMED)
    n_vcc = project.create_net("VCC_3V3", Confidence.CONFIRMED)
    n_sig = project.create_net("SPI_CLK", Confidence.POSSIBLE)

    # P0 Short: U1.1 (GND) wired to U2.4 (VCC_3V3)
    u1_1 = project.create_node(NodeType.PIN, Side.FRONT, 20.0, 20.0, "U1.1", Confidence.CONFIRMED, n_gnd, evidence="DMM 0.2Ω")
    u2_4 = project.create_node(NodeType.PIN, Side.FRONT, 80.0, 20.0, "U2.4", Confidence.CONFIRMED, n_vcc, evidence="DMM 0.3Ω")
    project.create_path(Side.FRONT, [(20.0, 20.0), (80.0, 20.0)], n_gnd, Confidence.LIKELY, u1_1, u2_4)

    # P1 Split net: SPI_CLK on two disconnected nodes
    u1_2 = project.create_node(NodeType.PIN, Side.FRONT, 20.0, 60.0, "U1.2", Confidence.CONFIRMED, n_sig)
    u3_7 = project.create_node(NodeType.PIN, Side.FRONT, 140.0, 60.0, "U3.7", Confidence.POSSIBLE, n_sig)
    # P2 Dangling trace leaving U1.2
    project.create_path(Side.FRONT, [(20.0, 60.0), (70.0, 60.0)], n_sig, Confidence.POSSIBLE, u1_2, None)
    # P2 Unconfirmed via pair
    project.create_via_pair(NodeType.VIA, Side.FRONT, 100.0, 100.0, "V1", Confidence.POSSIBLE)
    vp = project.repo.via_pairs()[0]
    vf = vp.front_node_id
    # P3 Unassigned connected island (via pair connected to an unlabeled pad)
    pad_u = project.create_node(NodeType.PAD, Side.FRONT, 120.0, 100.0, "TP1", Confidence.UNKNOWN)
    project.create_path(Side.FRONT, [(100.0, 100.0), (120.0, 100.0)], None, Confidence.LIKELY, vf, pad_u)

    triage = C.build_bench_triage(project.repo)
    cats = [c.category for c in triage.checks]
    assert "NET_SHORT" in cats
    assert "NET_SPLIT" in cats
    assert "DANGLING_PATH" in cats
    assert "UNCONFIRMED_VIA_PAIR" in cats
    assert "UNASSIGNED_ISLAND" in cats
    # Priorities must be strictly ordered P0 -> P1 -> P2 -> P3.
    pri_rank = {"P0": 0, "P1": 1, "P2": 2, "P3": 3}
    ranks = [pri_rank[c.priority] for c in triage.checks]
    assert ranks == sorted(ranks)
    short_chk = next(c for c in triage.checks if c.category == "NET_SHORT")
    assert short_chk.priority == "P0" and short_chk.probe_pair == ("U1.1", "U2.4")
    split_chk = next(c for c in triage.checks if c.category == "NET_SPLIT")
    assert split_chk.priority == "P1" and split_chk.probe_pair == ("U1.2", "U3.7")
    assert "Prioritized Open Checks Queue" in triage.format_markdown()

    # KiCad .net export
    kicad_path = tmp_path / "board.net"
    E.export_kicad_netlist(project.repo, kicad_path)
    ktxt = kicad_path.read_text(encoding="utf-8")
    assert '(export (version "E")' in ktxt
    assert '(comp (ref "U1")' in ktxt
    assert '(node (ref "U1") (pin "1"))' in ktxt
    assert '(node (ref "U2") (pin "4"))' in ktxt

    # SPICE .cir export
    spice_path = tmp_path / "board.cir"
    E.export_spice_netlist(project.repo, spice_path)
    stxt = spice_path.read_text(encoding="utf-8")
    assert "RTRACE_0001" in stxt and "RVIA_0001" in stxt and ".end" in stxt

    # One-command bench pack
    pack_dir = tmp_path / "pack"
    written = E.export_bench_pack(project, pack_dir)
    for key in ("json", "ods", "graphml", "kicad_netlist", "spice_netlist",
                "triage_json", "triage_markdown", "reports", "html_dashboard",
                "overlay_front", "overlay_back"):
        assert key in written and written[key].is_file()
    html_txt = written["html_dashboard"].read_text(encoding="utf-8")
    assert "PREW Lab Brief" in html_txt
    assert "data:image/png;base64," in html_txt
    assert "U1.1 ↔ U2.4" in html_txt


def test_cli_end_to_end(tmp_path, capsys):
    proj_dir = tmp_path / "cli_board"
    proj = Project.create(tmp_path, "cli_board")
    front = _textured_pcb(240, 180, seed=11)
    back = cv2.flip(front, 1)
    fp, bp = tmp_path / "f.png", tmp_path / "b.png"
    imaging.save_rgba(front, fp)
    imaging.save_rgba(back, bp)
    proj.import_image(fp, Side.FRONT)
    proj.import_image(bp, Side.BACK)
    proj.close()

    # 1. status --json
    assert cli.main(["status", str(proj_dir), "--json"]) == 0
    metrics = json.loads(capsys.readouterr().out)
    assert metrics["registration_method"] is None
    assert metrics["open_p1"] >= 1

    # 2. auto-align --apply
    assert cli.main(["auto-align", str(proj_dir), "--mode", "keypoints", "--apply"]) == 0
    out_align = capsys.readouterr().out
    assert "Applied registration" in out_align

    # 3. auto-extract --import-to-db
    assert cli.main(["auto-extract", str(proj_dir), "--side", "front", "--import-to-db"]) == 0
    out_ext = capsys.readouterr().out
    assert "Imported to project DB" in out_ext

    # 4. triage --markdown
    md_out = tmp_path / "triage.md"
    assert cli.main(["triage", str(proj_dir), "--markdown", str(md_out)]) == 0
    assert md_out.is_file() and "Lab Bench Triage Report" in md_out.read_text(encoding="utf-8")

    # 5. bench-pack
    pack_dir = tmp_path / "cli_pack"
    assert cli.main(["bench-pack", str(proj_dir), "--out", str(pack_dir)]) == 0
    assert (pack_dir / "lab_dashboard.html").is_file()
    assert (pack_dir / "workbook.ods").is_file()
    assert (pack_dir / "board.net").is_file()
