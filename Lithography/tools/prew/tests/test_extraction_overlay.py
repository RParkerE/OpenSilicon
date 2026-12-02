"""Tests for PCB CV feature extraction (vias, pads, copper traces) and inspection overlays."""
import cv2
import numpy as np
import pytest

from prew import connectivity as C, extraction as E, imaging, registration as R
from prew.models import Confidence, Net, Node, NodeType, Path, Side, ViaPair


def _synthetic_pcb(width=320, height=220, via_centers=((90, 80), (220, 140)),
                   pad_rects=((40, 68, 22, 24), (255, 128, 22, 24)),
                   transparent_margin=16):
    """Build a synthetic RGBA PCB: green soldermask, copper traces, silver pads, dark-drilled vias."""
    rgb = np.zeros((height, width, 3), dtype=np.uint8)
    alpha = np.zeros((height, width, 1), dtype=np.uint8)
    # Opaque interior board with dark green soldermask
    m = transparent_margin
    rgb[m:height - m, m:width - m] = (28, 86, 44)
    alpha[m:height - m, m:width - m] = 255

    # Copper traces under soldermask (brighter green-copper ridges)
    trace_color = (92, 185, 108)
    cv2.line(rgb, (62, 80), (90, 80), trace_color, 5)
    cv2.line(rgb, (90, 80), (155, 80), trace_color, 5)
    cv2.line(rgb, (155, 80), (155, 140), trace_color, 5)
    cv2.line(rgb, (155, 140), (220, 140), trace_color, 5)
    cv2.line(rgb, (220, 140), (255, 140), trace_color, 5)

    # Bright silver/HASL metallic pads
    for rx, ry, rw, rh in pad_rects:
        cv2.rectangle(rgb, (rx, ry), (rx + rw, ry + rh), (218, 222, 226), -1)

    # Vias: bright copper/HASL annular ring + dark drill hole
    for vx, vy in via_centers:
        cv2.circle(rgb, (vx, vy), 10, (210, 215, 200), -1)
        cv2.circle(rgb, (vx, vy), 5, (14, 18, 16), -1)

    return np.ascontiguousarray(np.concatenate([rgb, alpha], axis=2))


def test_extract_board_features_detects_vias_pads_traces_and_ignores_transparent_border():
    front = _synthetic_pcb()
    reg = R.prealigned(320, 220, ppmm=10.0)
    res = E.extract_board_features(front, Side.FRONT, registration=reg)

    # Exactly 2 vias detected at continuous centres (90.5, 80.5) and (220.5, 140.5)
    assert len(res.vias) == 2
    assert [v.label for v in res.vias] == ["V-F001", "V-F002"]
    for via, (ex, ey) in zip(res.vias, [(90.5, 80.5), (220.5, 140.5)]):
        assert abs(via.x_px - ex) < 1.2
        assert abs(via.y_px - ey) < 1.2
        assert via.x_mm is not None and via.drill_diameter_mm is not None

    # Metallic pads detected and via annuli excluded from pads
    assert len(res.pads) == 2
    assert [p.label for p in res.pads] == ["P-F001", "P-F002"]
    for pad in res.pads:
        assert all(np.hypot(pad.x_px - v.x_px, pad.y_px - v.y_px) > 15.0 for v in res.vias)

    # Copper traces extracted with positive length and physical mm conversion
    assert len(res.traces) >= 1
    assert any(t.length.px > 40.0 and t.length.mm is not None for t in res.traces)

    payload = res.to_dict()
    assert payload["side"] == "front" and len(payload["vias"]) == 2 and len(payload["pads"]) == 2


def test_cross_side_via_matching_reports_registration_residual():
    front = _synthetic_pcb(via_centers=((90, 80), (220, 140)))
    # Simulate a 3 px horizontal, -2 px vertical residual on the warped back board
    back = _synthetic_pcb(via_centers=((93, 78), (223, 138)))
    fv = E.detect_vias(front, Side.FRONT, pixels_per_mm=10.0)
    bv = E.detect_vias(back, Side.BACK, pixels_per_mm=10.0)
    matches = E.match_cross_side_vias(fv, bv, max_offset_px=10.0, pixels_per_mm=10.0)
    assert len(matches) == 2
    for m in matches:
        assert m.dx_px == pytest.approx(3.0, abs=1.0)
        assert m.dy_px == pytest.approx(-2.0, abs=1.0)
        assert m.offset.px == pytest.approx(np.hypot(3.0, -2.0), abs=1.0)
        assert m.offset.mm == pytest.approx(m.offset.px / 10.0)


def test_render_inspection_overlay_preserves_rgb_order_and_renders_all_layers():
    front = _synthetic_pcb()
    back = _synthetic_pcb(via_centers=((92, 81), (222, 141)))
    reg = R.prealigned(320, 220, ppmm=10.0)
    ext = E.extract_board_features(front, Side.FRONT, registration=reg)

    nets = [Net(1, "GND", Confidence.CONFIRMED, "#ff0000")]
    nodes = [
        Node(1, NodeType.PAD, Side.FRONT, 50.5, 80.5, "U1.1", net_id=1, confidence=Confidence.CONFIRMED),
        Node(2, NodeType.VIA, Side.FRONT, 90.5, 80.5, "V1", net_id=1, confidence=Confidence.CONFIRMED),
        Node(3, NodeType.VIA, Side.BACK, 92.5, 81.5, "V1", net_id=1, confidence=Confidence.LIKELY),
        Node(4, NodeType.TESTPOINT, Side.FRONT, 180.5, 60.5, "TP1", confidence=Confidence.POSSIBLE),
        Node(5, NodeType.MOUNTING_HOLE, Side.FRONT, 280.5, 40.5, "MH1", confidence=Confidence.CONFIRMED),
        Node(6, NodeType.JUNCTION, Side.FRONT, 155.5, 80.5, "", net_id=1, confidence=Confidence.CONFIRMED),
    ]
    paths = [
        Path(1, Side.FRONT, [(50.5, 80.5), (90.5, 80.5)], 1, Confidence.CONFIRMED, 1, 2),
        Path(2, Side.FRONT, [(155.5, 80.5), (155.5, 130.5)], 1, Confidence.LIKELY, 6, None),
    ]
    vias = [ViaPair(1, 2, 3, Confidence.CONFIRMED)]
    G = C.build_graph(nodes, paths, vias)
    issues = C.validate_graph(G, net_names={1: "GND"})

    overlay = imaging.render_inspection_overlay(
        front,
        back_rgba=back,
        nodes=nodes,
        paths=paths,
        via_pairs=vias,
        nets=nets,
        issues=issues,
        extraction=ext,
        registration=reg,
        style=imaging.OverlayStyle(show_trace_lengths=True),
    )
    assert overlay.shape == front.shape and overlay.dtype == np.uint8
    # Red net "#ff0000" on trace (50.5, 80.5)->(90.5, 80.5) must be drawn in RED channel (R > B), not BGR-swapped!
    mid_px = overlay[80, 70]
    assert int(mid_px[0]) > 200 and int(mid_px[2]) < 60
    assert int(mid_px[3]) == 255
