"""Image I/O, premultiplied perspective warping, and lab inspection overlay rendering."""
from __future__ import annotations

from dataclasses import dataclass
import hashlib
import math
from pathlib import Path
from typing import Iterable, Sequence, TYPE_CHECKING

import cv2
import numpy as np
from PIL import Image

from .geometry import format_length, polyline_length, to_length
from .models import Confidence, Issue, Matrix3, Net, Node, NodeType, Path as TracePath, Registration, Side, ViaPair

if TYPE_CHECKING:
    from .extraction import ExtractionResult, ViaMatch

# Stitched microscope mosaics easily exceed Pillow's default decompression-bomb limit.
# Files are user-owned and local, so the guard is disabled.
Image.MAX_IMAGE_PIXELS = None
SUPPORTED_SUFFIXES = {".png", ".jpg", ".jpeg", ".tif", ".tiff", ".webp"}

_HASH_CHUNK_BYTES = 1 << 20
_BAND_ROWS = 512
_PIXEL_CENTRE_OFFSET = 0.5
_PREMULT_SCALE = 128            # 255 * 128 = 32640 < 65535 -> 2x headroom for INTER_CUBIC overshoot
_PREMULT_HALF = _PREMULT_SCALE // 2
_MAX_U8 = 255
_HOMOG_DET_EPS = 1e-12

_DEFAULT_NODE_RGB = (64, 196, 255)
_DEFAULT_PATH_RGB = (255, 204, 0)
_VIA_RGB = (0, 230, 118)
_MOUNTING_RGB = (176, 190, 197)
_JUNCTION_RGB = (255, 255, 255)
_SHORT_ALERT_RGB = (255, 64, 64)
_DANGLING_ALERT_RGB = (255, 171, 64)
_HALO_RGB = (16, 18, 22)
_SCALE_BAR_NICE_STEPS = (0.1, 0.2, 0.5, 1.0, 2.0, 5.0, 10.0, 20.0, 50.0, 100.0, 200.0, 500.0, 1000.0)


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(_HASH_CHUNK_BYTES), b""):
            h.update(chunk)
    return h.hexdigest()


def image_size(path: Path) -> tuple[int, int]:
    """(width, height) from the header; does not decode pixels."""
    with Image.open(path) as im:
        return im.size


def load_rgba(path: Path) -> np.ndarray:
    """Load an image as contiguous uint8 RGBA, rescaling 16-bit/float grayscale properly."""
    with Image.open(path) as im:
        if im.mode.startswith("I;16") or im.mode == "I":
            raw = np.asarray(im)
            if raw.dtype == np.uint16 or (raw.size and int(raw.max()) > _MAX_U8):
                hi = 65535.0 if raw.dtype == np.uint16 else max(float(raw.max()), 1.0)
                gray = np.clip((raw.astype(np.float32) * (_MAX_U8 / hi)) + 0.5, 0, _MAX_U8).astype(np.uint8)
            else:
                gray = np.clip(raw, 0, _MAX_U8).astype(np.uint8)
            alpha = np.full(gray.shape, _MAX_U8, dtype=np.uint8)
            return np.ascontiguousarray(np.stack([gray, gray, gray, alpha], axis=2))
        if im.mode == "F":
            raw = np.asarray(im, dtype=np.float32)
            hi = 1.0 if (raw.size == 0 or float(np.nanmax(raw)) <= 1.0) else float(np.nanmax(raw))
            gray = np.clip(np.nan_to_num(raw, nan=0.0) * (_MAX_U8 / max(hi, 1e-6)) + 0.5,
                           0, _MAX_U8).astype(np.uint8)
            alpha = np.full(gray.shape, _MAX_U8, dtype=np.uint8)
            return np.ascontiguousarray(np.stack([gray, gray, gray, alpha], axis=2))
        return np.ascontiguousarray(np.asarray(im.convert("RGBA"), dtype=np.uint8))


def save_rgba(arr: np.ndarray, path: Path) -> None:
    arr = np.asarray(arr)
    if arr.ndim != 3 or arr.shape[2] != 4 or arr.dtype != np.uint8:
        raise ValueError(f"Expected uint8 RGBA array (H, W, 4), got shape={arr.shape}, dtype={arr.dtype}.")
    Image.fromarray(arr, "RGBA").save(path)


def _translate(tx: float, ty: float | None = None) -> np.ndarray:
    if ty is None:
        ty = tx
    return np.array([[1.0, 0.0, tx], [0.0, 1.0, ty], [0.0, 0.0, 1.0]], dtype=np.float64)


def warp_rgba(rgba: np.ndarray, warp: Matrix3 | np.ndarray, size: tuple[int, int]) -> np.ndarray:
    """Warp raw px -> canvas px (continuous coords, see registration.py).

    Uses 16-bit premultiplied-alpha headroom (scale = 128, max 32640 < 65535) so
    bicubic overshoot never asymmetrically clips alpha vs RGB and low-alpha border
    pixels do not suffer 8-bit un-premultiplication halos. Warps output in row
    bands to avoid allocating a full-frame 16-bit output buffer.
    """
    src = np.asarray(rgba)
    if src.ndim != 3 or src.shape[2] != 4 or src.dtype != np.uint8:
        raise ValueError(f"Expected uint8 RGBA image (H, W, 4), got shape={src.shape}, dtype={src.dtype}.")
    if len(size) != 2 or int(size[0]) <= 0 or int(size[1]) <= 0:
        raise ValueError(f"Output size must be positive (width, height), got {size!r}.")
    dst_w, dst_h = int(size[0]), int(size[1])

    W = np.asarray(warp, dtype=np.float64)
    if W.shape != (3, 3) or not np.all(np.isfinite(W)):
        raise ValueError("Warp homography must be a finite 3x3 matrix.")
    norm_f = float(np.linalg.norm(W))
    if norm_f <= _HOMOG_DET_EPS or abs(float(np.linalg.det(W / norm_f))) <= _HOMOG_DET_EPS:
        raise ValueError("Warp homography is singular.")

    # cv2 maps pixel *indices*; PREW matrices use continuous coords (centre = idx + 0.5).
    Wcv = _translate(-_PIXEL_CENTRE_OFFSET) @ W @ _translate(_PIXEL_CENTRE_OFFSET)

    a32 = src[:, :, 3:4].astype(np.uint32)
    pre_rgb = ((src[:, :, :3].astype(np.uint32) * a32 * _PREMULT_SCALE + (_MAX_U8 // 2)) // _MAX_U8).astype(np.uint16)
    pre_a = (a32 * _PREMULT_SCALE).astype(np.uint16)
    pre16 = np.concatenate([pre_rgb, pre_a], axis=2)
    del pre_rgb, pre_a, a32

    out = np.empty((dst_h, dst_w, 4), dtype=np.uint8)
    for r in range(0, dst_h, _BAND_ROWS):
        bh = min(_BAND_ROWS, dst_h - r)
        W_band = _translate(0.0, -float(r)) @ Wcv
        band16 = cv2.warpPerspective(
            pre16, W_band, (dst_w, bh), flags=cv2.INTER_CUBIC,
            borderMode=cv2.BORDER_CONSTANT, borderValue=(0, 0, 0, 0),
        )
        al_u8 = np.clip((band16[:, :, 3:4].astype(np.uint32) + _PREMULT_HALF) // _PREMULT_SCALE,
                        0, _MAX_U8).astype(np.uint8)
        al_f = band16[:, :, 3:4].astype(np.float32)
        rgb_f = np.zeros((bh, dst_w, 3), dtype=np.float32)
        valid = (al_u8 > 0) & (al_f > 0.0)
        np.divide(band16[:, :, :3].astype(np.float32) * float(_MAX_U8), al_f, out=rgb_f, where=valid)
        out[r:r + bh, :, :3] = np.clip(rgb_f + 0.5, 0.0, float(_MAX_U8)).astype(np.uint8)
        out[r:r + bh, :, 3:4] = al_u8
    return out


# ---- lab-grade hardware inspection overlay rendering --------------------
@dataclass(frozen=True, slots=True)
class OverlayStyle:
    """Visual parameters for exported hardware-inspection overlays."""
    trace_thickness_px: int = 2
    trace_halo_extra_px: int = 2
    node_radius_px: int = 6
    font_scale: float = 0.42
    font_thickness: int = 1
    label_bg_alpha: float = 0.72
    show_labels: bool = True
    show_trace_lengths: bool = False
    show_scale_bar: bool = True
    show_legend: bool = True
    show_rejected: bool = False
    back_layer_opacity: float = 0.45
    dim_other_side_alpha: float = 0.40


def _hex_to_rgb(color: str | None, fallback: tuple[int, int, int]) -> tuple[int, int, int]:
    if not color:
        return fallback
    s = color.strip().lstrip("#")
    if len(s) != 6:
        return fallback
    try:
        return (int(s[0:2], 16), int(s[2:4], 16), int(s[4:6], 16))
    except ValueError:
        return fallback


def _to_px_pt(x: float, y: float) -> tuple[int, int]:
    """Continuous canvas coordinate -> nearest OpenCV pixel index."""
    return int(round(x - _PIXEL_CENTRE_OFFSET)), int(round(y - _PIXEL_CENTRE_OFFSET))


def _blend_rgba_over_rgb(base_rgb: np.ndarray, top_rgba: np.ndarray, opacity: float) -> np.ndarray:
    """Alpha-composite top_rgba over base_rgb (both uint8, RGB order)."""
    if top_rgba.shape[:2] != base_rgb.shape[:2]:
        raise ValueError("Overlay image dimensions must match base canvas dimensions.")
    alpha = (top_rgba[:, :, 3:4].astype(np.float32) / float(_MAX_U8)) * float(np.clip(opacity, 0.0, 1.0))
    blended = base_rgb.astype(np.float32) * (1.0 - alpha) + top_rgba[:, :, :3].astype(np.float32) * alpha
    return np.clip(blended + 0.5, 0.0, float(_MAX_U8)).astype(np.uint8)


def _draw_styled_polyline(
    canvas: np.ndarray,
    points: Sequence[tuple[float, float]],
    color: tuple[int, int, int],
    thickness: int,
    confidence: Confidence,
) -> None:
    """Draw a polyline with confidence-coded line style (solid / dashed / dotted / dash-dot)."""
    if len(points) < 2:
        return
    if confidence is Confidence.CONFIRMED:
        pts = np.array([_to_px_pt(x, y) for x, y in points], dtype=np.int32).reshape(-1, 1, 2)
        cv2.polylines(canvas, [pts], False, color, thickness, lineType=cv2.LINE_AA)
        return

    patterns = {
        Confidence.LIKELY: (10.0, 6.0),
        Confidence.POSSIBLE: (3.0, 5.0),
        Confidence.UNKNOWN: (10.0, 4.0, 3.0, 4.0),
        Confidence.REJECTED: (4.0, 8.0),
    }
    pattern = patterns.get(confidence, (8.0, 4.0))
    pat_idx = 0
    rem = pattern[0]
    draw_on = True

    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        seg_len = math.hypot(x1 - x0, y1 - y0)
        if seg_len <= 1e-6:
            continue
        ux, uy = (x1 - x0) / seg_len, (y1 - y0) / seg_len
        pos = 0.0
        while pos < seg_len:
            step = min(rem, seg_len - pos)
            if draw_on:
                p0 = _to_px_pt(x0 + ux * pos, y0 + uy * pos)
                p1 = _to_px_pt(x0 + ux * (pos + step), y0 + uy * (pos + step))
                cv2.line(canvas, p0, p1, color, thickness, lineType=cv2.LINE_AA)
            pos += step
            rem -= step
            if rem <= 1e-6:
                pat_idx = (pat_idx + 1) % len(pattern)
                rem = pattern[pat_idx]
                draw_on = not draw_on


def _draw_pill_label(
    canvas: np.ndarray,
    text: str,
    anchor: tuple[int, int],
    accent_rgb: tuple[int, int, int],
    style: OverlayStyle,
) -> None:
    """Draw a high-contrast dark pill label clamped inside canvas bounds."""
    if not text:
        return
    font = cv2.FONT_HERSHEY_SIMPLEX
    (tw, th), baseline = cv2.getTextSize(text, font, style.font_scale, style.font_thickness)
    pad_x, pad_y = 4, 3
    h, w = canvas.shape[:2]
    x0 = max(2, min(anchor[0], max(2, w - tw - 2 * pad_x - 3)))
    y0 = max(2, min(anchor[1] - th - 2 * pad_y, max(2, h - th - 2 * pad_y - baseline - 3)))
    x1 = min(w - 1, x0 + tw + 2 * pad_x)
    y1 = min(h - 1, y0 + th + 2 * pad_y + baseline)

    roi = canvas[y0:y1, x0:x1]
    if roi.size == 0:
        return
    a = float(np.clip(style.label_bg_alpha, 0.0, 1.0))
    bg = np.array(_HALO_RGB, dtype=np.float32)
    roi[:] = np.clip(roi.astype(np.float32) * (1.0 - a) + bg * a + 0.5, 0, _MAX_U8).astype(np.uint8)
    cv2.rectangle(canvas, (x0, y0), (x1, y1), accent_rgb, 1, lineType=cv2.LINE_AA)
    cv2.putText(
        canvas, text, (x0 + pad_x, y0 + pad_y + th),
        font, style.font_scale, (245, 248, 252), style.font_thickness, lineType=cv2.LINE_AA,
    )


def _draw_node_symbol(
    canvas: np.ndarray,
    node_type: NodeType,
    center: tuple[int, int],
    color: tuple[int, int, int],
    radius: int,
) -> None:
    """Draw a hardware-distinct symbol for each PCB node category."""
    cx, cy = center
    if node_type in (NodeType.VIA, NodeType.THROUGH_HOLE):
        # Concentric annular copper ring + dark drill hole
        cv2.circle(canvas, (cx, cy), radius + 2, _HALO_RGB, -1, lineType=cv2.LINE_AA)
        cv2.circle(canvas, (cx, cy), radius, color, 2, lineType=cv2.LINE_AA)
        cv2.circle(canvas, (cx, cy), max(2, radius // 2), _HALO_RGB, -1, lineType=cv2.LINE_AA)
    elif node_type is NodeType.TESTPOINT:
        pts = np.array([[cx, cy - radius - 1], [cx + radius + 1, cy],
                        [cx, cy + radius + 1], [cx - radius - 1, cy]], dtype=np.int32)
        cv2.fillConvexPoly(canvas, pts, _HALO_RGB, lineType=cv2.LINE_AA)
        cv2.polylines(canvas, [pts], True, color, 2, lineType=cv2.LINE_AA)
    elif node_type is NodeType.MOUNTING_HOLE:
        cv2.circle(canvas, (cx, cy), radius + 2, _HALO_RGB, 3, lineType=cv2.LINE_AA)
        cv2.circle(canvas, (cx, cy), radius + 1, color, 1, lineType=cv2.LINE_AA)
        arm = radius + 4
        cv2.line(canvas, (cx - arm, cy), (cx + arm, cy), color, 1, lineType=cv2.LINE_AA)
        cv2.line(canvas, (cx, cy - arm), (cx, cy + arm), color, 1, lineType=cv2.LINE_AA)
    elif node_type is NodeType.JUNCTION:
        r = max(3, radius // 2)
        cv2.circle(canvas, (cx, cy), r + 1, _HALO_RGB, -1, lineType=cv2.LINE_AA)
        cv2.circle(canvas, (cx, cy), r, color, -1, lineType=cv2.LINE_AA)
    else:
        # PIN / PAD / CONNECTOR_PIN / COMPONENT_PIN: crisp square pad marker
        cv2.rectangle(canvas, (cx - radius - 1, cy - radius - 1),
                      (cx + radius + 1, cy + radius + 1), _HALO_RGB, -1)
        cv2.rectangle(canvas, (cx - radius, cy - radius),
                      (cx + radius, cy + radius), color, 2)


def _draw_scale_bar(canvas: np.ndarray, pixels_per_mm: float | None, style: OverlayStyle) -> None:
    h, w = canvas.shape[:2]
    target_px = max(40.0, min(180.0, w * 0.18))
    if pixels_per_mm and math.isfinite(pixels_per_mm) and pixels_per_mm > 0:
        raw_mm = target_px / pixels_per_mm
        chosen_mm = min(_SCALE_BAR_NICE_STEPS, key=lambda s: abs(s - raw_mm))
        bar_px = max(12, int(round(chosen_mm * pixels_per_mm)))
        label = f"{chosen_mm:g} mm"
    else:
        raw_px = target_px
        chosen_px = min((10, 20, 50, 100, 200, 500, 1000), key=lambda s: abs(s - raw_px))
        bar_px = int(chosen_px)
        label = f"{chosen_px} px"

    margin = 14
    x1 = w - margin
    x0 = max(margin, x1 - bar_px)
    y = h - margin - 6
    _draw_pill_label(canvas, label, (x0, y - 4), (220, 226, 234), style)
    cv2.line(canvas, (x0, y), (x1, y), _HALO_RGB, 5, lineType=cv2.LINE_AA)
    cv2.line(canvas, (x0, y), (x1, y), (245, 248, 252), 2, lineType=cv2.LINE_AA)
    for ex in (x0, x1):
        cv2.line(canvas, (ex, y - 4), (ex, y + 4), (245, 248, 252), 2, lineType=cv2.LINE_AA)


def _draw_legend(canvas: np.ndarray, style: OverlayStyle) -> None:
    h, w = canvas.shape[:2]
    if h < 90 or w < 180:
        return
    entries = (
        (NodeType.VIA, _VIA_RGB, "Via/TH"),
        (NodeType.PAD, _DEFAULT_NODE_RGB, "Pin/Pad"),
        (NodeType.TESTPOINT, _DEFAULT_PATH_RGB, "TP"),
        (NodeType.JUNCTION, _JUNCTION_RGB, "Junc"),
    )
    box_w, box_h = 112, 16 + len(entries) * 18
    x0, y0 = 10, max(10, h - box_h - 10)
    x1, y1 = min(w - 2, x0 + box_w), min(h - 2, y0 + box_h)
    roi = canvas[y0:y1, x0:x1]
    a = float(np.clip(style.label_bg_alpha, 0.0, 1.0))
    bg = np.array(_HALO_RGB, dtype=np.float32)
    roi[:] = np.clip(roi.astype(np.float32) * (1.0 - a) + bg * a + 0.5, 0, _MAX_U8).astype(np.uint8)
    cv2.rectangle(canvas, (x0, y0), (x1, y1), (110, 118, 129), 1)
    for idx, (ntype, rgb, name) in enumerate(entries):
        cy = y0 + 16 + idx * 18
        _draw_node_symbol(canvas, ntype, (x0 + 14, cy), rgb, 4)
        cv2.putText(canvas, name, (x0 + 28, cy + 4), cv2.FONT_HERSHEY_SIMPLEX,
                    0.38, (238, 242, 248), 1, lineType=cv2.LINE_AA)


def render_inspection_overlay(
    base_rgba: np.ndarray,
    *,
    back_rgba: np.ndarray | None = None,
    nodes: Iterable[Node] = (),
    paths: Iterable[TracePath] = (),
    via_pairs: Iterable[ViaPair] = (),
    nets: Iterable[Net] = (),
    issues: Iterable[Issue] = (),
    extraction: ExtractionResult | None = None,
    via_matches: Sequence[ViaMatch] = (),
    registration: Registration | None = None,
    active_side: Side | None = None,
    style: OverlayStyle | None = None,
) -> np.ndarray:
    """Render a high-contrast RGBA inspection overlay for hardware connectivity review.

    Combines aligned PCB imagery with distinctly symbolized vias, pins/pads,
    copper traces (with confidence line styles), cross-side via-pair offset
    vectors, net labels, connectivity issue highlights, a physical scale bar,
    and a compact legend.
    """
    cfg = style or OverlayStyle()
    base = np.asarray(base_rgba)
    if base.ndim != 3 or base.shape[2] not in (3, 4) or base.dtype != np.uint8:
        raise ValueError(f"Expected uint8 RGB/RGBA image, got shape={base.shape}, dtype={base.dtype}.")

    canvas = base[:, :, :3].copy()
    if back_rgba is not None:
        canvas = _blend_rgba_over_rgb(canvas, np.asarray(back_rgba, dtype=np.uint8), cfg.back_layer_opacity)

    net_map = {n.id: n for n in nets if n.id is not None}
    node_list = list(nodes)
    node_by_id = {n.id: n for n in node_list if n.id is not None}
    path_list = list(paths)
    issue_list = list(issues)
    ppmm = registration.pixels_per_mm if (registration and registration.has_mm) else None

    short_node_keys = {ref for iss in issue_list if iss.code == "NET_SHORT" for ref in iss.refs}
    dangling_path_ids = {
        int(ref[1:]) for iss in issue_list if iss.code == "DANGLING_PATH"
        for ref in iss.refs if ref.startswith("p") and ref[1:].isdigit()
    }

    # 1. Automated CV extraction layer (if provided)
    if extraction is not None:
        for tr in extraction.traces:
            _draw_styled_polyline(canvas, tr.points, _HALO_RGB,
                                  cfg.trace_thickness_px + cfg.trace_halo_extra_px, Confidence.CONFIRMED)
            _draw_styled_polyline(canvas, tr.points, _DEFAULT_PATH_RGB,
                                  cfg.trace_thickness_px, tr.confidence)
            if cfg.show_labels:
                mid = tr.points[len(tr.points) // 2]
                lbl = f"{tr.label} ({format_length(tr.length)})" if cfg.show_trace_lengths else tr.label
                _draw_pill_label(canvas, lbl, _to_px_pt(*mid), _DEFAULT_PATH_RGB, cfg)
        for pad in extraction.pads:
            c = _to_px_pt(pad.x_px, pad.y_px)
            _draw_node_symbol(canvas, NodeType.PAD, c, _DEFAULT_NODE_RGB, cfg.node_radius_px)
            if cfg.show_labels:
                _draw_pill_label(canvas, pad.label, (c[0] + 8, c[1] - 4), _DEFAULT_NODE_RGB, cfg)
        for via in extraction.vias:
            c = _to_px_pt(via.x_px, via.y_px)
            r = max(cfg.node_radius_px, int(round(via.drill_radius_px)))
            _draw_node_symbol(canvas, NodeType.VIA, c, _VIA_RGB, r)
            if cfg.show_labels:
                _draw_pill_label(canvas, via.label, (c[0] + r + 4, c[1] - 4), _VIA_RGB, cfg)

    for vm in via_matches:
        pf = _to_px_pt(vm.front.x_px, vm.front.y_px)
        pb = _to_px_pt(vm.back.x_px, vm.back.y_px)
        cv2.line(canvas, pf, pb, _VIA_RGB, 2, lineType=cv2.LINE_AA)
        if cfg.show_labels:
            mid = ((pf[0] + pb[0]) // 2 + 6, (pf[1] + pb[1]) // 2 - 4)
            _draw_pill_label(canvas, f"{vm.front.label}<->{vm.back.label} ({format_length(vm.offset)})",
                             mid, _VIA_RGB, cfg)

    # 2. Annotated copper traces
    for p in path_list:
        if len(p.points) < 2 or (p.status is Confidence.REJECTED and not cfg.show_rejected):
            continue
        net = net_map.get(p.net_id)
        rgb = _hex_to_rgb(net.color if net else None, _DEFAULT_PATH_RGB)
        if active_side is not None and p.side is not active_side:
            rgb = tuple(int(c * cfg.dim_other_side_alpha) for c in rgb)
        _draw_styled_polyline(canvas, p.points, _HALO_RGB,
                              cfg.trace_thickness_px + cfg.trace_halo_extra_px, Confidence.CONFIRMED)
        _draw_styled_polyline(canvas, p.points, rgb, cfg.trace_thickness_px, p.status)
        if p.id in dangling_path_ids:
            for end_id, end_pt in ((p.start_node_id, p.points[0]), (p.end_node_id, p.points[-1])):
                if end_id is None:
                    ex, ey = _to_px_pt(*end_pt)
                    cv2.rectangle(canvas, (ex - 5, ey - 5), (ex + 5, ey + 5), _DANGLING_ALERT_RGB, 2)
        if cfg.show_labels and (cfg.show_trace_lengths or net is not None):
            mid = p.points[len(p.points) // 2]
            parts = [f"{p.side.value[0].upper()}#p{p.id}"]
            if net is not None:
                parts.append(net.name)
            if cfg.show_trace_lengths:
                parts.append(format_length(to_length(polyline_length(p.points), ppmm)))
            _draw_pill_label(canvas, " ".join(parts), _to_px_pt(*mid), rgb, cfg)

    # 3. Cross-side via-pair link lines (shows residual offset between front/back halves)
    for vp in via_pairs:
        if vp.confidence is Confidence.REJECTED and not cfg.show_rejected:
            continue
        fn = node_by_id.get(vp.front_node_id)
        bn = node_by_id.get(vp.back_node_id)
        if fn and bn:
            cv2.line(canvas, _to_px_pt(fn.x_px, fn.y_px), _to_px_pt(bn.x_px, bn.y_px),
                     _VIA_RGB, 1, lineType=cv2.LINE_AA)

    # 4. Annotated nodes (pins, pads, vias, testpoints, mounting holes, junctions)
    type_fallback = {
        NodeType.VIA: _VIA_RGB,
        NodeType.THROUGH_HOLE: _VIA_RGB,
        NodeType.MOUNTING_HOLE: _MOUNTING_RGB,
        NodeType.JUNCTION: _JUNCTION_RGB,
    }
    for n in node_list:
        if n.confidence is Confidence.REJECTED and not cfg.show_rejected:
            continue
        net = net_map.get(n.net_id)
        rgb = _hex_to_rgb(net.color if net else None, type_fallback.get(n.type, _DEFAULT_NODE_RGB))
        if active_side is not None and n.side is not active_side:
            rgb = tuple(int(c * cfg.dim_other_side_alpha) for c in rgb)
        center = _to_px_pt(n.x_px, n.y_px)
        if f"n{n.id}" in short_node_keys:
            cv2.circle(canvas, center, cfg.node_radius_px + 5, _SHORT_ALERT_RGB, 2, lineType=cv2.LINE_AA)
        _draw_node_symbol(canvas, n.type, center, rgb, cfg.node_radius_px)
        if cfg.show_labels:
            tag = n.label or f"{n.type.value[0].upper()}{n.id}"
            side_ch = n.side.value[0].upper()
            lbl = f"[{side_ch}] {tag}" + (f" ({net.name})" if net else "")
            _draw_pill_label(canvas, lbl, (center[0] + cfg.node_radius_px + 4, center[1] - 4), rgb, cfg)

    if cfg.show_scale_bar:
        _draw_scale_bar(canvas, ppmm, cfg)
    if cfg.show_legend:
        _draw_legend(canvas, cfg)

    alpha_out = np.full((canvas.shape[0], canvas.shape[1], 1), _MAX_U8, dtype=np.uint8)
    return np.ascontiguousarray(np.concatenate([canvas, alpha_out], axis=2))
