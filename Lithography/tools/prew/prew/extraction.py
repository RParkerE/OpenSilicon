"""Computer-vision extraction of PCB vias, metallic pads, and copper traces.

All inputs are RGBA uint8 arrays in aligned canvas space. Coordinates returned
in ``DetectedVia``, ``DetectedPad``, and ``DetectedTrace`` follow PREW's
continuous pixel convention (pixel index ``i`` has centre ``i + 0.5``), matching
``registration.py``, ``imaging.py``, and Qt scene coordinates.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, field
import math
from typing import Sequence

import cv2
import numpy as np

from .geometry import Length, polyline_length, to_length
from .models import Confidence, Node, NodeType, Path, Point, Registration, Side, ViaPair
from .registration import canvas_to_mm

# Continuous pixel-centre offset from 0-based OpenCV pixel indices.
_PIXEL_CENTRE_OFFSET = 0.5
_ALPHA_OPAQUE_THRESHOLD = 127
_BORDER_ERODE_PX = 2
_MAX_THINNING_ITERS = 64
_NEIGHBOR_OFFSETS_8 = (
    (-1, -1), (-1, 0), (-1, 1),
    (0, -1),           (0, 1),
    (1, -1),  (1, 0),  (1, 1),
)


@dataclass(frozen=True, slots=True)
class ExtractionConfig:
    """Explicit parameters for PCB feature extraction (no hidden magic numbers)."""
    # Preprocessing
    blur_ksize: int = 3
    clahe_clip_limit: float = 2.0
    clahe_grid_size: int = 8

    # Via / through-hole drill detection
    via_min_radius_px: float = 2.5
    via_max_radius_px: float = 28.0
    via_min_circularity: float = 0.60
    via_drill_darkness_delta: float = 20.0
    via_ring_outer_ratio: float = 2.2
    via_dedupe_distance_ratio: float = 0.75

    # Exposed metallic pad / component pin detection
    pad_min_area_px: float = 36.0
    pad_max_area_px: float = 25_000.0
    pad_min_lightness: int = 160       # OpenCV Lab L* in [0, 255]
    pad_max_chroma: float = 30.0       # distance from neutral (128, 128) in Lab (a*, b*)
    pad_min_solidity: float = 0.75
    pad_max_aspect_ratio: float = 6.0

    # Copper trace extraction
    trace_adaptive_block_px: int = 31
    trace_adaptive_c: float = -8.0
    trace_morph_open_ksize: int = 3
    trace_morph_close_ksize: int = 3
    trace_min_length_px: float = 12.0
    trace_min_width_px: float = 1.2
    trace_max_width_px: float = 40.0
    trace_simplify_epsilon_px: float = 1.5
    trace_endpoint_snap_px: float = 10.0

    # Cross-side via pairing in aligned canvas coordinates
    via_match_max_offset_px: float = 12.0


@dataclass(frozen=True, slots=True)
class DetectedVia:
    label: str
    side: Side
    x_px: float
    y_px: float
    drill_radius_px: float
    annular_radius_px: float
    circularity: float
    contrast: float
    confidence: Confidence
    x_mm: float | None = None
    y_mm: float | None = None
    drill_diameter_mm: float | None = None

    def to_node(self) -> Node:
        return Node(
            id=None,
            type=NodeType.VIA,
            side=self.side,
            x_px=self.x_px,
            y_px=self.y_px,
            label=self.label,
            x_mm=self.x_mm,
            y_mm=self.y_mm,
            confidence=self.confidence,
            evidence=f"cv:via r={self.drill_radius_px:.1f}px circ={self.circularity:.2f}",
        )


@dataclass(frozen=True, slots=True)
class DetectedPad:
    label: str
    side: Side
    x_px: float
    y_px: float
    width_px: float
    height_px: float
    angle_deg: float
    area_px: float
    solidity: float
    confidence: Confidence
    x_mm: float | None = None
    y_mm: float | None = None

    def to_node(self) -> Node:
        return Node(
            id=None,
            type=NodeType.PAD,
            side=self.side,
            x_px=self.x_px,
            y_px=self.y_px,
            label=self.label,
            x_mm=self.x_mm,
            y_mm=self.y_mm,
            confidence=self.confidence,
            evidence=f"cv:pad {self.width_px:.1f}x{self.height_px:.1f}px",
        )


@dataclass(frozen=True, slots=True)
class DetectedTrace:
    label: str
    side: Side
    points: tuple[Point, ...]
    mean_width_px: float
    length: Length
    confidence: Confidence
    start_feature: str | None = None
    end_feature: str | None = None

    def to_path(self) -> Path:
        return Path(
            id=None,
            side=self.side,
            points=list(self.points),
            status=self.confidence,
            evidence=f"cv:trace w={self.mean_width_px:.1f}px len={self.length.px:.1f}px",
        )


@dataclass(frozen=True, slots=True)
class ViaMatch:
    """Paired front/back via candidates on the aligned canvas with registration residual."""
    front: DetectedVia
    back: DetectedVia
    dx_px: float
    dy_px: float
    offset: Length


@dataclass(slots=True)
class ExtractionResult:
    side: Side
    vias: list[DetectedVia] = field(default_factory=list)
    pads: list[DetectedPad] = field(default_factory=list)
    traces: list[DetectedTrace] = field(default_factory=list)

    def to_dict(self) -> dict:
        def _clean(obj) -> dict:
            d = asdict(obj)
            for k, v in list(d.items()):
                if hasattr(v, "value"):
                    d[k] = v.value
            return d

        return {
            "side": self.side.value,
            "vias": [_clean(v) for v in self.vias],
            "pads": [_clean(p) for p in self.pads],
            "traces": [_clean(t) for t in self.traces],
        }


@dataclass(slots=True)
class _PreprocessedBoard:
    gray: np.ndarray        # uint8 single-channel luminance
    enhanced: np.ndarray    # uint8 CLAHE-enhanced luminance
    lab: np.ndarray         # uint8 OpenCV Lab (L*, a*, b*) from RGB
    valid_mask: np.ndarray  # uint8 0/255 interior opaque board pixels


def _odd_ksize(k: int) -> int:
    k = max(1, int(k))
    return k if k % 2 == 1 else k + 1


def _validate_rgba(rgba: np.ndarray) -> np.ndarray:
    arr = np.asarray(rgba)
    if arr.ndim != 3 or arr.shape[2] not in (3, 4) or arr.dtype != np.uint8:
        raise ValueError(f"Expected uint8 RGB/RGBA image (H, W, 3|4), got shape={arr.shape}, dtype={arr.dtype}.")
    if arr.shape[2] == 3:
        alpha = np.full((arr.shape[0], arr.shape[1], 1), 255, dtype=np.uint8)
        return np.concatenate([arr, alpha], axis=2)
    return arr


def _prepare_channels(rgba: np.ndarray, cfg: ExtractionConfig) -> _PreprocessedBoard:
    """Single-pass channel conversion from RGBA -> gray / CLAHE / Lab + valid opaque mask.

    Transparent exterior pixels (e.g., outside a warped back image) are filled with
    the median opaque board color before filtering so CLAHE and adaptive thresholds
    never hallucinate false edges along the warped border.
    """
    img = _validate_rgba(rgba)
    rgb = img[:, :, :3].copy()
    alpha = img[:, :, 3]
    opaque = alpha > _ALPHA_OPAQUE_THRESHOLD
    valid = opaque.astype(np.uint8) * 255
    if np.any(opaque) and not np.all(opaque):
        med_rgb = np.median(rgb[opaque], axis=0).astype(np.uint8)
        rgb[~opaque] = med_rgb
    if _BORDER_ERODE_PX > 0:
        ek = cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE, (2 * _BORDER_ERODE_PX + 1, 2 * _BORDER_ERODE_PX + 1))
        valid = cv2.erode(valid, ek)

    blur_k = _odd_ksize(cfg.blur_ksize)
    rgb_smooth = cv2.GaussianBlur(rgb, (blur_k, blur_k), 0) if blur_k > 1 else rgb
    gray = cv2.cvtColor(rgb_smooth, cv2.COLOR_RGB2GRAY)
    lab = cv2.cvtColor(rgb_smooth, cv2.COLOR_RGB2LAB)
    clahe = cv2.createCLAHE(
        clipLimit=cfg.clahe_clip_limit,
        tileGridSize=(cfg.clahe_grid_size, cfg.clahe_grid_size),
    )
    enhanced = clahe.apply(gray)
    return _PreprocessedBoard(gray=gray, enhanced=enhanced, lab=lab, valid_mask=valid)


def _coords_mm(reg: Registration | None, x: float, y: float) -> tuple[float | None, float | None]:
    if reg is None:
        return None, None
    mm = canvas_to_mm(reg, x, y)
    return mm if mm is not None else (None, None)


def _confidence_from_score(score: float) -> Confidence:
    if score >= 0.80:
        return Confidence.LIKELY
    if score >= 0.50:
        return Confidence.POSSIBLE
    return Confidence.UNKNOWN


def _detect_vias_prepared(
    prep: _PreprocessedBoard,
    side: Side,
    cfg: ExtractionConfig,
    pixels_per_mm: float | None = None,
    registration: Registration | None = None,
) -> list[DetectedVia]:
    """Detect circular via drill holes surrounded by a brighter copper/metallic annulus.

    Uses morphological black-hat (closing - gray) sized to the maximum drill
    diameter so dark holes inside bright annuli pop cleanly above the soldermask
    without merging with surrounding background regions.
    """
    h, w = prep.gray.shape
    bh_ksize = _odd_ksize(max(7, int(math.ceil(cfg.via_max_radius_px * 2.0)) + 2))
    bh_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (bh_ksize, bh_ksize))
    blackhat = cv2.morphologyEx(prep.gray, cv2.MORPH_BLACKHAT, bh_kernel)
    _, dark = cv2.threshold(blackhat, cfg.via_drill_darkness_delta, 255, cv2.THRESH_BINARY)
    dark = cv2.bitwise_and(dark, prep.valid_mask)
    k_open = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    dark = cv2.morphologyEx(dark, cv2.MORPH_OPEN, k_open)

    contours, _ = cv2.findContours(dark, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
    min_area = math.pi * (cfg.via_min_radius_px ** 2) * 0.65
    max_area = math.pi * (cfg.via_max_radius_px ** 2) * 1.35

    candidates: list[tuple[float, float, float, float, float, float]] = []
    for cnt in contours:
        area = cv2.contourArea(cnt)
        if area < min_area or area > max_area:
            continue
        perim = cv2.arcLength(cnt, True)
        if perim <= 1e-6:
            continue
        circularity = 4.0 * math.pi * area / (perim * perim)
        if circularity < cfg.via_min_circularity:
            continue
        (cx_idx, cy_idx), enc_r = cv2.minEnclosingCircle(cnt)
        eq_r = math.sqrt(area / math.pi)
        if not (cfg.via_min_radius_px <= eq_r <= cfg.via_max_radius_px):
            continue
        if enc_r > eq_r * 1.45:
            continue

        # Measure drill-to-annular-ring contrast in local patch (single small crop).
        outer_r = eq_r * cfg.via_ring_outer_ratio
        pad_r = int(math.ceil(outer_r)) + 2
        x0, x1 = max(0, int(cx_idx) - pad_r), min(w, int(cx_idx) + pad_r + 1)
        y0, y1 = max(0, int(cy_idx) - pad_r), min(h, int(cy_idx) + pad_r + 1)
        if x1 - x0 < 5 or y1 - y0 < 5:
            continue

        yy, xx = np.ogrid[y0:y1, x0:x1]
        dist2 = (xx - cx_idx) ** 2 + (yy - cy_idx) ** 2
        patch_gray = prep.gray[y0:y1, x0:x1]
        patch_valid = prep.valid_mask[y0:y1, x0:x1] > 0

        inner_mask = (dist2 <= (eq_r * 0.85) ** 2) & patch_valid
        ring_mask = (dist2 >= (eq_r * 1.15) ** 2) & (dist2 <= outer_r ** 2) & patch_valid
        if not np.any(inner_mask) or not np.any(ring_mask):
            continue

        drill_luma = float(np.median(patch_gray[inner_mask]))
        # Require a true surrounding annular ring (>= 3 of 4 quadrants brighter than drill)
        # so dark soldermask gaps flanked by only two pads/pins are rejected.
        dx_g = xx - cx_idx
        dy_g = yy - cy_idx
        quad_contrasts: list[float] = []
        for qmask in (
            ring_mask & (dx_g >= 0) & (dy_g >= 0),
            ring_mask & (dx_g < 0) & (dy_g >= 0),
            ring_mask & (dx_g < 0) & (dy_g < 0),
            ring_mask & (dx_g >= 0) & (dy_g < 0),
        ):
            if np.any(qmask):
                quad_contrasts.append(float(np.median(patch_gray[qmask])) - drill_luma)
        if sum(qc >= cfg.via_drill_darkness_delta for qc in quad_contrasts) < 3:
            continue
        contrast = float(np.median(quad_contrasts))

        # Refine centroid with image moments for sub-pixel accuracy, then add +0.5 continuous offset.
        m = cv2.moments(cnt)
        if m["m00"] > 0:
            cx_idx = m["m10"] / m["m00"]
            cy_idx = m["m01"] / m["m00"]
        candidates.append((
            cx_idx + _PIXEL_CENTRE_OFFSET,
            cy_idx + _PIXEL_CENTRE_OFFSET,
            eq_r,
            outer_r,
            min(1.0, circularity),
            contrast,
        ))

    # Deduplicate overlapping detections keeping highest contrast * circularity score.
    candidates.sort(key=lambda c: -(c[4] * c[5]))
    kept: list[tuple[float, float, float, float, float, float]] = []
    for cand in candidates:
        cx, cy, r = cand[0], cand[1], cand[2]
        if any(math.hypot(cx - k[0], cy - k[1]) < max(r, k[2]) * cfg.via_dedupe_distance_ratio for k in kept):
            continue
        kept.append(cand)

    # Sort deterministically top-to-bottom, left-to-right for stable hardware labels.
    kept.sort(key=lambda c: (round(c[1] / 10.0), c[0]))
    ppmm = pixels_per_mm if pixels_per_mm is not None else (
        registration.pixels_per_mm if registration and registration.has_mm else None)
    prefix = "V-F" if side is Side.FRONT else "V-B"
    vias: list[DetectedVia] = []
    for i, (cx, cy, eq_r, outer_r, circ, contrast) in enumerate(kept, start=1):
        xm, ym = _coords_mm(registration, cx, cy)
        diam_mm = (2.0 * eq_r / ppmm) if (ppmm and math.isfinite(ppmm) and ppmm > 0) else None
        score = min(1.0, 0.5 * circ + 0.5 * min(1.0, contrast / 80.0))
        vias.append(DetectedVia(
            label=f"{prefix}{i:03d}",
            side=side,
            x_px=float(cx),
            y_px=float(cy),
            drill_radius_px=float(eq_r),
            annular_radius_px=float(outer_r),
            circularity=float(circ),
            contrast=float(contrast),
            confidence=_confidence_from_score(score),
            x_mm=xm,
            y_mm=ym,
            drill_diameter_mm=diam_mm,
        ))
    return vias


def _detect_pads_prepared(
    prep: _PreprocessedBoard,
    side: Side,
    cfg: ExtractionConfig,
    exclude_vias: Sequence[DetectedVia] = (),
    registration: Registration | None = None,
) -> list[DetectedPad]:
    """Detect exposed bright metallic pads/pins (e.g., HASL/ENIG) excluding via annuli."""
    L = prep.lab[:, :, 0]
    a = prep.lab[:, :, 1].astype(np.float32) - 128.0
    b = prep.lab[:, :, 2].astype(np.float32) - 128.0
    chroma = np.hypot(a, b)

    mask = ((L >= cfg.pad_min_lightness) & (chroma <= cfg.pad_max_chroma)).astype(np.uint8) * 255
    mask = cv2.bitwise_and(mask, prep.valid_mask)

    # Mask out already-detected via annuli so vias aren't double-reported as pads.
    for v in exclude_vias:
        cv2.circle(
            mask,
            (int(round(v.x_px - _PIXEL_CENTRE_OFFSET)), int(round(v.y_px - _PIXEL_CENTRE_OFFSET))),
            int(math.ceil(v.annular_radius_px * 1.1)),
            0,
            thickness=-1,
        )

    k = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    raw_pads: list[tuple[float, float, float, float, float, float, float]] = []
    for cnt in contours:
        area = cv2.contourArea(cnt)
        if not (cfg.pad_min_area_px <= area <= cfg.pad_max_area_px):
            continue
        hull = cv2.convexHull(cnt)
        hull_area = cv2.contourArea(hull)
        solidity = area / hull_area if hull_area > 0 else 0.0
        if solidity < cfg.pad_min_solidity:
            continue
        (cx_idx, cy_idx), (rw, rh), angle = cv2.minAreaRect(cnt)
        if min(rw, rh) <= 1.0:
            continue
        aspect = max(rw, rh) / min(rw, rh)
        if aspect > cfg.pad_max_aspect_ratio:
            continue
        raw_pads.append((
            cx_idx + _PIXEL_CENTRE_OFFSET,
            cy_idx + _PIXEL_CENTRE_OFFSET,
            float(rw),
            float(rh),
            float(angle),
            float(area),
            float(solidity),
        ))

    raw_pads.sort(key=lambda p: (round(p[1] / 12.0), p[0]))
    prefix = "P-F" if side is Side.FRONT else "P-B"
    pads: list[DetectedPad] = []
    for i, (cx, cy, rw, rh, angle, area, solidity) in enumerate(raw_pads, start=1):
        xm, ym = _coords_mm(registration, cx, cy)
        pads.append(DetectedPad(
            label=f"{prefix}{i:03d}",
            side=side,
            x_px=float(cx),
            y_px=float(cy),
            width_px=rw,
            height_px=rh,
            angle_deg=angle,
            area_px=area,
            solidity=solidity,
            confidence=_confidence_from_score(solidity),
            x_mm=xm,
            y_mm=ym,
        ))
    return pads


def _zhang_suen_thin(binary_mask: np.ndarray) -> np.ndarray:
    """Vectorized Zhang-Suen topological skeletonization of a binary 0/255 mask."""
    img = (binary_mask > 0).astype(np.uint8)
    for _ in range(_MAX_THINNING_ITERS):
        changed = False
        for step in (0, 1):
            p2 = img[:-2, 1:-1]
            p3 = img[:-2, 2:]
            p4 = img[1:-1, 2:]
            p5 = img[2:, 2:]
            p6 = img[2:, 1:-1]
            p7 = img[2:, :-2]
            p8 = img[1:-1, :-2]
            p9 = img[:-2, :-2]

            neighbors = p2 + p3 + p4 + p5 + p6 + p7 + p8 + p9
            transitions = (
                ((p2 == 0) & (p3 == 1)).astype(np.uint8)
                + ((p3 == 0) & (p4 == 1)).astype(np.uint8)
                + ((p4 == 0) & (p5 == 1)).astype(np.uint8)
                + ((p5 == 0) & (p6 == 1)).astype(np.uint8)
                + ((p6 == 0) & (p7 == 1)).astype(np.uint8)
                + ((p7 == 0) & (p8 == 1)).astype(np.uint8)
                + ((p8 == 0) & (p9 == 1)).astype(np.uint8)
                + ((p9 == 0) & (p2 == 1)).astype(np.uint8)
            )
            if step == 0:
                cond_prod = (p2 * p4 * p6 == 0) & (p4 * p6 * p8 == 0)
            else:
                cond_prod = (p2 * p4 * p8 == 0) & (p2 * p6 * p8 == 0)

            remove = (img[1:-1, 1:-1] == 1) & (neighbors >= 2) & (neighbors <= 6) & (transitions == 1) & cond_prod
            if np.any(remove):
                img[1:-1, 1:-1][remove] = 0
                changed = True
        if not changed:
            break
    return img


def _trace_skeleton_polylines(skel: np.ndarray) -> list[list[tuple[int, int]]]:
    """Walk 8-connected skeleton pixels into non-branching polyline chains (row, col)."""
    ys, xs = np.nonzero(skel)
    if len(ys) == 0:
        return []
    pixels = set(zip(ys.tolist(), xs.tolist()))
    adj: dict[tuple[int, int], list[tuple[int, int]]] = {}
    for r, c in pixels:
        adj[(r, c)] = [(r + dr, c + dc) for dr, dc in _NEIGHBOR_OFFSETS_8 if (r + dr, c + dc) in pixels]

    special = {p for p, nbrs in adj.items() if len(nbrs) != 2}
    visited_edges: set[frozenset[tuple[int, int]]] = set()
    chains: list[list[tuple[int, int]]] = []

    def _walk(start: tuple[int, int], nxt: tuple[int, int]) -> list[tuple[int, int]]:
        chain = [start, nxt]
        visited_edges.add(frozenset((start, nxt)))
        prev, cur = start, nxt
        while cur not in special:
            choices = [nb for nb in adj[cur] if nb != prev]
            if not choices:
                break
            nb = choices[0]
            edge = frozenset((cur, nb))
            if edge in visited_edges:
                break
            visited_edges.add(edge)
            chain.append(nb)
            prev, cur = cur, nb
            if cur == start:
                break
        return chain

    # Start chains from endpoints and branch junctions first.
    for node in sorted(special):
        for nb in adj[node]:
            if frozenset((node, nb)) not in visited_edges:
                chains.append(_walk(node, nb))

    # Handle pure closed loops (every pixel has degree == 2).
    for node in sorted(pixels):
        for nb in adj[node]:
            if frozenset((node, nb)) not in visited_edges:
                chains.append(_walk(node, nb))

    return chains


def _snap_endpoint_to_feature(
    pt: Point,
    features: Sequence[tuple[str, float, float, float]],
) -> tuple[Point, str | None]:
    best_label: str | None = None
    best_pt = pt
    best_d = math.inf
    for label, fx, fy, max_r in features:
        d = math.hypot(fx - pt[0], fy - pt[1])
        if d <= max_r and d < best_d:
            best_d = d
            best_label = label
            best_pt = (fx, fy)
    return best_pt, best_label


def _extract_traces_prepared(
    prep: _PreprocessedBoard,
    side: Side,
    cfg: ExtractionConfig,
    pixels_per_mm: float | None = None,
    registration: Registration | None = None,
    vias: Sequence[DetectedVia] = (),
    pads: Sequence[DetectedPad] = (),
) -> list[DetectedTrace]:
    """Segment bright copper ridges, skeletonize, measure width, and simplify to polylines."""
    block = _odd_ksize(cfg.trace_adaptive_block_px)
    copper = cv2.adaptiveThreshold(
        prep.enhanced, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
        cv2.THRESH_BINARY, block, cfg.trace_adaptive_c,
    )
    copper = cv2.bitwise_and(copper, prep.valid_mask)

    ko = _odd_ksize(cfg.trace_morph_open_ksize)
    kc = _odd_ksize(cfg.trace_morph_close_ksize)
    if ko > 1:
        copper = cv2.morphologyEx(copper, cv2.MORPH_OPEN,
                                  cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (ko, ko)))
    if kc > 1:
        copper = cv2.morphologyEx(copper, cv2.MORPH_CLOSE,
                                  cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (kc, kc)))

    dist = cv2.distanceTransform(copper, cv2.DIST_L2, 5)
    # Suppress wide solid copper pours before thinning so only actual traces remain.
    max_half_w = cfg.trace_max_width_px * 0.5
    pour_core = (dist > max_half_w).astype(np.uint8) * 255
    if np.any(pour_core):
        dil_k = _odd_ksize(int(round(max_half_w * 2.0)) + 1)
        pour_region = cv2.dilate(pour_core, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (dil_k, dil_k)))
        copper = cv2.bitwise_and(copper, cv2.bitwise_not(pour_region))

    # Mask out via annuli and pad bodies before thinning so traces terminate cleanly
    # at feature boundaries rather than forming circular/rectangular perimeter loops.
    for v in vias:
        cv2.circle(
            copper,
            (int(round(v.x_px - _PIXEL_CENTRE_OFFSET)), int(round(v.y_px - _PIXEL_CENTRE_OFFSET))),
            int(math.ceil(v.annular_radius_px)),
            0,
            thickness=-1,
        )
    for pad in pads:
        box = cv2.boxPoints(((pad.x_px - _PIXEL_CENTRE_OFFSET, pad.y_px - _PIXEL_CENTRE_OFFSET),
                             (pad.width_px + 2.0, pad.height_px + 2.0), pad.angle_deg))
        cv2.fillConvexPoly(copper, np.int32(np.round(box)), 0)

    skel = _zhang_suen_thin(copper)
    chains = _trace_skeleton_polylines(skel)

    snap_targets = (
        [(v.label, v.x_px, v.y_px, v.annular_radius_px + cfg.trace_endpoint_snap_px) for v in vias]
        + [(p.label, p.x_px, p.y_px, 0.5 * math.hypot(p.width_px, p.height_px) + cfg.trace_endpoint_snap_px)
           for p in pads]
    )
    ppmm = pixels_per_mm if pixels_per_mm is not None else (
        registration.pixels_per_mm if registration and registration.has_mm else None)

    raw_traces: list[tuple[tuple[Point, ...], float, float, str | None, str | None]] = []
    for chain in chains:
        if len(chain) < 2:
            continue
        widths = [float(dist[r, c]) * 2.0 for r, c in chain]
        mean_w = float(np.median(widths))
        if not (cfg.trace_min_width_px <= mean_w <= cfg.trace_max_width_px):
            continue

        # Convert (row, col) -> continuous canvas (x_px, y_px) with +0.5 pixel-centre offset.
        pts_arr = np.array([[c + _PIXEL_CENTRE_OFFSET, r + _PIXEL_CENTRE_OFFSET] for r, c in chain],
                           dtype=np.float32).reshape(-1, 1, 2)
        if cfg.trace_simplify_epsilon_px > 0 and len(pts_arr) > 2:
            approx = cv2.approxPolyDP(pts_arr, cfg.trace_simplify_epsilon_px, closed=False).reshape(-1, 2)
            pts = [(float(x), float(y)) for x, y in approx]
        else:
            pts = [(float(x), float(y)) for x, y in pts_arr.reshape(-1, 2)]

        if len(pts) < 2:
            continue

        start_feat: str | None = None
        end_feat: str | None = None
        if snap_targets and cfg.trace_endpoint_snap_px > 0:
            pts[0], start_feat = _snap_endpoint_to_feature(pts[0], snap_targets)
            pts[-1], end_feat = _snap_endpoint_to_feature(pts[-1], snap_targets)
        if start_feat is not None and start_feat == end_feat and len(pts) <= 3:
            continue

        length_px = polyline_length(pts)
        if length_px < cfg.trace_min_length_px:
            continue
        raw_traces.append((tuple(pts), mean_w, length_px, start_feat, end_feat))

    raw_traces.sort(key=lambda t: (round(t[0][0][1] / 12.0), t[0][0][0]))
    prefix = "T-F" if side is Side.FRONT else "T-B"
    traces: list[DetectedTrace] = []
    for i, (pts, mean_w, length_px, s_feat, e_feat) in enumerate(raw_traces, start=1):
        attached = int(s_feat is not None) + int(e_feat is not None)
        conf = Confidence.LIKELY if attached == 2 else (Confidence.POSSIBLE if attached == 1 else Confidence.UNKNOWN)
        traces.append(DetectedTrace(
            label=f"{prefix}{i:03d}",
            side=side,
            points=pts,
            mean_width_px=mean_w,
            length=to_length(length_px, ppmm),
            confidence=conf,
            start_feature=s_feat,
            end_feature=e_feat,
        ))
    return traces


def detect_vias(
    rgba: np.ndarray,
    side: Side = Side.FRONT,
    config: ExtractionConfig | None = None,
    pixels_per_mm: float | None = None,
    registration: Registration | None = None,
) -> list[DetectedVia]:
    cfg = config or ExtractionConfig()
    prep = _prepare_channels(rgba, cfg)
    return _detect_vias_prepared(prep, side, cfg, pixels_per_mm=pixels_per_mm, registration=registration)


def detect_pads(
    rgba: np.ndarray,
    side: Side = Side.FRONT,
    config: ExtractionConfig | None = None,
    exclude_vias: Sequence[DetectedVia] = (),
    registration: Registration | None = None,
) -> list[DetectedPad]:
    cfg = config or ExtractionConfig()
    prep = _prepare_channels(rgba, cfg)
    return _detect_pads_prepared(prep, side, cfg, exclude_vias=exclude_vias, registration=registration)


def extract_copper_traces(
    rgba: np.ndarray,
    side: Side = Side.FRONT,
    config: ExtractionConfig | None = None,
    pixels_per_mm: float | None = None,
    registration: Registration | None = None,
    vias: Sequence[DetectedVia] = (),
    pads: Sequence[DetectedPad] = (),
) -> list[DetectedTrace]:
    cfg = config or ExtractionConfig()
    prep = _prepare_channels(rgba, cfg)
    return _extract_traces_prepared(
        prep, side, cfg, pixels_per_mm=pixels_per_mm, registration=registration, vias=vias, pads=pads)


def extract_board_features(
    rgba: np.ndarray,
    side: Side = Side.FRONT,
    config: ExtractionConfig | None = None,
    pixels_per_mm: float | None = None,
    registration: Registration | None = None,
) -> ExtractionResult:
    """Single-pass extraction of vias, metallic pads, and copper traces from an aligned board image."""
    cfg = config or ExtractionConfig()
    prep = _prepare_channels(rgba, cfg)
    vias = _detect_vias_prepared(prep, side, cfg, pixels_per_mm=pixels_per_mm, registration=registration)
    pads = _detect_pads_prepared(prep, side, cfg, exclude_vias=vias, registration=registration)
    traces = _extract_traces_prepared(
        prep, side, cfg, pixels_per_mm=pixels_per_mm, registration=registration, vias=vias, pads=pads)
    return ExtractionResult(side=side, vias=vias, pads=pads, traces=traces)


def match_cross_side_vias(
    front_vias: Sequence[DetectedVia],
    back_vias: Sequence[DetectedVia],
    max_offset_px: float = ExtractionConfig.via_match_max_offset_px,
    pixels_per_mm: float | None = None,
) -> list[ViaMatch]:
    """Greedy minimum-distance 1-to-1 matching of front and back vias in aligned canvas space."""
    if not front_vias or not back_vias or max_offset_px < 0:
        return []
    pairs: list[tuple[float, int, int]] = []
    for fi, fv in enumerate(front_vias):
        for bi, bv in enumerate(back_vias):
            d = math.hypot(bv.x_px - fv.x_px, bv.y_px - fv.y_px)
            if d <= max_offset_px:
                pairs.append((d, fi, bi))
    pairs.sort(key=lambda item: item[0])

    used_f: set[int] = set()
    used_b: set[int] = set()
    matches: list[ViaMatch] = []
    for d, fi, bi in pairs:
        if fi in used_f or bi in used_b:
            continue
        used_f.add(fi)
        used_b.add(bi)
        fv, bv = front_vias[fi], back_vias[bi]
        matches.append(ViaMatch(
            front=fv,
            back=bv,
            dx_px=bv.x_px - fv.x_px,
            dy_px=bv.y_px - fv.y_px,
            offset=to_length(d, pixels_per_mm),
        ))
    return matches


def auto_trace_from_seed(
    rgba: np.ndarray,
    seed_px: Point,
    side: Side = Side.FRONT,
    config: ExtractionConfig | None = None,
    *,
    pixels_per_mm: float | None = None,
    registration: Registration | None = None,
    snap_targets: Sequence[tuple[str, float, float, float]] = (),
    tolerances: Sequence[float] = (14.0, 22.0, 32.0),
    max_region_fraction: float = 0.08,
) -> list[DetectedTrace]:
    """Seed-guided copper island flood-fill + skeletonization from a single click.

    Inspired by ``cm68/traces`` (progressive threshold relaxation flood-fill from
    a seed via/pad) and ``ericrihm/retrace`` (CIELAB copper-vs-soldermask contrast).
    Estimates the local copper Lab signature in a 5x5 patch around ``seed_px``,
    progressively widens the Lab colour distance tolerance until a bounded copper
    island is formed (stopping before leaking into the board background), then
    Zhang-Suen thins and extracts clean simplified polyline branches.
    """
    cfg = config or ExtractionConfig()
    prep = _prepare_channels(rgba, cfg)
    h, w = prep.valid_mask.shape
    sx = int(round(seed_px[0] - _PIXEL_CENTRE_OFFSET))
    sy = int(round(seed_px[1] - _PIXEL_CENTRE_OFFSET))
    if not (0 <= sx < w and 0 <= sy < h) or prep.valid_mask[sy, sx] == 0:
        return []

    lab_f = prep.lab.astype(np.float32)
    y0, y1 = max(0, sy - 2), min(h, sy + 3)
    x0, x1 = max(0, sx - 2), min(w, sx + 3)
    patch = lab_f[y0:y1, x0:x1].reshape(-1, 3)
    seed_lab = np.median(patch, axis=0)
    lab_dist = np.linalg.norm(lab_f - seed_lab[None, None, :], axis=2)

    valid_area = max(1, int(np.count_nonzero(prep.valid_mask)))
    max_area_px = max(200, int(valid_area * max_region_fraction))
    min_area_px = max(12, int(cfg.trace_min_length_px * max(1.0, cfg.trace_min_width_px * 0.5)))

    best_mask: np.ndarray | None = None
    best_area = 0
    for tol in tolerances:
        cand = ((lab_dist <= float(tol)) & (prep.valid_mask > 0)).astype(np.uint8) * 255
        kc = _odd_ksize(cfg.trace_morph_close_ksize)
        if kc > 1:
            cand = cv2.morphologyEx(
                cand, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (kc, kc))
            )
        n_labels, labels = cv2.connectedComponents(cand, connectivity=8)
        lbl = int(labels[sy, sx])
        if lbl == 0:
            continue
        island = (labels == lbl).astype(np.uint8) * 255
        area = int(np.count_nonzero(island))
        if area > max_area_px:
            # Tolerance leaked into the soldermask background; keep prior tighter island.
            break
        best_mask = island
        best_area = area
        if area >= min_area_px * 2:
            break

    if best_mask is None or best_area < min_area_px:
        return []

    dist = cv2.distanceTransform(best_mask, cv2.DIST_L2, 5)
    skel = _zhang_suen_thin(best_mask)
    chains = _trace_skeleton_polylines(skel)
    ppmm = pixels_per_mm if pixels_per_mm is not None else (
        registration.pixels_per_mm if registration and registration.has_mm else None
    )

    prefix = "AT-F" if side is Side.FRONT else "AT-B"
    traces: list[DetectedTrace] = []
    for chain in chains:
        if len(chain) < 2:
            continue
        widths = [float(dist[r, c]) * 2.0 for r, c in chain]
        mean_w = float(np.median(widths))
        if mean_w > cfg.trace_max_width_px * 1.5:
            continue
        pts_arr = np.array(
            [[c + _PIXEL_CENTRE_OFFSET, r + _PIXEL_CENTRE_OFFSET] for r, c in chain],
            dtype=np.float32,
        ).reshape(-1, 1, 2)
        if cfg.trace_simplify_epsilon_px > 0 and len(pts_arr) > 2:
            approx = cv2.approxPolyDP(pts_arr, cfg.trace_simplify_epsilon_px, closed=False).reshape(-1, 2)
            pts = [(float(x), float(y)) for x, y in approx]
        else:
            pts = [(float(x), float(y)) for x, y in pts_arr.reshape(-1, 2)]
        if len(pts) < 2:
            continue
        s_feat = e_feat = None
        if snap_targets and cfg.trace_endpoint_snap_px > 0:
            pts[0], s_feat = _snap_endpoint_to_feature(pts[0], snap_targets)
            pts[-1], e_feat = _snap_endpoint_to_feature(pts[-1], snap_targets)
        length_px = polyline_length(pts)
        if length_px < cfg.trace_min_length_px:
            continue
        attached = int(s_feat is not None) + int(e_feat is not None)
        conf = Confidence.LIKELY if attached == 2 else (Confidence.POSSIBLE if attached == 1 else Confidence.UNKNOWN)
        traces.append(DetectedTrace(
            label=f"{prefix}{len(traces) + 1:03d}",
            side=side,
            points=tuple(pts),
            mean_width_px=mean_w,
            length=to_length(length_px, ppmm),
            confidence=conf,
            start_feature=s_feat,
            end_feature=e_feat,
        ))
    return traces


def import_extraction_to_project(
    project,
    front: ExtractionResult | None = None,
    back: ExtractionResult | None = None,
    via_matches: Sequence[ViaMatch] = (),
    *,
    evidence_tag: str = "cv-auto",
) -> dict[str, int]:
    """Persist CV-detected vias, pads, traces, and cross-side via pairs into a Project.

    All imported items are explicitly tagged with ``evidence_tag`` and capped at
    ``POSSIBLE``/``LIKELY`` (never ``CONFIRMED``), preserving the lab distinction
    between automated CV hypotheses and multimeter-verified ground truth.
    """
    label_to_node_id: dict[tuple[Side, str], int] = {}
    counts = {"vias": 0, "pads": 0, "via_pairs": 0, "traces": 0}

    with project.repo.transaction():
        for res in (front, back):
            if res is None:
                continue
            for v in res.vias:
                n = v.to_node()
                n.evidence = evidence_tag
                if n.confidence is Confidence.CONFIRMED:
                    n.confidence = Confidence.LIKELY
                nid = project.repo.add_node(n)
                label_to_node_id[(res.side, v.label)] = nid
                counts["vias"] += 1
            for p in res.pads:
                n = p.to_node()
                n.evidence = evidence_tag
                if n.confidence is Confidence.CONFIRMED:
                    n.confidence = Confidence.LIKELY
                nid = project.repo.add_node(n)
                label_to_node_id[(res.side, p.label)] = nid
                counts["pads"] += 1
            for t in res.traces:
                s_id = label_to_node_id.get((res.side, t.start_feature)) if t.start_feature else None
                e_id = label_to_node_id.get((res.side, t.end_feature)) if t.end_feature else None
                path = t.to_path()
                path.start_node_id = s_id
                path.end_node_id = e_id
                path.evidence = evidence_tag
                if path.status is Confidence.CONFIRMED:
                    path.status = Confidence.LIKELY
                project.repo.add_path(path)
                counts["traces"] += 1

        for m in via_matches:
            fid = label_to_node_id.get((Side.FRONT, m.front.label))
            bid = label_to_node_id.get((Side.BACK, m.back.label))
            if fid is not None and bid is not None:
                project.repo.add_via_pair(ViaPair(None, fid, bid, Confidence.LIKELY))
                counts["via_pairs"] += 1

    return counts

