"""Pure 2D canvas geometry: distances, bounding boxes, feature counts, snapping, and hit-testing."""
from __future__ import annotations

from collections import Counter
from dataclasses import dataclass
import math
from typing import Iterable, Sequence

from .models import Node, Point


# ---- measurement --------------------------------------------------------
@dataclass(frozen=True, slots=True)
class BBox:
    xmin: float
    ymin: float
    xmax: float
    ymax: float

    @property
    def width(self) -> float:
        return self.xmax - self.xmin

    @property
    def height(self) -> float:
        return self.ymax - self.ymin

    def contains(self, x: float, y: float) -> bool:
        return self.xmin <= x <= self.xmax and self.ymin <= y <= self.ymax


@dataclass(frozen=True, slots=True)
class Length:
    px: float
    mm: float | None


def distance(a: Point, b: Point) -> float:
    return math.hypot(b[0] - a[0], b[1] - a[1])


def polyline_length(pts: Sequence[Point]) -> float:
    return float(sum(distance(a, b) for a, b in zip(pts, pts[1:])))


def bounding_box(pts: Iterable[Point]) -> BBox:
    pts = list(pts)
    if not pts:
        raise ValueError("No points.")
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    return BBox(min(xs), min(ys), max(xs), max(ys))


def to_length(px: float, pixels_per_mm: float | None) -> Length:
    valid_scale = pixels_per_mm is not None and math.isfinite(pixels_per_mm) and pixels_per_mm > 0
    return Length(float(px), float(px) / pixels_per_mm if valid_scale else None)


def feature_count(nodes: Iterable[Node], bbox: BBox | None = None, side=None) -> Counter:
    c: Counter = Counter()
    for n in nodes:
        if side is not None and n.side != side:
            continue
        if bbox is None or bbox.contains(n.x_px, n.y_px):
            c[n.type.value] += 1
    return c


def format_length(length: Length) -> str:
    return f"{length.px:.1f} px" + (f" = {length.mm:.3f} mm" if length.mm is not None else "")


# ---- snapping & polyline hit-testing ------------------------------------
@dataclass(frozen=True, slots=True)
class SnapResult:
    x: float
    y: float
    kind: str                 # 'node' | 'endpoint' | 'grid' | 'none'
    ref_id: int | None = None  # node id or path id


def _nearest(x: float, y: float, items: Iterable[tuple[int, float, float]], radius: float):
    best, best_d = None, math.inf
    for id_, ix, iy in items:
        d = math.hypot(ix - x, iy - y)
        if d <= radius and d < best_d:
            best, best_d = (id_, ix, iy), d
    return best


def snap_point(x: float, y: float, *, radius: float,
               nodes: Iterable[tuple[int, float, float]] = (),
               endpoints: Iterable[tuple[int, float, float]] = (),
               grid: float | None = None,
               snap_nodes: bool = True, snap_endpoints: bool = True) -> SnapResult:
    """Priority: node > path endpoint > grid. `radius` is in canvas px."""
    if snap_nodes and (hit := _nearest(x, y, nodes, radius)):
        return SnapResult(hit[1], hit[2], "node", hit[0])
    if snap_endpoints and (hit := _nearest(x, y, endpoints, radius)):
        return SnapResult(hit[1], hit[2], "endpoint", hit[0])
    if grid is not None and math.isfinite(grid) and grid > 0:
        return SnapResult(round(x / grid) * grid, round(y / grid) * grid, "grid")
    return SnapResult(x, y, "none")


def hit_test_paths(paths: Iterable[tuple[int, list[tuple[float, float]]]], x: float, y: float,
                   radius: float) -> int | None:
    """Id of the path whose polyline passes nearest (x, y) within `radius`, else None."""
    best, best_d = None, math.inf
    for pid, pts in paths:
        for (x1, y1), (x2, y2) in zip(pts, pts[1:]):
            dx, dy = x2 - x1, y2 - y1
            L2 = dx * dx + dy * dy
            t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((x - x1) * dx + (y - y1) * dy) / L2))
            d = math.hypot(x - (x1 + t * dx), y - (y1 + t * dy))
            if d <= radius and d < best_d:
                best, best_d = pid, d
    return best
