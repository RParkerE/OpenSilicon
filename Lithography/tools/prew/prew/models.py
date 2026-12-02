"""Plain-data domain model. No I/O, no Qt, no SQLite here."""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import StrEnum
import math

Point = tuple[float, float]
Matrix3 = list[list[float]]


class Confidence(StrEnum):
    """Evidence grade. `REJECTED` is retained, never deleted (PRD §10)."""
    CONFIRMED = "confirmed"
    LIKELY = "likely"
    POSSIBLE = "possible"
    UNKNOWN = "unknown"
    REJECTED = "rejected"


class Side(StrEnum):
    FRONT = "front"
    BACK = "back"

    @property
    def other(self) -> "Side":
        return Side.BACK if self is Side.FRONT else Side.FRONT


class NodeType(StrEnum):
    PIN = "pin"
    VIA = "via"
    PAD = "pad"
    TESTPOINT = "testpoint"
    THROUGH_HOLE = "through_hole"
    CONNECTOR_PIN = "connector_pin"
    COMPONENT_PIN = "component_pin"
    MOUNTING_HOLE = "mounting_hole"
    JUNCTION = "junction"  # T-junction / branch point on a trace


# Confidence sets used to filter evidence when building graphs.
ANY_EVIDENCE = frozenset(c for c in Confidence if c is not Confidence.REJECTED)
LIKELY_OR_BETTER = frozenset({Confidence.CONFIRMED, Confidence.LIKELY})
CONFIRMED_ONLY = frozenset({Confidence.CONFIRMED})

NET_COLORS = ["#ff5252", "#40c4ff", "#ffd740", "#69f0ae", "#e040fb",
              "#ffab40", "#7c4dff", "#18ffff", "#f48fb1", "#c6ff00"]


@dataclass(slots=True)
class ImageRecord:
    id: int | None
    side: Side
    filename: str          # relative to project dir
    width: int
    height: int
    checksum: str
    label: str = ""


@dataclass(slots=True)
class Net:
    id: int | None
    name: str
    status: Confidence = Confidence.UNKNOWN
    color: str = NET_COLORS[1]
    notes: str = ""


@dataclass(slots=True)
class Node:
    id: int | None
    type: NodeType
    side: Side
    x_px: float
    y_px: float
    label: str = ""
    x_mm: float | None = None
    y_mm: float | None = None
    net_id: int | None = None
    confidence: Confidence = Confidence.UNKNOWN
    evidence: str = ""
    notes: str = ""


@dataclass(slots=True)
class ViaPair:
    """One physical hole seen on both sides: two nodes, one electrical point."""
    id: int | None
    front_node_id: int
    back_node_id: int
    confidence: Confidence = Confidence.UNKNOWN


@dataclass(slots=True)
class Path:
    id: int | None
    side: Side
    points: list[Point]
    net_id: int | None = None
    status: Confidence = Confidence.UNKNOWN
    start_node_id: int | None = None
    end_node_id: int | None = None
    evidence: str = ""
    notes: str = ""


@dataclass(slots=True)
class ControlPoint:
    """One physical point clicked on both images.

    Coordinates are raw image pixels. The back coordinate is not pre-mirrored:
    the view mirror is display-only, and any reflection is inside the homography.
    Millimetres are not stored here; scale is a property of the canvas.
    """
    id: int | None
    front_x: float
    front_y: float
    back_x: float
    back_y: float
    label: str = ""
    enabled: bool = True


@dataclass(slots=True)
class Registration:
    """Maps raw image pixels onto the shared canvas.

    Homography: the canvas is the front image. ``front_homography`` is the
    identity, so the front is not resampled. ``back_homography`` maps raw back
    pixels onto that canvas. A reflection, when the clicks require one, is
    inside that matrix (its determinant is negative) and must not be applied
    again. ``mirror_back`` only records how the back photo was shown while
    clicking. ``rms_back`` and ``max_residual_back`` are the correspondence
    error in front-image pixels; the front residual fields are unused.

    Prealigned: both images already share the canvas. Both homographies are
    the identity and neither image is resampled.

    Scale is optional. ``pixels_per_mm`` is one isotropic scale. ``(xmin, ymin)``
    is the bottom-left corner of the canvas in millimetres (+X right, +Y up);
    ``xmax`` and ``ymax`` are the opposite corner. With no scale, positions
    are pixels only.
    """
    method: str
    front_homography: Matrix3
    back_homography: Matrix3
    width: int
    height: int
    mirror_back: bool = False
    rms_front: float | None = None
    rms_back: float | None = None
    max_residual_front: float | None = None
    max_residual_back: float | None = None
    pixels_per_mm: float | None = None
    xmin: float | None = None
    xmax: float | None = None
    ymin: float | None = None
    ymax: float | None = None
    revision: int = 0

    @property
    def has_mm(self) -> bool:
        return (self.pixels_per_mm is not None and math.isfinite(self.pixels_per_mm)
                and self.pixels_per_mm > 0
                and self.xmin is not None and math.isfinite(self.xmin)
                and self.ymax is not None and math.isfinite(self.ymax))

    @property
    def homography(self) -> dict[Side, Matrix3]:
        return {Side.FRONT: self.front_homography, Side.BACK: self.back_homography}


@dataclass(slots=True)
class ProjectInfo:
    name: str
    description: str = ""
    created_at: str = ""
    modified_at: str = ""


@dataclass(slots=True)
class Issue:
    code: str
    severity: str          # 'error' | 'warning' | 'info'
    message: str
    refs: tuple[str, ...] = field(default_factory=tuple)
