"""Project service: owns the folder layout and enforces cross-table rules.

Layout:  <root>/project.sqlite3   (system of record)
         <root>/images/           (imported originals, never modified)
         <root>/derived/          (aligned canvases; reproducible cache)
"""
from __future__ import annotations

import re
import shutil
import sqlite3
from pathlib import Path as FsPath

from . import imaging, registration as reg_math, storage
from .models import (Confidence, ControlPoint, ImageRecord, Net, NET_COLORS, Node, NodeType,
                     Path, Registration, Side, ViaPair)
from .storage import Repository

DB_NAME = "project.sqlite3"


class ProjectError(Exception):
    pass


class Project:
    def __init__(self, root: FsPath, conn: sqlite3.Connection):
        self.root = root
        self.conn = conn
        self.repo = Repository(conn)
        self._reg: Registration | None = self.repo.get_registration()

    # ---- lifecycle ----------------------------------------------------
    @classmethod
    def create(cls, parent: FsPath, name: str, description: str = "", in_place: bool = False) -> "Project":
        """New project at <parent>/<name>/, or directly in <parent> when `in_place` (existing
        files in the folder are left untouched)."""
        safe = re.sub(r"[^\w.\- ]+", "_", name).strip() or "project"
        root = FsPath(parent) if in_place else FsPath(parent) / safe
        if (root / DB_NAME).exists():
            raise ProjectError(f"A project already exists at {root}")
        (root / "images").mkdir(parents=True, exist_ok=True)
        (root / "derived").mkdir(exist_ok=True)
        conn = storage.connect(root / DB_NAME)
        storage.init_schema(conn)
        p = cls(root, conn)
        p.repo.init_project(name, description)
        return p

    @classmethod
    def open(cls, root: FsPath) -> "Project":
        """`root` may be the project folder or its project.sqlite3 file."""
        root = FsPath(root)
        if root.is_file():
            root = root.parent
        if not (root / DB_NAME).is_file():
            raise ProjectError(f"No {DB_NAME} in {root}")
        conn = storage.connect(root / DB_NAME)
        storage.check_version(conn)
        storage.init_schema(conn)           # idempotent; adds tables from newer minor versions
        (root / "derived").mkdir(exist_ok=True)
        return cls(root, conn)

    def close(self) -> None:
        self.conn.close()

    @property
    def registration(self) -> Registration | None:
        return self._reg

    @property
    def pixels_per_mm(self) -> float | None:
        return self._reg.pixels_per_mm if self._reg else None

    # ---- images -------------------------------------------------------
    def import_image(self, src: FsPath, side: Side, label: str = "") -> ImageRecord:
        src = FsPath(src)
        if src.suffix.lower() not in imaging.SUPPORTED_SUFFIXES:
            raise ProjectError(f"Unsupported image type: {src.suffix}")
        w, h = imaging.image_size(src)
        # All images of one side share one raw pixel grid (one homography per side).
        ref = self.repo.images(side)
        if ref and (ref[0].width, ref[0].height) != (w, h):
            raise ProjectError(f"{side.value} images must share one size; expected "
                               f"{ref[0].width}x{ref[0].height}, got {w}x{h}.")
        if self._reg and self._reg.method == "prealigned" and (w, h) != (self._reg.width, self._reg.height):
            raise ProjectError("Pre-aligned project: image size must match the shared canvas.")
        digest = imaging.sha256_file(src)
        for existing in ref:
            if existing.checksum == digest:
                return existing
        dest = self.root / "images" / f"{side.value}_{digest[:8]}_{src.name}"
        shutil.copy2(src, dest)
        rec = ImageRecord(None, side, str(dest.relative_to(self.root)), w, h, digest, label or src.stem)
        rec.id = self.repo.add_image(rec)
        return rec

    def import_prealigned_pair(self, front: FsPath, back: FsPath,
                               pixels_per_mm: float | None = None) -> tuple[ImageRecord, ImageRecord]:
        """Images already on one shared pixel grid: identity registration, no resampling."""
        fw, fh = imaging.image_size(front)
        if imaging.image_size(back) != (fw, fh):
            raise ProjectError("Pre-aligned front/back images must have identical dimensions.")
        a = self.import_image(front, Side.FRONT, "Front (aligned)")
        b = self.import_image(back, Side.BACK, "Back (aligned)")
        self.apply_registration(reg_math.prealigned(fw, fh, pixels_per_mm))
        return a, b

    def primary_image(self, side: Side) -> ImageRecord | None:
        imgs = self.repo.images(side)
        return imgs[0] if imgs else None

    def image_path(self, img: ImageRecord) -> FsPath:
        return self.root / img.filename

    def aligned_path(self, img: ImageRecord) -> FsPath:
        """Image on the shared canvas. Generated lazily; cache keyed by registration revision.

        An identity homography on a matching-size image is not resampled: cubic
        filtering of an identity warp is not pixel-exact, and the front image is
        the reference.
        """
        reg = self._reg
        same_dims = reg is not None and (img.width, img.height) == (reg.width, reg.height)
        if reg is None or reg.method == "prealigned" or (
                same_dims and reg_math.is_identity(reg.homography[img.side])):
            return self.image_path(img)
        out = self.root / "derived" / f"aligned_{img.id}_r{reg.revision}.png"
        if not out.exists():
            for stale in (self.root / "derived").glob(f"aligned_{img.id}_r*.png"):
                stale.unlink()
            arr = imaging.load_rgba(self.image_path(img))
            imaging.save_rgba(imaging.warp_rgba(arr, reg.homography[img.side], (reg.width, reg.height)), out)
        return out

    # ---- registration -------------------------------------------------
    def has_annotations(self) -> bool:
        return bool(self.repo.nodes() or self.repo.paths())

    def apply_registration(self, reg: Registration, control_points: list[ControlPoint] | None = None) -> bool:
        """Persist a registration. Annotation pixels are not moved.

        The canvas of a homography registration is the front image, so re-fitting
        the back does not relocate marks placed on that image. A scale already
        set on the same pixel frame is kept. Returns True when annotations
        existed on a different canvas: their pixels were left as they were and
        no longer match this frame (the caller should have warned).
        """
        old = self._reg
        stranded = old is not None and self.has_annotations() and not reg_math.same_canvas(old, reg)
        if not reg.has_mm and old is not None and old.has_mm and reg_math.same_canvas(old, reg):
            reg.pixels_per_mm = old.pixels_per_mm
            reg.xmin, reg.xmax, reg.ymin, reg.ymax = old.xmin, old.xmax, old.ymin, old.ymax
        with self.repo.transaction():
            if control_points is not None:
                self.repo.replace_control_points(control_points)
            reg.revision = self.repo.save_registration(reg)
            self._rewrite_node_mm(reg)
        self._reg = reg
        return stranded

    def set_scale(self, pixels_per_mm: float, xmin: float = 0.0, ymin: float = 0.0) -> None:
        """Isotropic millimetre scale of the current canvas. Pixels do not move."""
        if self._reg is None:
            raise ProjectError("Register the images, or import an aligned pair, before setting a scale.")
        xmin, xmax, ymin, ymax = reg_math.scale_frame(
            self._reg.width, self._reg.height, pixels_per_mm, xmin, ymin)
        self._reg.pixels_per_mm = pixels_per_mm
        self._reg.xmin, self._reg.xmax, self._reg.ymin, self._reg.ymax = xmin, xmax, ymin, ymax
        with self.repo.transaction():
            self.repo.save_scale(self._reg)
            self._rewrite_node_mm(self._reg)

    def clear_scale(self) -> None:
        """Drop the millimetre interpretation. Canvas pixels stay."""
        if self._reg is None:
            raise ProjectError("There is no registration to clear a scale from.")
        self._reg.pixels_per_mm = None
        self._reg.xmin = self._reg.xmax = self._reg.ymin = self._reg.ymax = None
        with self.repo.transaction():
            self.repo.save_scale(self._reg)
            self._rewrite_node_mm(self._reg)

    def _rewrite_node_mm(self, reg: Registration) -> None:
        for n in self.repo.nodes():
            got = reg_math.canvas_to_mm(reg, n.x_px, n.y_px)
            xm, ym = got if got else (None, None)
            self.repo.update_node(n.id, x_mm=xm, y_mm=ym)

    # ---- annotations --------------------------------------------------
    def _mm(self, x: float, y: float) -> tuple[float | None, float | None]:
        r = reg_math.canvas_to_mm(self._reg, x, y) if self._reg else None
        return r if r else (None, None)

    def create_net(self, name: str, status: Confidence = Confidence.UNKNOWN) -> int:
        color = NET_COLORS[len(self.repo.nets()) % len(NET_COLORS)]
        return self.repo.add_net(Net(None, name, status, color))

    def create_node(self, type_: NodeType, side: Side, x: float, y: float, label: str = "",
                    confidence: Confidence = Confidence.UNKNOWN, net_id: int | None = None,
                    evidence: str = "", notes: str = "") -> int:
        xm, ym = self._mm(x, y)
        return self.repo.add_node(Node(None, type_, side, x, y, label, xm, ym, net_id,
                                       confidence, evidence, notes))

    def move_node(self, node_id: int, x: float, y: float) -> None:
        """Move a node; attached trace endpoints follow so geometry stays consistent."""
        xm, ym = self._mm(x, y)
        with self.repo.transaction():
            self.repo.update_node(node_id, x_px=x, y_px=y, x_mm=xm, y_mm=ym)
            for p in self.repo.paths():
                pts = list(p.points)
                if not pts:
                    continue
                if p.start_node_id == node_id:
                    pts[0] = (x, y)
                if p.end_node_id == node_id:
                    pts[-1] = (x, y)
                if pts != p.points:
                    self.repo.set_path_points(p.id, pts)

    def create_via_pair(self, type_: NodeType, side: Side, x: float, y: float, label: str,
                        confidence: Confidence = Confidence.UNKNOWN) -> int:
        """Both halves start at the same canvas point (valid once sides are registered);
        each half can be moved independently to absorb registration error."""
        if type_ not in (NodeType.VIA, NodeType.THROUGH_HOLE):
            raise ProjectError("Pairs are only for via / through_hole nodes.")
        with self.repo.transaction():
            a = self.create_node(type_, side, x, y, label, confidence)
            b = self.create_node(type_, side.other, x, y, label, confidence)
            f, k = (a, b) if side is Side.FRONT else (b, a)
            return self.repo.add_via_pair(ViaPair(None, f, k, confidence))

    def create_path(self, side: Side, points: list[tuple[float, float]], net_id: int | None = None,
                    status: Confidence = Confidence.UNKNOWN, start_node_id: int | None = None,
                    end_node_id: int | None = None, evidence: str = "", notes: str = "") -> int:
        if len(points) < 2:
            raise ProjectError("A trace needs at least two points.")
        with self.repo.transaction():
            pid = self.repo.add_path(Path(None, side, list(points), net_id, status,
                                          start_node_id, end_node_id, evidence, notes))
            if net_id is not None:   # endpoints inherit the net only if unassigned
                for nid in (start_node_id, end_node_id):
                    n = self.repo.get_node(nid) if nid else None
                    if n and n.net_id is None:
                        self.repo.update_node(nid, net_id=net_id)
        return pid
