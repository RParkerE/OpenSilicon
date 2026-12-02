"""Register a planar board's back image onto the front, and optionally scale it.

Two pinhole views of one plane are related by a homography: a 3x3 projective
transform with 8 degrees of freedom. Four non-collinear point pairs in general
position (no three collinear) determine it; more pairs make the fit
overdetermined. This module estimates that homography from clicked
correspondences and maps raw back pixels onto the front image. The front is the
reference canvas and is not resampled.

The view-mirror flag is not part of the fit. Flipping the board over is a
reflection, and a homography may have negative determinant, so any reflection
is already inside the mapped pixels. Applying the view mirror again would
flip the back a second time.

A millimetre scale is independent of alignment. Once both images share the
front pixel grid, an optional isotropic pixels-per-mm (plus an origin)
interprets those pixels as millimetres. That number is meaningful when the
front view is orthographic — a scan, or a photo taken square-on — and the
pixels are square. It does not remove perspective from an oblique photo.

Pixel coordinates are continuous: a pixel centre is at +0.5 (Qt's scene
convention). Canvas +X is right and +Y is down. Millimetres are +X right and
+Y up. The default origin is the bottom-left corner of the canvas.

Residuals are Euclidean distances in front-image pixels. With exactly four
pairs the homography interpolates them, so the residual is ~0 and does not
measure accuracy. Leave-one-out error, which needs five or more pairs, is the
held-out estimate.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math

import cv2
import numpy as np

from .models import ControlPoint, Matrix3, Registration

MIN_POINTS = 4
MAX_CANVAS_PIXELS = 150_000_000
THIN_CLOUD_RATIO = 0.05     # singular-value ratio below which the point cloud is barely 2D
CLOSE_PAIR_PX = 3.0         # minimum separation between distinct clicks before warning
IDENTITY_ATOL = 1e-6
HOMOG_W_EPS = 1e-12         # threshold below which homogeneous scale w is treated as at infinity
DLT_RANK_RTOL = 1e-9        # relative singular-value floor for rank-8 Hartley-normalized DLT
MIN_NORM_DET = 1e-9         # determinant floor on Frobenius-normalized homography in Hartley space
CEIL_EPS = 1e-9             # IEEE-754 guard against spurious +1 pixel on exact scale roundtrips

# Backwards-compatible internal aliases
_THIN = THIN_CLOUD_RATIO
_CLOSE_PX = CLOSE_PAIR_PX


class RegistrationError(ValueError):
    pass


def _as_point_array(pts: np.ndarray | list, name: str = "points") -> np.ndarray:
    arr = np.asarray(pts, dtype=np.float64)
    if arr.ndim != 2 or arr.shape[1] != 2:
        raise RegistrationError(f"{name} must have shape (N, 2).")
    if not np.all(np.isfinite(arr)):
        raise RegistrationError(f"{name} must contain only finite coordinates.")
    return arr


def _as_homography(H: Matrix3 | np.ndarray) -> np.ndarray:
    mat = np.asarray(H, dtype=np.float64)
    if mat.shape != (3, 3) or not np.all(np.isfinite(mat)):
        raise RegistrationError("Homography must be a finite 3x3 matrix.")
    return mat


def _hartley_normalize(pts: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Isotropic Hartley normalization: zero-mean, mean Euclidean radius = sqrt(2)."""
    mean = pts.mean(axis=0)
    centered = pts - mean
    mean_dist = float(np.linalg.norm(centered, axis=1).mean())
    if mean_dist <= HOMOG_W_EPS:
        raise RegistrationError("Points are coincident; spread them over the board in 2D.")
    scale = math.sqrt(2.0) / mean_dist
    T = np.array([[scale, 0.0, -scale * mean[0]],
                  [0.0, scale, -scale * mean[1]],
                  [0.0, 0.0, 1.0]], dtype=np.float64)
    return centered * scale, T


def _dlt_rank_ok(src_norm: np.ndarray, dst_norm: np.ndarray) -> bool:
    """Verify the Hartley-normalized 2N x 9 DLT system has full rank 8.

    Rejects all-collinear sets, 3-of-4 collinear subsets, (N-1)-collinear sets,
    and duplicate points that leave fewer than 4 points in general position.
    """
    n = len(src_norm)
    A = np.zeros((2 * n, 9), dtype=np.float64)
    x, y = src_norm[:, 0], src_norm[:, 1]
    u, v = dst_norm[:, 0], dst_norm[:, 1]
    A[0::2, 0] = -x
    A[0::2, 1] = -y
    A[0::2, 2] = -1.0
    A[0::2, 6] = u * x
    A[0::2, 7] = u * y
    A[0::2, 8] = u
    A[1::2, 3] = -x
    A[1::2, 4] = -y
    A[1::2, 5] = -1.0
    A[1::2, 6] = v * x
    A[1::2, 7] = v * y
    A[1::2, 8] = v
    sv = np.linalg.svd(A, compute_uv=False)
    return len(sv) >= 8 and sv[0] > HOMOG_W_EPS and (sv[7] / sv[0]) > DLT_RANK_RTOL


def mirror_matrix(width: float) -> np.ndarray:
    """Horizontal flip about the image centre, in continuous coordinates: x' = width - x."""
    if not math.isfinite(width) or width <= 0:
        raise RegistrationError("Image width must be positive and finite.")
    return np.array([[-1.0, 0.0, float(width)], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def is_identity(H: Matrix3 | np.ndarray, atol: float = IDENTITY_ATOL) -> bool:
    """Projectively scale-invariant check: H ~ I (up to non-zero scalar factor)."""
    mat = np.asarray(H, dtype=np.float64)
    if mat.shape != (3, 3) or not np.all(np.isfinite(mat)):
        return False
    scale = mat[2, 2]
    if abs(scale) <= HOMOG_W_EPS:
        return False
    return bool(np.allclose(mat / scale, np.eye(3), atol=atol))


def mm_to_canvas_matrix(xmin: float, ymax: float, ppmm: float) -> np.ndarray:
    if not (math.isfinite(xmin) and math.isfinite(ymax) and math.isfinite(ppmm) and ppmm > 0):
        raise RegistrationError("Scale parameters must be finite with positive pixels_per_mm.")
    return np.array([[ppmm, 0.0, -xmin * ppmm],
                     [0.0, -ppmm, ymax * ppmm],
                     [0.0, 0.0, 1.0]], dtype=np.float64)


def canvas_size(xmin: float, xmax: float, ymin: float, ymax: float, ppmm: float) -> tuple[int, int]:
    if not all(math.isfinite(v) for v in (xmin, xmax, ymin, ymax, ppmm)):
        raise RegistrationError("Bounds and pixels_per_mm must be finite.")
    if ppmm <= 0:
        raise RegistrationError("pixels_per_mm must be positive.")
    raw_w = (xmax - xmin) * ppmm
    raw_h = (ymax - ymin) * ppmm
    if raw_w <= 0 or raw_h <= 0:
        raise RegistrationError("Output bounds must have positive width and height.")
    w = int(math.ceil(raw_w - CEIL_EPS))
    h = int(math.ceil(raw_h - CEIL_EPS))
    if w <= 0 or h <= 0:
        raise RegistrationError("Output bounds must have positive width and height.")
    if w * h > MAX_CANVAS_PIXELS:
        raise RegistrationError(f"Canvas {w}x{h} exceeds {MAX_CANVAS_PIXELS:,} px; lower px/mm or bounds.")
    return w, h


def scale_frame(width: int, height: int, ppmm: float, xmin: float = 0.0, ymin: float = 0.0
                ) -> tuple[float, float, float, float]:
    """(xmin, xmax, ymin, ymax) for an isotropic scale of a w x h canvas.

    ``(xmin, ymin)`` is the bottom-left corner in millimetres. ``+X`` is right
    and ``+Y`` is up, so the top-left corner is ``(xmin, ymax)``.
    """
    if width <= 0 or height <= 0:
        raise RegistrationError("Canvas width and height must be positive.")
    if not math.isfinite(ppmm) or ppmm <= 0:
        raise RegistrationError("pixels_per_mm must be positive and finite.")
    if not math.isfinite(xmin) or not math.isfinite(ymin):
        raise RegistrationError("Scale origin must be finite.")
    return float(xmin), float(xmin) + width / ppmm, float(ymin), float(ymin) + height / ppmm


def pixels_per_mm_from_length(pixel_distance: float, millimetres: float) -> float:
    """Isotropic scale from one known length on the reference canvas.

    Accurate when that canvas is an orthographic view with square pixels.
    """
    if (not math.isfinite(pixel_distance) or not math.isfinite(millimetres)
            or pixel_distance <= 0 or millimetres <= 0):
        raise RegistrationError("Pixel and millimetre distances must be positive and finite.")
    return float(pixel_distance / millimetres)


def apply_h(H: np.ndarray | Matrix3, pts: np.ndarray) -> np.ndarray:
    """Apply 3x3 projective transform to (N, 2) points.

    Points mapped onto the projective line at infinity (|w| <= HOMOG_W_EPS)
    produce NaN rather than silently collapsing to (0, 0).
    """
    mat = _as_homography(H)
    arr = np.asarray(pts, dtype=np.float64)
    if arr.size == 0:
        return np.empty((0, 2), dtype=np.float64)
    p = arr.reshape(-1, 2)
    ones = np.ones((len(p), 1), dtype=np.float64)
    hom = np.hstack((p, ones)) @ mat.T
    w = hom[:, 2]
    out = np.full((len(p), 2), np.nan, dtype=np.float64)
    valid = np.abs(w) > HOMOG_W_EPS
    if np.any(valid):
        out[valid] = hom[valid, :2] / w[valid, None]
    return out


def _homogeneous_weights(H: np.ndarray, pts: np.ndarray) -> np.ndarray:
    return pts[:, 0] * H[2, 0] + pts[:, 1] * H[2, 1] + H[2, 2]


def _canonicalize_homography(H: np.ndarray, src: np.ndarray) -> np.ndarray:
    """Normalize scale and sign so all control points have positive w_i.

    When w_i > 0 across the board, the Jacobian determinant sign matches
    sign(det(H)), so det(H) < 0 unambiguously indicates a reflection.
    """
    w = _homogeneous_weights(H, src)
    max_abs_w = float(np.max(np.abs(w)))
    if max_abs_w <= HOMOG_W_EPS or np.min(np.abs(w)) <= HOMOG_W_EPS * max_abs_w:
        raise RegistrationError("Homography maps a control point onto the horizon (line at infinity).")
    if float(np.min(w)) < 0.0 < float(np.max(w)):
        raise RegistrationError(
            "Correspondences cross the projective horizon (check for swapped or twisted points).")
    sign = 1.0 if float(np.mean(w)) > 0.0 else -1.0
    denom = abs(float(H[2, 2]))
    scale = (sign / denom) if denom > HOMOG_W_EPS else (sign / float(np.linalg.norm(H)))
    return H * scale


def fit_homography(src: np.ndarray, dst: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Least-squares homography src -> dst, using every point (no RANSAC).

    Returns ``(H, per-point Euclidean residual in dst units)``. Outliers are
    the caller's to disable; a robust estimator would hide them.
    """
    src_a = _as_point_array(src, "Source points")
    dst_a = _as_point_array(dst, "Destination points")
    if len(src_a) != len(dst_a):
        raise RegistrationError("Source and destination point counts differ.")
    if len(src_a) < MIN_POINTS:
        raise RegistrationError(f"At least {MIN_POINTS} point pairs are required.")
    src_norm, T_src = _hartley_normalize(src_a)
    dst_norm, T_dst = _hartley_normalize(dst_a)
    if not _dlt_rank_ok(src_norm, dst_norm):
        raise RegistrationError(
            "Points are collinear or degenerate; need at least 4 points in general 2D position.")

    H, _ = cv2.findHomography(src_a, dst_a, method=0)
    if H is None or not np.all(np.isfinite(H)):
        raise RegistrationError("Could not compute a homography from these points.")

    # Verify invertibility in Hartley-normalized space (invariant to pixel-scale conditioning).
    H_norm = T_dst @ H @ np.linalg.inv(T_src)
    norm_f = float(np.linalg.norm(H_norm))
    if norm_f <= HOMOG_W_EPS or abs(float(np.linalg.det(H_norm / norm_f))) <= MIN_NORM_DET:
        raise RegistrationError("Computed homography is singular or degenerate.")

    H = _canonicalize_homography(H, src_a)
    proj = apply_h(H, src_a)
    if not np.all(np.isfinite(proj)):
        raise RegistrationError("Homography produces non-finite projections on the control points.")
    return H, np.linalg.norm(proj - dst_a, axis=1)


def leave_one_out(src: np.ndarray, dst: np.ndarray) -> np.ndarray | None:
    """Held-out error per point, in dst units. Needs n >= 5; otherwise None."""
    src_a = _as_point_array(src, "Source points")
    dst_a = _as_point_array(dst, "Destination points")
    n = len(src_a)
    if n < MIN_POINTS + 1:
        return None
    out = np.full(n, np.nan, dtype=np.float64)
    idx = np.arange(n)
    for i in range(n):
        keep = idx != i
        try:
            H, _ = fit_homography(src_a[keep], dst_a[keep])
            w_i = float(_homogeneous_weights(H, src_a[i:i + 1])[0])
            if w_i <= HOMOG_W_EPS:
                continue
            proj = apply_h(H, src_a[i:i + 1])
            if np.all(np.isfinite(proj)):
                out[i] = float(np.linalg.norm(proj[0] - dst_a[i]))
        except RegistrationError:
            pass
    return out


@dataclass(slots=True)
class CorrespondenceFit:
    """Raw back pixels -> front pixels. Residuals are front-image pixels."""
    H_raw_back_to_front: np.ndarray
    residuals_px: np.ndarray
    loo_px: np.ndarray | None
    rms_px: float
    max_px: float


def fit_back_to_front(front_px: np.ndarray, back_raw_px: np.ndarray) -> CorrespondenceFit:
    """Homography from raw back pixels to front pixels. No extra mirror."""
    front_a = _as_point_array(front_px, "Front points")
    back_a = _as_point_array(back_raw_px, "Back points")
    H, res = fit_homography(back_a, front_a)
    loo = leave_one_out(back_a, front_a)
    return CorrespondenceFit(
        H, res, loo, float(np.sqrt(np.mean(res ** 2))), float(res.max()))


def _thinness(pts: np.ndarray) -> float:
    """0 = collinear, 1 = equally spread in both axes. Ratio of singular values."""
    c = pts - np.mean(pts, axis=0)
    s = np.linalg.svd(c, compute_uv=False)
    return float(s[-1] / s[0]) if s[0] > HOMOG_W_EPS else 0.0


def _closest(pts: np.ndarray) -> float:
    if len(pts) < 2:
        return math.inf
    d = np.linalg.norm(pts[:, None, :] - pts[None, :, :], axis=2)
    np.fill_diagonal(d, math.inf)
    return float(d.min())


def correspondence_warnings(fit: CorrespondenceFit, front_px: np.ndarray, back_raw_px: np.ndarray) -> list[str]:
    front_a = _as_point_array(front_px, "Front points")
    back_a = _as_point_array(back_raw_px, "Back points")
    n = len(front_a)
    warns: list[str] = []
    if n == MIN_POINTS:
        warns.append(
            "Exactly 4 point pairs: a homography has 8 degrees of freedom, so the residual is "
            "zero by construction and does not measure accuracy. Use 6 or more points spread "
            "over the board and read the leave-one-out error.")
    elif fit.loo_px is not None:
        if np.any(np.isfinite(fit.loo_px)):
            warns.append(
                f"Leave-one-out max: {float(np.nanmax(fit.loo_px)):.3f} px "
                "(held-out error in front pixels; this is the accuracy estimate).")
        else:
            warns.append(
                "Leave-one-out error could not be computed: dropping a point leaves a degenerate geometry.")
    for name, cloud in (("front", front_a), ("back", back_a)):
        if _thinness(cloud) < THIN_CLOUD_RATIO:
            warns.append(
                f"The {name} points lie in a very thin region. Spread them toward opposite corners of the board.")
            break
    gap = min(_closest(front_a), _closest(back_a))
    if gap < CLOSE_PAIR_PX:
        warns.append(
            f"Two clicks are only {gap:.2f} px apart. A close pair adds almost no constraint.")
    warns.append(
        "A homography is the mapping between two pinhole photos, or two scans, of one flat board. "
        "It does not remove lens distortion or local stitching error. "
        "Check a landmark you did not click.")
    return warns


@dataclass(slots=True)
class RegistrationResult:
    registration: Registration
    fit: CorrespondenceFit
    warnings: list[str] = field(default_factory=list)


def _enabled(points: list[ControlPoint]) -> tuple[np.ndarray, np.ndarray]:
    pts = [p for p in points if p.enabled]
    if len(pts) < MIN_POINTS:
        raise RegistrationError(f"At least {MIN_POINTS} point pairs are required.")
    front = np.array([[p.front_x, p.front_y] for p in pts], dtype=np.float64)
    back = np.array([[p.back_x, p.back_y] for p in pts], dtype=np.float64)
    return front, back


def register(points: list[ControlPoint], front_size: tuple[int, int], back_size: tuple[int, int],
             mirror_back: bool = True) -> RegistrationResult:
    """Warp the back image onto the front. ``front_size`` becomes the canvas.

    ``back_size`` is the back image the points were clicked on (both sizes must
    be positive). The homography itself comes only from the point pairs.
    ``mirror_back`` is stored as the view preference and is not composed into
    the matrix — a reflection, if the clicks need one, is already in ``H``.
    """
    if len(front_size) != 2 or len(back_size) != 2 or min(*front_size, *back_size) <= 0:
        raise RegistrationError("Image sizes must be positive.")
    front, back = _enabled(points)
    fit = fit_back_to_front(front, back)
    reg = Registration(
        "homography", np.eye(3).tolist(), fit.H_raw_back_to_front.tolist(),
        int(front_size[0]), int(front_size[1]), mirror_back,
        None, fit.rms_px, None, fit.max_px)
    return RegistrationResult(reg, fit, correspondence_warnings(fit, front, back))


def prealigned(width: int, height: int, ppmm: float | None = None) -> Registration:
    """Images already share one pixel grid. Identity warp, no resampling.

    With ``ppmm``, the origin is the bottom-left corner of the image so
    positions convert as well as distances. Without it, coordinates stay in pixels.
    """
    if width <= 0 or height <= 0:
        raise RegistrationError("Image dimensions must be positive.")
    I = np.eye(3).tolist()
    xmin = xmax = ymin = ymax = None
    if ppmm is not None:
        xmin, xmax, ymin, ymax = scale_frame(width, height, ppmm)
    return Registration("prealigned", I, [r[:] for r in I], int(width), int(height), False,
                        pixels_per_mm=ppmm, xmin=xmin, xmax=xmax, ymin=ymin, ymax=ymax)


def same_canvas(a: Registration, b: Registration) -> bool:
    """True when both use the same pixel frame: same size, front not resampled."""
    return ((a.width, a.height) == (b.width, b.height)
            and is_identity(a.front_homography) and is_identity(b.front_homography))


# ---- canvas <-> mm ------------------------------------------------------
def canvas_to_mm(reg: Registration, x: float, y: float) -> tuple[float, float] | None:
    if not reg.has_mm:
        return None
    return reg.xmin + x / reg.pixels_per_mm, reg.ymax - y / reg.pixels_per_mm


def mm_to_canvas(reg: Registration, x_mm: float, y_mm: float) -> tuple[float, float]:
    if not reg.has_mm:
        raise RegistrationError("Registration has no valid physical scale.")
    return (x_mm - reg.xmin) * reg.pixels_per_mm, (reg.ymax - y_mm) * reg.pixels_per_mm


def canvas_remap_matrix(old: Registration, new: Registration) -> np.ndarray | None:
    """old-canvas px -> new-canvas px through a shared millimetre frame.

    None unless both registrations carry a scale. Front-referenced registration
    does not use this: the canvas is the front image, so annotations stay put.
    """
    if not (old.has_mm and new.has_mm):
        return None
    scale = new.pixels_per_mm / old.pixels_per_mm
    tx = (old.xmin - new.xmin) * new.pixels_per_mm
    ty = (new.ymax - old.ymax) * new.pixels_per_mm
    return np.array([[scale, 0.0, tx],
                     [0.0, scale, ty],
                     [0.0, 0.0, 1.0]], dtype=np.float64)


# ---- automated registration (RANSAC keypoints & via constellations) ----
@dataclass(slots=True)
class AutoAlignReport:
    """Outcome of automated front<->back alignment (ready for review or apply)."""
    result: RegistrationResult
    control_points: list[ControlPoint]
    method: str                    # 'akaze_ransac' | 'orb_ransac' | 'via_constellation_ransac'
    mirror_back: bool
    raw_matches: int
    inlier_count: int


def _to_gray_u8(img: np.ndarray) -> np.ndarray:
    arr = np.asarray(img)
    if arr.ndim == 2:
        g = arr
    elif arr.ndim == 3 and arr.shape[2] == 4:
        g = cv2.cvtColor(arr, cv2.COLOR_RGBA2GRAY)
    elif arr.ndim == 3 and arr.shape[2] == 3:
        g = cv2.cvtColor(arr, cv2.COLOR_RGB2GRAY)
    else:
        raise RegistrationError(f"Expected 2D/RGB/RGBA image, got shape {arr.shape}.")
    return g.astype(np.uint8, copy=False)


def _select_spatially_diverse(
    front_pts: np.ndarray,
    back_raw_pts: np.ndarray,
    errors: np.ndarray,
    front_size: tuple[int, int],
    max_points: int,
    min_gap_px: float = CLOSE_PAIR_PX,
) -> list[int]:
    """Pick up to ``max_points`` well-spread, lowest-error inliers across the board."""
    n = len(front_pts)
    if n <= max_points:
        order = np.argsort(errors)
    else:
        # Bucket into a coarse grid, take the best-residual inlier per cell first,
        # then fill remaining slots by lowest residual while enforcing min_gap_px.
        w, h = front_size
        cols = max(2, int(round(math.sqrt(max_points * max(w, 1) / max(h, 1)))))
        rows = max(2, int(round(max_points / cols)))
        buckets: dict[tuple[int, int], int] = {}
        for idx in np.argsort(errors):
            c = min(cols - 1, max(0, int(front_pts[idx, 0] / max(w, 1) * cols)))
            r = min(rows - 1, max(0, int(front_pts[idx, 1] / max(h, 1) * rows)))
            if (c, r) not in buckets:
                buckets[(c, r)] = int(idx)
        chosen = list(buckets.values())
        rest = [int(i) for i in np.argsort(errors) if int(i) not in buckets]
        order = np.array(chosen + rest, dtype=np.int64)

    picked: list[int] = []
    for idx in order:
        i = int(idx)
        if picked:
            d_f = np.linalg.norm(front_pts[picked] - front_pts[i], axis=1)
            d_b = np.linalg.norm(back_raw_pts[picked] - back_raw_pts[i], axis=1)
            if float(np.min(d_f)) < min_gap_px or float(np.min(d_b)) < min_gap_px:
                continue
        picked.append(i)
        if len(picked) >= max_points:
            break
    return picked


def _match_keypoints_hypothesis(
    front_gray: np.ndarray,
    back_gray: np.ndarray,
    mirror_back: bool,
    ratio_thresh: float,
    ransac_reproj_px: float,
    max_control_points: int,
) -> AutoAlignReport | None:
    fh, fw = front_gray.shape[:2]
    bh, bw = back_gray.shape[:2]
    back_work = cv2.flip(back_gray, 1) if mirror_back else back_gray

    clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
    f_eq = clahe.apply(front_gray)
    b_eq = clahe.apply(back_work)

    detectors = []
    if hasattr(cv2, "AKAZE_create"):
        detectors.append(("akaze_ransac", cv2.AKAZE_create(), cv2.NORM_HAMMING))
    elif hasattr(cv2, "AKAZE") and hasattr(cv2.AKAZE, "create"):
        detectors.append(("akaze_ransac", cv2.AKAZE.create(), cv2.NORM_HAMMING))
    if hasattr(cv2, "ORB_create"):
        detectors.append(("orb_ransac", cv2.ORB_create(nfeatures=4000, fastThreshold=10), cv2.NORM_HAMMING))
    elif hasattr(cv2, "ORB") and hasattr(cv2.ORB, "create"):
        detectors.append(("orb_ransac", cv2.ORB.create(nfeatures=4000, fastThreshold=10), cv2.NORM_HAMMING))
    if hasattr(cv2, "SIFT_create"):
        detectors.append(("sift_ransac", cv2.SIFT_create(nfeatures=4000), cv2.NORM_L2))
    elif hasattr(cv2, "SIFT") and hasattr(cv2.SIFT, "create"):
        detectors.append(("sift_ransac", cv2.SIFT.create(nfeatures=4000), cv2.NORM_L2))

    best: AutoAlignReport | None = None
    for method_name, det, norm in detectors:
        kp_f, des_f = det.detectAndCompute(f_eq, None)
        kp_b, des_b = det.detectAndCompute(b_eq, None)
        if des_f is None or des_b is None or len(kp_f) < MIN_POINTS or len(kp_b) < MIN_POINTS:
            continue
        matcher = cv2.BFMatcher(norm, crossCheck=False)
        knn = matcher.knnMatch(des_b, des_f, k=2)
        good = []
        for pair in knn:
            if len(pair) == 2 and pair[0].distance < ratio_thresh * pair[1].distance:
                good.append(pair[0])
        if len(good) < MIN_POINTS:
            continue

        back_m = np.array([kp_b[m.queryIdx].pt for m in good], dtype=np.float64)
        front_p = np.array([kp_f[m.trainIdx].pt for m in good], dtype=np.float64)
        # Convert mirrored keypoint x back to raw un-mirrored back-image pixel coordinates.
        # Note: cv2.flip(img, 1) sends pixel centre (x + 0.5) -> (bw - 1 - x + 0.5) = bw - (x + 0.5),
        # which in OpenCV integer-centre coords is (bw - 1) - x, and in corner coords is bw - x.
        back_raw = back_m.copy()
        if mirror_back:
            back_raw[:, 0] = float(bw) - back_raw[:, 0]

        H_est, mask = cv2.findHomography(back_raw, front_p, cv2.RANSAC, ransacReprojThreshold=ransac_reproj_px)
        if H_est is None or mask is None:
            continue
        inliers = mask.ravel().astype(bool)
        inlier_count = int(np.sum(inliers))
        if inlier_count < MIN_POINTS:
            continue

        f_in = front_p[inliers]
        b_in = back_raw[inliers]
        proj = apply_h(H_est, b_in)
        errs = np.linalg.norm(proj - f_in, axis=1)
        picked = _select_spatially_diverse(f_in, b_in, errs, (fw, fh), max_control_points)
        if len(picked) < MIN_POINTS:
            continue

        cps = [
            ControlPoint(
                id=None,
                front_x=float(f_in[i, 0]),
                front_y=float(f_in[i, 1]),
                back_x=float(b_in[i, 0]),
                back_y=float(b_in[i, 1]),
                label=f"AUTO-{k + 1}",
                enabled=True,
            )
            for k, i in enumerate(picked)
        ]
        try:
            res = register(cps, (fw, fh), (bw, bh), mirror_back=mirror_back)
        except RegistrationError:
            continue

        cand = AutoAlignReport(
            result=res,
            control_points=cps,
            method=method_name,
            mirror_back=mirror_back,
            raw_matches=len(good),
            inlier_count=inlier_count,
        )
        if best is None or (cand.inlier_count, -cand.result.fit.rms_px) > (
            best.inlier_count, -best.result.fit.rms_px
        ):
            best = cand
        if best.inlier_count >= max_control_points:
            break
    return best


def auto_align_images(
    front_rgba: np.ndarray,
    back_rgba: np.ndarray,
    *,
    mirror_back: bool | None = None,
    ratio_thresh: float = 0.78,
    ransac_reproj_px: float = 4.0,
    max_control_points: int = 16,
) -> AutoAlignReport:
    """Automatically estimate front<->back registration via AKAZE/ORB + Lowe ratio + RANSAC.

    When ``mirror_back`` is ``None`` (recommended for unknown captures), both
    mirrored (flipped back scan/photo) and un-mirrored hypotheses are evaluated
    and the consensus model with more RANSAC inliers (tie-broken by lower RMS)
    is returned. The final homography is always refined through PREW's exact
    Hartley-normalized ``register()`` with full leave-one-out verification.

    Algorithmic attribution: Fischler & Bolles (1981) RANSAC; Lowe (2004) ratio
    test; Alcantarilla et al. (2013) AKAZE; Hartley (1997) DLT normalization.
    """
    f_gray = _to_gray_u8(front_rgba)
    b_gray = _to_gray_u8(back_rgba)
    hypotheses = [mirror_back] if mirror_back is not None else [True, False]
    candidates = [
        rep
        for m in hypotheses
        if (rep := _match_keypoints_hypothesis(
            f_gray, b_gray, m, ratio_thresh, ransac_reproj_px, max_control_points
        )) is not None
    ]
    if not candidates:
        raise RegistrationError(
            "Automated keypoint alignment found fewer than 4 consistent inliers. "
            "For boards with different front/back silkscreen or components, try "
            "via-constellation alignment (`auto_align_vias`) or pick 6+ through-hole fiducials manually."
        )
    return max(candidates, key=lambda r: (r.inlier_count, -r.result.fit.rms_px))


def _via_star_descriptors(pts: np.ndarray, k: int = 5) -> np.ndarray:
    """Scale- & rotation-invariant local geometric descriptor for each 2D point.

    For each point, computes ratios of its k nearest neighbor distances to the
    nearest-neighbor distance, plus sorted cyclic angular gaps between rays.
    """
    n = len(pts)
    k_eff = min(k, n - 1)
    desc = np.zeros((n, 2 * k_eff), dtype=np.float64)
    for i in range(n):
        diff = pts - pts[i]
        dists = np.linalg.norm(diff, axis=1)
        dists[i] = math.inf
        nn = np.argsort(dists)[:k_eff]
        d = dists[nn]
        scale = max(float(d[0]), 1e-6)
        ratios = d / scale
        angles = np.sort(np.arctan2(diff[nn, 1], diff[nn, 0]))
        gaps = np.diff(np.concatenate([angles, [angles[0] + 2.0 * math.pi]]))
        gaps = np.sort(gaps)
        desc[i, :k_eff] = ratios
        desc[i, k_eff:] = gaps
    return desc


def auto_align_vias(
    front_vias: list[tuple[float, float]],
    back_vias: list[tuple[float, float]],
    front_size: tuple[int, int],
    back_size: tuple[int, int],
    *,
    mirror_back: bool = True,
    ransac_reproj_px: float = 8.0,
    max_control_points: int = 24,
) -> AutoAlignReport:
    """Automatically align front & back boards using only through-hole via coordinates.

    Inspired by ``cm68/traces`` (via-based RANSAC alignment): because through-hole
    vias pierce the substrate at identical physical positions on both sides, local
    geometric constellation descriptors match even when front/back silkscreen and
    components are completely different.
    """
    if len(front_vias) < MIN_POINTS or len(back_vias) < MIN_POINTS:
        raise RegistrationError(
            f"Need at least {MIN_POINTS} vias on each side for via-constellation alignment "
            f"(got {len(front_vias)} front, {len(back_vias)} back)."
        )
    fw, fh = front_size
    bw, bh = back_size
    f_arr = np.asarray(front_vias, dtype=np.float64)
    b_raw = np.asarray(back_vias, dtype=np.float64)
    b_work = b_raw.copy()
    if mirror_back:
        b_work[:, 0] = float(bw) - b_work[:, 0]

    k = min(5, len(f_arr) - 1, len(b_work) - 1)
    df = _via_star_descriptors(f_arr, k=k)
    db = _via_star_descriptors(b_work, k=k)

    # Mutual / top-2 nearest descriptor candidate pairs for RANSAC.
    dist_mat = np.linalg.norm(db[:, None, :] - df[None, :, :], axis=2)
    cand_b: list[int] = []
    cand_f: list[int] = []
    for bi in range(len(b_work)):
        order = np.argsort(dist_mat[bi])
        for fi in order[:min(2, len(f_arr))]:
            cand_b.append(bi)
            cand_f.append(int(fi))

    src_cand = b_raw[cand_b]
    dst_cand = f_arr[cand_f]
    H_est, mask = cv2.findHomography(
        src_cand, dst_cand, cv2.RANSAC,
        ransacReprojThreshold=ransac_reproj_px, maxIters=5000,
    )
    if H_est is None or mask is None:
        raise RegistrationError("Via-constellation RANSAC failed to find a homography.")

    # Globally snap all consistent 1-to-1 via pairs under the RANSAC homography.
    proj_all = apply_h(H_est, b_raw)
    pair_d = np.linalg.norm(proj_all[:, None, :] - f_arr[None, :, :], axis=2)
    used_f: set[int] = set()
    used_b: set[int] = set()
    matched_pairs: list[tuple[int, int, float]] = []
    flat_order = np.argsort(pair_d, axis=None)
    for flat_idx in flat_order:
        bi, fi = divmod(int(flat_idx), len(f_arr))
        d_val = float(pair_d[bi, fi])
        if d_val > ransac_reproj_px:
            break
        if bi in used_b or fi in used_f:
            continue
        used_b.add(bi)
        used_f.add(fi)
        matched_pairs.append((fi, bi, d_val))

    if len(matched_pairs) < MIN_POINTS:
        raise RegistrationError(
            f"Via-constellation alignment matched only {len(matched_pairs)} via pairs "
            f"within {ransac_reproj_px:.1f} px (need >= {MIN_POINTS})."
        )

    f_in = np.array([f_arr[fi] for fi, _, _ in matched_pairs], dtype=np.float64)
    b_in = np.array([b_raw[bi] for _, bi, _ in matched_pairs], dtype=np.float64)
    errs = np.array([d for _, _, d in matched_pairs], dtype=np.float64)
    # Trim outlier snapped distractors whose error exceeds 3x median (keeps >= MIN_POINTS).
    if len(errs) > MIN_POINTS:
        med = float(np.median(errs))
        tight_cap = max(2.0, 3.0 * med)
        keep = errs <= tight_cap
        if int(np.sum(keep)) >= MIN_POINTS:
            f_in, b_in, errs = f_in[keep], b_in[keep], errs[keep]
    picked = _select_spatially_diverse(f_in, b_in, errs, (fw, fh), max_control_points)
    if len(picked) < MIN_POINTS:
        raise RegistrationError("Matched vias are too clustered or collinear to form a valid homography.")

    cps = [
        ControlPoint(
            id=None,
            front_x=float(f_in[i, 0]),
            front_y=float(f_in[i, 1]),
            back_x=float(b_in[i, 0]),
            back_y=float(b_in[i, 1]),
            label=f"VIA-{k + 1}",
            enabled=True,
        )
        for k, i in enumerate(picked)
    ]
    res = register(cps, front_size, back_size, mirror_back=mirror_back)
    return AutoAlignReport(
        result=res,
        control_points=cps,
        method="via_constellation_ransac",
        mirror_back=mirror_back,
        raw_matches=len(cand_b),
        inlier_count=len(matched_pairs),
    )

