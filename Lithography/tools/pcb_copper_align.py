#!/usr/bin/env python3
"""
TwinImage Align — two-image registration, auto-alignment, and blending tool.

Dependencies:
    python -m pip install opencv-python pillow numpy

Run GUI:
    python align.py [reference_image moving_image]

Run headless auto-align:
    python align.py reference.png moving.png --auto -o aligned_blend.png

Workflow:
  1. Load reference (fixed) and moving (top) images (alpha channels preserved).
  2. Click "Auto Align" for automatic multi-scale + non-rigid (TPS) registration,
     OR place/drag control-point pairs directly on the zoomable/pannable panes
     (with optional sub-pixel Auto-Snap or side-by-side Zoom Loupe), then click
     "Align Images" or "Auto-Refine".
  3. Inspect using Blend, Difference, Checkerboard, Split Wipe, or Spacebar Flicker,
     pan/zoom anywhere at full detail, and export full-resolution PNG/TIFF/JPEG.
"""

import argparse
from dataclasses import dataclass
from pathlib import Path
import threading

import cv2
import numpy as np
from PIL import Image


APP_TITLE = "TwinImage Align — Registration & Blend"
SUPPORTED_EXTS = (".png", ".jpg", ".jpeg", ".tif", ".tiff", ".bmp")
MODELS = ("TPS (Non-rigid)", "Projective", "Affine", "Similarity")
VIEW_MODES = ("Blend", "Difference", "Checkerboard", "Split Wipe")


# ---------------------------------------------------------------------------
# Image I/O & Warping Helpers
# ---------------------------------------------------------------------------

def read_image(path):
    """Read image supporting non-ASCII paths and preserving alpha as (bgr, alpha)."""
    data = np.fromfile(str(path), dtype=np.uint8)
    image = cv2.imdecode(data, cv2.IMREAD_UNCHANGED)
    if image is None:
        raise ValueError(f"Could not read image:\n{path}")
    if image.dtype == np.uint16:
        image = (image >> 8).astype(np.uint8)
    elif image.dtype != np.uint8:
        image = np.clip(image, 0, 255).astype(np.uint8)

    if image.ndim == 2:
        bgr = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
        alpha = np.full(image.shape, 255, dtype=np.uint8)
    elif image.shape[2] == 4:
        bgr = image[:, :, :3].copy()
        alpha = image[:, :, 3].copy()
    elif image.shape[2] == 3:
        bgr = image.copy()
        alpha = np.full(image.shape[:2], 255, dtype=np.uint8)
    else:
        bgr = image[:, :, :3].copy()
        alpha = np.full(image.shape[:2], 255, dtype=np.uint8)
    return bgr, alpha


def cv_to_pil(image):
    if image.ndim == 2:
        return Image.fromarray(image)
    if image.shape[2] == 4:
        return Image.fromarray(cv2.cvtColor(image, cv2.COLOR_BGRA2RGBA))
    return Image.fromarray(cv2.cvtColor(image, cv2.COLOR_BGR2RGB))


def crop_patch(image, x0, y0, n, fill=40):
    """n x n crop with top-left (x0, y0); out-of-image area is dark gray."""
    h, w = image.shape[:2]
    out = np.full((n, n, 3), fill, np.uint8)
    sx0, sy0 = max(0, x0), max(0, y0)
    sx1, sy1 = min(w, x0 + n), min(h, y0 + n)
    if sx1 > sx0 and sy1 > sy0:
        src = image[sy0:sy1, sx0:sx1, :3] if image.ndim == 3 else image[sy0:sy1, sx0:sx1, None]
        out[sy0 - y0:sy1 - y0, sx0 - x0:sx1 - x0] = src
    return out


# ---------------------------------------------------------------------------
# Registration Models (Similarity / Affine / Projective / TPS)
# ---------------------------------------------------------------------------

@dataclass
class TPSModel:
    W: np.ndarray        # (N, 2)
    A: np.ndarray        # (3, 2)
    ctrl_p: np.ndarray   # (N, 2) normalized dst control coords
    mean: np.ndarray     # (2,)
    scale: float
    reg: float


@dataclass
class TransformResult:
    model: str
    matrix: np.ndarray | None
    tps_bwd: TPSModel | None   # maps dst (ref) -> src (mov) for cv2.remap
    inliers: np.ndarray        # bool (N,)
    errors: np.ndarray         # float (N,) residual in ref pixels

    @property
    def inlier_count(self):
        return int(self.inliers.sum())

    @property
    def median_error(self):
        vals = self.errors[self.inliers] if self.inliers.any() else self.errors
        return float(np.median(vals)) if len(vals) else 0.0

    @property
    def max_error(self):
        vals = self.errors[self.inliers] if self.inliers.any() else self.errors
        return float(np.max(vals)) if len(vals) else 0.0


def fit_tps(in_pts, out_vals, reg=0.003):
    """Fit regularized Thin-Plate Spline mapping in_pts -> out_vals."""
    n = len(in_pts)
    pts = np.asarray(in_pts, dtype=np.float64)
    vals = np.asarray(out_vals, dtype=np.float64)
    mean = pts.mean(axis=0)
    scale = max(float(pts.std()), 1.0)
    p = (pts - mean) / scale

    diff = p[:, None, :] - p[None, :, :]
    r2 = np.sum(diff ** 2, axis=2)
    K = np.where(r2 > 1e-12, r2 * np.log(np.maximum(r2, 1e-12)), 0.0)
    K += np.eye(n, dtype=np.float64) * reg

    P = np.hstack([np.ones((n, 1), dtype=np.float64), p])
    L = np.zeros((n + 3, n + 3), dtype=np.float64)
    L[:n, :n] = K
    L[:n, n:] = P
    L[n:, :n] = P.T

    Y = np.vstack([vals, np.zeros((3, 2), dtype=np.float64)])
    try:
        sol = np.linalg.solve(L, Y)
    except np.linalg.LinAlgError:
        sol, _, _, _ = np.linalg.lstsq(L, Y, rcond=None)
    return TPSModel(W=sol[:n], A=sol[n:], ctrl_p=p, mean=mean, scale=scale, reg=reg)


def eval_tps_points(tps: TPSModel, query_pts):
    """Evaluate a fitted TPS model at arbitrary query points (M, 2)."""
    q = (np.asarray(query_pts, dtype=np.float64) - tps.mean) / tps.scale
    out = np.empty((len(q), 2), dtype=np.float64)
    for i in range(0, len(q), 4096):
        qc = q[i:i + 4096]
        diff = qc[:, None, :] - tps.ctrl_p[None, :, :]
        r2 = np.sum(diff ** 2, axis=2)
        U = np.where(r2 > 1e-12, r2 * np.log(np.maximum(r2, 1e-12)), 0.0)
        P = np.hstack([np.ones((len(qc), 1), dtype=np.float64), qc])
        out[i:i + 4096] = U @ tps.W + P @ tps.A
    return out


def eval_tps_remap(tps: TPSModel, out_w, out_h, step=16):
    """Evaluate TPS onto exact pixel-center (map_x, map_y) for cv2.remap."""
    gx = np.arange(0, out_w + step, step, dtype=np.float64)
    gy = np.arange(0, out_h + step, step, dtype=np.float64)
    X, Y = np.meshgrid(gx, gy)
    vals = eval_tps_points(tps, np.stack([X.ravel(), Y.ravel()], axis=1))
    mx_g = vals[:, 0].reshape(len(gy), len(gx))
    my_g = vals[:, 1].reshape(len(gy), len(gx))

    # Exact bilinear upsampling anchored at pixel centers (zero half-pixel drift).
    px = np.arange(out_w, dtype=np.float32) / step
    py = np.arange(out_h, dtype=np.float32) / step
    ix = np.floor(px).astype(np.int32)
    iy = np.floor(py).astype(np.int32)
    fx = (px - ix)[None, :]
    fy = (py - iy)[:, None]
    w00 = (1.0 - fy) * (1.0 - fx)
    w01 = (1.0 - fy) * fx
    w10 = fy * (1.0 - fx)
    w11 = fy * fx
    mx = (w00 * mx_g[iy[:, None], ix[None, :]] +
          w01 * mx_g[iy[:, None], ix[None, :] + 1] +
          w10 * mx_g[iy[:, None] + 1, ix[None, :]] +
          w11 * mx_g[iy[:, None] + 1, ix[None, :] + 1]).astype(np.float32)
    my = (w00 * my_g[iy[:, None], ix[None, :]] +
          w01 * my_g[iy[:, None], ix[None, :] + 1] +
          w10 * my_g[iy[:, None] + 1, ix[None, :]] +
          w11 * my_g[iy[:, None] + 1, ix[None, :] + 1]).astype(np.float32)
    return mx, my


def _fit_similarity_ls(src, dst):
    """Exact least-squares 2D similarity (tx, ty, s*cos, s*sin) on all points."""
    n = len(src)
    A = np.zeros((2 * n, 4), dtype=np.float64)
    b = np.zeros(2 * n, dtype=np.float64)
    A[0::2, 0] = src[:, 0]
    A[0::2, 1] = -src[:, 1]
    A[0::2, 2] = 1.0
    A[1::2, 0] = src[:, 1]
    A[1::2, 1] = src[:, 0]
    A[1::2, 3] = 1.0
    b[0::2] = dst[:, 0]
    b[1::2] = dst[:, 1]
    c, _, _, _ = np.linalg.lstsq(A, b, rcond=None)
    return np.array([[c[0], -c[1], c[2]], [c[1], c[0], c[3]]], dtype=np.float64)


def _fit_affine_ls(src, dst):
    """Exact least-squares 2D affine on all points."""
    n = len(src)
    X = np.hstack([src.astype(np.float64), np.ones((n, 1), dtype=np.float64)])
    coeffs, _, _, _ = np.linalg.lstsq(X, dst.astype(np.float64), rcond=None)
    return coeffs.T


def _project_points(pts, matrix):
    pts64 = pts.reshape(-1, 1, 2).astype(np.float64)
    if matrix.shape == (2, 3):
        return cv2.transform(pts64, matrix).reshape(-1, 2)
    return cv2.perspectiveTransform(pts64, matrix).reshape(-1, 2)


def fit_transform(pairs, model, use_ransac=False, ransac_thresh=5.0, tps_reg=0.003):
    """Estimate geometric transform from [(ref_xy, mov_xy), ...] pairs."""
    n = len(pairs)
    minimum = 4 if model in ("Projective", "TPS (Non-rigid)") else (3 if model == "Affine" else 2)
    if n < minimum:
        raise ValueError(f"{model} alignment requires at least {minimum} control point pairs.")

    dst = np.float64([p[0] for p in pairs])   # reference (fixed)
    src = np.float64([p[1] for p in pairs])   # moving

    if model == "TPS (Non-rigid)":
        # Optional spatial outlier filtering if requested & enough points exist
        inliers = np.ones(n, dtype=bool)
        if use_ransac and n >= 8:
            # Check coarse consistency with local median displacement after homography
            H, inl = cv2.findHomography(
                src.astype(np.float32), dst.astype(np.float32),
                cv2.USAC_MAGSAC if hasattr(cv2, "USAC_MAGSAC") else cv2.RANSAC,
                max(ransac_thresh * 4.0, 25.0)
            )
            if H is not None and inl is not None and int(inl.sum()) >= 4:
                # Keep points consistent with local TPS residuals via LOO-like relaxed pass
                tps_fwd_all = fit_tps(src, dst, reg=max(tps_reg, 0.02))
                pred_all = eval_tps_points(tps_fwd_all, src)
                res_all = np.linalg.norm(pred_all - dst, axis=1)
                med = max(float(np.median(res_all)), 2.0)
                inliers = res_all <= max(ransac_thresh * 2.0, med * 4.0)
                if int(inliers.sum()) < 4:
                    inliers[:] = True

        tps_bwd = fit_tps(dst[inliers], src[inliers], reg=tps_reg)
        tps_fwd = fit_tps(src[inliers], dst[inliers], reg=tps_reg)
        errors = np.linalg.norm(eval_tps_points(tps_fwd, src) - dst, axis=1)
        return TransformResult(model=model, matrix=None, tps_bwd=tps_bwd,
                               inliers=inliers, errors=errors)

    robust_method = cv2.USAC_MAGSAC if hasattr(cv2, "USAC_MAGSAC") else cv2.RANSAC
    if model == "Projective":
        if use_ransac and n > 4:
            matrix, inl = cv2.findHomography(
                src.astype(np.float32), dst.astype(np.float32),
                robust_method, float(ransac_thresh)
            )
            if matrix is None:
                raise ValueError("Could not estimate a projective transform.")
            inliers = inl.ravel().astype(bool) if inl is not None else np.ones(n, bool)
            if int(inliers.sum()) >= 4:
                m_refit, _ = cv2.findHomography(
                    src[inliers].astype(np.float32), dst[inliers].astype(np.float32), 0
                )
                if m_refit is not None:
                    matrix = m_refit
        else:
            matrix, _ = cv2.findHomography(
                src.astype(np.float32), dst.astype(np.float32), 0
            )
            if matrix is None:
                raise ValueError("Could not estimate a projective transform.")
            inliers = np.ones(n, dtype=bool)
    elif model == "Affine":
        if use_ransac and n > 3:
            matrix, inl = cv2.estimateAffine2D(
                src.astype(np.float32), dst.astype(np.float32),
                method=cv2.RANSAC, ransacReprojThreshold=float(ransac_thresh),
                maxIters=5000, confidence=0.995, refineIters=20
            )
            if matrix is None:
                raise ValueError("Could not estimate an affine transform.")
            inliers = inl.ravel().astype(bool) if inl is not None else np.ones(n, bool)
            if int(inliers.sum()) >= 3:
                matrix = _fit_affine_ls(src[inliers], dst[inliers])
        else:
            matrix = _fit_affine_ls(src, dst)
            inliers = np.ones(n, dtype=bool)
    else:  # Similarity
        if use_ransac and n > 2:
            matrix, inl = cv2.estimateAffinePartial2D(
                src.astype(np.float32), dst.astype(np.float32),
                method=cv2.RANSAC, ransacReprojThreshold=float(ransac_thresh),
                maxIters=5000, confidence=0.995, refineIters=20
            )
            if matrix is None:
                raise ValueError("Could not estimate a similarity transform.")
            inliers = inl.ravel().astype(bool) if inl is not None else np.ones(n, bool)
            if int(inliers.sum()) >= 2:
                matrix = _fit_similarity_ls(src[inliers], dst[inliers])
        else:
            matrix = _fit_similarity_ls(src, dst)
            inliers = np.ones(n, dtype=bool)

    errors = np.linalg.norm(_project_points(src, matrix) - dst, axis=1)
    return TransformResult(model=model, matrix=matrix, tps_bwd=None,
                           inliers=inliers, errors=errors)


def warp_moving_layer(mov_bgr, mov_alpha, transform: TransformResult, out_shape):
    """Warp (bgr, alpha) cleanly using premultiplied alpha to avoid dark edge fringes."""
    h, w = out_shape[:2]
    alpha_f = mov_alpha.astype(np.float32) / 255.0
    premul = np.dstack([mov_bgr.astype(np.float32) * alpha_f[:, :, None], alpha_f])

    if transform.tps_bwd is not None:
        mx, my = eval_tps_remap(transform.tps_bwd, w, h, step=16)
        warped = cv2.remap(
            premul, mx, my, interpolation=cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_CONSTANT, borderValue=(0.0, 0.0, 0.0, 0.0)
        )
    elif transform.matrix.shape == (2, 3):
        warped = cv2.warpAffine(
            premul, transform.matrix, (w, h), flags=cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_CONSTANT, borderValue=(0.0, 0.0, 0.0, 0.0)
        )
    else:
        warped = cv2.warpPerspective(
            premul, transform.matrix, (w, h), flags=cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_CONSTANT, borderValue=(0.0, 0.0, 0.0, 0.0)
        )

    w_alpha = np.clip(warped[:, :, 3], 0.0, 1.0)
    w_bgr = np.zeros((h, w, 3), dtype=np.float32)
    valid = w_alpha > 1e-4
    w_bgr[valid] = warped[:, :, :3][valid] / w_alpha[valid, None]
    return np.clip(w_bgr, 0, 255).astype(np.uint8), w_alpha


def render_composite(ref_bgr, warped_bgr, warped_alpha, opacity,
                     mode="Blend", split_frac=0.5):
    """Composite reference and warped moving image according to inspection mode."""
    h, w = ref_bgr.shape[:2]
    if mode == "Difference":
        diff = np.abs(ref_bgr.astype(np.float32) - warped_bgr.astype(np.float32))
        diff = np.clip(diff * 2.5, 0, 255)
        out = ref_bgr.astype(np.float32).copy()
        a = warped_alpha[:, :, None]
        out = out * (1.0 - a) + diff * a
        return np.clip(out, 0, 255).astype(np.uint8)

    if mode == "Checkerboard":
        tile = 64
        yy = (np.arange(h) // tile)[:, None]
        xx = (np.arange(w) // tile)[None, :]
        chk = ((yy + xx) % 2 == 1).astype(np.float32) * warped_alpha
        eff = chk[:, :, None]
        out = ref_bgr.astype(np.float32) * (1.0 - eff) + warped_bgr.astype(np.float32) * eff
        return np.clip(out, 0, 255).astype(np.uint8)

    if mode == "Split Wipe":
        sx = int(np.clip(split_frac, 0.0, 1.0) * w)
        out = ref_bgr.copy()
        if sx < w:
            a = warped_alpha[:, sx:, None]
            out[:, sx:] = np.clip(
                ref_bgr[:, sx:].astype(np.float32) * (1.0 - a) +
                warped_bgr[:, sx:].astype(np.float32) * a,
                0, 255
            ).astype(np.uint8)
        return out

    # Default: Blend
    eff = (float(opacity) * warped_alpha)[:, :, None]
    out = ref_bgr.astype(np.float32) * (1.0 - eff) + warped_bgr.astype(np.float32) * eff
    return np.clip(out, 0, 255).astype(np.uint8)


# ---------------------------------------------------------------------------
# Automatic Multi-Scale + Guided Local Matching
# ---------------------------------------------------------------------------

def _mutual_sift_matches(des_q, des_t, ratio=0.80):
    """Bidirectional (cross-checked) Lowe ratio SIFT matching."""
    if des_q is None or des_t is None or len(des_q) < 2 or len(des_t) < 2:
        return []
    bf = cv2.BFMatcher(cv2.NORM_L2)
    m_qt = bf.knnMatch(des_q, des_t, k=2)
    m_tq = bf.knnMatch(des_t, des_q, k=2)
    best_tq = {}
    for pair in m_tq:
        if len(pair) >= 2 and pair[0].distance < ratio * pair[1].distance:
            best_tq[pair[0].queryIdx] = pair[0].trainIdx
        elif len(pair) == 1:
            best_tq[pair[0].queryIdx] = pair[0].trainIdx
    good = []
    for pair in m_qt:
        if len(pair) < 2:
            continue
        m, n = pair
        if m.distance < ratio * n.distance and best_tq.get(m.trainIdx) == m.queryIdx:
            good.append((m.queryIdx, m.trainIdx, m.distance / (n.distance + 1e-6)))
    return good


def _tiled_sift(gray, mask, nx=5, ny=3, nfeatures_per_tile=1500):
    """Detect SIFT keypoints per spatial tile so textured regions don't starve sparse ones."""
    h, w = gray.shape
    sift = cv2.SIFT_create(nfeatures=nfeatures_per_tile)
    all_pts, all_des = [], []
    for iy in range(ny):
        for ix in range(nx):
            cx0, cx1 = ix * w // nx, (ix + 1) * w // nx
            cy0, cy1 = iy * h // ny, (iy + 1) * h // ny
            x0, x1 = max(0, cx0 - 40), min(w, cx1 + 40)
            y0, y1 = max(0, cy0 - 40), min(h, cy1 + 40)
            m = mask[y0:y1, x0:x1]
            if np.count_nonzero(m) < 400:
                continue
            kp, des = sift.detectAndCompute(gray[y0:y1, x0:x1], m)
            if des is not None and len(kp) > 0:
                pts = np.float32([(k.pt[0] + x0, k.pt[1] + y0) for k in kp])
                keep = (pts[:, 0] >= cx0) & (pts[:, 0] < cx1) & (pts[:, 1] >= cy0) & (pts[:, 1] < cy1)
                if keep.any():
                    all_pts.append(pts[keep])
                    all_des.append(des[keep])
    if not all_pts:
        return np.zeros((0, 2), dtype=np.float32), None
    return np.vstack(all_pts), np.vstack(all_des)


def _grad_magnitude(gray):
    blurred = cv2.GaussianBlur(gray.astype(np.float32), (5, 5), 1.4)
    return np.hypot(cv2.Sobel(blurred, cv2.CV_32F, 1, 0, ksize=3),
                    cv2.Sobel(blurred, cv2.CV_32F, 0, 1, ksize=3))


def _unique_peak_ncc(rg_e, wg_e, valid_mask, radius, hp=44, stride=95):
    """Find sub-pixel local shifts via gradient-magnitude NCC with uniqueness check."""
    h, w = rg_e.shape
    sr = int(min(36, max(12, radius)))
    cands = []
    for cy in range(hp + sr + 4, h - hp - sr - 4, stride):
        for cx in range(hp + sr + 4, w - hp - sr - 4, stride):
            if valid_mask[cy - hp:cy + hp, cx - hp:cx + hp].min() == 0:
                continue
            tmpl = wg_e[cy - hp:cy + hp, cx - hp:cx + hp]
            if tmpl.std() < 3.0:
                continue
            roi = rg_e[cy - hp - sr:cy + hp + sr, cx - hp - sr:cx + hp + sr]
            res = cv2.matchTemplate(roi, tmpl, cv2.TM_CCOEFF_NORMED)
            _, max_v, _, max_loc = cv2.minMaxLoc(res)
            if max_v < 0.38:
                continue
            # Suppress peak neighborhood to reject repetitive textures (rulers, foam)
            res2 = res.copy()
            px0, py0 = max(0, max_loc[0] - 8), max(0, max_loc[1] - 8)
            px1, py1 = min(res.shape[1], max_loc[0] + 9), min(res.shape[0], max_loc[1] + 9)
            res2[py0:py1, px0:px1] = -1.0
            _, sec_v, _, _ = cv2.minMaxLoc(res2)
            if max_v - sec_v < 0.06:
                continue
            mx0, my0 = max_loc
            dx_sub = dy_sub = 0.0
            if 0 < mx0 < res.shape[1] - 1:
                denom = 2.0 * (res[my0, mx0 - 1] - 2.0 * res[my0, mx0] + res[my0, mx0 + 1])
                if abs(denom) > 1e-6:
                    dx_sub = float(np.clip((res[my0, mx0 - 1] - res[my0, mx0 + 1]) / denom, -0.5, 0.5))
            if 0 < my0 < res.shape[0] - 1:
                denom = 2.0 * (res[my0 - 1, mx0] - 2.0 * res[my0, mx0] + res[my0 + 1, mx0])
                if abs(denom) > 1e-6:
                    dy_sub = float(np.clip((res[my0 - 1, mx0] - res[my0 + 1, mx0]) / denom, -0.5, 0.5))
            cands.append((float(cx), float(cy),
                          float(cx + (mx0 - sr) + dx_sub),
                          float(cy + (my0 - sr) + dy_sub),
                          float(1.0 - max_v)))
    return cands


def _valid_feature_mask(alpha, erode_px=11):
    m = (alpha > 128).astype(np.uint8) * 255
    # Only erode interior transparent boundaries; if fully opaque, keep border margin small.
    if np.all(m > 0):
        k = max(3, erode_px // 2)
        m[:k, :] = m[-k:, :] = m[:, :k] = m[:, -k:] = 0
        return m
    return cv2.erode(m, np.ones((erode_px, erode_px), np.uint8))


def auto_match_points(ref_bgr, ref_alpha, mov_bgr, mov_alpha,
                      seed_pairs=None, progress_cb=None):
    """Automatically find spatially-distributed sub-pixel control point pairs.

    If `seed_pairs` (>= 4 pairs) is provided, uses them for the initial warp;
    otherwise computes a multi-scale SIFT coarse homography first.
    Returns (pairs, transform_result) where pairs is [(ref_xy, mov_xy), ...].
    """
    def notify(msg):
        if progress_cb is not None:
            progress_cb(msg)

    ref_gray = cv2.cvtColor(ref_bgr, cv2.COLOR_BGR2GRAY)
    mov_gray = cv2.cvtColor(mov_bgr, cv2.COLOR_BGR2GRAY)
    ref_m = _valid_feature_mask(ref_alpha, 15)
    mov_m = _valid_feature_mask(mov_alpha, 15)
    clahe = cv2.createCLAHE(clipLimit=3.0, tileGridSize=(8, 8))
    h, w = ref_bgr.shape[:2]

    H_init = None
    tps_init = None

    if seed_pairs and len(seed_pairs) >= 4:
        notify("Seeding from existing control points…")
        seed_res = fit_transform(
            seed_pairs,
            "TPS (Non-rigid)" if len(seed_pairs) >= 8 else "Projective",
            use_ransac=(len(seed_pairs) >= 6),
            tps_reg=0.02,
        )
        if seed_res.tps_bwd is not None:
            tps_init = seed_res.tps_bwd
        else:
            H_init = seed_res.matrix
    else:
        notify("Stage 1/3: Multi-scale feature matching…")
        sift_coarse = cv2.SIFT_create(nfeatures=6000)
        scales = [0.25, 0.35, 0.5] if max(h, w) > 1400 else [0.5, 1.0]
        all_pts = []
        for sc in scales:
            if sc != 1.0:
                rg = clahe.apply(cv2.resize(ref_gray, None, fx=sc, fy=sc, interpolation=cv2.INTER_AREA))
                mg = clahe.apply(cv2.resize(mov_gray, None, fx=sc, fy=sc, interpolation=cv2.INTER_AREA))
                rm = cv2.resize(ref_m, (rg.shape[1], rg.shape[0]), interpolation=cv2.INTER_NEAREST)
                mm = cv2.resize(mov_m, (mg.shape[1], mg.shape[0]), interpolation=cv2.INTER_NEAREST)
            else:
                rg, mg = clahe.apply(ref_gray), clahe.apply(mov_gray)
                rm, mm = ref_m, mov_m
            kp1, des1 = sift_coarse.detectAndCompute(rg, rm)
            kp2, des2 = sift_coarse.detectAndCompute(mg, mm)
            for qi, ti, r in _mutual_sift_matches(des2, des1, ratio=0.82):
                sx, sy = kp2[qi].pt
                dx, dy = kp1[ti].pt
                all_pts.append((sx / sc, sy / sc, dx / sc, dy / sc, r))

        if len(all_pts) < 6 and 1.0 not in scales:
            kp1, des1 = sift_coarse.detectAndCompute(clahe.apply(ref_gray), ref_m)
            kp2, des2 = sift_coarse.detectAndCompute(clahe.apply(mov_gray), mov_m)
            for qi, ti, r in _mutual_sift_matches(des2, des1, ratio=0.82):
                sx, sy = kp2[qi].pt
                dx, dy = kp1[ti].pt
                all_pts.append((sx, sy, dx, dy, r))

        bins = {}
        bin_sz = max(40, min(90, max(h, w) // 35))
        for sx, sy, dx, dy, r in sorted(all_pts, key=lambda t: t[4]):
            key = (int(dx // bin_sz), int(dy // bin_sz))
            if len(bins.setdefault(key, [])) < 3:
                bins[key].append((sx, sy, dx, dy))
        pts = [p for lst in bins.values() for p in lst]
        if len(pts) < 4:
            raise ValueError(
                "Auto-align could not find enough coarse feature matches. "
                "Place 4 rough corner points manually and click 'Auto-Refine Points'."
            )
        src_c = np.float32([(p[0], p[1]) for p in pts])
        dst_c = np.float32([(p[2], p[3]) for p in pts])
        robust = cv2.USAC_MAGSAC if hasattr(cv2, "USAC_MAGSAC") else cv2.RANSAC
        H_init, inl = cv2.findHomography(src_c, dst_c, robust, 30.0)
        if H_init is None or (inl is not None and int(inl.sum()) < 4):
            raise ValueError(
                "Auto-align could not establish a consistent coarse transform. "
                "Place 4 rough points manually and click 'Auto-Refine Points'."
            )

    # Initial warp of moving layer into reference coordinates
    init_res = TransformResult(
        model="TPS (Non-rigid)" if tps_init is not None else "Projective",
        matrix=H_init, tps_bwd=tps_init,
        inliers=np.ones(0, bool), errors=np.zeros(0)
    )
    w_bgr, w_alpha_f = warp_moving_layer(mov_bgr, mov_alpha, init_res, (h, w))

    notify("Stage 2/3: Tiled local feature & correlation matching…")
    rg_full = clahe.apply(ref_gray)
    nx, ny = (5, 3) if w >= h else (3, 5)
    pts_r, des_r = _tiled_sift(rg_full, ref_m, nx=nx, ny=ny, nfeatures_per_tile=1500)
    rg_e = _grad_magnitude(ref_gray)

    cur_tps = tps_init
    H_inv = np.linalg.inv(H_init) if H_init is not None else None
    final_pairs = []
    bin_step = max(48, min(90, max(h, w) // 34))
    nbr_rad2 = float(max(120, max(h, w) // 12)) ** 2

    passes = [(130.0, 0.04), (45.0, 0.008), (20.0, 0.003)]
    for it, (radius, reg) in enumerate(passes):
        notify(f"Stage 3/3: Local non-rigid refinement (pass {it + 1}/{len(passes)})…")
        wg = clahe.apply(cv2.cvtColor(w_bgr, cv2.COLOR_BGR2GRAY))
        erode_sz = 13 if it == 0 else 7
        wm = _valid_feature_mask(((w_alpha_f > 0.78) & (ref_alpha > 128)).astype(np.uint8) * 255, erode_sz)
        pts_w, des_w = _tiled_sift(wg, wm, nx=nx, ny=ny, nfeatures_per_tile=1500)
        cands = []
        for qi, ti, r in _mutual_sift_matches(des_w, des_r, ratio=0.80):
            pw = pts_w[qi]
            pr = pts_r[ti]
            if np.linalg.norm(pr - pw) < radius:
                cands.append((float(pw[0]), float(pw[1]), float(pr[0]), float(pr[1]), float(r)))

        if it >= 1:
            wg_e = _grad_magnitude(cv2.cvtColor(w_bgr, cv2.COLOR_BGR2GRAY))
            cands.extend(_unique_peak_ncc(rg_e, wg_e, wm, radius, hp=44, stride=95))

        if len(cands) < 6:
            break

        arr = np.asarray(cands, dtype=np.float64)
        pw_xy, pr_xy = arr[:, :2], arr[:, 2:4]
        disp = pr_xy - pw_xy
        keep = np.zeros(len(arr), dtype=bool)
        tol = max(6.0, radius * 0.25)
        for i in range(len(arr)):
            d2 = np.sum((pr_xy - pr_xy[i]) ** 2, axis=1)
            nbrs = d2 < nbr_rad2
            if int(nbrs.sum()) >= 3:
                med = np.median(disp[nbrs], axis=0)
                if np.linalg.norm(disp[i] - med) < tol:
                    keep[i] = True

        gbins = {}
        for idx in np.argsort(arr[:, 4]):
            if not keep[idx]:
                continue
            wx, wy, rx, ry, _ = arr[idx]
            key = (int(rx // bin_step), int(ry // bin_step))
            if len(gbins.setdefault(key, [])) < 2:
                gbins[key].append((wx, wy, rx, ry))
        sel = [p for lst in gbins.values() for p in lst]
        if len(sel) < 6:
            break

        sel_w = np.float64([(p[0], p[1]) for p in sel])
        sel_r = np.float64([(p[2], p[3]) for p in sel])
        if cur_tps is None:
            src_mov = cv2.perspectiveTransform(sel_w.reshape(-1, 1, 2), H_inv).reshape(-1, 2)
        else:
            src_mov = eval_tps_points(cur_tps, sel_w)

        final_pairs = [((float(rx), float(ry)), (float(sx), float(sy)))
                       for (rx, ry), (sx, sy) in zip(sel_r, src_mov)]
        cur_tps = fit_tps(sel_r, src_mov, reg=reg)

        if it < len(passes) - 1:
            step_res = TransformResult("TPS (Non-rigid)", None, cur_tps,
                                       np.ones(len(final_pairs), bool), np.zeros(len(final_pairs)))
            w_bgr, w_alpha_f = warp_moving_layer(mov_bgr, mov_alpha, step_res, (h, w))

    if len(final_pairs) < 4:
        if seed_pairs and len(seed_pairs) >= 4:
            final_pairs = list(seed_pairs)
        else:
            # Fall back to the coarse homography inliers
            inl_mask = inl.ravel().astype(bool)
            final_pairs = [((float(dx), float(dy)), (float(sx), float(sy)))
                           for (sx, sy), (dx, dy), ok in zip(src_c, dst_c, inl_mask) if ok]

    result = fit_transform(final_pairs, "TPS (Non-rigid)" if len(final_pairs) >= 6 else "Projective",
                           use_ransac=False, tps_reg=0.003)
    return final_pairs, result


def snap_point_local(ref_bgr, mov_bgr, ref_xy, mov_xy, search_px=28, patch_half=36):
    """Refine mov_xy locally around the user click by matching gradient magnitude to ref_xy."""
    rx, ry = int(round(ref_xy[0])), int(round(ref_xy[1]))
    mx, my = int(round(mov_xy[0])), int(round(mov_xy[1]))
    rh, rw = ref_bgr.shape[:2]
    mh, mw = mov_bgr.shape[:2]
    ph = min(patch_half, rx, ry, rw - 1 - rx, rh - 1 - ry)
    if ph < 12:
        return mov_xy

    x0 = max(0, mx - ph - search_px)
    x1 = min(mw, mx + ph + search_px)
    y0 = max(0, my - ph - search_px)
    y1 = min(mh, my + ph + search_px)
    if x1 - x0 < 2 * ph + 2 or y1 - y0 < 2 * ph + 2:
        return mov_xy

    rg = _grad_magnitude(cv2.cvtColor(ref_bgr[ry - ph:ry + ph, rx - ph:rx + ph], cv2.COLOR_BGR2GRAY))
    mg = _grad_magnitude(cv2.cvtColor(mov_bgr[y0:y1, x0:x1], cv2.COLOR_BGR2GRAY))
    if rg.std() < 2.0 or mg.std() < 2.0:
        return mov_xy

    res = cv2.matchTemplate(mg, rg, cv2.TM_CCOEFF_NORMED)
    _, max_v, _, max_loc = cv2.minMaxLoc(res)
    if max_v < 0.28:
        return mov_xy
    px, py = max_loc
    dx_sub = dy_sub = 0.0
    if 0 < px < res.shape[1] - 1:
        d = 2.0 * (res[py, px - 1] - 2.0 * res[py, px] + res[py, px + 1])
        if abs(d) > 1e-6:
            dx_sub = float(np.clip((res[py, px - 1] - res[py, px + 1]) / d, -0.5, 0.5))
    if 0 < py < res.shape[0] - 1:
        d = 2.0 * (res[py - 1, px] - 2.0 * res[py, px] + res[py + 1, px])
        if abs(d) > 1e-6:
            dy_sub = float(np.clip((res[py - 1, px] - res[py + 1, px]) / d, -0.5, 0.5))
    return (float(x0 + ph + px + dx_sub), float(y0 + ph + py + dy_sub))


# ---------------------------------------------------------------------------
# Tkinter GUI (imported lazily so headless CLI works without tkinter)
# ---------------------------------------------------------------------------

def _launch_gui(initial_ref=None, initial_mov=None):
    import tkinter as tk
    from tkinter import ttk, filedialog, messagebox
    from PIL import ImageTk

    class ZoomRefineDialog(tk.Toplevel):
        """Modal NxN loupe for sub-pixel control-point placement."""

        TARGET_PX = 480
        N_MIN, N_MAX = 16, 256
        GRID_MIN_ZOOM = 8.0
        BG = "#20242b"

        def __init__(self, master, image, cx, cy, n=48, title="Fine-tune point",
                     compare=None, compare_title="Reference"):
            super().__init__(master)
            self.title(title)
            self.configure(background=self.BG)
            self.transient(master)
            self.resizable(False, False)

            self.image = image
            self.compare = compare
            self.n = self._clean_n(n)
            self.cx, self.cy = self._clamp(cx, cy)
            self.result = None
            self.show_grid = True
            self.x0 = self.y0 = self.rx0 = self.ry0 = 0
            self._reset_origin()

            body = ttk.Frame(self, padding=8)
            body.pack()
            col = 0
            self.ref_canvas = None
            if compare is not None:
                ttk.Label(body, text=compare_title,
                          style="PaneTitle.TLabel").grid(row=0, column=0, sticky="w")
                self.ref_canvas = self._make_canvas(body)
                self.ref_canvas.grid(row=1, column=0, padx=(0, 8))
                col = 1
            ttk.Label(body, text=title,
                      style="PaneTitle.TLabel").grid(row=0, column=col, sticky="w")
            self.canvas = self._make_canvas(body)
            self.canvas.grid(row=1, column=col)
            span = col + 1

            self.readout = tk.StringVar()
            ttk.Label(body, textvariable=self.readout,
                      font=("Consolas", 10)).grid(row=2, column=0, columnspan=span,
                                                  sticky="w", pady=(8, 0))
            ttk.Label(
                body,
                text="Click/drag: place  ·  Enter or double-click: accept  ·  Esc: cancel  ·  "
                     "Wheel: zoom  ·  Arrows: nudge 1 px (Shift: 0.1 px)  ·  G: grid",
                foreground="#aeb8c5"
            ).grid(row=3, column=0, columnspan=span, sticky="w", pady=(2, 0))
            buttons = ttk.Frame(body)
            buttons.grid(row=4, column=0, columnspan=span, sticky="e", pady=(8, 0))
            ttk.Button(buttons, text="Cancel  (Esc)",
                       command=self._cancel).pack(side="right", padx=(6, 0))
            ttk.Button(buttons, text="Place  (Enter)",
                       command=self._commit).pack(side="right")

            self.canvas.bind("<Button-1>", self._on_press)
            self.canvas.bind("<B1-Motion>", self._on_drag)
            self.canvas.bind("<Double-Button-1>", self._on_double)
            for seq in ("<Return>", "<KP_Enter>"):
                self.bind(seq, lambda _e: self._commit())
            self.bind("<Escape>", lambda _e: self._cancel())
            for key, dx, dy in (("Left", -1, 0), ("Right", 1, 0),
                                ("Up", 0, -1), ("Down", 0, 1)):
                self.bind(f"<{key}>", lambda _e, a=dx, b=dy: self._nudge(a, b))
                self.bind(f"<Shift-{key}>",
                          lambda _e, a=dx, b=dy: self._nudge(a * 0.1, b * 0.1))
            for seq in ("<g>", "<G>"):
                self.bind(seq, lambda _e: self._toggle_grid())
            self.bind("<MouseWheel>", self._on_wheel)
            self.bind("<Button-4>", lambda _e: self._zoom(1 / 1.25))
            self.bind("<Button-5>", lambda _e: self._zoom(1.25))
            self.protocol("WM_DELETE_WINDOW", self._cancel)

            self._render()
            self.update_idletasks()
            px = master.winfo_rootx() + (master.winfo_width() - self.winfo_width()) // 2
            py = master.winfo_rooty() + (master.winfo_height() - self.winfo_height()) // 2
            self.geometry(f"+{max(0, px)}+{max(0, py)}")
            self.wait_visibility()
            self.grab_set()
            self.focus_force()

        def _make_canvas(self, parent):
            return tk.Canvas(parent, width=self.TARGET_PX, height=self.TARGET_PX,
                             background="#111318", highlightthickness=1,
                             highlightbackground="#454b55", cursor="crosshair")

        def _clean_n(self, n):
            n = int(round(float(n) / 2)) * 2
            return max(self.N_MIN, min(self.N_MAX, n))

        def _clamp(self, x, y):
            h, w = self.image.shape[:2]
            return (min(max(float(x), 0.0), w - 1e-3),
                    min(max(float(y), 0.0), h - 1e-3))

        def _reset_origin(self):
            half = self.n // 2
            self.x0 = int(round(self.cx)) - half
            self.y0 = int(round(self.cy)) - half
            if self.compare is not None:
                _, rx, ry = self.compare
                self.rx0 = int(round(rx)) - half
                self.ry0 = int(round(ry)) - half

        def _canvas_to_image(self, u, v):
            s = self.n / self.TARGET_PX
            return self.x0 + u * s, self.y0 + v * s

        def _render_canvas(self, canvas, image, x0, y0, marker, color):
            n, size = self.n, self.TARGET_PX
            patch = crop_patch(image, x0, y0, n)
            up = cv2.resize(patch, (size, size), interpolation=cv2.INTER_NEAREST)
            photo = ImageTk.PhotoImage(cv_to_pil(up))
            canvas.delete("all")
            canvas.create_image(0, 0, anchor="nw", image=photo)
            canvas._photo = photo
            z = size / n
            if self.show_grid and z >= self.GRID_MIN_ZOOM:
                for k in range(1, n):
                    p = k * z
                    canvas.create_line(p, 0, p, size, fill="#8892a0", dash=(1, 3))
                    canvas.create_line(0, p, size, p, fill="#8892a0", dash=(1, 3))
            mx, my = (marker[0] - x0) * z, (marker[1] - y0) * z
            gap = 7
            segments = [(0, my, mx - gap, my), (mx + gap, my, size, my),
                        (mx, 0, mx, my - gap), (mx, my + gap, mx, size)]
            for width, col in ((3, "#000000"), (1, color)):
                for seg in segments:
                    canvas.create_line(*seg, fill=col, width=width)

        def _render(self):
            self._render_canvas(self.canvas, self.image, self.x0, self.y0,
                                (self.cx, self.cy), "#ffd34e")
            if self.compare is not None:
                ref_img, rx, ry = self.compare
                self._render_canvas(self.ref_canvas, ref_img, self.rx0, self.ry0,
                                    (rx, ry), "#38d6a5")
            z = self.TARGET_PX / self.n
            self.readout.set(f"x = {self.cx:9.2f}   y = {self.cy:9.2f}   "
                             f"window = {self.n} px   zoom = {z:.1f}x")

        def _set_candidate(self, x, y):
            self.cx, self.cy = self._clamp(x, y)
            if not (self.x0 <= self.cx < self.x0 + self.n and
                    self.y0 <= self.cy < self.y0 + self.n):
                self._reset_origin()
            self._render()

        def _event_to_image(self, event):
            u = min(max(event.x, 0), self.TARGET_PX - 1)
            v = min(max(event.y, 0), self.TARGET_PX - 1)
            return self._canvas_to_image(u, v)

        def _on_press(self, event):
            self._set_candidate(*self._event_to_image(event))

        def _on_drag(self, event):
            self._set_candidate(*self._event_to_image(event))

        def _on_double(self, event):
            self._set_candidate(*self._event_to_image(event))
            self._commit()

        def _nudge(self, dx, dy):
            self._set_candidate(self.cx + dx, self.cy + dy)
            return "break"

        def _toggle_grid(self):
            self.show_grid = not self.show_grid
            self._render()

        def _on_wheel(self, event):
            self._zoom(1 / 1.25 if event.delta > 0 else 1.25)

        def _zoom(self, factor):
            new = self._clean_n(self.n * factor)
            if new == self.n:
                new = self._clean_n(self.n + (2 if factor > 1 else -2))
            if new != self.n:
                self.n = new
                self._reset_origin()
                self._render()

        def _commit(self):
            self.result = (self.cx, self.cy)
            self.destroy()

        def _cancel(self):
            self.result = None
            self.destroy()

    class ImagePane(ttk.Frame):
        """Zoomable, pannable image pane with direct point placement and marker dragging."""

        def __init__(self, master, label, on_click, on_drag_point=None,
                     on_edit_point=None, refiner=None):
            super().__init__(master)
            self.on_click = on_click
            self.on_drag_point = on_drag_point
            self.on_edit_point = on_edit_point
            self.refiner = refiner

            self.image = None
            self.tk_image = None
            self.zoom = 1.0
            self.pan_x = 0.0    # image-space center X when zoomed, else centered
            self.pan_y = 0.0
            self.view_scale = 1.0
            self.view_x0 = 0.0
            self.view_y0 = 0.0
            self.canvas_ox = 0
            self.canvas_oy = 0

            self.points = []
            self.pending = False
            self.selected_idx = None
            self.outliers = set()
            self._drag_pt_idx = None
            self._pan_anchor = None

            hdr = ttk.Frame(self)
            hdr.pack(fill="x", padx=5, pady=(4, 2))
            ttk.Label(hdr, text=label, style="PaneTitle.TLabel").pack(side="left")
            self.zoom_lbl = ttk.Label(hdr, text="Fit", foreground="#9aa6b5")
            self.zoom_lbl.pack(side="right", padx=(0, 6))
            ttk.Button(hdr, text="Fit", width=4, command=self.reset_view).pack(side="right")

            self.canvas = tk.Canvas(
                self, background="#171a20", highlightthickness=1,
                highlightbackground="#454b55", cursor="crosshair"
            )
            self.canvas.pack(fill="both", expand=True, padx=4, pady=4)
            self.canvas.bind("<Configure>", lambda _e: self.redraw())
            self.canvas.bind("<Button-1>", self._on_left_down)
            self.canvas.bind("<B1-Motion>", self._on_left_drag)
            self.canvas.bind("<ButtonRelease-1>", self._on_left_up)
            self.canvas.bind("<Double-Button-1>", self._on_double_left)
            self.canvas.bind("<Button-2>", self._pan_start)
            self.canvas.bind("<B2-Motion>", self._pan_move)
            self.canvas.bind("<Button-3>", self._pan_start)
            self.canvas.bind("<B3-Motion>", self._pan_move)
            self.canvas.bind("<Shift-Button-1>", self._pan_start)
            self.canvas.bind("<Shift-B1-Motion>", self._pan_move)
            self.canvas.bind("<MouseWheel>", self._on_wheel)
            self.canvas.bind("<Button-4>", lambda e: self._zoom_at(e.x, e.y, 1.25))
            self.canvas.bind("<Button-5>", lambda e: self._zoom_at(e.x, e.y, 1 / 1.25))

        def set_image(self, image):
            self.image = image
            self.reset_view()

        def set_points(self, points, pending=False, selected_idx=None, outliers=None):
            self.points = list(points)
            self.pending = pending
            self.selected_idx = selected_idx
            self.outliers = set(outliers or ())
            self.redraw()

        def reset_view(self):
            self.zoom = 1.0
            if self.image is not None:
                h, w = self.image.shape[:2]
                self.pan_x = w * 0.5
                self.pan_y = h * 0.5
            self.redraw()

        def center_on(self, ix, iy, min_zoom=4.0):
            if self.image is None:
                return
            self.pan_x = float(ix)
            self.pan_y = float(iy)
            if self.zoom < min_zoom:
                self.zoom = min_zoom
            self.redraw()

        def _fit_scale(self):
            if self.image is None:
                return 1.0
            h, w = self.image.shape[:2]
            cw = max(1, self.canvas.winfo_width() - 8)
            ch = max(1, self.canvas.winfo_height() - 8)
            return min(cw / w, ch / h)

        def _canvas_to_img(self, cx, cy):
            ix = self.view_x0 + (cx - self.canvas_ox) / self.view_scale
            iy = self.view_y0 + (cy - self.canvas_oy) / self.view_scale
            return ix, iy

        def _img_to_canvas(self, ix, iy):
            cx = self.canvas_ox + (ix - self.view_x0) * self.view_scale
            cy = self.canvas_oy + (iy - self.view_y0) * self.view_scale
            return cx, cy

        def _find_hit_point(self, cx, cy, max_dist=11.0):
            best_idx, best_d2 = None, max_dist * max_dist
            limit = len(self.points) - (1 if self.pending else 0)
            for i in range(limit):
                sx, sy = self._img_to_canvas(*self.points[i])
                d2 = (sx - cx) ** 2 + (sy - cy) ** 2
                if d2 <= best_d2:
                    best_d2 = d2
                    best_idx = i
            return best_idx

        def _on_wheel(self, event):
            self._zoom_at(event.x, event.y, 1.25 if event.delta > 0 else 1 / 1.25)

        def _zoom_at(self, cx, cy, factor):
            if self.image is None:
                return
            ix, iy = self._canvas_to_img(cx, cy)
            new_zoom = min(24.0, max(1.0, self.zoom * factor))
            if abs(new_zoom - self.zoom) < 1e-4:
                return
            fit = self._fit_scale()
            new_scale = fit * new_zoom
            cw = max(1, self.canvas.winfo_width())
            ch = max(1, self.canvas.winfo_height())
            # Keep (ix, iy) anchored under (cx, cy)
            new_x0 = ix - cx / new_scale
            new_y0 = iy - cy / new_scale
            self.pan_x = new_x0 + (cw * 0.5) / new_scale
            self.pan_y = new_y0 + (ch * 0.5) / new_scale
            self.zoom = new_zoom
            self.redraw()

        def _pan_start(self, event):
            self._pan_anchor = (event.x, event.y, self.pan_x, self.pan_y)

        def _pan_move(self, event):
            if self._pan_anchor is None or self.image is None:
                return
            ax, ay, px0, py0 = self._pan_anchor
            self.pan_x = px0 - (event.x - ax) / self.view_scale
            self.pan_y = py0 - (event.y - ay) / self.view_scale
            self.redraw()

        def _on_left_down(self, event):
            if self.image is None:
                return
            hit = self._find_hit_point(event.x, event.y)
            if hit is not None and self.on_drag_point is not None:
                self._drag_pt_idx = hit
                return
            ix, iy = self._canvas_to_img(event.x, event.y)
            h, w = self.image.shape[:2]
            if 0 <= ix < w and 0 <= iy < h:
                if self.refiner is not None:
                    refined = self.refiner(self.image, float(ix), float(iy))
                    if refined is None:
                        return
                    ix, iy = refined
                self.on_click(float(ix), float(iy))

        def _on_left_drag(self, event):
            if self._drag_pt_idx is None or self.image is None:
                return
            ix, iy = self._canvas_to_img(event.x, event.y)
            h, w = self.image.shape[:2]
            ix = min(max(ix, 0.0), w - 1e-3)
            iy = min(max(iy, 0.0), h - 1e-3)
            self.points[self._drag_pt_idx] = (ix, iy)
            self.redraw()

        def _on_left_up(self, event):
            if self._drag_pt_idx is not None:
                idx = self._drag_pt_idx
                self._drag_pt_idx = None
                if self.on_drag_point is not None:
                    self.on_drag_point(idx, *self.points[idx])

        def _on_double_left(self, event):
            if self.image is None or self.on_edit_point is None:
                return
            hit = self._find_hit_point(event.x, event.y)
            if hit is not None:
                self.on_edit_point(hit)

        def redraw(self):
            self.canvas.delete("all")
            cw = max(1, self.canvas.winfo_width())
            ch = max(1, self.canvas.winfo_height())
            if self.image is None:
                self.zoom_lbl.configure(text="Fit")
                self.canvas.create_text(
                    cw // 2, ch // 2, text="Load an image to begin",
                    fill="#aeb6c2", font=("Segoe UI", 12)
                )
                return

            h, w = self.image.shape[:2]
            fit = self._fit_scale()
            self.view_scale = fit * self.zoom
            self.zoom_lbl.configure(text="Fit" if self.zoom <= 1.01 else f"{self.zoom:.1f}x")

            if self.zoom <= 1.01:
                self.pan_x, self.pan_y = w * 0.5, h * 0.5

            # Clamp pan so image remains in view
            vis_w = cw / self.view_scale
            vis_h = ch / self.view_scale
            if vis_w >= w:
                self.pan_x = w * 0.5
            else:
                self.pan_x = min(max(self.pan_x, vis_w * 0.5), w - vis_w * 0.5)
            if vis_h >= h:
                self.pan_y = h * 0.5
            else:
                self.pan_y = min(max(self.pan_y, vis_h * 0.5), h - vis_h * 0.5)

            x0_f = self.pan_x - vis_w * 0.5
            y0_f = self.pan_y - vis_h * 0.5
            sx0 = max(0, int(np.floor(x0_f)))
            sy0 = max(0, int(np.floor(y0_f)))
            sx1 = min(w, int(np.ceil(x0_f + vis_w)))
            sy1 = min(h, int(np.ceil(y0_f + vis_h)))
            self.view_x0 = float(sx0)
            self.view_y0 = float(sy0)

            if sx1 > sx0 and sy1 > sy0:
                crop = self.image[sy0:sy1, sx0:sx1]
                dw = max(1, int(round((sx1 - sx0) * self.view_scale)))
                dh = max(1, int(round((sy1 - sy0) * self.view_scale)))
                interp = cv2.INTER_AREA if self.view_scale < 1.0 else (
                    cv2.INTER_NEAREST if self.view_scale >= 4.0 else cv2.INTER_LINEAR
                )
                resized = cv2.resize(crop, (dw, dh), interpolation=interp)
                self.tk_image = ImageTk.PhotoImage(cv_to_pil(resized))
                self.canvas_ox = int(round((sx0 - x0_f) * self.view_scale))
                self.canvas_oy = int(round((sy0 - y0_f) * self.view_scale))
                self.canvas.create_image(self.canvas_ox, self.canvas_oy, anchor="nw", image=self.tk_image)

            for i, (px, py) in enumerate(self.points):
                sx, sy = self._img_to_canvas(px, py)
                if sx < -20 or sx > cw + 20 or sy < -20 or sy > ch + 20:
                    continue
                if self.pending and i == len(self.points) - 1:
                    color = "#ffd34e"
                elif i == self.selected_idx:
                    color = "#ff9f1c"
                elif i in self.outliers:
                    color = "#ff4d6d"
                else:
                    color = "#38d6a5"
                r = 7 if i == self.selected_idx else 5
                self.canvas.create_oval(sx - r, sy - r, sx + r, sy + r, outline="#000000", width=3)
                self.canvas.create_oval(sx - r, sy - r, sx + r, sy + r, outline=color, width=2)
                self.canvas.create_text(sx + 9, sy - 9, text=str(i + 1),
                                        fill=color, anchor="sw", font=("Segoe UI", 9, "bold"))

    class TwinImageAlign(tk.Tk):
        def __init__(self, ref_path=None, mov_path=None):
            super().__init__()
            self.title(APP_TITLE)
            self.geometry("1520x940")
            self.minsize(1100, 700)
            self.configure(background="#20242b")

            self.ref_bgr = None
            self.ref_alpha = None
            self.mov_bgr = None
            self.mov_alpha = None
            self.reference_path = None
            self.moving_path = None
            self.last_dir = Path.cwd()

            self.pairs = []              # [(ref_xy, mov_xy), ...]
            self.pending_reference = None
            self.transform = None
            self.warped_bgr = None
            self.warped_alpha = None
            self.composite_cache = None
            self._busy = False
            self._flicker_ref = False

            self.opacity = tk.DoubleVar(value=0.5)
            self.split_pos = tk.DoubleVar(value=0.5)
            self.method = tk.StringVar(value="TPS (Non-rigid)")
            self.view_mode = tk.StringVar(value="Blend")
            self.use_ransac = tk.BooleanVar(value=False)
            self.auto_snap = tk.BooleanVar(value=True)
            self.loupe_on = tk.BooleanVar(value=False)
            self.refine_n = tk.IntVar(value=48)
            self.status = tk.StringVar(value="Load two images to begin.")

            self.preview_tk = None
            self.preview_zoom = 1.0
            self.preview_pan = None      # (cx, cy) in reference image coords
            self._prev_pan_anchor = None

            self._build_ui()

            if ref_path:
                self._load_ref_file(ref_path)
            if mov_path:
                self._load_mov_file(mov_path)

        def _build_ui(self):
            style = ttk.Style(self)
            try:
                style.theme_use("clam")
            except tk.TclError:
                pass
            style.configure("TFrame", background="#20242b")
            style.configure("TLabel", background="#20242b", foreground="#e8edf4")
            style.configure("PaneTitle.TLabel", font=("Segoe UI", 10, "bold"),
                            foreground="#e8edf4")
            style.configure("TButton", padding=(9, 5))
            style.configure("Accent.TButton", padding=(11, 5), background="#2b6cb0",
                            foreground="#ffffff")
            style.configure("TCheckbutton", background="#20242b", foreground="#e8edf4")
            style.configure("TLabelframe", background="#20242b", foreground="#e8edf4")
            style.configure("TLabelframe.Label", background="#20242b",
                            foreground="#e8edf4", font=("Segoe UI", 9, "bold"))

            toolbar = ttk.Frame(self, padding=(8, 8, 8, 4))
            toolbar.pack(fill="x")
            ttk.Button(toolbar, text="Load Reference…",
                       command=self.load_reference).pack(side="left", padx=2)
            ttk.Button(toolbar, text="Load Moving…",
                       command=self.load_moving).pack(side="left", padx=2)

            self.btn_auto = ttk.Button(toolbar, text="Auto Align", style="Accent.TButton",
                                       command=lambda: self.run_auto_align(use_seeds=False))
            self.btn_auto.pack(side="left", padx=(12, 2))
            self.btn_densify = ttk.Button(toolbar, text="Auto-Refine Points",
                                          command=lambda: self.run_auto_align(use_seeds=True))
            self.btn_densify.pack(side="left", padx=2)
            ttk.Button(toolbar, text="Align Images",
                       command=self.align_images).pack(side="left", padx=(8, 2))
            ttk.Button(toolbar, text="Clear Points",
                       command=self.clear_points).pack(side="left", padx=2)

            ttk.Button(toolbar, text="Export Blend…",
                       command=self.export_blend).pack(side="left", padx=(12, 2))
            ttk.Button(toolbar, text="Export Warped…",
                       command=self.export_warped).pack(side="left", padx=2)

            ttk.Label(toolbar, textvariable=self.status).pack(side="right", padx=8)

            # Secondary options bar
            optbar = ttk.Frame(self, padding=(8, 0, 8, 4))
            optbar.pack(fill="x")
            ttk.Checkbutton(optbar, text="Auto-snap B click",
                            variable=self.auto_snap).pack(side="left", padx=(0, 10))
            ttk.Checkbutton(optbar, text="Popup loupe on click",
                            variable=self.loupe_on).pack(side="left", padx=(0, 8))
            ttk.Label(optbar, text="Loupe px:").pack(side="left")
            ttk.Spinbox(optbar, from_=ZoomRefineDialog.N_MIN,
                        to=ZoomRefineDialog.N_MAX, increment=8, width=4,
                        textvariable=self.refine_n).pack(side="left", padx=(2, 12))
            ttk.Checkbutton(optbar, text="Outlier filter (RANSAC)",
                            variable=self.use_ransac).pack(side="left", padx=(0, 12))
            ttk.Label(
                optbar,
                text="Pan panes: right/middle/Shift-drag · Wheel: zoom · Drag marker to adjust · Double-click marker: loupe",
                foreground="#9aa6b5"
            ).pack(side="left")

            main = ttk.Panedwindow(self, orient="horizontal")
            main.pack(fill="both", expand=True, padx=8, pady=4)

            left = ttk.Frame(main)
            right = ttk.Frame(main)
            main.add(left, weight=3)
            main.add(right, weight=4)

            # Left: control point panes & list
            panes = ttk.Frame(left)
            panes.pack(fill="both", expand=True)
            panes.columnconfigure(0, weight=1)
            panes.columnconfigure(1, weight=1)
            panes.rowconfigure(0, weight=1)

            self.ref_pane = ImagePane(
                panes, "A · REFERENCE (fixed)", self.reference_clicked,
                on_drag_point=lambda idx, x, y: self._dragged_point("A", idx, x, y),
                on_edit_point=lambda idx: self._open_loupe_for_pair(idx, "A"),
                refiner=lambda img, x, y: self._refine_click("A", img, x, y)
            )
            self.mov_pane = ImagePane(
                panes, "B · MOVING (top layer)", self.moving_clicked,
                on_drag_point=lambda idx, x, y: self._dragged_point("B", idx, x, y),
                on_edit_point=lambda idx: self._open_loupe_for_pair(idx, "B"),
                refiner=lambda img, x, y: self._refine_click("B", img, x, y)
            )
            self.ref_pane.grid(row=0, column=0, sticky="nsew", padx=(0, 3))
            self.mov_pane.grid(row=0, column=1, sticky="nsew", padx=(3, 0))

            point_box = ttk.LabelFrame(left, text="Control point pairs", padding=6)
            point_box.pack(fill="x", pady=(6, 0))
            self.point_list = tk.Listbox(
                point_box, height=6, background="#171a20", foreground="#e8edf4",
                selectbackground="#315b82", borderwidth=0,
                font=("Consolas", 9), activestyle="none"
            )
            self.point_list.pack(side="left", fill="both", expand=True)
            scroll = ttk.Scrollbar(point_box, orient="vertical", command=self.point_list.yview)
            scroll.pack(side="left", fill="y")
            self.point_list.configure(yscrollcommand=scroll.set)
            self.point_list.bind("<<ListboxSelect>>", self._on_list_select)
            self.point_list.bind("<Double-Button-1>", self._on_list_double)

            point_buttons = ttk.Frame(point_box)
            point_buttons.pack(side="right", fill="y", padx=(6, 0))
            ttk.Button(point_buttons, text="Center view",
                       command=self.center_on_selected).pack(fill="x", pady=1)
            ttk.Button(point_buttons, text="Loupe edit B",
                       command=lambda: self._open_loupe_selected("B")).pack(fill="x", pady=1)
            ttk.Button(point_buttons, text="Remove selected",
                       command=self.remove_selected).pack(fill="x", pady=1)
            ttk.Button(point_buttons, text="Undo last",
                       command=self.undo_point).pack(fill="x", pady=1)

            # Right: Preview & blending controls
            prev_hdr = ttk.Frame(right)
            prev_hdr.pack(fill="x", pady=(0, 4))
            ttk.Label(prev_hdr, text="REGISTERED OVERLAY PREVIEW",
                      font=("Segoe UI", 10, "bold")).pack(side="left")
            self.prev_zoom_lbl = ttk.Label(prev_hdr, text="Fit", foreground="#9aa6b5")
            self.prev_zoom_lbl.pack(side="right", padx=(6, 0))
            ttk.Button(prev_hdr, text="Fit", width=4,
                       command=self.reset_preview_view).pack(side="right", padx=2)
            self.btn_flicker = ttk.Button(prev_hdr, text="Hold Space: Peek Ref",
                                          command=self._toggle_flicker)
            self.btn_flicker.pack(side="right", padx=6)

            self.preview = tk.Canvas(
                right, background="#111318", highlightthickness=1,
                highlightbackground="#454b55", cursor="fleur"
            )
            self.preview.pack(fill="both", expand=True)
            self.preview.bind("<Configure>", lambda _e: self.redraw_preview())
            self.preview.bind("<MouseWheel>", self.preview_wheel)
            self.preview.bind("<Button-4>", lambda e: self.zoom_preview_at(e.x, e.y, 1.25))
            self.preview.bind("<Button-5>", lambda e: self.zoom_preview_at(e.x, e.y, 1 / 1.25))
            self.preview.bind("<Button-1>", self._prev_pan_start)
            self.preview.bind("<B1-Motion>", self._prev_pan_move)
            self.preview.bind("<Button-2>", self._prev_pan_start)
            self.preview.bind("<B2-Motion>", self._prev_pan_move)

            controls = ttk.LabelFrame(right, text="Alignment & inspection", padding=8)
            controls.pack(fill="x", pady=(6, 0))

            row1 = ttk.Frame(controls)
            row1.pack(fill="x")
            ttk.Label(row1, text="Model:").pack(side="left")
            model_cb = ttk.Combobox(
                row1, textvariable=self.method, state="readonly", width=16, values=MODELS
            )
            model_cb.pack(side="left", padx=(5, 14))
            model_cb.bind("<<ComboboxSelected>>", lambda _e: self._on_model_changed())

            ttk.Label(row1, text="View:").pack(side="left")
            view_cb = ttk.Combobox(
                row1, textvariable=self.view_mode, state="readonly", width=13, values=VIEW_MODES
            )
            view_cb.pack(side="left", padx=(5, 10))
            view_cb.bind("<<ComboboxSelected>>", lambda _e: self._invalidate_composite())

            self.opacity_value = ttk.Label(row1, text="Opacity: 50%")
            self.opacity_value.pack(side="right")

            row2 = ttk.Frame(controls)
            row2.pack(fill="x", pady=(6, 0))
            ttk.Label(row2, text="Opacity / Split:").pack(side="left")
            self.opacity_scale = ttk.Scale(
                row2, from_=0, to=1, variable=self.opacity,
                command=self.opacity_changed
            )
            self.opacity_scale.pack(side="left", fill="x", expand=True, padx=(8, 0))

            self.bind("<space>", self._on_space_flicker)

        # ---- File loading ----------------------------------------------
        def _load_ref_file(self, path):
            bgr, alpha = read_image(path)
            self.ref_bgr, self.ref_alpha = bgr, alpha
            self.reference_path = Path(path)
            self.last_dir = self.reference_path.parent
            self.ref_pane.set_image(bgr)
            self._images_changed()
            self.status.set(f"Reference: {self.reference_path.name} ({bgr.shape[1]}×{bgr.shape[0]})")

        def _load_mov_file(self, path):
            bgr, alpha = read_image(path)
            self.mov_bgr, self.mov_alpha = bgr, alpha
            self.moving_path = Path(path)
            self.last_dir = self.moving_path.parent
            self.mov_pane.set_image(bgr)
            self._images_changed()
            self.status.set(f"Moving: {self.moving_path.name} ({bgr.shape[1]}×{bgr.shape[0]})")

        def load_reference(self):
            path = filedialog.askopenfilename(
                title="Select reference image", initialdir=str(self.last_dir),
                filetypes=[("Images", "*.png *.jpg *.jpeg *.tif *.tiff *.bmp"), ("All files", "*.*")]
            )
            if path:
                try:
                    self._load_ref_file(path)
                except Exception as exc:
                    messagebox.showerror("Image load failed", str(exc))

        def load_moving(self):
            path = filedialog.askopenfilename(
                title="Select moving/top image", initialdir=str(self.last_dir),
                filetypes=[("Images", "*.png *.jpg *.jpeg *.tif *.tiff *.bmp"), ("All files", "*.*")]
            )
            if path:
                try:
                    self._load_mov_file(path)
                except Exception as exc:
                    messagebox.showerror("Image load failed", str(exc))

        def _images_changed(self):
            self.pairs.clear()
            self.pending_reference = None
            self.transform = None
            self.warped_bgr = None
            self.warped_alpha = None
            self.composite_cache = None
            self.preview_zoom = 1.0
            self.preview_pan = None
            self._refresh_points()
            self.redraw_preview()

        # ---- Point editing & loupe -------------------------------------
        def _refine_size(self):
            try:
                n = int(self.refine_n.get())
            except (tk.TclError, ValueError):
                n = 48
            return max(ZoomRefineDialog.N_MIN, min(ZoomRefineDialog.N_MAX, n))

        def _refine_click(self, which, image, x, y):
            if self.ref_bgr is None or self.mov_bgr is None:
                return (x, y)
            if which == "B" and self.pending_reference is None:
                return (x, y)
            if which == "B" and self.auto_snap.get() and not self.loupe_on.get():
                x, y = snap_point_local(self.ref_bgr, self.mov_bgr,
                                        self.pending_reference, (x, y))
            if not self.loupe_on.get():
                return (x, y)
            compare = (self.ref_bgr, *self.pending_reference) if which == "B" else None
            dlg = ZoomRefineDialog(
                self, image, x, y, n=self._refine_size(),
                title="Fine-tune B · moving" if which == "B" else "Fine-tune A · reference",
                compare=compare, compare_title="A · reference point (fixed)"
            )
            self.wait_window(dlg)
            self.refine_n.set(dlg.n)
            return dlg.result

        def _open_loupe_selected(self, which):
            sel = self.point_list.curselection()
            if sel:
                self._open_loupe_for_pair(sel[0], which)

        def _open_loupe_for_pair(self, idx, which):
            if not (0 <= idx < len(self.pairs)):
                return
            ref_xy, mov_xy = self.pairs[idx]
            img = self.mov_bgr if which == "B" else self.ref_bgr
            cx, cy = mov_xy if which == "B" else ref_xy
            compare = (self.ref_bgr, *ref_xy) if which == "B" else (self.mov_bgr, *mov_xy)
            dlg = ZoomRefineDialog(
                self, img, cx, cy, n=self._refine_size(),
                title=f"Pair {idx + 1} — {'B · moving' if which == 'B' else 'A · reference'}",
                compare=compare,
                compare_title="A · reference (fixed)" if which == "B" else "B · moving (fixed)"
            )
            self.wait_window(dlg)
            self.refine_n.set(dlg.n)
            if dlg.result is not None:
                if which == "B":
                    self.pairs[idx] = (ref_xy, dlg.result)
                else:
                    self.pairs[idx] = (dlg.result, mov_xy)
                self._invalidate_alignment()
                self._refresh_points(select_idx=idx)

        def _dragged_point(self, which, idx, x, y):
            if not (0 <= idx < len(self.pairs)):
                return
            ref_xy, mov_xy = self.pairs[idx]
            self.pairs[idx] = ((x, y), mov_xy) if which == "A" else (ref_xy, (x, y))
            self._invalidate_alignment()
            self._refresh_points(select_idx=idx)

        def reference_clicked(self, x, y):
            if self.ref_bgr is None or self.mov_bgr is None:
                self.status.set("Load both images before adding points.")
                return
            self.pending_reference = (x, y)
            self._refresh_points()
            self.status.set("Now click the matching feature in Moving (B).")

        def moving_clicked(self, x, y):
            if self.pending_reference is None:
                self.status.set("Click a feature in Reference (A) first.")
                return
            self.pairs.append((self.pending_reference, (x, y)))
            self.pending_reference = None
            self._invalidate_alignment()
            idx = len(self.pairs) - 1
            self._refresh_points(select_idx=idx)
            self.status.set(f"Added control pair {len(self.pairs)}.")

        def _invalidate_alignment(self):
            self.transform = None
            self.warped_bgr = None
            self.warped_alpha = None
            self.composite_cache = None
            self.redraw_preview()

        def _refresh_points(self, select_idx=None):
            ref_points = [p[0] for p in self.pairs]
            mov_points = [p[1] for p in self.pairs]
            if self.pending_reference is not None:
                ref_points.append(self.pending_reference)

            outliers = set()
            if self.transform is not None and len(self.transform.inliers) == len(self.pairs):
                outliers = {i for i, ok in enumerate(self.transform.inliers) if not ok}

            if select_idx is None:
                cur = self.point_list.curselection()
                select_idx = cur[0] if cur and cur[0] < len(self.pairs) else None

            self.ref_pane.set_points(ref_points, self.pending_reference is not None,
                                     select_idx, outliers)
            self.mov_pane.set_points(mov_points, False, select_idx, outliers)

            self.point_list.delete(0, "end")
            for i, (a, b) in enumerate(self.pairs):
                err_str = ""
                if self.transform is not None and i < len(self.transform.errors):
                    tag = "OUTLIER " if i in outliers else ""
                    err_str = f"  [{tag}{self.transform.errors[i]:.1f} px]"
                self.point_list.insert(
                    "end",
                    f"{i + 1:02d}  A({a[0]:6.1f},{a[1]:6.1f}) ↔ B({b[0]:6.1f},{b[1]:6.1f}){err_str}"
                )
            if select_idx is not None and 0 <= select_idx < len(self.pairs):
                self.point_list.selection_set(select_idx)
                self.point_list.see(select_idx)

        def _on_list_select(self, _event=None):
            sel = self.point_list.curselection()
            idx = sel[0] if sel else None
            self.ref_pane.selected_idx = idx
            self.mov_pane.selected_idx = idx
            self.ref_pane.redraw()
            self.mov_pane.redraw()

        def _on_list_double(self, _event=None):
            self.center_on_selected()

        def center_on_selected(self):
            sel = self.point_list.curselection()
            if not sel:
                return
            ref_xy, mov_xy = self.pairs[sel[0]]
            self.ref_pane.center_on(*ref_xy)
            self.mov_pane.center_on(*mov_xy)

        def undo_point(self):
            if self.pending_reference is not None:
                self.pending_reference = None
            elif self.pairs:
                self.pairs.pop()
            self._invalidate_alignment()
            self._refresh_points()

        def remove_selected(self):
            sel = self.point_list.curselection()
            if not sel:
                return
            del self.pairs[sel[0]]
            self._invalidate_alignment()
            self._refresh_points()

        def clear_points(self):
            self.pairs.clear()
            self.pending_reference = None
            self._invalidate_alignment()
            self._refresh_points()
            self.status.set("Control points cleared.")

        # ---- Alignment & Auto-Align ------------------------------------
        def _on_model_changed(self):
            if self.pairs and self.ref_bgr is not None and self.mov_bgr is not None:
                minimum = 4 if self.method.get() in ("Projective", "TPS (Non-rigid)") else (
                    3 if self.method.get() == "Affine" else 2
                )
                if len(self.pairs) >= minimum:
                    self.align_images()

        def align_images(self):
            if self.ref_bgr is None or self.mov_bgr is None:
                messagebox.showwarning("Images required", "Load both images first.")
                return
            try:
                res = fit_transform(
                    self.pairs, self.method.get(),
                    use_ransac=self.use_ransac.get()
                )
                self._apply_alignment(res)
            except Exception as exc:
                messagebox.showerror("Alignment failed", str(exc))

        def _apply_alignment(self, res: TransformResult):
            self.transform = res
            self.warped_bgr, self.warped_alpha = warp_moving_layer(
                self.mov_bgr, self.mov_alpha, res, self.ref_bgr.shape
            )
            self.composite_cache = None
            self._refresh_points()
            self.redraw_preview()
            self.status.set(
                f"Aligned ({res.model}): {res.inlier_count}/{len(self.pairs)} pts · "
                f"median {res.median_error:.2f} px · max {res.max_error:.2f} px"
            )

        def run_auto_align(self, use_seeds=False):
            if self._busy:
                return
            if self.ref_bgr is None or self.mov_bgr is None:
                messagebox.showwarning("Images required", "Load both images first.")
                return
            if use_seeds and len(self.pairs) < 4:
                messagebox.showwarning(
                    "Seed points needed",
                    "Place at least 4 rough control-point pairs first, or click 'Auto Align'."
                )
                return

            self._busy = True
            self.btn_auto.configure(state="disabled")
            self.btn_densify.configure(state="disabled")
            seeds = list(self.pairs) if use_seeds else None

            def worker():
                try:
                    pairs, _ = auto_match_points(
                        self.ref_bgr, self.ref_alpha,
                        self.mov_bgr, self.mov_alpha,
                        seed_pairs=seeds,
                        progress_cb=lambda msg: self.after(0, self.status.set, msg)
                    )
                    self.after(0, lambda: self._finish_auto_align(pairs))
                except Exception as exc:
                    self.after(0, lambda e=exc: self._fail_auto_align(e))

            threading.Thread(target=worker, daemon=True).start()

        def _finish_auto_align(self, pairs):
            self._busy = False
            self.btn_auto.configure(state="normal")
            self.btn_densify.configure(state="normal")
            self.pairs = pairs
            self.pending_reference = None
            if len(pairs) >= 6:
                self.method.set("TPS (Non-rigid)")
            else:
                self.method.set("Projective")
            res = fit_transform(self.pairs, self.method.get(), use_ransac=False)
            self._apply_alignment(res)

        def _fail_auto_align(self, exc):
            self._busy = False
            self.btn_auto.configure(state="normal")
            self.btn_densify.configure(state="normal")
            self.status.set("Auto-align could not finish.")
            messagebox.showerror("Auto-align failed", str(exc))

        # ---- Preview & Inspection --------------------------------------
        def _invalidate_composite(self):
            self.composite_cache = None
            self.redraw_preview()

        def opacity_changed(self, _value=None):
            val = float(self.opacity.get())
            self.opacity_value.configure(text=f"{round(val * 100)}%")
            self.composite_cache = None
            self.redraw_preview()

        def _toggle_flicker(self):
            self._flicker_ref = not self._flicker_ref
            self.redraw_preview()

        def _on_space_flicker(self, _event=None):
            if self.warped_bgr is not None:
                self._toggle_flicker()

        def reset_preview_view(self):
            self.preview_zoom = 1.0
            if self.ref_bgr is not None:
                h, w = self.ref_bgr.shape[:2]
                self.preview_pan = (w * 0.5, h * 0.5)
            self.redraw_preview()

        def preview_wheel(self, event):
            self.zoom_preview_at(event.x, event.y, 1.25 if event.delta > 0 else 1 / 1.25)

        def zoom_preview_at(self, cx, cy, factor):
            if self.ref_bgr is None:
                return
            h, w = self.ref_bgr.shape[:2]
            cw = max(1, self.preview.winfo_width() - 8)
            ch = max(1, self.preview.winfo_height() - 8)
            fit = min(cw / w, ch / h)
            old_scale = fit * self.preview_zoom
            if self.preview_pan is None:
                self.preview_pan = (w * 0.5, h * 0.5)
            old_x0 = self.preview_pan[0] - (cw + 8) * 0.5 / old_scale
            old_y0 = self.preview_pan[1] - (ch + 8) * 0.5 / old_scale
            ix = old_x0 + cx / old_scale
            iy = old_y0 + cy / old_scale

            new_zoom = min(20.0, max(1.0, self.preview_zoom * factor))
            if abs(new_zoom - self.preview_zoom) < 1e-4:
                return
            new_scale = fit * new_zoom
            new_x0 = ix - cx / new_scale
            new_y0 = iy - cy / new_scale
            self.preview_pan = (new_x0 + (cw + 8) * 0.5 / new_scale,
                                new_y0 + (ch + 8) * 0.5 / new_scale)
            self.preview_zoom = new_zoom
            self.redraw_preview()

        def _prev_pan_start(self, event):
            if self.ref_bgr is None:
                return
            if self.preview_pan is None:
                h, w = self.ref_bgr.shape[:2]
                self.preview_pan = (w * 0.5, h * 0.5)
            self._prev_pan_anchor = (event.x, event.y, *self.preview_pan)

        def _prev_pan_move(self, event):
            if self._prev_pan_anchor is None or self.ref_bgr is None:
                return
            h, w = self.ref_bgr.shape[:2]
            cw = max(1, self.preview.winfo_width() - 8)
            ch = max(1, self.preview.winfo_height() - 8)
            scale = min(cw / w, ch / h) * self.preview_zoom
            ax, ay, px0, py0 = self._prev_pan_anchor
            self.preview_pan = (px0 - (event.x - ax) / scale,
                                py0 - (event.y - ay) / scale)
            self.redraw_preview()

        def _get_display_image(self):
            if self.ref_bgr is None:
                return None
            if self.warped_bgr is None or self._flicker_ref:
                return self.ref_bgr
            if self.composite_cache is None:
                self.composite_cache = render_composite(
                    self.ref_bgr, self.warped_bgr, self.warped_alpha,
                    float(self.opacity.get()),
                    mode=self.view_mode.get(),
                    split_frac=float(self.opacity.get())
                )
            return self.composite_cache

        def redraw_preview(self):
            self.preview.delete("all")
            cw = max(1, self.preview.winfo_width())
            ch = max(1, self.preview.winfo_height())
            display = self._get_display_image()
            if display is None:
                self.prev_zoom_lbl.configure(text="Fit")
                self.preview.create_text(
                    cw // 2, ch // 2,
                    text="Load two images, then click 'Auto Align' or add control points.",
                    fill="#aeb6c2", font=("Segoe UI", 12)
                )
                return

            h, w = display.shape[:2]
            fit = min(max(1, cw - 8) / w, max(1, ch - 8) / h)
            scale = fit * self.preview_zoom
            self.prev_zoom_lbl.configure(text="Fit" if self.preview_zoom <= 1.01 else f"{self.preview_zoom:.1f}x")

            if self.preview_zoom <= 1.01 or self.preview_pan is None:
                self.preview_pan = (w * 0.5, h * 0.5)

            vis_w = cw / scale
            vis_h = ch / scale
            px, py = self.preview_pan
            px = w * 0.5 if vis_w >= w else min(max(px, vis_w * 0.5), w - vis_w * 0.5)
            py = h * 0.5 if vis_h >= h else min(max(py, vis_h * 0.5), h - vis_h * 0.5)
            self.preview_pan = (px, py)

            x0_f = px - vis_w * 0.5
            y0_f = py - vis_h * 0.5
            sx0 = max(0, int(np.floor(x0_f)))
            sy0 = max(0, int(np.floor(y0_f)))
            sx1 = min(w, int(np.ceil(x0_f + vis_w)))
            sy1 = min(h, int(np.ceil(y0_f + vis_h)))

            if sx1 > sx0 and sy1 > sy0:
                crop = display[sy0:sy1, sx0:sx1]
                dw = max(1, int(round((sx1 - sx0) * scale)))
                dh = max(1, int(round((sy1 - sy0) * scale)))
                interp = cv2.INTER_AREA if scale < 1.0 else (
                    cv2.INTER_NEAREST if scale >= 4.0 else cv2.INTER_LINEAR
                )
                resized = cv2.resize(crop, (dw, dh), interpolation=interp)
                self.preview_tk = ImageTk.PhotoImage(cv_to_pil(resized))
                ox = int(round((sx0 - x0_f) * scale))
                oy = int(round((sy0 - y0_f) * scale))
                self.preview.create_image(ox, oy, anchor="nw", image=self.preview_tk)

                if self.warped_bgr is not None and self.view_mode.get() == "Split Wipe" and not self._flicker_ref:
                    split_img_x = float(self.opacity.get()) * w
                    split_cx = (split_img_x - x0_f) * scale
                    if 0 <= split_cx <= cw:
                        self.preview.create_line(split_cx, 0, split_cx, ch, fill="#38d6a5", width=2)

            if self.warped_bgr is None:
                label = "REFERENCE ONLY — click Auto Align or Align Images"
            elif self._flicker_ref:
                label = "PEEK: REFERENCE (Space to return)"
            else:
                mode = self.view_mode.get()
                pct = round(float(self.opacity.get()) * 100)
                label = f"{mode.upper()}  ·  {pct}%  ·  {self.transform.model}"
            self.preview.create_rectangle(6, 6, 6 + len(label) * 7 + 16, 28,
                                          fill="#111318", outline="")
            self.preview.create_text(14, 17, text=label, anchor="w",
                                     fill="#ffffff", font=("Segoe UI", 9, "bold"))

        # ---- Export ----------------------------------------------------
        def _save_image_dialog(self, img, title, default_name):
            path = filedialog.asksaveasfilename(
                title=title, initialdir=str(self.last_dir), initialfile=default_name,
                defaultextension=".png",
                filetypes=[("PNG image", "*.png"), ("TIFF image", "*.tif *.tiff"),
                           ("JPEG image", "*.jpg *.jpeg")]
            )
            if not path:
                return
            ext = Path(path).suffix.lower()
            if ext not in (".png", ".tif", ".tiff", ".jpg", ".jpeg"):
                path += ".png"
                ext = ".png"
            params = []
            if ext in (".tif", ".tiff"):
                params = [cv2.IMWRITE_TIFF_COMPRESSION, 1]
            elif ext in (".jpg", ".jpeg"):
                params = [cv2.IMWRITE_JPEG_QUALITY, 98]
                if img.ndim == 3 and img.shape[2] == 4:
                    img = img[:, :, :3]
            ok, encoded = cv2.imencode(ext, img, params)
            if not ok:
                messagebox.showerror("Export failed", "OpenCV could not encode this image.")
                return
            try:
                encoded.tofile(path)
                self.last_dir = Path(path).parent
                self.status.set(f"Exported: {Path(path).name}")
                messagebox.showinfo("Export complete", f"Saved:\n{path}")
            except Exception as exc:
                messagebox.showerror("Export failed", str(exc))

        def export_blend(self):
            if self.ref_bgr is None or self.warped_bgr is None:
                messagebox.showwarning("Nothing to export", "Load images and align first.")
                return
            blend = render_composite(
                self.ref_bgr, self.warped_bgr, self.warped_alpha,
                float(self.opacity.get()), mode="Blend"
            )
            default_name = f"{self.reference_path.stem}_aligned.png" if self.reference_path else "aligned_blend.png"
            self._save_image_dialog(blend, "Export blended image", default_name)

        def export_warped(self):
            if self.warped_bgr is None:
                messagebox.showwarning("Nothing to export", "Load images and align first.")
                return
            rgba = np.dstack([self.warped_bgr, np.round(self.warped_alpha * 255).astype(np.uint8)])
            default_name = f"{self.moving_path.stem}_warped.png" if self.moving_path else "warped_moving.png"
            self._save_image_dialog(rgba, "Export warped moving RGBA", default_name)

    app = TwinImageAlign(ref_path=initial_ref, mov_path=initial_mov)
    app.mainloop()


# ---------------------------------------------------------------------------
# Entry Point (GUI or Headless Auto-Align CLI)
# ---------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(
        description="TwinImage Align — control-point & automatic TPS/homography image alignment."
    )
    parser.add_argument("reference", nargs="?", help="Reference (fixed) image path")
    parser.add_argument("moving", nargs="?", help="Moving (top) image path")
    parser.add_argument("--auto", action="store_true",
                        help="Run headless automatic alignment (requires reference, moving, and --output)")
    parser.add_argument("-o", "--output", help="Output path for headless blended PNG/TIFF/JPEG")
    parser.add_argument("--warped-output", help="Optional output path for warped moving RGBA PNG")
    parser.add_argument("--opacity", type=float, default=0.5,
                        help="Moving layer blend opacity in [0, 1] (default: 0.5)")
    parser.add_argument("--model", choices=MODELS, default="TPS (Non-rigid)",
                        help="Transform model for headless mode (default: TPS (Non-rigid))")
    args = parser.parse_args()

    if args.auto or args.output or args.warped_output:
        if not args.reference or not args.moving:
            parser.error("Headless mode requires both reference and moving image paths.")
        ref_bgr, ref_alpha = read_image(args.reference)
        mov_bgr, mov_alpha = read_image(args.moving)
        pairs, res = auto_match_points(
            ref_bgr, ref_alpha, mov_bgr, mov_alpha,
            progress_cb=lambda msg: print(msg)
        )
        if args.model != res.model:
            res = fit_transform(pairs, args.model, use_ransac=(args.model != "TPS (Non-rigid)"))
        warped_bgr, warped_alpha = warp_moving_layer(mov_bgr, mov_alpha, res, ref_bgr.shape)
        print(f"Aligned ({res.model}): {res.inlier_count}/{len(pairs)} pts, "
              f"median={res.median_error:.2f} px, max={res.max_error:.2f} px")
        if args.output:
            blend = render_composite(ref_bgr, warped_bgr, warped_alpha, args.opacity, mode="Blend")
            ext = Path(args.output).suffix.lower() or ".png"
            ok, enc = cv2.imencode(ext, blend)
            if not ok:
                raise RuntimeError(f"Failed to encode {args.output}")
            enc.tofile(args.output)
            print(f"Saved blend: {args.output}")
        if args.warped_output:
            rgba = np.dstack([warped_bgr, np.round(warped_alpha * 255).astype(np.uint8)])
            ext = Path(args.warped_output).suffix.lower() or ".png"
            ok, enc = cv2.imencode(ext, rgba)
            if not ok:
                raise RuntimeError(f"Failed to encode {args.warped_output}")
            enc.tofile(args.warped_output)
            print(f"Saved warped moving: {args.warped_output}")
        return

    _launch_gui(initial_ref=args.reference, initial_mov=args.moving)


if __name__ == "__main__":
    main()
