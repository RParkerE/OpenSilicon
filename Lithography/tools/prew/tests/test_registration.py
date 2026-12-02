import numpy as np
import pytest

from prew import imaging, registration as R
from prew.models import ControlPoint

PPMM_RAW = 20.0   # raw image scale used by the synthetic board


def synth(width_back=2000, n=6, noise=0.0, mirror=True, seed=1):
    """Synthetic board: mm points -> front raw px (scaled/offset) and back raw px (mirrored)."""
    rng = np.random.default_rng(seed)
    mm = np.column_stack([rng.uniform(0, 80, n), rng.uniform(0, 50, n)])
    mm[:4] = [[0, 0], [80, 0], [80, 50], [0, 50]]
    front = np.column_stack([mm[:, 0] * PPMM_RAW + 100, (50 - mm[:, 1]) * PPMM_RAW + 80])
    back_disp = front + [7.0, -4.0]                     # displayed (mirrored) back px
    back = np.column_stack([width_back - back_disp[:, 0], back_disp[:, 1]]) if mirror else back_disp
    front += rng.normal(0, noise, front.shape)
    return mm, front, back


def cps(f, b):
    return [ControlPoint(None, float(fp[0]), float(fp[1]), float(bp[0]), float(bp[1])) for fp, bp in zip(f, b)]


def _norm(H):
    H = np.asarray(H, float)
    return H / H[2, 2]


def test_fit_recovers_known_homography():
    H = np.array([[1.1, 0.05, 3], [-0.04, 0.95, -2], [1e-4, 2e-4, 1]])
    src = np.random.default_rng(0).uniform(0, 500, (8, 2))
    Hf, res = R.fit_homography(src, R.apply_h(H, src))
    assert res.max() < 1e-3
    np.testing.assert_allclose(Hf / Hf[2, 2], H / H[2, 2], atol=1e-3)


@pytest.mark.parametrize("pts", [np.zeros((3, 2)), np.column_stack([np.arange(5.0), np.arange(5.0)])])
def test_fit_rejects_too_few_or_collinear(pts):
    with pytest.raises(R.RegistrationError):
        R.fit_homography(pts, pts)


def test_back_lands_on_front_and_front_is_not_warped():
    _mm, f, b = synth()
    res = R.register(cps(f, b), (2000, 1200), (2000, 1200), mirror_back=True)
    reg = res.registration
    assert R.is_identity(reg.front_homography)
    np.testing.assert_allclose(R.apply_h(reg.front_homography, f), f, atol=1e-6)
    np.testing.assert_allclose(R.apply_h(reg.back_homography, b), f, atol=1e-3)
    assert (reg.width, reg.height) == (2000, 1200)
    assert reg.pixels_per_mm is None and res.fit.rms_px < 1e-3
    assert np.linalg.det(np.asarray(reg.back_homography, float)) < 0


def test_view_mirror_is_not_applied_twice():
    """The same raw clicks must produce the same warp whether or not the back was shown flipped."""
    _mm, f, b = synth(mirror=True)
    on = R.register(cps(f, b), (2000, 1200), (2000, 1200), mirror_back=True)
    off = R.register(cps(f, b), (2000, 1200), (2000, 1200), mirror_back=False)
    np.testing.assert_allclose(_norm(on.registration.back_homography), _norm(off.registration.back_homography), atol=1e-6)
    straight_mm, fs, bs = synth(mirror=False)
    del straight_mm
    plain = R.register(cps(fs, bs), (2000, 1200), (2000, 1200), mirror_back=False)
    assert np.linalg.det(_norm(plain.registration.back_homography)) > 0
    np.testing.assert_allclose(R.apply_h(plain.registration.back_homography, bs), fs, atol=1e-3)


def test_four_points_warns_residuals_meaningless_and_six_gives_loo():
    _mm, f, b = synth(n=6)
    r4 = R.register(cps(f[:4], b[:4]), (2000, 1200), (2000, 1200))
    assert any("zero by construction" in w for w in r4.warnings)
    assert r4.fit.loo_px is None
    r6 = R.register(cps(f, b), (2000, 1200), (2000, 1200))
    assert r6.fit.loo_px is not None and len(r6.fit.loo_px) == 6


def test_noise_shows_in_rms_and_loo_exceeds_fit_residual():
    _mm, f, b = synth(n=10, noise=0.8)
    res = R.register(cps(f, b), (2000, 1200), (2000, 1200))
    assert res.fit.rms_px > 0.005
    assert np.nanmean(res.fit.loo_px) > res.fit.rms_px


def test_disabled_points_are_excluded():
    _mm, f, b = synth(n=6)
    pts = cps(f, b)
    pts[5].enabled = False
    pts[5].back_x += 400
    res = R.register(pts, (2000, 1200), (2000, 1200))
    assert res.fit.rms_px < 1e-3


def test_thin_or_close_pairs_are_warned():
    front = np.array([[0, 0], [100, 0.1], [200, 0], [300, 0.2], [150, 0.05]])
    thin = R.register(cps(front, front + [5, 0]), (400, 100), (400, 100), mirror_back=False)
    assert any("thin" in w for w in thin.warnings)
    close_f = np.array([[0, 0], [100, 0], [100, 80], [0, 80], [1.0, 0.5]])
    close = R.register(cps(close_f, close_f + [2, 0]), (200, 120), (200, 120), mirror_back=False)
    assert any("apart" in w for w in close.warnings)


def test_scale_is_isotropic_about_the_bottom_left_corner():
    assert R.pixels_per_mm_from_length(600, 25.4) == pytest.approx(600 / 25.4)
    with pytest.raises(R.RegistrationError):
        R.pixels_per_mm_from_length(0, 10)
    reg = R.prealigned(200, 120, 10)
    assert reg.has_mm
    assert R.canvas_to_mm(reg, 0, 120) == pytest.approx((0, 0))       # bottom-left corner
    assert R.canvas_to_mm(reg, 0, 0) == pytest.approx((0, 12))         # top-left
    assert R.canvas_to_mm(reg, 100, 60) == pytest.approx((10, 6))
    assert R.mm_to_canvas(reg, 10, 6) == pytest.approx((100, 60))
    assert R.prealigned(20, 10).has_mm is False


def test_canvas_guard():
    with pytest.raises(R.RegistrationError):
        R.canvas_size(0, 1000, 0, 1000, 500)
    with pytest.raises(R.RegistrationError):
        R.canvas_size(0, 0, 0, 10, 10)


def test_remap_matrix_roundtrip_through_mm():
    a = R.prealigned(10, 10, 10.0); a.xmin, a.xmax, a.ymin, a.ymax = 0, 1, 0, 1
    b = R.prealigned(20, 20, 20.0); b.xmin, b.xmax, b.ymin, b.ymax = -1, 1, -1, 1
    M = R.canvas_remap_matrix(a, b)
    x, y = R.apply_h(M, np.array([[3.0, 4.0]]))[0]
    mm = R.canvas_to_mm(a, 3.0, 4.0)
    assert R.canvas_to_mm(b, x, y) == pytest.approx(mm)
    assert R.canvas_remap_matrix(R.prealigned(5, 5), b) is None


def test_warp_integer_translation_is_pixel_exact():
    img = np.zeros((30, 40, 4), np.uint8)
    img[..., 3] = 255
    img[20, 10, :3] = 255
    T = np.array([[1, 0, 5.0], [0, 1, 3.0], [0, 0, 1]])
    out = imaging.warp_rgba(img, T, (60, 50))
    assert tuple(out[23, 15, :3]) == (255, 255, 255) and out[23, 15, 3] == 255
    assert out[20, 10, :3].max() == 0
    assert out[0, 0, 3] == 0 and out[0, 59, 3] == 0   # outside source: transparent


def test_warp_has_no_dark_fringe_at_border():
    img = np.full((40, 40, 4), 255, np.uint8)
    T = np.array([[1, 0, 10.5], [0, 1, 10.5], [0, 0, 1]])  # half-pixel shift -> partial-alpha edge
    out = imaging.warp_rgba(img, T, (80, 80))
    edge = out[(out[..., 3] > 0) & (out[..., 3] < 255)]
    assert len(edge) and edge[:, :3].min() >= 250


def test_warp_colored_pcb_has_no_fringe_or_transparent_ringing():
    img = np.zeros((40, 40, 4), np.uint8)
    img[:, :, :3] = (30, 110, 50)   # dark soldermask green
    img[:, :, 3] = 255
    T = np.array([[1, 0, 10.3], [0, 1, 10.7], [0, 0, 1]])
    out = imaging.warp_rgba(img, T, (80, 80))
    edge = out[(out[..., 3] > 0) & (out[..., 3] < 255)]
    assert len(edge)
    assert np.all(np.abs(edge[:, 0].astype(int) - 30) <= 3)
    assert np.all(np.abs(edge[:, 1].astype(int) - 110) <= 3)
    assert np.all(np.abs(edge[:, 2].astype(int) - 50) <= 3)
    # High-contrast edge near border must not leave non-zero RGB on transparent pixels.
    hi = np.zeros((40, 40, 4), np.uint8)
    hi[:, :, 3] = 255
    hi[1, :, :3] = 255
    out_hi = imaging.warp_rgba(hi, T, (80, 80))
    trans = out_hi[out_hi[..., 3] == 0]
    assert np.count_nonzero(trans[:, :3]) == 0


def test_warp_validates_inputs_and_handles_multiband():
    img = np.full((20, 20, 4), 200, np.uint8)
    with pytest.raises(ValueError):
        imaging.warp_rgba(img[:, :, :3], np.eye(3), (20, 20))
    with pytest.raises(ValueError):
        imaging.warp_rgba(img, np.zeros((3, 3)), (20, 20))
    with pytest.raises(ValueError):
        imaging.warp_rgba(img, np.eye(3), (0, 20))
    # Multi-band (> 512 rows) translation remains exact across band boundaries.
    tall = np.zeros((600, 30, 4), np.uint8)
    tall[..., 3] = 255
    tall[510:515, 10:15, :3] = (40, 120, 200)
    out = imaging.warp_rgba(tall, np.array([[1, 0, 2.0], [0, 1, 4.0], [0, 0, 1]]), (40, 620))
    assert tuple(out[516, 13, :3]) == (40, 120, 200)


def test_load_rgba_rescales_16bit_grayscale(tmp_path):
    from PIL import Image
    arr16 = np.array([[0, 32768, 65535]], dtype=np.uint16)
    p = tmp_path / "micro16.tif"
    Image.fromarray(arr16).save(p)
    rgba = imaging.load_rgba(p)
    assert rgba.shape == (1, 3, 4) and rgba.dtype == np.uint8
    assert rgba[0, 0, 0] == 0
    assert 126 <= rgba[0, 1, 0] <= 129
    assert rgba[0, 2, 0] == 255


def test_fit_rejects_degenerate_3_of_4_collinear_duplicates_and_bowtie():
    src_3col = np.array([[0., 0.], [50., 0.], [100., 0.], [50., 100.]])
    with pytest.raises(R.RegistrationError):
        R.fit_homography(src_3col, src_3col + [10.0, 10.0])

    src_dup = np.array([[0., 0.], [0., 0.], [100., 0.], [50., 100.]])
    with pytest.raises(R.RegistrationError):
        R.fit_homography(src_dup, src_dup + [10.0, 10.0])

    src_sq = np.array([[0., 0.], [100., 0.], [100., 100.], [0., 100.]])
    dst_bowtie = np.array([[0., 0.], [100., 100.], [100., 0.], [0., 100.]])
    with pytest.raises(R.RegistrationError):
        R.fit_homography(src_sq, dst_bowtie)

    bad = src_sq.copy()
    bad[0, 0] = np.nan
    with pytest.raises(R.RegistrationError):
        R.fit_homography(bad, src_sq)


def test_apply_h_empty_and_vanishing_line_and_scale_invariant_identity():
    empty = R.apply_h(np.eye(3), np.empty((0, 2)))
    assert empty.shape == (0, 2)
    H_inf = np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.01, 0.0, -1.0]])
    pt = R.apply_h(H_inf, np.array([[100.0, 0.0]]))
    assert np.all(np.isnan(pt))
    assert R.is_identity(-np.eye(3)) is True
    assert R.is_identity(2.5 * np.eye(3)) is True
    assert R.is_identity([[2, 0, 0], [0, 2, 0], [0, 0, 1]]) is False


def test_canvas_size_roundtrip_no_off_by_one_and_validates_finite():
    ppmm = 1200.0 / 25.4
    x0, x1, y0, y1 = R.scale_frame(100, 49, ppmm, xmin=1.3, ymin=12.7)
    assert R.canvas_size(x0, x1, y0, y1, ppmm) == (100, 49)
    with pytest.raises(R.RegistrationError):
        R.canvas_size(0, 10, 0, 10, float("nan"))
    reg = R.prealigned(100, 50)
    with pytest.raises(R.RegistrationError):
        R.mm_to_canvas(reg, 1.0, 1.0)
    reg.pixels_per_mm = 0.0
    reg.xmin, reg.ymax = 0.0, 10.0
    assert reg.has_mm is False
    assert R.canvas_to_mm(reg, 10.0, 10.0) is None
