# PREW Technical Architecture Specification

This document specifies the mathematical conventions, data model, and module boundaries of PREW v2.0.

---

## 1. Layered Module Architecture

```
                         ┌─────────────────────────────────────────┐
                         │   Entrypoints:  cli.py  |  gui/         │
                         └────────────────────┬────────────────────┘
                                              │
          ┌───────────────────────────────────┼──────────────────────────────────┐
          ▼                                   ▼                                  ▼
  ┌───────────────┐                  ┌────────────────┐                 ┌────────────────┐
  │  Vision / CV  │                  │   Core / DB    │                 │ Analysis / I/O │
  │ registration  │◄────────────────►│    project     │◄───────────────►│  connectivity  │
  │   imaging     │                  │    storage     │                 │     export     │
  │  extraction   │                  │ models/geometry│                 │   ods_export   │
  └───────────────┘                  └────────────────┘                 └────────────────┘
```

- **`prew/models.py`**: Immutable/typed domain dataclasses (`ProjectInfo`, `ImageRecord`, `ControlPoint`, `Registration`, `Net`, `Node`, `ViaPair`, `Path`, `Issue`) and enums (`Side`, `NodeType`, `Confidence`).
- **`prew/storage.py`**: SQLite schema v2 DDL, idempotent migrations, `PRAGMA foreign_keys=ON` enforcement, and transactional `Repository` CRUD.
- **`prew/project.py`**: Filesystem layout (`project.sqlite3`, `images/`, `derived/`), SHA-256 image deduplication, registration persistence, derived cache invalidation via `registration.revision`, and node/path consistency rules.
- **`prew/geometry.py`**: Pure 2D canvas math (`distance`, `polyline_length`, `bounding_box`, `to_length`, `feature_count`, `snap_point`, `hit_test_paths`).
- **`prew/registration.py`**: Hartley-normalized DLT homography fitting, projective cheirality validation, Leave-One-Out (LOO) error computation, isotropic scale framing, and RANSAC-based automated alignment (`auto_align_images`, `auto_align_vias`).
- **`prew/imaging.py`**: Lossless RGBA loading (including 16-bit/float rescaling), 16-bit premultiplied banded bicubic warping (`warp_rgba`), and lab inspection overlay renderer (`render_inspection_overlay`).
- **`prew/extraction.py`**: Pure-OpenCV/NumPy via detection, CIELAB metallic pad detection, pour-suppressed Zhang-Suen copper trace skeletonization, seed flood-fill auto-trace (`auto_trace_from_seed`), cross-side via matching, and `cv-auto` project importer.
- **`prew/connectivity.py`**: Evidence-filtered NetworkX `MultiGraph`, connected-component island analysis, Electrical Rule Checks (`validate_graph`), netlist summaries (`extract_connectivity_summary`), and prioritized Bench Triage & Probe Advisor (`build_bench_triage`).
- **`prew/export.py` & `prew/ods_export.py`**: JSON/CSV/GraphML/KiCad `.net`/SPICE `.cir`/ODF 1.2 `.ods`/self-contained HTML Lab Dashboard/one-command `export_bench_pack`, plain-text reports, and legacy importers.
- **`prew/cli.py` & `prew/__main__.py`**: Headless automation CLI (`status`, `triage`, `auto-align`, `auto-extract`, `bench-pack`, `gui`).

---

## 2. Coordinate Frames & Pixel-Centre Convention

| Frame | Axes | Pixel Centre Rule | Notes |
|---|---|---|---|
| **Raw Image Space** | `+X` right, `+Y` down | Integer pixel `(col, row)` covers `[col, col+1] × [row, row+1]` with centre `(col + 0.5, row + 0.5)`. | Unmodified originals stored in `<project>/images/`. |
| **Aligned Canvas Space** | `+X` right, `+Y` down | Same continuous `+0.5` pixel-centre convention matching Qt scene coordinates. | Front image is the reference canvas (`H_front = I`); only the back image is warped (`H_back: raw back -> front`). |
| **Physical Board Space (mm)** | `+X` right, `+Y` up | `x_mm = xmin + x_px / ppmm`, `y_mm = ymax - y_px / ppmm`. | Isotropic single scalar `pixels_per_mm > 0`; calibrated independently from perspective homography. |

### Homography Composition & Mirror Handling
- `fit_homography` normalizes point clouds via Hartley isotropic scaling before checking rank-8 DLT solvability (`DLT_RANK_RTOL = 1e-9`) and normalized-space non-singularity.
- Projective cheirality verifies all control points share positive homogeneous weight $w_i > 0$ (rejecting bow-tie twists crossing the horizon).
- `mirror_back` is a UI/display preference only when manual control points are clicked in raw back coordinates — any reflection is already encoded in `H_raw_back_to_front`. In `auto_align_images` / `auto_align_vias`, mirrored feature coordinates are explicitly mapped back to raw un-mirrored back coordinates (`x_raw = back_w - x_mirrored`) before calling `register()`.

---

## 3. Image Warping Numerical Guarantees (`prew/imaging.py`)

To prevent dark fringes at board edges and non-zero RGB ringing on transparent pixels during bicubic interpolation:
1. Input RGBA uint8 channels are promoted to `uint16` premultiplied headroom (`rgb_pm = round(rgb * alpha * 128 / 255)`, max `32640 < 65535`).
2. `cv2.warpPerspective` executes in 512-row horizontal bands (`INTER_CUBIC`, `BORDER_CONSTANT=0`) to bound peak RAM on 50+ MP flatbed scans.
3. Un-premultiplication writes into a zero-initialized buffer masked strictly by `(alpha_u8 > 0) & (alpha_f > 0)`.

---

## 4. Electrical Graph & ERC Rules (`prew/connectivity.py`)

- **Vertices**: Active `Node` records (`n<id>`) plus explicit dangling trace endpoints (`d<path_id>s` / `d<path_id>e`) carrying exact canvas `(x_px, y_px)` coordinates.
- **Edges**: Active `Path` segments (`kind="trace"`) and `ViaPair` links (`kind="via"`), both filtered by the requested `include: frozenset[Confidence]`. `Confidence.REJECTED` is excluded by default everywhere (including trace length totals) while remaining in SQLite for auditability.
- **ERC Checks**:
  - `NET_SHORT` (error / P0): Two or more distinct `net_id`s coexist in one connected component.
  - `NET_SPLIT` (warning / P1): One `net_id` appears in two or more disconnected components.
  - `SIDE_MISMATCH` (error / P1): A trace links a node on the opposite board side, or a via pair connects two nodes on the same side.
  - `DANGLING_PATH` (warning / P2): A trace lacks a snapped start or end node.
  - `UNCONFIRMED_LINK` (info / P2): Trace/via edge in an active island is not yet `CONFIRMED`.
