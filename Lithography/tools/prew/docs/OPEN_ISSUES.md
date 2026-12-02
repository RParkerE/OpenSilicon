# Open Issues, Verified Capabilities & Research Roadmap

This tracker keeps **what is verified and operational**, **known physical/algorithmic limits**, and **open engineering work items** in one canonical place so leads and contributors can pick up tasks immediately.

---

## 1. Verified & Operational Baseline

All items below are implemented, documented, and verified by the automated test suite (`pytest -v`):

- **Persistence & Project Lifecycle (`prew/storage.py`, `prew/project.py`)**: SQLite v2 schema with `PRAGMA foreign_keys=ON`, transactional CRUD, image SHA-256 deduplication, legacy v1 migration, and revision-tracked derived image cache invalidation.
- **Projective Registration (`prew/registration.py`)**: Hartley-normalized rank-8 DLT homography, projective cheirality checks, Leave-One-Out (LOO) error reporting, separated isotropic `px/mm` calibration, plus automated **AKAZE/ORB + RANSAC** (`auto_align_images`) and **Via-Constellation + RANSAC** (`auto_align_vias`) registration.
- **Image Warping & Lab Overlays (`prew/imaging.py`)**: 16-bit premultiplied-alpha banded bicubic warp (zero dark border fringe, zero transparent RGB ringing), 16-bit grayscale rescaling, and RGBA inspection overlay renderer with hardware node symbols, ERC flags, and auto-scaled `mm`/`px` scale bars.
- **CV Feature Extraction (`prew/extraction.py`)**: Morphological black-hat + 4-quadrant annular-ring via detector, CIELAB metallic pad detector, pour-suppressed Zhang-Suen copper trace skeletonizer, greedy 1-to-1 cross-side via matcher, seed-guided Lab flood-fill auto-trace (`auto_trace_from_seed`), and `cv-auto` DB importer.
- **Connectivity, ERC & Bench Triage (`prew/connectivity.py`)**: Evidence-filtered NetworkX graph (`ANY_EVIDENCE`, `LIKELY_OR_BETTER`, `CONFIRMED_ONLY`), ERC checks (`NET_SHORT`, `NET_SPLIT`, `SIDE_MISMATCH`, `DANGLING_PATH`, `UNCONFIRMED_LINK`), netlist/island summaries, and prioritized `P0`–`P3` Bench Triage & Probe Advisor (`build_bench_triage`).
- **EDA & Lab Exports (`prew/export.py`, `prew/ods_export.py`, `prew/cli.py`)**: JSON, CSV, GraphML, KiCad `.net` (vE), SPICE `.cir`, 7-sheet ODF 1.2 `.ods` workbook with live OpenFormula formulas, offline single-file HTML Lab Dashboard, and one-command `bench-pack` CLI.
- **Workflow-Guided Desktop Workbench (`prew/gui/`)**: 5-step top workflow bar (`Images → Align & Scale → Side → Bench Checks → Publish Pack`), explicitly separated `Manual Trace` vs. `Auto Tools` tabs, single-click `Auto-Trace [A]` tool on the canvas, rapid auto-increment pin/via labeling, one-click Auto-Find (Keypoints / Vias) inside `RegistrationDialog`, clickable `Bench Checks` dock that jumps directly to probe coordinates, and 1-click `✓ Confirm / ? Possible / ✗ Reject` verdict buttons in the `Inspector`.

---

## 2. Known Physical & Algorithmic Limitations (Honest Scope)

1. **Surface Optical Visibility Only**: Visible-light photos cannot observe buried inner copper layers (layers 2..N-1 in 4+ layer PCBs) or traces routed completely underneath BGA/QFN packages. PREW flags resulting `NET_SPLIT` and `DANGLING_PATH` checks for multimeter continuity or X-ray/delayering workflows.
2. **Flat-Board Homography Assumption**: A single 3×3 homography corrects perspective tilt and flat-plane rotation/scale, **not** radial camera lens distortion or non-rigid panorama stitching warps. For wide-angle phone photos, pre-undistort using camera calibration or use a flatbed scanner.
3. **Glare & Dense Silkscreen Noise**: Automated trace extraction (`extract_board_features`) typically recovers 40–70% of unobstructed outer-layer traces cleanly and may fragment traces crossing white silkscreen or specular solder glare. Human review and multimeter confirmation remain mandatory per [LAB_SOP.md](LAB_SOP.md).
4. **No Automated IC Package OCR Yet**: Component part-number markings and datasheet pinouts are currently entered via RefDes labels (e.g., `U1.1`, `CN1003.33`) rather than optical character recognition.

---

## 3. Active Open Issues & Engineering Roadmap

### Priority P1 — High-Impact Lab Automation

| ID | Area | Issue / Feature | Acceptance Criteria | Suggested Owner |
|---|---|---|---|---|
| **ISS-03** | Vision | **Multi-layer / inner-layer image stack support (4+ layer delayered scans)** | Extend `Side` / layer registry to support arbitrary ordered layers (`L1_TOP`, `L2_GND`, `L3_PWR`, `L4_BOT`) and blind/buried via spans while maintaining backward compatibility with schema v2 (`front`/`back`). | Core Architect |
| **ISS-04** | Vision | **Interactive soldermask color sampler & per-board CV profile** | Allow sampling 3–5 soldermask pixels and 3–5 copper pixels (like `PRISM` / `cm68/traces`) to persist a per-project `ExtractionConfig` JSON profile in `project.sqlite3` for red/blue/black/white PCBs. | CV Engineer |

### Priority P2 — Productivity & EDA Fidelity

| ID | Area | Issue / Feature | Acceptance Criteria | Suggested Owner |
|---|---|---|---|---|
| **ISS-05** | Export | **KiCad `.kicad_pcb` positional board export** | Export footprints/pads, drilled vias, and routed F.Cu/B.Cu tracks at calibrated `(x_mm, y_mm)` coordinates so the physical layout opens directly in KiCad PCBnew (inspired by `re:trace` and `cm68/traces`). | EDA Engineer |
| **ISS-06** | Vision | **Optional IC marking OCR & local footprint pin-array generator** | Add optional (soft-dependency) Tesseract/PaddleOCR chip-crop helper + parametric DIP/SOIC/QFP/header pin-grid placer in GUI to eliminate tedious one-by-one pin clicking. | Automation Engineer |
| **ISS-08** | Imaging | **Optional checkerboard camera lens undistortion pre-pass** | CLI helper `prew undistort` applying OpenCV camera intrinsics `(K, dist)` prior to import to remove barrel distortion on phone-camera captures. | Imaging Engineer |

### Priority P3 — Long-Term Research Extensions

| ID | Area | Issue / Feature | Acceptance Criteria | Suggested Owner |
|---|---|---|---|---|
| **ISS-09** | Connectivity | **Differential-pair & bus-group inference (SPI/I2C/UART/JTAG heuristics)** | Flag parallel constant-gap trace pairs and shared bus pull-up topologies as advisory annotations in `lab_dashboard.html`. | Hardware Researcher |
| **ISS-10** | Bench Hardware | **Serial/USB multimeter continuity logger bridge** | Optional CLI listener ingesting live DMM continuity beeps (SCPI / sigrok-cli) directly into open `CHK-*` rows to auto-promote verified links to `confirmed`. | Lab Automation Tech |
