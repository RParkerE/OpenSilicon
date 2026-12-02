# PREW — PCB Reverse Engineering Workbench

**A local-first, evidence-graded hardware reverse-engineering workbench and headless lab automation suite for physical PCB analysis.**

PREW converts raw front/back board imagery and multimeter bench measurements into an auditable SQLite single source of truth, mathematically verified front↔back registrations, prioritized bench verification queues, KiCad/SPICE netlists, ODF 1.2 pinout workbooks, and self-contained HTML lab dashboards — with **zero cloud dependencies** and **zero hidden ML weights**.

---

## Quick Role Navigation

| Lab Role | Primary Questions Answered | Fast Entrypoint | SOP Reference |
|---|---|---|---|
| **Lab Lead / PI** | *How complete is the board? Are there P0 shorts or split nets? What is our alignment error (LOO px)?* | `python -m prew status <proj>` · `python -m prew bench-pack <proj> --out ./handoff` | [Lab SOP §1](docs/LAB_SOP.md#1-lab-lead-workflow) |
| **Bench Technician** | *Which exact pins/vias do I beep-test next, at what `(x, y)` mm coordinates, and how do I log evidence?* | `python -m prew triage <proj>` · Open `lab_dashboard.html` → **Open Checks Queue** | [Lab SOP §2](docs/LAB_SOP.md#2-bench-technician-workflow) |
| **Reverse Engineer** | *How do I auto-align front/back scans, extract vias & traces, resolve net splits, and export KiCad/SPICE/ODS?* | `python -m prew auto-align` · `python -m prew auto-extract` · `python main.py <proj>` | [Lab SOP §3](docs/LAB_SOP.md#3-reverse-engineer-workflow) |
| **Tool Developer** | *What is verified vs. open? Where do coordinate frames, ERC rules, and tests live?* | [Architecture Spec](docs/ARCHITECTURE.md) · [Open Issues & Roadmap](docs/OPEN_ISSUES.md) | [Attributions](ATTRIBUTIONS.md) |

---

## Core Capabilities & Lab Automation Suite

1. **Rigorous Projective Registration & Automated Alignment (`prew/registration.py`)**
   - **Exact DLT + Hartley Normalization**: Enforces rank-8 conditioning, normalized-space non-singularity, projective cheirality, and **Leave-One-Out (LOO)** held-out accuracy estimation (with explicit warnings when $n = 4$ or fiducials are clustered).
   - **Automated Alignment (`auto_align_images` & `auto_align_vias`)**: AKAZE/ORB + Lowe ratio + RANSAC keypoint alignment (auto-testing mirrored vs. un-mirrored back scans) AND through-hole **via-constellation RANSAC alignment** (works even when front/back silkscreen and components differ completely).
   - **Separated Physical Scale Calibration**: Pixel-space alignment is kept strictly orthogonal from isotropic `px/mm` calibration so perspective tilt never fabricates bogus millimetre scales.

2. **Computer Vision Feature Extraction & Seed Auto-Tracing (`prew/extraction.py`)**
   - **Single-Pass Extraction (`extract_board_features`)**: Morphological black-hat + 4-quadrant annular-ring via detection, CIELAB metallic pad detection, adaptive copper segmentation with pour suppression + vectorized Zhang-Suen skeletonization, and 1-to-1 cross-side via matching.
   - **Seed Flood-Fill Auto-Trace (`auto_trace_from_seed`)**: Single-coordinate CIELAB progressive-tolerance flood-fill + skeletonization for rapid semi-automated trace following.
   - **Strict Provenance**: Automated imports (`import_extraction_to_project`) are tagged `evidence="cv-auto"` and capped at `LIKELY`/`POSSIBLE` — never auto-promoted to `CONFIRMED`.

3. **Evidence-Graded Connectivity, ERC & Automated Bench Triage (`prew/connectivity.py`)**
   - Multi-edge NetworkX connectivity engine supporting instant slicing across `ANY_EVIDENCE`, `LIKELY_OR_BETTER`, and `CONFIRMED_ONLY` (retaining `REJECTED` records for auditability).
   - Electrical Rule Checks: `NET_SHORT`, `NET_SPLIT`, `SIDE_MISMATCH`, `DANGLING_PATH`, `UNCONFIRMED_LINK`.
   - **Automated Bench Triage & Probe Advisor (`build_bench_triage`)**: Ranks every unresolved check `P0`–`P3` with exact `(x, y)` coordinates and suggested multimeter probe pairs (`U1.5 ↔ CN1003.33`).

4. **Publication-Grade Exports & Interchange (`prew/export.py`, `prew/ods_export.py`, `prew/imaging.py`)**
   - **One-Command Lab Bench Pack (`prew bench-pack`)**: Emits `lab_dashboard.html` (offline searchable HTML brief), `workbook.ods` (7-sheet ODF 1.2 research pinout spreadsheet with live OpenFormula formulas), `board.net` (KiCad vE S-expression netlist), `board.cir` (SPICE parasitic trace skeleton), `project.json`, `connectivity.graphml`, `csv/`, `triage.json`, `LAB_TRIAGE.md`, `reports.txt`, and high-contrast `overlay_front.png` / `overlay_back.png`.

---

## Installation & Quick Start

```bash
# Core headless CV + CLI + test dependencies
pip install -e ".[dev]"

# Optional desktop Qt workbench GUI
pip install -e ".[gui,dev]"
```

### Headless CLI Automation Workflow

```bash
# 1. Check board completion KPIs and P0/P1 open issues
python -m prew status ./my_board

# 2. Print prioritized Bench Tech multimeter probe checklist
python -m prew triage ./my_board --markdown OPEN_CHECKS.md

# 3. Automatically align back photo onto front (dry run; add --apply to save)
python -m prew auto-align ./my_board --mode keypoints --apply
# Or align using through-hole vias when front/back silkscreens differ:
python -m prew auto-align ./my_board --mode vias --apply

# 4. Run automated CV via/pad/trace extraction + cross-side matching
python -m prew auto-extract ./my_board --side both --import-to-db --overlay ./overlays

# 5. Publish complete Lab Lead / Tech / Engineer handoff bundle
python -m prew bench-pack ./my_board --out ./bench_pack
```

### Interactive Desktop Workbench (Qt GUI)

```bash
python main.py                  # Open project picker
python main.py ./my_board       # Open a specific board project
# or via CLI:
python -m prew gui ./my_board
```

---

## Consolidated Repository Structure

Every core module owns one crisp domain boundary (eliminating fragmented micro-files):

```
prew/
├── pyproject.toml              # Package metadata, dependencies, `prew` CLI entrypoint, pytest config
├── main.py                     # Thin GUI launcher
├── README.md                   # Lab overview & quick start
├── ATTRIBUTIONS.md             # Open-source tool citations, licenses & academic bibliography
├── docs/
│   ├── LAB_SOP.md              # Standard Operating Procedure (Lab Lead / Bench Tech / Engineer)
│   ├── OPEN_ISSUES.md          # Verified state, known physical limits & prioritized roadmap
│   └── ARCHITECTURE.md         # Coordinate frames, homography math, schema & ERC specification
├── prew/
│   ├── __init__.py             # Public Python API facade
│   ├── __main__.py             # `python -m prew` entrypoint
│   ├── cli.py                  # Headless automation CLI (`status`, `triage`, `auto-align`, `auto-extract`, `bench-pack`, `gui`)
│   ├── models.py               # Domain dataclasses & evidence enums
│   ├── storage.py              # Consolidated SQLite v2 schema, migrations & CRUD Repository
│   ├── project.py              # Project folder lifecycle, image dedup, registration & annotation ops
│   ├── geometry.py             # Consolidated 2D canvas math, measurement, snapping & hit-testing
│   ├── registration.py         # Hartley DLT, LOO validation, scale framing & RANSAC auto-alignment
│   ├── imaging.py              # Lossless RGBA I/O, 16-bit premultiplied warp & lab overlay renderer
│   ├── extraction.py           # Via/pad/trace CV pipeline, seed flood-fill auto-trace & DB importer
│   ├── connectivity.py         # NetworkX graph, ERC validation, netlist summaries & Bench Triage Advisor
│   ├── export.py               # JSON/CSV/GraphML/KiCad/SPICE/HTML Dashboard/Bench Pack/reports/legacy import
│   ├── ods_export.py           # Pure-stdlib 7-sheet ODF 1.2 research pinout workbook writer
│   └── gui/                    # PySide6 desktop workbench (layers, tracing, registration & scale dialogs)
└── tests/                      # Automated unit, CV, CLI, export & offscreen GUI verification suite
```

---

## Running Verification Tests

```bash
QT_QPA_PLATFORM=offscreen pytest -v
```

All registration, warping, CV extraction, triage, EDA export, ODS conformance, CLI automation, and headless GUI workflows are covered by automated regression tests.

---

## Credits & Licensing

See **[ATTRIBUTIONS.md](ATTRIBUTIONS.md)** for full credit to open-source PCB reverse-engineering projects (`re:trace`, `cm68/traces`, `ShadowsKeep/pcb-reverse-engineering`, `DotNetlist`, `PCBRE`, `Degate`, `PCB ReTrace`, `PRISM`) and foundational computer-vision literature.
