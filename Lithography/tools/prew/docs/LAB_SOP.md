# Standard Operating Procedure (Lab SOP)

This document defines the standardized reverse-engineering workflow for **Lab Leads**, **Bench Technicians**, and **Hardware Reverse Engineers** operating on PREW projects so findings remain reproducible, peer-reviewable, and unambiguous about what is confirmed vs. inferred.

---

## Evidence Grading Policy (Mandatory)

Every node, via pair, trace, and net carries an explicit confidence grade in `project.sqlite3`:

| Grade | Meaning | Allowed Sources | Sign-Off Status |
|---|---|---|---|
| **`confirmed`** | Physically verified electrical or mechanical fact. | Multimeter continuity/resistance beep, oscilloscope capture, IC datasheet pinout cross-checked with continuity. | **Sign-off ready** |
| **`likely`** | Strong optical evidence across uninterrupted copper or matched through-hole via pair. | Unobstructed top/bottom copper trace, high-score matched via pair (`cv-auto` ceiling). | Requires bench spot-check |
| **`possible`** | Plausible hypothesis passing under a package, silkscreen, or noisy glare. | Partially occluded trace, single-end CV trace, inferred pin function. | **Must be probed** |
| **`unknown`** | Placed landmark or unverified import not yet evaluated. | Initial pin placement, legacy JSON import. | Open work item |
| **`rejected`** | Disproven hypothesis (retained in SQLite for audit trail; excluded from active graph & exports). | Continuity check showed open circuit; false-positive CV via. | Closed (archived) |

> **Hard Rule:** Automated CV extraction (`prew auto-extract --import-to-db`) tags all records `evidence="cv-auto"` and **never** sets `CONFIRMED`. Only a human bench operator promotes records to `CONFIRMED` with logged `evidence` (e.g., `DMM 0.3Ω`, `datasheet Fig.4`).

---

## 1. Lab Lead Workflow

**Goal:** Monitor board completion, enforce registration accuracy, triage P0/P1 blockers, and publish reproducible deliverables.

1. **Daily Status Check:**
   ```bash
   python -m prew status <project_dir>
   ```
   Verify:
   - **Registration LOO max error** is acceptable for the board's finest pitch (target `< 2.0 px` for 0.5 mm QFP/QFN boards, `< 0.15 mm` physical).
   - **P0 Open Checks (`NET_SHORT`) == 0** before releasing any netlist downstream.
   - **P1 Open Checks (`NET_SPLIT`, `SIDE_MISMATCH`)** are assigned to a tech/engineer.

2. **Sign-Off & Publication Handoff:**
   ```bash
   python -m prew bench-pack <project_dir> --out ./release_<board>_revA
   ```
   Distribute:
   - `lab_dashboard.html` — self-contained interactive brief for team meetings & reviews.
   - `workbook.ods` — 7-sheet pinout & evidence ledger (`Overview`, `Pin Mapping`, `Netlist`, `Trace Definitions`, `Via Pairs`, `Validation & Checks`, `Registration`).
   - `board.net` / `board.cir` — EDA interchange for schematic capture in KiCad or parasitic SPICE checks.
   - `overlay_front.png` / `overlay_back.png` — annotated inspection plates for lab notebooks or papers.

3. **Confirmed-Only Release Check:**
   Run `python -m prew bench-pack <project_dir> --confirmed-only --out ./confirmed_only` to verify what subset of the schematic stands on 100% physically beep-tested evidence.

---

## 2. Bench Technician Workflow

**Goal:** Execute continuity checks efficiently without hunting through scattered notes or unindexed spreadsheets.

1. **Pull Your Action Queue:**
   ```bash
   python -m prew triage <project_dir> --markdown OPEN_CHECKS.md
   ```
   Or open `lab_dashboard.html` in any local browser and filter **Role = `Bench Tech`**.

2. **Execute Checks Strictly in Priority Order:**
   - **P0 (`NET_SHORT`)**: Probe the suggested `probe_pair` (`Pin A ↔ Pin B`) in resistance/continuity mode.
     - If **open (> 1 kΩ)**: one of the connecting traces or via pairs on that island is a false link — mark it `rejected` with evidence `"DMM open"`.
     - If **shorted (< 2 Ω)**: the two nets are physically one rail (or connected through a 0 Ω jumper/inductor) — merge nets or document the jumper in `notes`.
   - **P1 (`NET_SPLIT`)**: Beep-test the suggested closest node pair across disconnected islands.
     - If **continuous**: an internal layer or under-IC trace bridges them — add a trace or link node with `evidence="DMM continuity (inner layer)"`.
     - If **open**: one side was misassigned to the net — correct `net_id`.
   - **P2 (`UNCONFIRMED_VIA_PAIR` / `UNCONFIRMED_BRIDGE`)**: Probe front↔back via rings at the listed `(x_mm, y_mm)` coordinates. Promote verified links to `confirmed` with `evidence="DMM <1Ω"`.

3. **Record Provenance:**
   Never delete disproven traces/vias; set status to `rejected` and put the measurement reading in `evidence` so future technicians do not re-probe the same false lead.

---

## 3. Reverse Engineer Workflow

**Goal:** Build a geometrically accurate, cleanly attributed digital twin of the board.

1. **Image Capture Standards:**
   - Prefer flatbed scans (600–1200 DPI) or perpendicular macro photographs with diffused ring lighting to minimize specular glare on solder fillets.
   - Do **not** manually crop or stretch raw images before import; PREW preserves untouched originals in `<project>/images/`.

2. **Registration & Physical Scale:**
   - Run automated alignment first:
     ```bash
     python -m prew auto-align <project_dir> --mode keypoints   # or --mode vias
     ```
   - Inspect **LOO max error** and residuals. If satisfactory, re-run with `--apply`, or refine manually in the GUI (`Registration → Register back onto front…`) using **≥ 6 well-spread through-hole fiducials** spanning all four board quadrants.
   - Calibrate physical scale separately (`Registration → Set physical scale…`) against a known IC pin pitch (e.g., 10× 0.50 mm QFP pins = 5.00 mm) or precision ruler.

3. **Semi-Automated Extraction & Trace Cleanup:**
   - Run `python -m prew auto-extract <project_dir> --side both --import-to-db --overlay ./overlays` to seed candidate vias, pads, traces, and cross-side via pairs (`cv-auto`).
   - Use `auto_trace_from_seed` (Python API) or the interactive Qt Trace tool (`T`) to connect remaining pads/vias cleanly.
   - Use **Tools → Propagate nets (likely or better)** to fill unambiguous single-net islands without touching shorted or ambiguous regions.
   - Resolve `DANGLING_PATH` and `UNASSIGNED_ISLAND` items from `prew triage`, then export the **Lab Bench Pack** for Bench Tech continuity verification.
