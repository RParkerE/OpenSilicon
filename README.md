# OpenSilicon

[![License: GPL v3](https://img.shields.io/badge/License-GPLv3-blue.svg)](https://www.gnu.org/licenses/gpl-3.0)
[![Status: Alpha](https://img.shields.io/badge/Status-Alpha-orange.svg)](#3-project-status)
[![Help Wanted](https://img.shields.io/badge/Help-Wanted-brightgreen)](#7-help-wanted)
[![Contributing](https://img.shields.io/badge/Contributors-Welcome-brightgreen)](CONTRIBUTING.md)

**An open-source, hobbyist-scale semiconductor fabrication laboratory: direct-write lithography, computational metrology, and supporting process equipment, documented to a reproducible standard.**

> **Safety.** This project involves a 405 nm laser, temperatures above 1000 °C, high voltage, vacuum systems, and hazardous chemicals. Read [§7 Safety](#7-safety) before building or operating anything.

---

## Abstract

OpenSilicon develops the equipment and process knowledge required to pattern and process silicon wafers in a home laboratory. The long-term objective is an integrated circuit at roughly the Intel 8080/Intel 386/Pentium P54C technology levels, with **500 nm to 750 nm feature sizes**, fabricated entirely with open, home-built equipment.

The core technical approach is a maskless 405 nm direct-write lithography platform built around a repurposed Blu-ray optical pickup unit (OPU). OPU voice coils, a feedback/alignment photodiode, and a 3-axis stage together align the objective lens to the wafer for direct writing. A Fourier ptychographic microscopy (FPM) research track explores low-cost validation tools and techniques alongside fabrication. Supporting equipment covers spin coating, thermal oxidation, and physical vapor deposition (PVD). Designs, firmware, process recipes, and characterization data are published under GPLv3.

This is a research and education project. It is not a production process, and no device-level result is claimed yet.

## Contents

1. [Motivation and Scope](#1-motivation-and-scope)
2. [Process Architecture](#2-process-architecture)
3. [Project Status](#3-project-status)
4. [Subsystems](#4-subsystems)
5. [Performance Targets](#5-performance-targets)
6. [Help Wanted](#6-help-wanted)
7. [Safety](#7-safety)
8. [Repository Structure](#8-repository-structure)
9. [Getting Started](#9-getting-started)
10. [Evidence and Data Conventions](#10-evidence-and-data-conventions)
11. [License](#11-license) · [Citation](#12-citation) · [Contact](#13-contact)

---

## 1. Motivation and Scope

Access to semiconductor fabrication is still largely gated by high capital costs and institutional infrastructure. OpenSilicon asks how far a small lab, fully documented, low-cost process chain can be pushed using accessible tools and materials.

The project grows out of a long-standing interest in circuits and fabrication, from breadboards to FPGAs, formalized by an electrical and computer engineering degree with a minor in nanotechnology. Encountering Sam Zeloof’s work provided the concrete inspiration to try building these tools myself.

The broader aim is to document the process thoroughly enough that hobbyists and small research groups can learn from it, contribute to it, and lower the barrier to hands on semiconductor experimentation.

**Objective:** a functional IC at the 500–750 nm node (AIntel 8080/Intel 386/Pentium P54C technology levels) on 2-inch (50.8 mm) silicon wafers.

**Staged scope**

| Stage | Capability |
|---|---|
| Alpha | Arbitrary feature size of 5 µm with a local alignment error of 1 µm: spin coat, expose, develop, inspect, one pattern-transfer step |
| Beta | 1 µm (500 nm stretch goal) arbitrary feature size with a local alignment error of 500 nm (250nm stretch goal); two-layer alignment with measured overlay |
| Device | Electrical test structures (MOS capacitor, transistor, inverter, ring oscillator) |
| Integration | Small logic, then Intel 8080/Intel 386/Pentium P54C complexity (tens of thousands of transistors) |

**Known gaps between Alpha and Device level.** A working CMOS or NMOS flow additionally requires doping (diffusion or implant), pattern-transfer etching, a gate stack, contact/metal formation, overlay at roughly one-third of the minimum feature or tighter, and electrical probing. These modules are **not yet scoped** ([§4.6](#46-unscoped-modules)). A metal-gate process using PVD aluminum is the likely first path because it avoids polysilicon deposition.

**Primary risk:** defect density. Yield at home-lab cleanliness for a 10⁴-transistor-class circuit is unlikely; intermediate test structures are the realistic near-term deliverable.

**Out of scope:** production throughput, industrial process control, sub-500 nm nodes.

## 2. Process Architecture

Modules with a subsystem in this repository are listed in [§3](#3-project-status). Cleaning, baking, development, etching, and doping are **not yet scoped** and are open for contribution ([§6](#6-help-wanted)).

## 3. Project Status

**Overall stage: Alpha. Active development: direct-write lithography (primary track) and a metrology research track.**

Maturity scale: **S0** concept · **S1** design · **S2** build · **S3** characterization · **S4** validated against a stated target.

| Subsystem | Maturity | Status | Active work |
|---|---|---|---|
| Spin coater | **Prototype complete** | Full assembly and firmware complete | Two open enhancements ([§4.1](#41-spin-coater--prototype-complete)) |
| Direct-write lithography platform (405 nm optics, voice-coil + photodiode alignment, 3-axis stage) | **S1–S2** | Stage design finalized. **Laser-control firmware not started; no OPU control confirmed** | Reverse engineering the UJ-240 and KEM-410 pickups; stage verification |
| Metrology (FPM / R-FPM), research track | **S3** | Working prototype; exploratory, not yet validated against a reference | Characterization |
| Oxidation furnace | **S1–S2** | Initial build phase | — |
| PVD deposition | **S1–S2** | Initial build phase | — |

No end-to-end process run (blank wafer → patterned, inspected layer) has been completed. That is the Alpha exit criterion ([§6](#6-roadmap)).

## 4. Subsystems

### 4.1 Spin Coater — prototype complete

ESP32-based photoresist spin coater. FreeRTOS firmware is structured as domain types, hardware-abstraction interfaces, controllers, services, and an application layer, with a process orchestrator for recipe execution.

- **Status:** hardware and firmware assembly complete.
- **Open enhancements:** WebSocket connectivity reliability; resist fill (dispense) method.
- **Pending characterization:** spin curve (thickness vs. speed/time) and uniformity.

Files: `SpinCoater/HARDWARE`, `SpinCoater/FIRMWARE`.

### 4.2 Direct-Write Lithography (405 nm) — active

A maskless writer: a focused 405 nm spot from a repurposed Blu-ray OPU. The whole platform is the alignment system: OPU voice coils, a feedback/alignment photodiode, and a 3-axis stage together position and align the objective lens relative to a resist-coated wafer.

**Optical engine**

- OPUs currently under investigation: **Panasonic UJ-240** and **Sony KEM-410 family**. The goal for each is controlled, measured 405 nm emission, then focus and tracking control.
- Blu-ray-class objective, nominal NA 0.85 (BD format; verify per unit).
- Theoretical diffraction-limited spot FWHM ≈ 0.51 λ/NA ≈ 240 nm. **No measured spot size has been reported yet.**
- **Laser-control firmware: not started. No laser control is confirmed on any OPU.** Planned architecture: Teensy 4.1 controller, constant-current laser driver, MOSFET gating, microcontroller pulse timing.
- Pin mapping and control reverse engineering are tracked in a structured evidence ledger ([§11](#11-evidence-and-data-conventions)). Files: `Lithography/OPU.md`, `Lithography/UJ240`.

**Positioning (OSI-Stage-001)**

- 3-axis stage, MGN12H linear rails, T8 leadscrews (2 mm pitch), NEMA 17 steppers with TMC2209 drivers
- Fine positioning: OPU voice-coil actuators (focus and tracking)
- Alignment feedback: photodiode closing the lens-alignment loop 
- Carriage sized for a 2-inch wafer
- Target: micron to sub-micron repeatability, accuracy, and control

**Open problems**

- Laser-control firmware and OPU control
- Calibrated optical power at the objective; spot-profile measurement; dose repeatability
- Voice-coil travel range, linearity, and position sensing: the coarse stage must settle within the actuator's range
- Sub-micron stage verification
- Focus tracking across wafer bow
- Overlay at roughly one-third of minimum feature or tighter for multi-layer work

### 4.3 Metrology: FPM / R-FPM — research track

**Exploratory. Do not place weight or trust on FPM results until they are cross-validated against a reference measurement.** The motivation is cost: lowering the barrier for hobbyist fabrication *and* for the validation tools and techniques that fabrication depends on.

Fourier ptychographic microscopy reconstructs a high-resolution, wide-field complex image from a sequence of low-NA images under angle-varied LED illumination. The reflective variant (R-FPM) targets opaque substrates such as silicon wafers.

- **Status:** working prototype, under characterization, not yet validated against a reference.
- **Question under study:** can a low-cost FPM/R-FPM measure linewidth, defects, and marks on resist and wafer surfaces well enough to be useful?
- **Pending:** resolution on calibration targets, repeatability, and reconstruction accuracy against a reference instrument.
- **Process decisions** rely on reference methods (e.g., calibrated optical microscopy, SEM access via collaborators) until FPM is validated.

Files: `Metrology/FPM`.

### 4.4 Oxidation Furnace — initial build

Thermal oxidation furnace for SiO₂ growth. Operating temperatures up to 1000 °C or more. See [§7](#7-safety).

### 4.5 PVD Deposition — initial build

Physical vapor deposition for thin metal and dielectric films: masking layers, lift-off, and (for a metal-gate flow) gate and interconnect metal.

### 4.6 Unscoped Modules

Required for a complete flow, none yet defined:

- Wafer cleaning
- Resist selection
- Etching
- Doping (diffusion or implant | alternative: buy pre-doped wafers)
- Electrical probing and test

## 5. Performance Targets

Targets are engineering goals, not results. A measured value appears only when a documented measurement exists.

| Parameter | Alpha target | Beta target | Measured |
|---|---|---|---|
| Minimum written feature | ≤ 1 µm | 500–750 nm | Not yet reported |
| Optical spot FWHM at wafer | — | — | Theory ≈ 240 nm; not measured |
| Stage repeatability | ≤ 1 µm | sub-µm | Not yet reported |
| Layer-to-layer overlay | Not targeted | ≲ ⅓ of minimum feature (≈ 170–250 nm) | Not yet reported |
| Writable area | 2-inch (50.8 mm) wafer | same | — |
| FPM / R-FPM resolution | Quantified on a calibration target | — | Not yet reported |
| Resist thickness uniformity | Characterized | — | Not yet reported |


## 6. Help Wanted

Contributions are welcome at every level. Open an issue or discussion before starting major work. Scoped tasks are tracked with the `help-wanted` and `good-first-issue` labels.

| Area | Need | Useful skills |
|---|---|---|
| **Sub-µm stage metrology** | Low-cost method to verify positioning below 1 µm (capacitive, interferometric, or optical-encoder) | Metrology, instrumentation |
| **Optical characterization** | Calibrated 405 nm power measurement at the objective; spot profiling (knife-edge or scanning) | Optics, photodiode electronics |
| **OPU control** | Pin mapping, laser-driver, focus, and tracking control for UJ-240 and KEM-410 pickups | Embedded systems, reverse engineering |
| **Voice-coil positioning** | Fine-positioning controller, photodiode feedback/alignment loop, range characterization | Control systems, sensors |
| **Firmware** | **Laser-control firmware (from scratch)**, motion control, pattern-to-stage path generation, dose scheduling (Teensy 4.1) | C/C++, real-time control |
| **FPM / R-FPM** | Reconstruction, LED calibration, aberration recovery, **cross-validation against reference instruments** | Computational imaging |
| **Spin coater** | WebSocket reliability; resist dispense method | Embedded, mechanical |
| **Documentation** | Build guides, SOPs, reproducing and reporting results | Technical writing |

**Replication reports are as valuable as new designs.** If you build or test any subsystem, report what you measured, including negative results.

### How to contribute

1. Read this document and the subsystem documentation.
2. Check [open issues](../../issues) and [discussions](../../discussions).
3. Open an issue or discussion describing your proposed work before starting anything substantial.
4. Submit a pull request with source files, measurement data where applicable, and documentation.

See [CONTRIBUTING.md](CONTRIBUTING.md).

## 7. Safety

**This project involves significant hazards. You are responsible for identifying and mitigating them.**

| Hazard | Where | Minimum controls |
|---|---|---|
| **405 nm laser** (retinal damage possible at power levels that look dim) | Lithography | Eyewear rated for every wavelength present; objective aimed at a non-reflective beam stop during bring-up; **laser always current-limited**, never a voltage source across the diode; power down before moving probes |
| **High temperature (1000 °C+)** | Oxidation furnace | Rated tube and insulation, over-temperature cutoff independent of the controller, never unattended |
| **High voltage / mains** | Power supplies, furnace, PVD | Isolation, enclosures, fusing, lockout before servicing |
| **Vacuum** | PVD | Rated chamber, implosion shielding, pressure relief |
| **Chemicals** | Resist, solvents, developers, cleaning | SDS for each chemical, ventilation, gloves and eye protection, waste disposal per local rules |
| **ESD** | OPU and laser diode handling | ESD strap and workstation; laser diodes are ESD-sensitive |
| **UV exposure** | Lithography, metrology | Enclosures and shields; UV-rated eyewear |


## 8. Repository Structure

```
.
├── CONTRIBUTING.md
├── LICENSE
├── get-platformio.py      # PlatformIO bootstrap for firmware builds
├── Lithography/
│   ├── OPU.md             # OPU notes and control status
│   ├── UJ240/             # Panasonic UJ-240 work
│   └── tools/             # Lithography support tools
├── Metrology/
│   └── FPM/               # Fourier ptychographic microscope
└── SpinCoater/
    ├── HARDWARE/
    └── FIRMWARE/
```


## 9. Getting Started

**Prerequisites**

- Electronics and mechanical assembly experience
- Working knowledge of the hazards in [§7](#7-safety)
- Python and a C/C++ microcontroller toolchain
- 3D printer access (optional, for custom parts)

**Build formats**

- CAD: STEP and STL
- Firmware: open-source microcontroller code (ESP32, Teensy 4.1), built with PlatformIO
- Software: Python and standard open tooling. No proprietary software is required.

**Recommended path:** start with the spin coater or the metrology prototype. Both carry lower hazard than the furnace or the lithography laser. Report issues as you go.

## 10. Evidence and Data Conventions

- **Measurements are immutable.** Raw data is committed as recorded; corrections are new entries, not edits.
- **Certainty vocabulary** for reverse-engineered or inferred facts: `CONFIRMED` (directly measured and repeatable), `PROBABLE`, `PLAUSIBLE`, `HYPOTHESIS`, `UNKNOWN`. Claims without a measurement are never `CONFIRMED`.
- **Lithography control framework:** wavelength (only 405 nm emits), dose (power set, limited, repeatable), focus (spot held), place (spot moved on a specified path). Each loop is closed and measured before the next is attempted.
- **Targets vs. results** are kept separate ([§5](#5-performance-targets)).

## 11. License

All project content is licensed under the **GNU General Public License v3**: software, firmware, hardware designs (CAD, schematics, BOMs), and text and documentation. See [LICENSE](LICENSE). Derivative works must be released under GPLv3, with source provided, the license included, and significant changes stated.

## 12. Citation

```bibtex
@misc{opensilicon,
  title  = {OpenSilicon: Open-Source Semiconductor Fabrication for the Home Laboratory},
  author = {Ellwanger, Parker and contributors},
  year   = {2026},
  url    = {https://github.com/RParkerE/OpenSilicon}
}
```

<!-- TODO: add Related Work / References (prior OPU-based direct-write lithography papers). -->

## 13. Contact

- **Discussions:** [questions and ideas](../../discussions)
- **Issues:** [bugs, requests, replication reports](../../issues/new)

## Acknowledgments

OpenSilicon builds on research and contributions from the open-source hardware community and makers exploring accessible semiconductor fabrication.

## Disclaimer

Use of OpenSilicon designs and instructions is at your own risk. The authors assume no liability for injury, property damage, or other consequences arising from assembly, operation, or misuse of equipment built from these designs.
