# Open-Source Attributions, Ecosystem Survey & Bibliography

PREW is built as a local-first, auditable hardware reverse-engineering workbench. Every external open-source project and foundational algorithm whose concepts, workflows, or formats informed PREW is credited explicitly below. **No copyleft (GPL/AGPL) source code has been copied into PREW**; all algorithms in `prew/` are clean-room implementations over standard scientific Python libraries.

---

## 1. Open-Source PCB & Hardware Reverse-Engineering Projects

| Project | Maintainer / Org | License | Key Ideas & Capabilities Surveyed | How PREW Uses / Adapts / Improves |
|---|---|---|---|---|
| **[re:trace](https://github.com/ericrihm/retrace)** | `ericrihm` | MIT | Dual-space HSV+LAB soldermask-agnostic copper segmentation, Zhang-Suen skeletonization, BFS trace graph, Bayesian probe advisor, KiCad `.net` export, self-contained HTML assessment report. | Inspired PREW's CIELAB copper contrast pipeline (`prew/extraction.py`), prioritized Bench Tech probe-pair advisor (`build_bench_triage` in `prew/connectivity.py`), KiCad S-expression `.net` export, and zero-CDN offline HTML Lab Dashboard (`prew/export.py`). PREW extends this with explicit human evidence grading (`CONFIRMED` vs `cv-auto`) and persistent SQLite provenance. |
| **[PCB Tracer (`cm68/traces`)](https://github.com/cm68/traces)** | `cm68` | Open Source (Go/GTK3) | Multi-pass via-based RANSAC alignment, flood-fill auto-trace from individual seed vias with progressive threshold relaxation, union-find net reconciliation, KiCad & SPICE netlist export. | Inspired PREW's through-hole via-constellation RANSAC alignment (`auto_align_vias` in `prew/registration.py`), single-click seed flood-fill auto-trace (`auto_trace_from_seed` in `prew/extraction.py`), and SPICE `.cir` export (`export_spice_netlist` in `prew/export.py`). |
| **[PCB Reverse Engineering (`ShadowsKeep`)](https://github.com/ShadowsKeep/pcb-reverse-engineering)** | `ShadowsKeep` | Open Source (Python) | Objective cross-side via self-verification, copper island separation, and transparent documentation of optical limits vs. multimeter continuity checks. | Reinforced PREW's cross-side via matching residuals (`match_cross_side_vias`) and lab SOP policy that automated CV hypotheses are never auto-promoted to `CONFIRMED`. |
| **[DotNetlist](https://github.com/fjovine/DotNetlist)** | `fjovine` | Open Source | Connected copper pixel island extraction on aligned top/bottom PNGs stitched through drill/via holes into electrical nets. | Informed PREW's island-centric connectivity summary (`IslandSummary`, `extract_connectivity_summary`) and cross-side via stitching model. |
| **[PCBRE](https://github.com/pcbre/pcbre)** | `pcbre` | GPLv2-or-later | Integrated multi-layer PCB reverse engineering, projective alignment, CAD-style board modeling. | Architectural reference for multi-layer coordinate registration and separating physical geometry from logical netlists. |
| **[Degate](https://github.com/DegateCommunity/Degate)** | `DegateCommunity` | GPLv3 | Qt-based VLSI/chip reverse engineering, via matching, electrical rule checks (ERC), and connection inspector. | Architectural reference for Qt desktop inspection, ERC validation, and structured connection inspection. |
| **[PCB ReTrace (`dev-lab/pcb-retrace`)](https://github.com/dev-lab/pcb-retrace)** | Taras Greben (`dev-lab`) | Dual (AGPLv3 / Commercial) | Browser-based local-first workflow, OpenCV image stitching, KiCad `.net` and SPICE `.cir` netlist export. | Informed PREW's local-first no-cloud guarantee and dual KiCad/SPICE interchange formats. |
| **[PRISM](https://github.com/KamMalinski/PRISM)** | `KamMalinski` | Open Source (Python) | Guided top/bottom import, sampled/automatic soldermask color segmentation, interactive correction editor, KiCad validation. | Informed PREW's interactive human-in-the-loop correction workflow and explicit disclaimer against unverified schematic output. |

---

## 2. Core Open-Source Libraries Used

| Library | Role in PREW | License |
|---|---|---|
| **[NumPy](https://numpy.org/)** | Vectorized numerical linear algebra, homography conditioning, morphological/thinning arrays. | BSD-3-Clause |
| **[OpenCV (`opencv-python`)](https://opencv.org/)** | AKAZE/ORB feature matching, RANSAC & DLT homography, banded 16-bit premultiplied warping, CLAHE, Lab/HSV filtering, distance transform, contours, `approxPolyDP`. | Apache 2.0 |
| **[Pillow](https://python-pillow.org/)** | Lossless RGBA/16-bit image loading and PNG serialization. | MIT-CMU |
| **[NetworkX](https://networkx.org/)** | Multi-edge electrical connectivity graph, connected-component island analysis, ERC checks, GraphML export. | BSD-3-Clause |
| **[PySide6 / Qt](https://doc.qt.io/qtforpython-6/)** | Cross-platform desktop workbench GUI (optional for headless CLI automation). | LGPLv3 |
| **[pytest](https://docs.pytest.org/)** | Automated verification and headless offscreen GUI smoke testing. | MIT |

---

## 3. Foundational Academic & Algorithmic Citations

1. **Hartley, R. I. (1997).** *"In Defense of the Eight-Point Algorithm."* IEEE Transactions on Pattern Analysis and Machine Intelligence (TPAMI), 19(6), 580–593. Also Hartley & Zisserman (2004), *Multiple View Geometry in Computer Vision*, Cambridge University Press.  
   → Used in `prew/registration.py` for isotropic Hartley normalization, rank-8 DLT degeneracy checks, and projective cheirality verification.
2. **Fischler, M. A., & Bolles, R. C. (1981).** *"Random Sample Consensus: A Paradigm for Model Fitting with Applications to Image Analysis and Automated Cartography."* Communications of the ACM, 24(6), 381–395.  
   → Used in `prew/registration.py` (`auto_align_images`, `auto_align_vias`) for outlier-resistant front↔back registration prior to exact least-squares refinement.
3. **Lowe, D. G. (2004).** *"Distinctive Image Features from Scale-Invariant Keypoints."* International Journal of Computer Vision (IJCV), 60(2), 91–110.  
   → Ratio test used to reject ambiguous keypoint correspondences during automated alignment.
4. **Alcantarilla, P. F., Nuevo, J., & Bartoli, A. (2013).** *"Fast Explicit Diffusion for Accelerated Features in Nonlinear Scale Spaces (AKAZE)."* British Machine Vision Conference (BMVC).  
   → Primary patent-free nonlinear-scale-space feature detector in `auto_align_images`.
5. **Zhang, T. Y., & Suen, C. Y. (1984).** *"A Fast Parallel Algorithm for Thinning Digital Patterns."* Communications of the ACM, 27(3), 236–239.  
   → Vectorized topological skeletonization of copper trace masks in `prew/extraction.py`.
6. **Douglas, D. H., & Peucker, T. K. (1973).** *"Algorithms for the Reduction of the Number of Points Required to Represent a Digitized Line or its Caricature."* Cartographica, 10(2), 112–122.  
   → Polyline simplification of copper trace centerlines (`cv2.approxPolyDP`).
7. **Porter, T., & Duff, T. (1984).** *"Compositing Digital Images."* ACM SIGGRAPH Computer Graphics, 18(3), 253–259.  
   → Premultiplied-alpha bicubic warping with 16-bit headroom in `prew/imaging.py` to prevent dark border fringes and transparent-pixel ringing.
8. **OASIS OpenDocument Format (ODF 1.2) & OpenFormula Specification.**  
   → Pure-stdlib multi-sheet research pinout workbook generator in `prew/ods_export.py`.
