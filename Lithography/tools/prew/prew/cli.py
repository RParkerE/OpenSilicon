"""Headless lab automation CLI for PREW (`python -m prew <command>`)."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
from typing import Sequence

from . import connectivity as C
from . import export as E
from . import extraction as X
from . import imaging
from . import registration as R
from .models import ANY_EVIDENCE, CONFIRMED_ONLY, Side
from .project import Project


def _include_set(confirmed_only: bool):
    return CONFIRMED_ONLY if confirmed_only else ANY_EVIDENCE


def _cmd_status(args: argparse.Namespace) -> int:
    proj = Project.open(args.project)
    try:
        triage = C.build_bench_triage(proj.repo, include=_include_set(args.confirmed_only))
        if args.json:
            print(json.dumps(triage.to_dict()["metrics"], indent=2))
            return 0
        m = triage.metrics
        print(f"Project:       {triage.project_name}")
        print(f"Location:      {proj.root}")
        reg_txt = m.registration_method or "NOT REGISTERED"
        if m.registration_rms_px is not None:
            reg_txt += f" (RMS {m.registration_rms_px:.3f} px, max {m.registration_max_px:.3f} px)"
        print(f"Registration:  {reg_txt}")
        scale_txt = f"{m.pixels_per_mm:.3f} px/mm" if m.has_scale and m.pixels_per_mm else "Uncalibrated"
        print(f"Scale:         {scale_txt}")
        print(f"Nodes:         {m.confirmed_nodes}/{m.total_nodes - m.rejected_nodes} confirmed "
              f"({m.node_confirmation_pct:.1f}%, {m.rejected_nodes} rejected)")
        copper = f"{m.trace_length_mm:.2f} mm ({m.trace_length_px:.0f} px)" if m.trace_length_mm is not None else f"{m.trace_length_px:.0f} px"
        print(f"Traces:        {m.total_paths} active ({m.confirmed_paths} confirmed, {m.dangling_paths} dangling) · {copper}")
        print(f"Nets:          {m.clean_nets}/{m.total_nets} clean "
              f"({m.shorted_nets} shorted, {m.split_nets} split, {m.unassigned_islands} unassigned islands)")
        print(f"Via Pairs:     {m.confirmed_via_pairs}/{m.via_pair_count} confirmed")
        print(f"Open Checks:   {m.total_open_checks} total "
              f"[P0={m.open_p0}, P1={m.open_p1}, P2={m.open_p2}, P3={m.open_p3}]")
        return 0
    finally:
        proj.close()


def _cmd_triage(args: argparse.Namespace) -> int:
    proj = Project.open(args.project)
    try:
        triage = C.build_bench_triage(proj.repo, include=_include_set(args.confirmed_only))
        if args.markdown:
            Path(args.markdown).write_text(triage.format_markdown(), encoding="utf-8")
        if args.json:
            print(json.dumps(triage.to_dict(), indent=2))
            return 0
        print(triage.format_markdown())
        return 0
    finally:
        proj.close()


def _cmd_auto_align(args: argparse.Namespace) -> int:
    proj = Project.open(args.project)
    try:
        front_rec = proj.primary_image(Side.FRONT)
        back_rec = proj.primary_image(Side.BACK)
        if front_rec is None or back_rec is None:
            print("Error: both front and back images must be imported before alignment.", file=sys.stderr)
            return 2

        front_rgba = imaging.load_rgba(proj.image_path(front_rec))
        back_rgba = imaging.load_rgba(proj.image_path(back_rec))
        mirror: bool | None = None
        if args.mirror:
            mirror = True
        elif args.no_mirror:
            mirror = False

        if args.mode == "vias":
            cfg = X.ExtractionConfig()
            f_vias = [(v.x_px, v.y_px) for v in X.detect_vias(front_rgba, Side.FRONT, cfg)]
            b_vias = [(v.x_px, v.y_px) for v in X.detect_vias(back_rgba, Side.BACK, cfg)]
            report = R.auto_align_vias(
                f_vias, b_vias,
                (front_rec.width, front_rec.height),
                (back_rec.width, back_rec.height),
                mirror_back=True if mirror is None else mirror,
                ransac_reproj_px=args.reproj_px,
                max_control_points=args.max_points,
            )
        else:
            report = R.auto_align_images(
                front_rgba, back_rgba,
                mirror_back=mirror,
                ransac_reproj_px=args.reproj_px,
                max_control_points=args.max_points,
            )

        fit = report.result.fit
        loo_max = (
            float(fit.loo_px[~(fit.loo_px != fit.loo_px)].max())
            if fit.loo_px is not None and any(x == x for x in fit.loo_px)
            else None
        )
        print(f"Method:          {report.method} (mirror_back={report.mirror_back})")
        print(f"Matches/Inliers: {report.raw_matches} raw -> {report.inlier_count} RANSAC inliers "
              f"-> {len(report.control_points)} spread CPs")
        print(f"Residual RMS:    {fit.rms_px:.3f} px (max {fit.max_px:.3f} px)")
        if loo_max is not None:
            print(f"LOO max error:   {loo_max:.3f} px")
        for w in report.result.warnings:
            print(f"  [note] {w}")

        if args.apply:
            proj.repo.replace_control_points(report.control_points)
            proj.apply_registration(report.result.registration)
            print("Applied registration and saved control points to project.sqlite3.")
        else:
            print("Dry run complete (pass --apply to write control points & registration to project).")
        return 0
    finally:
        proj.close()


def _cmd_auto_extract(args: argparse.Namespace) -> int:
    proj = Project.open(args.project)
    try:
        reg = proj.repo.get_registration()
        ppmm = reg.pixels_per_mm if reg and reg.has_mm else None
        cfg = X.ExtractionConfig()

        sides = [Side.FRONT, Side.BACK] if args.side == "both" else [Side(args.side)]
        results: dict[Side, X.ExtractionResult] = {}

        for side in sides:
            rec = proj.primary_image(side)
            if rec is None:
                continue
            img_path = proj.aligned_path(rec)
            if not img_path.is_file():
                continue
            rgba = imaging.load_rgba(img_path)
            res = X.extract_board_features(rgba, side=side, config=cfg, pixels_per_mm=ppmm, registration=reg)
            results[side] = res
            print(f"[{side.value:5}] vias={len(res.vias)}  pads={len(res.pads)}  traces={len(res.traces)}")

        matches: list[X.ViaMatch] = []
        if Side.FRONT in results and Side.BACK in results:
            matches = X.match_cross_side_vias(
                results[Side.FRONT].vias, results[Side.BACK].vias,
                max_offset_px=cfg.via_match_max_offset_px, pixels_per_mm=ppmm,
            )
            print(f"[cross] matched via pairs={len(matches)}")

        if args.json:
            payload = {
                side.value: res.to_dict() for side, res in results.items()
            }
            payload["via_matches"] = [
                {
                    "front": m.front.label, "back": m.back.label,
                    "dx_px": m.dx_px, "dy_px": m.dy_px,
                    "offset_px": m.offset.px, "offset_mm": m.offset.mm,
                }
                for m in matches
            ]
            Path(args.json).write_text(json.dumps(payload, indent=2), encoding="utf-8")
            print(f"Wrote extraction JSON: {args.json}")

        if args.import_to_db:
            imported = X.import_extraction_to_project(
                proj,
                front=results.get(Side.FRONT),
                back=results.get(Side.BACK),
                via_matches=matches,
            )
            print(f"Imported to project DB (tagged cv-auto): {imported}")

        if args.overlay:
            ov_dir = Path(args.overlay)
            ov_dir.mkdir(parents=True, exist_ok=True)
            all_nodes = proj.repo.nodes()
            all_paths = proj.repo.paths()
            all_vias = proj.repo.via_pairs()
            all_nets = proj.repo.nets()
            for side in results:
                rec = proj.primary_image(side)
                if rec is None:
                    continue
                img_path = proj.aligned_path(rec)
                if not img_path.is_file():
                    continue
                base = imaging.load_rgba(img_path)
                ov = imaging.render_inspection_overlay(
                    base,
                    nodes=all_nodes,
                    paths=all_paths,
                    via_pairs=all_vias,
                    nets=all_nets,
                    extraction=results[side],
                    via_matches=matches,
                    registration=reg,
                    active_side=side,
                )
                out_png = ov_dir / f"overlay_{side.value}.png"
                imaging.save_rgba(ov, out_png)
                print(f"Wrote overlay: {out_png}")

        return 0
    finally:
        proj.close()


def _cmd_bench_pack(args: argparse.Namespace) -> int:
    proj = Project.open(args.project)
    try:
        written = E.export_bench_pack(
            proj,
            Path(args.out),
            include=_include_set(args.confirmed_only),
            render_overlays=not args.no_overlays,
        )
        print(f"Published lab bench pack to: {Path(args.out).resolve()}")
        for key, path in sorted(written.items()):
            print(f"  {key:18} -> {path}")
        return 0
    finally:
        proj.close()


def _cmd_gui(args: argparse.Namespace) -> int:
    from PySide6.QtGui import QImageReader
    from PySide6.QtWidgets import QApplication
    from .gui.main_window import MainWindow

    argv = ["prew"] + ([args.project] if args.project else [])
    app = QApplication(argv)
    QImageReader.setAllocationLimit(0)
    win = MainWindow()
    win.show()
    if args.project:
        win.open_project(Path(args.project))
    return int(app.exec())


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog="prew",
        description="PREW — PCB Reverse Engineering Workbench (Lab Automation CLI & GUI)",
    )
    sub = p.add_subparsers(dest="command", required=True)

    sp = sub.add_parser("status", help="Show lab-lead progress KPIs and open check counts.")
    sp.add_argument("project", help="Path to PREW project folder or project.sqlite3.")
    sp.add_argument("--confirmed-only", action="store_true", help="Restrict analysis to confirmed evidence.")
    sp.add_argument("--json", action="store_true", help="Emit JSON metrics.")
    sp.set_defaults(func=_cmd_status)

    sp = sub.add_parser("triage", help="Generate prioritized Bench Tech / Engineer Open Checks queue.")
    sp.add_argument("project", help="Path to PREW project folder or project.sqlite3.")
    sp.add_argument("--confirmed-only", action="store_true")
    sp.add_argument("--json", action="store_true", help="Emit structured JSON triage report.")
    sp.add_argument("--markdown", help="Write Markdown triage checklist to file.")
    sp.set_defaults(func=_cmd_triage)

    sp = sub.add_parser("auto-align", help="Automated RANSAC front<->back registration.")
    sp.add_argument("project", help="Path to PREW project folder or project.sqlite3.")
    sp.add_argument("--mode", choices=("keypoints", "vias"), default="keypoints",
                    help="Alignment strategy: AKAZE/ORB keypoints or through-hole via constellations.")
    grp = sp.add_mutually_exclusive_group()
    grp.add_argument("--mirror", action="store_true", help="Assume back image is horizontally mirrored.")
    grp.add_argument("--no-mirror", action="store_true", help="Assume back image is NOT mirrored.")
    sp.add_argument("--reproj-px", type=float, default=5.0, help="RANSAC inlier threshold in pixels.")
    sp.add_argument("--max-points", type=int, default=16, help="Maximum spatially-spread control points.")
    sp.add_argument("--apply", action="store_true", help="Persist control points and registration to DB.")
    sp.set_defaults(func=_cmd_auto_align)

    sp = sub.add_parser("auto-extract", help="Automated CV via, pad, and copper trace extraction.")
    sp.add_argument("project", help="Path to PREW project folder or project.sqlite3.")
    sp.add_argument("--side", choices=("front", "back", "both"), default="both")
    sp.add_argument("--import-to-db", action="store_true",
                    help="Save detected features into project.sqlite3 tagged 'cv-auto'.")
    sp.add_argument("--overlay", help="Output directory for annotated inspection overlay PNGs.")
    sp.add_argument("--json", help="Write raw extraction results JSON to file.")
    sp.set_defaults(func=_cmd_auto_extract)

    sp = sub.add_parser("bench-pack", help="Export full lab handoff & publication bundle.")
    sp.add_argument("project", help="Path to PREW project folder or project.sqlite3.")
    sp.add_argument("--out", required=True, help="Output directory for the bench pack.")
    sp.add_argument("--confirmed-only", action="store_true")
    sp.add_argument("--no-overlays", action="store_true", help="Skip rendering PNG visual overlays.")
    sp.set_defaults(func=_cmd_bench_pack)

    sp = sub.add_parser("gui", help="Launch the interactive Qt desktop workbench.")
    sp.add_argument("project", nargs="?", default=None, help="Optional project folder to open.")
    sp.set_defaults(func=_cmd_gui)

    return p


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    return int(args.func(args))
