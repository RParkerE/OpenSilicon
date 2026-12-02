"""Unified I/O, EDA interchange (KiCad/SPICE), academic HTML lab dashboard, reports, and legacy import."""
from __future__ import annotations

import base64
from collections import Counter
import csv
from dataclasses import asdict
from datetime import datetime, timezone
import html
import json
from pathlib import Path as FsPath
import re
import sqlite3

import networkx as nx

from . import connectivity as C
from . import imaging
from .geometry import format_length
from .models import (ANY_EVIDENCE, Confidence, ControlPoint, Net, Node, NodeType,
                     Path, Registration, Side, ViaPair)
from .ods_export import export_ods
from .project import Project
from .storage import Repository, SCHEMA_VERSION

FORMAT = "prew-1"

_REFDES_PIN_RE = re.compile(r"^([A-Za-z][A-Za-z0-9_]*)[.\-:](\S+)$")
_LEGACY_STATUS = {
    "confirmed": Confidence.CONFIRMED,
    "suspected": Confidence.POSSIBLE,
    "unverified": Confidence.UNKNOWN,
    "unknown": Confidence.UNKNOWN,
}
_LEGACY_KIND = {"pin": NodeType.PIN, "via": NodeType.VIA, "through-hole": NodeType.THROUGH_HOLE}

__all__ = [
    "FORMAT",
    "project_to_dict",
    "export_json",
    "export_csv",
    "export_graphml",
    "export_ods",
    "export_kicad_netlist",
    "export_spice_netlist",
    "export_html_dashboard",
    "export_bench_pack",
    "restore_annotations",
    "connectivity_report",
    "length_report",
    "netlist_report",
    "feature_report",
    "import_workbench_db",
    "import_viewer_json",
]


def _plain(obj) -> dict:
    d = asdict(obj)
    return {k: (v.value if hasattr(v, "value") else v) for k, v in d.items()}


def _split_refdes_pin(label: str, fallback_id: int) -> tuple[str, str]:
    s = (label or "").strip()
    m = _REFDES_PIN_RE.match(s)
    if m:
        return m.group(1), m.group(2)
    if s:
        return s, "1"
    return f"TP{fallback_id}", "1"


def _sexp_quote(text: str) -> str:
    escaped = text.replace("\\", "\\\\").replace('"', '\\"')
    return f'"{escaped}"'


# ---- JSON / CSV / GraphML / restore ------------------------------------
def project_to_dict(repo: Repository) -> dict:
    info = repo.project_info()
    reg = repo.get_registration()
    return {
        "format": FORMAT,
        "schema_version": SCHEMA_VERSION,
        "project": {
            "name": info.name,
            "description": info.description,
            "created_at": info.created_at,
            "modified_at": info.modified_at,
        },
        "coordinate_space": "canvas px (+X right, +Y down); mm (+X right, +Y up)",
        "registration": _plain(reg) if reg else None,
        "control_points": [_plain(c) for c in repo.control_points()],
        "images": [_plain(i) for i in repo.images()],
        "nets": [_plain(n) for n in repo.nets()],
        "nodes": [_plain(n) for n in repo.nodes()],
        "via_pairs": [_plain(v) for v in repo.via_pairs()],
        "paths": [_plain(p) for p in repo.paths()],
    }


def export_json(repo: Repository, path: FsPath) -> None:
    FsPath(path).write_text(json.dumps(project_to_dict(repo), indent=2), encoding="utf-8")


def export_csv(repo: Repository, out_dir: FsPath) -> list[FsPath]:
    out = FsPath(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    nets = {n.id: n.name for n in repo.nets()}
    files: list[FsPath] = []

    def write(name: str, header: list[str], rows: list[list]) -> None:
        p = out / name
        with open(p, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(header)
            w.writerows(rows)
        files.append(p)

    write("nodes.csv",
          ["id", "type", "side", "label", "x_px", "y_px", "x_mm", "y_mm", "net_id",
           "net", "confidence", "evidence", "notes"],
          [[n.id, n.type.value, n.side.value, n.label, n.x_px, n.y_px, n.x_mm, n.y_mm, n.net_id,
            nets.get(n.net_id, ""), n.confidence.value, n.evidence, n.notes] for n in repo.nodes()])
    write("nets.csv", ["id", "name", "status", "color", "notes"],
          [[n.id, n.name, n.status.value, n.color, n.notes] for n in repo.nets()])
    write("paths.csv",
          ["id", "side", "net_id", "net", "status", "start_node_id", "end_node_id",
           "n_points", "points_xy_px", "evidence", "notes"],
          [[p.id, p.side.value, p.net_id, nets.get(p.net_id, ""), p.status.value, p.start_node_id,
            p.end_node_id, len(p.points), ";".join(f"{x:.2f} {y:.2f}" for x, y in p.points),
            p.evidence, p.notes] for p in repo.paths()])
    write("via_pairs.csv", ["id", "front_node_id", "back_node_id", "confidence"],
          [[v.id, v.front_node_id, v.back_node_id, v.confidence.value] for v in repo.via_pairs()])
    return files


def export_graphml(repo: Repository, path: FsPath, include=ANY_EVIDENCE) -> None:
    G = C.build_graph(repo.nodes(), repo.paths(), repo.via_pairs(), include)
    H = nx.MultiGraph()   # GraphML forbids None attribute values
    clean = lambda d: {k: ("" if v is None else v) for k, v in d.items()}
    for k, d in G.nodes(data=True):
        H.add_node(k, **clean(d))
    for u, v, k, d in G.edges(keys=True, data=True):
        H.add_edge(u, v, key=k, **clean(d))
    nx.write_graphml(H, str(path))


def restore_annotations(project: Project, data: dict) -> dict[str, int]:
    """Load nets/nodes/paths/via pairs from an export into `project` (ids are remapped).
    Registration and images are not restored here; coordinates assume the same canvas."""
    if data.get("format") != FORMAT:
        raise ValueError(f"Unsupported export format: {data.get('format')!r}")
    r = project.repo
    net_map: dict[int, int] = {}
    node_map: dict[int, int] = {}
    with r.transaction():
        for n in data["nets"]:
            net_map[n["id"]] = r.add_net(Net(None, n["name"], Confidence(n["status"]), n["color"], n["notes"]))
        for n in data["nodes"]:
            node_map[n["id"]] = r.add_node(Node(
                None, NodeType(n["type"]), Side(n["side"]), n["x_px"], n["y_px"], n["label"],
                n["x_mm"], n["y_mm"], net_map.get(n["net_id"]), Confidence(n["confidence"]),
                n["evidence"], n["notes"]))
        for v in data["via_pairs"]:
            r.add_via_pair(ViaPair(None, node_map[v["front_node_id"]], node_map[v["back_node_id"]],
                                   Confidence(v["confidence"])))
        for p in data["paths"]:
            r.add_path(Path(None, Side(p["side"]), [tuple(q) for q in p["points"]],
                            net_map.get(p["net_id"]), Confidence(p["status"]),
                            node_map.get(p["start_node_id"]), node_map.get(p["end_node_id"]),
                            p["evidence"], p["notes"]))
    return {"nets": len(net_map), "nodes": len(node_map), "paths": len(data["paths"]),
            "via_pairs": len(data["via_pairs"])}


# ---- EDA Interchange: KiCad (.net) and SPICE (.cir) --------------------
def export_kicad_netlist(
    repo: Repository,
    path: FsPath,
    include: frozenset[Confidence] = ANY_EVIDENCE,
) -> FsPath:
    """Export a KiCad S-expression netlist (.net, version E).

    Parses ``RefDes.Pin`` node labels into KiCad ``(components ...)`` and exports
    resolved connectivity islands into ``(nets ...)`` so the netlist imports
    directly into KiCad Eeschema / PCBnew.
    """
    info = repo.project_info()
    nodes = [n for n in repo.nodes() if n.confidence in include and n.id is not None]
    node_by_id = {n.id: n for n in nodes}
    reg = repo.get_registration()
    ppmm = reg.pixels_per_mm if reg and reg.has_mm else None
    summary = C.extract_connectivity_summary(
        repo.nodes(), repo.paths(), repo.via_pairs(), repo.nets(),
        include=include, pixels_per_mm=ppmm,
    )

    components: dict[str, set[str]] = {}
    node_refpin: dict[int, tuple[str, str]] = {}
    for n in nodes:
        if n.type in (NodeType.VIA, NodeType.JUNCTION, NodeType.MOUNTING_HOLE):
            continue
        ref, pin = _split_refdes_pin(n.label, n.id)
        components.setdefault(ref, set()).add(pin)
        node_refpin[n.id] = (ref, pin)

    now = datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M:%S UTC")
    lines = [
        "(export (version \"E\")",
        "  (design",
        f"    (source {_sexp_quote(info.name)})",
        f"    (date {_sexp_quote(now)})",
        "    (tool \"PREW — PCB Reverse Engineering Workbench\")",
        "  )",
        "  (components",
    ]
    for ref in sorted(components):
        lines.append(f"    (comp (ref {_sexp_quote(ref)})")
        lines.append(f"      (value {_sexp_quote(ref)})")
        lines.append("    )")
    lines.append("  )")
    lines.append("  (nets")

    net_code = 1
    for isl in summary.islands:
        pin_members = [node_refpin[nid] for nid in isl.node_ids if nid in node_refpin]
        if not pin_members:
            continue
        if len(isl.net_names) == 1:
            net_name = isl.net_names[0]
        elif len(isl.net_names) > 1:
            net_name = "SHORT_" + "_".join(isl.net_names)
        else:
            net_name = f"UNASSIGNED_{isl.island_index + 1:03d}"
        lines.append(f"    (net (code \"{net_code}\") (name {_sexp_quote(net_name)})")
        for ref, pin in sorted(set(pin_members)):
            lines.append(f"      (node (ref {_sexp_quote(ref)}) (pin {_sexp_quote(pin)}))")
        lines.append("    )")
        net_code += 1

    lines.append("  )")
    lines.append(")")
    out = FsPath(path)
    out.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return out


def export_spice_netlist(
    repo: Repository,
    path: FsPath,
    include: frozenset[Confidence] = ANY_EVIDENCE,
    sheet_resistance_ohm_per_sq: float = 0.0005,  # ~1 oz copper (35 um)
    default_trace_width_mm: float = 0.25,
) -> FsPath:
    """Export a SPICE connectivity & parasitic trace-resistance skeleton (.cir)."""
    info = repo.project_info()
    reg = repo.get_registration()
    ppmm = reg.pixels_per_mm if reg and reg.has_mm else None
    nets = {n.id: n.name for n in repo.nets() if n.id is not None}
    nodes = {n.id: n for n in repo.nodes() if n.confidence in include and n.id is not None}
    paths = [p for p in repo.paths() if p.status in include]
    vias = [v for v in repo.via_pairs() if v.confidence in include]

    def _spice_id(s: str) -> str:
        return re.sub(r"[^A-Za-z0-9_]", "_", s or "NODE")

    lines = [
        f"* PREW SPICE Netlist — {info.name}",
        f"* Generated: {datetime.now(timezone.utc).isoformat(timespec='seconds')}",
        f"* Copper sheet resistance assumed: {sheet_resistance_ohm_per_sq} ohm/sq (1 oz Cu), "
        f"nominal width {default_trace_width_mm} mm",
        "",
    ]

    for idx, p in enumerate(paths, start=1):
        n1 = _spice_id(nodes[p.start_node_id].label if p.start_node_id in nodes else f"OPEN_S{p.id}")
        n2 = _spice_id(nodes[p.end_node_id].label if p.end_node_id in nodes else f"OPEN_E{p.id}")
        net_lbl = nets.get(p.net_id, "UNASSIGNED")
        l_px = C.polyline_length(p.points)
        if ppmm:
            l_mm = l_px / ppmm
            r_ohm = max(1e-4, sheet_resistance_ohm_per_sq * (l_mm / default_trace_width_mm))
            comment = f"side={p.side.value} net={net_lbl} len={l_mm:.3f}mm status={p.status.value}"
        else:
            r_ohm = 0.01
            comment = f"side={p.side.value} net={net_lbl} len={l_px:.1f}px (uncalibrated) status={p.status.value}"
        lines.append(f"RTRACE_{idx:04d} {n1} {n2} {r_ohm:.5g} ; {comment}")

    for idx, v in enumerate(vias, start=1):
        if v.front_node_id not in nodes or v.back_node_id not in nodes:
            continue
        nf = _spice_id(nodes[v.front_node_id].label or f"N{v.front_node_id}")
        nb = _spice_id(nodes[v.back_node_id].label or f"N{v.back_node_id}")
        lines.append(f"RVIA_{idx:04d} {nf} {nb} 0.002 ; via_pair={v.id} confidence={v.confidence.value}")

    lines.append(".end")
    out = FsPath(path)
    out.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return out


# ---- Plain-text Reports ------------------------------------------------
def connectivity_report(repo: Repository, include: frozenset[Confidence] = ANY_EVIDENCE) -> str:
    nets = {n.id: n.name for n in repo.nets()}
    G = C.build_graph(repo.nodes(), repo.paths(), repo.via_pairs(), include)
    islands = C.find_islands(G)
    out = [
        f"Evidence included: {', '.join(sorted(c.value for c in include))}",
        f"Graph: {G.number_of_nodes()} points, {G.number_of_edges()} links, {len(islands)} islands",
    ]
    for issue in C.validate_graph(G, net_names=nets):
        out.append(f"[{issue.severity.upper():7}] {issue.code}: {issue.message}")
    if len(out) == 2:
        out.append("No structural issues found.")
    return "\n".join(out)


def length_report(repo: Repository, ppmm: float | None,
                  include: frozenset[Confidence] = ANY_EVIDENCE) -> str:
    nets = {n.id: n.name for n in repo.nets()}
    paths = repo.paths()
    out = ["Per net:"]
    for nid, length in sorted(C.net_lengths(paths, ppmm, include=include).items(),
                              key=lambda kv: str(kv[0])):
        out.append(f"  {nets.get(nid, '(unassigned)'):20} {format_length(length)}")
    out.append("Per trace:")
    for pid, length in C.compute_trace_lengths(paths, ppmm, include=include).items():
        out.append(f"  trace {pid:<6} {format_length(length)}")
    if ppmm is None:
        out.append("(No physical scale. Registration -> Set physical scale, "
                   "if the front image is square-on.)")
    return "\n".join(out)


def netlist_report(repo: Repository, include: frozenset[Confidence] = ANY_EVIDENCE,
                   ppmm: float | None = None) -> str:
    """Structured per-net summary showing endpoints, via count, and front/back copper length."""
    summary = C.extract_connectivity_summary(
        repo.nodes(), repo.paths(), repo.via_pairs(), repo.nets(),
        include=include, pixels_per_mm=ppmm,
    )
    lines = ["Netlist summary:"]
    if not summary.nets:
        lines.append("  (no nets defined)")
    for ns in summary.nets:
        status = " [SPLIT]" if ns.is_split else ""
        pins = ", ".join(ns.node_labels) if ns.node_labels else "(no labeled nodes)"
        lines.append(
            f"  {ns.name:18}{status}  islands={ns.island_count}  vias={len(ns.via_pair_ids)}  "
            f"traces={len(ns.trace_ids)}  len={format_length(ns.total_length)}  nodes=[{pins}]"
        )
    return "\n".join(lines)


def feature_report(repo: Repository) -> str:
    c = Counter((n.side.value, n.type.value) for n in repo.nodes())
    lines = [f"  {s:5} {t:15} {k}" for (s, t), k in sorted(c.items())]
    return "Features by side/type:\n" + ("\n".join(lines) if lines else "  none") + \
        f"\nTraces: {len(repo.paths())}  Nets: {len(repo.nets())}  Via pairs: {len(repo.via_pairs())}"


# ---- Self-Contained Academic Lab HTML Dashboard ------------------------
def _esc(val) -> str:
    return html.escape("" if val is None else str(val))


def export_html_dashboard(
    repo: Repository,
    path: FsPath,
    *,
    include: frozenset[Confidence] = ANY_EVIDENCE,
    overlay_png_path: FsPath | None = None,
) -> FsPath:
    """Generate a zero-CDN, single-file Academic Lab Research Dashboard (.html).

    Structured explicitly for three lab roles:
      1. Lab Lead — KPI readiness bar, registration QA, and open-issue severity breakdown.
      2. Bench Technician — Filterable prioritized Open Checks probe queue with (x, y) coordinates.
      3. Reverse Engineer — Live-searchable Pin Mapping, Netlist, and Visual Overlay inspector.
    """
    triage = C.build_bench_triage(repo, include=include)
    m = triage.metrics
    info = repo.project_info()
    nets_by_id = {n.id: n for n in repo.nets() if n.id is not None}
    nodes = repo.nodes()
    generated = datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M:%S UTC")

    overlay_html = ""
    if overlay_png_path and FsPath(overlay_png_path).is_file():
        b64 = base64.b64encode(FsPath(overlay_png_path).read_bytes()).decode("ascii")
        overlay_html = (
            '<section class="card"><h2>Board Inspection Overlay</h2>'
            '<p class="muted">Generated from aligned board imagery with confidence-coded traces, '
            'hardware node symbols, and ERC diagnostic flags.</p>'
            f'<img class="overlay" src="data:image/png;base64,{b64}" alt="PCB Inspection Overlay"/>'
            "</section>"
        )

    check_rows = []
    for c in triage.checks:
        loc = (
            f"{c.side} ({c.x_mm:.2f}, {c.y_mm:.2f} mm)"
            if c.x_mm is not None and c.y_mm is not None
            else (f"{c.side} ({c.x_px:.0f}, {c.y_px:.0f} px)"
                  if c.x_px is not None and c.y_px is not None else c.side)
        )
        probe = f"{c.probe_pair[0]} ↔ {c.probe_pair[1]}" if c.probe_pair else "—"
        check_rows.append(
            f'<tr data-pri="{_esc(c.priority)}" data-role="{_esc(c.role)}">'
            f'<td><code>{_esc(c.check_id)}</code></td>'
            f'<td><span class="badge pri-{_esc(c.priority)}">{_esc(c.priority)}</span></td>'
            f'<td>{_esc(c.role)}</td>'
            f'<td><code>{_esc(c.category)}</code></td>'
            f'<td>{_esc(loc)}</td>'
            f'<td><code>{_esc(probe)}</code></td>'
            f'<td><strong>{_esc(c.title)}</strong><div class="muted">{_esc(c.action)}</div></td>'
            f'</tr>'
        )
    if not check_rows:
        check_rows.append(
            '<tr><td colspan="7" class="ok-banner">All open checks resolved — board ready for lab sign-off.</td></tr>'
        )

    net_rows = []
    for ns in triage.summary.nets:
        status_cls = "pri-P1" if ns.is_split else "ok"
        status_txt = f"SPLIT ({ns.island_count})" if ns.is_split else "CLEAN"
        net_rows.append(
            f"<tr>"
            f"<td><strong>{_esc(ns.name)}</strong></td>"
            f'<td><span class="badge {status_cls}">{status_txt}</span></td>'
            f"<td>{len(ns.node_ids)}</td>"
            f"<td>{len(ns.via_pair_ids)}</td>"
            f"<td>{len(ns.trace_ids)}</td>"
            f"<td><code>{_esc(format_length(ns.total_length))}</code></td>"
            f'<td>{_esc(", ".join(ns.node_labels[:12]))}</td>'
            f"</tr>"
        )

    node_rows = []
    for n in nodes:
        net_name = nets_by_id[n.net_id].name if n.net_id in nets_by_id else "—"
        coord = (
            f"({n.x_mm:.2f}, {n.y_mm:.2f}) mm"
            if n.x_mm is not None and n.y_mm is not None
            else f"({n.x_px:.1f}, {n.y_px:.1f}) px"
        )
        node_rows.append(
            f"<tr>"
            f"<td><code>{_esc(n.label or f'{n.type.value}#{n.id}')}</code></td>"
            f"<td>{_esc(n.type.value)}</td>"
            f"<td>{_esc(n.side.value)}</td>"
            f"<td><strong>{_esc(net_name)}</strong></td>"
            f'<td><span class="badge conf-{_esc(n.confidence.value)}">{_esc(n.confidence.value)}</span></td>'
            f"<td><code>{_esc(coord)}</code></td>"
            f"<td>{_esc(n.evidence or '—')}</td>"
            f"<td>{_esc(n.notes)}</td>"
            f"</tr>"
        )

    reg_str = (
        f"{m.registration_method} · RMS {m.registration_rms_px:.3f} px / max {m.registration_max_px:.3f} px"
        if m.registration_method and m.registration_rms_px is not None
        else (m.registration_method or "Not registered")
    )
    scale_str = f"{m.pixels_per_mm:.3f} px/mm" if m.has_scale and m.pixels_per_mm else "Uncalibrated"
    copper_str = (
        f"{m.trace_length_mm:.2f} mm" if m.trace_length_mm is not None else f"{m.trace_length_px:.0f} px"
    )

    doc = f"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8"/>
<meta name="viewport" content="width=device-width, initial-scale=1"/>
<title>PREW Lab Brief — {_esc(info.name)}</title>
<style>
  :root {{
    --bg:#f8fafc; --fg:#0f172a; --muted:#475569; --card:#ffffff; --border:#e2e8f0;
    --accent:#1d4ed8; --p0:#b91c1c; --p0bg:#fee2e2; --p1:#c2410c; --p1bg:#ffedd5;
    --p2:#a16207; --p2bg:#fef3c7; --p3:#1e40af; --p3bg:#dbeafe; --ok:#166534; --okbg:#dcfce7;
  }}
  * {{ box-sizing:border-box; }}
  body {{ margin:0; font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif; background:var(--bg); color:var(--fg); line-height:1.45; }}
  header {{ background:#0f172a; color:#f8fafc; padding:1.5rem 2rem; border-bottom:4px solid var(--accent); }}
  header h1 {{ margin:0 0 .35rem; font-size:1.5rem; letter-spacing:-.01em; }}
  header .meta {{ color:#cbd5e1; font-size:.875rem; }}
  main {{ max-width:1360px; margin:0 auto; padding:1.5rem 2rem 3rem; }}
  .kpi-grid {{ display:grid; grid-template-columns:repeat(auto-fit,minmax(190px,1fr)); gap:1rem; margin-bottom:1.5rem; }}
  .kpi {{ background:var(--card); border:1px solid var(--border); border-radius:8px; padding:1rem 1.1rem; }}
  .kpi .label {{ font-size:.75rem; text-transform:uppercase; letter-spacing:.05em; color:var(--muted); }}
  .kpi .val {{ font-size:1.65rem; font-weight:700; margin:.2rem 0; }}
  .kpi .sub {{ font-size:.8rem; color:var(--muted); }}
  .card {{ background:var(--card); border:1px solid var(--border); border-radius:8px; padding:1.25rem 1.4rem; margin-bottom:1.5rem; }}
  h2 {{ margin:0 0 .75rem; font-size:1.15rem; border-bottom:1px solid var(--border); padding-bottom:.45rem; }}
  .toolbar {{ display:flex; flex-wrap:wrap; gap:.6rem; align-items:center; margin-bottom:.85rem; }}
  input[type=search], select {{ padding:.45rem .65rem; border:1px solid #cbd5e1; border-radius:6px; font-size:.875rem; }}
  table {{ width:100%; border-collapse:collapse; font-size:.86rem; }}
  th, td {{ text-align:left; padding:.52rem .65rem; border-bottom:1px solid var(--border); vertical-align:top; }}
  th {{ background:#f1f5f9; font-weight:600; position:sticky; top:0; }}
  .muted {{ color:var(--muted); font-size:.82rem; }}
  .badge {{ display:inline-block; padding:.15rem .45rem; border-radius:4px; font-size:.75rem; font-weight:700; text-transform:uppercase; }}
  .pri-P0 {{ background:var(--p0bg); color:var(--p0); }}
  .pri-P1 {{ background:var(--p1bg); color:var(--p1); }}
  .pri-P2 {{ background:var(--p2bg); color:var(--p2); }}
  .pri-P3 {{ background:var(--p3bg); color:var(--p3); }}
  .ok, .conf-confirmed {{ background:var(--okbg); color:var(--ok); }}
  .conf-likely {{ background:var(--p3bg); color:var(--p3); }}
  .conf-possible {{ background:var(--p2bg); color:var(--p2); }}
  .conf-unknown {{ background:#e2e8f0; color:#334155; }}
  .conf-rejected {{ background:var(--p0bg); color:var(--p0); }}
  .ok-banner {{ background:var(--okbg); color:var(--ok); font-weight:600; text-align:center; padding:1rem; }}
  img.overlay {{ max-width:100%; height:auto; border:1px solid var(--border); border-radius:6px; }}
  code {{ font-family:ui-monospace,SFMono-Regular,Menlo,monospace; font-size:.83rem; }}
  @media print {{ .toolbar {{ display:none; }} header {{ background:#fff; color:#000; border-bottom:2px solid #000; }} }}
</style>
</head>
<body>
<header>
  <h1>PREW Lab Brief — {_esc(info.name)}</h1>
  <div class="meta">
    {_esc(info.description or "PCB Reverse Engineering Workbench Research Artifact")} ·
    Registration: {_esc(reg_str)} · Scale: {_esc(scale_str)} · Generated: {_esc(generated)}
  </div>
</header>
<main>
  <div class="kpi-grid">
    <div class="kpi">
      <div class="label">Confirmation Progress</div>
      <div class="val">{m.node_confirmation_pct:.1f}%</div>
      <div class="sub">{m.confirmed_nodes} confirmed / {m.total_nodes - m.rejected_nodes} active nodes</div>
    </div>
    <div class="kpi">
      <div class="label">Open Bench Checks</div>
      <div class="val">{m.total_open_checks}</div>
      <div class="sub">P0: {m.open_p0} · P1: {m.open_p1} · P2: {m.open_p2} · P3: {m.open_p3}</div>
    </div>
    <div class="kpi">
      <div class="label">Net Integrity</div>
      <div class="val">{m.clean_nets} / {m.total_nets}</div>
      <div class="sub">{m.shorted_nets} shorted · {m.split_nets} split · {m.unassigned_islands} unassigned</div>
    </div>
    <div class="kpi">
      <div class="label">Traced Copper</div>
      <div class="val">{_esc(copper_str)}</div>
      <div class="sub">{m.total_paths} traces ({m.dangling_paths} dangling) · {m.via_pair_count} via pairs</div>
    </div>
  </div>

  <section class="card">
    <h2>1. Bench Technician &amp; Engineer Open Checks Queue</h2>
    <div class="toolbar">
      <select id="priFilter" onchange="filterChecks()">
        <option value="">All Priorities</option>
        <option value="P0">P0 — Critical Shorts</option>
        <option value="P1">P1 — Split Nets / Layer Errors</option>
        <option value="P2">P2 — Dangling / Unconfirmed Bridges</option>
        <option value="P3">P3 — Unassigned / Isolated</option>
      </select>
      <select id="roleFilter" onchange="filterChecks()">
        <option value="">All Roles</option>
        <option value="Bench Tech">Bench Tech</option>
        <option value="Engineer">Engineer</option>
        <option value="Lab Lead">Lab Lead</option>
      </select>
      <input id="checkSearch" type="search" placeholder="Filter checks..." oninput="filterChecks()"/>
    </div>
    <table id="checksTable">
      <thead><tr><th>ID</th><th>Pri</th><th>Role</th><th>Category</th><th>Location</th><th>Probe Pair</th><th>Action</th></tr></thead>
      <tbody>{"".join(check_rows)}</tbody>
    </table>
  </section>

  {overlay_html}

  <section class="card">
    <h2>2. Electrical Netlist Summary ({len(triage.summary.nets)} Nets)</h2>
    <table>
      <thead><tr><th>Net</th><th>Health</th><th>Nodes</th><th>Via Pairs</th><th>Traces</th><th>Total Length</th><th>Endpoints</th></tr></thead>
      <tbody>{"".join(net_rows) or '<tr><td colspan="7" class="muted">No nets defined yet.</td></tr>'}</tbody>
    </table>
  </section>

  <section class="card">
    <h2>3. Pin &amp; Node Inventory ({len(nodes)} Total)</h2>
    <div class="toolbar">
      <input id="nodeSearch" type="search" placeholder="Search RefDes, pin, net, evidence..." oninput="filterNodes()"/>
    </div>
    <table id="nodesTable">
      <thead><tr><th>Label</th><th>Type</th><th>Side</th><th>Net</th><th>Confidence</th><th>Coordinates</th><th>Evidence</th><th>Notes</th></tr></thead>
      <tbody>{"".join(node_rows) or '<tr><td colspan="8" class="muted">No nodes recorded yet.</td></tr>'}</tbody>
    </table>
  </section>
</main>
<script>
function filterChecks() {{
  const pri = document.getElementById('priFilter').value;
  const role = document.getElementById('roleFilter').value;
  const q = document.getElementById('checkSearch').value.toLowerCase();
  for (const tr of document.querySelectorAll('#checksTable tbody tr')) {{
    const pOk = !pri || tr.dataset.pri === pri;
    const rOk = !role || tr.dataset.role === role;
    const qOk = !q || tr.textContent.toLowerCase().includes(q);
    tr.style.display = (pOk && rOk && qOk) ? '' : 'none';
  }}
}}
function filterNodes() {{
  const q = document.getElementById('nodeSearch').value.toLowerCase();
  for (const tr of document.querySelectorAll('#nodesTable tbody tr')) {{
    tr.style.display = (!q || tr.textContent.toLowerCase().includes(q)) ? '' : 'none';
  }}
}}
</script>
</body>
</html>
"""
    out = FsPath(path)
    out.write_text(doc, encoding="utf-8")
    return out


# ---- One-Command Publication & Lab Handoff Bundle ----------------------
def export_bench_pack(
    project: Project,
    out_dir: FsPath,
    *,
    include: frozenset[Confidence] = ANY_EVIDENCE,
    render_overlays: bool = True,
) -> dict[str, FsPath]:
    """Generate a complete, reproducible lab publication & bench handoff directory."""
    out = FsPath(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    repo = project.repo
    reg = repo.get_registration()
    ppmm = reg.pixels_per_mm if reg and reg.has_mm else None

    written: dict[str, FsPath] = {}

    # Core machine & spreadsheet artifacts
    p_json = out / "project.json"
    export_json(repo, p_json)
    written["json"] = p_json

    p_ods = out / "workbook.ods"
    export_ods(repo, p_ods, include=include)
    written["ods"] = p_ods

    p_graphml = out / "connectivity.graphml"
    export_graphml(repo, p_graphml, include=include)
    written["graphml"] = p_graphml

    p_kicad = out / "board.net"
    export_kicad_netlist(repo, p_kicad, include=include)
    written["kicad_netlist"] = p_kicad

    p_spice = out / "board.cir"
    export_spice_netlist(repo, p_spice, include=include)
    written["spice_netlist"] = p_spice

    csv_dir = out / "csv"
    export_csv(repo, csv_dir)
    written["csv_dir"] = csv_dir

    # Triage + plain-text reports
    triage = C.build_bench_triage(repo, include=include)
    p_triage_json = out / "triage.json"
    p_triage_json.write_text(json.dumps(triage.to_dict(), indent=2), encoding="utf-8")
    written["triage_json"] = p_triage_json

    p_triage_md = out / "LAB_TRIAGE.md"
    p_triage_md.write_text(triage.format_markdown(), encoding="utf-8")
    written["triage_markdown"] = p_triage_md

    p_reports = out / "reports.txt"
    p_reports.write_text(
        "\n\n".join([
            connectivity_report(repo, include=include),
            netlist_report(repo, include=include, ppmm=ppmm),
            length_report(repo, ppmm, include=include),
            feature_report(repo),
        ]) + "\n",
        encoding="utf-8",
    )
    written["reports"] = p_reports

    # Optional visual inspection overlay PNGs
    front_overlay_path: FsPath | None = None
    if render_overlays and reg is not None:
        all_nodes = repo.nodes()
        all_paths = repo.paths()
        all_vias = repo.via_pairs()
        all_nets = repo.nets()
        issues = triage.summary.issues
        for side in (Side.FRONT, Side.BACK):
            rec = project.primary_image(side)
            if rec is None:
                continue
            aligned = project.aligned_path(rec)
            if aligned.is_file():
                base = imaging.load_rgba(aligned)
                ov = imaging.render_inspection_overlay(
                    base,
                    nodes=all_nodes,
                    paths=all_paths,
                    via_pairs=all_vias,
                    nets=all_nets,
                    issues=issues,
                    registration=reg,
                    active_side=side,
                )
                ov_path = out / f"overlay_{side.value}.png"
                imaging.save_rgba(ov, ov_path)
                written[f"overlay_{side.value}"] = ov_path
                if side is Side.FRONT:
                    front_overlay_path = ov_path

    # Self-contained HTML dashboard (embedding front overlay when available)
    p_html = out / "lab_dashboard.html"
    export_html_dashboard(repo, p_html, include=include, overlay_png_path=front_overlay_path)
    written["html_dashboard"] = p_html
    return written


# ---- Legacy Importers --------------------------------------------------
def _legacy_status(s: str | None) -> Confidence:
    return _LEGACY_STATUS.get((s or "").lower(), Confidence.UNKNOWN)


def import_workbench_db(project: Project, db_path: FsPath) -> dict[str, int]:
    """Import annotations from the legacy single-file pcb_workbench.py SQLite database."""
    src = sqlite3.connect(str(db_path))
    src.row_factory = sqlite3.Row
    net_map: dict[str, int] = {}
    node_map: dict[str, int] = {}
    pairs: dict[str, dict[str, int]] = {}
    r = project.repo
    with r.transaction():
        for n in src.execute("SELECT * FROM nets ORDER BY rowid"):
            net_map[n["id"]] = r.add_net(Net(None, n["name"], _legacy_status(n["status"]), n["color"]))
        for n in src.execute("SELECT * FROM nodes ORDER BY rowid"):
            side = Side(n["side"])
            nid = project.create_node(
                _LEGACY_KIND.get(n["kind"], NodeType.PIN), side, n["x"], n["y"],
                n["label"], _legacy_status(n["status"]), net_map.get(n["net_id"]),
            )
            node_map[n["id"]] = nid
            if n["linked_id"]:
                pairs.setdefault(n["linked_id"], {})[side.value] = nid
        for sides in pairs.values():
            if len(sides) == 2:
                r.add_via_pair(ViaPair(None, sides["front"], sides["back"], Confidence.UNKNOWN))
        count = 0
        for p in src.execute("SELECT * FROM paths ORDER BY rowid"):
            pts = [(q["x"], q["y"]) for q in src.execute(
                "SELECT x,y FROM path_points WHERE path_id=? ORDER BY seq", (p["id"],))]
            if len(pts) >= 2:
                project.create_path(
                    Side(p["side"]), pts, net_map.get(p["net_id"]), _legacy_status(p["status"]),
                    node_map.get(p["start_node"]), node_map.get(p["end_node"]),
                )
                count += 1
    src.close()
    return {"nets": len(net_map), "nodes": len(node_map), "paths": count, "via_pairs": len(pairs)}


def import_viewer_json(project: Project, json_path: FsPath, side: Side = Side.FRONT) -> dict[str, int]:
    """Import legacy pcb_annotations.json from the HTML viewer (single side applied with note)."""
    data = json.loads(FsPath(json_path).read_text(encoding="utf-8"))
    note = "imported from HTML viewer; side assumed"
    with project.repo.transaction():
        for p in data.get("pins", []):
            project.create_node(NodeType.PIN, side, p["x"], p["y"], p["name"],
                                _legacy_status(p.get("status")), notes=note)
        for t in data.get("traces", []):
            pts = [(q["x"], q["y"]) for q in t["points"]]
            if len(pts) >= 2:
                nid = project.create_net(t["name"], _legacy_status(t.get("status")))
                project.create_path(side, pts, nid, _legacy_status(t.get("status")), notes=note)
    return {"pins": len(data.get("pins", [])), "traces": len(data.get("traces", []))}
