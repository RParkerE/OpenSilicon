"""Research-grade OpenDocument Spreadsheet (.ods) export for PCB pin mappings and traces.

Pure Python stdlib (zipfile + xml.etree.ElementTree), ODF 1.2 compliant, zero
extra dependencies. Produces a publication-ready multi-sheet workbook with:
  - Overview          (project provenance, registration metrics, live formula KPIs, legend)
  - Pin Mapping       (naturally sorted by RefDes/pin, graph-derived connections, px & mm)
  - Netlist           (per-net islands, copper lengths by side, endpoints, live totals)
  - Trace Definitions (full copper segments, endpoints, attachment status, polyline coords)
  - Via Pairs         (front <-> back pairs with dx/dy/offset registration audit)
  - Validation & Checks (ERC structural findings + bench verification log columns)
  - Registration      (homographies + control-point residuals & LOO accuracy audit)
"""
from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timezone
import math
from pathlib import Path as FsPath
import re
from typing import Iterable, Sequence
import xml.etree.ElementTree as ET
import zipfile

from . import connectivity as C
from . import registration as R
from .geometry import polyline_length, to_length
from .models import (ANY_EVIDENCE, Confidence, ControlPoint, Issue, Net, Node,
                     Path as TracePath, Registration, Side, ViaPair)
from .storage import Repository

_ODF_MIMETYPE = "application/vnd.oasis.opendocument.spreadsheet"
_NS = {
    "office": "urn:oasis:names:tc:opendocument:xmlns:office:1.0",
    "style": "urn:oasis:names:tc:opendocument:xmlns:style:1.0",
    "text": "urn:oasis:names:tc:opendocument:xmlns:text:1.0",
    "table": "urn:oasis:names:tc:opendocument:xmlns:table:1.0",
    "fo": "urn:oasis:names:tc:opendocument:xmlns:xsl-fo-compatible:1.0",
    "number": "urn:oasis:names:tc:opendocument:xmlns:datastyle:1.0",
    "meta": "urn:oasis:names:tc:opendocument:xmlns:meta:1.0",
    "dc": "http://purl.org/dc/elements/1.1/",
    "config": "urn:oasis:names:tc:opendocument:xmlns:config:1.0",
    "manifest": "urn:oasis:names:tc:opendocument:xmlns:manifest:1.0",
    "of": "urn:oasis:names:tc:opendocument:xmlns:of:1.2",
    "svg": "urn:oasis:names:tc:opendocument:xmlns:svg-compatible:1.0",
}
for _prefix, _uri in _NS.items():
    ET.register_namespace(_prefix, _uri)


def _q(ns: str, tag: str) -> str:
    return f"{{{_NS[ns]}}}{tag}"


def _col_letter(idx: int) -> str:
    """0-based column index -> spreadsheet column letters (A..Z, AA..)."""
    out = ""
    n = idx + 1
    while n > 0:
        n, rem = divmod(n - 1, 26)
        out = chr(65 + rem) + out
    return out


# ---- label parsing & natural hardware sorting ---------------------------
_REFDES_SPLIT_RE = re.compile(r"^([A-Za-z][A-Za-z0-9_]*)\s*[.\-:/·]\s*(.+)$")
_NATURAL_TOKEN_RE = re.compile(r"(\d+)")


def _parse_refdes_pin(label: str) -> tuple[str, str]:
    """Split labels like 'CN1003.43', 'U1-14', or 'IC1 · 12' into (component, pin)."""
    s = (label or "").strip()
    if not s:
        return "", ""
    m = _REFDES_SPLIT_RE.match(s)
    if m:
        return m.group(1), m.group(2).strip()
    return "", s


def _natural_key(text: str) -> tuple:
    parts = _NATURAL_TOKEN_RE.split((text or "").lower())
    return tuple((0, int(p)) if p.isdigit() else (1, p) for p in parts if p)


def _node_sort_key(node: Node) -> tuple:
    comp, pin = _parse_refdes_pin(node.label)
    has_comp = 0 if comp else 1
    return (has_comp, _natural_key(comp), _natural_key(pin), node.side.value, node.id or 0)


# ---- lightweight typed cell / sheet representation ----------------------
@dataclass(slots=True)
class _Cell:
    value: object = ""
    style: str = "cell_text"
    kind: str = "string"            # 'string' | 'float' | 'int'
    formula: str | None = None
    colspan: int = 1
    decimals: int | None = None


@dataclass(slots=True)
class _Sheet:
    name: str
    headers: list[str]
    title: str
    subtitle: str
    rows: list[list[_Cell]]
    min_widths_cm: list[float]
    max_widths_cm: list[float]
    freeze_rows: int = 3
    autofilter: bool = True
    footer_row: list[_Cell] | None = None


_CONF_STYLE = {
    Confidence.CONFIRMED: "badge_confirmed",
    Confidence.LIKELY: "badge_likely",
    Confidence.POSSIBLE: "badge_possible",
    Confidence.UNKNOWN: "badge_unknown",
    Confidence.REJECTED: "badge_rejected",
}
_SEV_STYLE = {
    "error": "badge_error",
    "warning": "badge_warning",
    "info": "badge_info",
}


def _c_str(val: object, style: str = "cell_text", colspan: int = 1, formula: str | None = None) -> _Cell:
    return _Cell("" if val is None else str(val), style=style, kind="string", formula=formula, colspan=colspan)


def _c_num(val: float | int | None, style: str = "cell_num_1", decimals: int = 1,
           formula: str | None = None) -> _Cell:
    if val is None or (isinstance(val, float) and not math.isfinite(val)):
        return _Cell("", style="cell_center", kind="string", formula=formula)
    kind = "int" if decimals == 0 else "float"
    return _Cell(val, style=style, kind=kind, formula=formula, decimals=decimals)


def _row_bg(row_idx: int, base: str) -> str:
    return f"{base}_alt" if row_idx % 2 == 1 else base


# ---- ODF XML generation -------------------------------------------------
def _build_manifest_xml() -> bytes:
    root = ET.Element(_q("manifest", "manifest"), {
        _q("manifest", "version"): "1.2",
    })
    for path, media in (
        ("/", _ODF_MIMETYPE),
        ("styles.xml", "text/xml"),
        ("content.xml", "text/xml"),
        ("meta.xml", "text/xml"),
        ("settings.xml", "text/xml"),
    ):
        ET.SubElement(root, _q("manifest", "file-entry"), {
            _q("manifest", "full-path"): path,
            _q("manifest", "media-type"): media,
        })
    return ET.tostring(root, encoding="utf-8", xml_declaration=True)


def _build_meta_xml(project_name: str, description: str, timestamp: str) -> bytes:
    root = ET.Element(_q("office", "document-meta"), {_q("office", "version"): "1.2"})
    meta = ET.SubElement(root, _q("office", "meta"))
    ET.SubElement(meta, _q("meta", "generator")).text = "PREW PCB Reverse Engineering Workbench"
    ET.SubElement(meta, _q("dc", "title")).text = f"{project_name} — Pin Mapping & Trace Definitions"
    if description:
        ET.SubElement(meta, _q("dc", "description")).text = description
    ET.SubElement(meta, _q("meta", "creation-date")).text = timestamp
    ET.SubElement(meta, _q("dc", "date")).text = timestamp
    return ET.tostring(root, encoding="utf-8", xml_declaration=True)


def _build_styles_xml(project_name: str) -> bytes:
    root = ET.Element(_q("office", "document-styles"), {_q("office", "version"): "1.2"})
    fonts = ET.SubElement(root, _q("office", "font-face-decls"))
    for fname, family in (("Liberation Sans", "'Liberation Sans', Arial, sans-serif"),
                          ("Liberation Mono", "'Liberation Mono', monospace")):
        ET.SubElement(fonts, _q("style", "font-face"), {
            _q("style", "name"): fname,
            _q("svg", "font-family"): family,
        })

    # Number styles (0, 0.0, 0.000)
    styles = ET.SubElement(root, _q("office", "styles"))
    for sname, dec in (("N0", 0), ("N1", 1), ("N3", 3)):
        ns_el = ET.SubElement(styles, _q("number", "number-style"), {_q("style", "name"): sname})
        ET.SubElement(ns_el, _q("number", "number"), {
            _q("number", "decimal-places"): str(dec),
            _q("number", "min-integer-digits"): "1",
        })

    def _add_cell_style(name: str, *, bg: str | None = None, fg: str = "#1F2937",
                        font: str = "Liberation Sans", size: str = "9.5pt",
                        bold: bool = False, italic: bool = False, align: str = "start",
                        valign: str = "middle", wrap: bool = True,
                        border: str = "0.5pt solid #D5DCE4",
                        border_top: str | None = None, border_bottom: str | None = None,
                        data_style: str | None = None) -> None:
        attrs = {_q("style", "name"): name, _q("style", "family"): "table-cell"}
        if data_style:
            attrs[_q("style", "data-style-name")] = data_style
        st = ET.SubElement(styles, _q("style", "style"), attrs)
        cp = {
            _q("style", "vertical-align"): valign,
            _q("fo", "padding"): "0.09cm 0.14cm",
            _q("fo", "border"): border,
        }
        if bg:
            cp[_q("fo", "background-color")] = bg
        if wrap:
            cp[_q("fo", "wrap-option")] = "wrap"
        if border_top:
            cp[_q("fo", "border-top")] = border_top
        if border_bottom:
            cp[_q("fo", "border-bottom")] = border_bottom
        ET.SubElement(st, _q("style", "table-cell-properties"), cp)
        ET.SubElement(st, _q("style", "paragraph-properties"), {_q("fo", "text-align"): align})
        tp = {
            _q("style", "font-name"): font,
            _q("fo", "font-size"): size,
            _q("fo", "color"): fg,
        }
        if bold:
            tp[_q("fo", "font-weight")] = "bold"
        if italic:
            tp[_q("fo", "font-style")] = "italic"
        ET.SubElement(st, _q("style", "text-properties"), tp)

    # Banner & section headers
    _add_cell_style("banner_title", bg="#1B2A4A", fg="#FFFFFF", size="13pt", bold=True,
                    border="none", border_bottom="1.5pt solid #0F172A")
    _add_cell_style("banner_sub", bg="#EEF2F7", fg="#334155", size="9pt", italic=True,
                    border="none", border_bottom="0.75pt solid #CBD5E1")
    _add_cell_style("section_hdr", bg="#E2E8F0", fg="#0F172A", size="10pt", bold=True,
                    border="0.5pt solid #CBD5E1", border_top="1pt solid #64748B")
    _add_cell_style("col_header", bg="#2C3E5E", fg="#FFFFFF", size="9.5pt", bold=True,
                    align="center", border="0.5pt solid #1E293B", border_bottom="1.5pt solid #0F172A")

    # Body styles (normal + zebra-striped _alt variants)
    for suffix, bg in (("", "#FFFFFF"), ("_alt", "#F8FAFC")):
        _add_cell_style(f"cell_text{suffix}", bg=bg)
        _add_cell_style(f"cell_bold{suffix}", bg=bg, bold=True)
        _add_cell_style(f"cell_center{suffix}", bg=bg, align="center")
        _add_cell_style(f"cell_mono{suffix}", bg=bg, font="Liberation Mono", size="8.5pt")
        _add_cell_style(f"cell_int{suffix}", bg=bg, align="end", data_style="N0")
        _add_cell_style(f"cell_num_1{suffix}", bg=bg, align="end", data_style="N1")
        _add_cell_style(f"cell_num_3{suffix}", bg=bg, align="end", data_style="N3")

    # Totals / summary footer
    _add_cell_style("footer_label", bg="#E8EEF5", fg="#0F172A", bold=True,
                    border="0.5pt solid #CBD5E1", border_top="1.25pt solid #2C3E5E")
    _add_cell_style("footer_int", bg="#E8EEF5", fg="#0F172A", bold=True, align="end",
                    data_style="N0", border="0.5pt solid #CBD5E1", border_top="1.25pt solid #2C3E5E")
    _add_cell_style("footer_num_1", bg="#E8EEF5", fg="#0F172A", bold=True, align="end",
                    data_style="N1", border="0.5pt solid #CBD5E1", border_top="1.25pt solid #2C3E5E")
    _add_cell_style("footer_num_3", bg="#E8EEF5", fg="#0F172A", bold=True, align="end",
                    data_style="N3", border="0.5pt solid #CBD5E1", border_top="1.25pt solid #2C3E5E")

    # Publication-friendly confidence & diagnostic status badges
    for name, bg, fg in (
        ("badge_confirmed", "#D8F3DC", "#1B4332"),
        ("badge_likely", "#D9EDF7", "#0B3C5D"),
        ("badge_possible", "#FFF3CD", "#7A4F01"),
        ("badge_unknown", "#ECEFF1", "#37474F"),
        ("badge_rejected", "#FADBD8", "#7B241C"),
        ("badge_error", "#FADBD8", "#8B0000"),
        ("badge_warning", "#FFF3CD", "#7A4F01"),
        ("badge_info", "#E3F2FD", "#0D47A1"),
        ("badge_ok", "#D8F3DC", "#1B4332"),
        ("badge_front", "#E8F5E9", "#1B5E20"),
        ("badge_back", "#E3F2FD", "#0D47A1"),
    ):
        _add_cell_style(name, bg=bg, fg=fg, bold=True, align="center")

    # Landscape print layout: fit to 1 page wide
    auto = ET.SubElement(root, _q("office", "automatic-styles"))
    pl = ET.SubElement(auto, _q("style", "page-layout"), {_q("style", "name"): "pm_landscape"})
    ET.SubElement(pl, _q("style", "page-layout-properties"), {
        _q("fo", "page-width"): "29.7cm",
        _q("fo", "page-height"): "21.0cm",
        _q("style", "print-orientation"): "landscape",
        _q("fo", "margin-top"): "1.2cm",
        _q("fo", "margin-bottom"): "1.2cm",
        _q("fo", "margin-left"): "1.0cm",
        _q("fo", "margin-right"): "1.0cm",
        _q("style", "scale-to-X"): "1",
        _q("style", "scale-to-Y"): "0",
        _q("style", "table-centering"): "horizontal",
    })
    master = ET.SubElement(root, _q("office", "master-styles"))
    mp = ET.SubElement(master, _q("style", "master-page"), {
        _q("style", "name"): "Default",
        _q("style", "page-layout-name"): "pm_landscape",
    })
    hdr = ET.SubElement(mp, _q("style", "header"))
    ET.SubElement(hdr, _q("text", "p")).text = f"PREW — {project_name}"
    ftr = ET.SubElement(mp, _q("style", "footer"))
    fp = ET.SubElement(ftr, _q("text", "p"))
    fp.text = "Page "
    ET.SubElement(fp, _q("text", "page-number")).text = "1"
    return ET.tostring(root, encoding="utf-8", xml_declaration=True)


def _build_settings_xml(sheets: Sequence[_Sheet]) -> bytes:
    """Emit LibreOffice/ODF view-settings so every sheet opens with frozen headers."""
    root = ET.Element(_q("office", "document-settings"), {_q("office", "version"): "1.2"})
    settings = ET.SubElement(root, _q("office", "settings"))
    vs = ET.SubElement(settings, _q("config", "config-item-set"), {_q("config", "name"): "ooo:view-settings"})
    views = ET.SubElement(vs, _q("config", "config-item-map-indexed"), {_q("config", "name"): "Views"})
    view = ET.SubElement(views, _q("config", "config-item-map-entry"))
    ET.SubElement(view, _q("config", "config-item"), {
        _q("config", "name"): "ViewId", _q("config", "type"): "string"}).text = "view1"
    ET.SubElement(view, _q("config", "config-item"), {
        _q("config", "name"): "ActiveTable", _q("config", "type"): "string"}).text = sheets[0].name
    tables = ET.SubElement(view, _q("config", "config-item-map-named"), {_q("config", "name"): "Tables"})
    for sh in sheets:
        entry = ET.SubElement(tables, _q("config", "config-item-map-entry"), {_q("config", "name"): sh.name})
        for k, t, v in (
            ("VerticalSplitMode", "short", "2" if sh.freeze_rows > 0 else "0"),
            ("VerticalSplitPosition", "int", str(sh.freeze_rows)),
            ("ActiveSplitRange", "short", "2"),
            ("PositionBottom", "int", str(sh.freeze_rows)),
            ("ZoomValue", "int", "100"),
        ):
            ET.SubElement(entry, _q("config", "config-item"), {
                _q("config", "name"): k, _q("config", "type"): t}).text = v
    return ET.tostring(root, encoding="utf-8", xml_declaration=True)


def _estimate_column_widths(sh: _Sheet) -> list[float]:
    n_cols = len(sh.headers)
    widths = list(sh.min_widths_cm)
    for ci, hdr in enumerate(sh.headers):
        widths[ci] = max(widths[ci], len(hdr) * 0.24 + 0.8)
    for row in sh.rows + ([sh.footer_row] if sh.footer_row else []):
        ci = 0
        for cell in row:
            if ci >= n_cols:
                break
            if cell.colspan == 1:
                text = _format_cell_display(cell)
                est = min(max(len(line) for line in text.splitlines()) if text else 0, 80) * 0.21 + 0.65
                widths[ci] = max(widths[ci], est)
            ci += cell.colspan
    return [min(max(w, mn), mx) for w, mn, mx in zip(widths, sh.min_widths_cm, sh.max_widths_cm)]


def _format_cell_display(cell: _Cell) -> str:
    if cell.value == "" or cell.value is None:
        return ""
    if cell.kind == "int":
        return str(int(round(float(cell.value))))
    if cell.kind == "float":
        dec = 1 if cell.decimals is None else cell.decimals
        return f"{float(cell.value):.{dec}f}"
    return str(cell.value)


def _append_cell(row_el: ET.Element, cell: _Cell) -> None:
    attrs = {_q("table", "style-name"): cell.style}
    if cell.colspan > 1:
        attrs[_q("table", "number-columns-spanned")] = str(cell.colspan)
    if cell.formula:
        attrs[_q("table", "formula")] = cell.formula
    display = _format_cell_display(cell)
    if cell.kind in ("int", "float") and display != "":
        attrs[_q("office", "value-type")] = "float"
        attrs[_q("office", "value")] = str(int(round(float(cell.value))) if cell.kind == "int" else float(cell.value))
    elif display != "" or cell.formula:
        attrs[_q("office", "value-type")] = "string"
    cel = ET.SubElement(row_el, _q("table", "table-cell"), attrs)
    if display != "":
        for line in display.splitlines():
            ET.SubElement(cel, _q("text", "p")).text = line
    for _ in range(cell.colspan - 1):
        ET.SubElement(row_el, _q("table", "covered-table-cell"))


def _build_content_xml(sheets: Sequence[_Sheet]) -> bytes:
    root = ET.Element(_q("office", "document-content"), {_q("office", "version"): "1.2"})
    auto = ET.SubElement(root, _q("office", "automatic-styles"))

    # Row height styles
    for rname, height in (("r_title", "0.85cm"), ("r_sub", "0.60cm"), ("r_hdr", "0.72cm"), ("r_sec", "0.62cm")):
        st = ET.SubElement(auto, _q("style", "style"), {_q("style", "name"): rname, _q("style", "family"): "table-row"})
        ET.SubElement(st, _q("style", "table-row-properties"), {
            _q("style", "row-height"): height, _q("style", "use-optimal-row-height"): "true"})
    st_auto = ET.SubElement(auto, _q("style", "style"), {_q("style", "name"): "r_body", _q("style", "family"): "table-row"})
    ET.SubElement(st_auto, _q("style", "table-row-properties"), {_q("style", "use-optimal-row-height"): "true"})

    # Sheet column width styles
    col_style_names: list[list[str]] = []
    for si, sh in enumerate(sheets):
        names: list[str] = []
        for ci, w_cm in enumerate(_estimate_column_widths(sh)):
            cname = f"col_s{si}_c{ci}"
            st = ET.SubElement(auto, _q("style", "style"), {_q("style", "name"): cname, _q("style", "family"): "table-column"})
            ET.SubElement(st, _q("style", "table-column-properties"), {_q("style", "column-width"): f"{w_cm:.2f}cm"})
            names.append(cname)
        col_style_names.append(names)

    body = ET.SubElement(root, _q("office", "body"))
    spreadsheet = ET.SubElement(body, _q("office", "spreadsheet"))
    db_ranges: list[tuple[str, str]] = []

    for si, sh in enumerate(sheets):
        tbl = ET.SubElement(spreadsheet, _q("table", "table"), {_q("table", "name"): sh.name})
        for cname in col_style_names[si]:
            ET.SubElement(tbl, _q("table", "table-column"), {_q("table", "style-name"): cname})

        n_cols = len(sh.headers)
        # Rows 1-3 wrapped in table-header-rows so printed pages repeat headers cleanly
        hdr_grp = ET.SubElement(tbl, _q("table", "table-header-rows"))
        r1 = ET.SubElement(hdr_grp, _q("table", "table-row"), {_q("table", "style-name"): "r_title"})
        _append_cell(r1, _c_str(sh.title, style="banner_title", colspan=n_cols))
        r2 = ET.SubElement(hdr_grp, _q("table", "table-row"), {_q("table", "style-name"): "r_sub"})
        _append_cell(r2, _c_str(sh.subtitle, style="banner_sub", colspan=n_cols))
        if sh.headers and any(sh.headers):
            r3 = ET.SubElement(hdr_grp, _q("table", "table-row"), {_q("table", "style-name"): "r_hdr"})
            for h in sh.headers:
                _append_cell(r3, _c_str(h, style="col_header"))

        for row in sh.rows:
            is_sec = len(row) == 1 and row[0].style == "section_hdr"
            rel = ET.SubElement(tbl, _q("table", "table-row"),
                                {_q("table", "style-name"): "r_sec" if is_sec else "r_body"})
            for cell in row:
                _append_cell(rel, cell)

        if sh.footer_row:
            frel = ET.SubElement(tbl, _q("table", "table-row"), {_q("table", "style-name"): "r_sec"})
            for cell in sh.footer_row:
                _append_cell(frel, cell)

        if sh.autofilter and sh.rows:
            last_col = _col_letter(n_cols - 1)
            last_row = 3 + len(sh.rows)
            qname = f"'{sh.name}'" if " " in sh.name else sh.name
            db_ranges.append((f"filter_s{si}", f"{qname}.A3:{qname}.{last_col}{last_row}"))

    if db_ranges:
        dbr_el = ET.SubElement(spreadsheet, _q("table", "database-ranges"))
        for rname, addr in db_ranges:
            ET.SubElement(dbr_el, _q("table", "database-range"), {
                _q("table", "name"): rname,
                _q("table", "target-range-address"): addr,
                _q("table", "display-filter-buttons"): "true",
            })

    return ET.tostring(root, encoding="utf-8", xml_declaration=True)


# ---- sheet builders from PREW Repository --------------------------------
def _build_pin_mapping_sheet(
    nodes: list[Node],
    paths: list[TracePath],
    via_pairs: list[ViaPair],
    nets: dict[int, Net],
    reg: Registration | None,
    include: frozenset[Confidence],
) -> _Sheet:
    G = C.build_graph(nodes, paths, via_pairs, include)
    islands = C.find_islands(G)
    node_to_island = {k: comp for comp in islands for k in comp}
    node_by_id = {n.id: n for n in nodes if n.id is not None}
    ppmm = reg.pixels_per_mm if (reg and reg.has_mm) else None

    # Map each node -> paired via peer + offset
    via_peer: dict[int, tuple[int, str]] = {}
    for vp in via_pairs:
        fn, bn = node_by_id.get(vp.front_node_id), node_by_id.get(vp.back_node_id)
        if fn and bn:
            d = math.hypot(bn.x_px - fn.x_px, bn.y_px - fn.y_px)
            off = f" ({d:.1f} px)" if d > 0.05 else ""
            via_peer[fn.id] = (bn.id, f"N{bn.id} [B]{off}")
            via_peer[bn.id] = (fn.id, f"N{fn.id} [F]{off}")

    # Count attached non-rejected traces per node
    trace_deg: dict[int, int] = {}
    for p in paths:
        if p.status not in include:
            continue
        if p.start_node_id is not None:
            trace_deg[p.start_node_id] = trace_deg.get(p.start_node_id, 0) + 1
        if p.end_node_id is not None:
            trace_deg[p.end_node_id] = trace_deg.get(p.end_node_id, 0) + 1

    sorted_nodes = sorted(nodes, key=_node_sort_key)
    rows: list[list[_Cell]] = []
    for idx, n in enumerate(sorted_nodes):
        comp, _ = _parse_refdes_pin(n.label)
        net = nets.get(n.net_id)
        nkey = C.node_key(n.id)
        peers: list[str] = []
        if nkey in node_to_island:
            for other_k in sorted(node_to_island[nkey]):
                if other_k == nkey or G.nodes[other_k]["kind"] != "node":
                    continue
                od = G.nodes[other_k]
                tag = od["label"] or f"N{od['node_id']}"
                if tag not in peers:
                    peers.append(tag)
        conn_text = ", ".join(peers) if peers else ("(rejected)" if n.confidence is Confidence.REJECTED else "—")
        peer_text = via_peer[n.id][1] if n.id in via_peer else "—"

        xm, ym = n.x_mm, n.y_mm
        if (xm is None or ym is None) and reg and reg.has_mm:
            got = R.canvas_to_mm(reg, n.x_px, n.y_px)
            if got:
                xm, ym = got

        side_badge = "badge_front" if n.side is Side.FRONT else "badge_back"
        rows.append([
            _c_str(f"N{n.id}", _row_bg(idx, "cell_center")),
            _c_str(comp or "—", _row_bg(idx, "cell_bold")),
            _c_str(n.label or f"N{n.id}", _row_bg(idx, "cell_bold")),
            _c_str(n.type.value, _row_bg(idx, "cell_center")),
            _c_str(n.side.value.upper(), side_badge),
            _c_str(net.name if net else "(unassigned)", _row_bg(idx, "cell_bold" if net else "cell_text")),
            _c_str(conn_text, _row_bg(idx, "cell_text")),
            _c_str(peer_text, _row_bg(idx, "cell_center")),
            _c_num(trace_deg.get(n.id, 0), _row_bg(idx, "cell_int"), decimals=0),
            _c_num(n.x_px, _row_bg(idx, "cell_num_1"), decimals=1),
            _c_num(n.y_px, _row_bg(idx, "cell_num_1"), decimals=1),
            _c_num(xm, _row_bg(idx, "cell_num_3"), decimals=3),
            _c_num(ym, _row_bg(idx, "cell_num_3"), decimals=3),
            _c_str(n.confidence.value, _CONF_STYLE[n.confidence]),
            _c_str(n.evidence, _row_bg(idx, "cell_text")),
            _c_str(n.notes, _row_bg(idx, "cell_text")),
        ])

    headers = [
        "Node ID", "Component", "Pin / Label", "Feature Type", "Side", "Net",
        "Connected To (Island Peers)", "Via Peer", "Traces",
        "X (px)", "Y (px)", "X (mm)", "Y (mm)", "Confidence", "Evidence", "Notes",
    ]
    scale_note = f"Calibrated ({ppmm:.3f} px/mm)" if ppmm else "Pixel coordinates only (unscaled)"
    return _Sheet(
        name="Pin Mapping",
        headers=headers,
        title="Pin, Pad & Via Mapping",
        subtitle=f"{len(nodes)} total features · Sorted naturally by component/pin · {scale_note}",
        rows=rows,
        min_widths_cm=[1.8, 2.4, 3.0, 2.6, 1.7, 2.8, 4.6, 2.8, 1.7, 2.1, 2.1, 2.2, 2.2, 2.6, 3.8, 4.5],
        max_widths_cm=[2.5, 4.0, 5.0, 3.6, 2.2, 4.8, 9.5, 4.2, 2.2, 2.8, 2.8, 3.0, 3.0, 3.2, 7.5, 10.0],
    )


def _build_netlist_sheet(
    summary: C.ConnectivitySummary,
    nets: dict[int, Net],
    ppmm: float | None,
) -> _Sheet:
    shorted_nets = {nid for isl in summary.islands if isl.has_short for nid in isl.net_ids}
    rows: list[list[_Cell]] = []
    for idx, ns in enumerate(sorted(summary.nets, key=lambda s: _natural_key(s.name))):
        net_obj = nets.get(ns.net_id)
        status = net_obj.status if net_obj else Confidence.UNKNOWN
        if ns.net_id in shorted_nets:
            state, state_st = "SHORT", "badge_error"
        elif ns.is_split:
            state, state_st = "SPLIT", "badge_warning"
        elif ns.island_count == 0:
            state, state_st = "UNTRACED", "badge_unknown"
        else:
            state, state_st = "OK", "badge_ok"

        rnum = 4 + idx
        rows.append([
            _c_str(f"NET{ns.net_id}", _row_bg(idx, "cell_center")),
            _c_str(ns.name, _row_bg(idx, "cell_bold")),
            _c_str(status.value, _CONF_STYLE[status]),
            _c_num(ns.island_count, _row_bg(idx, "cell_int"), decimals=0),
            _c_str(state, state_st),
            _c_num(len(ns.node_ids), _row_bg(idx, "cell_int"), decimals=0),
            _c_num(len(ns.via_pair_ids), _row_bg(idx, "cell_int"), decimals=0),
            _c_num(len(ns.trace_ids), _row_bg(idx, "cell_int"), decimals=0),
            _c_num(ns.front_length.px, _row_bg(idx, "cell_num_1"), decimals=1),
            _c_num(ns.back_length.px, _row_bg(idx, "cell_num_1"), decimals=1),
            _c_num(ns.total_length.px, _row_bg(idx, "cell_num_1"), decimals=1,
                   formula=f"of:=[.I{rnum}]+[.J{rnum}]"),
            _c_num(ns.total_length.mm, _row_bg(idx, "cell_num_3"), decimals=3),
            _c_str(", ".join(ns.node_labels) if ns.node_labels else "—", _row_bg(idx, "cell_text")),
            _c_str(net_obj.notes if net_obj else "", _row_bg(idx, "cell_text")),
        ])

    footer = None
    if rows:
        last_r = 3 + len(rows)
        tot_nodes = sum(len(s.node_ids) for s in summary.nets)
        tot_vias = sum(len(s.via_pair_ids) for s in summary.nets)
        tot_tr = sum(len(s.trace_ids) for s in summary.nets)
        tot_f = sum(s.front_length.px for s in summary.nets)
        tot_b = sum(s.back_length.px for s in summary.nets)
        tot_mm = to_length(tot_f + tot_b, ppmm).mm
        footer = [
            _c_str("TOTAL", "footer_label", colspan=5),
            _c_num(tot_nodes, "footer_int", 0, formula=f"of:=SUM([.F4:.F{last_r}])"),
            _c_num(tot_vias, "footer_int", 0, formula=f"of:=SUM([.G4:.G{last_r}])"),
            _c_num(tot_tr, "footer_int", 0, formula=f"of:=SUM([.H4:.H{last_r}])"),
            _c_num(tot_f, "footer_num_1", 1, formula=f"of:=SUM([.I4:.I{last_r}])"),
            _c_num(tot_b, "footer_num_1", 1, formula=f"of:=SUM([.J4:.J{last_r}])"),
            _c_num(tot_f + tot_b, "footer_num_1", 1, formula=f"of:=SUM([.K4:.K{last_r}])"),
            _c_num(tot_mm, "footer_num_3", 3, formula=f"of:=SUM([.L4:.L{last_r}])" if ppmm else None),
            _c_str("", "footer_label", colspan=2),
        ]

    headers = [
        "Net ID", "Net Name", "Status", "Islands", "State",
        "Nodes", "Vias", "Traces", "Front (px)", "Back (px)",
        "Total (px)", "Total (mm)", "Connected Endpoints / Pins", "Notes",
    ]
    return _Sheet(
        name="Netlist",
        headers=headers,
        title="Electrical Netlist & Copper Length Summary",
        subtitle=f"{len(summary.nets)} nets across {len(summary.islands)} connected copper islands",
        rows=rows,
        min_widths_cm=[2.0, 3.2, 2.5, 1.9, 2.2, 1.8, 1.6, 1.8, 2.3, 2.3, 2.4, 2.4, 6.0, 4.0],
        max_widths_cm=[2.6, 5.5, 3.0, 2.4, 2.8, 2.4, 2.2, 2.4, 3.0, 3.0, 3.2, 3.2, 12.0, 9.0],
        footer_row=footer,
    )


def _build_traces_sheet(
    paths: list[TracePath],
    nodes: dict[int, Node],
    nets: dict[int, Net],
    ppmm: float | None,
) -> _Sheet:
    rows: list[list[_Cell]] = []
    tot_px = 0.0
    for idx, p in enumerate(sorted(paths, key=lambda t: (t.side.value, t.id or 0))):
        net = nets.get(p.net_id)
        sn = nodes.get(p.start_node_id) if p.start_node_id is not None else None
        en = nodes.get(p.end_node_id) if p.end_node_id is not None else None
        s_lbl = f"{sn.label or f'N{sn.id}'} (N{sn.id})" if sn else "[DANGLING]"
        e_lbl = f"{en.label or f'N{en.id}'} (N{en.id})" if en else "[DANGLING]"
        if sn and en:
            att, att_st = "Closed", "badge_ok"
        elif not sn and not en:
            att, att_st = "Both open", "badge_warning"
        else:
            att, att_st = ("Start open" if not sn else "End open"), "badge_warning"

        length = to_length(polyline_length(p.points), ppmm)
        tot_px += length.px
        p_start = f"{p.points[0][0]:.1f}, {p.points[0][1]:.1f}" if p.points else "—"
        p_end = f"{p.points[-1][0]:.1f}, {p.points[-1][1]:.1f}" if p.points else "—"
        poly_str = "; ".join(f"{x:.1f},{y:.1f}" for x, y in p.points)
        side_badge = "badge_front" if p.side is Side.FRONT else "badge_back"

        rows.append([
            _c_str(f"T{p.id}", _row_bg(idx, "cell_center")),
            _c_str(p.side.value.upper(), side_badge),
            _c_str(net.name if net else "(unassigned)", _row_bg(idx, "cell_bold" if net else "cell_text")),
            _c_str(s_lbl, _row_bg(idx, "cell_text")),
            _c_str(e_lbl, _row_bg(idx, "cell_text")),
            _c_str(att, att_st),
            _c_num(len(p.points), _row_bg(idx, "cell_int"), decimals=0),
            _c_num(length.px, _row_bg(idx, "cell_num_1"), decimals=1),
            _c_num(length.mm, _row_bg(idx, "cell_num_3"), decimals=3),
            _c_str(p_start, _row_bg(idx, "cell_mono")),
            _c_str(p_end, _row_bg(idx, "cell_mono")),
            _c_str(poly_str, _row_bg(idx, "cell_mono")),
            _c_str(p.status.value, _CONF_STYLE[p.status]),
            _c_str(p.evidence, _row_bg(idx, "cell_text")),
            _c_str(p.notes, _row_bg(idx, "cell_text")),
        ])

    footer = None
    if rows:
        last_r = 3 + len(rows)
        tot_mm = to_length(tot_px, ppmm).mm
        footer = [
            _c_str("TOTAL", "footer_label", colspan=7),
            _c_num(tot_px, "footer_num_1", 1, formula=f"of:=SUM([.H4:.H{last_r}])"),
            _c_num(tot_mm, "footer_num_3", 3, formula=f"of:=SUM([.I4:.I{last_r}])" if ppmm else None),
            _c_str("", "footer_label", colspan=6),
        ]

    headers = [
        "Trace ID", "Side", "Net", "Start Endpoint", "End Endpoint", "Attachment",
        "Pts", "Length (px)", "Length (mm)", "Start (x, y) px", "End (x, y) px",
        "Polyline Waypoints (px)", "Confidence", "Evidence", "Notes",
    ]
    return _Sheet(
        name="Trace Definitions",
        headers=headers,
        title="Copper Trace Segment Definitions",
        subtitle=f"{len(paths)} trace segments · Waypoints in continuous aligned canvas pixels",
        rows=rows,
        min_widths_cm=[2.0, 1.7, 2.8, 3.2, 3.2, 2.4, 1.4, 2.4, 2.4, 2.9, 2.9, 6.2, 2.5, 3.5, 4.0],
        max_widths_cm=[2.6, 2.2, 4.8, 5.2, 5.2, 3.0, 1.8, 3.0, 3.0, 3.6, 3.6, 11.0, 3.0, 7.0, 9.0],
        footer_row=footer,
    )


def _build_via_pairs_sheet(
    via_pairs: list[ViaPair],
    nodes: dict[int, Node],
    nets: dict[int, Net],
    ppmm: float | None,
) -> _Sheet:
    rows: list[list[_Cell]] = []
    offsets: list[float] = []
    for idx, vp in enumerate(via_pairs):
        fn = nodes.get(vp.front_node_id)
        bn = nodes.get(vp.back_node_id)
        lbl = (fn.label if fn and fn.label else (bn.label if bn and bn.label else f"VP{vp.id}"))
        f_net = nets.get(fn.net_id).name if (fn and fn.net_id in nets) else None
        b_net = nets.get(bn.net_id).name if (bn and bn.net_id in nets) else None
        if f_net and b_net and f_net != b_net:
            net_text, net_st = f"CONFLICT: {f_net} / {b_net}", "badge_error"
        else:
            net_text = f_net or b_net or "(unassigned)"
            net_st = _row_bg(idx, "cell_bold" if (f_net or b_net) else "cell_text")

        dx = (bn.x_px - fn.x_px) if (fn and bn) else None
        dy = (bn.y_px - fn.y_px) if (fn and bn) else None
        dist = math.hypot(dx, dy) if (dx is not None and dy is not None) else None
        if dist is not None:
            offsets.append(dist)
        dist_mm = to_length(dist, ppmm).mm if dist is not None else None
        rows.append([
            _c_str(f"VP{vp.id}", _row_bg(idx, "cell_center")),
            _c_str(lbl, _row_bg(idx, "cell_bold")),
            _c_str(net_text, net_st),
            _c_str(f"N{fn.id} ({fn.label or fn.type.value})" if fn else "—", _row_bg(idx, "cell_text")),
            _c_str(f"N{bn.id} ({bn.label or bn.type.value})" if bn else "—", _row_bg(idx, "cell_text")),
            _c_str(f"{fn.x_px:.1f}, {fn.y_px:.1f}" if fn else "—", _row_bg(idx, "cell_mono")),
            _c_str(f"{bn.x_px:.1f}, {bn.y_px:.1f}" if bn else "—", _row_bg(idx, "cell_mono")),
            _c_num(dx, _row_bg(idx, "cell_num_1"), decimals=1),
            _c_num(dy, _row_bg(idx, "cell_num_1"), decimals=1),
            _c_num(dist, _row_bg(idx, "cell_num_1"), decimals=1),
            _c_num(dist_mm, _row_bg(idx, "cell_num_3"), decimals=3),
            _c_str(vp.confidence.value, _CONF_STYLE[vp.confidence]),
        ])

    footer = None
    if rows:
        last_r = 3 + len(rows)
        avg_off = sum(offsets) / len(offsets) if offsets else 0.0
        avg_mm = to_length(avg_off, ppmm).mm if offsets else None
        footer = [
            _c_str("MEAN RESIDUAL OFFSET", "footer_label", colspan=9),
            _c_num(avg_off, "footer_num_1", 1, formula=f"of:=AVERAGE([.J4:.J{last_r}])"),
            _c_num(avg_mm, "footer_num_3", 3, formula=f"of:=AVERAGE([.K4:.K{last_r}])" if ppmm else None),
            _c_str("", "footer_label"),
        ]

    headers = [
        "Pair ID", "Label", "Net", "Front Node", "Back Node",
        "Front (x, y) px", "Back (x, y) px", "Delta X (px)", "Delta Y (px)",
        "Offset (px)", "Offset (mm)", "Confidence",
    ]
    return _Sheet(
        name="Via Pairs",
        headers=headers,
        title="Cross-Side Via & Through-Hole Pairs",
        subtitle=f"{len(via_pairs)} front <-> back transitions · Offset tracks residual alignment error",
        rows=rows,
        min_widths_cm=[1.9, 2.8, 3.0, 3.4, 3.4, 3.0, 3.0, 2.3, 2.3, 2.3, 2.3, 2.6],
        max_widths_cm=[2.5, 4.5, 5.2, 5.2, 5.2, 3.8, 3.8, 2.8, 2.8, 2.8, 3.0, 3.2],
        footer_row=footer,
    )


def _build_validation_sheet(issues: Sequence[Issue], include: frozenset[Confidence]) -> _Sheet:
    rows: list[list[_Cell]] = []
    if not issues:
        rows.append([
            _c_str("No structural connectivity issues detected under the active evidence filter.",
                   style="badge_ok", colspan=7)
        ])
    else:
        for idx, iss in enumerate(issues):
            rows.append([
                _c_num(idx + 1, _row_bg(idx, "cell_int"), decimals=0),
                _c_str(iss.severity.upper(), _SEV_STYLE.get(iss.severity, "badge_info")),
                _c_str(iss.code, _row_bg(idx, "cell_mono")),
                _c_str(iss.message, _row_bg(idx, "cell_text")),
                _c_str(", ".join(iss.refs), _row_bg(idx, "cell_mono")),
                _c_str("", _row_bg(idx, "cell_center")),
                _c_str("", _row_bg(idx, "cell_text")),
            ])
    inc_str = ", ".join(sorted(c.value for c in include))
    return _Sheet(
        name="Validation & Checks",
        headers=["#", "Severity", "Code", "Diagnostic Description", "Affected Refs",
                 "Bench Check Status", "Engineer Notes"],
        title="Structural Connectivity Validation & Bench Audit Log",
        subtitle=f"{len(issues)} findings · Evidence scope: {inc_str}",
        rows=rows,
        min_widths_cm=[1.4, 2.3, 3.4, 8.5, 4.0, 3.4, 5.5],
        max_widths_cm=[1.8, 2.8, 4.2, 13.0, 7.5, 4.5, 10.0],
        autofilter=bool(issues),
    )


def _build_registration_sheet(reg: Registration | None, control_points: list[ControlPoint]) -> _Sheet:
    enabled = [cp for cp in control_points if cp.enabled]
    fit = None
    if len(enabled) >= R.MIN_POINTS:
        try:
            fit = R.fit_back_to_front(
                [[p.front_x, p.front_y] for p in enabled],
                [[p.back_x, p.back_y] for p in enabled],
            )
        except R.RegistrationError:
            fit = None
    en_idx = {id(p): k for k, p in enumerate(enabled)}

    rows: list[list[_Cell]] = []
    for idx, cp in enumerate(control_points):
        res_v = loo_v = None
        if fit is not None and cp.enabled:
            k = en_idx[id(cp)]
            res_v = float(fit.residuals_px[k])
            if fit.loo_px is not None and math.isfinite(float(fit.loo_px[k])):
                loo_v = float(fit.loo_px[k])
        rows.append([
            _c_num(idx + 1, _row_bg(idx, "cell_int"), decimals=0),
            _c_str("YES" if cp.enabled else "NO", "badge_ok" if cp.enabled else "badge_unknown"),
            _c_str(cp.label or f"CP{idx + 1}", _row_bg(idx, "cell_bold")),
            _c_num(cp.front_x, _row_bg(idx, "cell_num_1"), decimals=1),
            _c_num(cp.front_y, _row_bg(idx, "cell_num_1"), decimals=1),
            _c_num(cp.back_x, _row_bg(idx, "cell_num_1"), decimals=1),
            _c_num(cp.back_y, _row_bg(idx, "cell_num_1"), decimals=1),
            _c_num(res_v, _row_bg(idx, "cell_num_3"), decimals=3),
            _c_num(loo_v, _row_bg(idx, "cell_num_3"), decimals=3),
        ])

    if not rows:
        rows.append([_c_str("No manual homography control points stored (pre-aligned or unregistered).",
                            style="badge_info", colspan=9)])

    sub = "No registration stored"
    if reg:
        rms = f"RMS {reg.rms_back:.3f} px" if reg.rms_back is not None else "identity"
        sub = f"Method: {reg.method} · Canvas: {reg.width} x {reg.height} px · {rms} · {len(enabled)}/{len(control_points)} active pairs"

    return _Sheet(
        name="Registration",
        headers=["#", "Enabled", "Label", "Front X (px)", "Front Y (px)",
                 "Back X (px)", "Back Y (px)", "Residual (px)", "LOO Error (px)"],
        title="Image Alignment Control Points & Accuracy Audit",
        subtitle=sub,
        rows=rows,
        min_widths_cm=[1.4, 2.0, 3.0, 2.6, 2.6, 2.6, 2.6, 2.8, 2.8],
        max_widths_cm=[1.8, 2.5, 4.8, 3.2, 3.2, 3.2, 3.2, 3.4, 3.4],
        autofilter=bool(control_points),
    )


def _build_overview_sheet(
    project_name: str,
    description: str,
    timestamp: str,
    reg: Registration | None,
    nodes: list[Node],
    nets: list[Net],
    paths: list[TracePath],
    via_pairs: list[ViaPair],
    control_points: list[ControlPoint],
    issues: Sequence[Issue],
    include: frozenset[Confidence],
) -> _Sheet:
    ppmm = reg.pixels_per_mm if (reg and reg.has_mm) else None
    rows: list[list[_Cell]] = []

    def _sec(title: str) -> None:
        rows.append([_c_str(title, style="section_hdr", colspan=4)])

    def _kv(idx: int, key: str, val: _Cell, note: str = "") -> None:
        rows.append([
            _c_str(key, _row_bg(idx, "cell_bold")),
            val,
            _c_str(note, _row_bg(idx, "cell_text"), colspan=2),
        ])

    _sec("1. Board Registration & Spatial Reference")
    if reg:
        _kv(0, "Alignment Method", _c_str(reg.method, "cell_center"),
            "Front image is reference canvas; back warped via homography")
        _kv(1, "Canvas Dimensions", _c_str(f"{reg.width} x {reg.height} px", "cell_mono_alt"),
            "Continuous px (+0.5 centre, +X right, +Y down)")
        scale_str = f"{ppmm:.4f} px/mm" if ppmm else "Unscaled (pixels only)"
        ext_note = (f"Extent: {reg.width / ppmm:.3f} x {reg.height / ppmm:.3f} mm; "
                    f"origin ({reg.xmin:.3f}, {reg.ymin:.3f}) mm (+X right, +Y up)"
                    if ppmm else "Set physical scale in Registration -> Set physical scale")
        _kv(2, "Physical Scale", _c_str(scale_str, "cell_mono"), ext_note)
        rms_str = (f"RMS {reg.rms_back:.3f} px / Max {reg.max_residual_back:.3f} px"
                   if reg.rms_back is not None and reg.max_residual_back is not None else "N/A (identity)")
        _kv(3, "Alignment Residuals", _c_str(rms_str, "cell_mono_alt"),
            f"{sum(1 for c in control_points if c.enabled)}/{len(control_points)} enabled control points")
    else:
        _kv(0, "Registration", _c_str("Not registered", "badge_warning"),
            "Register front/back images before final coordinate publication")

    _sec("2. Workbook Inventory & Live Metrics")
    n_last = 3 + len(nodes)
    t_last = 3 + len(paths)
    net_last = 3 + len(nets)
    vp_last = 3 + len(via_pairs)
    conf_counts = {c: sum(1 for n in nodes if n.confidence is c) for c in Confidence}

    _kv(0, "Total Nodes (Pins / Pads / Vias)",
        _c_num(len(nodes), "cell_int", 0,
               formula=f"of:=COUNTA(['Pin Mapping'.A4:.A{n_last}])" if nodes else None),
        "All annotated nodes across front and back")
    _kv(1, "Confirmed Nodes",
        _c_num(conf_counts[Confidence.CONFIRMED], "cell_int_alt", 0,
               formula=f"of:=COUNTIF(['Pin Mapping'.N4:.N{n_last}];\"confirmed\")" if nodes else None),
        "Verified by continuity / independent measurement")
    _kv(2, "Likely / Possible Nodes",
        _c_num(conf_counts[Confidence.LIKELY] + conf_counts[Confidence.POSSIBLE], "cell_int", 0,
               formula=(f"of:=COUNTIF(['Pin Mapping'.N4:.N{n_last}];\"likely\")+"
                        f"COUNTIF(['Pin Mapping'.N4:.N{n_last}];\"possible\")") if nodes else None),
        "Visual trace chain; candidate for bench confirmation")
    _kv(3, "Unknown / Rejected Nodes",
        _c_num(conf_counts[Confidence.UNKNOWN] + conf_counts[Confidence.REJECTED], "cell_int_alt", 0),
        f"{conf_counts[Confidence.UNKNOWN]} unknown, {conf_counts[Confidence.REJECTED]} rejected (retained negative evidence)")
    _kv(4, "Defined Nets",
        _c_num(len(nets), "cell_int", 0,
               formula=f"of:=COUNTA([Netlist.A4:.A{net_last}])" if nets else None),
        "Electrical nets listed on Netlist sheet")
    _kv(5, "Copper Trace Segments",
        _c_num(len(paths), "cell_int_alt", 0,
               formula=f"of:=COUNTA(['Trace Definitions'.A4:.A{t_last}])" if paths else None),
        f"Total traced length: {sum(polyline_length(p.points) for p in paths):.1f} px"
        + (f" ({sum(polyline_length(p.points) for p in paths) / ppmm:.3f} mm)" if ppmm else ""))
    _kv(6, "Via / Through-Hole Pairs",
        _c_num(len(via_pairs), "cell_int", 0,
               formula=f"of:=COUNTA(['Via Pairs'.A4:.A{vp_last}])" if via_pairs else None),
        "Front <-> back electrical layer transitions")
    n_err = sum(1 for i in issues if i.severity == "error")
    n_warn = sum(1 for i in issues if i.severity == "warning")
    n_info = sum(1 for i in issues if i.severity == "info")
    _kv(7, "Validation Findings",
        _c_str(f"{n_err} errors · {n_warn} warnings · {n_info} info",
               "badge_error" if n_err else ("badge_warning" if n_warn else "badge_ok")),
        "See Validation & Checks sheet for full audit trail")

    _sec("3. Evidence Confidence Legend")
    legend_rows = (
        (Confidence.CONFIRMED, "Verified by bench continuity / measurement plus visual trace chain"),
        (Confidence.LIKELY, "High-confidence visual inspection on clear copper / single-net island"),
        (Confidence.POSSIBLE, "Plausible routing or partial visibility; schedule bench verification"),
        (Confidence.UNKNOWN, "Not yet traced, obscured under IC, or suspected inner-layer connection"),
        (Confidence.REJECTED, "Disproved hypothesis retained for auditability; excluded from active netlist"),
    )
    for idx, (conf, meaning) in enumerate(legend_rows):
        rows.append([
            _c_str(conf.value, _CONF_STYLE[conf]),
            _c_str(meaning, _row_bg(idx, "cell_text"), colspan=3),
        ])

    inc_str = ", ".join(sorted(c.value for c in include))
    sub = f"Exported {timestamp} · Evidence filter: {inc_str}" + (f" · {description}" if description else "")
    return _Sheet(
        name="Overview",
        headers=["Field / Metric", "Value", "Engineering Notes", ""],
        title=f"{project_name} — PCB Reverse Engineering Workbook",
        subtitle=sub,
        rows=rows,
        min_widths_cm=[5.4, 4.6, 8.0, 4.5],
        max_widths_cm=[6.5, 6.5, 12.0, 6.5],
        freeze_rows=2,
        autofilter=False,
    )


def export_ods(
    repo: Repository,
    path: FsPath | str,
    *,
    include: frozenset[Confidence] = ANY_EVIDENCE,
    include_rejected: bool = True,
) -> FsPath:
    """Export a research-grade multi-sheet .ods workbook of pin mappings and trace definitions."""
    out_path = FsPath(path)
    if out_path.suffix.lower() != ".ods":
        out_path = out_path.with_suffix(".ods")

    info = repo.project_info()
    reg = repo.get_registration()
    ppmm = reg.pixels_per_mm if (reg and reg.has_mm) else None
    all_nodes = repo.nodes()
    all_paths = repo.paths()
    all_vias = repo.via_pairs()
    all_nets = repo.nets()
    control_points = repo.control_points()

    nodes = all_nodes if include_rejected else [n for n in all_nodes if n.confidence in include]
    paths = all_paths if include_rejected else [p for p in all_paths if p.status in include]
    vias = all_vias if include_rejected else [v for v in all_vias if v.confidence in include]

    net_map = {n.id: n for n in all_nets if n.id is not None}
    node_map = {n.id: n for n in all_nodes if n.id is not None}
    summary = C.extract_connectivity_summary(
        all_nodes, all_paths, all_vias, all_nets, include=include, pixels_per_mm=ppmm)
    timestamp = datetime.now(timezone.utc).isoformat(timespec="seconds")

    sheets = [
        _build_overview_sheet(
            info.name, info.description, timestamp, reg,
            nodes, all_nets, paths, vias, control_points, summary.issues, include,
        ),
        _build_pin_mapping_sheet(nodes, paths, vias, net_map, reg, include),
        _build_netlist_sheet(summary, net_map, ppmm),
        _build_traces_sheet(paths, node_map, net_map, ppmm),
        _build_via_pairs_sheet(vias, node_map, net_map, ppmm),
        _build_validation_sheet(summary.issues, include),
        _build_registration_sheet(reg, control_points),
    ]

    out_path.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(out_path, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        # OASIS ODF 1.2 §3.3: 'mimetype' MUST be first entry and stored uncompressed.
        zf.writestr("mimetype", _ODF_MIMETYPE.encode("ascii"), compress_type=zipfile.ZIP_STORED)
        zf.writestr("META-INF/manifest.xml", _build_manifest_xml())
        zf.writestr("meta.xml", _build_meta_xml(info.name, info.description, timestamp))
        zf.writestr("styles.xml", _build_styles_xml(info.name))
        zf.writestr("settings.xml", _build_settings_xml(sheets))
        zf.writestr("content.xml", _build_content_xml(sheets))

    return out_path
