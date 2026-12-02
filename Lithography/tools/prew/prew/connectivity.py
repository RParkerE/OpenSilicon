"""Connectivity engine (NetworkX). Nodes = connection points, edges = trace segments / via links.

Evidence handling: every function takes/uses an `include` set of confidence grades,
so the same data answers "everything plausible" and "confirmed only". `rejected` is
excluded by default but never deleted from the database.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass
import math
from typing import Iterable, Mapping

import networkx as nx

from .geometry import Length, polyline_length, to_length
from .models import ANY_EVIDENCE, Confidence, Issue, Net, Node, NodeType, Path, Registration, Side, ViaPair
from .registration import canvas_to_mm

_NODE_PREFIX = "n"
_DANGLING_PREFIX = "d"
_TRACE_PREFIX = "p"
_VIA_PREFIX = "v"
_SEVERITY_ORDER = {"error": 0, "warning": 1, "info": 2}


def node_key(node_id: int) -> str:
    return f"{_NODE_PREFIX}{node_id}"


def _dangling_key(path_id: int, end: str) -> str:
    return f"{_DANGLING_PREFIX}{path_id}{end}"


def _format_net(net_id: int, net_names: Mapping[int, str] | None) -> str:
    if net_names and net_id in net_names:
        return net_names[net_id]
    return str(net_id)


def build_graph(nodes: Iterable[Node], paths: Iterable[Path], via_pairs: Iterable[ViaPair],
                include: frozenset[Confidence] = ANY_EVIDENCE) -> nx.MultiGraph:
    G = nx.MultiGraph()
    for n in nodes:
        if n.confidence in include:
            G.add_node(node_key(n.id), kind="node", node_id=n.id, type=n.type.value,
                       side=n.side.value, label=n.label, net_id=n.net_id,
                       x_px=n.x_px, y_px=n.y_px, confidence=n.confidence.value)
    for p in paths:
        if p.status not in include:
            continue
        ends: list[str] = []
        for which, nid, pt_idx in (("s", p.start_node_id, 0), ("e", p.end_node_id, -1)):
            key = node_key(nid) if nid is not None else None
            if key is None or key not in G:      # unattached or excluded endpoint
                key = _dangling_key(p.id, which)
                px = p.points[pt_idx][0] if p.points else None
                py = p.points[pt_idx][1] if p.points else None
                G.add_node(key, kind="dangling", node_id=None, type="", side=p.side.value,
                           label="", net_id=p.net_id, x_px=px, y_px=py, confidence="")
            ends.append(key)
        G.add_edge(*ends, key=f"{_TRACE_PREFIX}{p.id}", kind="trace", path_id=p.id,
                   side=p.side.value, net_id=p.net_id, status=p.status.value,
                   length_px=polyline_length(p.points))
    for v in via_pairs:
        a, b = node_key(v.front_node_id), node_key(v.back_node_id)
        if v.confidence in include and a in G and b in G:
            G.add_edge(a, b, key=f"{_VIA_PREFIX}{v.id}", kind="via", pair_id=v.id,
                       side="both", net_id=None, status=v.confidence.value, length_px=0.0)
    return G


def validate_graph(G: nx.MultiGraph, net_names: Mapping[int, str] | None = None) -> list[Issue]:
    """Structural sanity only; it does not decide what is electrically correct."""
    issues: list[Issue] = []
    comps = find_islands(G)
    net_to_comps: dict[int, list[int]] = {}
    for i, comp in enumerate(comps):
        nets = _component_nets(G, comp)
        for nid in nets:
            net_to_comps.setdefault(nid, []).append(i)
        if len(nets) > 1:
            joined = ", ".join(_format_net(n, net_names) for n in sorted(nets))
            issues.append(Issue("NET_SHORT", "error",
                                f"Connected copper joins {len(nets)} different nets: [{joined}]",
                                tuple(sorted(comp))))
        real = [k for k in comp if G.nodes[k]["kind"] == "node"]
        if len(real) >= 2 and not nets:
            issues.append(Issue("UNASSIGNED_ISLAND", "info",
                                f"{len(real)} connected nodes have no net assigned.",
                                tuple(sorted(real))))
        if len(comp) == 1 and real and G.nodes[real[0]]["type"] != NodeType.MOUNTING_HOLE.value:
            nd = G.nodes[real[0]]
            issues.append(Issue("ISOLATED_NODE", "info",
                                f"Node {nd['label'] or real[0]} ({nd['side']}) has no connections.",
                                (real[0],)))
    for nid, idx in net_to_comps.items():
        if len(idx) > 1:
            issues.append(Issue("NET_SPLIT", "warning",
                                f"Net {_format_net(nid, net_names)} spans {len(idx)} disconnected "
                                "islands (open or untraced).",
                                (f"net{nid}",)))
    for seg in find_disconnected_segments(G):
        ends = " & ".join(e for e, o in (("start", seg.start_open), ("end", seg.end_open)) if o)
        issues.append(Issue("DANGLING_PATH", "warning",
                            f"Trace {seg.path_id} has unattached {ends}.",
                            (f"{_TRACE_PREFIX}{seg.path_id}",)))
    # Check physical side consistency on traces and via pairs.
    for u, v, key, d in G.edges(keys=True, data=True):
        if d["kind"] == "trace":
            for end_key in (u, v):
                nd = G.nodes[end_key]
                if nd["kind"] == "node" and nd["side"] != d["side"]:
                    issues.append(Issue(
                        "SIDE_MISMATCH", "warning",
                        f"Trace {d['path_id']} ({d['side']}) attaches to node "
                        f"{nd['label'] or end_key} on {nd['side']} without a via.",
                        (key, end_key)))
        elif d["kind"] == "via":
            if G.nodes[u]["side"] == G.nodes[v]["side"]:
                issues.append(Issue(
                    "SIDE_MISMATCH", "warning",
                    f"Via pair {d['pair_id']} links two nodes on the same side ({G.nodes[u]['side']}).",
                    (key, u, v)))
    return sorted(issues, key=lambda i: (_SEVERITY_ORDER[i.severity], i.code, i.refs))


def find_islands(G: nx.MultiGraph) -> list[frozenset[str]]:
    """Connected components, largest first (isolated nodes are 1-element islands)."""
    return sorted((frozenset(c) for c in nx.connected_components(G)),
                  key=lambda c: (-len(c), min(c)))


@dataclass(frozen=True, slots=True)
class DisconnectedSegment:
    path_id: int
    start_open: bool
    end_open: bool


def find_disconnected_segments(G: nx.MultiGraph) -> list[DisconnectedSegment]:
    out: list[DisconnectedSegment] = []
    for u, v, _, d in G.edges(keys=True, data=True):
        if d["kind"] != "trace":
            continue
        pid = d["path_id"]
        s_key, e_key = _dangling_key(pid, "s"), _dangling_key(pid, "e")
        s = u == s_key or v == s_key
        e = u == e_key or v == e_key
        if s or e:
            out.append(DisconnectedSegment(pid, s, e))
    return sorted(out, key=lambda seg: seg.path_id)


def compute_trace_lengths(paths: Iterable[Path], pixels_per_mm: float | None = None,
                          include: frozenset[Confidence] = ANY_EVIDENCE) -> dict[int, Length]:
    return {p.id: to_length(polyline_length(p.points), pixels_per_mm)
            for p in paths if p.status in include}


def net_lengths(paths: Iterable[Path], pixels_per_mm: float | None = None,
                include: frozenset[Confidence] = ANY_EVIDENCE) -> dict[int | None, Length]:
    totals: dict[int | None, float] = {}
    for p in paths:
        if p.status not in include:
            continue
        totals[p.net_id] = totals.get(p.net_id, 0.0) + polyline_length(p.points)
    return {k: to_length(v, pixels_per_mm) for k, v in totals.items()}


def _component_nets(G: nx.MultiGraph, comp: Iterable[str]) -> set[int]:
    comp_set = set(comp)
    nets = {G.nodes[k]["net_id"] for k in comp_set if G.nodes[k]["net_id"] is not None}
    for _, _, d in G.edges(comp_set, data=True):
        if d["net_id"] is not None:
            nets.add(d["net_id"])
    return nets


def propagate_nets(G: nx.MultiGraph) -> dict[int, int]:
    """node_id -> net_id for unassigned nodes inside islands that carry exactly one net.

    Build G with a high evidence bar (e.g. LIKELY_OR_BETTER) before calling; this is an
    explicit, user-invoked inference, never automatic.
    """
    result: dict[int, int] = {}
    for comp in find_islands(G):
        nets = _component_nets(G, comp)
        if len(nets) != 1:
            continue
        (net,) = nets
        for k in comp:
            d = G.nodes[k]
            if d["kind"] == "node" and d["net_id"] is None:
                nid = d.get("node_id")
                result[int(nid) if nid is not None else int(k[len(_NODE_PREFIX):])] = net
    return result


# ---- structured hardware-inspection netlist extraction ------------------
@dataclass(frozen=True, slots=True)
class IslandSummary:
    """One electrically connected copper island spanning front/back via links."""
    island_index: int
    net_ids: tuple[int, ...]
    net_names: tuple[str, ...]
    node_ids: tuple[int, ...]
    node_labels: tuple[str, ...]
    via_pair_ids: tuple[int, ...]
    trace_ids: tuple[int, ...]
    sides: tuple[str, ...]
    total_length: Length
    dangling_count: int
    has_short: bool


@dataclass(frozen=True, slots=True)
class NetSummary:
    """Per-net connectivity, copper length by side, and split/short diagnostics."""
    net_id: int
    name: str
    island_count: int
    node_ids: tuple[int, ...]
    node_labels: tuple[str, ...]
    via_pair_ids: tuple[int, ...]
    trace_ids: tuple[int, ...]
    front_length: Length
    back_length: Length
    total_length: Length
    is_split: bool


@dataclass(frozen=True, slots=True)
class ConnectivitySummary:
    islands: tuple[IslandSummary, ...]
    nets: tuple[NetSummary, ...]
    issues: tuple[Issue, ...]

    def to_dict(self) -> dict:
        return {
            "islands": [asdict(i) for i in self.islands],
            "nets": [asdict(n) for n in self.nets],
            "issues": [asdict(i) for i in self.issues],
        }


def extract_connectivity_summary(
    nodes: Iterable[Node],
    paths: Iterable[Path],
    via_pairs: Iterable[ViaPair],
    nets: Iterable[Net] = (),
    include: frozenset[Confidence] = ANY_EVIDENCE,
    pixels_per_mm: float | None = None,
) -> ConnectivitySummary:
    """Extract lab-readable per-island and per-net connectivity summaries."""
    net_list = list(nets)
    net_names = {n.id: n.name for n in net_list if n.id is not None}
    G = build_graph(nodes, paths, via_pairs, include)
    issues = tuple(validate_graph(G, net_names=net_names))
    comps = find_islands(G)

    island_summaries: list[IslandSummary] = []
    net_islands: dict[int, int] = {}
    net_nodes: dict[int, set[tuple[int, str]]] = {}
    net_vias: dict[int, set[int]] = {}
    net_traces: dict[int, set[int]] = {}
    net_side_px: dict[int, dict[str, float]] = {}

    for idx, comp in enumerate(comps):
        comp_nets = sorted(_component_nets(G, comp))
        node_pairs: list[tuple[int, str]] = []
        dangling_count = 0
        sides_seen: set[str] = set()
        for k in comp:
            nd = G.nodes[k]
            if nd["kind"] == "node":
                nid = int(nd["node_id"])
                lbl = nd["label"] or f"{nd['type']}#{nid}"
                node_pairs.append((nid, lbl))
                sides_seen.add(nd["side"])
            elif nd["kind"] == "dangling":
                dangling_count += 1
        node_pairs.sort()

        trace_ids: set[int] = set()
        via_ids: set[int] = set()
        comp_px = 0.0
        for _, _, d in G.edges(comp, data=True):
            if d["kind"] == "trace":
                tid = int(d["path_id"])
                if tid not in trace_ids:
                    trace_ids.add(tid)
                    comp_px += float(d["length_px"])
                    sides_seen.add(d["side"])
                    if d["net_id"] is not None:
                        net_traces.setdefault(d["net_id"], set()).add(tid)
                        sb = net_side_px.setdefault(d["net_id"], {Side.FRONT.value: 0.0, Side.BACK.value: 0.0})
                        sb[d["side"]] = sb.get(d["side"], 0.0) + float(d["length_px"])
            elif d["kind"] == "via":
                via_ids.add(int(d["pair_id"]))

        for nid_net in comp_nets:
            net_islands[nid_net] = net_islands.get(nid_net, 0) + 1
            for npair in node_pairs:
                if G.nodes[node_key(npair[0])]["net_id"] == nid_net:
                    net_nodes.setdefault(nid_net, set()).add(npair)
            if len(comp_nets) == 1:
                net_vias.setdefault(nid_net, set()).update(via_ids)

        island_summaries.append(IslandSummary(
            island_index=idx,
            net_ids=tuple(comp_nets),
            net_names=tuple(_format_net(n, net_names) for n in comp_nets),
            node_ids=tuple(p[0] for p in node_pairs),
            node_labels=tuple(p[1] for p in node_pairs),
            via_pair_ids=tuple(sorted(via_ids)),
            trace_ids=tuple(sorted(trace_ids)),
            sides=tuple(sorted(sides_seen)),
            total_length=to_length(comp_px, pixels_per_mm),
            dangling_count=dangling_count,
            has_short=len(comp_nets) > 1,
        ))

    all_net_ids = sorted(set(net_names) | set(net_islands) | set(net_traces))
    net_summaries: list[NetSummary] = []
    for nid_net in all_net_ids:
        npairs = sorted(net_nodes.get(nid_net, ()))
        sb = net_side_px.get(nid_net, {})
        f_px = sb.get(Side.FRONT.value, 0.0)
        b_px = sb.get(Side.BACK.value, 0.0)
        ic = net_islands.get(nid_net, 0)
        net_summaries.append(NetSummary(
            net_id=nid_net,
            name=_format_net(nid_net, net_names),
            island_count=ic,
            node_ids=tuple(p[0] for p in npairs),
            node_labels=tuple(p[1] for p in npairs),
            via_pair_ids=tuple(sorted(net_vias.get(nid_net, ()))),
            trace_ids=tuple(sorted(net_traces.get(nid_net, ()))),
            front_length=to_length(f_px, pixels_per_mm),
            back_length=to_length(b_px, pixels_per_mm),
            total_length=to_length(f_px + b_px, pixels_per_mm),
            is_split=ic > 1,
        ))

    return ConnectivitySummary(
        islands=tuple(island_summaries),
        nets=tuple(net_summaries),
        issues=issues,
    )


# ---- Automated Lab Bench Triage & Probe Advisor -------------------------
_PRIORITY_ORDER = {"P0": 0, "P1": 1, "P2": 2, "P3": 3}


@dataclass(frozen=True, slots=True)
class BenchCheck:
    """Single actionable item for a lab lead, bench tech, or reverse engineer."""
    check_id: str
    priority: str                   # 'P0' | 'P1' | 'P2' | 'P3'
    role: str                       # 'Bench Tech' | 'Engineer' | 'Lab Lead'
    category: str
    title: str
    action: str
    side: str = "both"
    x_px: float | None = None
    y_px: float | None = None
    x_mm: float | None = None
    y_mm: float | None = None
    probe_pair: tuple[str, str] | None = None
    entity_refs: tuple[str, ...] = ()


@dataclass(frozen=True, slots=True)
class BenchMetrics:
    """Quantitative completion & health KPIs for lab leads."""
    total_nodes: int
    confirmed_nodes: int
    unconfirmed_nodes: int
    rejected_nodes: int
    node_confirmation_pct: float
    total_paths: int
    confirmed_paths: int
    dangling_paths: int
    trace_length_px: float
    trace_length_mm: float | None
    total_nets: int
    clean_nets: int
    shorted_nets: int
    split_nets: int
    unassigned_islands: int
    via_pair_count: int
    confirmed_via_pairs: int
    registration_method: str | None
    registration_rms_px: float | None
    registration_max_px: float | None
    has_scale: bool
    pixels_per_mm: float | None
    open_p0: int
    open_p1: int
    open_p2: int
    open_p3: int

    @property
    def total_open_checks(self) -> int:
        return self.open_p0 + self.open_p1 + self.open_p2 + self.open_p3


@dataclass(frozen=True, slots=True)
class BenchTriageReport:
    """Structured triage state separating what is confirmed from what needs work."""
    project_name: str
    metrics: BenchMetrics
    checks: tuple[BenchCheck, ...]
    summary: ConnectivitySummary

    def to_dict(self) -> dict:
        return {
            "project_name": self.project_name,
            "metrics": asdict(self.metrics),
            "checks": [asdict(c) for c in self.checks],
            "summary": self.summary.to_dict(),
        }

    def format_markdown(self) -> str:
        m = self.metrics
        lines = [
            f"# Lab Bench Triage Report — {self.project_name}",
            "",
            "## Progress & Quality KPIs",
            f"- **Node Confirmation:** {m.confirmed_nodes}/{m.total_nodes - m.rejected_nodes} "
            f"active ({m.node_confirmation_pct:.1f}% confirmed; {m.rejected_nodes} rejected)",
            f"- **Traces:** {m.total_paths} active ({m.confirmed_paths} confirmed, "
            f"{m.dangling_paths} dangling), total copper = "
            + (f"{m.trace_length_mm:.2f} mm ({m.trace_length_px:.0f} px)"
               if m.trace_length_mm is not None else f"{m.trace_length_px:.0f} px"),
            f"- **Nets:** {m.clean_nets}/{m.total_nets} clean "
            f"({m.shorted_nets} shorted, {m.split_nets} split, {m.unassigned_islands} unassigned islands)",
            f"- **Via Pairs:** {m.confirmed_via_pairs}/{m.via_pair_count} confirmed",
            f"- **Registration:** {m.registration_method or 'NONE'}"
            + (f" (RMS {m.registration_rms_px:.3f} px, max {m.registration_max_px:.3f} px)"
               if m.registration_rms_px is not None else "")
            + (f" · Scale {m.pixels_per_mm:.3f} px/mm" if m.has_scale and m.pixels_per_mm else " · Uncalibrated"),
            f"- **Open Checks:** {m.total_open_checks} total "
            f"(P0={m.open_p0}, P1={m.open_p1}, P2={m.open_p2}, P3={m.open_p3})",
            "",
            "## Prioritized Open Checks Queue",
        ]
        if not self.checks:
            lines.append("All active checks are resolved. Ready for lab sign-off.")
            return "\n".join(lines) + "\n"
        lines.append("| ID | Pri | Role | Category | Location | Action |")
        lines.append("|---|---|---|---|---|---|")
        for c in self.checks:
            loc = (
                f"{c.side} ({c.x_mm:.2f}, {c.y_mm:.2f} mm)"
                if c.x_mm is not None and c.y_mm is not None
                else (f"{c.side} ({c.x_px:.0f}, {c.y_px:.0f} px)"
                      if c.x_px is not None and c.y_px is not None else c.side)
            )
            lines.append(f"| {c.check_id} | {c.priority} | {c.role} | {c.category} | {loc} | {c.action} |")
        return "\n".join(lines) + "\n"


def _fmt_coord(x_px: float | None, y_px: float | None, x_mm: float | None, y_mm: float | None) -> str:
    if x_mm is not None and y_mm is not None:
        return f"({x_mm:.2f}, {y_mm:.2f} mm)"
    if x_px is not None and y_px is not None:
        return f"({x_px:.1f}, {y_px:.1f} px)"
    return "(unlocated)"


def _node_label(n: Node) -> str:
    return n.label or f"{n.type.value}#{n.id}"


def _node_coords(n: Node, reg: Registration | None) -> tuple[float, float, float | None, float | None]:
    xm, ym = n.x_mm, n.y_mm
    if (xm is None or ym is None) and reg is not None and reg.has_mm:
        res = canvas_to_mm(reg, n.x_px, n.y_px)
        if res is not None:
            xm, ym = res
    return n.x_px, n.y_px, xm, ym


def build_bench_triage(
    repo,
    include: frozenset[Confidence] = ANY_EVIDENCE,
) -> BenchTriageReport:
    """Analyze a project repository and produce an actionable lab triage & probe plan.

    Inspired by ``ericrihm/retrace`` (probe advisor) and hardware bench QA sheets:
    ranks every unresolved short, split net, dangling trace, unconfirmed bridge
    node/via, and unassigned copper island with concrete coordinates and suggested
    multimeter probe pairs.
    """
    info = repo.project_info()
    reg = repo.get_registration()
    ppmm = reg.pixels_per_mm if reg and reg.has_mm else None

    all_nodes = repo.nodes()
    all_paths = repo.paths()
    all_vias = repo.via_pairs()
    all_nets = repo.nets()

    node_by_id = {n.id: n for n in all_nodes if n.id is not None}
    path_by_id = {p.id: p for p in all_paths if p.id is not None}
    net_by_id = {n.id: n for n in all_nets if n.id is not None}

    active_nodes = [n for n in all_nodes if n.confidence in include]
    active_paths = [p for p in all_paths if p.status in include]
    active_vias = [v for v in all_vias if v.confidence in include]

    G = build_graph(all_nodes, all_paths, all_vias, include)
    summary = extract_connectivity_summary(
        all_nodes, all_paths, all_vias, all_nets, include=include, pixels_per_mm=ppmm
    )

    raw_checks: list[dict] = []

    # 0. Registration / Calibration readiness checks
    if reg is None:
        raw_checks.append(dict(
            priority="P1", role="Lab Lead", category="NO_REGISTRATION",
            title="Board images are not registered",
            action="Run front<->back registration (CLI `prew auto-align` or GUI Register dialog) with >=6 fiducials.",
            side="both", x_px=None, y_px=None, x_mm=None, y_mm=None,
            probe_pair=None, entity_refs=("registration",),
        ))
    elif not reg.has_mm:
        raw_checks.append(dict(
            priority="P2", role="Engineer", category="NO_SCALE",
            title="Physical millimetre scale is uncalibrated",
            action="Calibrate px/mm against a known IC pitch or board ruler so probe coordinates and trace lengths report in mm.",
            side="both", x_px=None, y_px=None, x_mm=None, y_mm=None,
            probe_pair=None, entity_refs=("registration",),
        ))

    # 1. P0 — Shorted nets (different nets merged on one connected island)
    shorted_net_ids: set[int] = set()
    for isl in summary.islands:
        if not isl.has_short:
            continue
        shorted_net_ids.update(isl.net_ids)
        # Pick one representative probe node from each of the first two conflicting nets.
        reps: list[Node] = []
        for net_id in isl.net_ids[:2]:
            for nid in isl.node_ids:
                nd = node_by_id.get(nid)
                if nd is not None and nd.net_id == net_id:
                    reps.append(nd)
                    break
        probe_pair: tuple[str, str] | None = None
        xp = yp = xm = ym = None
        side = isl.sides[0] if len(isl.sides) == 1 else "both"
        if len(reps) >= 2:
            a, b = reps[0], reps[1]
            xp, yp, xm, ym = _node_coords(a, reg)
            bx, by, bxm, bym = _node_coords(b, reg)
            probe_pair = (_node_label(a), _node_label(b))
            action = (
                f"Measure resistance between {_node_label(a)} {_fmt_coord(xp, yp, xm, ym)} and "
                f"{_node_label(b)} {_fmt_coord(bx, by, bxm, bym)} to resolve shorted nets "
                f"{list(isl.net_names)}."
            )
        else:
            action = f"Audit island #{isl.island_index} traces/vias merging nets {list(isl.net_names)}."
        raw_checks.append(dict(
            priority="P0", role="Bench Tech", category="NET_SHORT",
            title=f"Short between nets {', '.join(isl.net_names)}",
            action=action, side=side, x_px=xp, y_px=yp, x_mm=xm, y_mm=ym,
            probe_pair=probe_pair,
            entity_refs=tuple(f"node:{nid}" for nid in isl.node_ids[:6]),
        ))

    # 2. P1 — Split nets (same net spread across >=2 disconnected islands)
    split_net_ids: set[int] = set()
    for ns in summary.nets:
        if not ns.is_split:
            continue
        split_net_ids.add(ns.net_id)
        # Find closest pair of nodes belonging to different islands of this net for probing.
        net_islands = [isl for isl in summary.islands if ns.net_id in isl.net_ids]
        best_pair: tuple[Node, Node, float] | None = None
        for i in range(len(net_islands)):
            for j in range(i + 1, len(net_islands)):
                for nid_a in net_islands[i].node_ids:
                    na = node_by_id.get(nid_a)
                    if na is None or na.net_id != ns.net_id:
                        continue
                    for nid_b in net_islands[j].node_ids:
                        nb = node_by_id.get(nid_b)
                        if nb is None or nb.net_id != ns.net_id:
                            continue
                        d = math.hypot(nb.x_px - na.x_px, nb.y_px - na.y_px)
                        if best_pair is None or d < best_pair[2]:
                            best_pair = (na, nb, d)
        probe_pair = None
        xp = yp = xm = ym = None
        if best_pair is not None:
            a, b, _ = best_pair
            xp, yp, xm, ym = _node_coords(a, reg)
            bx, by, bxm, bym = _node_coords(b, reg)
            probe_pair = (_node_label(a), _node_label(b))
            action = (
                f"Beep-test continuity between {_node_label(a)} {_fmt_coord(xp, yp, xm, ym)} and "
                f"{_node_label(b)} {_fmt_coord(bx, by, bxm, bym)} ({ns.island_count} islands on net {ns.name}); "
                f"if continuous, add missing copper trace or inner-layer link."
            )
            side = a.side.value if a.side == b.side else "both"
        else:
            action = f"Net {ns.name} spans {ns.island_count} disconnected islands; trace missing bridge or inner-layer connection."
            side = "both"
        raw_checks.append(dict(
            priority="P1", role="Bench Tech", category="NET_SPLIT",
            title=f"Split net {ns.name} ({ns.island_count} disconnected islands)",
            action=action, side=side, x_px=xp, y_px=yp, x_mm=xm, y_mm=ym,
            probe_pair=probe_pair, entity_refs=(f"net:{ns.net_id}",),
        ))

    # 3. P1 — Physical side mismatches from ERC
    for iss in summary.issues:
        if iss.code != "SIDE_MISMATCH":
            continue
        raw_checks.append(dict(
            priority="P1", role="Engineer", category="SIDE_MISMATCH",
            title="Layer/side mismatch on trace or via pair",
            action=iss.message, side="both", x_px=None, y_px=None, x_mm=None, y_mm=None,
            probe_pair=None, entity_refs=tuple(iss.entities),
        ))

    # 4. P2 — Dangling traces (open ends that likely terminate at an unmapped via/pad)
    dangling_path_ids: set[int] = set()
    for p in active_paths:
        if p.id is None or not p.points:
            continue
        missing: list[tuple[str, tuple[float, float]]] = []
        if p.start_node_id is None:
            missing.append(("start", p.points[0]))
        if p.end_node_id is None:
            missing.append(("end", p.points[-1]))
        if not missing:
            continue
        dangling_path_ids.add(p.id)
        end_name, (ex, ey) = missing[0]
        xm, ym = (canvas_to_mm(reg, ex, ey) if reg and reg.has_mm else (None, None)) or (None, None)
        net_lbl = net_by_id[p.net_id].name if p.net_id in net_by_id else "unassigned"
        raw_checks.append(dict(
            priority="P2", role="Engineer", category="DANGLING_PATH",
            title=f"Trace #{p.id} ({net_lbl}) has open {end_name} endpoint",
            action=(
                f"Inspect {p.side.value} copper at {_fmt_coord(ex, ey, xm, ym)} where trace #{p.id} "
                f"ends open — snap to pad/via or check for hidden inner-layer via."
            ),
            side=p.side.value, x_px=ex, y_px=ey, x_mm=xm, y_mm=ym,
            probe_pair=None, entity_refs=(f"path:{p.id}",),
        ))

    # 5. P2 — Unconfirmed via pairs (cross-layer hops need beep verification)
    for vp in active_vias:
        if vp.confidence is Confidence.CONFIRMED:
            continue
        fn = node_by_id.get(vp.front_node_id)
        bn = node_by_id.get(vp.back_node_id)
        if fn is None or bn is None:
            continue
        xp, yp, xm, ym = _node_coords(fn, reg)
        raw_checks.append(dict(
            priority="P2", role="Bench Tech", category="UNCONFIRMED_VIA_PAIR",
            title=f"Unconfirmed via pair {_node_label(fn)} <-> {_node_label(bn)}",
            action=(
                f"Verify through-board continuity between front {_node_label(fn)} and back {_node_label(bn)} "
                f"at {_fmt_coord(xp, yp, xm, ym)} (currently {vp.confidence.value})."
            ),
            side="both", x_px=xp, y_px=yp, x_mm=xm, y_mm=ym,
            probe_pair=(_node_label(fn), _node_label(bn)),
            entity_refs=(f"via_pair:{vp.id}", f"node:{fn.id}", f"node:{bn.id}"),
        ))

    # 6. P2/P3 — Unconfirmed active nodes (high-degree bridges = P2, leaves = P3)
    for n in active_nodes:
        if n.confidence is Confidence.CONFIRMED or n.id is None:
            continue
        deg = G.degree(node_key(n.id)) if node_key(n.id) in G else 0
        xp, yp, xm, ym = _node_coords(n, reg)
        if deg >= 2:
            raw_checks.append(dict(
                priority="P2", role="Bench Tech", category="UNCONFIRMED_BRIDGE",
                title=f"Unconfirmed junction/bridge node {_node_label(n)} (deg {deg})",
                action=(
                    f"Verify {_node_label(n)} ({n.type.value}, {n.side.value}) at {_fmt_coord(xp, yp, xm, ym)} — "
                    f"bridges {deg} copper connections and is still marked {n.confidence.value}."
                ),
                side=n.side.value, x_px=xp, y_px=yp, x_mm=xm, y_mm=ym,
                probe_pair=None, entity_refs=(f"node:{n.id}",),
            ))
        elif deg == 0:
            raw_checks.append(dict(
                priority="P3", role="Engineer", category="ISOLATED_NODE",
                title=f"Isolated node {_node_label(n)} has no attached traces/vias",
                action=(
                    f"Trace copper leaving {_node_label(n)} ({n.side.value}) at {_fmt_coord(xp, yp, xm, ym)} "
                    f"or confirm NC / no-connect."
                ),
                side=n.side.value, x_px=xp, y_px=yp, x_mm=xm, y_mm=ym,
                probe_pair=None, entity_refs=(f"node:{n.id}",),
            ))

    # 7. P3 — Unassigned multi-element islands (connected copper with no net name yet)
    unassigned_islands = 0
    for isl in summary.islands:
        if isl.net_ids:
            continue
        if len(isl.node_ids) + len(isl.trace_ids) < 2:
            continue
        unassigned_islands += 1
        first_node = node_by_id.get(isl.node_ids[0]) if isl.node_ids else None
        xp = yp = xm = ym = None
        if first_node is not None:
            xp, yp, xm, ym = _node_coords(first_node, reg)
        raw_checks.append(dict(
            priority="P3", role="Engineer", category="UNASSIGNED_ISLAND",
            title=f"Unassigned copper island #{isl.island_index} ({len(isl.node_ids)} nodes, {len(isl.trace_ids)} traces)",
            action=(
                f"Assign a net name to connected copper group "
                f"[{', '.join(isl.node_labels[:4]) or f'island #{isl.island_index}'}] "
                f"near {_fmt_coord(xp, yp, xm, ym)}."
            ),
            side=isl.sides[0] if len(isl.sides) == 1 else "both",
            x_px=xp, y_px=yp, x_mm=xm, y_mm=ym,
            probe_pair=None, entity_refs=tuple(f"node:{nid}" for nid in isl.node_ids[:4]),
        ))

    raw_checks.sort(key=lambda c: (_PRIORITY_ORDER[c["priority"]], c["category"], c["title"]))
    checks = tuple(
        BenchCheck(check_id=f"CHK-{i:03d}", **item)
        for i, item in enumerate(raw_checks, start=1)
    )

    confirmed_nodes = sum(1 for n in active_nodes if n.confidence is Confidence.CONFIRMED)
    rejected_nodes = sum(1 for n in all_nodes if n.confidence is Confidence.REJECTED)
    active_node_count = len(active_nodes)
    confirmed_paths = sum(1 for p in active_paths if p.status is Confidence.CONFIRMED)
    total_trace_px = sum(polyline_length(p.points) for p in active_paths)
    total_trace_len = to_length(total_trace_px, ppmm)
    confirmed_vias = sum(1 for v in active_vias if v.confidence is Confidence.CONFIRMED)

    clean_nets = sum(
        1 for n in all_nets
        if n.id is not None and n.id not in shorted_net_ids and n.id not in split_net_ids
    )
    pri_counts = {p: sum(1 for c in checks if c.priority == p) for p in ("P0", "P1", "P2", "P3")}

    metrics = BenchMetrics(
        total_nodes=len(all_nodes),
        confirmed_nodes=confirmed_nodes,
        unconfirmed_nodes=active_node_count - confirmed_nodes,
        rejected_nodes=rejected_nodes,
        node_confirmation_pct=(100.0 * confirmed_nodes / active_node_count) if active_node_count else 100.0,
        total_paths=len(active_paths),
        confirmed_paths=confirmed_paths,
        dangling_paths=len(dangling_path_ids),
        trace_length_px=total_trace_len.px,
        trace_length_mm=total_trace_len.mm,
        total_nets=len(all_nets),
        clean_nets=clean_nets,
        shorted_nets=len(shorted_net_ids),
        split_nets=len(split_net_ids),
        unassigned_islands=unassigned_islands,
        via_pair_count=len(active_vias),
        confirmed_via_pairs=confirmed_vias,
        registration_method=reg.method if reg else None,
        registration_rms_px=reg.rms_back if reg else None,
        registration_max_px=reg.max_residual_back if reg else None,
        has_scale=bool(reg and reg.has_mm),
        pixels_per_mm=ppmm,
        open_p0=pri_counts["P0"],
        open_p1=pri_counts["P1"],
        open_p2=pri_counts["P2"],
        open_p3=pri_counts["P3"],
    )

    return BenchTriageReport(
        project_name=info.name,
        metrics=metrics,
        checks=checks,
        summary=summary,
    )

