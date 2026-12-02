from prew import connectivity as C
from prew.geometry import polyline_length
from prew.models import (CONFIRMED_ONLY, Confidence, LIKELY_OR_BETTER, NodeType, Side)


def board(project):
    """A--t1--B  via(F)~via(B)  --t2(back)--C   plus: D isolated, dangling t3 from C."""
    gnd, vcc = project.create_net("GND"), project.create_net("VCC")
    n = lambda lbl, x, side=Side.FRONT, **k: project.create_node(NodeType.PAD, side, x, 0, lbl, **k)
    A = n("A", 0, net_id=gnd, confidence=Confidence.CONFIRMED)
    B = n("B", 10, confidence=Confidence.CONFIRMED)
    project.create_via_pair(NodeType.VIA, Side.FRONT, 20, 0, "V", Confidence.CONFIRMED)
    pair = project.repo.via_pairs()[0]
    Cn = n("C", 40, Side.BACK, confidence=Confidence.POSSIBLE)
    D = n("D", 90)
    project.create_path(Side.FRONT, [(0, 0), (10, 0)], gnd, Confidence.CONFIRMED, A, B)
    project.create_path(Side.FRONT, [(10, 0), (20, 0)], gnd, Confidence.CONFIRMED, B, pair.front_node_id)
    project.create_path(Side.BACK, [(20, 0), (40, 0)], None, Confidence.LIKELY, pair.back_node_id, Cn)
    t3 = project.create_path(Side.BACK, [(40, 0), (40, 30)], None, Confidence.POSSIBLE, Cn, None)
    return dict(gnd=gnd, vcc=vcc, A=A, B=B, C=Cn, D=D, t3=t3, pair=pair)


def graph(project, inc=C.ANY_EVIDENCE):
    r = project.repo
    return C.build_graph(r.nodes(), r.paths(), r.via_pairs(), inc)


def test_islands_via_joins_sides(project):
    b = board(project)
    G = graph(project)
    islands = C.find_islands(G)
    big = islands[0]
    assert {f"n{b['A']}", f"n{b['B']}", f"n{b['C']}"} <= big      # crosses front->via->back
    assert any(c == {f"n{b['D']}"} for c in islands)


def test_dangling_segments(project):
    b = board(project)
    segs = C.find_disconnected_segments(graph(project))
    assert [(s.path_id, s.start_open, s.end_open) for s in segs] == [(b["t3"], False, True)]


def test_confidence_filter_changes_connectivity(project):
    b = board(project)
    G = graph(project, CONFIRMED_ONLY)
    assert f"n{b['C']}" not in G                                  # POSSIBLE node excluded
    assert not any(d["kind"] == "trace" and d["status"] != "confirmed" for *_, d in G.edges(data=True))
    big = C.find_islands(G)[0]
    assert {f"n{b['A']}", f"n{b['B']}"} <= big


def test_rejected_excluded_but_retained(project):
    b = board(project)
    project.repo.update_path(b["t3"], status=Confidence.REJECTED)
    assert not C.find_disconnected_segments(graph(project))
    assert project.repo.get_path(b["t3"]).status is Confidence.REJECTED


def test_validate_flags_short_split_and_dangling(project):
    b = board(project)
    project.repo.update_node(b["C"], net_id=b["vcc"])             # VCC node on GND copper
    codes = {i.code for i in C.validate_graph(graph(project))}
    assert {"NET_SHORT", "DANGLING_PATH", "ISOLATED_NODE"} <= codes
    project.repo.update_node(b["C"], net_id=None)
    project.repo.update_node(b["D"], net_id=b["gnd"])             # same net, two islands
    codes = {i.code for i in C.validate_graph(graph(project))}
    assert "NET_SPLIT" in codes and "NET_SHORT" not in codes


def test_propagate_nets_only_into_single_net_islands(project):
    b = board(project)
    m = C.propagate_nets(graph(project, LIKELY_OR_BETTER))
    assert m == {b["pair"].back_node_id: b["gnd"]}                # back via inherits GND across the via link
    project.repo.update_node(b["pair"].back_node_id, net_id=b["vcc"])   # two nets -> ambiguous, no inference
    assert C.propagate_nets(graph(project, LIKELY_OR_BETTER)) == {}


def test_trace_lengths_and_net_totals(project):
    board(project)
    paths = project.repo.paths()
    lens = C.compute_trace_lengths(paths, pixels_per_mm=10.0)
    assert lens[paths[0].id].px == 10 and lens[paths[0].id].mm == 1.0
    tot = C.net_lengths(paths)
    assert tot[None].px == polyline_length(paths[2].points) + polyline_length(paths[3].points)
    assert C.compute_trace_lengths(paths)[paths[0].id].mm is None
    # Rejected paths are excluded by default from trace and net length totals.
    project.repo.update_path(paths[3].id, status=Confidence.REJECTED)
    updated_paths = project.repo.paths()
    assert paths[3].id not in C.compute_trace_lengths(updated_paths)
    assert C.net_lengths(updated_paths)[None].px == polyline_length(paths[2].points)


def test_dangling_coords_side_mismatch_and_connectivity_summary(project):
    from prew import export as reports
    b = board(project)
    G = graph(project)
    d_key = f"d{b['t3']}e"
    assert (G.nodes[d_key]["x_px"], G.nodes[d_key]["y_px"]) == (40, 30)

    # Cross-side trace attachment is flagged as SIDE_MISMATCH.
    bad_trace = project.create_path(Side.FRONT, [(0, 0), (40, 0)], b["gnd"],
                                    Confidence.CONFIRMED, b["A"], b["C"])
    codes = {i.code for i in C.validate_graph(graph(project))}
    assert "SIDE_MISMATCH" in codes
    project.repo.delete_path(bad_trace)

    # Net names render cleanly in NET_SHORT without cascading replacement bugs.
    n1 = project.create_net("2")
    n2 = project.create_net("VCC_MAIN")
    project.repo.update_node(b["A"], net_id=n1)
    project.repo.update_node(b["B"], net_id=n2)
    rep = reports.connectivity_report(project.repo)
    assert "VCC_MAIN" in rep and "NET_SHORT" in rep

    summary = C.extract_connectivity_summary(
        project.repo.nodes(), project.repo.paths(), project.repo.via_pairs(),
        project.repo.nets(), pixels_per_mm=10.0)
    assert summary.islands and summary.nets
    d = summary.to_dict()
    assert "islands" in d and "nets" in d and "issues" in d
    assert "Netlist summary:" in reports.netlist_report(project.repo, ppmm=10.0)
