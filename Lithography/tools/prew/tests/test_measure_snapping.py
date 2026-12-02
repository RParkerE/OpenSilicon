import pytest

from prew import geometry as M
from prew.geometry import hit_test_paths, snap_point
from prew.models import Node, NodeType, Side


def test_measure_basics():
    assert M.distance((0, 0), (3, 4)) == 5
    assert M.polyline_length([(0, 0), (3, 4), (3, 10)]) == 11
    assert M.polyline_length([(1, 1)]) == 0
    bb = M.bounding_box([(1, 5), (4, 2), (3, 9)])
    assert (bb.xmin, bb.ymin, bb.width, bb.height) == (1, 2, 3, 7)
    with pytest.raises(ValueError):
        M.bounding_box([])
    assert M.to_length(100, 20).mm == 5 and M.to_length(100, None).mm is None


def test_feature_count_with_bbox_and_side():
    nodes = [Node(i, t, s, x, 0) for i, (t, s, x) in enumerate(
        [(NodeType.VIA, Side.FRONT, 1), (NodeType.VIA, Side.BACK, 2), (NodeType.PAD, Side.FRONT, 50)])]
    assert M.feature_count(nodes) == {"via": 2, "pad": 1}
    assert M.feature_count(nodes, M.BBox(0, -1, 10, 1)) == {"via": 2}
    assert M.feature_count(nodes, side=Side.FRONT) == {"via": 1, "pad": 1}


def test_snap_priority_node_endpoint_grid():
    nodes, ends = [(1, 10.0, 10.0)], [(7, 12.0, 10.0)]
    r = snap_point(11, 10, radius=5, nodes=nodes, endpoints=ends, grid=8)
    assert (r.kind, r.ref_id, r.x) == ("node", 1, 10.0)
    r = snap_point(13, 10, radius=2, nodes=nodes, endpoints=ends, grid=8)
    assert (r.kind, r.ref_id) == ("endpoint", 7)
    r = snap_point(50.2, 18.5, radius=2, nodes=nodes, endpoints=ends, grid=8)
    assert (r.kind, r.x, r.y) == ("grid", 48, 16)
    assert snap_point(50.2, 18.5, radius=2).kind == "none"
    assert snap_point(11, 10, radius=5, nodes=nodes, snap_nodes=False).kind == "none"


def test_hit_test_paths_nearest_segment():
    paths = [(1, [(0, 0), (100, 0)]), (2, [(0, 10), (100, 10)])]
    assert hit_test_paths(paths, 50, 3, 5) == 1
    assert hit_test_paths(paths, 50, 8, 5) == 2
    assert hit_test_paths(paths, 50, 50, 5) is None
    assert hit_test_paths(paths, 130, 0, 5) is None          # beyond segment end
    # Deterministic first-match tie-breaking on coincident nodes and paths.
    r = snap_point(10, 10, radius=5, nodes=[(1, 10.0, 10.0), (2, 10.0, 10.0)])
    assert r.ref_id == 1
    assert hit_test_paths([(1, [(0, 0), (10, 0)]), (2, [(0, 0), (10, 0)])], 5, 0, 3) == 1
    # Invalid scale or non-finite grid guarded safely.
    assert M.to_length(50, -10.0).mm is None
    assert M.to_length(50, float("nan")).mm is None
    assert snap_point(10.3, 20.7, radius=1, grid=float("nan")).kind == "none"
