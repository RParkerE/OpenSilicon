import json
import sqlite3

import networkx as nx

from prew import export
legacy = export
from prew.models import Confidence, NodeType, Side
from prew.project import Project
from tests.test_connectivity import board


def snapshot(repo):
    d = export.project_to_dict(repo)
    return {k: d[k] for k in ("nets", "nodes", "via_pairs", "paths")}


def strip_ids(d):
    def norm(rows, drop):
        return [{k: v for k, v in r.items() if k not in drop} for r in rows]
    return {"nets": norm(d["nets"], {"id"}), "nodes": norm(d["nodes"], {"id", "net_id"}),
            "paths": norm(d["paths"], {"id", "net_id", "start_node_id", "end_node_id"}),
            "via_pairs": len(d["via_pairs"])}


def test_json_roundtrip_preserves_everything(project, tmp_path):
    board(project)
    f = tmp_path / "out.json"
    export.export_json(project.repo, f)
    data = json.loads(f.read_text())
    assert data["format"] == "prew-1" and data["nodes"][0]["confidence"] in {c.value for c in Confidence}
    other = Project.create(tmp_path, "copy")
    counts = export.restore_annotations(other, data)
    assert counts == {"nets": 2, "nodes": 6, "paths": 4, "via_pairs": 1}
    assert strip_ids(snapshot(other.repo)) == strip_ids(snapshot(project.repo))
    pair = other.repo.via_pairs()[0]                       # references remapped, not copied
    assert other.repo.get_node(pair.front_node_id).side is Side.FRONT
    assert other.repo.paths()[0].start_node_id in {n.id for n in other.repo.nodes()}
    other.close()


def test_restore_rejects_unknown_format(project):
    import pytest
    with pytest.raises(ValueError):
        export.restore_annotations(project, {"format": "nope"})


def test_csv_files(project, tmp_path):
    board(project)
    files = export.export_csv(project.repo, tmp_path / "csv")
    assert {f.name for f in files} == {"nodes.csv", "nets.csv", "paths.csv", "via_pairs.csv"}
    rows = (tmp_path / "csv" / "paths.csv").read_text().splitlines()
    assert len(rows) == 5 and "0.00 0.00;10.00 0.00" in rows[1]


def test_graphml_readable(project, tmp_path):
    board(project)
    p = tmp_path / "g.graphml"
    export.export_graphml(project.repo, p)
    G = nx.read_graphml(p)
    assert G.number_of_nodes() >= 5 and G.number_of_edges() == 5


def test_legacy_workbench_db_import(project, tmp_path):
    old = tmp_path / "old.sqlite3"
    c = sqlite3.connect(old)
    c.executescript("""
    CREATE TABLE nets(id TEXT, name TEXT, color TEXT, status TEXT);
    CREATE TABLE nodes(id TEXT, kind TEXT, label TEXT, side TEXT, x REAL, y REAL, linked_id TEXT, net_id TEXT, status TEXT);
    CREATE TABLE paths(id TEXT, net_id TEXT, side TEXT, start_node TEXT, end_node TEXT, status TEXT);
    CREATE TABLE path_points(path_id TEXT, seq INTEGER, x REAL, y REAL);
    INSERT INTO nets VALUES('n1','SIG','#ff0000','suspected');
    INSERT INTO nodes VALUES('a','pin','U1.1','front',1,1,NULL,'n1','unverified');
    INSERT INTO nodes VALUES('v1','via','V1','front',5,5,'L','n1','unverified');
    INSERT INTO nodes VALUES('v2','via','V1','back',5,5,'L','n1','unverified');
    INSERT INTO paths VALUES('p','n1','front','a','v1','confirmed');
    INSERT INTO path_points VALUES('p',0,1,1),('p',1,5,5);
    """)
    c.commit(); c.close()
    counts = legacy.import_workbench_db(project, old)
    assert counts == {"nets": 1, "nodes": 3, "paths": 1, "via_pairs": 1}
    assert project.repo.nets()[0].status is Confidence.POSSIBLE
    p = project.repo.paths()[0]
    assert p.status is Confidence.CONFIRMED and p.start_node_id is not None and len(p.points) == 2


def test_legacy_viewer_json_import(project, tmp_path):
    f = tmp_path / "a.json"
    f.write_text(json.dumps({"pins": [{"name": "IC1 · 12", "x": 3, "y": 4, "status": "confirmed"}],
                             "traces": [{"name": "RESET", "status": "suspected",
                                         "points": [{"x": 0, "y": 0}, {"x": 9, "y": 9}]}]}))
    assert legacy.import_viewer_json(project, f) == {"pins": 1, "traces": 1}
    assert project.repo.nodes()[0].type is NodeType.PIN
    assert project.repo.paths()[0].status is Confidence.POSSIBLE
