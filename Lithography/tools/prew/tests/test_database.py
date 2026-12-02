import sqlite3

import pytest

from prew import registration as R
from prew.models import Confidence, ControlPoint, NodeType, Side
from prew.project import Project, ProjectError
from tests.conftest import make_image


def test_create_open_roundtrip(tmp_path):
    p = Project.create(tmp_path, "b1", "desc")
    nid = p.create_net("GND")
    n = p.create_node(NodeType.PAD, Side.FRONT, 10, 20, "J1.1", Confidence.LIKELY, nid, "photo 3")
    p.close()
    q = Project.open(tmp_path / "b1")
    node = q.repo.get_node(n)
    assert (node.label, node.confidence, node.net_id, node.evidence) == ("J1.1", Confidence.LIKELY, nid, "photo 3")
    assert q.repo.project_info().description == "desc"
    q.close()


def test_open_missing_raises(tmp_path):
    with pytest.raises(ProjectError):
        Project.open(tmp_path)


def test_check_constraint_rejects_bad_enum(project):
    with pytest.raises(sqlite3.IntegrityError):
        project.conn.execute("INSERT INTO nets(name,status,color) VALUES('x','bogus','#fff')")


def test_foreign_key_actions(project):
    net = project.create_net("A")
    a = project.create_node(NodeType.PIN, Side.FRONT, 0, 0, "a", net_id=net)
    b = project.create_node(NodeType.PIN, Side.FRONT, 5, 0, "b")
    pid = project.create_path(Side.FRONT, [(0, 0), (5, 0)], net, start_node_id=a, end_node_id=b)
    project.repo.delete_node(a)
    assert project.repo.get_path(pid).start_node_id is None       # SET NULL, trace evidence kept
    project.repo.delete_net(net)
    assert project.repo.get_path(pid).net_id is None
    project.repo.delete_path(pid)
    assert project.conn.execute("SELECT COUNT(*) FROM path_points").fetchone()[0] == 0   # CASCADE


def test_transaction_rolls_back(project):
    with pytest.raises(RuntimeError):
        with project.repo.transaction():
            project.create_net("tmp")
            raise RuntimeError
    assert project.repo.nets() == []


def test_unknown_update_field_rejected(project):
    n = project.create_node(NodeType.PIN, Side.FRONT, 0, 0)
    with pytest.raises(KeyError):
        project.repo.update_node(n, bogus=1)


def test_create_path_assigns_net_to_unassigned_endpoints_only(project):
    n1, n2 = project.create_net("N1"), project.create_net("N2")
    a = project.create_node(NodeType.PIN, Side.FRONT, 0, 0)
    b = project.create_node(NodeType.PIN, Side.FRONT, 5, 0, net_id=n2)
    project.create_path(Side.FRONT, [(0, 0), (5, 0)], n1, start_node_id=a, end_node_id=b)
    assert project.repo.get_node(a).net_id == n1
    assert project.repo.get_node(b).net_id == n2          # existing assignment preserved (conflict stays visible)


def test_via_pair_and_move_node_updates_path_endpoints(project):
    vp = project.create_via_pair(NodeType.VIA, Side.BACK, 10, 10, "V1")
    pair = project.repo.via_pairs()[0]
    assert project.repo.get_node(pair.front_node_id).side is Side.FRONT
    assert project.repo.get_node(pair.back_node_id).side is Side.BACK
    pid = project.create_path(Side.FRONT, [(10, 10), (30, 10)], start_node_id=pair.front_node_id)
    project.move_node(pair.front_node_id, 12, 14)
    assert project.repo.get_path(pid).points[0] == (12, 14)
    assert project.repo.get_node(pair.back_node_id).x_px == 10   # other side independent


def test_import_image_dedupe_and_size_rules(project, tmp_path):
    a = make_image(tmp_path / "a.png", (100, 80))
    r1 = project.import_image(a, Side.FRONT)
    assert project.import_image(a, Side.FRONT).id == r1.id
    assert (project.root / r1.filename).exists() and len(r1.checksum) == 64
    with pytest.raises(ProjectError):
        project.import_image(make_image(tmp_path / "b.png", (90, 80)), Side.FRONT)
    with pytest.raises(ProjectError):
        project.import_image(tmp_path / "x.bmp", Side.FRONT)


def test_prealigned_pair_and_mm_conversion(project, images):
    project.import_prealigned_pair(*images, pixels_per_mm=None)
    assert project.registration.method == "prealigned"
    n = project.create_node(NodeType.PAD, Side.FRONT, 10, 10)
    assert project.repo.get_node(n).x_mm is None


def test_prealigned_scale_uses_the_bottom_left_corner(project, images):
    project.import_prealigned_pair(*images, pixels_per_mm=10)
    assert project.registration.has_mm
    assert R.canvas_to_mm(project.registration, 0, 120) == pytest.approx((0, 0))
    n = project.create_node(NodeType.PAD, Side.FRONT, 100, 60)
    assert (project.repo.get_node(n).x_mm, project.repo.get_node(n).y_mm) == pytest.approx((10, 6))


def test_old_fiducial_millimetres_and_bare_scale_are_migrated(project, images):
    project.import_prealigned_pair(*images, pixels_per_mm=None)
    n = project.create_node(NodeType.PAD, Side.FRONT, 100, 60)
    conn = project.conn
    conn.execute("ALTER TABLE control_points RENAME TO control_points_old")
    conn.execute("""
        CREATE TABLE control_points(
            id INTEGER PRIMARY KEY, label TEXT NOT NULL DEFAULT '',
            front_x REAL NOT NULL, front_y REAL NOT NULL,
            back_x REAL NOT NULL, back_y REAL NOT NULL,
            x_mm REAL NOT NULL, y_mm REAL NOT NULL, enabled INTEGER NOT NULL DEFAULT 1)
    """)
    conn.execute("INSERT INTO control_points VALUES(1,'p',1,2,3,4,9.5,8.5,1)")
    conn.execute("DROP TABLE control_points_old")
    conn.execute(
        "UPDATE registration SET pixels_per_mm=10, xmin=NULL, xmax=NULL, ymin=NULL, ymax=NULL WHERE id=1")
    conn.commit()
    q = Project.open(project.root)
    cp = q.repo.control_points()[0]
    assert (cp.front_x, cp.front_y, cp.back_x, cp.back_y, cp.label) == (1, 2, 3, 4, "p")
    assert q.registration.has_mm and q.registration.ymax == pytest.approx(12)
    node = q.repo.get_node(n)
    assert (node.x_mm, node.y_mm) == pytest.approx((10, 6))
    q.close()


def _homography_registration(project):
    pts = [ControlPoint(None, x * 10, 120 - y * 10, 200 - x * 10, 120 - y * 10)
           for x, y in [(0, 0), (20, 0), (20, 12), (0, 12), (10, 6)]]
    return R.register(pts, (200, 120), (200, 120)).registration, pts


def test_registration_persists_back_warp_and_leaves_front_original(project, images):
    project.import_image(images[0], Side.FRONT); project.import_image(images[1], Side.BACK)
    reg, pts = _homography_registration(project)
    assert project.apply_registration(reg, pts) is False
    assert project.registration.revision == 1 and len(project.repo.control_points()) == 5
    front, back = project.repo.images(Side.FRONT)[0], project.repo.images(Side.BACK)[0]
    assert project.aligned_path(front) == project.image_path(front)
    out = project.aligned_path(back)
    assert out.exists() and out.parent.name == "derived"
    reg2, _ = _homography_registration(project)
    project.apply_registration(reg2)
    out2 = project.aligned_path(back)
    assert out2 != out and not out.exists()
    assert project.registration.revision == 2
    assert project.aligned_path(front) == project.image_path(front)


def test_scale_changes_millimetres_and_reregistration_keeps_the_front_canvas(project, images):
    project.import_image(images[0], Side.FRONT); project.import_image(images[1], Side.BACK)
    reg, pts = _homography_registration(project)
    project.apply_registration(reg, pts)
    n = project.create_node(NodeType.PAD, Side.FRONT, 100, 60)
    pid = project.create_path(Side.FRONT, [(100, 60), (150, 60)])
    assert project.repo.get_node(n).x_mm is None
    back = project.repo.images(Side.BACK)[0]
    cached = project.aligned_path(back)
    rev = project.registration.revision
    project.set_scale(10)
    node = project.repo.get_node(n)
    assert (node.x_px, node.y_px) == (100, 60)
    assert (node.x_mm, node.y_mm) == pytest.approx((10, 6))     # 200×120 canvas, origin bottom-left
    assert project.registration.revision == rev and cached.exists()
    project.set_scale(20)
    node = project.repo.get_node(n)
    assert (node.x_px, node.y_px) == (100, 60)
    assert (node.x_mm, node.y_mm) == pytest.approx((5, 3))
    project.set_scale(10, xmin=1, ymin=2)
    assert project.repo.get_node(n).x_mm == pytest.approx(11)
    assert project.repo.get_node(n).y_mm == pytest.approx(8)    # ymax = 2 + 120/10
    reg2, pts2 = _homography_registration(project)
    assert project.apply_registration(reg2, pts2) is False
    node = project.repo.get_node(n)
    assert (node.x_px, node.y_px) == (100, 60)
    assert (node.x_mm, node.y_mm) == pytest.approx((11, 8))
    assert project.repo.get_path(pid).points == [(100, 60), (150, 60)]
    project.clear_scale()
    assert project.repo.get_node(n).x_mm is None
    assert project.registration.pixels_per_mm is None


def test_replacing_a_different_canvas_does_not_invent_a_remap(project, images):
    project.import_image(images[0], Side.FRONT); project.import_image(images[1], Side.BACK)
    from prew.models import Registration
    legacy = Registration("homography", [[2, 0, 0], [0, 2, 0], [0, 0, 1]],
                          [[2, 0, 0], [0, 2, 0], [0, 0, 1]], 80, 60, True,
                          pixels_per_mm=5, xmin=0, xmax=16, ymin=0, ymax=12)
    project.apply_registration(legacy)
    n = project.create_node(NodeType.PAD, Side.FRONT, 10, 10)
    reg, pts = _homography_registration(project)
    assert project.apply_registration(reg, pts) is True
    node = project.repo.get_node(n)
    assert (node.x_px, node.y_px) == (10, 10)
    assert node.x_mm is None


def test_create_in_place_and_open_by_file(tmp_path):
    (tmp_path / "Front_A.png").write_bytes(b"x")                 # pre-existing user files untouched
    p = Project.create(tmp_path, "ignored", in_place=True)
    assert (tmp_path / "project.sqlite3").exists() and (tmp_path / "Front_A.png").read_bytes() == b"x"
    p.close()
    q = Project.open(tmp_path / "project.sqlite3")               # a .sqlite3 path works too
    assert q.root == tmp_path
    q.close()
    with pytest.raises(ProjectError):
        Project.create(tmp_path, "again", in_place=True)


def test_aligned_path_warps_mismatched_size_identity_and_apply_preserves_new_scale(project, tmp_path):
    from prew import imaging
    f_img = project.import_image(make_image(tmp_path / "f.png", (200, 120)), Side.FRONT)
    b_img = project.import_image(make_image(tmp_path / "b.png", (150, 100)), Side.BACK)
    # Identity back_homography, but back image is smaller than canvas -> must still be padded to 200x120.
    pts = [ControlPoint(None, x, y, x, y) for x, y in [(10, 10), (140, 10), (140, 90), (10, 90)]]
    reg = R.register(pts, (200, 120), (150, 100), mirror_back=False).registration
    project.apply_registration(reg, pts)
    out = project.aligned_path(b_img)
    assert out.parent.name == "derived"
    assert imaging.image_size(out) == (200, 120)
    assert project.aligned_path(f_img) == project.image_path(f_img)

    # Explicitly setting a new scale via apply_registration must not be overwritten by old scale.
    project.set_scale(10.0)
    new_reg = R.prealigned(200, 120, ppmm=25.0)
    project.apply_registration(new_reg)
    assert project.registration.pixels_per_mm == pytest.approx(25.0)
