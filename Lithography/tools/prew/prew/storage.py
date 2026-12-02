"""SQLite schema, migrations, and CRUD repository (single source of truth)."""
from __future__ import annotations

from contextlib import contextmanager
from datetime import datetime, timezone
import json
from pathlib import Path
import sqlite3
from typing import Iterator

from .models import (Confidence, ControlPoint, ImageRecord, Net, Node, NodeType,
                     Path as TracePath, ProjectInfo, Registration, Side, ViaPair)

SCHEMA_VERSION = 2

_NODE_FIELDS = {"type", "side", "label", "x_px", "y_px", "x_mm", "y_mm",
                "net_id", "confidence", "evidence", "notes"}
_PATH_FIELDS = {"side", "net_id", "status", "start_node_id", "end_node_id",
                "evidence", "notes"}
_NET_FIELDS = {"name", "status", "color", "notes"}


def _in(enum_cls) -> str:
    return ",".join(f"'{m.value}'" for m in enum_cls)


SCHEMA = f"""
CREATE TABLE IF NOT EXISTS projects(
    id INTEGER PRIMARY KEY CHECK(id=1),
    name TEXT NOT NULL, description TEXT NOT NULL DEFAULT '',
    created_at TEXT NOT NULL, modified_at TEXT NOT NULL
);
CREATE TABLE IF NOT EXISTS images(
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    project_id INTEGER NOT NULL DEFAULT 1 REFERENCES projects(id),
    side TEXT NOT NULL CHECK(side IN ({_in(Side)})),
    filename TEXT NOT NULL, width INTEGER NOT NULL, height INTEGER NOT NULL,
    checksum TEXT NOT NULL, label TEXT NOT NULL DEFAULT ''
);
CREATE TABLE IF NOT EXISTS control_points(
    id INTEGER PRIMARY KEY AUTOINCREMENT, label TEXT NOT NULL DEFAULT '',
    front_x REAL NOT NULL, front_y REAL NOT NULL,
    back_x REAL NOT NULL, back_y REAL NOT NULL,
    enabled INTEGER NOT NULL DEFAULT 1
);
CREATE TABLE IF NOT EXISTS registration(
    id INTEGER PRIMARY KEY CHECK(id=1),
    method TEXT NOT NULL CHECK(method IN ('homography','prealigned')),
    mirror_back INTEGER NOT NULL DEFAULT 0,
    front_homography TEXT NOT NULL, back_homography TEXT NOT NULL,
    rms_front REAL, rms_back REAL, max_residual_front REAL, max_residual_back REAL,
    pixels_per_mm REAL, xmin REAL, xmax REAL, ymin REAL, ymax REAL,
    width INTEGER NOT NULL, height INTEGER NOT NULL,
    revision INTEGER NOT NULL DEFAULT 1
);
CREATE TABLE IF NOT EXISTS nets(
    id INTEGER PRIMARY KEY AUTOINCREMENT, name TEXT NOT NULL,
    status TEXT NOT NULL DEFAULT 'unknown' CHECK(status IN ({_in(Confidence)})),
    color TEXT NOT NULL, notes TEXT NOT NULL DEFAULT ''
);
CREATE TABLE IF NOT EXISTS nodes(
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    type TEXT NOT NULL CHECK(type IN ({_in(NodeType)})),
    side TEXT NOT NULL CHECK(side IN ({_in(Side)})),
    label TEXT NOT NULL DEFAULT '',
    x_px REAL NOT NULL, y_px REAL NOT NULL, x_mm REAL, y_mm REAL,
    net_id INTEGER REFERENCES nets(id) ON DELETE SET NULL,
    confidence TEXT NOT NULL DEFAULT 'unknown' CHECK(confidence IN ({_in(Confidence)})),
    evidence TEXT NOT NULL DEFAULT '', notes TEXT NOT NULL DEFAULT ''
);
CREATE TABLE IF NOT EXISTS via_pairs(
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    front_node_id INTEGER NOT NULL REFERENCES nodes(id) ON DELETE CASCADE,
    back_node_id INTEGER NOT NULL REFERENCES nodes(id) ON DELETE CASCADE,
    confidence TEXT NOT NULL DEFAULT 'unknown' CHECK(confidence IN ({_in(Confidence)}))
);
CREATE TABLE IF NOT EXISTS paths(
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    side TEXT NOT NULL CHECK(side IN ({_in(Side)})),
    net_id INTEGER REFERENCES nets(id) ON DELETE SET NULL,
    status TEXT NOT NULL DEFAULT 'unknown' CHECK(status IN ({_in(Confidence)})),
    start_node_id INTEGER REFERENCES nodes(id) ON DELETE SET NULL,
    end_node_id INTEGER REFERENCES nodes(id) ON DELETE SET NULL,
    evidence TEXT NOT NULL DEFAULT '', notes TEXT NOT NULL DEFAULT ''
);
CREATE TABLE IF NOT EXISTS path_points(
    path_id INTEGER NOT NULL REFERENCES paths(id) ON DELETE CASCADE,
    sequence INTEGER NOT NULL, x_px REAL NOT NULL, y_px REAL NOT NULL,
    PRIMARY KEY(path_id, sequence)
);
CREATE INDEX IF NOT EXISTS idx_nodes_side ON nodes(side);
CREATE INDEX IF NOT EXISTS idx_paths_side ON paths(side);
"""


def connect(path: Path | str) -> sqlite3.Connection:
    conn = sqlite3.connect(str(path))
    conn.row_factory = sqlite3.Row
    conn.execute("PRAGMA foreign_keys=ON")  # per-connection; required for CASCADE/SET NULL
    return conn


def _migrate(conn: sqlite3.Connection) -> None:
    """Drop legacy per-fiducial millimetres and give a bare pixels/mm an origin."""
    cols = {r["name"] for r in conn.execute("PRAGMA table_info(control_points)")}
    if "x_mm" in cols:
        conn.executescript("""
            CREATE TABLE control_points_v2(
                id INTEGER PRIMARY KEY AUTOINCREMENT, label TEXT NOT NULL DEFAULT '',
                front_x REAL NOT NULL, front_y REAL NOT NULL,
                back_x REAL NOT NULL, back_y REAL NOT NULL,
                enabled INTEGER NOT NULL DEFAULT 1
            );
            INSERT INTO control_points_v2(id, label, front_x, front_y, back_x, back_y, enabled)
                SELECT id, label, front_x, front_y, back_x, back_y, enabled FROM control_points;
            DROP TABLE control_points;
            ALTER TABLE control_points_v2 RENAME TO control_points;
        """)
    row = conn.execute(
        "SELECT pixels_per_mm, xmin, width, height FROM registration WHERE id=1").fetchone()
    if row and row["pixels_per_mm"] and row["xmin"] is None and row["width"] and row["height"]:
        ppmm = float(row["pixels_per_mm"])
        height = int(row["height"])
        conn.execute(
            "UPDATE registration SET xmin=0, ymin=0, xmax=?, ymax=? WHERE id=1",
            (row["width"] / ppmm, height / ppmm))
        conn.execute(
            "UPDATE nodes SET x_mm = x_px / ?, y_mm = (? - y_px) / ? WHERE x_mm IS NULL OR y_mm IS NULL",
            (ppmm, height, ppmm))


def init_schema(conn: sqlite3.Connection) -> None:
    conn.executescript(SCHEMA)
    _migrate(conn)
    conn.execute(f"PRAGMA user_version={SCHEMA_VERSION}")
    conn.commit()


def check_version(conn: sqlite3.Connection) -> None:
    v = conn.execute("PRAGMA user_version").fetchone()[0]
    if v > SCHEMA_VERSION:
        raise RuntimeError(f"Project schema v{v} is newer than this app (v{SCHEMA_VERSION}).")


def _now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def _enum_val(v):
    return v.value if hasattr(v, "value") else v


class Repository:
    """CRUD persistence layer over project.sqlite3."""

    def __init__(self, conn: sqlite3.Connection):
        self.conn = conn
        self._depth = 0

    # ---- transactions -------------------------------------------------
    @contextmanager
    def transaction(self) -> Iterator[None]:
        """Group writes atomically. Nested use joins the outer transaction."""
        self._depth += 1
        try:
            yield
        except BaseException:
            self._depth -= 1
            if self._depth == 0:
                self.conn.rollback()
            raise
        else:
            self._depth -= 1
            if self._depth == 0:
                self.conn.commit()

    def _commit(self) -> None:
        if self._depth == 0:
            self.conn.commit()

    def _touch(self) -> None:
        self.conn.execute("UPDATE projects SET modified_at=? WHERE id=1", (_now(),))

    def _update(self, table: str, id_: int, allowed: set[str], fields: dict) -> None:
        bad = set(fields) - allowed
        if bad:
            raise KeyError(f"Unknown {table} fields: {sorted(bad)}")
        if not fields:
            return
        cols = ", ".join(f"{k}=?" for k in fields)
        self.conn.execute(f"UPDATE {table} SET {cols} WHERE id=?",
                          (*[_enum_val(v) for v in fields.values()], id_))
        self._touch()
        self._commit()

    # ---- project ------------------------------------------------------
    def init_project(self, name: str, description: str = "") -> None:
        now = _now()
        self.conn.execute(
            "INSERT OR IGNORE INTO projects(id,name,description,created_at,modified_at) "
            "VALUES(1,?,?,?,?)", (name, description, now, now))
        self._commit()

    def project_info(self) -> ProjectInfo:
        r = self.conn.execute("SELECT * FROM projects WHERE id=1").fetchone()
        return ProjectInfo(r["name"], r["description"], r["created_at"], r["modified_at"])

    # ---- images -------------------------------------------------------
    def add_image(self, img: ImageRecord) -> int:
        cur = self.conn.execute(
            "INSERT INTO images(side,filename,width,height,checksum,label) VALUES(?,?,?,?,?,?)",
            (img.side.value, img.filename, img.width, img.height, img.checksum, img.label))
        self._touch(); self._commit()
        return int(cur.lastrowid)

    @staticmethod
    def _image(r) -> ImageRecord:
        return ImageRecord(r["id"], Side(r["side"]), r["filename"], r["width"],
                           r["height"], r["checksum"], r["label"])

    def images(self, side: Side | None = None) -> list[ImageRecord]:
        q, a = "SELECT * FROM images", ()
        if side:
            q, a = q + " WHERE side=?", (side.value,)
        return [self._image(r) for r in self.conn.execute(q + " ORDER BY id", a)]

    def get_image(self, image_id: int) -> ImageRecord:
        return self._image(self.conn.execute("SELECT * FROM images WHERE id=?", (image_id,)).fetchone())

    def delete_image(self, image_id: int) -> None:
        self.conn.execute("DELETE FROM images WHERE id=?", (image_id,))
        self._touch(); self._commit()

    # ---- nets ---------------------------------------------------------
    @staticmethod
    def _net(r) -> Net:
        return Net(r["id"], r["name"], Confidence(r["status"]), r["color"], r["notes"])

    def add_net(self, net: Net) -> int:
        cur = self.conn.execute("INSERT INTO nets(name,status,color,notes) VALUES(?,?,?,?)",
                                (net.name, net.status.value, net.color, net.notes))
        self._touch(); self._commit()
        return int(cur.lastrowid)

    def nets(self) -> list[Net]:
        return [self._net(r) for r in self.conn.execute("SELECT * FROM nets ORDER BY id")]

    def get_net(self, net_id: int) -> Net | None:
        r = self.conn.execute("SELECT * FROM nets WHERE id=?", (net_id,)).fetchone()
        return self._net(r) if r else None

    def update_net(self, net_id: int, **fields) -> None:
        self._update("nets", net_id, _NET_FIELDS, fields)

    def delete_net(self, net_id: int) -> None:
        self.conn.execute("DELETE FROM nets WHERE id=?", (net_id,))
        self._touch(); self._commit()

    # ---- nodes --------------------------------------------------------
    @staticmethod
    def _node(r) -> Node:
        return Node(r["id"], NodeType(r["type"]), Side(r["side"]), r["x_px"], r["y_px"],
                    r["label"], r["x_mm"], r["y_mm"], r["net_id"],
                    Confidence(r["confidence"]), r["evidence"], r["notes"])

    def add_node(self, n: Node) -> int:
        cur = self.conn.execute(
            "INSERT INTO nodes(type,side,label,x_px,y_px,x_mm,y_mm,net_id,confidence,evidence,notes) "
            "VALUES(?,?,?,?,?,?,?,?,?,?,?)",
            (n.type.value, n.side.value, n.label, n.x_px, n.y_px, n.x_mm, n.y_mm,
             n.net_id, n.confidence.value, n.evidence, n.notes))
        self._touch(); self._commit()
        return int(cur.lastrowid)

    def nodes(self, side: Side | None = None) -> list[Node]:
        q, a = "SELECT * FROM nodes", ()
        if side:
            q, a = q + " WHERE side=?", (side.value,)
        return [self._node(r) for r in self.conn.execute(q + " ORDER BY id", a)]

    def get_node(self, node_id: int) -> Node | None:
        r = self.conn.execute("SELECT * FROM nodes WHERE id=?", (node_id,)).fetchone()
        return self._node(r) if r else None

    def update_node(self, node_id: int, **fields) -> None:
        self._update("nodes", node_id, _NODE_FIELDS, fields)

    def delete_node(self, node_id: int) -> None:
        self.conn.execute("DELETE FROM nodes WHERE id=?", (node_id,))
        self._touch(); self._commit()

    # ---- via pairs ----------------------------------------------------
    def add_via_pair(self, v: ViaPair) -> int:
        cur = self.conn.execute(
            "INSERT INTO via_pairs(front_node_id,back_node_id,confidence) VALUES(?,?,?)",
            (v.front_node_id, v.back_node_id, v.confidence.value))
        self._touch(); self._commit()
        return int(cur.lastrowid)

    def via_pairs(self) -> list[ViaPair]:
        return [ViaPair(r["id"], r["front_node_id"], r["back_node_id"], Confidence(r["confidence"]))
                for r in self.conn.execute("SELECT * FROM via_pairs ORDER BY id")]

    def update_via_pair(self, pair_id: int, confidence: Confidence) -> None:
        self.conn.execute("UPDATE via_pairs SET confidence=? WHERE id=?", (confidence.value, pair_id))
        self._touch(); self._commit()

    def delete_via_pair(self, pair_id: int) -> None:
        self.conn.execute("DELETE FROM via_pairs WHERE id=?", (pair_id,))
        self._touch(); self._commit()

    # ---- paths --------------------------------------------------------
    def _points(self, path_id: int) -> list[tuple[float, float]]:
        return [(r["x_px"], r["y_px"]) for r in self.conn.execute(
            "SELECT x_px,y_px FROM path_points WHERE path_id=? ORDER BY sequence", (path_id,))]

    def _path(self, r) -> TracePath:
        return TracePath(r["id"], Side(r["side"]), self._points(r["id"]), r["net_id"],
                         Confidence(r["status"]), r["start_node_id"], r["end_node_id"],
                         r["evidence"], r["notes"])

    def add_path(self, p: TracePath) -> int:
        with self.transaction():
            cur = self.conn.execute(
                "INSERT INTO paths(side,net_id,status,start_node_id,end_node_id,evidence,notes) "
                "VALUES(?,?,?,?,?,?,?)",
                (p.side.value, p.net_id, p.status.value, p.start_node_id, p.end_node_id,
                 p.evidence, p.notes))
            pid = int(cur.lastrowid)
            self.set_path_points(pid, p.points)
        return pid

    def set_path_points(self, path_id: int, points: list[tuple[float, float]]) -> None:
        with self.transaction():
            self.conn.execute("DELETE FROM path_points WHERE path_id=?", (path_id,))
            self.conn.executemany(
                "INSERT INTO path_points(path_id,sequence,x_px,y_px) VALUES(?,?,?,?)",
                [(path_id, i, x, y) for i, (x, y) in enumerate(points)])
            self._touch()

    def paths(self, side: Side | None = None) -> list[TracePath]:
        q, a = "SELECT * FROM paths", ()
        if side:
            q, a = q + " WHERE side=?", (side.value,)
        return [self._path(r) for r in self.conn.execute(q + " ORDER BY id", a)]

    def get_path(self, path_id: int) -> TracePath | None:
        r = self.conn.execute("SELECT * FROM paths WHERE id=?", (path_id,)).fetchone()
        return self._path(r) if r else None

    def update_path(self, path_id: int, **fields) -> None:
        self._update("paths", path_id, _PATH_FIELDS, fields)

    def delete_path(self, path_id: int) -> None:
        self.conn.execute("DELETE FROM paths WHERE id=?", (path_id,))
        self._touch(); self._commit()

    # ---- control points ----------------------------------------------
    @staticmethod
    def _cp(r) -> ControlPoint:
        return ControlPoint(r["id"], r["front_x"], r["front_y"], r["back_x"], r["back_y"],
                            r["label"], bool(r["enabled"]))

    def add_control_point(self, c: ControlPoint) -> int:
        cur = self.conn.execute(
            "INSERT INTO control_points(label,front_x,front_y,back_x,back_y,enabled) "
            "VALUES(?,?,?,?,?,?)",
            (c.label, c.front_x, c.front_y, c.back_x, c.back_y, int(c.enabled)))
        self._touch(); self._commit()
        return int(cur.lastrowid)

    def control_points(self) -> list[ControlPoint]:
        return [self._cp(r) for r in self.conn.execute("SELECT * FROM control_points ORDER BY id")]

    def replace_control_points(self, pts: list[ControlPoint]) -> None:
        with self.transaction():
            self.conn.execute("DELETE FROM control_points")
            for c in pts:
                self.add_control_point(c)

    # ---- registration -------------------------------------------------
    def get_registration(self) -> Registration | None:
        r = self.conn.execute("SELECT * FROM registration WHERE id=1").fetchone()
        if not r:
            return None
        return Registration(
            r["method"], json.loads(r["front_homography"]), json.loads(r["back_homography"]),
            r["width"], r["height"], bool(r["mirror_back"]), r["rms_front"], r["rms_back"],
            r["max_residual_front"], r["max_residual_back"], r["pixels_per_mm"],
            r["xmin"], r["xmax"], r["ymin"], r["ymax"], r["revision"])

    def save_registration(self, reg: Registration) -> int:
        """Upsert; bumps revision so derived (aligned) caches are invalidated."""
        old = self.conn.execute("SELECT revision FROM registration WHERE id=1").fetchone()
        rev = (old["revision"] + 1) if old else 1
        self.conn.execute(
            "INSERT OR REPLACE INTO registration(id,method,mirror_back,front_homography,"
            "back_homography,rms_front,rms_back,max_residual_front,max_residual_back,"
            "pixels_per_mm,xmin,xmax,ymin,ymax,width,height,revision) "
            "VALUES(1,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?)",
            (reg.method, int(reg.mirror_back), json.dumps(reg.front_homography),
             json.dumps(reg.back_homography), reg.rms_front, reg.rms_back,
             reg.max_residual_front, reg.max_residual_back, reg.pixels_per_mm,
             reg.xmin, reg.xmax, reg.ymin, reg.ymax, reg.width, reg.height, rev))
        self._touch(); self._commit()
        return rev

    def save_scale(self, reg: Registration) -> None:
        """Update only the millimetre interpretation. The warp and its revision stay."""
        self.conn.execute(
            "UPDATE registration SET pixels_per_mm=?, xmin=?, xmax=?, ymin=?, ymax=? WHERE id=1",
            (reg.pixels_per_mm, reg.xmin, reg.xmax, reg.ymin, reg.ymax))
        self._touch(); self._commit()
