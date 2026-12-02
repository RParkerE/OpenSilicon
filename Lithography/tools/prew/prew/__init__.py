"""PREW — PCB Reverse Engineering Workbench.

Public package facade for local-first PCB reverse engineering, automated
image registration, CV copper/via extraction, connectivity/ERC triage,
and EDA / academic lab publication exports.
"""
from __future__ import annotations

from . import connectivity, export, extraction, geometry, imaging, registration, storage
from .models import (
    ANY_EVIDENCE,
    CONFIRMED_ONLY,
    LIKELY_OR_BETTER,
    Confidence,
    ControlPoint,
    ImageRecord,
    Issue,
    Net,
    Node,
    NodeType,
    Path,
    ProjectInfo,
    Registration,
    Side,
    ViaPair,
)
from .project import DB_NAME, Project, ProjectError
from .storage import Repository, SCHEMA_VERSION

__version__ = "2.0.0"

__all__ = [
    "__version__",
    "DB_NAME",
    "SCHEMA_VERSION",
    "Project",
    "ProjectError",
    "Repository",
    "Confidence",
    "ControlPoint",
    "ImageRecord",
    "Issue",
    "Net",
    "Node",
    "NodeType",
    "Path",
    "ProjectInfo",
    "Registration",
    "Side",
    "ViaPair",
    "ANY_EVIDENCE",
    "CONFIRMED_ONLY",
    "LIKELY_OR_BETTER",
    "connectivity",
    "export",
    "extraction",
    "geometry",
    "imaging",
    "registration",
    "storage",
]
