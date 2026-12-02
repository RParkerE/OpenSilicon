import sys
from pathlib import Path

import numpy as np
import pytest
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from prew.project import Project  # noqa: E402


def make_image(path: Path, size=(200, 120), spot=None) -> Path:
    arr = np.full((size[1], size[0], 3), 40, np.uint8)
    if spot:
        arr[spot[1], spot[0]] = 255
    Image.fromarray(arr).save(path)
    return path


@pytest.fixture
def project(tmp_path):
    p = Project.create(tmp_path, "board")
    yield p
    p.close()


@pytest.fixture
def images(tmp_path):
    return make_image(tmp_path / "front.png"), make_image(tmp_path / "back.png")
