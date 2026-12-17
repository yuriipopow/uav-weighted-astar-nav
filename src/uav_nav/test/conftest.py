from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from uav_nav.core.grid import GridGeometry, OccupancyMap, PlanningGrid


def occupancy_from_text(text, resolution=1.0, origin=(0.0, 0.0)):
    codes = {'#': 100, '?': -1, '.': 0}
    rows = [[codes[c] for c in line.strip()] for line in text.strip().splitlines()]
    data = np.array(rows, dtype=np.int8)
    return OccupancyMap(
        data, GridGeometry(resolution, *origin, data.shape[1], data.shape[0]))


@pytest.fixture
def make_grid():
    def build(text, clearance=0.5, resolution=1.0, **options):
        return PlanningGrid(occupancy_from_text(text, resolution), clearance, **options)
    return build


@pytest.fixture
def make_map():
    return occupancy_from_text
