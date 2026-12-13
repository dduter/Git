import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from facility.workcell_vision import measure_round_surface


def test_depth_measures_disk_offset_height_and_tilt():
    size = 256
    rows, cols = np.indices((size, size))
    u = (cols + 0.5 - size / 2) / size
    v = (size / 2 - rows - 0.5) / size
    distance = 1.15 / (1 + 0.012 * u)
    disk = np.hypot(u * distance - 0.017, v * distance + 0.011) < 0.31
    depth = np.where(disk, distance, 1.8)

    pose = measure_round_surface(depth, camera_z=2.15, focal_ratio=1.0, expected_z=1.0, radius=0.31)
    assert pose == pytest.approx((0.017, -0.011, 1.0, np.degrees(np.arctan(0.012))), abs=0.003)


@pytest.mark.parametrize("depth", [None, np.full((256, 256), np.inf), np.full((256, 256), 1.15)])
def test_depth_rejects_missing_or_non_circular_surface(depth):
    assert measure_round_surface(depth, camera_z=2.15, focal_ratio=1.0, expected_z=1.0, radius=0.31) is None


def test_lid_measurement_uses_outer_seating_plane_instead_of_grapple_collar():
    size = 256
    rows, cols = np.indices((size, size))
    radial = np.hypot(rows + 0.5 - size / 2, cols + 0.5 - size / 2) / size
    depth = np.where(radial * 1.15 < 0.3475, 1.15, 2.1)
    depth[radial * 1.122 < 0.305] = 1.122

    pose = measure_round_surface(
        depth, camera_z=2.504, focal_ratio=1.0, expected_z=1.354,
        radius=0.3475, inner_fraction=0.91,
    )
    assert pose == pytest.approx((0.0, 0.0, 1.354, 0.0), abs=0.001)
