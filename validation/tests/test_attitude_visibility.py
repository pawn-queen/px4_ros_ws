"""Attitude visibility metrics with a synthetic camera/lidar footprint."""
import importlib.util
import math
from pathlib import Path
import numpy as np
import pytest

SCRIPT = Path(__file__).resolve().parents[1] / "sensors" / "attitude_visibility.py"
spec = importlib.util.spec_from_file_location("attitude_visibility", SCRIPT)
visibility = importlib.util.module_from_spec(spec)
spec.loader.exec_module(visibility)


def test_camera_sees_front_cell_and_lidar_sees_plane_cell():
    hold = np.array([0.0, 0.0, 4.5])
    rotation = visibility.rotation_matrix(0.0, 0.0, 0.0)
    front = np.array([2.0, 0.0, 4.5])
    assert visibility.camera_visible(front, hold, rotation)
    assert not visibility.lidar_visible(front, hold, rotation)
    plane = np.array([2.0, 0.0, 4.92])
    assert visibility.lidar_visible(plane, hold, rotation)


def test_camera_rejects_behind_and_beyond_range():
    hold = np.array([0.0, 0.0, 4.5])
    rotation = visibility.rotation_matrix(0.0, 0.0, 0.0)
    assert not visibility.camera_visible(np.array([-2.0, 0.0, 4.5]), hold, rotation)
    assert not visibility.camera_visible(np.array([19.0, 0.0, 4.5]), hold, rotation)
    assert visibility.camera_visible(np.array([10.0, 0.0, 4.5]), hold, rotation)


def test_pitch_moves_the_lidar_plane():
    hold = np.array([0.0, 0.0, 4.5])
    level = visibility.rotation_matrix(0.0, 0.0, 0.0)
    down = visibility.rotation_matrix(0.0, math.radians(-30.0), 0.0)
    # On the plane that the -30 deg pitch tilts from the lidar origin; the
    # body-forward axis is the rotation's first column.
    origin = hold + down @ visibility.LIDAR_TRANSLATION_FLU
    low = origin + 1.5 * down[:, 0]
    assert not visibility.lidar_visible(low, hold, level)
    assert visibility.lidar_visible(low, hold, down)


def test_grid_and_metrics():
    hold = np.array([0.0, 0.0, 4.5])
    samples = visibility.attitudes(math.radians(30.0), math.radians(30.0),
                                   math.radians(15.0))
    cells = np.array([[2.0, 0.0, 4.5], [-2.0, 0.0, 4.5]])
    report = visibility.visibility_report(cells, hold, samples)
    assert report["cells"] == 2
    assert report["visible"] == 1
    assert report["camera_visible"] == 1
    assert report["free_fraction"] == pytest.approx(0.5)


def test_representative_box_and_volume():
    cells = visibility.residual_cells([-1, -1, 3.5], [1, 1, 5.5], 0.5)
    assert len(cells) == 4 * 4 * 4
    samples = visibility.attitudes(0.0, 0.0, 1.0)
    report = visibility.visibility_report(
        cells, np.array([0.0, 0.0, 4.5]), samples,
        np.array([[-1, -1, 3.5], [1, 1, 5.5]]), 0.5)
    assert 0.0 <= report["free_fraction"] <= 1.0
    assert 0.0 <= report["envelope_volume_reduction"] <= 1.0


def test_rejects_invalid_inputs():
    with pytest.raises(ValueError):
        visibility.attitudes(-1.0, 0.0, 0.1)
    with pytest.raises(ValueError):
        visibility.attitudes(1.0, 1.0, 0.0)
    with pytest.raises(ValueError):
        visibility.residual_cells([2, 0, 0], [1, 1, 1], 0.5)
    with pytest.raises(ValueError):
        visibility.visibility_report(np.zeros((0, 3)), np.zeros(3),
                                     visibility.attitudes(0.0, 0.0, 1.0))
    with pytest.raises(ValueError):
        visibility.visibility_report(np.full((1, 3), np.nan), np.zeros(3),
                                     visibility.attitudes(0.0, 0.0, 1.0))
