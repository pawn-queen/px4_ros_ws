"""Pure-computation checks for the scan-prediction false-free calibration."""

from pathlib import Path
import sys

SITL = Path(__file__).resolve().parents[1] / "sitl"
sys.path.insert(0, str(SITL))
from prediction_calibration import calibration_cells, score


def event(cells, resolution=.25):
    return {"event": "scan_prediction", "resolution_m": resolution, "calibration_cells": cells}


def test_keeps_lowest_connected_bound_and_skips_disconnected():
    events = [event([[0, 0, 0, .3, 1, 1], [1, 0, 0, .05, 0, 1]]),
              event([[0, 0, 0, .12, 1, 2]]),
              {"event": "scan_prediction", "checked_cells": 3}]
    best, issues = calibration_cells(events)
    assert issues == []
    assert best == {(.25, (0, 0, 0)): .12}


def test_reports_malformed_rows():
    best, issues = calibration_cells([event([[0, 0, "z", .1, 1]]), event([], resolution=0)])
    assert best == {}
    assert issues


def test_false_free_fraction_per_threshold_uses_voxel_bounds():
    best = {(.5, (0, 0, 0)): .1, (.5, (2, 0, 0)): .1, (.5, (4, 0, 0)): .3}
    touched = []

    def intersects(low, high):
        touched.append((low, high))
        return low[0] >= 1.0  # voxels at x >= 1 m touch truth

    rows, occupied = score(best, intersects, thresholds=(.1, .3))
    assert occupied == 2
    assert ((0., 0., 0.), (.5, .5, .5)) in touched
    assert rows[0] == {"threshold": .1, "predicted_free_cells": 2, "false_free_cells": 1,
                       "false_free_fraction": .5}
    assert rows[1]["predicted_free_cells"] == 3 and rows[1]["false_free_cells"] == 2


def test_empty_threshold_has_no_fraction():
    rows, _ = score({(.25, (0, 0, 0)): .9}, lambda low, high: False, thresholds=(.1,))
    assert rows[0]["false_free_fraction"] is None
