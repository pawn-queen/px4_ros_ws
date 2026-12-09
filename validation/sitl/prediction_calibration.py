#!/usr/bin/env python3
"""False-free calibration of ray-kernel scan predictions against static SDF truth.

Reads ``scan_prediction`` events that carry ``calibration_cells`` (enabled by
``prediction_calibration_log_enabled``), keeps every voxel once with the lowest
upper bound reported for it while connected to observed free, and scores the
predicted-free set for each threshold against the Gazebo collision geometry.
This is an offline validation tool (ADR-0005 revision 4); it does not change
runtime authorization.
"""

import argparse
import json
import math
from pathlib import Path

THRESHOLDS = (.05, .1, .15, .2, .25, .3, .4, .5)
MINIMUM_CELLS = 10_000
MAXIMUM_FALSE_FREE = .01


def calibration_cells(events):
    """Return {(resolution, key): lowest connected upper bound}."""
    best = {}
    issues = []
    for row in events:
        if row.get("event") != "scan_prediction" or "calibration_cells" not in row:
            continue
        resolution = row.get("resolution_m")
        if type(resolution) not in (int, float) or not math.isfinite(resolution) or resolution <= 0:
            issues.append("scan_prediction without a valid resolution")
            continue
        for cell in row["calibration_cells"]:
            if not isinstance(cell, list) or len(cell) < 5:
                issues.append("malformed calibration cell")
                continue
            x, y, z, probability, connected = cell[:5]
            if not all(type(axis) is int for axis in (x, y, z)) or \
                    type(probability) not in (int, float) or not math.isfinite(probability):
                issues.append("malformed calibration cell")
                continue
            if not connected:
                continue
            key = (float(resolution), (x, y, z))
            best[key] = min(best.get(key, 1.), float(probability))
    return best, sorted(set(issues))


def score(best, intersects, thresholds=THRESHOLDS):
    """intersects(low, high) -> True when the voxel touches collision truth."""
    occupied = {}
    for (resolution, key) in best:
        low = tuple(axis * resolution for axis in key)
        high = tuple((axis + 1) * resolution for axis in key)
        occupied[(resolution, key)] = bool(intersects(low, high))
    rows = []
    for threshold in thresholds:
        selected = [key for key, probability in best.items() if probability <= threshold]
        errors = sum(occupied[key] for key in selected)
        rows.append({"threshold": threshold, "predicted_free_cells": len(selected),
                     "false_free_cells": errors,
                     "false_free_fraction": errors / len(selected) if selected else None})
    return rows, sum(occupied.values())


def read_events(path):
    with Path(path).open() as source:
        for line in source:
            if line.strip():
                yield json.loads(line)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs="+", help="SITL run directories")
    parser.add_argument("--world", type=Path, required=True)
    parser.add_argument("--models", type=Path, required=True)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    from prediction_collision_truth import StaticCollisionTruth
    truth = StaticCollisionTruth(args.world, args.models)
    best, issues = {}, []
    for run in args.runs:
        cells, run_issues = calibration_cells(read_events(run / "events.jsonl"))
        issues += [f"{run}: {issue}" for issue in run_issues]
        for key, probability in cells.items():
            best[key] = min(best.get(key, 1.), probability)
    rows, occupied_total = score(best, truth.intersects)
    report = {
        "runs": [str(run) for run in args.runs],
        "connected_cells": len(best),
        "connected_cells_touching_truth": occupied_total,
        "thresholds": rows,
        "minimum_cells": MINIMUM_CELLS,
        "maximum_false_free_fraction": MAXIMUM_FALSE_FREE,
        "issues": issues,
        "scope": "scan-prediction evaluated cells (connected, lowest bound per voxel); "
                 "static collision truth only; not runtime-authorized cells",
    }
    text = json.dumps(report, indent=2, allow_nan=False) + "\n"
    if args.output:
        args.output.write_text(text)
    print(text, end="")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
