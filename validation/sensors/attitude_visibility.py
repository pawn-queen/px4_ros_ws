#!/usr/bin/env python3
"""Attitude-scan visibility gain.

For a residual-cell set (the first-leg unknown cells exported by the mission),
compute which cells become visible from the depth camera and the single-plane
lidar at each bounded roll/pitch offset. The model is deliberately offline: it
does not replace the runtime ray-cast evidence, it is the pre-flight gain gate
required by the attitude-scan design.

The output reports the two required metrics: ``free_fraction`` (visible
residual cells / all residual cells) and ``envelope_volume_reduction`` (the
share of the residual box volume that becomes observable). Range-, FOV- and
occlusion-limited cells are reported separately so a low gain can be attributed
to the sensor rather than to the scan strategy.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np

# Sensor mounts in the retained navigation frame (x forward, y left, z up).
CAMERA_TRANSLATION_FLU = np.array([0.13233, 0.0, 0.26078])
CAMERA_HORIZONTAL_FOV_RAD = 1.274
CAMERA_ASPECT = 480.0 / 640.0
CAMERA_VERTICAL_FOV_RAD = 2.0 * math.atan(
    math.tan(CAMERA_HORIZONTAL_FOV_RAD / 2.0) * CAMERA_ASPECT)
CAMERA_MIN_RANGE_M = 0.25
CAMERA_MAX_RANGE_M = 18.0

LIDAR_TRANSLATION_FLU = np.array([0.0, 0.0, 0.42])
LIDAR_BEAM_HALF_ANGLE_RAD = math.radians(0.5)
LIDAR_MIN_RANGE_M = 0.15
LIDAR_MAX_RANGE_M = 35.0


def rotation_matrix(roll_rad, pitch_rad, yaw_rad):
    cr, sr = math.cos(roll_rad), math.sin(roll_rad)
    cp, sp = math.cos(pitch_rad), math.sin(pitch_rad)
    cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def camera_visible(cell, hold, rotation):
    origin = hold + rotation @ CAMERA_TRANSLATION_FLU
    view = rotation.T @ (cell - origin)
    distance = float(np.linalg.norm(view))
    if view[0] <= 1e-9 or distance < CAMERA_MIN_RANGE_M or distance > CAMERA_MAX_RANGE_M:
        return False
    horizontal = math.atan2(view[1], view[0])
    vertical = math.atan2(view[2], view[0])
    return (abs(horizontal) <= CAMERA_HORIZONTAL_FOV_RAD / 2.0 + 1e-9 and
            abs(vertical) <= CAMERA_VERTICAL_FOV_RAD / 2.0 + 1e-9)


def lidar_visible(cell, hold, rotation):
    origin = hold + rotation @ LIDAR_TRANSLATION_FLU
    view = rotation.T @ (cell - origin)
    distance = float(np.linalg.norm(view))
    if distance < LIDAR_MIN_RANGE_M or distance > LIDAR_MAX_RANGE_M:
        return False
    # The plane is the sensor's local z=0; the beam has a small vertical width.
    elevation = math.asin(max(-1.0, min(1.0, view[2] / max(distance, 1e-9))))
    return abs(elevation) <= LIDAR_BEAM_HALF_ANGLE_RAD + 1e-9


def attitudes(max_roll_rad, max_pitch_rad, step_rad):
    if not (math.isfinite(max_roll_rad) and math.isfinite(max_pitch_rad) and
            math.isfinite(step_rad) and max_roll_rad >= 0 and max_pitch_rad >= 0 and
            step_rad > 0):
        raise ValueError("invalid attitude grid")
    rolls = np.arange(-max_roll_rad, max_roll_rad + 1e-12, step_rad)
    pitches = np.arange(-max_pitch_rad, max_pitch_rad + 1e-12, step_rad)
    return [(float(r), float(p), 0.0) for r in rolls for p in pitches]


def residual_cells(minimum, maximum, resolution, limit=20000):
    minimum = np.asarray(minimum, dtype=float)
    maximum = np.asarray(maximum, dtype=float)
    if minimum.shape != (3,) or maximum.shape != (3,):
        raise ValueError("residual box needs 3D minimum/maximum")
    if (minimum > maximum).any() or not (np.isfinite(minimum).all() and
                                         np.isfinite(maximum).all()):
        raise ValueError("invalid residual box")
    if not math.isfinite(resolution) or resolution <= 0:
        raise ValueError("invalid residual resolution")
    counts = np.maximum(np.ceil((maximum - minimum) / resolution).astype(int), 1)
    if int(np.prod(counts)) > limit:
        raise ValueError("residual box too large; export the exact cells instead")
    axes = [minimum[i] + (np.arange(counts[i]) + 0.5) * resolution
            for i in range(3)]
    grid = np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1).reshape(-1, 3)
    return grid


def visibility_report(cells, hold, attitude_samples, residual_box=None,
                      resolution=None):
    cells = np.asarray(cells, dtype=float)
    if cells.ndim != 2 or cells.shape[1] != 3 or cells.shape[0] == 0:
        raise ValueError("cells must be a non-empty N x 3 array")
    if not np.isfinite(cells).all():
        raise ValueError("cells must be finite")
    hold = np.asarray(hold, dtype=float)
    if hold.shape != (3,) or not np.isfinite(hold).all():
        raise ValueError("invalid hold")
    if not attitude_samples:
        raise ValueError("empty attitude grid")
    camera = np.zeros(len(cells), dtype=bool)
    lidar = np.zeros(len(cells), dtype=bool)
    for roll, pitch, yaw in attitude_samples:
        rotation = rotation_matrix(roll, pitch, yaw)
        for index, cell in enumerate(cells):
            if not camera[index]:
                camera[index] = camera_visible(cell, hold, rotation)
            if not lidar[index]:
                lidar[index] = lidar_visible(cell, hold, rotation)
            if camera[index] and lidar[index]:
                continue
    visible = camera | lidar
    distances = np.linalg.norm(cells - hold, axis=1)
    max_sensor_range = max(CAMERA_MAX_RANGE_M, LIDAR_MAX_RANGE_M)
    range_limited = ~visible & (distances > max_sensor_range)
    fov_limited = ~visible & ~range_limited
    free_fraction = float(visible.mean())
    volume_reduction = None
    if residual_box is not None and resolution is not None:
        box = np.asarray(residual_box, dtype=float)
        volume = np.prod(np.maximum(box[1] - box[0], 0.0))
        if volume > 0:
            volume_reduction = float(visible.sum() * resolution ** 3 / volume)
    return {
        "cells": int(len(cells)),
        "visible": int(visible.sum()),
        "camera_visible": int(camera.sum()),
        "lidar_visible": int(lidar.sum()),
        "range_limited": int(range_limited.sum()),
        "fov_limited": int(fov_limited.sum()),
        "free_fraction": free_fraction,
        "envelope_volume_reduction": volume_reduction,
        "attitudes": len(attitude_samples),
        "visible_flags": visible.tolist(),
        "camera_flags": camera.tolist(),
        "lidar_flags": lidar.tolist(),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--residual", type=Path, required=True,
                        help='JSON {"minimum":[..],"maximum":[..],"resolution":..} '
                             'or {"cells":[[x,y,z],..]}')
    parser.add_argument("--hold", type=float, nargs=3, default=[0.0, 0.0, 4.5])
    parser.add_argument("--max-roll-deg", type=float, default=45.0)
    parser.add_argument("--max-pitch-deg", type=float, default=45.0)
    parser.add_argument("--step-deg", type=float, default=5.0)
    parser.add_argument("--report", type=Path, required=True)
    args = parser.parse_args()
    data = json.loads(args.residual.read_text())
    if "cells" in data:
        cells = np.asarray(data["cells"], dtype=float)
        box = resolution = None
    else:
        box = np.asarray([data["minimum"], data["maximum"]], dtype=float)
        resolution = float(data["resolution"])
        cells = residual_cells(box[0], box[1], resolution)
    samples = attitudes(math.radians(args.max_roll_deg),
                        math.radians(args.max_pitch_deg),
                        math.radians(args.step_deg))
    report = visibility_report(cells, np.asarray(args.hold, dtype=float), samples,
                               box, resolution)
    report.update({
        "workflow": "attitude_visibility",
        "hold_enu_m": list(map(float, args.hold)),
        "max_roll_deg": args.max_roll_deg,
        "max_pitch_deg": args.max_pitch_deg,
        "step_deg": args.step_deg,
        "residual": str(args.residual),
        "scope": "offline sensor-geometry gain; not runtime ray-cast evidence or "
                 "a substitute for the scan-action certificate",
    })
    report.pop("visible_flags", None)
    report.pop("camera_flags", None)
    report.pop("lidar_flags", None)
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(json.dumps(report, ensure_ascii=False, indent=2))
    print(json.dumps({k: report[k] for k in
                      ("cells", "visible", "camera_visible", "lidar_visible",
                       "range_limited", "fov_limited", "free_fraction",
                       "envelope_volume_reduction")}, ensure_ascii=False))


if __name__ == "__main__":
    main()
