#!/usr/bin/env python3
"""Score a matched pair of voxel replays against the static Gazebo visual scene."""
from __future__ import annotations

import argparse
from collections import Counter, defaultdict
from dataclasses import dataclass
import json
import math
from pathlib import Path

import numpy as np
from vtkmodules.vtkCommonCore import mutable
from vtkmodules.vtkCommonDataModel import vtkGenericCell

from verify_samples import digest, particle_bounds, scenes


MODES = ("legacy", "ground", "geometry", "full")
VOXEL_M = 0.25
SURFACE_PADDING_M = 0.04
DEPTH_RANGE_M = (0.25, 18.0)
EARLY_RETURN_MARGIN_M = 0.08
GROUPS = ("plant_surface", "plant_below_first_voxel_top", "enclosure_surface",
          "isolated_lidar_foreground")
MISSING_GROUPS = {
    "pipes": "The plant STL has no verified pipe labels.",
    "thin_edges": "A single-beam foreground sample does not identify a labeled thin edge.",
    "low_pipe_supports": "Height alone does not identify labeled pipe supports.",
}


@dataclass(frozen=True)
class ViewTruth:
    free: set
    visible: dict
    origin: np.ndarray
    rays: np.ndarray
    sample_indexes: np.ndarray
    sample_count: int
    range_limits: tuple
    first_parameters: np.ndarray


def voxel_key(point):
    return tuple(math.floor(axis / VOXEL_M) for axis in point)


def ray_cells(origin, ray, start, stop):
    """Yield half-open voxel cells with a positive-length ray intersection."""
    point = origin + start * ray
    cell = list(voxel_key(point))
    step = [int(value > 0) - int(value < 0) for value in ray]

    def crossing(axis):
        if not step[axis]:
            return math.inf
        boundary = (cell[axis] + int(step[axis] > 0)) * VOXEL_M
        return (boundary - origin[axis]) / ray[axis]

    next_crossing = [crossing(axis) for axis in range(3)]
    current = start
    while current < stop:
        leaving = min(next_crossing)
        if min(leaving, stop) > current:
            yield tuple(cell)
        if leaving >= stop:
            break
        for axis, value in enumerate(next_crossing):
            if abs(value - leaving) <= 1e-12:
                cell[axis] += step[axis]
                next_crossing[axis] = crossing(axis)
        current = max(current, leaving)


class CellClearance:
    """Exclude any cell whose enclosing sphere may touch a visual surface."""

    def __init__(self, scene, emitter):
        self.sphere_m = math.sqrt(3) * VOXEL_M / 2 + SURFACE_PADDING_M
        self.geometry = []
        for kind, inverse, asset, _, _ in scene.geometries:
            transform = inverse[:3, :3]
            radii = np.linalg.svd(transform, compute_uv=False)
            if not np.allclose(radii, radii[0]):
                raise ValueError("voxel clearance requires rigid or uniform-scale visual transforms")
            self.geometry.append((kind, transform, inverse[:3, 3], asset,
                                  self.sphere_m * radii[0]))
        self.emitter_low = np.asarray(emitter["minimum_m"])
        self.emitter_high = np.asarray(emitter["maximum_m"])
        self.cell = vtkGenericCell()
        self.cache = {}

    def in_emitter_region(self, key):
        point = (np.asarray(key) + 0.5) * VOXEL_M
        return bool(np.all(point >= self.emitter_low) and np.all(point <= self.emitter_high))

    def is_clear(self, key):
        if key not in self.cache:
            center = (np.asarray(key) + 0.5) * VOXEL_M
            self.cache[key] = not self.near_geometry(center)
        return self.cache[key]

    def near_geometry(self, center):
        for kind, transform, translation, asset, radius in self.geometry:
            point = transform @ center + translation
            if kind == "mesh":
                if asset.FindClosestPointWithinRadius(
                        point, radius, [0., 0., 0.], self.cell,
                        mutable(0), mutable(0), mutable(0.0)):
                    return True
                continue
            if kind == "box":
                gap = np.maximum(np.abs(point) - asset, 0.)
            elif kind == "plane":
                gap = (*np.maximum(np.abs(point[:2]) - asset, 0.), point[2])
            elif kind == "cylinder":
                cylinder_radius, half_height = asset
                gap = (max(0., math.hypot(*point[:2]) - cylinder_radius),
                       max(0., abs(point[2]) - half_height))
            else:
                raise ValueError(f"unsupported visual geometry: {kind}")
            if np.linalg.norm(gap) <= radius:
                return True
        return False


def frame_id(row):
    return row["view"], row["kind"]


def calibration(row):
    if row["kind"] == "depth":
        return row["width"], row["height"], tuple(row["K"])
    return tuple(row[field] for field in (
        "count", "angle_min", "angle_step", "range_min", "range_max"))


def load_clip(root, split, condition, world_hash, mesh_hash):
    path = root / split / condition / "clip.json"
    clip = json.loads(path.read_text())
    if (clip["format"], clip["split"], clip["condition"],
            clip["world_sha256"], clip["visual_mesh_sha256"]) != (
                1, split, condition, world_hash, mesh_hash):
        raise ValueError(f"capture identity or source asset mismatch: {path}")
    frames_per_view = clip["frames_per_view"]
    expected = {(tick, kind) for tick in range(len(clip["poses"]) * frames_per_view)
                for kind in ("depth", "lidar")}
    seen = set()
    intrinsics = {}
    previous_stamp = 0
    for row in clip["frames"]:
        sample = (row["tick"], row["kind"])
        if (sample not in expected or sample in seen
                or row["view"] != row["tick"] // frames_per_view
                or row["stamp_ns"] < previous_stamp or row["stamp_ns"] <= 0):
            raise ValueError(f"capture frame sequence mismatch: {path}")
        if intrinsics.setdefault(frame_id(row), calibration(row)) != calibration(row):
            raise ValueError(f"capture calibration changed within a view: {path}")
        seen.add(sample)
        previous_stamp = row["stamp_ns"]
    if not expected or seen != expected:
        raise ValueError(f"incomplete capture: {path}")
    return clip, intrinsics


def trace_view(visual, pose, mount, kind, intrinsics):
    yaw = pose[3]
    c, s = math.cos(yaw), math.sin(yaw)
    rotation = np.asarray(((c, -s, 0.), (s, c, 0.), (0., 0., 1.)))
    origin = np.asarray(pose[:3]) + rotation @ np.asarray(mount)
    if kind == "depth":
        width, height, matrix = intrinsics
        inverse = np.linalg.inv(np.asarray(matrix).reshape(3, 3))
        xs = np.rint(np.linspace(0, width - 1, min(width, 64))).astype(int)
        ys = np.rint(np.linspace(0, height - 1, min(height, 48))).astype(int)
        pixels = np.asarray([(x, y, 1.) for y in ys for x in xs])
        indexes = (ys[:, None] * width + xs).ravel()
        sample_count = width * height
        optical = pixels @ inverse.T
        optical /= optical[:, 2:3]
        rays = optical[:, [2, 0, 1]] * (1., -1., -1.)
        minimum, maximum = DEPTH_RANGE_M
    else:
        count, angle_min, angle_step, minimum, maximum = intrinsics
        angles = angle_min + np.arange(count) * angle_step
        rays = np.column_stack((np.cos(angles), np.sin(angles), np.zeros(count)))
        indexes = np.arange(count)
        sample_count = count
    rays = rays @ rotation.T
    free = set()
    groups = {name: set() for name in GROUPS}
    hits = [visual.first_hit(origin, ray, maximum) for ray in rays]
    for index, (ray, hit) in enumerate(zip(rays, hits)):
        distance = hit["parameter"] if hit else maximum
        if distance <= minimum:
            continue
        free.update(ray_cells(origin, ray, minimum, distance))
        if not hit:
            continue
        name = hit["model_name"]
        point = origin + distance * ray
        key = voxel_key(point)
        if name == "power_plant_env" and point[2] > 0.08:
            groups["plant_surface"].add(key)
            if point[2] < VOXEL_M:
                groups["plant_below_first_voxel_top"].add(key)
            if kind == "lidar" and 0 < index < len(hits) - 1:
                neighbor_limit = distance + max(VOXEL_M, 0.05 * distance)
                neighbors = (hits[index - 1], hits[index + 1])
                if maximum >= neighbor_limit and all(
                        other is None or other["parameter"] >= neighbor_limit
                        for other in neighbors):
                    groups["isolated_lidar_foreground"].add(key)
        elif name.startswith("indoor_enclosure_"):
            groups["enclosure_surface"].add(key)
    parameters = np.asarray([hit["parameter"] if hit else maximum for hit in hits])
    return ViewTruth(free, groups, origin, rays, indexes, sample_count,
                     (minimum, maximum), parameters)


def score_returns(folder, frames, truth, clearance):
    counts = defaultdict(Counter)
    for frame in frames:
        view = truth[frame_id(frame)]
        raw = np.fromfile(folder / frame["file"], dtype="<f4")
        if len(raw) != view.sample_count:
            raise ValueError(f"capture input sample size mismatch: {folder / frame['file']}")
        observed = raw[view.sample_indexes]
        minimum, maximum = view.range_limits
        valid = (np.isfinite(observed) & (observed >= minimum) & (observed < maximum)
                 & (view.first_parameters > minimum))
        early = valid & (view.first_parameters - observed > EARLY_RETURN_MARGIN_M)
        points = view.origin + observed[early, None] * view.rays[early]
        in_emitter = np.all((points >= clearance.emitter_low)
                            & (points <= clearance.emitter_high), axis=1)
        counts[frame["kind"]].update(
            sampled=len(observed), finite_in_range=int(valid.sum()),
            early=int(early.sum()), early_in_emitter_region=int(in_emitter.sum()))
    return dict(counts)


def score_replay(path, frames, truth, clearance):
    free = set()
    visible = {name: set() for name in GROUPS}
    seen_views = set()
    totals, hits = Counter(), Counter()
    tested_free = set()
    with path.open() as stream:
        for index, (sample, line) in enumerate(zip(frames, stream, strict=True)):
            output = json.loads(line)
            identity = ("tick", "kind", "stamp_ns")
            if any(output[field] != sample[field] for field in identity):
                raise ValueError(f"replay frame does not identify its capture sample: {path}:{index+1}")
            occupied = {tuple(key) for key in output["occupied"]}
            if (len(output["occupied"]) >= 200000 or len(occupied) != len(output["occupied"])
                    or any(len(key) != 3 or any(type(axis) is not int for axis in key) for key in occupied)):
                raise ValueError(f"incomplete or invalid occupied keys: {path}:{index+1}")
            view = frame_id(sample)
            if view not in seen_views:
                seen_views.add(view)
                free.update(truth[view].free)
                for name in GROUPS:
                    visible[name].update(truth[view].visible[name])
            if index + 1 == len(frames):
                continue
            duration = (frames[index+1]["stamp_ns"] - sample["stamp_ns"]) / 1e9
            if not duration:
                continue
            evaluated = occupied & free
            false = {key for key in evaluated if clearance.is_clear(key)}
            tested_free.update(false)
            in_emitter = sum(clearance.in_emitter_region(key) for key in false)
            totals.update(duration_s=duration, false_occupied_voxel_s=len(false)*duration,
                          emitter_false_occupied_voxel_s=in_emitter*duration)
            for name in GROUPS:
                totals[name] += len(visible[name]) * duration
                hits[name] += len(visible[name] & occupied) * duration
    return {
        "duration_s": totals["duration_s"],
        "false_occupied_voxel_s": totals["false_occupied_voxel_s"],
        "false_occupied_unique_voxels": len(tested_free),
        "emitter_false_occupied_voxel_s": totals["emitter_false_occupied_voxel_s"],
        "visible_geometry": {
            name: {"unique_truth_voxels": len(visible[name]), "truth_voxel_s": totals[name],
                   "occupied_truth_voxel_s": hits[name],
                   "recall": hits[name] / totals[name] if totals[name] else None}
            for name in GROUPS
        },
    }


def score_split(clips, replays, split, visual, clearance, world_hash, mesh_hash):
    clean, clean_calibration = load_clip(clips, split, "clean", world_hash, mesh_hash)
    smoke, smoke_calibration = load_clip(clips, split, "smoke", world_hash, mesh_hash)
    for field in ("poses", "mounts", "seed", "warmup_s", "frames_per_view", "phases"):
        if clean[field] != smoke[field]:
            raise ValueError(f"clean/smoke capture mismatch in {split}: {field}")
    if clean_calibration != smoke_calibration:
        raise ValueError(f"clean/smoke sensor calibration mismatch in {split}")
    truth = {
        (view, kind): trace_view(visual, clean["poses"][view], clean["mounts"][kind], kind, params)
        for (view, kind), params in clean_calibration.items()
    }
    cases, raw_echoes = {}, {}
    for clip in (clean, smoke):
        condition = clip["condition"]
        raw_echoes[condition] = score_returns(clips / split / condition, clip["frames"],
                                              truth, clearance)
        cases[condition] = {
            mode: score_replay(replays / split / condition / f"{mode}.jsonl",
                               clip["frames"], truth, clearance)
            for mode in MODES
        }
    smoke_scores = cases["smoke"]
    baseline = smoke_scores["legacy"]["false_occupied_voxel_s"]
    reduction = {mode: 1 - score["false_occupied_voxel_s"] / baseline if baseline else None
                 for mode, score in smoke_scores.items()}
    recall_loss_pp = {}
    for condition, modes in cases.items():
        losses = {}
        for name in GROUPS:
            before = modes["legacy"]["visible_geometry"][name]["recall"]
            after = modes["full"]["visible_geometry"][name]["recall"]
            losses[name] = 100 * (before - after) if before is not None and after is not None else None
        recall_loss_pp[condition] = losses
    return {
        "truth_ray_count_by_view_and_sensor": {
            f"{view}/{kind}": len(values.rays) for (view, kind), values in truth.items()
        },
        "modes_by_condition": cases,
        "raw_echo_counts_by_condition": raw_echoes,
        "full_recall_loss_percentage_points": recall_loss_pp,
        "smoke_false_occupancy_reduction": reduction,
        "smoke_false_occupancy_gate": {
            "minimum_reduction": 0.80,
            "status": ("unconfirmed" if reduction["full"] is None else
                       ("passed" if reduction["full"] >= 0.80 else "failed")),
        },
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--px4-root", required=True, type=Path)
    parser.add_argument("--clips", required=True, type=Path)
    parser.add_argument("--replays", required=True, type=Path)
    parser.add_argument("--split", choices=("calibration", "holdout"))
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    visual, _, world, _, _ = scenes(args.px4_root.resolve())
    mesh = visual.models / "power-plant/meshes/power-plant.stl"
    world_hash, mesh_hash = digest(world), digest(mesh)
    emitters = [emitter for emitter in particle_bounds(world, visual)
                if emitter["name"] == "smoke_emitter"]
    if len(emitters) != 1:
        raise ValueError("expected one source smoke_emitter")
    clearance = CellClearance(visual, emitters[0])
    report = {
        "world_sha256": world_hash,
        "visual_mesh_sha256": mesh_hash,
        "voxel_resolution_m": VOXEL_M,
        "cell_surface_padding_m": SURFACE_PADDING_M,
        "depth_truth_grid_max_pixels": [64, 48],
        "depth_mapper_range_m": DEPTH_RANGE_M,
        "early_return_margin_sensor_parameter_m": EARLY_RETURN_MARGIN_M,
        "free_truth": ("Positive-length segments of nominal depth and lidar rays before the visual "
                       "first hit, including rays through the emitter region. Cells within a padded "
                       "circumscribed sphere radius of any visual surface are excluded."),
        "recall_truth": ("Exact occupied-key match against cumulative visually exposed surface "
                         "cells. The last snapshot has no measured duration and is excluded."),
        "specific_surface_recall_gate": {"status": "unconfirmed", "max_loss_percentage_points": 2,
                                         "unavailable_labels": MISSING_GROUPS},
        "conditions": {
            split: score_split(args.clips, args.replays, split, visual, clearance, world_hash, mesh_hash)
            for split in ((args.split,) if args.split else ("calibration", "holdout"))
        },
    }
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print(args.output)


if __name__ == "__main__":
    main()
