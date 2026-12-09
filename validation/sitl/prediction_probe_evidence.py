#!/usr/bin/env python3
"""Score runtime-authorized prediction cells and short sweeps against offline SDF truth."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from prediction_collision_truth import StaticCollisionTruth, bounds_overlap, horizontal_gap


AUTHORIZATION_EVENT = "probe_prediction_authorized"
MINIMUM_CELLS = 10_000
MAXIMUM_FALSE_FREE = .01
MODELS = ("ray_kernel", "legacy_distance")
# Diagnostic re-scoring of authorized cells; the gate uses the run-time threshold.
DIAGNOSTIC_THRESHOLDS = (.2, .3)


def positive_integer(value):
    return type(value) is int and value > 0


def finite_number(value):
    return type(value) in (int, float) and math.isfinite(value)


def coordinates(value):
    return isinstance(value, list) and len(value) == 3 and all(map(finite_number, value))


def voxel_bounds(key, resolution):
    return [axis * resolution for axis in key], [(axis + 1) * resolution for axis in key]


def sweep_box(row):
    low, high = row.get("minimum"), row.get("maximum")
    if not (coordinates(low) and coordinates(high)) or any(a > b for a, b in zip(low, high)):
        raise ValueError("invalid sweep box bounds")
    if row.get("rounded") is False:
        return low, high, low, high, 0.
    if row.get("rounded") is not True:
        raise ValueError("unsupported sweep geometry")
    ref_low, ref_high = row.get("reference_minimum"), row.get("reference_maximum")
    radius = row.get("horizontal_radius_m")
    if not (coordinates(ref_low) and coordinates(ref_high) and finite_number(radius) and radius >= 0.):
        raise ValueError("invalid rounded sweep geometry")
    if any(a > b for a, b in zip(ref_low, ref_high)):
        raise ValueError("invalid rounded sweep reference bounds")
    # The runtime's bounding box is a broad phase, sized from this XY reference box.
    if any(lo > a - radius + 3e-6 or b + radius - 3e-6 > hi
           for lo, hi, a, b in zip(low[:2], high[:2], ref_low[:2], ref_high[:2])):
        raise ValueError("rounded sweep is not enclosed by its reported bounds")
    return low, high, ref_low, ref_high, radius


def keys_from_event(event):
    keys = event.get("prediction_keys")
    count = event.get("prediction_key_count")
    if type(count) is not int or count < 0 or not isinstance(keys, list) or len(keys) != count:
        raise ValueError("missing or truncated full prediction key list")
    unique = set()
    for key in keys:
        if not isinstance(key, list) or len(key) != 3 or any(type(axis) is not int for axis in key):
            raise ValueError("invalid prediction key")
        unique.add(tuple(key))
    if len(unique) != count:
        raise ValueError("duplicate prediction keys in a single authorization")
    return unique


def probabilities_from_event(event, count):
    """Optional per-key probabilities aligned with ``prediction_keys`` (None if absent)."""
    values = event.get("prediction_probabilities")
    if values is None:
        return None
    if (not isinstance(values, list) or len(values) != count
            or not all(finite_number(value) and 0. <= value <= 1. for value in values)):
        raise ValueError("prediction probabilities do not match the prediction keys")
    return values


def ratio_row(errors, samples):
    return {"errors": errors, "samples": samples, "fraction": errors / samples if samples else None}


def score_events(events, truth, model, occupied_by_key, expected_threshold=None):
    """Collect each accepted plan once and deduplicate correlated cells across runs per layout."""
    accepted = {}
    issues = []
    total_keys = occupied_keys = bad_legs = repeat_reports = 0
    shadow_count = shadow_with_predictions = 0
    predicted_plans = []
    key_ids, thresholds = set(), set()
    by_threshold = {f"{limit:.1f}": [0, 0] for limit in DIAGNOSTIC_THRESHOLDS}
    plans_without_probabilities = 0
    for row in events:
        event = row.get("event")
        if event in ("test_obstacle_request_started", "test_obstacle_service_response"):
            issues.append("dynamic injection event requires time-dependent truth")
        if event == "probe_prediction_shadow":
            shadow_count += 1
            shadow_with_predictions += int(positive_integer(row.get("predicted_cells")))
            continue
        if row.get("prediction_model") != model:
            continue
        if event == "probe_prediction_audit_incomplete":
            issues.append(f"plan {row.get('plan_generation')}/{row.get('plan_serial')}: runtime authorization audit incomplete")
        if event != AUTHORIZATION_EVENT:
            continue
        generation = row.get("plan_generation")
        serial = row.get("plan_serial")
        plan = (generation, serial)
        try:
            if not all(map(positive_integer, (generation, serial, row.get("map_epoch"),
                                              row.get("map_revision"), row.get("event_stamp_ns")))):
                raise ValueError("missing plan, map or event identity")
            threshold = row.get("prediction_cell_threshold")
            if (not finite_number(threshold) or not 0. <= threshold <= 1.
                    or expected_threshold is not None and abs(threshold - expected_threshold) > 1e-6):
                raise ValueError("run-time prediction threshold does not match the evidence configuration")
            payload = {key: row.get(key) for key in ("map_epoch", "map_revision", "ray_revision",
                       "resolution_m", "prediction_keys", "prediction_key_count", "sweep_boxes",
                       "prediction_cell_threshold", "prediction_probabilities")}
            if plan in accepted:
                if payload != accepted[plan]:
                    raise ValueError("conflicting duplicate authorization")
                repeat_reports += 1
                continue
            resolution = row.get("resolution_m")
            if not finite_number(resolution) or resolution <= 0.:
                raise ValueError("invalid prediction voxel resolution")
            keys = keys_from_event(row)
            probabilities = probabilities_from_event(row, len(keys))
            if keys and model == "ray_kernel" and not positive_integer(row.get("ray_revision")):
                raise ValueError("missing ray revision for authorized prediction keys")
            raw_boxes = row.get("sweep_boxes")
            if not isinstance(raw_boxes, list) or not raw_boxes or not all(isinstance(box, dict) for box in raw_boxes):
                raise ValueError("missing full authorized sweep")
            boxes = [sweep_box(box) for box in raw_boxes]
            # Initial/stop/return evidence may reuse a voxel, but every authorized
            # prediction key must intersect at least one reported certified volume.
            bounds = {key: voxel_bounds(key, resolution) for key in keys}
            # Match the C++ certification tolerance, allowing the twelve decimal places in the event.
            tolerance = 1e-9 * max(1., resolution) + 1e-12
            if any(not any(bounds_overlap(low, high, box[0], box[1], tolerance) and
                           horizontal_gap(low, high, box[2], box[3]) <= box[4] + tolerance
                           for box in boxes) for low, high in bounds.values()):
                raise ValueError("prediction key lies outside all reported sweep boxes")
        except (TypeError, ValueError) as error:
            issues.append(f"plan {plan}: {error}")
            continue
        accepted[plan] = payload
        if not keys:
            continue
        thresholds.add(round(threshold, 6))
        predicted_plans.append(plan)
        total_keys += len(keys)
        bad_legs += int(any(truth.intersects(*box) for box in boxes))
        for key, (low, high) in bounds.items():
            key_id = (resolution, key)
            if key_id not in occupied_by_key:
                occupied_by_key[key_id] = truth.intersects(low, high)
            occupied_keys += int(occupied_by_key[key_id])
            key_ids.add(key_id)
        if probabilities is None:
            plans_without_probabilities += 1
        else:
            # The event lists keys sorted; pair them back with their probabilities.
            ordered = [tuple(key) for key in row["prediction_keys"]]
            for key, probability in zip(ordered, probabilities):
                occupied = occupied_by_key[(resolution, key)]
                for limit in DIAGNOSTIC_THRESHOLDS:
                    if probability <= limit + 1e-9:
                        counts = by_threshold[f"{limit:.1f}"]
                        counts[0] += int(occupied)
                        counts[1] += 1
    return {
        "accepted_plans": [{"generation": generation, "serial": serial}
                           for generation, serial in sorted(predicted_plans)],
        "authorized_prediction_cell_exposures": ratio_row(occupied_keys, total_keys),
        "authorized_short_sweep_intersection": ratio_row(bad_legs, len(predicted_plans)),
        "authorized_cell_exposures_by_probability_threshold":
            {limit: ratio_row(*counts) for limit, counts in by_threshold.items()},
        "authorizations_without_probabilities": plans_without_probabilities,
        "authorizations_with_no_prediction_keys": len(accepted) - len(predicted_plans),
        "repeated_authorization_reports": repeat_reports,
        "effective_prediction_cell_thresholds": sorted(thresholds),
        "shadow_evaluations": {"events": shadow_count, "with_predicted_cells": shadow_with_predictions},
        "integrity_errors": sorted(set(issues)),
    }, key_ids


def read_events(path):
    with path.open() as source:
        for line_number, line in enumerate(source, 1):
            if line.strip():
                row = json.loads(line)
                if not isinstance(row, dict):
                    raise ValueError(f"invalid event at {path}:{line_number}")
                yield row


def run_metadata(directory):
    manifest = json.loads((directory / "manifest.json").read_text())
    scope = manifest.get("prediction_probe_calibration", {})
    if not scope.get("world_models") or not isinstance(scope.get("resolved_settings"), dict):
        raise ValueError(f"{directory} was not recorded with --prediction-probe-calibration")
    identity = manifest.get("runtime_identity", {}).get("actual_cpp_executables", [])
    executables = {Path(entry["path"]).name: entry.get("sha256") for entry in identity}
    if set(executables) != {"offboard_mission_node", "voxel_mapper_node"} or not all(executables.values()):
        raise ValueError(f"{directory} has no verified runtime binary identities")
    if not scope["resolved_settings"]:
        raise ValueError(f"{directory} has no prediction configuration")
    world = Path(manifest["world"])
    actual_world_hash = hashlib.sha256(world.read_bytes()).hexdigest()
    if actual_world_hash != manifest.get("world_sha256"):
        raise ValueError(f"SDF changed since {directory}")
    for entry in (manifest.get("powerplant_asset_audit") or {}).get("verified_files", []):
        path = Path(manifest["powerplant_asset_audit"]["asset_root"]) / entry["path"]
        if hashlib.sha256(path.read_bytes()).hexdigest() != entry["sha256"]:
            raise ValueError(f"collision/visual scene asset changed since {directory}: {path}")
    return world, Path(scope["world_models"]), scope["resolved_settings"], executables


def score_dataset(runs, tuning_runs, model="ray_kernel"):
    errors, diagnostics, truths, occupied_by_layout = [], [], {}, {}
    tuning_layouts, evaluated_layouts, configurations, resolutions = set(), set(), set(), set()
    thresholds = set()
    if set(runs) & set(tuning_runs):
        errors.append("a run was listed in both tuning and evaluation")
    for directory in (*tuning_runs, *dict.fromkeys(runs)):
        try:
            world, models, settings, executables = run_metadata(directory)
            report = json.loads((directory / "report.json").read_text())
            if not report.get("flight_acceptance_executed"):
                raise ValueError("run did not enter flight acceptance")
            if not report.get("checks", {}).get("code_and_resources_unchanged_during_run"):
                raise ValueError("runtime or resources were not verified stable")
            truth = truths.get((world, models))
            if truth is None:
                truth = truths[(world, models)] = StaticCollisionTruth(world, models)
            layout = truth.fingerprint()
            if directory in tuning_runs:
                tuning_layouts.add(layout)
                continue
            evaluated_layouts.add(layout)
            selected = settings["mission"].get("prediction_probe_model", "ray_kernel")
            if selected != model:
                raise ValueError(f"run selected {selected!r}, scorer selected {model!r}")
            configurations.add(json.dumps([settings, executables], sort_keys=True))
            occupancy = occupied_by_layout.setdefault(layout, {})
            threshold = settings["mission"].get("prediction_probe_cell_threshold")
            evidence, key_ids = score_events(
                read_events(directory / "events.jsonl"), truth, model, occupancy, threshold)
            evidence.update(run=str(directory), layout_sha256=layout)
            diagnostics.append(evidence)
            resolutions.update(resolution for resolution, _ in key_ids)
            thresholds.update(evidence["effective_prediction_cell_thresholds"])
            errors.extend(f"{directory}: {error}" for error in evidence["integrity_errors"])
        except (ImportError, KeyError, OSError, TypeError, ValueError, ET.ParseError) as error:
            errors.append(f"{directory}: {error}")
    independent = bool(tuning_layouts and evaluated_layouts and tuning_layouts.isdisjoint(evaluated_layouts))
    cells_by_layout = {layout: ratio_row(sum(occupancy.values()), len(occupancy))
                       for layout, occupancy in sorted(occupied_by_layout.items())}
    cells = ratio_row(sum(row["errors"] for row in cells_by_layout.values()),
                      sum(row["samples"] for row in cells_by_layout.values()))
    sweeps = ratio_row(sum(run["authorized_short_sweep_intersection"]["errors"] for run in diagnostics),
                       sum(run["authorized_short_sweep_intersection"]["samples"] for run in diagnostics))
    checks = {
        "evidence_integrity": not errors,
        "held_out_layouts_disjoint_from_supplied_tuning_runs": independent,
        "same_prediction_configuration_executables_and_voxel_size": len(configurations) == 1 and len(resolutions) == 1,
        "single_effective_prediction_cell_threshold": len(thresholds) == 1,
        "minimum_unique_authorized_cells": cells["samples"] >= MINIMUM_CELLS,
        "false_free_within_sitl_limit": cells["fraction"] is not None and cells["fraction"] <= MAXIMUM_FALSE_FREE,
        "accepted_short_sweeps_available": sweeps["samples"] > 0,
    }
    return {
        "passed": all(checks.values()), "checks": checks, "prediction_model": model,
        "unique_authorized_prediction_cells": cells,
        "unique_authorized_prediction_cells_by_layout": cells_by_layout,
        "authorized_short_sweep_intersection": sweeps,
        # Diagnostic only: per-exposure counts (not deduplicated) re-scored at
        # stricter thresholds using the logged per-key probabilities.
        "authorized_cell_exposures_by_probability_threshold": {
            f"{limit:.1f}": ratio_row(
                sum(run["authorized_cell_exposures_by_probability_threshold"][f"{limit:.1f}"]["errors"]
                    for run in diagnostics),
                sum(run["authorized_cell_exposures_by_probability_threshold"][f"{limit:.1f}"]["samples"]
                    for run in diagnostics))
            for limit in DIAGNOSTIC_THRESHOLDS},
        "effective_prediction_cell_thresholds": sorted(thresholds),
        "shadow_evaluations": {key: sum(run["shadow_evaluations"][key] for run in diagnostics)
                               for key in ("events", "with_predicted_cells")},
        "minimum_unique_cells": MINIMUM_CELLS, "maximum_false_free_fraction": MAXIMUM_FALSE_FREE,
        "tuning_layout_sha256": sorted(tuning_layouts), "evaluated_layout_sha256": sorted(evaluated_layouts),
        "errors": errors, "runs": diagnostics,
        "cell_sample_identity": "static SDF collision scene, voxel resolution, voxel index",
        "truth_scope": "static Gazebo collision volumes and STL triangle contacts; dynamic obstacles excluded",
        "sweep_scope": "union of runtime-authorized sweep boxes, including reported reserve boxes",
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs="+", help="held-out SITL run directories")
    parser.add_argument("--tuning-run", type=Path, action="append", required=True,
                        help="tuning SITL run directory; repeat for all layouts used during tuning")
    parser.add_argument("--model", choices=MODELS, default="ray_kernel")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    report = score_dataset(tuple(path.resolve() for path in args.runs),
                           tuple(path.resolve() for path in args.tuning_run), args.model)
    result = json.dumps(report, indent=2, allow_nan=False) + "\n"
    if args.output:
        args.output.write_text(result)
    print(result, end="")
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
