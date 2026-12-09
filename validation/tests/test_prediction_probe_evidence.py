"""Regression cases for independent simulation truth and the authorized-sample denominator."""

from copy import deepcopy
import hashlib
import json
from pathlib import Path
import sys

import pytest


SITL = Path(__file__).resolve().parents[1] / "sitl"
sys.path.insert(0, str(SITL))
from prediction_collision_truth import StaticCollisionTruth, triangle_intersects
from prediction_probe_evidence import score_dataset, score_events


def authorization():
    return {
        "event": "probe_prediction_authorized", "prediction_model": "ray_kernel",
        "event_stamp_ns": 1000, "plan_generation": 1, "plan_serial": 4,
        "map_epoch": 1, "map_revision": 3, "ray_revision": 5, "resolution_m": .25,
        "prediction_cell_threshold": .1, "prediction_key_count": 2,
        "prediction_keys": [[0, 0, 12], [12, 0, 12]],
        "sweep_boxes": [{"rounded": False, "minimum": [-.1, -.1, 2.9], "maximum": [3.3, .3, 3.2]}],
    }


def test_runtime_authorization_not_prepared_or_shadow_drives_denominator():
    truth = StaticCollisionTruth(SITL / "worlds/room.sdf", SITL)
    event = authorization()
    candidates = [{**event, "event": "prepared_leg_probe"},
                  {"event": "probe_prediction_shadow", "predicted_cells": 2},
                  {"event": "probe_prediction_shadow", "predicted_cells": 0},
                  {**event, "prediction_model": "legacy_distance"}]
    stats, keys = score_events(candidates, truth, "ray_kernel", {})
    assert not keys
    assert stats["authorized_prediction_cell_exposures"]["fraction"] is None
    assert stats["authorized_short_sweep_intersection"]["samples"] == 0
    assert stats["shadow_evaluations"] == {"events": 2, "with_predicted_cells": 1}
    stats, keys = score_events([*candidates, event, {**event, "event_stamp_ns": 1001}],
                               truth, "ray_kernel", {})
    assert len(keys) == 2
    assert stats["accepted_plans"] == [{"generation": 1, "serial": 4}]
    assert stats["repeated_authorization_reports"] == 1
    assert stats["authorized_prediction_cell_exposures"] == {"errors": 1, "samples": 2, "fraction": .5}
    assert stats["authorized_short_sweep_intersection"] == {"errors": 1, "samples": 1, "fraction": 1.}


@pytest.mark.parametrize("failure", ("missing_identity", "truncated", "repeated_key", "outside_sweep",
                                     "missing_sweep", "threshold", "missing_ray_revision"))
def test_incomplete_authorization_evidence_cannot_supply_samples(failure):
    truth = StaticCollisionTruth(SITL / "worlds/room.sdf", SITL)
    event = authorization()
    if failure == "missing_identity":
        event.pop("plan_serial")
    elif failure == "truncated":
        event["prediction_keys"].pop()
    elif failure == "repeated_key":
        event["prediction_keys"][1] = event["prediction_keys"][0]
    elif failure == "outside_sweep":
        event["prediction_keys"][1] = [20, 0, 12]
    elif failure == "missing_sweep":
        event["sweep_boxes"].clear()
    elif failure == "threshold":
        event["prediction_cell_threshold"] = .2
    elif failure == "missing_ray_revision":
        event.pop("ray_revision")
    result, keys = score_events([event], truth, "ray_kernel", {}, expected_threshold=.1)
    assert result["integrity_errors"]
    assert result["authorized_prediction_cell_exposures"]["samples"] == 0
    assert not keys


def test_prediction_cell_touching_quantized_sweep_boundary_keeps_membership():
    truth = StaticCollisionTruth(SITL / "worlds/room.sdf", SITL)
    event = {**authorization(), "resolution_m": .1, "prediction_key_count": 1,
             "prediction_keys": [[3, 0, 30]],
             "sweep_boxes": [{"rounded": False, "minimum": [.2, -.1, 2.9],
                              "maximum": [.3, .1, 3.1]}]}
    result, keys = score_events([event], truth, "ray_kernel", {})
    assert not result["integrity_errors"]
    assert keys == {(.1, (3, 0, 30))}


def test_zero_key_plan_is_excluded_but_incomplete_runtime_audit_is_reported():
    truth = StaticCollisionTruth(SITL / "worlds/room.sdf", SITL)
    event = {**authorization(), "prediction_key_count": 0, "prediction_keys": []}
    incomplete = {**event, "event": "probe_prediction_audit_incomplete", "plan_serial": 5}
    result, keys = score_events([event, incomplete], truth, "ray_kernel", {})
    assert not keys
    assert result["authorizations_with_no_prediction_keys"] == 1
    assert result["authorized_short_sweep_intersection"]["samples"] == 0
    assert result["integrity_errors"] == ["plan 1/5: runtime authorization audit incomplete"]


def test_truth_checks_voxel_extent_vertical_cylinder_and_rounded_sweep():
    truth = StaticCollisionTruth(SITL / "worlds/room.sdf", SITL)
    # The voxel touches the cylinder although its center lies outside.
    assert truth.intersects((3.30, 0., 3.), (3.55, .25, 3.25))
    assert not truth.intersects((3.30, 0., 4.), (3.55, .25, 4.25))
    assert truth.intersects((1.6, -1.4, 2.6), (2.8, -.2, 3.4))
    assert not truth.intersects((1.6, -1.4, 2.6), (2.8, -.2, 3.4), (2.2, -.8, 3.), (2.2, -.8, 3.), .6)


def test_triangle_sweep_clips_height_and_does_not_fill_rounded_corner():
    triangle = ((.8, .8, 0.), (1., .8, 0.), (.8, 1., 0.))
    assert triangle_intersects(triangle, (-1., -1., 0.), (1., 1., 1.), (0., 0., 0.), (0., 0., 0.), 0.)
    assert not triangle_intersects(triangle, (-1., -1., 0.), (1., 1., 1.), (0., 0., 0.), (0., 0., 0.), 1.)
    assert not triangle_intersects(triangle, (-1., -1., .1), (1., 1., 1.), (0., 0., 0.), (0., 0., 0.), 0.)


def test_sdf_collision_mesh_uses_its_world_pose_and_scale(tmp_path):
    pytest.importorskip("vtkmodules")
    (tmp_path / "triangle.stl").write_text("""solid sample
facet normal 0 0 1
outer loop
vertex 0 0 0
vertex 1 0 0
vertex 0 1 0
endloop
endfacet
endsolid sample
""")
    world = tmp_path / "sample.sdf"
    world.write_text("""<sdf version="1.9"><world name="sample">
      <model name="mesh"><static>true</static><pose>2 0 3 0 0 0</pose>
        <link name="body"><collision name="triangle"><geometry>
          <mesh><uri>triangle.stl</uri><scale>2 1 1</scale></mesh>
        </geometry></collision></link>
      </model>
    </world></sdf>""")
    truth = StaticCollisionTruth(world, tmp_path)
    assert truth.intersects((3.4, .05, 2.95), (3.6, .2, 3.05))
    assert not truth.intersects((3.5, .8, 2.95), (3.7, .9, 3.05))
    assert not truth.intersects((3.4, .05, 3.1), (3.6, .2, 3.2))


def write_run(directory, scenario, events, expected_threshold=.1):
    directory.mkdir()
    world = SITL / "worlds" / f"{scenario}.sdf"
    manifest = {
        "world": str(world), "world_sha256": hashlib.sha256(world.read_bytes()).hexdigest(),
        "prediction_probe_calibration": {
            "world_models": str(SITL),
            "resolved_settings": {"mission": {} if expected_threshold is None else
                                  {"prediction_probe_cell_threshold": expected_threshold}},
        },
        "runtime_identity": {"actual_cpp_executables": [
            {"path": "voxel_mapper_node", "sha256": "0"*64},
            {"path": "offboard_mission_node", "sha256": "1"*64}]},
    }
    (directory / "manifest.json").write_text(json.dumps(manifest))
    (directory / "report.json").write_text(json.dumps({
        "flight_acceptance_executed": True, "checks": {"code_and_resources_unchanged_during_run": True},
    }))
    (directory / "events.jsonl").write_text("".join(json.dumps(row) + "\n" for row in events))
    return directory


def test_repeated_runs_do_not_increase_unique_samples_or_pass_the_held_out_gate(tmp_path):
    trial = authorization()
    trial["prediction_key_count"] = 1
    trial["prediction_keys"] = [[0, 0, 12]]
    trial["sweep_boxes"][0]["maximum"] = [.3, .3, 3.2]
    repeated = deepcopy(trial)
    repeated["plan_serial"] += 1
    evaluation = write_run(tmp_path / "evaluation", "two_rooms", [trial, repeated])
    evaluation2 = write_run(tmp_path / "evaluation2", "two_rooms", [trial])
    training = write_run(tmp_path / "training", "room", [])
    result = score_dataset((evaluation, evaluation2), (training,))
    assert result["checks"]["held_out_layouts_disjoint_from_supplied_tuning_runs"]
    assert result["checks"]["evidence_integrity"]
    assert not result["passed"]
    assert not result["checks"]["minimum_unique_authorized_cells"]
    assert result["unique_authorized_prediction_cells"] == {"errors": 0, "samples": 1, "fraction": 0.}
    assert result["authorized_short_sweep_intersection"]["samples"] == 3
    training_same_layout = write_run(tmp_path / "same_layout", "two_rooms", [])
    assert not score_dataset((evaluation,), (training_same_layout,))["checks"][
        "held_out_layouts_disjoint_from_supplied_tuning_runs"]


def test_identical_flight_files_cannot_hide_runtime_threshold_changes(tmp_path):
    training = write_run(tmp_path / "training", "room", [])
    first = write_run(tmp_path / "first", "two_rooms", [authorization()], expected_threshold=None)
    second = write_run(tmp_path / "second", "two_rooms",
                       [{**authorization(), "prediction_cell_threshold": .2}], expected_threshold=None)
    result = score_dataset((first, second), (training,))
    assert result["checks"]["same_prediction_configuration_executables_and_voxel_size"]
    assert not result["checks"]["single_effective_prediction_cell_threshold"]
    assert result["effective_prediction_cell_thresholds"] == [.1, .2]


def test_prepared_only_tuning_run_cannot_establish_held_out_layout(tmp_path):
    training = write_run(tmp_path / "training", "room", [])
    (training / "report.json").write_text(json.dumps({"prepared_only": True}))
    evaluation = write_run(tmp_path / "evaluation", "two_rooms", [authorization()])
    result = score_dataset((evaluation,), (training,))
    assert not result["checks"]["held_out_layouts_disjoint_from_supplied_tuning_runs"]
    assert not result["checks"]["evidence_integrity"]
    assert result["errors"] == [f"{training}: run did not enter flight acceptance"]


def test_logged_probabilities_rescore_authorized_cells_by_threshold():
    truth = StaticCollisionTruth(SITL / "worlds/room.sdf", SITL)
    event = {**authorization(), "prediction_probabilities": [.15, .25]}
    result, keys = score_events([event], truth, "ray_kernel", {})
    assert not result["integrity_errors"] and len(keys) == 2
    by_threshold = result["authorized_cell_exposures_by_probability_threshold"]
    assert by_threshold["0.2"]["samples"] == 1
    assert by_threshold["0.3"] == result["authorized_prediction_cell_exposures"]
    assert result["authorizations_without_probabilities"] == 0
    legacy, _ = score_events([authorization()], truth, "ray_kernel", {})
    assert legacy["authorizations_without_probabilities"] == 1
    assert legacy["authorized_cell_exposures_by_probability_threshold"]["0.3"]["samples"] == 0
    for bad in ([.15], [.15, 1.5], [.15, None]):
        broken, keys = score_events([{**event, "prediction_probabilities": bad}],
                                    truth, "ray_kernel", {})
        assert broken["integrity_errors"] and not keys
