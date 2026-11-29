"""Verify that the Issue #46 evidence counts distinct certified translations."""

import importlib.util
from pathlib import Path
import sys

import pytest


RUNNER = Path(__file__).resolve().parents[1] / "sitl" / "run_acceptance.py"
SPEC = importlib.util.spec_from_file_location("issue46_acceptance", RUNNER)
acceptance = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(acceptance)


def motion_run():
    column = {"center_enu_m": [0.0, 0.0, 0.1], "radius_m": 3.0,
              "z_min_m": 0.1, "z_max_m": 6.3}
    states, events, navigation = [], [], []
    for generation in (10, 11, 12):
        sample = generation * 1_000_000_000
        stop_sample = sample + 200_000_000
        envelope = {"shape": "aabb", "minimum_m": [0.0, -0.5, 4.0],
                    "maximum_m": [2.0 if generation == 10 else 3.1, 0.5, 5.4]}
        states.append({"motion_admission_generation": generation, "phase": "EXPLORE",
                       "motion_mode": "TRACKING", "motion_stop_certificate_valid": True,
                       "odom_sample_stamp_ns": sample, "motion_stopping_envelope_enu": envelope})
        events.append({"event": "motion_admission_leg_stopped", "generation": generation,
                       "stop_sample_ns": stop_sample})
        navigation.extend([
            {"sample_ns": sample, "position": [2.0, 0.0, 5.0],
             "velocity": [0.15, 0.0, 0.0], "covariance_valid": True},
            {"sample_ns": stop_sample, "position": [2.1, 0.0, 5.0],
             "velocity": [0.04, 0.0, 0.0], "covariance_valid": True},
        ])
    return states, events, navigation, column


def test_evidence_counts_two_later_leg_generations_and_reports_vehicle_position():
    states, events, navigation, column = motion_run()
    result = acceptance.motion_envelope_admission_evidence(states, events, navigation, column, 0.08)
    assert result["passed"]
    assert result["later_crossing_generations"] == [11, 12]
    assert result["admitted_translation_legs"][1]["crossing"]["vehicle_center_outside_column"] is False


def test_executor_sample_timestamp_takes_precedence_over_mission_odometry():
    states, events, navigation, column = motion_run()
    states[-1]["motion_admission_sample_stamp_ns"] = states[-1]["odom_sample_stamp_ns"]
    states[-1]["odom_sample_stamp_ns"] = -1
    assert acceptance.motion_envelope_admission_evidence(states, events, navigation, column, 0.08)["passed"]
    states[-1]["motion_admission_sample_stamp_ns"] = -1
    assert not acceptance.motion_envelope_admission_evidence(states, events, navigation, column, 0.08)["passed"]


@pytest.mark.parametrize("arguments", (
    ["--scenario", "room"],
    ["--scenario", "powerplant", "--stop-after", "scan"],
    ["--scenario", "powerplant", "--stop-after", "mission", "--detection-mode", "yolo", "--image-chain-only"],
))
def test_opt_in_rejects_runs_without_an_actual_plant_mission(monkeypatch, arguments):
    monkeypatch.setattr(sys, "argv", [str(RUNNER), "--motion-envelope-admission", *arguments])
    with pytest.raises(SystemExit) as error:
        acceptance.parse_args()
    assert error.value.code == 2


def test_opt_in_accepts_actual_plant_mission_preparation(monkeypatch):
    monkeypatch.setattr(sys, "argv", [str(RUNNER), "--motion-envelope-admission", "--scenario", "powerplant",
                                     "--stop-after", "mission", "--prepare-only"])
    assert acceptance.parse_args().motion_envelope_admission


@pytest.mark.parametrize("failure", (
    "duplicate_generation", "missing_stop", "old_stop", "unpaired_navigation",
    "moving_stop", "invalid_certificate", "scanning", "rounded_box_not_crossing",
))
def test_evidence_requires_eligible_crossing_and_independent_later_stop(failure):
    states, events, navigation, column = motion_run()
    if failure == "duplicate_generation":
        states[-1]["motion_admission_generation"] = 11
    elif failure == "missing_stop":
        events.pop()
    elif failure == "old_stop":
        events[-1]["stop_sample_ns"] = navigation[1]["sample_ns"]
    elif failure == "unpaired_navigation":
        navigation.pop(-2)
    elif failure == "moving_stop":
        navigation[-1]["velocity"] = [0.09, 0.0, 0.0]
    elif failure == "invalid_certificate":
        states[-1]["motion_stop_certificate_valid"] = False
    elif failure == "scanning":
        states[-1]["phase"] = "HOVER_SCAN"
    elif failure == "rounded_box_not_crossing":
        states[-1]["motion_stopping_envelope_enu"] = {
            "shape": "reference_box_plus_cylinder", "horizontal_radius_m": 0.8,
            "minimum_m": [0.5, 0.5, 4.0], "maximum_m": [2.3, 2.3, 5.4],
            "reference_minimum_m": [1.3, 1.3, 4.0], "reference_maximum_m": [1.5, 1.5, 5.4],
        }
    result = acceptance.motion_envelope_admission_evidence(states, events, navigation, column, 0.08)
    assert not result["passed"]
    assert result["later_crossing_generations"] == [11]


def initial_scan_events():
    def event(name, ns, **fields):
        return {"event": name, "event_stamp_ns": ns * 1_000_000_000, "phase": "HOVER_SCAN",
                "motion_stop_certificate_valid": True, **fields}

    first_leg = {"generation": 11, "goal_enu_m": [0.6, 0.2, 5.0], "yaw_rad": .25,
                 "reference_duration_scale": 1.25}
    return [event("phase_changed", 12),
            event("initial_scan_intent_checked", 13, intent="first_leg", authorized=False,
                  reason="UNKNOWN_MOTION_ENVELOPE"),
            event("initial_scan_targeted_action_started", 14, generation=10, action="yaw"),
            event("initial_scan_targeted_action_finished", 16, generation=10, action="yaw",
                  new_free=20, new_occupied=1),
            event("initial_scan_intent_checked", 17, intent="first_leg", authorized=True, **first_leg),
            event("initial_scan_complete", 18, accepted_observations=3, **first_leg),
            {**event("motion_admission_leg_stopped", 22, **first_leg), "phase": "EXPLORE"}]


def test_targeted_initial_scan_matches_exact_intent_and_measures_observation():
    result = acceptance.initial_scan_admission_evidence(initial_scan_events(), targeted=True)
    assert result["passed"]
    assert result["elapsed_sim_s"] == 6.0
    assert result["first_leg_rejections_by_reason"] == {"UNKNOWN_MOTION_ENVELOPE": 1}
    assert result["targeted_actions"][0]["new_free"] == 20


def test_no_scan_actions_needed_for_directly_certified_first_leg():
    events = initial_scan_events()
    events = [events[0], *events[-3:]]
    assert acceptance.initial_scan_admission_evidence(events, targeted=True)["passed"]


@pytest.mark.parametrize("failure", ("different_intent", "missing_certificate", "missing_action_outcome",
                                    "different_executed_timing"))
def test_targeted_initial_scan_rejects_missing_or_incompatible_evidence(failure):
    events = initial_scan_events()
    if failure == "different_intent":
        events[-2]["generation"] += 1
    elif failure == "missing_certificate":
        events[-2]["motion_stop_certificate_valid"] = False
    elif failure == "missing_action_outcome":
        events.pop(3)
    elif failure == "different_executed_timing":
        events[-1]["reference_duration_scale"] = 1.0
    assert not acceptance.initial_scan_admission_evidence(events, targeted=True)["passed"]


def test_legacy_initial_scan_reports_elapsed_without_targeted_events():
    events = initial_scan_events()
    result = acceptance.initial_scan_admission_evidence([events[0], events[-2]], targeted=False)
    assert result["passed"]
    assert result["workflow"] == "legacy_yaw"
    assert result["elapsed_sim_s"] == 6.0


def test_legacy_initial_scan_option_requires_existing_strict_admission_flag(monkeypatch):
    arguments = [str(RUNNER), "--scenario", "powerplant", "--stop-after", "mission", "--legacy-initial-scan"]
    monkeypatch.setattr(sys, "argv", arguments)
    with pytest.raises(SystemExit) as error:
        acceptance.parse_args()
    assert error.value.code == 2
    monkeypatch.setattr(sys, "argv", [*arguments, "--motion-envelope-admission"])
    args = acceptance.parse_args()
    assert args.motion_envelope_admission and args.legacy_initial_scan
