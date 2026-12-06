#!/usr/bin/env python3
"""Summarize Issue #46 SITL runs for the A/B/C comparison.

Reads events.jsonl and mission.log from each run directory and prints the
stage-1/3 metrics: first-leg ready/stop times, legs, probe plans/adoptions,
switch-point stops, contradictions and strict rolling continuations.
"""

from __future__ import annotations

import argparse
from bisect import bisect_left, bisect_right
import json
import math
import re
from statistics import median
from pathlib import Path

ADOPT = re.compile(
    r"loop_adopt_prepared: gen=(\d+) ok probe=(\d) "
    r"target=\[([-\d.]+),([-\d.]+),([-\d.]+)\] duration=([-\d.]+)")


def load_jsonl(path: Path) -> list[dict]:
    if not path.exists():
        return []
    events = []
    for line in path.read_text(errors="ignore").splitlines():
        line = line.strip()
        if not line:
            continue
        try:
            events.append(json.loads(line))
        except json.JSONDecodeError:
            continue
    return events


def explore_tracking_displacements(run: Path) -> list[float]:
    """Gazebo net displacement per uninterrupted sampled EXPLORE/TRACKING interval."""
    truth = sorted(
        (row["sample_ns"], row["position"])
        for row in load_jsonl(run / "truth.jsonl")
        if row.get("sample_ns") and row.get("position")
    )
    stamps = [stamp for stamp, _ in truth]
    distances = []
    start = end = None
    for row in load_jsonl(run / "states.jsonl"):
        stamp = row.get("mission_status_stamp_ns")
        if not stamp:
            continue
        if row.get("phase") == "EXPLORE" and row.get("motion_mode") == "TRACKING":
            start = stamp if start is None else start
            end = stamp
        elif start is not None:
            first = bisect_left(stamps, start)
            last = bisect_right(stamps, end) - 1
            if first < last:
                distances.append(math.dist(truth[first][1], truth[last][1]))
            start = end = None
    return distances


def analyze(run: Path) -> dict:
    events = load_jsonl(run / "events.jsonl")
    legs = [e for e in events if e.get("event") == "motion_admission_leg_stopped"]
    complete = [e for e in events if e.get("event") == "initial_scan_complete"]
    switch = [e for e in events if e.get("event") == "probe_switch_point_stop"]
    contra = [e for e in events if e.get("event") == "prediction_contradiction"]
    log_path = run / "mission.log"
    log = log_path.read_text(errors="ignore") if log_path.exists() else ""
    adopts = ADOPT.findall(log)
    probe_adopts = [a for a in adopts if a[1] == "1"]
    probe_built = sum(
        1 for e in events
        if e.get("event") == "prepared_leg_probe" and e.get("reason") == "probe plan")
    explore_stops = [e for e in legs if e.get("phase") == "EXPLORE"]
    rolling = [e for e in events if e.get("event") == "explore_rolling_accepted"]
    displacements = explore_tracking_displacements(run)
    waits = []
    stopped = None
    for e in events:
        if e.get("phase") != "EXPLORE" or not e.get("event_stamp_ns"):
            continue
        if e["event"] == "motion_admission_leg_stopped":
            stopped = e["event_stamp_ns"]
        elif e["event"] == "explore_viewpoint_selected" and stopped is not None:
            waits.append((e["event_stamp_ns"] - stopped) * 1e-9)
            stopped = None
    return {
        "run": run.name,
        "first_leg_ready_s": complete[-1].get("first_leg_ready_s")
        if complete else None,
        "coverage": complete[-1].get("coverage_fraction") if complete else None,
        "legs": len(legs),
        "first_stop_s": legs[0].get("since_takeoff_hover_s") if legs else None,
        "probe_built": probe_built,
        "probe_adopted": len(probe_adopts),
        "probe_adopt_gens": sorted({a[0] for a in probe_adopts}),
        "switch_stops": len(switch),
        "contradictions": len(contra),
        "explore_stops": len(explore_stops),
        "rolling_submitted": sum(e.get("event") == "explore_rolling_submitted" for e in events),
        "rolling_accepted": len(rolling),
        "min_seam_speed_mps": min((e["speed_mps"] for e in rolling if "speed_mps" in e),
                                  default=None),
        "longest_tracking_displacement_m": round(max(displacements), 3)
        if displacements else None,
        "median_stop_to_view_s": round(median(waits), 3) if waits else None,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", nargs="+", type=Path)
    args = parser.parse_args()
    rows = [analyze(run) for run in args.runs]
    columns = ["run", "first_leg_ready_s", "coverage", "legs", "first_stop_s",
               "probe_built", "probe_adopted", "switch_stops", "contradictions",
               "explore_stops", "rolling_submitted", "rolling_accepted",
               "min_seam_speed_mps", "longest_tracking_displacement_m",
               "median_stop_to_view_s"]
    widths = {c: max(len(c), *(len(str(r[c])) for r in rows)) for c in columns}
    print("  ".join(c.ljust(widths[c]) for c in columns))
    for row in rows:
        print("  ".join(str(row[c]).ljust(widths[c]) for c in columns))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
