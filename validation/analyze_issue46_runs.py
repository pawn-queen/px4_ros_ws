#!/usr/bin/env python3
"""Summarize Issue #46 SITL runs for the A/B/C comparison.

Reads events.jsonl and mission.log from each run directory and prints the
stage-1/3 metrics: first-leg ready/stop times, legs, probe plans/adoptions,
switch-point stops and contradictions.
"""

from __future__ import annotations

import argparse
import json
import re
from pathlib import Path

ADOPT = re.compile(
    r"loop_adopt_prepared: gen=(\d+) ok probe=(\d) "
    r"target=\[([-\d.]+),([-\d.]+),([-\d.]+)\] duration=([-\d.]+)")


def load_events(run: Path) -> list[dict]:
    path = run / "events.jsonl"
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


def analyze(run: Path) -> dict:
    events = load_events(run)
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
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", nargs="+", type=Path)
    args = parser.parse_args()
    rows = [analyze(run) for run in args.runs]
    columns = ["run", "first_leg_ready_s", "coverage", "legs", "first_stop_s",
               "probe_built", "probe_adopted", "switch_stops", "contradictions"]
    widths = {c: max(len(c), *(len(str(r[c])) for r in rows)) for c in columns}
    print("  ".join(c.ljust(widths[c]) for c in columns))
    for row in rows:
        print("  ".join(str(row[c]).ljust(widths[c]) for c in columns))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
