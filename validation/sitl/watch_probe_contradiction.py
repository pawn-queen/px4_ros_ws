#!/usr/bin/env python3
"""Watch an SITL mission log for an adopted probe leg, inject an obstacle in
front of it, and report whether the runtime raises PREDICTION_CONTRADICTION.

Used by the ADR-0005 validation. The obstacle is spawned only after a probe
plan with a sufficiently long duration is adopted, so it appears inside the
predicted-free envelope while the leg is being flown.
"""

from __future__ import annotations

import argparse
import json
import re
import subprocess
import sys
import tempfile
import time
from pathlib import Path

SAMPLE = re.compile(
    r"runtime_diag: .* sample=\[([-\d.]+),([-\d.]+),([-\d.]+)\]")
ADOPT = re.compile(
    r"loop_adopt_prepared: gen=(\d+) ok probe=1 "
    r"target=\[([-\d.]+),([-\d.]+),([-\d.]+)\] duration=([-\d.]+)")
CONTRA = "PREDICTION_CONTRADICTION"


def predicted_cell(run_dir: Path):
    """Last predicted-only cell a probe plan is allowed to enter."""
    path = run_dir / "events.jsonl"
    if not path.exists():
        return None
    last = None
    for line in path.read_text(errors="ignore").splitlines():
        try:
            event = json.loads(line)
        except json.JSONDecodeError:
            continue
        if event.get("event") == "prepared_leg_probe":
            keys = event.get("probe_predicted_keys") or []
            if keys:
                last = keys[0]
    return tuple(float(x) for x in last) if last else None


def spawn(world: str, pose: tuple[float, float, float], name: str,
          size: float, duration_s: float) -> subprocess.Popen:
    sdf = f"""<?xml version="1.0"?>
<sdf version="1.9"><model name="{name}"><static>true</static><link name="link">
<collision name="collision"><geometry><box><size>{size} {size} {size}</size></box></geometry></collision>
<visual name="visual"><geometry><box><size>{size} {size} {size}</size></box></geometry>
<material><ambient>0.8 0.1 0.1 1</ambient><diffuse>0.8 0.1 0.1 1</diffuse></material></visual>
</link></model></sdf>"""
    handle = tempfile.NamedTemporaryFile("w", suffix=".sdf", delete=False)
    handle.write(sdf)
    handle.close()
    request = (f'name: "{name}", sdf_filename: "{handle.name}", '
               f"pose: {{position: {{x: {pose[0]}, y: {pose[1]}, z: {pose[2]}}}}}")
    return subprocess.Popen(
        ["gz", "service", "-s", f"/world/{world}/create",
         "--reqtype", "gz.msgs.EntityFactory", "--reptype", "gz.msgs.Boolean",
         "--timeout", "5000", "--req", request],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mission-log", required=True, type=Path)
    parser.add_argument("--world", default="powerplant")
    parser.add_argument("--timeout-s", type=float, default=900.0)
    parser.add_argument("--min-duration-s", type=float, default=3.0)
    parser.add_argument("--size", type=float, default=.6)
    parser.add_argument("--keep-obstacle-s", type=float, default=180.0)
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()
    deadline = time.monotonic() + args.timeout_s
    spawned = False
    while time.monotonic() < deadline:
        try:
            text = args.mission_log.read_text(errors="ignore")
        except FileNotFoundError:
            time.sleep(.5)
            continue
        if CONTRA in text:
            print("CONTRADICTION OBSERVED", flush=True)
            return 0
        if not spawned:
            samples = SAMPLE.findall(text)
            current = (tuple(float(x) for x in samples[-1]) if samples else None)
            for match in ADOPT.finditer(text):
                duration = float(match.group(5))
                if duration < args.min_duration_s:
                    continue
                target = tuple(float(match.group(i)) for i in (2, 3, 4))
                predicted = predicted_cell(args.mission_log.parent)
                if predicted is not None:
                    pose = predicted
                elif current is None:
                    pose = target
                else:
                    # Inject along the remaining probe path, not at its end, so
                    # the obstacle appears inside the active predicted envelope
                    # while the leg is still being flown.
                    pose = tuple(current[i] + .4 * (target[i] - current[i])
                                 for i in range(3))
                print(f"probe leg gen={match.group(1)} duration={duration} "
                      f"target={target} pose={pose}; spawning obstacle",
                      flush=True)
                if args.dry_run:
                    print("dry-run: obstacle would be spawned at", pose)
                    return 0
                spawn(args.world, pose, "probe_contradiction_obstacle",
                      args.size, args.keep_obstacle_s)
                spawned = True
                break
        time.sleep(.5)
    print("TIMEOUT: no contradiction observed", flush=True)
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
