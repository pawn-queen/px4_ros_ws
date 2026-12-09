#!/usr/bin/env python3
"""Inject a temporary static obstacle into a running Gazebo SITL world.

Used by the prediction-probe validation (ADR-0005) to create the hidden
obstacle case: the probe may authorize predicted-free space, then the obstacle
appears/gets observed inside the accepted envelope and the runtime must emit
PREDICTION_CONTRADICTION and fall back to the strict certificate.

Example:
    python3 validation/sitl/inject_obstacle.py --world powerplant \
        --pose 0.2 0.9 4.6 --size 0.5 0.5 0.8 --delay-s 240 --duration-s 120
"""

from __future__ import annotations

import argparse
import shlex
import subprocess
import sys
import tempfile
import textwrap
import time
from pathlib import Path

SDF_TEMPLATE = """<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <static>true</static>
    <link name="link">
      <collision name="collision">
        <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
      </collision>
      <visual name="visual">
        <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
        <material><ambient>0.8 0.1 0.1 1</ambient><diffuse>0.8 0.1 0.1 1</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>
"""


def create_command(world: str, sdf_path: Path, pose: tuple[float, float, float],
                   name: str) -> list[str]:
    request = (
        f'name: "{name}", sdf_filename: "{sdf_path}", '
        f"pose: {{position: {{x: {pose[0]}, y: {pose[1]}, z: {pose[2]}}}}}"
    )
    return [
        "gz", "service", "-s", f"/world/{world}/create",
        "--reqtype", "gz.msgs.EntityFactory",
        "--reptype", "gz.msgs.Boolean", "--timeout", "5000",
        "--req", request,
    ]


def remove_command(world: str, name: str) -> list[str]:
    return [
        "gz", "service", "-s", f"/world/{world}/remove",
        "--reqtype", "gz.msgs.Entity",
        "--reptype", "gz.msgs.Boolean", "--timeout", "5000",
        "--req", f'name: "{name}"',
    ]


def run(cmd: list[str], dry_run: bool) -> bool:
    print("+ " + " ".join(shlex.quote(part) for part in cmd), flush=True)
    if dry_run:
        return True
    result = subprocess.run(cmd, capture_output=True, text=True, timeout=20)
    if result.returncode != 0:
        print(result.stderr.strip() or result.stdout.strip(), file=sys.stderr)
        return False
    return True


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--world", default="powerplant")
    parser.add_argument("--name", default="prediction_probe_obstacle")
    parser.add_argument("--pose", nargs=3, type=float, required=True,
                        metavar=("X", "Y", "Z"))
    parser.add_argument("--size", nargs=3, type=float,
                        default=(0.5, 0.5, 0.8), metavar=("SX", "SY", "SZ"))
    parser.add_argument("--delay-s", type=float, default=0.0)
    parser.add_argument("--duration-s", type=float, default=0.0,
                        help="remove the obstacle after this long (0 keeps it)")
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()

    sdf = SDF_TEMPLATE.format(name=args.name, sx=args.size[0],
                              sy=args.size[1], sz=args.size[2])
    if args.delay_s > 0:
        time.sleep(args.delay_s)
    with tempfile.NamedTemporaryFile("w", suffix=".sdf", delete=False) as handle:
        handle.write(sdf)
        sdf_path = Path(handle.name)
    try:
        if not run(create_command(args.world, sdf_path, tuple(args.pose),
                                  args.name), args.dry_run):
            return 1
        if args.duration_s > 0:
            time.sleep(args.duration_s)
            if not run(remove_command(args.world, args.name), args.dry_run):
                return 1
    finally:
        if not args.dry_run:
            sdf_path.unlink(missing_ok=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
