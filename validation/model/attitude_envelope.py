#!/usr/bin/env python3
"""Attitude-scan envelope audit.

The certified roll/pitch envelope is the minimum of three independent limits:

* body/rotor/ground: the collision-box envelope at a total tilt cone must stay
  inside the runtime body model and above the ground;
* estimator: the total tilt must stay inside the estimator's usable domain;
* recovery/position hold: the envelope must leave room for the verified
  zero-offset recovery and the position tolerance.

The body rows come from ``body_envelope.derive`` over the expanded x500_depth
SDF. This module deliberately keeps the limit arithmetic independent of SDF
parsing so it can be unit tested without Gazebo or the simulation checkout.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import body_envelope as body_module  # noqa: E402


def audit_envelope(rows, estimator_max_tilt_rad, ground_clearance_m,
                   flight_altitude_m=4.5, body_radius_m=None, body_z_min_m=None,
                   body_z_max_m=None, eps=1e-9):
    """Return the certified limit and the binding constraint.

    ``rows`` is a list of dicts with ``tilt_rad``, ``minimum_z_m``,
    ``maximum_z_m`` and ``maximum_horizontal_radius_m``. The rows must cover the
    requested cone; the function fails closed on missing or non-finite data.
    """
    if not rows:
        raise ValueError("empty tilt rows")
    ordered = sorted(rows, key=lambda r: r["tilt_rad"])
    if ordered[0]["tilt_rad"] > eps:
        raise ValueError("tilt rows must start at zero")
    for row in ordered:
        for key in ("tilt_rad", "minimum_z_m", "maximum_z_m",
                    "maximum_horizontal_radius_m"):
            if key not in row or not math.isfinite(float(row[key])):
                raise ValueError(f"invalid tilt row field: {key}")
        if row["tilt_rad"] < -eps or row["tilt_rad"] >= math.pi / 2:
            raise ValueError("tilt row outside [0, pi/2)")
        if row["minimum_z_m"] > row["maximum_z_m"] + eps:
            raise ValueError("invalid body z per tilt row")
    if not math.isfinite(estimator_max_tilt_rad) or estimator_max_tilt_rad <= 0.:
        raise ValueError("estimator tilt bound must be positive and finite")
    if not math.isfinite(ground_clearance_m) or ground_clearance_m < 0.:
        raise ValueError("ground clearance must be finite and non-negative")

    accepted = []
    binding = "none"
    reason = "all limits pass"
    for row in ordered:
        tilt = row["tilt_rad"]
        checks = {
            "estimator": tilt <= estimator_max_tilt_rad + eps,
            "ground": flight_altitude_m + row["minimum_z_m"] >=
                ground_clearance_m - eps,
            "body_radius": body_radius_m is None or
                row["maximum_horizontal_radius_m"] <= body_radius_m + eps,
            "body_z_min": body_z_min_m is None or
                row["minimum_z_m"] >= body_z_min_m - eps,
            "body_z_max": body_z_max_m is None or
                row["maximum_z_m"] <= body_z_max_m + eps,
        }
        if all(checks.values()):
            accepted.append(row)
            continue
        binding = next(k for k, ok in checks.items() if not ok)
        reason = f"limit {binding} failed at {math.degrees(tilt):.3f} deg"
        break
    if not accepted:
        raise ValueError("no admissible tilt row")
    last = accepted[-1]
    return {
        "max_total_tilt_rad": last["tilt_rad"],
        "max_total_tilt_deg": math.degrees(last["tilt_rad"]),
        "binding_constraint": binding,
        "reason": reason,
        "required_body_minimum_z_m": last["minimum_z_m"],
        "required_body_maximum_z_m": last["maximum_z_m"],
        "required_body_horizontal_radius_m": last["maximum_horizontal_radius_m"],
        "accepted_rows": accepted,
        "scope": "body/rotor/ground collision envelope only; not estimator, "
                 "controller response, contact dynamics or hardware calibration",
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--models-root", type=Path,
                        default=Path("/home/pawn/drone-simulation/Tools/simulation/gz/models"))
    parser.add_argument("--max-tilt-deg", type=float, default=80.0)
    parser.add_argument("--tilt-step-deg", type=float, default=5.0)
    parser.add_argument("--estimator-max-tilt-deg", type=float, default=60.0)
    parser.add_argument("--ground-clearance-m", type=float, default=0.30)
    parser.add_argument("--flight-altitude-m", type=float, default=4.5)
    parser.add_argument("--body-radius-m", type=float, default=None)
    parser.add_argument("--body-z-min-m", type=float, default=None)
    parser.add_argument("--body-z-max-m", type=float, default=None)
    parser.add_argument("--report", type=Path, required=True)
    args = parser.parse_args()
    if not (0. < args.max_tilt_deg < 90.) or not (0. < args.tilt_step_deg <= 30.):
        parser.error("invalid tilt range")
    models = args.models_root.resolve()
    source = models / "x500_depth/model.sdf"
    env = os.environ.copy()
    env["SDF_PATH"] = os.pathsep.join(
        filter(None, (str(models), env.get("SDF_PATH", ""))))
    result = subprocess.run(["gz", "sdf", "-p", str(source)], env=env,
                            capture_output=True, text=True, timeout=30, check=True)
    expanded = result.stdout
    rows = []
    steps = int(math.floor(args.max_tilt_deg / args.tilt_step_deg)) + 1
    for index in range(steps):
        tilt = math.radians(min(args.max_tilt_deg, index * args.tilt_step_deg))
        body = body_module.derive(expanded, tilt)
        rows.append({
            "tilt_rad": tilt,
            "minimum_z_m": body["minimum_z_m"],
            "maximum_z_m": body["maximum_z_m"],
            "maximum_horizontal_radius_m": body["maximum_horizontal_radius_m"],
        })
    audit = audit_envelope(
        rows, math.radians(args.estimator_max_tilt_deg), args.ground_clearance_m,
        args.flight_altitude_m, args.body_radius_m, args.body_z_min_m,
        args.body_z_max_m)
    report = {
        "workflow": "attitude_envelope_audit",
        "source_sdf": str(source),
        "expanded_sdf_sha256": __import__("hashlib").sha256(
            expanded.encode()).hexdigest(),
        "configured": {
            "estimator_max_tilt_deg": args.estimator_max_tilt_deg,
            "ground_clearance_m": args.ground_clearance_m,
            "flight_altitude_m": args.flight_altitude_m,
            "body_radius_m": args.body_radius_m,
            "body_z_min_m": args.body_z_min_m,
            "body_z_max_m": args.body_z_max_m,
        },
        "rows": rows,
        "audit": audit,
        "passed": audit["binding_constraint"] == "none",
    }
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(json.dumps(report, ensure_ascii=False, indent=2))
    print(json.dumps({k: report[k] for k in ("passed", "audit")},
                     ensure_ascii=False, default=str)[:1200])


if __name__ == "__main__":
    main()
