"""Attitude envelope limit arithmetic without Gazebo/SDF access."""
import importlib.util
import math
from pathlib import Path
import pytest

SCRIPT = Path(__file__).resolve().parents[1] / "model" / "attitude_envelope.py"
spec = importlib.util.spec_from_file_location("attitude_envelope", SCRIPT)
attitude = importlib.util.module_from_spec(spec)
spec.loader.exec_module(attitude)


def rows():
    return [
        {"tilt_rad": 0.0, "minimum_z_m": -0.1, "maximum_z_m": 0.5,
         "maximum_horizontal_radius_m": 0.5},
        {"tilt_rad": 0.5, "minimum_z_m": -0.2, "maximum_z_m": 0.6,
         "maximum_horizontal_radius_m": 0.6},
        {"tilt_rad": 1.0, "minimum_z_m": -0.3, "maximum_z_m": 0.7,
         "maximum_horizontal_radius_m": 0.7},
    ]


def test_estimator_binds_before_body():
    audit = attitude.audit_envelope(rows(), math.radians(40.0), 0.3, 4.5)
    assert audit["max_total_tilt_deg"] == pytest.approx(math.degrees(0.5))
    assert audit["binding_constraint"] == "estimator"
    assert audit["required_body_horizontal_radius_m"] == pytest.approx(0.6)


def test_body_radius_binds():
    audit = attitude.audit_envelope(rows(), 1.2, 0.3, 4.5, body_radius_m=0.55)
    assert audit["binding_constraint"] == "body_radius"
    assert audit["max_total_tilt_deg"] == pytest.approx(0.0)


def test_body_z_min_binds():
    audit = attitude.audit_envelope(rows(), 1.2, 0.3, 4.5, body_z_min_m=-0.15)
    assert audit["binding_constraint"] == "body_z_min"
    assert audit["max_total_tilt_deg"] == pytest.approx(0.0)


def test_ground_clearance_binds_at_zero():
    with pytest.raises(ValueError):
        attitude.audit_envelope(rows(), 1.2, 0.3, 0.35)


def test_body_limits_can_be_omitted():
    audit = attitude.audit_envelope(rows(), 1.2, 0.3, 4.5)
    assert audit["max_total_tilt_deg"] == pytest.approx(math.degrees(1.0))
    assert audit["binding_constraint"] == "none"


def test_rejects_bad_rows():
    with pytest.raises(ValueError):
        attitude.audit_envelope([], 1.0, 0.3, 4.5)
    bad = rows()
    bad[0]["tilt_rad"] = 0.1
    with pytest.raises(ValueError):
        attitude.audit_envelope(bad, 1.0, 0.3, 4.5)
    bad = rows()
    bad[1]["minimum_z_m"] = float("nan")
    with pytest.raises(ValueError):
        attitude.audit_envelope(bad, 1.0, 0.3, 4.5)
    bad = rows()
    bad[1]["minimum_z_m"] = 0.9
    with pytest.raises(ValueError):
        attitude.audit_envelope(bad, 1.0, 0.3, 4.5)
    with pytest.raises(ValueError):
        attitude.audit_envelope(rows(), 0.0, 0.3, 4.5)
    with pytest.raises(ValueError):
        attitude.audit_envelope(rows(), 1.0, -0.1, 4.5)
