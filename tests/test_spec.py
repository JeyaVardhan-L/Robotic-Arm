import math
from pathlib import Path

import pytest

from robot.hardware_todo import render
from robot.spec import ARM_JOINTS, load_spec

ROOT = Path(__file__).resolve().parents[1]


def test_units_are_converted_to_si() -> None:
    spec = load_spec()
    assert spec["joints.waist.upper"] == pytest.approx(math.pi / 2)
    assert spec["servos.mg996r.stall_torque"] == pytest.approx(9.4 * 0.0980665)


def test_nothing_is_marked_verified_before_hardware_data_exists() -> None:
    spec = load_spec()
    assert spec.unverified() == sorted(spec.params)


def test_joint_layout_matches_the_tutorial() -> None:
    spec = load_spec()
    assert [spec.servo(j) for j in ARM_JOINTS] == ["mg996r"] * 3 + ["sg90"] * 2
    assert spec.servo("gripper") == "sg90"


def test_geometry_is_consistent() -> None:
    spec = load_spec()
    assert 0 < spec["geometry.roll_position"] < spec["geometry.forearm"]
    assert spec["geometry.waist_height"] < spec["geometry.shoulder_height"]
    for joint in ARM_JOINTS:
        lower, upper = spec.limits(joint)
        assert lower < upper
        assert upper - lower <= math.pi + 1e-9, "hobby servos travel 180 degrees"


def test_current_profile_rejects_unknown_parameters(tmp_path: Path) -> None:
    text = (ROOT / "robot" / "arm.yaml").read_text()
    typo = "current: {geometry: {uper_arm: {value: 1, unit: m, source: assumed, verified: false}}}"
    path = tmp_path / "arm.yaml"
    path.write_text(text.replace("current: {}", typo))
    with pytest.raises(KeyError, match="uper_arm"):
        load_spec("current", path)


def test_hardware_todo_list_is_up_to_date() -> None:
    assert (ROOT / "docs" / "hardware-todo.md").read_text() == render()
