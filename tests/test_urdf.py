"""The URDF reader agrees with the model the generator wrote."""

import json

import numpy as np

from armkit.model import MODEL_PATH
from robot.spec import ARM_JOINTS
from sim.urdf import load, with_armature, with_payload


def test_it_reads_the_same_masses_and_joints_as_the_model_file() -> None:
    model = json.loads(MODEL_PATH.read_text())
    arm = load()
    for link in model["links"]:
        read = arm.links[link["name"]]
        assert read.mass == link["mass"]
        assert np.allclose(read.com, link["com"])
        assert np.allclose(read.inertia, link["inertia"])
    assert [j.name for j in arm.joints[:5]] == [f"{n}_joint" for n in ARM_JOINTS]
    assert np.allclose(arm.tcp, model["tcp"]["origin"])


def test_armature_goes_about_the_joint_axis_and_stays_physical() -> None:
    arm = load()
    heavier = with_armature(arm, (0.001, 0.0, 0.0, 0.0, 0.0))
    change = heavier.links["turret"].inertia - arm.links["turret"].inertia
    assert np.allclose(change, np.diag([0.0005, 0.0005, 0.001]))
    for link in with_armature(arm, (0.001, 0.001, 0.001, 0.0002, 0.0002)).links.values():
        small, middle, large = np.linalg.eigvalsh(link.inertia)
        assert large <= small + middle + 1e-12, link.name


def test_a_payload_moves_the_centre_of_mass_towards_the_tool() -> None:
    arm = load()
    loaded = with_payload(arm, 0.1)
    before, after = arm.links["hand"], loaded.links["hand"]
    assert np.isclose(after.mass, before.mass + 0.1)
    assert before.com[0] < after.com[0] < arm.tcp[0]
    assert np.linalg.eigvalsh(after.inertia).min() > 0
