import pytest

from robot.cad import LinkDesign, build_links, upper_arm
from robot.spec import load_spec

LINKS = build_links(load_spec())


@pytest.mark.parametrize("link", LINKS, ids=lambda link: link.name)
def test_each_link_is_one_valid_solid(link: LinkDesign) -> None:
    assert link.solid.is_valid
    assert len(link.solid.solids()) == 1
    assert link.solid.volume > 0


def test_upper_arm_follows_the_specified_length() -> None:
    spec = load_spec()
    box = upper_arm(spec).solid.bounding_box()
    end_radius = -box.min.X  # the boss around the near joint
    assert end_radius > 0
    assert pytest.approx(spec["geometry.upper_arm"] * 1000 + end_radius) == box.max.X


def test_fingers_reach_past_the_grasp_point() -> None:
    spec = load_spec()
    finger = next(link for link in LINKS if link.name == "finger_left")
    assert spec["geometry.tool_length"] * 1000 < 70 + finger.solid.bounding_box().max.X
