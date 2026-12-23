"""Links and joints read from the generated URDF, for engines built up piece by piece.

The URDF is what every simulator shares: masses, inertias, joint frames and the
collision boxes. Reading it needs no CAD kernel, so this also runs under the
system Python that Gazebo's bindings need.
"""

import xml.etree.ElementTree as ET
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np

from sim.base import Array

URDF = Path(__file__).resolve().parents[1] / "robot" / "generated" / "arm.urdf"


@dataclass(frozen=True)
class LinkData:
    name: str
    mass: float
    com: Array
    inertia: Array  # 3x3 about the centre of mass
    box_centre: Array
    box_size: Array
    #: (mesh file name, RGB) for everything drawn on the link.
    visuals: tuple[tuple[str, tuple[float, float, float]], ...] = ()


@dataclass(frozen=True)
class JointData:
    name: str
    kind: str  # "revolute" or "prismatic"
    parent: str
    child: str
    origin: Array
    axis: Array
    lower: float
    upper: float


@dataclass(frozen=True)
class ArmDescription:
    links: dict[str, LinkData]
    joints: tuple[JointData, ...]  # parents before children
    tcp: Array  # grasp point in the hand frame


def _numbers(element: ET.Element | None, key: str) -> Array:
    assert element is not None
    return np.array([float(v) for v in element.attrib[key].split()])


def _visual(element: ET.Element) -> tuple[str, tuple[float, float, float]]:
    mesh, colour = element.find("geometry/mesh"), element.find("material/color")
    assert mesh is not None
    r, g, b = _numbers(colour, "rgba")[:3]
    return Path(mesh.attrib["filename"]).name, (float(r), float(g), float(b))


def load(path: Path = URDF) -> ArmDescription:
    root = ET.parse(path).getroot()
    links: dict[str, LinkData] = {}
    for el in root.findall("link"):
        inertial = el.find("inertial")
        if inertial is None:
            continue
        i = inertial.find("inertia")
        assert i is not None
        a = {k: float(v) for k, v in i.attrib.items()}
        inertia = np.array(
            [
                [a["ixx"], a["ixy"], a["ixz"]],
                [a["ixy"], a["iyy"], a["iyz"]],
                [a["ixz"], a["iyz"], a["izz"]],
            ]
        )
        mass = inertial.find("mass")
        assert mass is not None
        links[el.attrib["name"]] = LinkData(
            el.attrib["name"],
            float(mass.attrib["value"]),
            _numbers(inertial.find("origin"), "xyz"),
            inertia,
            _numbers(el.find("collision/origin"), "xyz"),
            _numbers(el.find("collision/geometry/box"), "size"),
            tuple(_visual(v) for v in el.findall("visual")),
        )
    joints: list[JointData] = []
    tcp = np.zeros(3)
    for el in root.findall("joint"):
        origin = _numbers(el.find("origin"), "xyz")
        if el.attrib["type"] == "fixed":
            tcp = origin
            continue
        limit = el.find("limit")
        parent, child = el.find("parent"), el.find("child")
        assert limit is not None and parent is not None and child is not None
        joints.append(
            JointData(
                el.attrib["name"],
                el.attrib["type"],
                parent.attrib["link"],
                child.attrib["link"],
                origin,
                _numbers(el.find("axis"), "xyz"),
                float(limit.attrib["lower"]),
                float(limit.attrib["upper"]),
            )
        )
    return ArmDescription(links, tuple(joints), tcp)


def with_armature(arm: ArmDescription, armature: tuple[float, ...]) -> ArmDescription:
    """Reflected rotor inertia folded into each driven link, for engines without armature.

    The full amount goes about the joint axis and half about the two axes across
    it: putting it on one axis alone makes an inertia no rigid body can have,
    which Gazebo rejects. It also adds some inertia to the joints further in.
    """
    links = dict(arm.links)
    revolute = [j for j in arm.joints if j.kind == "revolute"]
    for joint, extra in zip(revolute, armature, strict=True):
        link = links[joint.child]
        added = extra / 2 * (np.eye(3) + np.outer(joint.axis, joint.axis))
        links[joint.child] = replace(link, inertia=link.inertia + added)
    return replace(arm, links=links)


def with_payload(arm: ArmDescription, payload: float) -> ArmDescription:
    """A point mass at the grasp point, merged into the hand."""
    if payload <= 0:
        return arm
    hand = arm.links["hand"]
    mass = hand.mass + payload
    com = (hand.mass * hand.com + payload * arm.tcp) / mass
    inertia = hand.inertia.copy()
    for m, r in ((hand.mass, hand.com - com), (payload, arm.tcp - com)):
        inertia += m * (r @ r * np.eye(3) - np.outer(r, r))
    loaded = replace(hand, mass=mass, com=com, inertia=inertia)
    return replace(arm, links={**arm.links, "hand": loaded})
