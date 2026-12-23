"""Turn a RobotModel into URDF, MJCF, website JSON and STL meshes."""

import json
import struct
import xml.etree.ElementTree as ET
from collections.abc import Iterable
from typing import Any

import numpy as np
from build123d import Part

from robot.cad import MATERIALS, LinkDesign
from robot.model import Link, RobotModel

#: Tessellation tolerance in millimetres.
MESH_TOLERANCE = 0.15
NOTICE = " Generated from robot/arm.yaml by `make generate`. Do not edit. "


def _n(x: float) -> str:
    return f"{0.0 if abs(x) < 1e-12 else x:.9g}"


def _v(values: Iterable[float]) -> str:
    return " ".join(_n(float(v)) for v in values)


def _xml(root: ET.Element) -> str:
    ET.indent(root)
    return f"<!--{NOTICE}-->\n" + ET.tostring(root, encoding="unicode") + "\n"


def meshes(design: LinkDesign) -> list[tuple[str, str, Part]]:
    """(mesh name, material, shape) for everything drawn on a link."""
    out = [(design.name, design.material, design.solid)]
    out += [(f"{design.name}__{i}", v.material, v.solid) for i, v in enumerate(design.visuals)]
    return out


def stl_bytes(shape: Part) -> bytes:
    """Binary STL of one shape, in metres."""
    vertices, triangles = shape.tessellate(MESH_TOLERANCE, 0.3)
    points = np.array([[v.X, v.Y, v.Z] for v in vertices], dtype=np.float64) / 1000
    out = bytearray(b"robotic-arm".ljust(80, b" "))
    out += struct.pack("<I", len(triangles))
    for tri in triangles:
        a, b, c = points[list(tri)]
        normal = np.cross(b - a, c - a)
        length = np.linalg.norm(normal)
        normal = normal / length if length else normal
        out += struct.pack("<12fH", *normal, *a, *b, *c, 0)
    return bytes(out)


def urdf(model: RobotModel, mesh_prefix: str = "meshes/", mimic: bool = True) -> str:
    robot = ET.Element("robot", name="robotic_arm")
    for link in model.links:
        el = ET.SubElement(robot, "link", name=link.name)
        props = link.mass_props
        inertial = ET.SubElement(el, "inertial")
        ET.SubElement(inertial, "origin", xyz=_v(props.com), rpy="0 0 0")
        ET.SubElement(inertial, "mass", value=_n(props.mass))
        i = props.inertia
        ET.SubElement(
            inertial, "inertia",
            ixx=_n(i[0, 0]), ixy=_n(i[0, 1]), ixz=_n(i[0, 2]),
            iyy=_n(i[1, 1]), iyz=_n(i[1, 2]), izz=_n(i[2, 2]),
        )  # fmt: skip
        for name, colour, _ in meshes(link.design):
            visual = ET.SubElement(el, "visual")
            geometry = ET.SubElement(visual, "geometry")
            ET.SubElement(geometry, "mesh", filename=f"{mesh_prefix}{name}.stl")
            material = ET.SubElement(visual, "material", name=f"{name}_colour")
            ET.SubElement(material, "color", rgba=_v((*MATERIALS[colour], 1.0)))
        collision = ET.SubElement(el, "collision")
        ET.SubElement(collision, "origin", xyz=_v(link.box_centre), rpy="0 0 0")
        geometry = ET.SubElement(collision, "geometry")
        ET.SubElement(geometry, "box", size=_v(link.box_size))

    for joint in model.joints:
        name = f"{joint.name}_joint"
        el = ET.SubElement(robot, "joint", name=name, type=joint.kind)
        ET.SubElement(el, "origin", xyz=_v(joint.origin), rpy="0 0 0")
        ET.SubElement(el, "parent", link=joint.parent)
        ET.SubElement(el, "child", link=joint.child)
        ET.SubElement(el, "axis", xyz=_v(joint.axis))
        ET.SubElement(
            el, "limit",
            lower=_n(joint.lower), upper=_n(joint.upper),
            effort=_n(joint.effort), velocity=_n(joint.velocity),
        )  # fmt: skip
        if mimic and joint.name == "finger_right":
            ET.SubElement(el, "mimic", joint="finger_left_joint")

    ET.SubElement(robot, "link", name="tcp")
    tcp = ET.SubElement(robot, "joint", name="tcp_joint", type="fixed")
    ET.SubElement(tcp, "origin", xyz=_v(model.tcp_origin), rpy="0 0 0")
    ET.SubElement(tcp, "parent", link=model.tcp_parent)
    ET.SubElement(tcp, "child", link="tcp")
    return _xml(robot)


def mjcf(model: RobotModel) -> str:
    root = ET.Element("mujoco", model="robotic_arm")
    ET.SubElement(root, "compiler", angle="radian", meshdir="meshes", autolimits="true")
    asset = ET.SubElement(root, "asset")
    for link in model.links:
        for name, _, _ in meshes(link.design):
            ET.SubElement(asset, "mesh", name=name, file=f"{name}.stl")
    world = ET.SubElement(root, "worldbody")

    def add_body(parent: ET.Element, link: Link, origin: Iterable[float]) -> ET.Element:
        body = ET.SubElement(parent, "body", name=link.name, pos=_v(origin))
        i = link.mass_props.inertia
        ET.SubElement(
            body, "inertial",
            pos=_v(link.mass_props.com), mass=_n(link.mass_props.mass),
            fullinertia=_v((i[0, 0], i[1, 1], i[2, 2], i[0, 1], i[0, 2], i[1, 2])),
        )  # fmt: skip
        for name, colour, _ in meshes(link.design):
            ET.SubElement(
                body, "geom", name=f"{name}_visual", type="mesh", mesh=name,
                rgba=_v((*MATERIALS[colour], 1.0)), contype="0", conaffinity="0", group="1",
            )  # fmt: skip
        ET.SubElement(
            body, "geom", name=f"{link.name}_collision", type="box", group="3",
            pos=_v(link.box_centre), size=_v(s / 2 for s in link.box_size),
        )  # fmt: skip
        return body

    links = {link.name: link for link in model.links}
    bodies = {"base": add_body(world, links["base"], (0, 0, 0))}
    for joint in model.joints:
        body = add_body(bodies[joint.parent], links[joint.child], joint.origin)
        ET.SubElement(
            body, "joint", name=f"{joint.name}_joint",
            type="hinge" if joint.kind == "revolute" else "slide",
            axis=_v(joint.axis), range=_v((joint.lower, joint.upper)),
        )  # fmt: skip
        bodies[joint.child] = body
    ET.SubElement(bodies[model.tcp_parent], "site", name="tcp", pos=_v(model.tcp_origin))

    equality = ET.SubElement(root, "equality")
    # The fingers are geared together, so the coupling is made stiff.
    ET.SubElement(
        equality, "joint", joint1="finger_right_joint", joint2="finger_left_joint",
        solref="0.002 1", solimp="0.99 0.999 0.0001",
    )  # fmt: skip
    return _xml(root)


def site_json(model: RobotModel) -> str:
    def rounded(values: Iterable[float]) -> list[float]:
        return [float(_n(float(v))) for v in values]

    data: dict[str, Any] = {
        "notice": NOTICE.strip(),
        "totalMass": rounded([model.total_mass])[0],
        "links": [
            {
                "name": link.name,
                "meshes": [
                    {"file": f"{name}.stl", "material": colour}
                    for name, colour, _ in meshes(link.design)
                ],
                "mass": rounded([link.mass_props.mass])[0],
                "com": rounded(link.mass_props.com),
                "inertia": [rounded(row) for row in link.mass_props.inertia],
            }
            for link in model.links
        ],
        "joints": [
            {
                "name": j.name,
                "type": j.kind,
                "parent": j.parent,
                "child": j.child,
                "origin": rounded(j.origin),
                "axis": rounded(j.axis),
                "lower": rounded([j.lower])[0],
                "upper": rounded([j.upper])[0],
                "effort": rounded([j.effort])[0],
                "velocity": rounded([j.velocity])[0],
            }
            for j in model.joints
        ],
        "tcp": {"parent": model.tcp_parent, "origin": rounded(model.tcp_origin)},
        "home": rounded(model.home),
    }
    return json.dumps(data, indent=2) + "\n"
