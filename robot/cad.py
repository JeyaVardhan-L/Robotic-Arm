"""Parametric CAD for the printed parts, drawn from scratch with build123d.

Each link is one solid in the frame of the joint that moves it, in millimetres,
with the arm stretched out along +x (the zero pose).
"""

from dataclasses import dataclass

from build123d import Box, Cylinder, Part, Pos, Rot

from robot.spec import Spec

BLUE = (0.11, 0.33, 0.72)
WHITE = (0.93, 0.93, 0.91)

#: Distance from the grasp point to the ends of the fingers.
FINGER_OVERHANG = 10.0
#: Distance from the wrist pitch axis to where the fingers start.
FINGER_BASE = 70.0
FINGER_THICKNESS = 5.0


@dataclass(frozen=True)
class ServoBox:
    """A servo, treated as a uniform box when working out mass."""

    model: str
    centre: tuple[float, float, float]
    size: tuple[float, float, float]


@dataclass(frozen=True)
class LinkDesign:
    name: str
    colour: tuple[float, float, float]
    solid: Part
    servos: tuple[ServoBox, ...] = ()


def mm(spec: Spec, path: str) -> float:
    return spec[path] * 1000.0


def _box(x: tuple[float, float], y: tuple[float, float], z: tuple[float, float]) -> Part:
    centre = Pos((x[0] + x[1]) / 2, (y[0] + y[1]) / 2, (z[0] + z[1]) / 2)
    return centre * Box(x[1] - x[0], y[1] - y[0], z[1] - z[0])


def _pin_y(x: float, z: float, radius: float, y: tuple[float, float]) -> Part:
    """A cylinder lying along y."""
    return Pos(x, (y[0] + y[1]) / 2, z) * Rot(90, 0, 0) * Cylinder(radius, y[1] - y[0])


def _side_plate(x0: float, x1: float, height: float, y: tuple[float, float]) -> Part:
    """A bar with rounded ends, centred on the joint axes at x0 and x1."""
    r = height / 2
    return _box((x0, x1), y, (-r, r)) + _pin_y(x0, 0, r, y) + _pin_y(x1, 0, r, y)


def _servo(spec: Spec, joint: str, centre: tuple[float, float, float], axis: str) -> ServoBox:
    """Servo box with its output shaft along the given axis."""
    model = spec.servo(joint)
    length, width, height = (mm(spec, f"servos.{model}.{k}") for k in ("length", "width", "height"))
    size = {
        "x": (height, width, length),
        "y": (length, height, width),
        "z": (length, width, height),
    }[axis]
    return ServoBox(model, centre, size)


def base(spec: Spec) -> LinkDesign:
    top = mm(spec, "geometry.waist_height")
    servo = _servo(spec, "waist", (0.0, 0.0, top - 24.0), "z")
    solid = Pos(0, 0, 4) * Cylinder(60, 8) + Pos(0, 0, top / 2) * Cylinder(40, top)
    solid -= Pos(*servo.centre) * Box(*servo.size)
    solid -= Pos(0, 0, top) * Cylinder(8, 12)
    return LinkDesign("base", WHITE, solid, (servo,))


def turret(spec: Spec) -> LinkDesign:
    axis_z = mm(spec, "geometry.shoulder_height") - mm(spec, "geometry.waist_height")
    offset = mm(spec, "geometry.shoulder_offset")
    solid = Pos(0, 0, 3) * Cylinder(38, 6)
    for side in (-1, 1):
        y = (24.0, 29.0) if side > 0 else (-29.0, -24.0)
        solid += _box((offset - 17, offset + 17), y, (4, axis_z)) + _pin_y(offset, axis_z, 17, y)
    solid -= _pin_y(offset, axis_z, 3, (-40, 40))
    servo = _servo(spec, "shoulder", (offset, 12.0, axis_z - 10.0), "y")
    return LinkDesign("turret", BLUE, solid, (servo,))


def upper_arm(spec: Spec) -> LinkDesign:
    length = mm(spec, "geometry.upper_arm")
    solid = _side_plate(0, length, 28, (18, 23)) + _side_plate(0, length, 28, (-23, -18))
    solid += _box((0.35 * length, 0.55 * length), (-18, 18), (-8, 8))
    solid -= _pin_y(0, 0, 3, (-30, 30)) + _pin_y(length, 0, 3, (-30, 30))
    servo = _servo(spec, "elbow", (length - 10.0, 0.0, 0.0), "y")
    return LinkDesign("upper_arm", WHITE, solid, (servo,))


def forearm(spec: Spec) -> LinkDesign:
    end = mm(spec, "geometry.roll_position")
    solid = _side_plate(0, 30, 24, (12, 17)) + _side_plate(0, 30, 24, (-17, -12))
    solid += _box((28, end - 2), (-17, 17), (-13, 13))
    solid -= _pin_y(0, 0, 3, (-30, 30))
    servo = _servo(spec, "wrist_roll", (end - 18.0, 0.0, 0.0), "x")
    solid -= Pos(*servo.centre) * Box(*servo.size)
    return LinkDesign("forearm", BLUE, solid, (servo,))


def wrist(spec: Spec) -> LinkDesign:
    end = mm(spec, "geometry.forearm") - mm(spec, "geometry.roll_position")
    solid = _box((0, 6), (-17, 17), (-13, 13))
    for y in ((13.0, 17.0), (-17.0, -13.0)):
        solid += _box((4, end), y, (-11, 11)) + _pin_y(end, 0, 11, y)
    solid -= _pin_y(end, 0, 2.5, (-25, 25))
    servo = _servo(spec, "wrist_pitch", (end - 18.0, 0.0, 0.0), "y")
    return LinkDesign("wrist", WHITE, solid, (servo,))


def hand(spec: Spec) -> LinkDesign:
    solid = _side_plate(0, 14, 18, (-12, 12)) + _box((14, FINGER_BASE - 14), (-20, 20), (-13, 13))
    solid += _box((FINGER_BASE - 16, FINGER_BASE), (-27, 27), (-9, 9))
    solid -= _pin_y(0, 0, 2.5, (-25, 25))
    servo = _servo(spec, "gripper", (38.0, 0.0, 0.0), "z")
    solid -= Pos(*servo.centre) * Box(*servo.size)
    return LinkDesign("hand", BLUE, solid, (servo,))


def finger(spec: Spec, side: int) -> LinkDesign:
    """One finger, closed. ``side`` is +1 for the left (+y) finger, -1 for the right."""
    tip = mm(spec, "geometry.tool_length") + FINGER_OVERHANG - FINGER_BASE
    y = (0.0, FINGER_THICKNESS) if side > 0 else (-FINGER_THICKNESS, 0.0)
    name = "finger_left" if side > 0 else "finger_right"
    return LinkDesign(name, WHITE, _box((0, tip), y, (-6, 6)))


def build_links(spec: Spec) -> tuple[LinkDesign, ...]:
    return (
        base(spec),
        turret(spec),
        upper_arm(spec),
        forearm(spec),
        wrist(spec),
        hand(spec),
        finger(spec, 1),
        finger(spec, -1),
    )
