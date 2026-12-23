"""Parametric CAD for the arm, drawn from scratch with build123d.

The shapes follow the look of the arm I built: a round white base, blue printed
links with round joint bosses, hobby servos showing at the joints and a white
gripper. Each link is one printed solid in the frame of the joint that moves it,
in millimetres, with the arm stretched out along +x (the zero pose). Servos,
horns and screws are separate shapes that are only drawn, not printed.
"""

from collections.abc import Sequence
from dataclasses import dataclass
from math import cos, pi, sin

from build123d import Box, Compound, Cylinder, Face, Part, Pos, Rot, Vector, Wire, extrude

from robot.spec import Spec

#: Display colours of every material used in the drawings.
MATERIALS = {
    "blue": (0.05, 0.24, 0.72),
    "white": (0.93, 0.93, 0.90),
    "black": (0.06, 0.06, 0.07),
    "servo_blue": (0.04, 0.16, 0.55),
    "steel": (0.62, 0.64, 0.66),
}

#: Distance from the grasp point to the ends of the fingers.
FINGER_OVERHANG = 10.0
#: Distance from the wrist pitch axis to where the fingers start.
FINGER_BASE = 70.0
FINGER_THICKNESS = 5.0

Point = tuple[float, float]


@dataclass(frozen=True)
class ServoBox:
    """A servo, treated as a uniform box when working out mass."""

    model: str
    centre: tuple[float, float, float]
    size: tuple[float, float, float]


@dataclass(frozen=True)
class Visual:
    """A shape that is drawn on a link but is not part of the printed solid."""

    material: str
    solid: Part


@dataclass(frozen=True)
class LinkDesign:
    name: str
    material: str
    solid: Part
    servos: tuple[ServoBox, ...] = ()
    visuals: tuple[Visual, ...] = ()
    #: Collision box as (lower corner, upper corner); the solid's own box if None.
    collision: tuple[tuple[float, float, float], tuple[float, float, float]] | None = None

    @property
    def colour(self) -> tuple[float, float, float]:
        return MATERIALS[self.material]


def mm(spec: Spec, path: str) -> float:
    return spec[path] * 1000.0


def _box(x: Point, y: Point, z: Point) -> Part:
    centre = Pos((x[0] + x[1]) / 2, (y[0] + y[1]) / 2, (z[0] + z[1]) / 2)
    return centre * Box(x[1] - x[0], y[1] - y[0], z[1] - z[0])


def _pin_y(x: float, z: float, radius: float, y: Point) -> Part:
    """A cylinder lying along y."""
    return Pos(x, (y[0] + y[1]) / 2, z) * Rot(90, 0, 0) * Cylinder(radius, y[1] - y[0])


def _pin_z(x: float, y: float, radius: float, z: Point) -> Part:
    return Pos(x, y, (z[0] + z[1]) / 2) * Cylinder(radius, z[1] - z[0])


def _circle(centre: Point, radius: float, n: int = 28) -> list[Point]:
    return [
        (centre[0] + radius * cos(2 * pi * i / n), centre[1] + radius * sin(2 * pi * i / n))
        for i in range(n)
    ]


def _hull(points: Sequence[Point]) -> list[Point]:
    """Convex hull, anticlockwise (monotone chain)."""
    ordered = sorted(set(points))

    def half(run: Sequence[Point]) -> list[Point]:
        out: list[Point] = []
        for p in run:
            while len(out) > 1 and (out[-1][0] - out[-2][0]) * (p[1] - out[-2][1]) <= (
                out[-1][1] - out[-2][1]
            ) * (p[0] - out[-2][0]):
                out.pop()
            out.append(p)
        return out[:-1]

    return half(ordered) + half(ordered[::-1])


def _plate_xz(outline: Sequence[Point], y: Point) -> Part:
    """An (x, z) outline extruded along y."""
    wire = Wire.make_polygon([Vector(x, y[0], z) for x, z in outline], close=True)
    return Part(extrude(Face(wire), amount=y[1] - y[0], dir=(0, 1, 0)).wrapped)


def _plate_xy(outline: Sequence[Point], z: Point) -> Part:
    """An (x, y) outline extruded along z."""
    wire = Wire.make_polygon([Vector(x, y, z[0]) for x, y in outline], close=True)
    return Part(extrude(Face(wire), amount=z[1] - z[0], dir=(0, 0, 1)).wrapped)


def _largest(part: Part) -> Part:
    """Drop slivers left behind by a cut."""
    return Part(Compound([max(part.solids(), key=lambda s: s.volume)]).wrapped)


def _group(parts: Sequence[Part]) -> Part:
    out = parts[0]
    for part in parts[1:]:
        out += part
    return out


def _screws_y(points: Sequence[Point], face: float, side: int) -> list[Part]:
    """Screw heads standing on a face normal to y; `side` is the outward direction."""
    y = (face, face + 1.6) if side > 0 else (face - 1.6, face)
    return [_pin_y(x, z, 2.2, y) - _pin_y(x, z, 0.9, y) for x, z in points]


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


def _servo_case(servo: ServoBox, axis: str) -> Visual:
    """The servo body with its two mounting ears."""
    (cx, cy, cz), (sx, sy, sz) = servo.centre, servo.size
    body = Pos(cx, cy, cz) * Box(sx - 0.4, sy - 0.4, sz - 0.4)
    if axis == "y":  # shaft along y, long side along x
        ears = Pos(cx, cy + sy * 0.18, cz) * Box(sx * 1.3, 2.6, sz * 0.96)
    elif axis == "z":
        ears = Pos(cx, cy, cz + sz * 0.18) * Box(sx * 1.3, sy * 0.96, 2.6)
    else:  # shaft along x, long side along z
        ears = Pos(cx + sx * 0.18, cy, cz) * Box(2.6, sy * 0.96, sz * 1.3)
    material = "black" if servo.model == "mg996r" else "servo_blue"
    return Visual(material, body + ears)


def base(spec: Spec) -> LinkDesign:
    top = mm(spec, "geometry.waist_height")
    servo = _servo(spec, "waist", (0.0, 0.0, top - 24.0), "z")
    flange = _pin_z(0, 0, 60, (0, 4))
    for i in range(4):
        angle = pi / 4 + i * pi / 2
        flange -= _pin_z(53 * cos(angle), 53 * sin(angle), 2.4, (-1, 5))
    solid = flange + _pin_z(0, 0, 46, (3, top))
    solid -= _pin_z(0, 0, 43, (4, top - 5))
    solid -= Pos(*servo.centre) * Box(*servo.size)
    solid += _box((-12, 12), (-14, -servo.size[1] / 2), (3, top - 4))
    solid += _box((-12, 12), (servo.size[1] / 2, 14), (3, top - 4))
    solid -= _pin_z(0, 0, 8, (top - 7, top + 1))
    solid -= Pos(-44, 0, 14) * Rot(0, 90, 0) * Cylinder(6, 14)
    return LinkDesign("base", "white", solid, (servo,), (_servo_case(servo, "z"),))


def turret(spec: Spec) -> LinkDesign:
    axis_z = mm(spec, "geometry.shoulder_height") - mm(spec, "geometry.waist_height")
    offset = mm(spec, "geometry.shoulder_offset")
    foot = [(offset - 30, 5), (offset + 26, 5), (offset - 27, 14)]
    profile = _hull([*_circle((offset, axis_z), 19), *foot])
    solid = _pin_z(0, 0, 45, (0.6, 8))
    solid += _plate_xz(profile, (-20, -13)) + _plate_xz(profile, (13, 18))
    # Cradle for the shoulder servo and the post the rubber band hooks on to.
    solid += _box((offset - 26, offset + 24), (-31, -18), (6, axis_z - 24))
    solid += _pin_y(offset - 27, 14, 3.5, (18, 27))
    solid -= _pin_y(offset, axis_z, 3, (-40, 40))
    servo = _servo(spec, "shoulder", (offset - 9.0, -29.0, axis_z - 4.0), "y")
    solid -= Pos(*servo.centre) * Box(*servo.size)
    horn = _pin_y(offset, axis_z, 10, (18, 20.6)) - _pin_y(offset, axis_z, 2, (17, 22))
    screws = _screws_y([(offset - 16, 12), (offset + 14, 12)], 18, 1)
    visuals = (
        _servo_case(servo, "y"),
        Visual("black", horn),
        Visual("steel", _group(screws + _screws_y([(offset, axis_z)], 20.6, 1))),
    )
    return LinkDesign("turret", "blue", solid, (servo,), visuals)


def _upper_outline(length: float) -> list[Point]:
    """The curved bar: round bosses joined by a waisted, gently bowed neck."""
    end_radius, neck, bow, n = 17.0, 9.5, 7.0, 40

    def edge(x: float, side: int) -> float:
        u = x / length
        flare = abs(2 * u - 1) ** 3
        return side * (neck + (end_radius - neck) * flare) - bow * sin(pi * u)

    lower = [(length * i / n, edge(length * i / n, -1)) for i in range(n + 1)]
    far = [
        (length + end_radius * sin(pi * i / 16), -end_radius * cos(pi * i / 16))
        for i in range(1, 16)
    ]
    upper = [(length * i / n, edge(length * i / n, 1)) for i in range(n, -1, -1)]
    near = [(-end_radius * sin(pi * i / 16), end_radius * cos(pi * i / 16)) for i in range(1, 16)]
    return lower + far + upper + near


def upper_arm(spec: Spec) -> LinkDesign:
    length = mm(spec, "geometry.upper_arm")
    solid = _plate_xz(_upper_outline(length), (-9, 9))
    screws: list[Part] = []
    for x in (0.0, length):
        for side in (-1, 1):
            face = (5.0, 10.0) if side > 0 else (-10.0, -5.0)
            solid -= _pin_y(x, 0, 12.5, face)
        solid -= _pin_y(x, 0, 2.6, (-12, 12))
        screws += _screws_y([(x - 6, 0), (x + 6, 0), (x, 0)], 5, 1)
        screws += _screws_y([(x - 6, 0), (x + 6, 0), (x, 0)], -5, -1)
    return LinkDesign("upper_arm", "blue", solid, (), (Visual("steel", _group(screws)),))


def forearm(spec: Spec) -> LinkDesign:
    end = mm(spec, "geometry.roll_position")
    cheek = _hull([*_circle((0, 0), 16), (34, -15), (34, 15)])
    solid = _plate_xz(cheek, (10, 15)) + _plate_xz(cheek, (-15, -10))
    body = _hull([(22, -15), (22, 15), (end - 1, -13), (end - 1, 13), (30, 17), (30, -17)])
    solid += _plate_xz(body, (-15, 15))
    solid -= _pin_y(0, 0, 3, (-30, 30))
    elbow = _servo(spec, "elbow", (-9.0, -24.0, 0.0), "y")
    roll = _servo(spec, "wrist_roll", (end - 18.0, 0.0, 3.0), "x")
    solid -= Pos(*roll.centre) * Box(*roll.size)
    solid -= _box((end - 33, end - 8), (-7, 7), (6, 20))  # window onto the roll servo
    visuals = (
        _servo_case(elbow, "y"),
        _servo_case(roll, "x"),
        Visual("black", _pin_y(0, 0, 10, (15, 17.4)) - _pin_y(0, 0, 2, (14, 19))),
        Visual(
            "steel",
            _group(_screws_y([(0, 0)], 17.4, 1) + _screws_y([(40, -8), (62, -8)], 15, 1)),
        ),
    )
    return LinkDesign("forearm", "blue", solid, (elbow, roll), visuals)


def wrist(spec: Spec) -> LinkDesign:
    end = mm(spec, "geometry.forearm") - mm(spec, "geometry.roll_position")
    cup = _hull([*_circle((end, 0), 12), (6, -13), (6, 13), (20, -14), (20, 14)])
    solid = _pin_y(0, 0, 0.1, (-1, 1)) + Pos(3, 0, 0) * Rot(0, 90, 0) * Cylinder(13, 6)
    solid += _plate_xz(cup, (8, 14)) + _plate_xz(cup, (-14, -8))
    solid += _box((4, 22), (-9, 9), (-12, 12))
    solid -= _pin_y(end, 0, 2.5, (-25, 25))
    servo = _servo(spec, "wrist_pitch", (end - 9.0, -3.0, 0.0), "y")
    solid -= Pos(*servo.centre) * Box(*servo.size)
    solid = _largest(solid)
    visuals = (
        _servo_case(servo, "y"),
        Visual("steel", _group(_screws_y([(end, 0)], 14, 1) + _screws_y([(12, 0)], 14, 1))),
    )
    return LinkDesign("wrist", "blue", solid, (servo,), visuals)


def hand(spec: Spec) -> LinkDesign:
    boss = _hull([*_circle((0, 0), 11), (20, -11), (20, 13)])
    solid = _plate_xz(boss, (15, 21))
    solid += _box((12, 24), (-10, 21), (-6, 6))
    palm = [(16, -16), (40, -27), (58, -25), (FINGER_BASE - 6, -20),
            (FINGER_BASE - 6, 20), (58, 25), (40, 27), (16, 16)]  # fmt: skip
    solid += _plate_xy(palm, (-6, 1))
    solid -= _pin_y(0, 0, 2.5, (-25, 25))
    servo = _servo(spec, "gripper", (33.0, 8.0, -15.0), "z")
    solid -= Pos(*servo.centre) * Box(*servo.size)
    solid = _largest(solid)
    pins = [_pin_z(x, y, 2.4, (1, 2.8)) for x in (44.0, 60.0) for y in (-13.0, 13.0)]
    visuals = (
        _servo_case(servo, "z"),
        Visual("steel", _group(pins + _screws_y([(0, 0)], 21, 1))),
    )
    return LinkDesign("hand", "white", solid, (servo,), visuals)


def finger(spec: Spec, side: int) -> LinkDesign:
    """One finger, closed. ``side`` is +1 for the left (+y) finger, -1 for the right."""
    tip = mm(spec, "geometry.tool_length") + FINGER_OVERHANG - FINGER_BASE
    # Flat gripping face on the centre line, curved back.
    outline = [(0, 0), (tip - 1.5, 0), (tip, 1.5), (tip - 1, 3.5), (tip - 12, 6),
               (tip - 26, 9.5), (tip - 38, 11), (2, 11.5), (-4, 9), (-4, 3)]  # fmt: skip
    solid = _plate_xy([(x, side * y) for x, y in outline], (-6, 6))
    for x in (1.0, 10.0):
        solid -= _pin_z(x, side * 6.5, 1.6, (-8, 8))
    pins = [_pin_z(x, side * 6.5, 2.4, (-6, 7.4)) for x in (1.0, 10.0)]
    corners = ((0.0, min(0.0, side * FINGER_THICKNESS), -6.0),
               (tip, max(0.0, side * FINGER_THICKNESS), 6.0))  # fmt: skip
    name = "finger_left" if side > 0 else "finger_right"
    return LinkDesign(name, "white", solid, (), (Visual("steel", _group(pins)),), collision=corners)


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
