"""One pick-and-place attempt: what is randomised, what the arm does, how it can fail.

The arm runs open loop, as the real one would: it is told where the object is
(with a measurement error), plans with the closed-form inverse kinematics and
sends position commands to the servo model.
"""

from dataclasses import dataclass, replace

import numpy as np

from armkit.control import gravity_offset
from armkit.ik_analytic import solve
from armkit.model import Arm, Array
from armkit.trajectory import plan
from sim.base import Cylinder, Scene, Simulator
from sim.rollout import Observer
from sim.servo import FRAME_S, ServoBank, ServoParams

DOWN = np.array([0.0, 0.0, -1.0])
GRASP_HEIGHT = 0.030
CLEAR_HEIGHT = 0.085
OBJECT_HEIGHT = 0.050
OBJECT_RADIUS = 0.010
OPEN_M = 0.040
#: Assumed gripping force, about 30% of what the gripper servo could give at stall.
GRIP_LIMIT_N = 4.0
GRIP_GAIN_N_PER_M = 600.0
#: A placement counts if the object stands within this of the target.
PLACE_TOLERANCE_M = 0.020
OUTCOMES = (
    "success",
    "unreachable",
    "knocked over while approaching",
    "missed grasp",
    "dropped while carrying",
    "toppled when released",
    "placed off target",
)


@dataclass(frozen=True)
class Trial:
    pick: tuple[float, float]
    place: tuple[float, float]
    seen: tuple[float, float]  # where the arm believes the object is
    mass: float
    friction: float
    stiffness_scale: float
    backlash_scale: float
    deadband_scale: float


@dataclass(frozen=True)
class Outcome:
    outcome: str
    place_error_m: float | None = None
    grasp_error_m: float | None = None  # tool from object axis as the fingers close
    segment: str | None = None  # motion segment in which the attempt failed


def sample_trial(rng: np.random.Generator, sensing_sigma: float = 0.003) -> Trial:
    def spot() -> Array:
        radius, angle = rng.uniform(0.13, 0.18), rng.uniform(-1.05, 1.05)
        return np.array([radius * np.cos(angle), radius * np.sin(angle)])

    pick = spot()
    place = spot()
    while np.linalg.norm(place - pick) < 0.06:
        place = spot()
    seen = pick + rng.normal(0.0, sensing_sigma, 2)
    return Trial(
        pick=(float(pick[0]), float(pick[1])),
        place=(float(place[0]), float(place[1])),
        seen=(float(seen[0]), float(seen[1])),
        mass=float(rng.uniform(0.010, 0.040)),
        friction=float(rng.uniform(0.6, 1.2)),
        stiffness_scale=float(rng.uniform(0.7, 1.3)),
        backlash_scale=float(rng.uniform(0.5, 1.5)),
        deadband_scale=float(rng.uniform(0.5, 1.5)),
    )


class Unreachable(Exception):
    pass


def joints_for(arm: Arm, point: Array, near: Array) -> Array:
    """The in-limits solution closest to `near`, pointing straight down."""
    solutions = solve(arm, point, DOWN)
    if not solutions:
        raise Unreachable
    return min((s.q for s in solutions), key=lambda q: float(np.abs(q - near).sum()))


@dataclass(frozen=True)
class Segment:
    name: str
    path: list[Array]  # joint waypoints, evenly spaced in time
    duration: float
    opening: float


def _straight(arm: Arm, start: Array, end: Array, near: Array, steps: int = 20) -> list[Array]:
    """Joint waypoints along a straight tool path, with minimum-jerk spacing."""
    path = []
    for u in np.linspace(0.0, 1.0, steps + 1):
        s = u**3 * (10 - 15 * u + 6 * u * u)
        near = joints_for(arm, start + s * (end - start), near)
        path.append(near)
    return path


def _swing(arm: Arm, a: Array, b: Array, steps: int = 40) -> tuple[list[Array], float]:
    move = plan(a, b, 0.4 * arm.velocity, 5.0)
    return [move.sample(t)[0] for t in np.linspace(0, move.duration, steps + 1)], move.duration


def build_segments(arm: Arm, trial: Trial) -> list[Segment]:
    def point(xy: tuple[float, float], z: float) -> Array:
        return np.array([xy[0], xy[1], z])

    above_pick, at_pick = point(trial.seen, CLEAR_HEIGHT), point(trial.seen, GRASP_HEIGHT)
    above_place = point(trial.place, CLEAR_HEIGHT)
    at_place = point(trial.place, GRASP_HEIGHT + 0.002)
    q_above_pick = joints_for(arm, above_pick, arm.home)
    q_above_place = joints_for(arm, above_place, q_above_pick)

    approach, approach_time = _swing(arm, arm.home, q_above_pick)
    down = _straight(arm, above_pick, at_pick, q_above_pick)
    up = _straight(arm, at_pick, above_pick, down[-1])
    carry, carry_time = _swing(arm, up[-1], q_above_place)
    lower = _straight(arm, above_place, at_place, q_above_place)
    retreat = _straight(arm, at_place, above_place, lower[-1])
    return [
        Segment("approach", approach, approach_time, OPEN_M),
        Segment("settle", approach[-1:], 0.3, OPEN_M),
        Segment("descend", down, 0.8, OPEN_M),
        Segment("grasp", down[-1:], 0.5, 0.0),
        Segment("lift", up, 0.8, 0.0),
        Segment("carry", carry, carry_time, 0.0),
        Segment("hover", carry[-1:], 0.3, 0.0),
        Segment("lower", lower, 0.8, 0.0),
        Segment("release", lower[-1:], 0.4, OPEN_M),
        Segment("retreat", retreat, 0.8, OPEN_M),
    ]


def along(path: list[Array], fraction: float) -> Array:
    """Linear interpolation along evenly spaced waypoints."""
    if len(path) == 1:
        return path[0]
    u = fraction * (len(path) - 1)
    i = min(int(u), len(path) - 2)
    return path[i] + (u - i) * (path[i + 1] - path[i])


def make_scene(trial: Trial, params: ServoParams) -> Scene:
    obj = Cylinder(
        x=trial.pick[0],
        y=trial.pick[1],
        radius=OBJECT_RADIUS,
        height=OBJECT_HEIGHT,
        mass=trial.mass,
        friction=trial.friction,
    )
    return Scene(objects=(obj,), armature=tuple(params.armature))


def vary(params: ServoParams, trial: Trial) -> ServoParams:
    return replace(
        params,
        stiffness=params.stiffness * trial.stiffness_scale,
        backlash=params.backlash * trial.backlash_scale,
        deadband=params.deadband * trial.deadband_scale,
    )


def execute(
    arm: Arm,
    params: ServoParams,
    trial: Trial,
    compensate_gravity: bool = True,
    sim: Simulator | None = None,
    observer: Observer | None = None,
) -> Outcome:
    """Run the attempt. The arm model and nominal servo stiffness are all it knows."""
    try:
        segments = build_segments(arm, trial)
    except Unreachable:
        return Outcome("unreachable")
    actual = vary(params, trial)
    if sim is None:
        # Imported here so that other engines can run under a Python without MuJoCo.
        from sim.mujoco import MujocoSimulator

        sim = MujocoSimulator(make_scene(trial, actual))
    sim.reset(arm.home)
    bank = ServoBank(actual, arm.home)
    start = np.array([trial.pick[0], trial.pick[1]])
    grasp_error = 0.0

    frame_steps = round(FRAME_S / sim.scene.timestep)
    for segment in segments:
        if segment.name == "grasp":
            grasp_error = float(np.linalg.norm(sim.tool_position()[:2] - sim.object_pose()[0][:2]))

        frames = round(segment.duration / FRAME_S)
        for frame in range(frames):
            # A new command once per servo frame, as a real controller would send it.
            wanted = along(segment.path, frame / frames)
            if compensate_gravity:
                wanted = gravity_offset(arm, wanted, params.stiffness)
            bank.command(wanted)
            error = sim.finger_opening() - segment.opening
            grip = float(np.clip(GRIP_GAIN_N_PER_M * error, -GRIP_LIMIT_N, GRIP_LIMIT_N))
            for _ in range(frame_steps):
                torque = bank.torque(sim.positions(), sim.velocities(), sim.scene.timestep)
                sim.step(torque, grip)
            if observer is not None:
                observer(sim)

        position, up = sim.object_pose()
        if segment.name in ("approach", "settle", "descend") and up[2] < 0.9:
            return Outcome("knocked over while approaching", segment=segment.name)
        if segment.name == "lift" and position[2] < OBJECT_HEIGHT / 2 + 0.020:
            return Outcome("missed grasp", grasp_error_m=grasp_error, segment=segment.name)
        if segment.name in ("carry", "hover") and position[2] < OBJECT_HEIGHT / 2 + 0.015:
            return Outcome(
                "dropped while carrying", grasp_error_m=grasp_error, segment=segment.name
            )

    position, up = sim.object_pose()
    error = float(np.linalg.norm(position[:2] - np.array(trial.place)))
    if np.linalg.norm(position[:2] - start) < 0.01:
        return Outcome("missed grasp", grasp_error_m=grasp_error)
    if up[2] < 0.9:
        return Outcome("toppled when released", error, grasp_error)
    if error > PLACE_TOLERANCE_M:
        return Outcome("placed off target", error, grasp_error)
    return Outcome("success", error, grasp_error)
