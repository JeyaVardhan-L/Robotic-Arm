"""Pick-and-place as a state machine that checks each step and recovers.

No ROS in here: the robot is anything that satisfies `Robot`, so the decisions
can be tested with a fake one.
"""

from collections.abc import Callable
from dataclasses import dataclass, field
from enum import StrEnum
from typing import Protocol

#: Heights of the grasp point above the floor, m.
GRASP_Z = 0.030
CLEAR_Z = 0.085
#: Object diameter, and the finger gap commanded to hold it.
OBJECT_M = 0.020
#: Just short of the 40 mm limit: a finger driven onto its limit stays stuck
#: there in Gazebo's physics.
OPEN_M = 0.038
CLOSED_M = 0.016
#: A closed gripper wider than this has something between the fingers.
HOLDING_GAP_M = 0.0180
#: The object counts as lifted once its centre has risen this far.
LIFTED_M = 0.020
PLACE_TOLERANCE_M = 0.020
UPRIGHT = 0.9

Point = tuple[float, float, float]


class State(StrEnum):
    DETECT = "detect"
    APPROACH = "approach"
    DESCEND = "descend"
    GRASP = "grasp"
    LIFT = "lift"
    TRANSFER = "transfer"
    LOWER = "lower"
    RELEASE = "release"
    RETREAT = "retreat"
    VERIFY = "verify"
    RECOVER = "recover"
    DONE = "done"
    FAILED = "failed"


@dataclass(frozen=True)
class Seen:
    position: Point
    upright: float  # z component of the object's own up axis


class Robot(Protocol):
    def detect(self) -> Seen | None:
        """Where the object is, or None if nothing has been seen."""

    def move_free(self, point: Point) -> bool:
        """Planned, collision-checked move to above or below `point`."""

    def move_straight(self, start: Point, end: Point) -> bool:
        """Move the grasp point along a straight line, tool pointing down."""

    def grip(self, gap: float) -> float:
        """Command the fingers and return the gap they reach."""

    def go_home(self) -> bool: ...


@dataclass
class Report:
    success: bool = False
    attempts: int = 0
    place_error_m: float | None = None
    reason: str = ""
    #: (state, note) for every state entered, in order.
    events: list[tuple[str, str]] = field(default_factory=list)


class _Retry(Exception):
    pass


class _Abort(Exception):
    pass


def pick_and_place(
    robot: Robot,
    place: tuple[float, float],
    *,
    max_attempts: int = 3,
    on_state: Callable[[State, str], None] = lambda state, note: None,
) -> Report:
    """Move the object to `place`, retrying from a safe pose when a check fails."""
    report = Report()

    def enter(state: State, note: str = "") -> None:
        report.events.append((state.value, note))
        on_state(state, note)

    def require(ok: bool, why: str) -> None:
        if not ok:
            raise _Retry(why)

    def seen() -> Seen:
        found = robot.detect()
        if found is None:
            raise _Abort("object not found")
        if found.upright < UPRIGHT:
            raise _Abort("object toppled")
        return found

    def attempt() -> None:
        enter(State.DETECT)
        start = seen()
        x, y, z = start.position
        above, at = (x, y, CLEAR_Z), (x, y, GRASP_Z)
        px, py = place
        over, down = (px, py, CLEAR_Z), (px, py, GRASP_Z + 0.002)

        # A retry may find the object already where it belongs.
        if (x - px) ** 2 + (y - py) ** 2 <= PLACE_TOLERANCE_M**2:
            report.place_error_m = ((x - px) ** 2 + (y - py) ** 2) ** 0.5
            return

        enter(State.APPROACH)
        robot.grip(OPEN_M)
        require(robot.move_free(above), "no plan to the object")
        enter(State.DESCEND)
        require(robot.move_straight(above, at), "descent failed")
        enter(State.GRASP)
        gap = robot.grip(CLOSED_M)
        require(gap > HOLDING_GAP_M, f"nothing between the fingers ({gap * 1000:.1f} mm)")
        enter(State.LIFT)
        require(robot.move_straight(at, above), "lift failed")
        require(seen().position[2] > z + LIFTED_M, "object did not come up")
        enter(State.TRANSFER)
        require(robot.move_free(over), "no plan to the target")
        require(seen().position[2] > z + LIFTED_M, "object dropped on the way")
        enter(State.LOWER)
        require(robot.move_straight(over, down), "lowering failed")
        enter(State.RELEASE)
        robot.grip(OPEN_M)
        enter(State.RETREAT)
        require(robot.move_straight(down, over), "retreat failed")
        enter(State.VERIFY)
        end = seen()
        error = ((end.position[0] - px) ** 2 + (end.position[1] - py) ** 2) ** 0.5
        report.place_error_m = error
        require(error <= PLACE_TOLERANCE_M, f"placed {error * 1000:.0f} mm off")

    for number in range(1, max_attempts + 1):
        report.attempts = number
        try:
            attempt()
        except _Retry as problem:
            report.reason = str(problem)
            enter(State.RECOVER, report.reason)
            # Let go before moving, so nothing is dragged.
            robot.grip(OPEN_M)
            if not robot.go_home():
                report.reason = "could not return home"
                break
            continue
        except _Abort as problem:
            report.reason = str(problem)
            break
        report.success, report.reason = True, ""
        robot.go_home()
        enter(State.DONE)
        return report

    enter(State.FAILED, report.reason)
    return report
