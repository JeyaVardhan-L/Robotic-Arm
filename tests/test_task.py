"""The ROS pick-and-place decisions, run against a fake robot."""

from dataclasses import dataclass, field

from arm_app.task import CLEAR_Z, Point, Seen, pick_and_place


@dataclass
class FakeRobot:
    """An object that follows the fingers unless told to misbehave."""

    xy: tuple[float, float] = (0.15, -0.06)
    z: float = 0.025
    upright: float = 1.0
    misses: int = 0  # grasps that close on nothing
    plan_failures: int = 0
    home_works: bool = True
    holding: bool = False
    tool: tuple[float, float] = (0.0, 0.0)
    moves: list[str] = field(default_factory=list)

    def detect(self) -> Seen | None:
        return Seen((*self.xy, self.z), self.upright)

    def move_free(self, point: Point) -> bool:
        self.moves.append("free")
        if self.plan_failures:
            self.plan_failures -= 1
            return False
        self._follow(point)
        return True

    def move_straight(self, start: Point, end: Point) -> bool:
        self.moves.append("straight")
        self._follow(end)
        return True

    def _follow(self, point: Point) -> None:
        self.tool = point[0], point[1]
        if self.holding:
            self.xy = self.tool
            self.z = 0.08 if point[2] >= CLEAR_Z else 0.027

    def grip(self, gap: float) -> float:
        if gap > 0.03:
            self.holding, self.z = False, 0.025
            return gap
        if self.misses:
            self.misses -= 1
            return gap
        self.holding = True
        return 0.02

    def go_home(self) -> bool:
        self.moves.append("home")
        return self.home_works


PLACE = (0.09, 0.11)


def states(events: list[tuple[str, str]]) -> list[str]:
    return [state for state, _ in events]


def test_a_clean_run_places_the_object_first_time() -> None:
    report = pick_and_place(FakeRobot(), PLACE)
    assert report.success and report.attempts == 1
    assert report.place_error_m == 0.0
    assert states(report.events)[-1] == "done"
    assert "recover" not in states(report.events)


def test_an_empty_grasp_is_noticed_and_retried() -> None:
    report = pick_and_place(FakeRobot(misses=1), PLACE)
    assert report.success and report.attempts == 2
    recover = [note for state, note in report.events if state == "recover"]
    assert recover == ["nothing between the fingers (16.0 mm)"]


def test_a_failed_plan_returns_home_and_tries_again() -> None:
    robot = FakeRobot(plan_failures=1)
    report = pick_and_place(robot, PLACE)
    assert report.success and report.attempts == 2
    assert robot.moves[:2] == ["free", "home"]


def test_it_gives_up_after_the_last_attempt() -> None:
    report = pick_and_place(FakeRobot(misses=9), PLACE, max_attempts=3)
    assert not report.success and report.attempts == 3
    assert states(report.events)[-1] == "failed"


def test_a_toppled_object_is_not_grabbed_at() -> None:
    robot = FakeRobot(upright=0.0)
    report = pick_and_place(robot, PLACE)
    assert not report.success and report.reason == "object toppled"
    assert not robot.moves


def test_it_stops_if_it_cannot_get_home() -> None:
    report = pick_and_place(FakeRobot(misses=9, home_works=False), PLACE)
    assert not report.success and report.attempts == 1
    assert report.reason == "could not return home"
