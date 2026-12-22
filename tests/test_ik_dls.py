import numpy as np

from armkit import load_arm
from armkit.ik_dls import solve
from armkit.kinematics import position_and_approach

ARM = load_arm()


def reachable(count: int, seed: int) -> list[tuple[np.ndarray, np.ndarray]]:
    rng = np.random.default_rng(seed)
    return [position_and_approach(ARM, rng.uniform(ARM.lower, ARM.upper)) for _ in range(count)]


def test_reaches_most_reachable_targets_within_limits() -> None:
    results = [solve(ARM, p, a) for p, a in reachable(50, seed=1)]
    assert all(ARM.within_limits(r.q) for r in results)
    assert sum(r.converged for r in results) >= 45


def test_position_only_targets_stay_clear_of_limits() -> None:
    position = position_and_approach(ARM, np.radians([30, 70, -80, 20, -40]))[0]
    middle = (ARM.lower + ARM.upper) / 2
    with_null = solve(ARM, position, limit_gain=0.2, q0=ARM.home)
    without = solve(ARM, position, limit_gain=0.0, q0=ARM.home)
    assert with_null.converged and without.converged

    def distance_from_middle(q: np.ndarray) -> float:
        return float(np.linalg.norm((q - middle) / (ARM.upper - ARM.lower)))

    assert distance_from_middle(with_null.q) <= distance_from_middle(without.q) + 1e-9


def test_unreachable_target_is_reported_not_hidden() -> None:
    result = solve(ARM, np.array([1.0, 0.0, 0.1]), restarts=1)
    assert not result.converged
    assert result.position_error > 0.5


def test_same_seed_gives_same_answer() -> None:
    target = reachable(1, seed=2)[0]
    np.testing.assert_array_equal(solve(ARM, *target).q, solve(ARM, *target).q)
