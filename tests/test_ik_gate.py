"""Phase 2 gate for inverse kinematics, on the same code the benchmark runs."""

from armkit import load_arm
from armkit.ik_analytic import solve
from labs.ik_benchmark import closed_form, unreachable_targets

ARM = load_arm()


def test_closed_form_solves_ten_thousand_reachable_targets() -> None:
    result = closed_form(ARM, count=10_000)
    assert result["solved"] == 10_000
    assert result["max_position_error_m"] < 1e-6


def test_unreachable_targets_are_rejected() -> None:
    assert all(solve(ARM, p, a) == [] for p, a in unreachable_targets(ARM, 500, seed=1))
