"""How reliable and how fast are the two inverse kinematics methods?

Targets come from forward kinematics of random joint values inside the limits,
so every one is reachable. A second set of unreachable targets checks that both
methods say so. Writes results/ik_benchmark.json.

    python -m labs.ik_benchmark
"""

import time
from typing import Any

import numpy as np

from armkit import load_arm
from armkit.ik_analytic import solve as solve_closed_form
from armkit.ik_dls import solve as solve_dls
from armkit.kinematics import position_and_approach
from armkit.model import Arm, Array
from labs.common import provenance, write_result

SEED = 0
CLOSED_FORM_TARGETS = 10_000
DLS_TARGETS = 500
UNREACHABLE_TARGETS = 500


def reachable_targets(arm: Arm, count: int, seed: int) -> list[tuple[Array, Array]]:
    rng = np.random.default_rng(seed)
    return [position_and_approach(arm, rng.uniform(arm.lower, arm.upper)) for _ in range(count)]


def unreachable_targets(arm: Arm, count: int, seed: int) -> list[tuple[Array, Array]]:
    """Points farther from the shoulder than the arm and tool can stretch."""
    rng = np.random.default_rng(seed)
    shoulder = arm.offsets[0] + arm.offsets[1]
    reach = float(np.linalg.norm(arm.offsets[2:].sum(axis=0) + arm.tcp))
    targets = []
    for _ in range(count):
        direction, approach = rng.normal(size=(2, 3))
        distance = reach * rng.uniform(1.05, 2.0)
        targets.append((shoulder + distance * direction / np.linalg.norm(direction), approach))
    return targets


def closed_form(arm: Arm, count: int = CLOSED_FORM_TARGETS, seed: int = SEED) -> dict[str, Any]:
    targets = reachable_targets(arm, count, seed)
    solved, worst, solutions, elapsed = 0, 0.0, 0, 0.0
    for position, approach in targets:
        start = time.perf_counter()
        found = solve_closed_form(arm, position, approach)
        elapsed += time.perf_counter() - start
        errors = [
            float(np.linalg.norm(position_and_approach(arm, s.q)[0] - position)) for s in found
        ]
        solved += bool(found)
        solutions += len(found)
        worst = max([worst, *errors])
    return {
        "targets": count,
        "solved": solved,
        "max_position_error_m": worst,
        "mean_solutions_within_limits": solutions / count,
        "mean_time_ms": 1000 * elapsed / count,
    }


def dls(arm: Arm, count: int = DLS_TARGETS, seed: int = SEED, **options: float) -> dict[str, Any]:
    targets = reachable_targets(arm, count, seed)
    start = time.perf_counter()
    results = [solve_dls(arm, p, a, seed=seed, **options) for p, a in targets]  # type: ignore[arg-type]
    elapsed = time.perf_counter() - start
    done = [r for r in results if r.converged]
    return {
        "targets": count,
        "solved": len(done),
        "max_position_error_m": max(r.position_error for r in done),
        "median_iterations": float(np.median([r.iterations for r in results])),
        "needed_a_restart": sum(r.restarts > 0 for r in results),
        "mean_time_ms": 1000 * elapsed / count,
    }


def main() -> None:
    arm = load_arm()
    unreachable = unreachable_targets(arm, UNREACHABLE_TARGETS, SEED + 1)
    result = {
        **provenance("calculated", SEED, ("numpy",)),
        "closed_form": closed_form(arm),
        "dls_adaptive_damping": dls(arm),
        "dls_constant_damping": dls(arm, damping=0.01, error_damping=0.0),
        "unreachable": {
            "targets": UNREACHABLE_TARGETS,
            "closed_form_rejected": sum(not solve_closed_form(arm, p, a) for p, a in unreachable),
            "dls_rejected": sum(
                not solve_dls(arm, p, a, restarts=1).converged for p, a in unreachable[:100]
            ),
            "dls_targets": 100,
        },
    }
    write_result("ik_benchmark", result)
    for key in ("closed_form", "dls_adaptive_damping", "dls_constant_damping", "unreachable"):
        print(key, result[key])


if __name__ == "__main__":
    main()
