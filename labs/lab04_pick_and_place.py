"""Lab 4. How often does open-loop pick-and-place work when things vary?

Object position, mass and friction, the sensing error and the servo parameters
are drawn at random for each trial. The same trials are run with and without
the gravity offset on the servo commands. MuJoCo.

    python -m labs.lab04_pick_and_place
"""

import multiprocessing
from collections import Counter
from dataclasses import asdict
from typing import Any

import numpy as np

from armkit import load_arm
from labs.common import RESULTS, provenance, write_result
from labs.pick_place import OUTCOMES, Outcome, Trial, execute, make_scene, sample_trial, vary
from labs.plots import RAMP, figure, save
from labs.video import Recorder
from robot.spec import load_spec
from sim.mujoco import MujocoSimulator
from sim.servo import servo_params

SEED = 0
TRIALS = 300
CONDITIONS = {"with gravity offset": True, "position commands only": False}


def wilson(successes: int, total: int, z: float = 1.959964) -> tuple[float, float]:
    """95% Wilson score interval for a proportion."""
    p = successes / total
    centre = p + z * z / (2 * total)
    spread = z * np.sqrt(p * (1 - p) / total + z * z / (4 * total * total))
    scale = 1 + z * z / total
    return float((centre - spread) / scale), float((centre + spread) / scale)


def trials(count: int = TRIALS, seed: int = SEED) -> list[Trial]:
    rng = np.random.default_rng(seed)
    return [sample_trial(rng) for _ in range(count)]


def attempt(job: tuple[Trial, bool]) -> Outcome:
    trial, compensate = job
    return execute(load_arm(), servo_params(load_spec("current")), trial, compensate)


def summarise(outcomes: list[Outcome]) -> dict[str, Any]:
    counts = Counter(o.outcome for o in outcomes)
    wins = counts["success"]
    errors = [o.place_error_m for o in outcomes if o.outcome == "success" and o.place_error_m]
    low, high = wilson(wins, len(outcomes))
    return {
        "trials": len(outcomes),
        "successes": wins,
        "success_rate": wins / len(outcomes),
        "interval_95": [low, high],
        "outcomes": {name: counts[name] for name in OUTCOMES},
        "knocked_over_during": dict(
            Counter(o.segment for o in outcomes if o.outcome == "knocked over while approaching")
        ),
        "median_place_error_mm": float(np.median(errors) * 1000) if errors else None,
    }


def record(trial: Trial, compensate: bool, name: str) -> None:
    arm, params = load_arm(), servo_params(load_spec("current"))
    sim = MujocoSimulator(make_scene(trial, vary(params, trial)))
    recorder = Recorder(sim, lookat=(0.10, 0.0, 0.07), distance=0.6, elevation=-28.0)
    execute(arm, params, trial, compensate, sim=sim, observer=recorder)  # type: ignore[arg-type]
    recorder.save(name)


def main() -> None:
    batch = trials()
    results: dict[str, list[Outcome]] = {}
    summary: dict[str, dict[str, Any]] = {}
    with multiprocessing.get_context("spawn").Pool() as pool:
        for label, compensate in CONDITIONS.items():
            results[label] = pool.map(attempt, [(t, compensate) for t in batch], chunksize=4)

    RESULTS.mkdir(exist_ok=True)
    keys = list(asdict(batch[0]))
    header = ["condition", "trial", *keys, "outcome", "place_error_m", "grasp_error_m", "segment"]
    lines = [",".join(header)]
    for label, outcomes in results.items():
        for i, (trial, outcome) in enumerate(zip(batch, outcomes, strict=True)):
            row = [label, i, *asdict(trial).values(), *asdict(outcome).values()]
            cells = [
                " ".join(f"{x:.5f}" for x in v)
                if isinstance(v, tuple)
                else ("" if v is None else f"{v:.5f}" if isinstance(v, float) else str(v))
                for v in row
            ]
            lines.append(",".join(cells))
    (RESULTS / "lab04_trials.csv").write_text("\n".join(lines) + "\n")

    for label, outcomes in results.items():
        summary[label] = summarise(outcomes)
    main_outcomes = results["with gravity offset"]
    record(batch[[o.outcome for o in main_outcomes].index("success")], True, "lab04_success")
    failed = next(i for i, o in enumerate(main_outcomes) if o.outcome != "success")
    record(batch[failed], True, "lab04_failure")

    fig, (ax,) = figure(width=8.0, height=3.8)
    failures = OUTCOMES[1:]
    y = np.arange(len(failures))
    for i, ((label, s), shade) in enumerate(zip(summary.items(), (RAMP[2], RAMP[0]), strict=True)):
        counts = [s["outcomes"][name] for name in failures]
        bars = ax.barh(y + (i - 0.5) * 0.38, counts, 0.36, color=shade, label=label)
        ax.bar_label(bars, padding=3, fontsize=8)
    ax.set_yticks(y, failures)
    ax.invert_yaxis()
    ax.set_xlabel(f"failed trials out of {TRIALS}")
    ax.grid(axis="y", visible=False)
    ax.legend()
    save(fig, "lab04_failures")

    write_result(
        "lab04_pick_and_place",
        {
            **provenance("simulated", SEED, ("mujoco", "numpy")),
            "recorded_failure": main_outcomes[failed].outcome,
            "conditions": summary,
        },
    )
    print(summary)


if __name__ == "__main__":
    main()
