"""The benchmark every simulator runs, written only against `sim.base.Simulator`.

Same trajectories, same servo model and gains, same samples logged. One engine
per process: `python -m labs.benchmark ENGINE OUTPUT.json`. The Gazebo adapter
needs the system Python, so nothing here imports MuJoCo at the top level.
"""

import json
import sys
import time
from collections import Counter
from collections.abc import Callable
from pathlib import Path
from typing import Any

import numpy as np

from armkit.kinematics import position_and_approach
from armkit.model import Arm, load_arm
from labs.paths import BASE_DEG, reference_path
from labs.pick_place import execute, make_scene, sample_trial, vary
from robot.spec import load_spec
from sim.base import Array, Cylinder, Scene, Simulator
from sim.rollout import Log, run, servo_controller
from sim.servo import ServoBank, ServoParams, servo_params

ENGINES = ("mujoco", "mujoco-lumped", "gazebo", "coppelia-bullet", "coppelia-ode")
SEED = 0
PICK_TRIALS = 20
STEP_DEG = 20.0
#: A step has settled once it stays within this of where it ends up.
SETTLE_DEG = 0.5
DROP_M = 0.010
#: Samples are logged every this many steps (200 Hz at a 1 ms timestep).
EVERY = 5

Factory = Callable[[Scene], Simulator]


def factory(engine: str) -> Factory:
    if engine.startswith("mujoco"):
        from dataclasses import replace

        from sim.mujoco import MujocoSimulator

        lumped = engine == "mujoco-lumped"
        return lambda scene: MujocoSimulator(replace(scene, lumped_armature=lumped))
    if engine == "gazebo":
        from sim.gazebo.adapter import GazeboSimulator

        return GazeboSimulator
    from sim.coppelia.adapter import CoppeliaSimulator

    name = engine.removeprefix("coppelia-")
    return lambda scene: CoppeliaSimulator(scene, engine=name, visuals=False)


def hold(sim: Simulator, bank: ServoBank, pose: Array, seconds: float) -> Log:
    controller = servo_controller(bank, lambda t: pose, sim.scene.timestep)
    return run(sim, controller, seconds, every=EVERY, command=lambda: pose)


def settling_time(time_s: Array, angle: Array) -> float:
    final = angle[time_s > time_s[-1] - 0.1].mean()
    outside = np.nonzero(np.abs(angle - final) > np.radians(SETTLE_DEG))[0]
    return float(time_s[outside[-1]]) if len(outside) else 0.0


def step_tests(make: Factory, arm: Arm, params: ServoParams) -> dict[str, Any]:
    sim = make(Scene(armature=tuple(params.armature)))
    base = np.radians(BASE_DEG)
    out: dict[str, Any] = {}
    for joint, name in enumerate(arm.names):
        goal = base.copy()
        goal[joint] += np.radians(STEP_DEG)
        sim.reset(base)
        bank = ServoBank(params, base)
        hold(sim, bank, base, 0.5)  # settle under gravity first
        log = hold(sim, bank, goal, 1.0)
        progress = (log.q[:, joint] - base[joint]) / np.radians(STEP_DEG)
        final = float(log.q[log.time > log.time[-1] - 0.1, joint].mean())
        out[name] = {
            "settling_time_s": settling_time(log.time, log.q[:, joint]),
            "overshoot_percent": float(max(progress.max() - 1.0, 0.0) * 100),
            "final_error_deg": float(np.degrees(final - goal[joint])),
        }
    return out


def tracking_test(make: Factory, arm: Arm, params: ServoParams) -> dict[str, Any]:
    path = reference_path(arm)
    sim = make(Scene(armature=tuple(params.armature)))
    start = path.sample(0.0)[0]
    sim.reset(start)
    bank = ServoBank(params, start)
    hold(sim, bank, start, 0.5)
    # How far the engine's tool is from the tool of the model the controllers use.
    mismatch = [
        float(np.linalg.norm(sim.tool_position() - position_and_approach(arm, sim.positions())[0]))
    ]

    wanted = [start]

    def follow(t: float) -> Array:
        wanted[0] = path.sample(t)[0]
        return wanted[0]

    def check(s: Simulator) -> None:
        if round(s.time / s.scene.timestep) % 200 == 0:
            tool = position_and_approach(arm, s.positions())[0]
            mismatch.append(float(np.linalg.norm(s.tool_position() - tool)))

    began = time.perf_counter()
    log = run(
        sim,
        servo_controller(bank, follow, sim.scene.timestep),
        path.duration,
        every=EVERY,
        command=lambda: wanted[0],
        observer=check,
    )
    wall = time.perf_counter() - began
    tool = np.array(
        [
            np.linalg.norm(position_and_approach(arm, q)[0] - position_and_approach(arm, c)[0])
            for q, c in zip(log.q, log.command, strict=True)
        ]
    )
    power = np.abs(log.torque * log.qd).sum(axis=1)
    return {
        "duration_s": path.duration,
        "rms_tool_error_mm": float(np.sqrt((tool**2).mean()) * 1000),
        "max_tool_error_mm": float(tool.max() * 1000),
        "energy_J": float(power.sum() * EVERY * sim.scene.timestep),
        "model_mismatch_mm": max(mismatch) * 1000,
        "real_time_factor": path.duration / wall,
        # 20 Hz is enough to draw and to compare engines sample by sample.
        "trace": {
            "t": [round(float(v), 3) for v in log.time[::10]],
            "q": [[round(float(v), 5) for v in row] for row in log.q[::10]],
        },
    }


def drop_test(make: Factory, params: ServoParams) -> dict[str, float]:
    """The pick object falling 10 mm onto the floor."""
    obj = Cylinder(0.16, 0.08, drop=DROP_M)
    sim = make(Scene(objects=(obj,), armature=tuple(params.armature)))
    home = np.radians(BASE_DEG)
    sim.reset(home)
    bank = ServoBank(params, home)
    heights = []
    for _ in range(600):
        sim.step(bank.torque(sim.positions(), sim.velocities(), sim.scene.timestep))
        heights.append(float(sim.object_pose()[0][2]) - obj.height / 2)
    z = np.array(heights)
    landed = int(np.argmax(z <= 1e-4)) if np.any(z <= 1e-4) else len(z) - 1
    return {
        "time_to_land_s": landed * sim.scene.timestep,
        "max_penetration_mm": float(max(-z.min(), 0.0) * 1000),
        "rebound_mm": float(max(z[landed:].max(), 0.0) * 1000),
        "resting_height_error_mm": float(z[-1] * 1000),
    }


def pick_tests(
    make: Factory,
    arm: Arm,
    params: ServoParams,
    done: list[dict[str, Any]] | None = None,
    save: Callable[[], None] = lambda: None,
) -> dict[str, Any]:
    """The first trials of lab 4, with the same random object and servo values.

    `done` holds finished trials, so a run that died part way can carry on.
    """
    rows: list[dict[str, Any]] = [] if done is None else done
    rng = np.random.default_rng(SEED)
    for number in range(PICK_TRIALS):
        trial = sample_trial(rng)
        if number < len(rows):
            continue
        sim = make(make_scene(trial, vary(params, trial)))
        result = execute(arm, params, trial, sim=sim)
        rows.append({"outcome": result.outcome, "place_error_m": result.place_error_m})
        save()
    outcomes = [r["outcome"] for r in rows]
    errors = [r["place_error_m"] * 1000 for r in rows if r["outcome"] == "success"]
    return {
        "trials": PICK_TRIALS,
        "successes": outcomes.count("success"),
        "outcomes": dict(Counter(outcomes)),
        "per_trial": outcomes,
        "median_place_error_mm": float(np.median(errors)) if errors else None,
    }


def main() -> None:
    engine, output = sys.argv[1], Path(sys.argv[2])
    assert engine in ENGINES, f"unknown engine {engine}"
    arm, params = load_arm(), servo_params(load_spec("current"))
    make = factory(engine)
    # Carry on from a run that stopped part way; the caller removes stale files.
    result: dict[str, Any] = json.loads(output.read_text()) if output.is_file() else {}
    result["engine"] = engine

    def save() -> None:
        output.write_text(json.dumps(result) + "\n")

    for name, test in (
        ("step", lambda: step_tests(make, arm, params)),
        ("tracking", lambda: tracking_test(make, arm, params)),
        ("drop", lambda: drop_test(make, params)),
        (
            "pick_and_place",
            lambda: pick_tests(make, arm, params, result.setdefault("pick_rows", []), save),
        ),
    ):
        if name in result:
            continue
        began = time.perf_counter()
        result[name] = test()
        print(engine, name, f"{time.perf_counter() - began:.0f} s", flush=True)
        save()


if __name__ == "__main__":
    main()
