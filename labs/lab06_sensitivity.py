"""Lab 6: how much the answers depend on timestep, solver and contact settings.

python -m labs.lab06_sensitivity      # MuJoCo; also Gazebo when ROS is installed
"""

import json
import os
import subprocess
import sys
import tempfile
from collections.abc import Callable
from dataclasses import replace
from pathlib import Path
from typing import Any

import numpy as np

from armkit.model import Arm, load_arm
from labs.benchmark import PICK_TRIALS, drop_test, pick_tests, tracking_test
from labs.common import ROOT, provenance, write_result
from labs.pick_place import execute, sample_trial
from robot.spec import load_spec
from sim.base import Scene, Simulator
from sim.servo import ServoParams, servo_params

TIMESTEPS_MS = (0.5, 1.0, 2.0, 4.0)
FRICTIONS = (0.3, 0.5, 0.8, 1.2)
CONTACT_TIMES_MS = (4.0, 10.0, 20.0, 40.0)
FRICTION_TRIALS = 40
ROS_SETUP = os.environ.get("ROS_SETUP", "/opt/ros/lyrical/setup.bash")

Factory = Callable[[Scene], Simulator]


def engine(name: str, timestep: float = 0.001, **solver: Any) -> Factory:
    if name == "mujoco":
        from sim.mujoco.adapter import MujocoSimulator, Solver

        return lambda scene: MujocoSimulator(replace(scene, timestep=timestep), Solver(**solver))
    from sim.gazebo.adapter import GazeboSimulator

    return lambda scene: GazeboSimulator(replace(scene, timestep=timestep))


def measure(make: Factory, arm: Arm, params: ServoParams) -> dict[str, Any]:
    tracking = tracking_test(make, arm, params)
    drop = drop_test(make, params)
    pick = pick_tests(make, arm, params)
    return {
        "rms_tool_error_mm": tracking["rms_tool_error_mm"],
        "energy_J": tracking["energy_J"],
        "drop_penetration_mm": drop["max_penetration_mm"],
        "pick_successes": pick["successes"],
        "pick_trials": PICK_TRIALS,
    }


def friction_sweep(make: Factory, arm: Arm, params: ServoParams) -> dict[str, int]:
    """Pick-and-place with the same trials, the object's friction forced to each value."""
    wins = {}
    for friction in FRICTIONS:
        rng = np.random.default_rng(1)
        count = 0
        for _ in range(FRICTION_TRIALS):
            trial = replace(sample_trial(rng), friction=friction)
            count += (
                execute(arm, params, trial, sim=_fresh(make, trial, params)).outcome == "success"
            )
        wins[str(friction)] = count
    return wins


def _fresh(make: Factory, trial: Any, params: ServoParams) -> Simulator:
    from labs.pick_place import make_scene, vary

    return make(make_scene(trial, vary(params, trial)))


def study(name: str) -> dict[str, Any]:
    arm, params = load_arm(), servo_params(load_spec("current"))
    out: dict[str, Any] = {"timestep_ms": {}}
    for step in TIMESTEPS_MS:
        out["timestep_ms"][str(step)] = measure(engine(name, step / 1000), arm, params)
        print(name, "timestep", step, out["timestep_ms"][str(step)], flush=True)
    out["friction_successes"] = friction_sweep(engine(name), arm, params)
    out["friction_trials"] = FRICTION_TRIALS
    print(name, "friction", out["friction_successes"], flush=True)
    if name == "mujoco":
        out["solver"] = {}
        for integrator in ("implicitfast", "euler", "rk4"):
            for cone in ("elliptic", "pyramidal"):
                make = engine(name, integrator=integrator, cone=cone)
                out["solver"][f"{integrator}, {cone}"] = measure(make, arm, params)
        out["contact_time_ms"] = {}
        for value in CONTACT_TIMES_MS:
            make = engine(name, contact_time=value / 1000)
            out["contact_time_ms"][str(value)] = measure(make, arm, params)
        print(name, "solver", out["solver"], "contact", out["contact_time_ms"], flush=True)
    return out


def gazebo_study() -> dict[str, Any] | None:
    """Run the Gazebo half under the system Python, if ROS is there."""
    if not Path(ROS_SETUP).is_file():
        return None
    with tempfile.TemporaryDirectory() as folder:
        output = Path(folder) / "gazebo.json"
        command = (
            f"source {ROS_SETUP} && PYTHONPATH={ROOT}:$PYTHONPATH "
            f"/usr/bin/python3 -m labs.lab06_sensitivity --gazebo {output}"
        )
        environment = {k: v for k, v in os.environ.items() if k != "VIRTUAL_ENV"}
        environment["PATH"] = "/usr/bin:/bin"
        subprocess.run(["bash", "-c", command], cwd=ROOT, env=environment, check=True)
        data: dict[str, Any] = json.loads(output.read_text())
        return data


def main() -> None:
    if "--gazebo" in sys.argv:
        Path(sys.argv[-1]).write_text(json.dumps(study("gazebo")))
        return
    engines = {"mujoco": study("mujoco")}
    gazebo = gazebo_study()
    if gazebo:
        engines["gazebo"] = gazebo
    write_result(
        "lab06_sensitivity",
        {**provenance("simulated", 0, ("mujoco", "numpy")), "engines": engines},
    )


if __name__ == "__main__":
    main()
