"""Lab 1. How closely does a hobby servo follow what it is told?

Step response of each joint, then tracking of a multi-joint path, each with and
without the servo's deadband and backlash. Simulated in MuJoCo.

    python -m labs.lab01_step_and_tracking
"""

from typing import Any

import numpy as np

from armkit import load_arm
from armkit.kinematics import position_and_approach
from armkit.model import Arm, Array
from labs.common import provenance, write_result
from labs.paths import BASE_DEG, reference_path
from labs.plots import RAMP, figure, save
from labs.replay import Recorder
from robot.spec import load_spec
from sim.base import Scene
from sim.mujoco import MujocoSimulator
from sim.rollout import Log, run, servo_controller
from sim.servo import ServoBank, ServoParams, servo_params

SEED = 0  # nothing here is random; recorded for consistency
STEP_DEG = 20.0
STEP_SECONDS = 1.0


def step_metrics(log: Log, joint: int, start: float, goal: float) -> dict[str, float]:
    progress = (log.q[:, joint] - start) / (goal - start)
    reached = np.nonzero(progress >= 0.9)[0]
    first = np.nonzero(progress >= 0.1)[0]
    final = float(log.q[log.time > log.time[-1] - 0.1, joint].mean())
    return {
        "rise_time_s": float(log.time[reached[0]] - log.time[first[0]]) if len(reached) else -1.0,
        "overshoot_percent": float(max(progress.max() - 1.0, 0.0) * 100),
        "final_error_deg": float(np.degrees(final - goal)),
    }


def step_response(arm: Arm, params: ServoParams, joint: int) -> tuple[Log, float, float]:
    base = np.radians(BASE_DEG)
    goal = base.copy()
    goal[joint] += np.radians(STEP_DEG)
    sim = MujocoSimulator(Scene(armature=tuple(params.armature)))
    sim.reset(base)
    bank = ServoBank(params, base)
    # Let the arm settle under gravity before stepping.
    run(sim, servo_controller(bank, lambda t: base, sim.scene.timestep), 0.5)
    log = run(sim, servo_controller(bank, lambda t: goal, sim.scene.timestep), STEP_SECONDS)
    return log, float(log.q[0, joint]), float(goal[joint])


def tracking(
    arm: Arm, params: ServoParams, replay: str | None = None
) -> tuple[Log, dict[str, Any]]:
    path = reference_path(arm)
    duration = path.duration

    def target(t: float) -> Array:
        return path.sample(t)[0]

    sim = MujocoSimulator(Scene(armature=tuple(params.armature)))
    sim.reset(target(0.0))
    bank = ServoBank(params, target(0.0))
    run(sim, servo_controller(bank, lambda t: target(0.0), sim.scene.timestep), 0.5)
    wanted = [target(0.0)]
    recorder = Recorder(sim, command=lambda: wanted[0]) if replay else None

    def follow(t: float) -> Array:
        wanted[0] = target(t)
        return wanted[0]

    log = run(
        sim,
        servo_controller(bank, follow, sim.scene.timestep),
        duration,
        every=5,
        command=lambda: wanted[0],
        observer=recorder,
    )
    if recorder is not None and replay is not None:
        recorder.save(replay)

    error = log.q - log.command
    tool = np.array(
        [
            np.linalg.norm(position_and_approach(arm, q)[0] - position_and_approach(arm, c)[0])
            for q, c in zip(log.q, log.command, strict=True)
        ]
    )
    return log, {
        "duration_s": duration,
        "rms_joint_error_deg": [float(x) for x in np.degrees(np.sqrt((error**2).mean(axis=0)))],
        "max_joint_error_deg": [float(x) for x in np.degrees(np.abs(error).max(axis=0))],
        "rms_tool_error_mm": float(np.sqrt((tool**2).mean()) * 1000),
        "max_tool_error_mm": float(tool.max() * 1000),
    }


def main() -> None:
    arm = load_arm()
    params = servo_params(load_spec("current"))
    variants = {"ideal gears": params.ideal(), "with deadband and backlash": params}

    steps: dict[str, Any] = {}
    fig, axes = figure(rows=2, cols=3, width=9.0, height=5.0)
    for joint, name in enumerate(arm.names):
        steps[name] = {}
        for (label, variant), shade in zip(variants.items(), (RAMP[0], RAMP[2]), strict=True):
            log, start, goal = step_response(arm, variant, joint)
            steps[name][label] = step_metrics(log, joint, start, goal)
            axes[joint].plot(log.time, np.degrees(log.q[:, joint] - goal), color=shade, label=label)
        axes[joint].set_title(name.replace("_", " "))
        axes[joint].set_ylim(-STEP_DEG - 2, 6)
    axes[0].set_ylabel("error from command (deg)")
    axes[3].set_ylabel("error from command (deg)")
    axes[3].set_xlabel("time after step (s)")
    axes[5].axis("off")
    handles, labels = axes[0].get_legend_handles_labels()
    axes[5].legend(handles, labels, loc="center")
    save(fig, "lab01_step")

    paths = {}
    fig, axes = figure(rows=2, cols=1, width=7.5, height=5.0)
    for (label, variant), shade in zip(variants.items(), (RAMP[0], RAMP[2]), strict=True):
        replay = "lab01_tracking" if label == "with deadband and backlash" else None
        log, paths[label] = tracking(arm, variant, replay)
        error = np.degrees(log.q - log.command)
        axes[0].plot(log.time, error[:, 1], color=shade, label=label)
        axes[1].plot(log.time, error[:, 4], color=shade)
    axes[0].set_title("shoulder")
    axes[1].set_title("wrist pitch")
    axes[1].set_xlabel("time (s)")
    for ax in axes:
        ax.set_ylabel("tracking error (deg)")
    axes[0].legend()
    save(fig, "lab01_tracking")

    write_result(
        "lab01_step_and_tracking",
        {
            **provenance("simulated", SEED, ("mujoco", "numpy")),
            "step_deg": STEP_DEG,
            "step_response": steps,
            "tracking": paths,
        },
    )
    for name, values in steps.items():
        print(name, values)
    print(paths)


if __name__ == "__main__":
    main()
