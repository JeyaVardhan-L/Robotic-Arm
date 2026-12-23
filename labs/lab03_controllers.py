"""Lab 3. What would better control buy, and what can a hobby servo actually run?

The same path is followed by three torque controllers on ideal torque sources
with the servos' torque-speed limits, and by two position-command strategies on
the hobby servo model. Each is run empty and with a payload that the controller
does not know about. MuJoCo.

    python -m labs.lab03_controllers
"""

from typing import Any

import numpy as np

from armkit import load_arm
from armkit.control import Pid, computed_torque, gains_for, gravity_offset
from armkit.dynamics import gravity_torque, mass_matrix
from armkit.kinematics import position_and_approach
from armkit.model import Arm, Array
from labs.common import provenance, write_result
from labs.paths import reference_path
from labs.plots import RAMP, figure, save
from labs.replay import Recorder
from robot.spec import load_spec
from sim.base import Scene
from sim.mujoco import MujocoSimulator
from sim.rollout import Controller, Log, run
from sim.servo import ServoBank, ServoParams, servo_params

SEED = 0
CONTROL_PERIOD_S = 0.005
PAYLOADS_KG = (0.0, 0.05)
NATURAL_FREQUENCY = 25.0
#: Name, and whether it could run on a servo that only takes position commands.
CONTROLLERS = {
    "servo: position commands": True,
    "servo: position commands with gravity offset": True,
    "torque: PID": False,
    "torque: PID with gravity compensation": False,
    "torque: computed torque": False,
}


def limited(torque: Array, qd: Array, params: ServoParams) -> Array:
    """The servos' torque-speed line, applied to an ideal torque source."""
    fraction = np.clip(qd / params.no_load_speed, -1.0, 1.0)
    highest = params.stall_torque * np.minimum(1.0 - fraction, 1.0)
    lowest = -params.stall_torque * np.minimum(1.0 + fraction, 1.0)
    return np.asarray(np.clip(torque, lowest, highest))


def make_controller(
    name: str, arm: Arm, params: ServoParams, timestep: float
) -> tuple[Controller, list[Array]]:
    """The controller, and a one-element list holding the latest reference pose."""
    path = reference_path(arm)
    start = path.sample(0.0)[0]
    reference = [start]
    held = [np.zeros(5), -1.0]  # torque and the time it was computed

    if name.startswith("servo"):
        bank = ServoBank(params, start)

        def servo(t: float, q: Array, qd: Array) -> Array:
            reference[0] = path.sample(t)[0]
            command = reference[0]
            if name.endswith("gravity offset"):
                command = gravity_offset(arm, command, params.stiffness)
            bank.command(command)
            return bank.torque(q, qd, timestep)

        return servo, reference

    inertia = np.diag(mass_matrix(arm, arm.home)) + params.armature
    pid = Pid(gains_for(inertia, NATURAL_FREQUENCY), params.stall_torque)

    def torque_controller(t: float, q: Array, qd: Array) -> Array:
        wanted, wanted_qd, wanted_qdd = path.sample(t)
        reference[0] = wanted
        if t - held[1] >= CONTROL_PERIOD_S - 1e-9:  # type: ignore[operator]
            held[1] = t
            if name == "torque: computed torque":
                held[0] = computed_torque(
                    arm, q, qd, wanted, wanted_qd, wanted_qdd, params.armature, NATURAL_FREQUENCY
                )
            else:
                feedforward = gravity_torque(arm, q) if "gravity" in name else None
                held[0] = pid.torque(
                    q, qd, wanted, wanted_qd, CONTROL_PERIOD_S, feedforward=feedforward
                )
        return limited(np.asarray(held[0]), qd, params)

    return torque_controller, reference


def trial(arm: Arm, params: ServoParams, name: str, payload: float) -> tuple[Log, dict[str, Any]]:
    path = reference_path(arm)
    sim = MujocoSimulator(Scene(payload=payload, armature=tuple(params.armature), floor=False))
    sim.reset(path.sample(0.0)[0])
    controller, reference = make_controller(name, arm, params, sim.scene.timestep)
    recorder = Recorder(sim, command=lambda: reference[0]) if payload == 0 else None
    log = run(
        sim,
        controller,
        path.duration,
        every=5,
        command=lambda: reference[0],
        observer=recorder,
    )
    if recorder is not None:
        recorder.save(f"lab03_{list(CONTROLLERS).index(name)}", controller=name)
    error = log.q - log.command
    tool = np.array(
        [
            np.linalg.norm(position_and_approach(arm, q)[0] - position_and_approach(arm, c)[0])
            for q, c in zip(log.q, log.command, strict=True)
        ]
    )
    return log, {
        "controller": name,
        "runs_on_hobby_servo": CONTROLLERS[name],
        "payload_kg": payload,
        "rms_joint_error_deg": float(np.degrees(np.sqrt((error**2).mean()))),
        "rms_tool_error_mm": float(np.sqrt((tool**2).mean()) * 1000),
        "max_tool_error_mm": float(tool.max() * 1000),
    }


def main() -> None:
    arm = load_arm()
    params = servo_params(load_spec("current"))
    rows, logs = [], {}
    for name in CONTROLLERS:
        for payload in PAYLOADS_KG:
            log, row = trial(arm, params, name, payload)
            rows.append(row)
            logs[name, payload] = log

    fig, (ax,) = figure(width=8.0, height=4.0)
    y = np.arange(len(CONTROLLERS))
    for i, (payload, shade) in enumerate(zip(PAYLOADS_KG, (RAMP[0], RAMP[2]), strict=True)):
        values = [r["rms_tool_error_mm"] for r in rows if r["payload_kg"] == payload]
        label = "no payload" if payload == 0 else f"{payload * 1000:.0f} g unknown payload"
        bars = ax.barh(y + (i - 0.5) * 0.38, values, 0.36, color=shade, label=label)
        ax.bar_label(bars, fmt="%.1f", padding=3, fontsize=8)
    ax.set_yticks(y, [n.replace("with gravity", "with\ngravity") for n in CONTROLLERS])
    ax.invert_yaxis()
    ax.set_xlabel("RMS tool position error over the path (mm)")
    ax.grid(axis="y", visible=False)
    ax.legend()
    save(fig, "lab03_controllers")

    write_result(
        "lab03_controllers",
        {
            **provenance("simulated", SEED, ("mujoco", "numpy")),
            "control_period_s": CONTROL_PERIOD_S,
            "natural_frequency_rad_s": NATURAL_FREQUENCY,
            "rows": rows,
        },
    )
    for r in rows:
        print(f"{r['controller']:48s} {r['payload_kg']:.2f} rms {r['rms_tool_error_mm']:6.2f}"
              f" max {r['max_tool_error_mm']:6.2f}")  # fmt: skip


if __name__ == "__main__":
    main()
