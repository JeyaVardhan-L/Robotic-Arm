"""Lab 2. How much can it hold, and how much does a rubber band help?

Payload: the servos are asked to hold demanding poses with a growing point mass
at the grasp point. Spring: the shoulder band is sized from the calculated
gravity torque and the best one is then simulated. MuJoCo.

    python -m labs.lab02_payload_and_spring
"""

from typing import Any

import numpy as np

from armkit import load_arm
from armkit.dynamics import gravity_torque
from armkit.kinematics import position_and_approach
from armkit.model import Arm, Array
from labs.common import provenance, write_result
from labs.plots import RAMP, figure, save
from labs.replay import Recorder
from robot.spec import load_spec
from sim.base import Scene
from sim.mujoco import MujocoSimulator
from sim.rollout import run, servo_controller
from sim.servo import ServoBank, ServoParams, servo_params
from sim.spring import RubberBand

SEED = 0
PAYLOADS_KG = tuple(round(0.02 * i, 2) for i in range(13))
#: A joint counts as holding if it settles within this of its command.
HOLD_LIMIT_DEG = 5.0
HOLD_SECONDS = 1.5
SHOULDER = 1
#: Poses that load one joint or another heavily, degrees.
POSES_DEG = {
    "stretched forward": (0.0, 5.0, 0.0, 0.0, 0.0),
    "wrist bent sideways": (0.0, 30.0, -30.0, 90.0, 85.0),
    "raised and reaching": (0.0, 45.0, -20.0, 0.0, 20.0),
}
STIFFNESS_N_M = tuple(range(20, 401, 10))
#: A band has a natural length; zero would be an ideal spring, not a rubber band.
FREE_LENGTH_M = tuple(np.round(np.arange(0.02, 0.081, 0.005), 3).tolist())
STATIC_SAMPLES = 1500


def hold(
    arm: Arm,
    params: ServoParams,
    pose: Array,
    payload: float,
    band: RubberBand | None = None,
    record: str | None = None,
) -> dict[str, Any]:
    """Command `pose` from that pose and see where the arm ends up."""
    sim = MujocoSimulator(Scene(payload=payload, armature=tuple(params.armature), floor=False))
    sim.reset(pose)
    servo = servo_controller(ServoBank(params, pose), lambda t: pose, sim.scene.timestep)
    motor_torque: list[float] = []

    def controller(t: float, q: Array, qd: Array) -> Array:
        torque = servo(t, q, qd)
        motor_torque.append(float(torque[SHOULDER]))
        if band is not None:
            torque = torque.copy()
            torque[SHOULDER] += band.torque(float(q[SHOULDER]))
        return torque

    recorder = Recorder(sim, command=lambda: pose) if record else None
    log = run(sim, controller, HOLD_SECONDS, observer=recorder)
    if recorder is not None and record is not None:
        recorder.save(record, payload_kg=payload, band=band is not None)
    error = np.degrees(np.abs(log.q[-1] - pose))
    wanted = position_and_approach(arm, pose)[0]
    reached = position_and_approach(arm, log.q[-1])[0]
    tail = motor_torque[-200:]
    return {
        "max_joint_error_deg": float(error.max()),
        "worst_joint": arm.names[int(error.argmax())],
        "tool_sag_mm": float(np.linalg.norm(reached - wanted) * 1000),
        "shoulder_torque_fraction": float(np.abs(tail).mean() / params.stall_torque[SHOULDER]),
    }


def payload_study(arm: Arm, params: ServoParams) -> dict[str, Any]:
    out: dict[str, Any] = {}
    for name, degrees in POSES_DEG.items():
        pose = np.radians(degrees)
        rows = [{"payload_kg": m, **hold(arm, params, pose, m)} for m in PAYLOADS_KG]
        holding = [r["max_joint_error_deg"] <= HOLD_LIMIT_DEG for r in rows]
        first_failure = holding.index(False) if False in holding else len(rows)
        out[name] = {
            "rows": rows,
            "largest_payload_held_kg": PAYLOADS_KG[first_failure - 1] if first_failure else None,
            "first_joint_to_give": rows[first_failure]["worst_joint"]
            if first_failure < len(rows)
            else None,
        }
    return out


def worst_motor_torque(gravity: Array, elevation: Array, band: RubberBand | None) -> float:
    support = 0.0 if band is None else np.array([band.torque(float(e)) for e in elevation])
    return float(np.abs(gravity - support).max())


def size_band(arm: Arm) -> tuple[RubberBand, dict[str, Any]]:
    """The band that gives the smallest worst-case shoulder torque over random poses."""
    rng = np.random.default_rng(SEED)
    poses = rng.uniform(arm.lower, arm.upper, (STATIC_SAMPLES, 5))
    stretched = np.radians(POSES_DEG["stretched forward"])
    poses = np.vstack([stretched, poses])
    elevation = poses[:, SHOULDER]
    gravity = {
        m: np.array([gravity_torque(arm.with_payload(m) if m else arm, q)[SHOULDER] for q in poses])
        for m in (0.0, 0.05)
    }

    def score(band: RubberBand | None) -> float:
        return max(worst_motor_torque(g, elevation, band) for g in gravity.values())

    best = min(
        (RubberBand(float(k), float(length)) for k in STIFFNESS_N_M for length in FREE_LENGTH_M),
        key=lambda band: (round(score(band), 4), band.stiffness),
    )
    stall = float(arm.effort[SHOULDER])
    summary = {
        "stiffness_n_per_m": best.stiffness,
        "free_length_m": best.free_length,
        "post_height_m": best.post_height,
        "attach_m": best.attach,
        "max_tension_n": max(best.tension(float(e)) for e in elevation),
        "worst_static_fraction_without": {
            f"{int(m * 1000)} g": worst_motor_torque(g, elevation, None) / stall
            for m, g in gravity.items()
        },
        "worst_static_fraction_with": {
            f"{int(m * 1000)} g": worst_motor_torque(g, elevation, best) / stall
            for m, g in gravity.items()
        },
    }
    return best, summary


def main() -> None:
    arm = load_arm()
    params = servo_params(load_spec("current"))
    payload = payload_study(arm, params)
    band, spring = size_band(arm)

    pose = np.radians(POSES_DEG["stretched forward"])
    spring["simulated_hold_stretched"] = {
        f"{int(m * 1000)} g": {
            "without": hold(arm, params, pose, m),
            "with": hold(arm, params, pose, m, band),
        }
        for m in (0.0, 0.05, 0.1)
    }
    hold(arm, params, pose, 0.0, record="lab02_hold")
    hold(arm, params, pose, 0.2, record="lab02_overload")

    fig, (ax,) = figure(width=7.5, height=4.0)
    styles = zip(payload.items(), RAMP, ("o", "s", "^"), strict=True)
    for (name, study), shade, marker in styles:
        ax.plot(
            [1000 * r["payload_kg"] for r in study["rows"]],
            [r["max_joint_error_deg"] for r in study["rows"]],
            color=shade,
            marker=marker,
            label=name,
        )
    ax.axhline(HOLD_LIMIT_DEG, color="#3ba587", linewidth=1.5, label="holding limit")
    ax.set_xlabel("payload (g)")
    ax.set_ylabel("largest joint error after settling (deg)")
    ax.set_yscale("log")
    ax.set_yticks([2, 5, 10, 20, 50], ["2", "5", "10", "20", "50"])
    ax.minorticks_off()
    ax.legend()
    save(fig, "lab02_payload")

    fig, (ax,) = figure(width=7.5, height=3.8)
    elevation = np.radians(np.linspace(0, 180, 181))
    straight = [gravity_torque(arm, np.array([0.0, e, 0.0, 0.0, 0.0]))[SHOULDER] for e in elevation]
    support = [band.torque(float(e)) for e in elevation]
    degrees = np.degrees(elevation)
    ax.plot(degrees, straight, color=RAMP[2], label="needed to hold the straight arm")
    ax.plot(degrees, support, color=RAMP[0], label="given by the band")
    ax.plot(degrees, np.subtract(straight, support), color="#3ba587", label="left for the servo")
    ax.set_xlabel("shoulder angle (deg)")
    ax.set_ylabel("torque (N m)")
    ax.legend()
    save(fig, "lab02_spring")

    write_result(
        "lab02_payload_and_spring",
        {
            **provenance("simulated", SEED, ("mujoco", "numpy")),
            "hold_limit_deg": HOLD_LIMIT_DEG,
            "payload": payload,
            "spring": spring,
        },
    )
    for name, study in payload.items():
        print(name, study["largest_payload_held_kg"], study["first_joint_to_give"])
        print("   err", [round(r["max_joint_error_deg"], 1) for r in study["rows"]])
    print({k: v for k, v in spring.items() if k != "simulated_hold_stretched"})
    for k, v in spring["simulated_hold_stretched"].items():
        print(k, v)


if __name__ == "__main__":
    main()
