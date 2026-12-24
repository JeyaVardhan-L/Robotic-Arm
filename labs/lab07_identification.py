"""Lab 7: recover servo parameters from a noisy log of commands and joint angles.

The "real" servos are simulated with parameters the fit is not told. It sees only
what a logger on the arm could: the commands sent and potentiometer-like angle
readings. This shows the method works on a known answer; it has not been run on
the physical arm.
"""

import multiprocessing
from dataclasses import replace
from multiprocessing.pool import Pool

import numpy as np

from armkit.model import load_arm
from labs.common import provenance, write_result
from labs.plots import RAMP, figure, save
from robot.spec import load_spec
from sim.base import Array, Scene
from sim.mujoco import MujocoSimulator
from sim.servo import FRAME_S, ServoBank, ServoParams, servo_params

SEED = 0
JOINTS = (1, 2, 4)  # shoulder, elbow, wrist pitch
NAMES = ("shoulder", "elbow", "wrist_pitch")
PARAMS = ("stiffness", "damping", "deadband", "backlash")
NOISE_DEG = 0.3
SWEEP_DEG = 30.0
STARTS = 4
LOG_S = 0.01  # the logger samples at 100 Hz
BASE = np.radians([0.0, 90.0, -90.0, 0.0, -30.0])


def commands(seed: int, seconds: float = 12.0) -> Array:
    """One command per servo frame: steps of mixed size on a wide slow sweep.

    The sweep changes the gravity load, which separates stiffness (droop grows
    with load) from play and deadband (which do not). Steps show damping.
    """
    rng = np.random.default_rng(seed)
    frames = round(seconds / FRAME_S)
    out = np.tile(BASE, (frames, 1))
    for joint in JOINTS:
        offset = np.zeros(frames)
        t = 0
        while t < frames:
            length = int(rng.integers(12, 40))
            size = rng.choice([1.0, 2.0, 5.0, 15.0])
            offset[t : t + length] = rng.choice([-1.0, 1.0]) * np.radians(size)
            t += length
        phase = 2 * np.pi * rng.uniform()
        sweep = np.radians(SWEEP_DEG) * np.sin(
            2 * np.pi * 0.17 * (joint + 1) / 2 * np.arange(frames) * FRAME_S + phase
        )
        out[:, joint] += offset + sweep
    return out


def response(params: ServoParams, sent: Array) -> Array:
    """Joint angles every LOG_S when the servos are sent `sent`."""
    sim = MujocoSimulator(Scene(armature=tuple(params.armature), floor=False))
    sim.reset(sent[0])
    bank = ServoBank(params, sent[0])
    steps = round(FRAME_S / sim.scene.timestep)
    every = round(LOG_S / sim.scene.timestep)
    seen = []
    for command in sent:
        bank.command(command)
        for i in range(steps):
            sim.step(bank.torque(sim.positions(), sim.velocities(), sim.scene.timestep))
            if (i + 1) % every == 0:
                seen.append(sim.positions())
    return np.array(seen)


def scaled(params: ServoParams, factors: Array) -> ServoParams:
    """`factors` has one row per fitted joint and one column per parameter."""
    values = {}
    for column, name in enumerate(PARAMS):
        array = getattr(params, name).copy()
        array[list(JOINTS)] *= factors[:, column]
        values[name] = array
    return replace(params, **values)


def residual(job: tuple[ServoParams, Array, Array, Array]) -> Array:
    """Model minus log, for scale factors exp(x). One job per parallel worker."""
    params, sent, measured, x = job
    model = response(scaled(params, np.exp(x).reshape(len(JOINTS), len(PARAMS))), sent)
    return np.asarray((model - measured)[:, list(JOINTS)].ravel())


def fit(
    pool: Pool, params: ServoParams, sent: Array, measured: Array, start: Array
) -> tuple[Array, list[float]]:
    """Levenberg-Marquardt on the logarithm of each scale factor, from `start`."""

    def evaluate(points: list[Array]) -> list[Array]:
        return pool.map(residual, [(params, sent, measured, p) for p in points])

    def rms(r: Array) -> float:
        return float(np.degrees(np.sqrt((r**2).mean())))

    x = start
    r = evaluate([x])[0]
    cost, damping = float(r @ r), 1e-2
    history = [rms(r)]
    delta = 0.10  # a wide difference step: deadband and play are not smooth
    for _ in range(40):
        steps = np.eye(len(x)) * delta
        values = evaluate([x + s for s in steps] + [x - s for s in steps])
        jacobian = np.column_stack(
            [(values[i] - values[len(x) + i]) / (2 * delta) for i in range(len(x))]
        )
        gradient, normal = jacobian.T @ r, jacobian.T @ jacobian
        # Try several dampings at once and keep the best.
        dampings = [damping * factor for factor in (0.1, 1.0, 10.0, 100.0)]
        trials = [
            np.clip(
                x + np.linalg.solve(normal + d * np.diag(np.diag(normal) + 1e-9), -gradient),
                np.log(0.3),
                np.log(3.0),
            )
            for d in dampings
        ]
        outcomes = evaluate(trials)
        best = min(range(len(trials)), key=lambda i: float(outcomes[i] @ outcomes[i]))
        if float(outcomes[best] @ outcomes[best]) < cost * (1 - 1e-4):
            x, r, damping = trials[best], outcomes[best], dampings[best]
            cost = float(r @ r)
            history.append(rms(r))
        elif delta > 0.01:
            delta, damping = delta / 2, 1e-2  # look again on a finer scale
        else:
            break
    return x, history


def main() -> None:
    load_arm()
    nominal = servo_params(load_spec("current"))
    rng = np.random.default_rng(SEED)
    truth = rng.uniform(0.6, 1.6, (len(JOINTS), len(PARAMS)))
    hidden = scaled(nominal, truth)

    def logged(seed: int) -> tuple[Array, Array]:
        sent = commands(seed)
        angles = response(hidden, sent)
        return sent, angles + rng.normal(0.0, np.radians(NOISE_DEG), angles.shape)

    sent, measured = logged(1)
    starts = [np.zeros(len(JOINTS) * len(PARAMS))]
    starts += [rng.uniform(-0.3, 0.3, len(starts[0])) for _ in range(STARTS - 1)]
    with multiprocessing.get_context("spawn").Pool() as pool:
        fits = [fit(pool, nominal, sent, measured, start) for start in starts]
    # The best fit to the log; the truth is not used to choose.
    x, history = min(fits, key=lambda f: f[1][-1])
    found = np.exp(x).reshape(len(JOINTS), len(PARAMS))
    # A different motion, not used in the fit.
    check_sent, check_measured = logged(2)

    def rms(params: ServoParams) -> float:
        error = (response(params, check_sent) - check_measured)[:, list(JOINTS)]
        return float(np.degrees(np.sqrt((error**2).mean())))

    recovered = {
        name: {
            parameter: {
                "true_factor": float(truth[i, j]),
                "found_factor": float(found[i, j]),
                "error_percent": float(abs(found[i, j] / truth[i, j] - 1) * 100),
            }
            for j, parameter in enumerate(PARAMS)
        }
        for i, name in enumerate(NAMES)
    }

    # Play and deadband both leave the joint short of its command, so also report
    # the two together: the angle lost, deadband + backlash / 2.
    def lost(params: ServoParams) -> Array:
        total = params.deadband + params.backlash / 2
        return np.asarray(np.degrees(total[list(JOINTS)]))

    true_lost, found_lost = lost(hidden), lost(scaled(nominal, found))
    lost_motion = {
        name: {
            "true_deg": float(true_lost[i]),
            "found_deg": float(found_lost[i]),
            "error_percent": float(abs(found_lost[i] / true_lost[i] - 1) * 100),
        }
        for i, name in enumerate(NAMES)
    }
    result = {
        **provenance("simulated", SEED, ("mujoco", "numpy")),
        "noise_deg": NOISE_DEG,
        "fit_rms_deg": history,
        "final_rms_deg_by_start": [f[1][-1] for f in fits],
        "held_out_rms_deg": {"nominal": rms(nominal), "fitted": rms(scaled(nominal, found))},
        "noise_floor_deg": NOISE_DEG,
        "recovered": recovered,
        "lost_motion": lost_motion,
    }
    write_result("lab07_identification", result)

    fig, axes = figure(rows=3, cols=1, width=7.5, height=6.0)
    time = np.arange(len(check_measured)) * LOG_S
    before, after = response(nominal, check_sent), response(scaled(nominal, found), check_sent)
    for ax, joint, name in zip(axes, JOINTS, NAMES, strict=True):
        ax.plot(time, np.degrees(check_measured[:, joint]), color=RAMP[0], label="logged")
        ax.plot(time, np.degrees(before[:, joint]), color=RAMP[1], ls="--", label="assumed values")
        ax.plot(time, np.degrees(after[:, joint]), color=RAMP[2], lw=1.0, label="fitted")
        ax.set_ylabel(f"{name.replace('_', ' ')} (deg)")
    axes[0].legend(fontsize=9, ncols=3)
    axes[2].set_xlabel("time (s)")
    save(fig, "lab07_identification")
    print(result["held_out_rms_deg"])
    for name, values in recovered.items():
        print(name, {k: round(v["error_percent"], 1) for k, v in values.items()})
    print("starts", [round(f[1][-1], 3) for f in fits])
    print("lost motion", {k: round(v["error_percent"], 1) for k, v in lost_motion.items()})


if __name__ == "__main__":
    main()
