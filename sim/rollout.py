"""Drive a simulator for a while and record what happened."""

from collections.abc import Callable
from dataclasses import dataclass

import numpy as np

from sim.base import Array, Simulator
from sim.servo import ServoBank


@dataclass(frozen=True)
class Log:
    time: Array
    q: Array
    qd: Array
    torque: Array
    command: Array


#: Returns joint torques from (time, q, qd).
Controller = Callable[[float, Array, Array], Array]
Observer = Callable[[Simulator], None]


def run(
    sim: Simulator,
    controller: Controller,
    duration: float,
    *,
    grip_force: float = 0.0,
    every: int = 1,
    command: Callable[[], Array] | None = None,
    observer: Observer | None = None,
) -> Log:
    """Step `sim` under `controller`, keeping every `every`-th sample."""
    steps = round(duration / sim.scene.timestep)
    rows: list[tuple[float, Array, Array, Array, Array]] = []
    start = sim.time
    for i in range(steps):
        t = sim.time - start
        q, qd = sim.positions(), sim.velocities()
        torque = controller(t, q, qd)
        if i % every == 0:
            wanted = command() if command is not None else q
            rows.append((t, q, qd, torque, np.array(wanted)))
        sim.step(torque, grip_force)
        if observer is not None:
            observer(sim)
    time, q_log, qd_log, torque_log, command_log = zip(*rows, strict=True)
    return Log(
        np.array(time),
        np.array(q_log),
        np.array(qd_log),
        np.array(torque_log),
        np.array(command_log),
    )


def servo_controller(
    bank: ServoBank, target: Callable[[float], Array], timestep: float
) -> Controller:
    """Position servos following `target(t)`."""

    def controller(t: float, q: Array, qd: Array) -> Array:
        bank.command(target(t))
        return bank.torque(q, qd, timestep)

    return controller
