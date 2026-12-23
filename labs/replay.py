"""Record a simulation as joint angles over time, for the website to play back.

The browser draws the arm itself, so a replay is only numbers: the joints, the
finger opening, any object and the commanded pose.
"""

import json
from collections.abc import Callable
from pathlib import Path
from typing import Any

import numpy as np

from labs.common import RESULTS
from sim.base import Array, Simulator

REPLAYS = RESULTS / "replays"
FPS = 30


def _rounded(values: Array, places: int = 4) -> list[float]:
    return [round(float(v), places) for v in values]


class Recorder:
    """An observer for `sim.rollout.run` that keeps one sample every 1/FPS seconds."""

    def __init__(self, sim: Simulator, command: Callable[[], Array] | None = None) -> None:
        self.command = command
        self.q: list[list[float]] = []
        self.opening: list[float] = []
        self.commanded: list[list[float]] = []
        self.objects: list[list[float]] = []
        self._next = sim.time

    def __call__(self, sim: Simulator) -> None:
        if sim.time + 1e-9 < self._next:
            return
        self._next += 1 / FPS
        self.q.append(_rounded(sim.positions()))
        self.opening.append(round(float(sim.finger_opening()), 4))
        if self.command is not None:
            self.commanded.append(_rounded(np.asarray(self.command())))
        if sim.scene.objects:
            position, up = sim.object_pose()
            self.objects.append(_rounded(np.concatenate([position, up])))

    def save(self, name: str, **details: Any) -> Path:
        REPLAYS.mkdir(parents=True, exist_ok=True)
        path = REPLAYS / f"{name}.json"
        data: dict[str, Any] = {"label": "simulated", "fps": FPS, **details}
        data |= {"q": self.q, "opening": self.opening}
        if self.commanded:
            data["commanded"] = self.commanded
        if self.objects:
            data["object"] = self.objects
        path.write_text(json.dumps(data, separators=(",", ":")) + "\n")
        return path
