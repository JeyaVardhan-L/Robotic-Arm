"""Short MP4 clips of a MuJoCo simulation."""

import os
import subprocess
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco
import numpy as np
from PIL import Image

from labs.common import RESULTS
from sim.mujoco import MujocoSimulator

CLIPS = RESULTS / "clips"
FPS = 25
WIDTH, HEIGHT = 640, 480


class Recorder:
    """An observer for `sim.rollout.run` that keeps one frame every 1/FPS seconds."""

    def __init__(
        self,
        sim: MujocoSimulator,
        lookat: tuple[float, float, float] = (0.08, 0.0, 0.10),
        distance: float = 0.65,
        azimuth: float = 125.0,
        elevation: float = -22.0,
    ) -> None:
        sim.model.vis.global_.offwidth, sim.model.vis.global_.offheight = WIDTH, HEIGHT
        sim.model.vis.headlight.ambient = [0.55, 0.55, 0.55]
        sim.model.vis.headlight.diffuse = [0.35, 0.35, 0.35]
        self.renderer = mujoco.Renderer(sim.model, HEIGHT, WIDTH)
        self.camera = mujoco.MjvCamera()
        self.camera.lookat[:] = lookat
        self.camera.distance, self.camera.azimuth, self.camera.elevation = (
            distance,
            azimuth,
            elevation,
        )
        self.option = mujoco.MjvOption()
        self.option.geomgroup[3] = 0
        self.option.sitegroup[:] = 0
        self.frames: list[np.ndarray] = []
        self._next = 0.0

    def __call__(self, sim: MujocoSimulator) -> None:
        if sim.time + 1e-9 < self._next:
            return
        self._next += 1 / FPS
        self.renderer.update_scene(sim.data, self.camera, self.option)
        self.frames.append(self.renderer.render().copy())

    def save(self, name: str) -> Path:
        CLIPS.mkdir(parents=True, exist_ok=True)
        path = CLIPS / f"{name}.mp4"
        ffmpeg = [
            "ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
            "-s", f"{WIDTH}x{HEIGHT}", "-r", str(FPS), "-i", "-", "-an",
            "-c:v", "libx264", "-preset", "slow", "-crf", "28", "-pix_fmt", "yuv420p",
            "-movflags", "+faststart", str(path),
        ]  # fmt: skip
        subprocess.run(ffmpeg, input=b"".join(f.tobytes() for f in self.frames), check=True)
        # A still from the middle, shown before the clip is played.
        Image.fromarray(self.frames[len(self.frames) // 2]).save(path.with_suffix(".jpg"))
        return path
