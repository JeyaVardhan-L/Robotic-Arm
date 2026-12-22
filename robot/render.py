"""Draw the generated model with MuJoCo, for the website and for checking by eye."""

import os
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco
import numpy as np
from PIL import Image

from robot.generate import OUT
from robot.model import build_model
from robot.spec import load_spec

PATH = Path(__file__).resolve().parents[1] / "site" / "src" / "assets" / "arm.png"
WIDTH, HEIGHT = 1600, 1000
#: The arm fills only the middle of the frame.
CROP = (400, 140, 1140, 900)

SCENE = f"""
<mujoco>
  <visual>
    <global offwidth="{WIDTH}" offheight="{HEIGHT}"/>
    <headlight ambient="0.55 0.55 0.55" diffuse="0.35 0.35 0.35" specular="0.1 0.1 0.1"/>
    <quality offsamples="8"/>
  </visual>
</mujoco>
"""


def render(pose: tuple[float, ...]) -> Image.Image:
    spec = mujoco.MjSpec.from_file(str(OUT / "arm.xml"))
    scene = mujoco.MjSpec.from_string(SCENE)
    spec.visual = scene.visual
    spec.add_texture(
        name="sky", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
        builtin=mujoco.mjtBuiltin.mjBUILTIN_FLAT, rgb1=[1, 1, 1], rgb2=[1, 1, 1], width=8, height=8,
    )  # fmt: skip
    spec.worldbody.add_light(pos=[0.3, -0.5, 0.9], dir=[-0.2, 0.4, -0.8], diffuse=[0.3] * 3)
    model = spec.compile()
    data = mujoco.MjData(model)
    data.qpos[: len(pose)] = pose
    data.qpos[len(pose) : len(pose) + 2] = 0.014
    mujoco.mj_forward(model, data)

    camera = mujoco.MjvCamera()
    camera.lookat[:] = [0.07, 0.0, 0.128]
    camera.distance, camera.azimuth, camera.elevation = 0.43, 118.0, -16.0
    option = mujoco.MjvOption()
    option.geomgroup[3] = 0
    option.sitegroup[:] = 0
    renderer = mujoco.Renderer(model, HEIGHT, WIDTH)
    renderer.update_scene(data, camera, option)
    pixels = renderer.render().copy()
    renderer.close()
    return Image.fromarray(np.asarray(pixels)).crop(CROP)


def main() -> None:
    PATH.parent.mkdir(parents=True, exist_ok=True)
    render(build_model(load_spec("current")).home).save(PATH, optimize=True)
    print(f"wrote {PATH.name}")


if __name__ == "__main__":
    main()
