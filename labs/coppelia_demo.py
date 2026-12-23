"""Watch one pick-and-place in the CoppeliaSim window.

python -m labs.coppelia_demo          # CoppeliaSim must be running

This is for looking at; the measurements are in lab 5.
"""

import numpy as np

from armkit.model import load_arm
from labs.pick_place import execute, make_scene, sample_trial, vary
from robot.spec import load_spec
from sim.coppelia.adapter import CoppeliaSimulator, connect
from sim.servo import servo_params

CAMERA = (np.array([0.52, -0.42, 0.34]), np.array([0.08, 0.0, 0.08]))  # eye, target


def aim_camera(sim: object) -> None:
    eye, target = CAMERA
    z = (target - eye) / np.linalg.norm(target - eye)
    x = np.cross([0.0, 0.0, 1.0], z)
    x /= np.linalg.norm(x)
    matrix = np.column_stack([x, np.cross(z, x), z, eye])
    camera = sim.getObject("/DefaultCamera")  # type: ignore[attr-defined]
    sim.setObjectMatrix(  # type: ignore[attr-defined]
        camera,
        [float(v) for v in matrix.ravel()],
        sim.handle_world,  # type: ignore[attr-defined]
    )


def main() -> None:
    arm, params = load_arm(), servo_params(load_spec("current"))
    trial = sample_trial(np.random.default_rng(0))
    client = connect()
    sim = CoppeliaSimulator(make_scene(trial, vary(params, trial)), client=client, display=True)
    aim_camera(client.require("sim"))
    outcome = execute(arm, params, trial, sim=sim)
    print(outcome.outcome)


if __name__ == "__main__":
    main()
