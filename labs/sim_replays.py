"""The same pick-and-place trials on three simulators, for watching side by side.

Each engine records the joint angles (the website draws the arm from them) and
renders frames with its own camera (the website plays them as video).

python -m labs.sim_replays mujoco WORK            # MUJOCO_GL=egl
python -m labs.sim_replays coppelia-bullet WORK   # CoppeliaSim running
/usr/bin/python3 -m labs.sim_replays gazebo WORK 0  # ROS sourced; one trial
                                                  # per process, or rendering hangs
python -m labs.sim_replays merge WORK             # replays and videos

The trials are lab 4's first ones: 0 works everywhere in lab 5, MuJoCo failed 4
and Gazebo failed 1. Lab 5 has the counts; these files are only recordings.
"""

import json
import math
import subprocess
import sys
from collections.abc import Callable
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

from armkit.model import load_arm
from labs.common import ROOT, provenance
from labs.pick_place import execute, make_scene, sample_trial, vary
from labs.replay import REPLAYS, Recorder
from robot.spec import load_spec
from sim.base import Scene, Simulator
from sim.servo import servo_params

TRIALS = (0, 1, 4)
ENGINES = ("mujoco", "gazebo", "coppelia-bullet")
FOOTAGE = ROOT / "site" / "public" / "footage"
WIDTH, HEIGHT, FILM_FPS = 640, 480, 15
EYE = np.array([0.46, -0.40, 0.32])
TARGET = np.array([0.08, 0.0, 0.07])
FOV_Y = math.radians(40.0)
FOV_X = 2 * math.atan(math.tan(FOV_Y / 2) * WIDTH / HEIGHT)

Image = NDArray[np.uint8]
#: Returns the current frame as an (HEIGHT, WIDTH, 3) array, or None.
Camera = Callable[[], Image | None]


def trial(number: int) -> Any:
    rng = np.random.default_rng(0)
    for _ in range(number):
        sample_trial(rng)
    return sample_trial(rng)


def mujoco_engine(scene: Scene) -> tuple[Simulator, Camera]:
    import mujoco

    from sim.mujoco import MujocoSimulator

    sim = MujocoSimulator(scene)
    sim.model.vis.global_.fovy = math.degrees(FOV_Y)
    sim.model.vis.global_.offwidth, sim.model.vis.global_.offheight = WIDTH, HEIGHT
    # Looks only: light the scene and colour things as in the other two engines.
    sim.model.vis.headlight.ambient[:] = 0.5
    sim.model.vis.headlight.diffuse[:] = 0.55
    for i in range(sim.model.ngeom):
        geom = sim.model.geom(i)
        if geom.name == "floor":
            geom.rgba[:] = (0.92, 0.92, 0.92, 1)
        elif sim.model.body(int(geom.bodyid[0])).name.startswith("object"):
            geom.rgba[:] = (0.75, 0.25, 0.07, 1)
    renderer = mujoco.Renderer(sim.model, HEIGHT, WIDTH)
    view = mujoco.MjvCamera()
    forward = TARGET - EYE
    view.lookat[:] = TARGET
    view.distance = float(np.linalg.norm(forward))
    view.azimuth = math.degrees(math.atan2(forward[1], forward[0]))
    view.elevation = math.degrees(math.asin(forward[2] / view.distance))

    def shoot() -> Image:
        renderer.update_scene(sim.data, view)
        return np.asarray(renderer.render())

    return sim, shoot


def coppelia_engine(scene: Scene) -> tuple[Simulator, Camera]:
    from sim.coppelia.adapter import CoppeliaSimulator, connect

    client = connect()
    sim = CoppeliaSimulator(scene, client=client, visuals=True)
    api = client.require("sim")
    sim.close()  # objects made while stopped survive the next start
    near, far = 0.02, 3.0
    sensor = api.createVisionSensor(
        1 | 2,  # handled explicitly, perspective
        [WIDTH, HEIGHT, 0, 0],
        [near, far, FOV_X, 0.01, 0.01, 0.01, 0.0, 0.0, 0.0, 0.0, 0.0],
    )
    z = (TARGET - EYE) / np.linalg.norm(TARGET - EYE)
    x = np.cross([0.0, 0.0, 1.0], z)
    x /= np.linalg.norm(x)
    matrix = np.column_stack([x, np.cross(z, x), z, EYE])
    api.setObjectMatrix(sensor, [float(v) for v in matrix.ravel()], api.handle_world)

    def shoot() -> Image:
        api.handleVisionSensor(sensor)
        data, _ = api.getVisionSensorImg(sensor)
        return np.frombuffer(data, np.uint8).reshape(HEIGHT, WIDTH, 3)[::-1]

    return sim, shoot


def _filmed_sdf(sdf: str) -> str:
    """Add meshes, a light and a camera to the physics-only Gazebo world."""
    import xml.etree.ElementTree as ET

    from sim.urdf import URDF, load

    root = ET.fromstring(sdf)
    world = root.find("world")
    assert world is not None

    def add(parent: ET.Element, xml: str) -> None:
        parent.append(ET.fromstring(xml))

    def visual(link: ET.Element, name: str, geometry: str, rgb: Any) -> None:
        colour = " ".join(f"{float(c):.3f}" for c in rgb) + " 1"
        add(
            link,
            f"<visual name='{name}'><geometry>{geometry}</geometry><material>"
            f"<ambient>{colour}</ambient><diffuse>{colour}</diffuse></material></visual>",
        )

    arm = load()
    for model in world.findall("model"):
        name = model.attrib["name"]
        for link in model.findall("link"):
            if name == "arm":
                for i, (mesh, rgb) in enumerate(arm.links[link.attrib["name"]].visuals):
                    uri = (URDF.parent / "meshes" / mesh).as_uri()
                    visual(link, f"v{i}", f"<mesh><uri>{uri}</uri></mesh>", rgb)
            else:
                geometry = link.find("collision/geometry")
                assert geometry is not None
                shape = ET.tostring(geometry[0], encoding="unicode")
                rgb = (0.85, 0.85, 0.85) if name == "floor" else (0.75, 0.25, 0.07)
                visual(link, "v", shape, rgb)

    forward = TARGET - EYE
    pitch = math.atan2(-forward[2], math.hypot(forward[0], forward[1]))
    yaw = math.atan2(forward[1], forward[0])
    add(
        world,
        "<plugin filename='gz-sim-sensors-system' name='gz::sim::systems::Sensors'>"
        "<render_engine>ogre2</render_engine></plugin>",
    )
    add(
        world,
        "<scene><ambient>0.6 0.6 0.6 1</ambient><background>0.97 0.97 0.97 1</background></scene>",
    )
    add(
        world,
        "<light type='directional' name='sun'><cast_shadows>true</cast_shadows>"
        "<pose>0 0 2 0 0 0</pose><diffuse>0.7 0.7 0.7 1</diffuse>"
        "<direction>-0.4 0.3 -0.85</direction></light>",
    )
    add(
        world,
        f"<model name='camera'><static>true</static><pose>{EYE[0]} {EYE[1]} {EYE[2]} 0 "
        f"{pitch} {yaw}</pose><link name='link'><sensor name='film' type='camera'>"
        f"<topic>film</topic><update_rate>{FILM_FPS}</update_rate><always_on>true</always_on>"
        f"<camera><horizontal_fov>{FOV_X}</horizontal_fov><image><width>{WIDTH}</width>"
        f"<height>{HEIGHT}</height></image><clip><near>0.02</near><far>3</far></clip>"
        "</camera></sensor></link></model>",
    )
    return ET.tostring(root, encoding="unicode")


def gazebo_engine(scene: Scene) -> tuple[Simulator, Camera]:
    from gz.msgs.image_pb2 import Image as ImageMessage
    from gz.transport import Node

    from sim.gazebo import adapter

    latest: list[bytes] = []

    def on_image(message: Any) -> None:
        latest[:] = [message.data]

    plain = adapter.world_sdf
    if not getattr(plain, "filmed", False):  # wrap once per process

        def filmed(*args: Any) -> str:
            return _filmed_sdf(plain(*args))

        filmed.filmed = True  # type: ignore[attr-defined]
        adapter.world_sdf = filmed  # type: ignore[assignment]
    node = Node()
    node.subscribe(ImageMessage, "/film", on_image)
    sim = adapter.GazeboSimulator(scene)

    def shoot() -> Image | None:
        assert node is not None  # keeps the subscription alive
        if not latest:
            return None
        return np.frombuffer(latest[0], np.uint8).reshape(HEIGHT, WIDTH, 3)

    return sim, shoot


class Film:
    """An observer that records joint angles and saves FILM_FPS frames a second."""

    def __init__(self, shoot: Camera, folder: Path, recorder: Recorder) -> None:
        folder.mkdir(parents=True, exist_ok=True)
        self.shoot, self.folder, self.recorder = shoot, folder, recorder
        self.count = 0
        self._due = 0.0

    def __call__(self, sim: Simulator) -> None:
        self.recorder(sim)
        if sim.time + 1e-9 < self._due:
            return
        self._due += 1 / FILM_FPS
        image = self.shoot()
        if image is None:
            return
        header = f"P6 {WIDTH} {HEIGHT} 255\n".encode()
        (self.folder / f"{self.count:05d}.ppm").write_bytes(header + image.tobytes())
        self.count += 1


def record(engine: str, work: Path, trials: tuple[int, ...] = TRIALS) -> None:
    make = {"mujoco": mujoco_engine, "gazebo": gazebo_engine, "coppelia-bullet": coppelia_engine}
    arm, params = load_arm(), servo_params(load_spec("current"))
    for number in trials:
        task = trial(number)
        sim, shoot = make[engine](make_scene(task, vary(params, task)))
        recorder = Recorder(sim)
        film = Film(shoot, work / f"{engine}_{number}", recorder)
        outcome = execute(arm, params, task, sim=sim, observer=film)
        part = {
            "engine": engine,
            "outcome": outcome.outcome,
            "place": list(task.place),
            "q": recorder.q,
            "opening": recorder.opening,
            "object": recorder.objects,
            "frames": film.count,
        }
        (work / f"{engine}_{number}.json").write_text(json.dumps(part))
        print(engine, number, outcome.outcome, f"{film.count} frames", flush=True)


def merge(work: Path) -> None:
    REPLAYS.mkdir(parents=True, exist_ok=True)
    FOOTAGE.mkdir(parents=True, exist_ok=True)
    index: dict[str, Any] = {**provenance("simulated", 0, ("mujoco", "numpy")), "trials": {}}
    for number in TRIALS:
        parts = [json.loads((work / f"{e}_{number}.json").read_text()) for e in ENGINES]
        length = max(len(p["q"]) for p in parts)
        for p in parts:  # an attempt that stopped early holds its last pose
            for key in ("q", "opening", "object"):
                p[key] += p[key][-1:] * (length - len(p[key]))
        replay = {
            "label": "simulated",
            "fps": 30,
            "place": parts[0]["place"],
            "runs": [
                {k: p[k] for k in ("engine", "outcome", "q", "opening", "object")} for p in parts
            ],
        }
        (REPLAYS / f"sims_{number}.json").write_text(
            json.dumps(replay, separators=(",", ":")) + "\n"
        )
        index["trials"][str(number)] = {p["engine"]: p["outcome"] for p in parts}
        for p in parts:
            name = f"{p['engine']}_{number}"
            source = str(work / name / "%05d.ppm")
            ffmpeg = ["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(FILM_FPS)]
            subprocess.run(
                [*ffmpeg, "-i", source, "-c:v", "libx264", "-crf", "28", "-pix_fmt", "yuv420p",
                 "-movflags", "+faststart", str(FOOTAGE / f"{name}.mp4")],
                check=True,
            )  # fmt: skip
            poster = work / name / f"{p['frames'] * 2 // 5:05d}.ppm"
            subprocess.run(
                ["ffmpeg", "-y", "-loglevel", "error", "-i", str(poster), "-q:v", "4",
                 str(FOOTAGE / f"{name}.jpg")],
                check=True,
            )  # fmt: skip
    (ROOT / "results" / "sim_replays.json").write_text(json.dumps(index, indent=2) + "\n")


def main() -> None:
    what, work = sys.argv[1], Path(sys.argv[2])
    if what == "merge":
        merge(work)
    elif len(sys.argv) > 3:
        record(what, work, (int(sys.argv[3]),))
    else:
        record(what, work)


if __name__ == "__main__":
    main()
