"""Lab 5: one benchmark on three simulators.

python -m labs.lab05_simulators          # rerun every engine, then compare
(with uv: uv run --group coppelia python -m labs.lab05_simulators)
python -m labs.lab05_simulators --keep   # compare the runs already made

MuJoCo runs in the project environment, Gazebo under the system Python with ROS
sourced, and CoppeliaSim in its own window (Edu cannot run headless). Set
COPPELIASIM_ROOT to the extracted CoppeliaSim folder; without it those two
engines are reported as not run.
"""

import json
import os
import signal
import socket
import subprocess
import sys
import time
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path
from typing import Any

import numpy as np

from labs.benchmark import ENGINES
from labs.common import RESULTS, ROOT, provenance, write_result
from labs.plots import ACCENT, RAMP, figure, save

RAW = RESULTS / "benchmark"
PORT = 23055
ROS_SETUP = os.environ.get("ROS_SETUP", "/opt/ros/lyrical/setup.bash")
NAMES = {
    "mujoco": "MuJoCo",
    "mujoco-lumped": "MuJoCo, lumped armature",
    "gazebo": "Gazebo (DART)",
    "coppelia-bullet": "CoppeliaSim (Bullet)",
    "coppelia-ode": "CoppeliaSim (ODE)",
}


def port_open(port: int) -> bool:
    with socket.socket() as s:
        return s.connect_ex(("localhost", port)) == 0


@contextmanager
def coppeliasim() -> Iterator[bool]:
    """A running CoppeliaSim on PORT, started here if need be."""
    if port_open(PORT):
        yield True
        return
    root = os.environ.get("COPPELIASIM_ROOT")
    if not root:
        yield False
        return
    # Without vblank_mode=0 each simulation step waits for the screen to refresh.
    environment = {**os.environ, "vblank_mode": "0", "QT_QPA_PLATFORM": "xcb"}
    process = subprocess.Popen(
        [str(Path(root) / "coppeliaSim.sh"), f"-GzmqRemoteApi.rpcPort={PORT}"],
        env=environment,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        start_new_session=True,
    )
    try:
        for _ in range(120):
            if port_open(PORT):
                break
            time.sleep(1)
        yield port_open(PORT)
    finally:
        os.killpg(process.pid, signal.SIGKILL)  # a stalled one ignores SIGTERM
        process.wait()
        # The simulator itself outlives the launch script by a moment.
        for _ in range(60):
            if not port_open(PORT):
                break
            time.sleep(1)


def run_engine(engine: str) -> None:
    output = RAW / f"{engine}.json"
    if engine == "gazebo":
        command = (
            f"source {ROS_SETUP} && PYTHONPATH={ROOT}:$PYTHONPATH "
            f"/usr/bin/python3 -m labs.benchmark {engine} {output}"
        )
        environment = {k: v for k, v in os.environ.items() if k != "VIRTUAL_ENV"}
        environment["PATH"] = "/usr/bin:/bin"
        subprocess.run(["bash", "-c", command], cwd=ROOT, env=environment, check=True)
    else:
        subprocess.run(
            [sys.executable, "-m", "labs.benchmark", engine, str(output)], cwd=ROOT, check=True
        )


def run_coppelia(engine: str, attempts: int = 6) -> int | None:
    """Run one CoppeliaSim engine, restarting it if it crashes.

    Returns the number of crashes, or None if CoppeliaSim is not available.
    """
    for crashes in range(attempts):
        with coppeliasim() as running:
            if not running:
                return None
            try:
                run_engine(engine)
                return crashes
            except subprocess.CalledProcessError:
                print(f"{engine}: CoppeliaSim stopped responding; restarting", flush=True)
                time.sleep(3)
    raise RuntimeError(f"{engine} failed {attempts} times")


def run_all() -> None:
    RAW.mkdir(parents=True, exist_ok=True)
    for engine in ENGINES:
        (RAW / f"{engine}.json").unlink(missing_ok=True)
    crashes: dict[str, int] = {}
    for engine in ENGINES:
        if not engine.startswith("coppelia"):
            run_engine(engine)
            continue
        count = run_coppelia(engine)
        if count is not None:
            crashes[engine] = count
    (RAW / "crashes.json").write_text(json.dumps(crashes) + "\n")


def compare(runs: dict[str, dict[str, Any]]) -> dict[str, Any]:
    reference = np.array(runs["mujoco"]["tracking"]["trace"]["q"])
    out: dict[str, Any] = {}
    for engine, data in runs.items():
        tracking = {k: v for k, v in data["tracking"].items() if k != "trace"}
        trace = np.array(data["tracking"]["trace"]["q"])
        n = min(len(trace), len(reference))
        difference = np.degrees(trace[:n] - reference[:n])
        tracking["rms_difference_from_mujoco_deg"] = float(np.sqrt((difference**2).mean()))
        out[engine] = {
            "step": data["step"],
            "tracking": tracking,
            "drop": data["drop"],
            "pick_and_place": data["pick_and_place"],
        }
    return out


def plots(runs: dict[str, dict[str, Any]]) -> None:
    styles = {
        "mujoco": (RAMP[2], "-"),
        "gazebo": (ACCENT, "-"),
        "coppelia-bullet": (RAMP[1], "--"),
        "coppelia-ode": (RAMP[0], "--"),
    }
    fig, axes = figure(rows=2, cols=1, width=7.5, height=5.0)
    reference = runs["mujoco"]["tracking"]["trace"]
    base = np.array(reference["q"])
    for engine, (colour, line) in styles.items():
        if engine not in runs:
            continue
        trace = runs[engine]["tracking"]["trace"]
        q = np.array(trace["q"])
        n = min(len(q), len(base))
        axes[0].plot(
            trace["t"][:n], np.degrees(q[:n, 1]), color=colour, ls=line, label=NAMES[engine]
        )
        if engine != "mujoco":
            axes[1].plot(trace["t"][:n], np.degrees(q[:n, 1] - base[:n, 1]), color=colour, ls=line)
    axes[0].set_ylabel("shoulder angle (deg)")
    axes[1].set_ylabel("minus MuJoCo (deg)")
    axes[1].set_xlabel("time (s)")
    axes[0].legend(fontsize=9)
    save(fig, "lab05_tracking")


def main() -> None:
    if "--keep" not in sys.argv:
        run_all()
    runs = {
        engine: json.loads((RAW / f"{engine}.json").read_text())
        for engine in ENGINES
        if (RAW / f"{engine}.json").is_file()
    }
    plots(runs)
    write_result(
        "lab05_simulators",
        {
            **provenance("simulated", 0, ("mujoco", "numpy")),
            "engines": compare(runs),
            "crashes": json.loads((RAW / "crashes.json").read_text()),
            "not_run": [e for e in ENGINES if e not in runs],
            "notes": [
                "Gazebo and CoppeliaSim have no joint armature, so it is folded into the "
                "link inertias. 'mujoco-lumped' does the same in MuJoCo.",
                "Real-time factor includes the Python servo model; for CoppeliaSim it also "
                "includes one network round trip per value and the open window.",
                "CoppeliaSim's Bullet is version 2.83: with the default 2.78 the fingers "
                "close through the object.",
                "CoppeliaSim's Bullet does not repeat exactly: the same trial gives a "
                "different placing error from one run to the next.",
            ],
        },
    )


if __name__ == "__main__":
    main()
