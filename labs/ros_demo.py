"""Repeat the ROS demo in Gazebo with random object and target positions.

python -m labs.ros_demo          # needs `make ros-build` first

Each trial starts Gazebo, MoveIt and the task afresh. The object's position is
read from the simulator, so this measures planning, motion and grasping, not
sensing.
"""

import json
import os
import re
import shlex
import subprocess
import tempfile
from pathlib import Path
from typing import Any

import numpy as np

from labs.common import ROOT, provenance, write_result
from labs.replay import REPLAYS

SEED = 7
TRIALS = 20
ROS_SETUP = os.environ.get("ROS_SETUP", "/opt/ros/lyrical/setup.bash")
WORLD = ROOT / "ros2_ws" / "src" / "arm_bringup" / "worlds" / "table.sdf"
PICK_POSE = "<pose>0.15 -0.06 0.025 0 0 0</pose>"


def spot(rng: np.random.Generator) -> tuple[float, float]:
    """A point on the floor the arm can reach from above (as in lab 4)."""
    radius, angle = rng.uniform(0.13, 0.18), rng.uniform(-1.05, 1.05)
    return float(radius * np.cos(angle)), float(radius * np.sin(angle))


def run_demo(arguments: dict[str, object], record: Path) -> dict[str, Any] | None:
    options = {"gui": "false", "exit_when_done": "true", "record": str(record), **arguments}
    launch = " ".join(shlex.quote(f"{k}:={v}") for k, v in options.items())
    command = (
        f"source {ROS_SETUP} && source {ROOT}/ros2_ws/install/setup.bash && "
        f"timeout -s INT 240 ros2 launch arm_app demo.launch.py {launch}"
    )
    environment = {k: v for k, v in os.environ.items() if k not in ("PYTHONPATH", "VIRTUAL_ENV")}
    environment["PATH"] = "/usr/bin:/bin"  # ROS needs the system Python, not the uv one
    output = subprocess.run(
        ["bash", "-c", command], capture_output=True, text=True, env=environment, check=False
    )
    if not record.is_file():
        print(re.sub(r"/home/\S+", "…", output.stdout[-3000:]))
        return None
    data: dict[str, Any] = json.loads(record.read_text())
    return data


def package_version(name: str) -> str:
    share = Path(ROS_SETUP).parent / "share" / name / "package.xml"
    match = re.search(r"<version>(.*?)</version>", share.read_text())
    return match.group(1) if match else "unknown"


def main() -> None:
    rng = np.random.default_rng(SEED)
    template = WORLD.read_text()
    assert PICK_POSE in template
    trials: list[dict[str, Any]] = []
    with tempfile.TemporaryDirectory() as folder:
        for number in range(TRIALS):
            pick = spot(rng)
            place = spot(rng)
            while np.hypot(place[0] - pick[0], place[1] - pick[1]) < 0.06:
                place = spot(rng)
            world = Path(folder) / f"world{number}.sdf"
            world.write_text(
                template.replace(PICK_POSE, f"<pose>{pick[0]} {pick[1]} 0.025 0 0 0</pose>")
            )
            arguments: dict[str, object] = {
                "world": world,
                "place_x": place[0],
                "place_y": place[1],
            }
            data = run_demo(arguments, Path(folder) / f"trial{number}.json")
            row: dict[str, Any] = {"pick": pick, "place": place}
            if data is None:
                row |= {"success": False, "attempts": 0, "reason": "no result", "recoveries": []}
            else:
                row |= {k: data[k] for k in ("success", "attempts", "place_error_m", "reason")}
                row["recoveries"] = [note for state, note in data["events"] if state == "recover"]
            trials.append(row)
            print(number, row["success"], row["attempts"], row.get("place_error_m"), row["reason"])

        # One recording with a deliberate fault, for the website.
        data = run_demo({"fault_offset_m": 0.03}, Path(folder) / "replay.json")
        assert data is not None and data["success"], "the recorded demo failed"
        replay = {
            "label": "simulated",
            "fps": data["fps"],
            "outcome": "success",
            "place": data["place"],
            "events": data["events"],
            "q": data["q"],
            "opening": data["opening"],
            "object": data["object"],
        }
        REPLAYS.mkdir(parents=True, exist_ok=True)
        (REPLAYS / "ros_demo.json").write_text(json.dumps(replay, separators=(",", ":")) + "\n")

    succeeded = [t for t in trials if t["success"]]
    errors = [t["place_error_m"] * 1000 for t in succeeded]
    result = provenance("simulated", SEED, ("numpy",))
    result["ros"] = {
        name: package_version(name)
        for name in ("moveit_ros_move_group", "gz_ros2_control", "controller_manager")
    }
    result |= {
        "trials": len(trials),
        "succeeded": len(succeeded),
        "first_attempt": sum(t["attempts"] == 1 for t in succeeded),
        "place_error_mm": {
            "median": round(float(np.median(errors)), 2),
            "max": round(float(np.max(errors)), 2),
        },
        "rows": trials,
    }
    write_result("ros_pick_and_place", result)
    print(f"{len(succeeded)}/{len(trials)} succeeded")


if __name__ == "__main__":
    main()
