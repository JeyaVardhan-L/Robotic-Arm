"""Write robot/generated from arm.yaml, or check that it is up to date.

python -m robot.generate          # write
python -m robot.generate --check  # exit 1 if anything is stale
"""

import argparse
import re
import sys
from pathlib import Path

import numpy as np

from robot.export import meshes, mjcf, site_json, stl_bytes, urdf
from robot.model import build_model
from robot.spec import load_spec

OUT = Path(__file__).with_name("generated")
NUMBER = re.compile(r"-?\d+(?:\.\d+)?(?:e[-+]?\d+)?")


def render_all() -> dict[str, bytes]:
    model = build_model(load_spec("current"))
    files = {
        "arm.urdf": urdf(model).encode(),
        # ROS finds meshes through the package that installs them. Gazebo's default
        # physics ignores mimic joints, so ROS drives the two fingers together.
        "arm_ros.urdf": urdf(model, "package://arm_description/meshes/", mimic=False).encode(),
        "arm.xml": mjcf(model).encode(),
        "model.json": site_json(model).encode(),
    }
    for link in model.links:
        for name, _, shape in meshes(link.design):
            files[f"meshes/{name}.stl"] = stl_bytes(shape)
    return files


def same(name: str, old: bytes, new: bytes) -> bool:
    """Equal up to floating point noise between machines."""
    if old == new:
        return True
    if name.endswith(".stl"):
        if len(old) != len(new):
            return False
        record = np.dtype([("floats", "<f4", 12), ("attr", "<u2")])
        a = np.frombuffer(old, record, offset=84)["floats"]
        b = np.frombuffer(new, record, offset=84)["floats"]
        return bool(np.allclose(a, b, rtol=0, atol=1e-6))
    a_text, b_text = old.decode(), new.decode()
    if NUMBER.sub("#", a_text) != NUMBER.sub("#", b_text):
        return False
    a = np.array([float(x) for x in NUMBER.findall(a_text)])
    b = np.array([float(x) for x in NUMBER.findall(b_text)])
    return bool(np.allclose(a, b, rtol=1e-7, atol=1e-12))


def stale_files(out: Path = OUT) -> list[str]:
    files = render_all()
    on_disk = {p.relative_to(out).as_posix() for p in out.rglob("*") if p.is_file()}
    stale = sorted(on_disk - files.keys())
    for name, data in files.items():
        path = out / name
        if not path.is_file() or not same(name, path.read_bytes(), data):
            stale.append(name)
    return stale


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    if parser.parse_args().check:
        stale = stale_files()
        if stale:
            print("stale generated files, run `make generate`:", ", ".join(stale))
            return 1
        print("generated files are up to date")
        return 0
    files = render_all()
    for old in OUT.glob("meshes/*.stl"):
        if f"meshes/{old.name}" not in files:
            old.unlink()
    for name, data in files.items():
        path = OUT / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
    print(f"wrote {OUT.name}/")
    return 0


if __name__ == "__main__":
    sys.exit(main())
