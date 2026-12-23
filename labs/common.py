"""Shared by every experiment: where results go and what they record."""

import hashlib
import json
import platform
import subprocess
from collections.abc import Mapping
from importlib.metadata import version
from pathlib import Path
from typing import Any, Literal

ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / "results"
SOURCE_DIRS = ("robot", "armkit", "sim", "labs", "ros2_ws")

Label = Literal["calculated", "simulated", "measured on hardware"]


def _git(*args: str) -> str:
    run = subprocess.run(["git", *args], cwd=ROOT, capture_output=True, text=True, check=False)
    return run.stdout.strip()


def source_digest() -> str:
    """Hash of the specification and code, which identifies them even before a commit."""
    digest = hashlib.sha256()
    for name in sorted(_git("ls-files", "--", *SOURCE_DIRS).splitlines()):
        if name.endswith((".py", ".yaml", ".xacro", ".sdf")):
            digest.update(name.encode())
            digest.update((ROOT / name).read_bytes())
    return digest.hexdigest()[:16]


def provenance(label: Label, seed: int, packages: tuple[str, ...]) -> dict[str, Any]:
    return {
        "label": label,
        "seed": seed,
        "commit": _git("rev-parse", "HEAD"),
        "uncommitted_changes": bool(_git("status", "--porcelain", "--", *SOURCE_DIRS)),
        "source_digest": source_digest(),
        "python": platform.python_version(),
        "versions": {name: version(name) for name in packages},
    }


def write_result(name: str, data: Mapping[str, Any]) -> Path:
    RESULTS.mkdir(exist_ok=True)
    path = RESULTS / f"{name}.json"
    path.write_text(json.dumps(data, indent=2) + "\n")
    return path
