"""Load `arm.yaml` and expose every value in SI units with its provenance."""

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml

SPEC_PATH = Path(__file__).with_name("arm.yaml")

KGF_CM_TO_NM = 0.0980665
UNIT_SCALE = {"m": 1.0, "kg": 1.0, "s": 1.0, "V": 1.0, "kg/m^3": 1.0, "kg*m^2": 1.0, "ratio": 1.0}
UNIT_SCALE |= {"deg": math.pi / 180.0, "kgf_cm": KGF_CM_TO_NM}

#: Joints that move the tool, base to tip.
ARM_JOINTS = ("waist", "shoulder", "elbow", "wrist_roll", "wrist_pitch")


@dataclass(frozen=True)
class Param:
    value: float | str
    unit: str
    source: str
    verified: bool
    note: str = ""

    @property
    def si(self) -> float:
        if isinstance(self.value, str):
            raise TypeError(f"not a number: {self.value!r}")
        return float(self.value) * UNIT_SCALE[self.unit]


@dataclass(frozen=True)
class Spec:
    profile: str
    params: dict[str, Param]

    def __getitem__(self, path: str) -> float:
        """Value in SI units, e.g. ``spec["geometry.upper_arm"]``."""
        return self.params[path].si

    def text(self, path: str) -> str:
        return str(self.params[path].value)

    def unverified(self) -> list[str]:
        return sorted(k for k, p in self.params.items() if not p.verified)

    def limits(self, joint: str) -> tuple[float, float]:
        return self[f"joints.{joint}.lower"], self[f"joints.{joint}.upper"]

    def servo(self, joint: str) -> str:
        return self.text(f"joints.{joint}.servo")


def _flatten(tree: dict[str, Any], prefix: str = "") -> dict[str, dict[str, Any]]:
    leaves: dict[str, dict[str, Any]] = {}
    for key, node in tree.items():
        path = f"{prefix}{key}"
        if not isinstance(node, dict):
            raise ValueError(f"{path}: expected a mapping")
        if "value" in node:
            leaves[path] = node
        else:
            leaves |= _flatten(node, f"{path}.")
    return leaves


def load_spec(profile: str = "baseline", path: Path = SPEC_PATH) -> Spec:
    """Load a profile. Profiles other than ``baseline`` override it value by value."""
    doc = yaml.safe_load(path.read_text())
    profiles = doc["profiles"]
    if profile not in profiles:
        raise KeyError(f"unknown profile {profile!r}; have {sorted(profiles)}")
    leaves = _flatten(profiles["baseline"])
    if profile != "baseline":
        overrides = _flatten(profiles[profile] or {})
        unknown = overrides.keys() - leaves.keys()
        if unknown:
            raise KeyError(f"{profile}: unknown parameters {sorted(unknown)}")
        leaves |= overrides

    params = {}
    for name, leaf in leaves.items():
        param = Param(**leaf)
        if param.source not in doc["sources"]:
            raise ValueError(f"{name}: unknown source {param.source!r}")
        if param.unit != "name" and param.unit not in UNIT_SCALE:
            raise ValueError(f"{name}: unknown unit {param.unit!r}")
        params[name] = param
    return Spec(profile, params)
