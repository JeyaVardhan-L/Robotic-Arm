"""Write docs/hardware-todo.md from the specification."""

from pathlib import Path

from robot.spec import load_spec

PATH = Path(__file__).resolve().parents[1] / "docs" / "hardware-todo.md"

HEADER = """# Hardware to-do

Nothing below has been checked against the physical arm. To verify a value,
measure it, put it in the `current` profile of `robot/arm.yaml` and set
`verified: true`. This file is written by `python -m robot.hardware_todo`.

## Not yet told

- [ ] Waist, shoulder and elbow motors fitted now
- [ ] Wrist roll, wrist pitch and gripper motors fitted now
- [ ] Controller board fitted now
- [ ] Servo driver and power supply fitted now
- [ ] Year built, and what changed since

## Unverified values

| Parameter | Value in use | Source |
| --- | --- | --- |
"""


def render() -> str:
    spec = load_spec("current")
    rows = []
    for name in spec.unverified():
        param = spec.params[name]
        unit = "" if param.unit == "name" else f" {param.unit}"
        rows.append(f"| `{name}` | {param.value}{unit} | {param.source} |")
    return HEADER + "\n".join(rows) + "\n"


if __name__ == "__main__":
    PATH.write_text(render())
