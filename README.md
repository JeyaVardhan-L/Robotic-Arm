# Robotic-Arm

A five-joint hobby arm, rebuilt as an engineering project: one robot
specification, my own kinematics and dynamics code, and simulation experiments
that can be rerun from this repository.

Website: <https://jeyavardhan-l.github.io/Robotic-Arm/>

## Where the design comes from

The mechanical concept is not mine. It is
[DIY Arduino Robot Arm with Smartphone Control](https://howtomechatronics.com/projects/diy-arduino-robot-arm-with-smartphone-control/)
by Dejan at How To Mechatronics. I built that arm about five years ago and
later replaced the motors, controller and other parts.

The software in this repository was written now, years after the build. See
[CREDITS.md](CREDITS.md).

## How to read the numbers

Every number comes from a script in this repository, and every result is
labelled as one of:

| Label | Meaning |
| --- | --- |
| `calculated` | Worked out from the specification with no physics simulator. |
| `simulated` | Produced by a physics simulator. |
| `measured on hardware` | Read from the physical arm. Nothing has this label yet. |

The dimensions of my arm have not been measured, so the specification holds
assumed values marked as unverified.

## Setup

Needs [uv](https://docs.astral.sh/uv/), Node 22 and `make`.

```sh
make setup
make test
make site       # build the website
make generate   # rebuild URDF, MJCF, meshes and website model from robot/arm.yaml
```

## Layout

| Path | Contents |
| --- | --- |
| `robot/arm.yaml` | The one place dimensions, limits and servo data are written |
| `robot/` | Parametric CAD and the generators; output in `robot/generated/` |
| `labs/` | Experiments that write to `results/` |
