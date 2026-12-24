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

## What works, and what does not yet

Done: the robot specification and generated models; forward and inverse
kinematics, dynamics and trajectory planning; MuJoCo experiments on servo
behaviour, payload, control and pick-and-place; a ROS 2 demo in Gazebo with
ros2_control, MoveIt and a pick-and-place state machine that notices a failed
grasp and tries again; one benchmark across MuJoCo, Gazebo and CoppeliaSim
([where they disagree](docs/simulators.md)); and servo identification from noisy
simulated logs. The website plays simulations back in 3D and lets you drive the
arm with the same inverse kinematics; the data is in `results/`.

Not done: firmware, a hardware interface and vision.

Limitations worth knowing before reading any result:

- No dimension, servo parameter or result has been checked against the real arm.
- Deadband, stiffness, backlash and rotor inertia of the servos are assumptions.
- The arm does not collide with itself in simulation.
- Open-loop pick-and-place in simulation fails often; see lab 4.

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
make labs       # rerun every experiment (lab 5 needs COPPELIASIM_ROOT)
make generate   # rebuild URDF, MJCF, meshes and website model from robot/arm.yaml
```

The ROS 2 workspace needs Ubuntu 26.04 and ROS 2 Lyrical. It uses the system
Python, separate from the uv environment.

```sh
bash scripts/setup_system.sh   # installs ROS, Gazebo, MoveIt; asks for sudo
make ros-build
source /opt/ros/lyrical/setup.bash && source ros2_ws/install/setup.bash
ros2 launch arm_description view.launch.py   # RViz with a slider per joint
ros2 launch arm_bringup sim.launch.py        # Gazebo with ros2_control; gui:=false for no window
ros2 launch arm_moveit move_group.launch.py rviz:=true   # MoveIt, with the simulation running
ros2 launch arm_app demo.launch.py           # everything, then pick and place
ros2 launch arm_app demo.launch.py fault_offset_m:=0.03   # watch it recover
```

`make ros-test` runs the headless Gazebo tests. The same tests run in a container,
which CI builds on every push:

```sh
docker build -t robotic-arm . && docker run --rm robotic-arm
```

## Layout

| Path | Contents |
| --- | --- |
| `robot/arm.yaml` | The one place dimensions, limits and servo data are written |
| `robot/` | Parametric CAD and the generators; output in `robot/generated/` |
| `armkit/` | Kinematics, dynamics, trajectories and control, written with NumPy |
| `sim/` | Simulator interface, MuJoCo, Gazebo and CoppeliaSim adapters, hobby servo model |
| `ros2_ws/` | ROS 2 packages |
| `labs/` | Experiments that write to `results/` |
| `results/` | Data, plots and replays, with seed, versions and commit |
| `site/` | The website (Astro, three.js, GSAP) |
| `docs/` | [Derivations](docs/derivations.md), decisions, [hardware to-do](docs/hardware-todo.md) |
