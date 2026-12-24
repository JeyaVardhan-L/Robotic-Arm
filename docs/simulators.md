# Where the simulators agree and disagree

The same arm, built from the same generated URDF, is driven by the same Python
servo model and the same trajectories in MuJoCo, Gazebo (DART) and CoppeliaSim
(Bullet and ODE). Everything here is `simulated`; none of it has been compared
with the physical arm, so agreement between engines is not accuracy.

The numbers are in `results/lab05_simulators.json` and
`results/lab06_sensitivity.json`. Rerun them with
`uv run --group coppelia python -m labs.lab05_simulators` and
`python -m labs.lab06_sensitivity`.

## They agree on free motion

On a five second path all engines give the same RMS tool error to within
0.02 mm, and their joint angles differ from MuJoCo's by about 0.1 degree RMS.
With the servo model in Python, the engine only has to integrate a chain of
rigid bodies, and they all do that the same way.

## Rotor inertia explains the one large difference

The shoulder overshoots a 20 degree step by about 6% in MuJoCo and about 10% in
the others. MuJoCo can give a joint its own rotor inertia (armature). Gazebo and
CoppeliaSim cannot, so it is folded into the link inertias. `mujoco-lumped` does
the same folding in MuJoCo and overshoots like the others, and its energy figure
moves to match too. The difference is the model I could express, not the solver.

## They disagree on contact

- A 10 mm drop sinks about 3 mm into MuJoCo's floor and about 0.15 mm in the
  others. MuJoCo's contact is deliberately soft; in the sensitivity study a
  shorter contact time brings the penetration under 0.5 mm.
- Pick-and-place success over the same 20 random trials differs between
  engines. Twenty trials is too few to rank them, and Bullet does not repeat
  exactly, so read these as "grasping depends on the contact model".
- CoppeliaSim's default Bullet 2.78 could not hold the object at all. See
  [decision 002](decisions/002-coppeliasim-bullet-version.md).

## Settings matter as much as the engine

From `lab06_sensitivity`:

- Timestep changes the energy figure strongly (Gazebo's more than triples from
  1 ms to 4 ms) and at 4 ms Gazebo's pick success falls by about half. I use
  1 ms.
- MuJoCo's contact time constant matters for grasping: at 40 ms most picks
  fail.
- MuJoCo's integrator and friction cone move the pick count by a few trials,
  too few to tell apart with 20.
- The object's friction coefficient, from 0.3 to 1.2, changes little.

## Speed

The real-time factor includes the Python servo model. CoppeliaSim is far below
real time here because every value crosses a network socket and its window has
to stay open; this says nothing about the speed of Bullet or ODE themselves.
CoppeliaSim also stopped responding during some runs. The benchmark restarts it,
carries on, and records how often in the results.

## Identifying the servos

`lab07_identification` fits the servo parameters to a noisy log made by the
simulator with hidden values. The fitted model predicts an unseen motion about
twice as well as my assumed values, close to the noise floor. Damping and
deadband come back within about 8%, mostly within 2%. Stiffness and backlash do not always:
errors reach about 30%, because several combinations produce nearly the same log.
The sum that moves the tool, deadband plus half the backlash, comes back within
about 12%. On the real arm I would need a log that separates them, for example
slow reversals under no load.
