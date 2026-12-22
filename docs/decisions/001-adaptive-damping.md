# Damped least squares uses error-dependent damping

**Context.** With constant damping and random restarts, the solver failed to
converge on a noticeable share of reachable targets.

**Decision.** `lambda^2 = l0^2 + k |err|^2` (Levenberg-Marquardt style).

**Result.** See `results/ik_benchmark.json`, which runs both variants on the same
targets. Some targets still fail; the closed form is the method to use whenever
position and approach direction are both given.
