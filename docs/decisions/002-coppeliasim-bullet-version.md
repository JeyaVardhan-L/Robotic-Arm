# CoppeliaSim runs Bullet 2.83, not its default 2.78

**Context.** With the default engine, the fingers closed straight through the
28 g test object and threw it aside. Limiting the finger joints to their real
range (they had CoppeliaSim's default range) was a needed fix but did not stop
it. Neither did ten times more solver iterations or extra finger inertia.
Sticky contact and Bullet 2.83 both did.

**Decision.** Use Bullet 2.83, which ships with CoppeliaSim. It changes the
engine version instead of adding artificial adhesion.

**Result.** The same grasps succeed. ODE needed no change. Bullet in either
setting does not repeat exactly from run to run.
