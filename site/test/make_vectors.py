"""Reference answers from armkit for the TypeScript port: `make vectors`."""

import json
from pathlib import Path

import numpy as np

from armkit import load_arm
from armkit.dynamics import gravity_torque
from armkit.ik_analytic import solve
from armkit.kinematics import position_and_approach


def main() -> None:
    arm = load_arm()
    rng = np.random.default_rng(0)
    cases = []
    for _ in range(100):
        q = rng.uniform(arm.lower, arm.upper)
        position, approach = position_and_approach(arm, q)
        cases.append(
            {
                "q": q.tolist(),
                "position": position.tolist(),
                "approach": approach.tolist(),
                "torque": gravity_torque(arm, q).tolist(),
                "solutions": [s.q.tolist() for s in solve(arm, position, approach)],
            }
        )
    path = Path(__file__).with_name("vectors.json")
    path.write_text(json.dumps(cases, separators=(",", ":")) + "\n")
    print(f"wrote {path.name}: {len(cases)} cases")


if __name__ == "__main__":
    main()
