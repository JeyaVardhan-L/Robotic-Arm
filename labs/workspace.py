"""Where can the arm put the grasp point, for a given approach direction?

Samples a vertical slice through the waist axis and solves the closed form at
every cell. Writes results/workspace.json and results/plots/workspace.svg.

    python -m labs.workspace
"""

import numpy as np
from matplotlib.colors import ListedColormap

from armkit import load_arm
from armkit.ik_analytic import solve
from armkit.model import Arm, Array
from labs.common import provenance, write_result
from labs.plots import figure, save

STEP = 0.005
R_RANGE = (0.0, 0.40)
Z_RANGE = (0.0, 0.45)
DIRECTIONS = {
    "pointing forward": (1.0, 0.0, 0.0),
    "pointing down": (0.0, 0.0, -1.0),
}


def reachable_slice(arm: Arm, approach: tuple[float, float, float]) -> tuple[Array, Array, Array]:
    r = np.arange(R_RANGE[0], R_RANGE[1] + STEP / 2, STEP)
    z = np.arange(Z_RANGE[0], Z_RANGE[1] + STEP / 2, STEP)
    grid = np.array(
        [[bool(solve(arm, np.array([x, 0.0, h]), np.array(approach))) for x in r] for h in z]
    )
    return r, z, grid


def main() -> None:
    arm = load_arm()
    fig, axes = figure(cols=2, width=8.0, height=4.6)
    summary = {}
    for ax, (label, approach) in zip(axes, DIRECTIONS.items(), strict=True):
        r, z, grid = reachable_slice(arm, approach)
        ax.pcolormesh(r, z, grid, cmap=ListedColormap(["#ffffff", "#6e6e6e"]), vmin=0, vmax=1)
        ax.set(title=f"Tool {label}", xlabel="distance in front of waist axis (m)")
        ax.set_aspect("equal")
        ax.grid(False)
        rows, cols = np.nonzero(grid)
        summary[label] = {
            "reachable_area_cm2": round(float(grid.sum()) * STEP**2 * 1e4, 1),
            "farthest_r_m": float(r[cols].max()) if len(cols) else None,
            "lowest_z_m": float(z[rows].min()) if len(rows) else None,
        }
    axes[0].set_ylabel("height above floor (m)")
    save(fig, "workspace")
    write_result(
        "workspace",
        {**provenance("calculated", 0, ("numpy",)), "cell_m": STEP, "directions": summary},
    )
    print(summary)


if __name__ == "__main__":
    main()
