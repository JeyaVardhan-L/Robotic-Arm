"""One black-and-white chart style for every experiment."""

from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
from matplotlib.axes import Axes
from matplotlib.figure import Figure

from labs.common import RESULTS

PLOTS = RESULTS / "plots"
INK, MUTED, GRID = "#000000", "#5c5c5c", "#e5e7eb"
#: Ordered greys for values that have an order, light to dark.
RAMP = ("#b4b4b4", "#6e6e6e", "#000000")
ACCENT = "#3ba587"

plt.rcParams.update(
    {
        "font.family": "sans-serif",
        "font.size": 11,
        "text.color": INK,
        "axes.edgecolor": GRID,
        "axes.labelcolor": MUTED,
        "xtick.color": MUTED,
        "ytick.color": MUTED,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.grid": True,
        "axes.axisbelow": True,
        "grid.color": GRID,
        "lines.linewidth": 2.0,
        "legend.frameon": False,
        "svg.hashsalt": "robotic-arm",
        "svg.fonttype": "path",
    }
)


def figure(
    rows: int = 1, cols: int = 1, width: float = 7.0, height: float = 4.0
) -> tuple[Figure, list[Axes]]:
    fig, axes = plt.subplots(
        rows, cols, figsize=(width, height), squeeze=False, layout="constrained"
    )
    return fig, list(axes.flat)


def save(fig: Figure, name: str) -> Path:
    """SVG with no timestamp, so that rerunning gives the same file."""
    PLOTS.mkdir(parents=True, exist_ok=True)
    path = PLOTS / f"{name}.svg"
    fig.savefig(path, metadata={"Date": None})
    plt.close(fig)
    return path
