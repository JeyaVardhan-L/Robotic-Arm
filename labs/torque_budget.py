"""What share of each servo's stall torque does the arm's own weight use?

Writes results/torque_budget.json and results/plots/torque_budget.svg.

    python -m labs.torque_budget
"""

from typing import Any

import numpy as np

from armkit import load_arm
from armkit.model import DEFAULT_ACCELERATION
from armkit.torque_budget import SAFE_FRACTION, torque_budget
from labs.common import provenance, write_result
from labs.plots import ACCENT, RAMP, figure, save

SEED = 0
SAMPLES = 4000
PAYLOADS_KG = (0.0, 0.05, 0.1)


def main() -> None:
    arm = load_arm()
    rows: list[dict[str, Any]] = []
    for payload in PAYLOADS_KG:
        for joint in torque_budget(arm, payload, SAMPLES, DEFAULT_ACCELERATION, SEED):
            rows.append(
                {
                    "payload_kg": payload,
                    "joint": joint.joint,
                    "stall_torque_nm": joint.stall_torque,
                    "worst_static_torque_nm": joint.worst_static_torque,
                    "worst_dynamic_torque_nm": joint.worst_dynamic_torque,
                    "static_fraction_of_stall": joint.static_fraction,
                }
            )
    write_result(
        "torque_budget",
        {
            **provenance("calculated", SEED, ("numpy",)),
            "poses": SAMPLES + 1,
            "acceleration_limit_rad_s2": DEFAULT_ACCELERATION,
            "assumed_safe_fraction": SAFE_FRACTION,
            "rows": rows,
        },
    )

    fig, (ax,) = figure(width=7.5, height=4.2)
    names = [n.replace("_", " ") for n in arm.names]
    x = np.arange(len(names))
    width = 0.26
    for i, (payload, shade) in enumerate(zip(PAYLOADS_KG, RAMP, strict=True)):
        values = [100 * r["static_fraction_of_stall"] for r in rows if r["payload_kg"] == payload]
        label = "no payload" if payload == 0 else f"{payload * 1000:.0f} g payload"
        bars = ax.bar(x + (i - 1) * width, values, width - 0.02, color=shade, label=label)
        ax.bar_label(bars, fmt="%.0f", padding=2, fontsize=8)
    ax.axhline(
        100 * SAFE_FRACTION,
        color=ACCENT,
        linewidth=1.5,
        label=f"assumed safe continuous load ({SAFE_FRACTION:.0%})",
    )
    ax.set_xticks(x, names)
    ax.set_ylabel("worst holding torque, % of stall")
    ax.grid(axis="x", visible=False)
    fig.legend(loc="outside upper center", ncols=2)
    save(fig, "torque_budget")
    for r in rows:
        print(f"{r['payload_kg']:.2f} {r['joint']:12s} {r['static_fraction_of_stall']:.1%}")


if __name__ == "__main__":
    main()
