from pathlib import Path
from typing import Iterable

import matplotlib.pyplot as plt
import numpy as np
from internal_forces import (
    PointLoad,
    calculate_sections,
    section_positions,
)

NAMES = (
    r"$N(x)$ — normalkraft",
    r"$T_y(x)$ — tvärkraft i $y$",
    r"$T_z(x)$ — tvärkraft i $z$",
    r"$M_x(x)$ — vridmoment",
    r"$M_y(x)$ — böjmoment kring $y$",
    r"$M_z(x)$ — böjmoment kring $z$",
)

def plot_axle_sections(
    shaft,
    loads: Iterable[PointLoad],
    *,
    case_name: str = "Bakaxel",
    output_path: str | Path | None = None,
    samples_per_interval: int = 100,
    show: bool = False,
):
    loads = list(loads)

    L = float(shaft.track_width)
    bb = float(shaft.brake_position)
    bl = float(shaft.bearing_position)
    knots = np.array([0, bb, bl, L / 2, L - bl, L - bb, L])
    xs = section_positions(shaft, samples_per_interval=samples_per_interval)
    sections = calculate_sections(xs, loads)

    fig, axes = plt.subplots(
        3, 2, figsize=(13.2, 10.6), sharex=True, constrained_layout=True
    )
    fig.suptitle(
        f"Bakaxelns snittstorheter  |  {case_name}", fontsize=17, fontweight="bold"
    )

    layout_cols = (0, 1, 2, 3, 4, 5)

    for col, ax in zip(layout_cols, axes.flat):
        curve = sections[:, col]
        if col < 3:
            plotted = curve / 1000.0  # N -> kN
            unit = "kN"
        else:
            plotted = curve  # N*m
            unit = "N·m"

        line_color = "C0"
        for interval in range(6):
            a = interval * samples_per_interval
            b = (interval + 1) * samples_per_interval
            ax.plot(xs[a:b], plotted[a:b], linewidth=2.25, color=line_color)

        ax.axhline(0, linewidth=0.85, alpha=0.70)
        for p in knots[1:-1]:
            ax.axvline(p, linestyle="--", linewidth=0.8, alpha=0.35)

        ax.set_title(NAMES[col], fontsize=12, pad=8)
        ax.set_ylabel(unit)
        ax.grid(alpha=0.17)
        ax.tick_params(axis="both", labelsize=9)
        ax.margins(x=0.025, y=0.15)
        ax.set_xlim(0, L)

        for interval in range(5):
            left_idx = (interval + 1) * samples_per_interval - 1
            right_idx = (interval + 1) * samples_per_interval
            left_y, right_y = plotted[left_idx], plotted[right_idx]
            scale = max(1.0, float(np.max(np.abs(plotted))))
            if abs(left_y - right_y) > 1e-8 * scale:
                xx = knots[interval + 1]
                ax.plot(
                    [xx, xx],
                    [left_y, right_y],
                    linestyle=":",
                    linewidth=1.1,
                    alpha=0.65,
                    color=line_color,
                )

    for ax in axes[-1, :]:
        ax.set_xlabel("Position längs axeln, x [m]")
        displayed_ticks = [0.0, bl, L / 2, L - bl, L]
        ax.set_xticks(displayed_ticks)
        ax.set_xticklabels([f"{p:.2f}" for p in displayed_ticks])

    fig.supxlabel(
        "Streckade linjer: bromsskivor, lager och motor. "
        "Prickade vertikala linjer: språng vid punktlast/punktmoment.",
        fontsize=9,
    )

    if output_path is not None:
        output_path = Path(output_path)
        output_path.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(output_path, dpi=190, bbox_inches="tight")

    if show:
        plt.show()
    return fig, axes
