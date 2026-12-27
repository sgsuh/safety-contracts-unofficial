"""Draw stored synthesis results in the style of Figs. 1, 3 and 4 of the paper."""

import argparse
import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from shapely import Polygon

from safety_contracts.parameters import Scenario
from safety_contracts.synthesis import LOG_LIKELIHOOD_THRESHOLD
from safety_contracts.visualization import (
    EGO_COLOR,
    draw_contract,
    draw_road,
    draw_trajectories,
    draw_vehicles,
)

CASES = {
    ("strict", "normal"): ("black", "-"),
    ("relaxed", "normal"): ("#b030b0", "-"),
    ("strict", "aggressive"): ("black", "--"),
    ("relaxed", "aggressive"): ("#b030b0", "--"),
}
# Approximate values read off Fig. 4 of the paper.
PAPER = {
    ("strict", "normal"): [-224, -217, -228, -254, -292, -326],
    ("relaxed", "normal"): [
        *(-224, -224, -224, -229, -241, -234, -252, -259, -260, -266, -278, -283, -294, -278, -311),
    ],
    ("strict", "aggressive"): [-224, -217, -217, -214, -219],
    ("relaxed", "aggressive"): [
        *(-224, -224, -224, -222, -211, -211, -204, -204, -224, -211, -211, -212, -207, -205, -198),
    ],
}


def draw_iteration(ax, scenario, iteration, trajectories):
    """Contract and traffic at the last time step."""
    states = np.array(iteration["states"])
    draw_road(ax, scenario, x_max=115)
    regions = iteration["regions"]
    complete = len(regions) == scenario.steps + 1 and regions[-1]
    if complete:
        draw_contract(ax, Polygon(regions[-1]))
    if trajectories:
        draw_trajectories(ax, states[: iteration["collision_step"] + 1])
    draw_vehicles(ax, states[-1], scenario)
    if not complete:
        t = (len(regions) - 1) * scenario.dt
        ax.text(57, 1.7, f"contract empty from t = {t:.1f} s", ha="center", va="center")


def plot_iterations(results, output):
    """Counterpart of Fig. 1: relaxed rules, normal driving."""
    iterations = results["relaxed", "normal"]["iterations"]
    shown = [i for i in (2, 3, 7, 14) if i < len(iterations)]
    fig, axes = plt.subplots(len(shown), 1, figsize=(10, 1.75 * len(shown)), layout="constrained")
    for ax, i in zip(axes, shown, strict=True):
        draw_iteration(ax, Scenario(), iterations[i], trajectories=True)
        area = iterations[i]["final_area"]
        ax.set_title(f"iteration {i}: J = {iterations[i]['cost']:.1f}, area = {area:.0f} m²")
    fig.savefig(output / "iterations.png", dpi=110)


def plot_cases(results, output, index=4):
    """Counterpart of Fig. 3: all cases at the same iteration."""
    fig, axes = plt.subplots(4, 1, figsize=(10, 7), layout="constrained")
    order = [(r, d) for r in ("relaxed", "strict") for d in ("normal", "aggressive")]
    for ax, case in zip(axes, order, strict=True):
        iterations = results[case]["iterations"]
        i = min(index, len(iterations) - 1)
        draw_iteration(ax, Scenario(), iterations[i], trajectories=False)
        note = "" if i == index else " (last)"
        area = iterations[i]["final_area"]
        ax.set_title(f"{case[0]} rules, {case[1]} driving, iteration {i}{note}: {area:.0f} m²")
    fig.savefig(output / "cases.png", dpi=110)


def plot_likelihoods(results, output):
    """Counterpart of Fig. 4."""
    fig, axes = plt.subplots(1, 2, figsize=(11, 4), sharey=True, layout="constrained")
    ours = {c: [i["log_likelihood"] for i in r["iterations"]] for c, r in results.items()}
    empty = {c for c, r in results.items() if r["stop_reason"] == "empty contract"}
    panels = (
        ("this implementation", ours, empty),
        ("paper (read off Fig. 4)", PAPER, {c for c in PAPER if c[1] == "aggressive"}),
    )
    for ax, (title, curves, ends_empty) in zip(axes, panels, strict=True):
        for case, (color, style) in CASES.items():
            values = curves[case]
            ax.plot(values, color=color, ls=style, label=f"{case[0]} rules, {case[1]}")
            if case in ends_empty:
                ax.plot(len(values) - 1, values[-1], "x", color="red", ms=9, mew=2.5)
        ax.axhline(LOG_LIKELIHOOD_THRESHOLD, color="green", ls=":", lw=2)
        ax.set(title=title, xlabel="iteration")
        ax.grid(alpha=0.3)
    axes[0].set_ylabel("normalized log-likelihood")
    fig.legend(
        *axes[0].get_legend_handles_labels(), ncols=4, fontsize=9, loc="outside lower center"
    )
    fig.savefig(output / "likelihood.png", dpi=110)


def plot_areas(results, output):
    fig, ax = plt.subplots(figsize=(7, 3.6), layout="constrained")
    for case, (color, style) in CASES.items():
        result = results[case]
        initial = Polygon(result["initial_regions"][-1]).area
        areas = [initial, *(i["final_area"] for i in result["iterations"])]
        ax.semilogy(np.maximum(areas, 1), color=color, ls=style, label=f"{case[0]}, {case[1]}")
    ax.axhline(1, color=EGO_COLOR, lw=0.8)
    ax.set(xlabel="contract updates", ylabel="final safe area [m²], 1 = empty")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    fig.savefig(output / "areas.png", dpi=110)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, default=Path("outputs/synthesis"))
    parser.add_argument("--output", type=Path, default=Path("docs/images"))
    args = parser.parse_args()
    results = {c: json.loads((args.input / f"{c[0]}_{c[1]}.json").read_text()) for c in CASES}
    args.output.mkdir(parents=True, exist_ok=True)
    for plot in (plot_iterations, plot_cases, plot_likelihoods, plot_areas):
        plot(results, args.output)
    for (rules, driver), result in results.items():
        print(
            f"{rules} {driver}: {len(result['iterations'])} counterexamples, "
            f"{result['stop_reason']}, goal reachable {result['goal_reachable']}"
        )


if __name__ == "__main__":
    main()
