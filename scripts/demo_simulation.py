"""Simulate random traffic for both driving styles, print statistics and save a figure."""

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from safety_contracts.geometry import halfspaces_to_polygon
from safety_contracts.parameters import AGGRESSIVE, NORMAL, Scenario
from safety_contracts.simulation import (
    first_collision,
    normalized_log_likelihood,
    sample_disturbances,
    simulate,
)
from safety_contracts.visualization import (
    draw_contract,
    draw_road,
    draw_trajectories,
    draw_vehicles,
)

SAMPLES = 1000
SHOWN = 25
OUTPUT = Path("outputs/simulation.png")


def main():
    styles = {"normal": NORMAL, "aggressive": AGGRESSIVE}
    fig, axes = plt.subplots(3, 1, figsize=(11, 6.5), layout="constrained")
    for ax, (name, driver) in zip(axes[:2], styles.items(), strict=True):
        scenario = Scenario(driver=driver)
        w = sample_disturbances(scenario, SAMPLES, np.random.default_rng(0))
        rollout = simulate(scenario, w)
        hits = first_collision(rollout.states, scenario) >= 0
        lateral = rollout.states[:, -1, 1:, 1]
        log_p = normalized_log_likelihood(w, scenario)
        off_road = np.abs(rollout.states[:, :, 1:, 1]).max(axis=1) > scenario.road.lane_width
        print(
            f"{name}: collisions rear {hits[:, 0].mean():.1%}, front {hits[:, 1].mean():.1%}; "
            f"final lateral std {lateral.std(axis=0).round(2)} m; "
            f"traffic center off road {off_road.any(axis=1).mean():.1%}; "
            f"normalized log-likelihood {log_p.mean():.0f} +- {log_p.std():.0f}"
        )
        draw_road(ax, scenario, x_max=120)
        for states in rollout.states[:SHOWN]:
            draw_trajectories(ax, states, alpha=0.35, lw=0.8)
        ax.set_title(f"{SHOWN} random rollouts, {name} driving")

    scenario = Scenario()
    states = simulate(scenario, np.zeros_like(w[0])).states[0]
    step = 30
    rear, front = states[step, 1:, 0]
    margin = scenario.vehicle.length
    half_road = scenario.road.lane_width - 1
    polygon = halfspaces_to_polygon(
        [[-1, 0.2], [1, 0.2]],
        [-(rear + margin), front - margin],
        (0, -half_road, 120, half_road),
    )
    draw_road(axes[2], scenario, x_max=120)
    draw_contract(axes[2], polygon, label="hand-made example contract")
    draw_trajectories(axes[2], states)
    draw_vehicles(axes[2], states[step], scenario)
    axes[2].set_title(f"Undisturbed traffic at t = {step * scenario.dt:.1f} s")
    axes[2].legend(loc="upper right", ncols=3, fontsize=8)

    OUTPUT.parent.mkdir(exist_ok=True)
    fig.savefig(OUTPUT, dpi=130)
    print(f"saved {OUTPUT}")


if __name__ == "__main__":
    main()
