"""Find the most likely collisions without a contract and with a simple hand-made one."""

import time
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from safety_contracts.contract import Contract
from safety_contracts.falsification import find_counterexample
from safety_contracts.geometry import halfspaces_to_polygon
from safety_contracts.parameters import AGGRESSIVE, NORMAL, Scenario
from safety_contracts.simulation import simulate
from safety_contracts.visualization import (
    draw_contract,
    draw_road,
    draw_trajectories,
    draw_vehicles,
)

OUTPUT = Path("outputs/falsification.png")


def keep_distance(scenario: Scenario, gap: float) -> Contract:
    """Keep the ego between the undisturbed positions of both cars, with a bumper gap."""
    traffic = simulate(scenario, np.zeros((scenario.steps + 1, 4))).states[0, :, 1:, 0]
    margin = scenario.vehicle.length + gap
    contract = Contract.unrestricted(scenario.steps)
    for k in range(1, scenario.steps + 1):
        contract = contract.with_halfspace(k, [-1, 0, 0, 0], -(traffic[k, 0] + margin))
        contract = contract.with_halfspace(k, [1, 0, 0, 0], traffic[k, 1] - margin)
    return contract


def main():
    cases = []
    for name, driver in {"normal": NORMAL, "aggressive": AGGRESSIVE}.items():
        scenario = Scenario(driver=driver)
        cases.append((f"{name}, no contract", scenario, Contract.unrestricted(scenario.steps)))
        cases.append((f"{name}, 2 m gap contract", scenario, keep_distance(scenario, 2.0)))

    fig, axes = plt.subplots(len(cases), 1, figsize=(11, 8.5), layout="constrained")
    for ax, (name, scenario, contract) in zip(axes, cases, strict=True):
        start = time.perf_counter()
        best, attempts = find_counterexample(scenario, contract)
        print(f"{name} ({time.perf_counter() - start:.1f} s)")
        for i, k in sorted({(a.vehicle, a.collision_step) for a in attempts}):
            group = [a for a in attempts if (a.vehicle, a.collision_step) == (i, k)]
            costs = [f"{a.counterexample.cost:.2f}" if a.counterexample else "-" for a in group]
            failures = {a.status for a in group if a.counterexample is None}
            print(f"  vehicle {i}, step {k}: J = {', '.join(costs)} {failures or ''}")
        draw_road(ax, scenario, x_max=110)
        ax.set_title(f"{name}: none found")
        if best is None:
            continue
        k = best.collision_step
        if len(contract.offsets[k]):
            y_max = scenario.max_lateral_position
            draw_contract(
                ax,
                halfspaces_to_polygon(
                    contract.normals[k][:, :2], contract.offsets[k], (0, -y_max, 110, y_max)
                ),
            )
        draw_trajectories(ax, best.states[: k + 1])
        draw_vehicles(ax, best.states[k], scenario)
        ax.set_title(
            f"{name}: collision at t = {k * scenario.dt:.1f} s, "
            f"J = {best.cost:.1f}, log-likelihood = {best.log_likelihood:.1f}"
        )
    OUTPUT.parent.mkdir(exist_ok=True)
    fig.savefig(OUTPUT, dpi=130)
    print(f"saved {OUTPUT}")


if __name__ == "__main__":
    main()
