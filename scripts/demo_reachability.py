"""Show how one counterexample changes the safe reachable sets and the next counterexample."""

import time
from pathlib import Path

import matplotlib.pyplot as plt
from shapely import MultiPoint

from safety_contracts.contract import Contract
from safety_contracts.falsification import find_counterexample
from safety_contracts.parameters import Scenario
from safety_contracts.reachability import update_contract
from safety_contracts.visualization import draw_contract, draw_road, draw_vehicles

OUTPUT = Path("outputs/reachability.png")
STEPS = (15, 30, 45, 60)


def main():
    scenario = Scenario()
    contract = Contract.unrestricted(scenario.steps)
    before = update_contract(scenario, contract)
    first, _ = find_counterexample(scenario, contract)
    start = time.perf_counter()
    after = update_contract(scenario, contract, first.states[: first.collision_step + 1, 1:])
    print(f"contract update: {time.perf_counter() - start:.2f} s, empty: {after.is_empty}")
    second, _ = find_counterexample(scenario, after.contract)
    print(f"first counterexample:  vehicle {first.vehicle}, J = {first.cost:.2f}")
    if second is None:
        print("second counterexample: none found")
    else:
        print(f"second counterexample: vehicle {second.vehicle}, J = {second.cost:.2f}")
    print(f"goal reachable: {after.reaches(scenario.ego_goal)}")

    fig, axes = plt.subplots(len(STEPS), 1, figsize=(11, 8), layout="constrained")
    for ax, k in zip(axes, STEPS, strict=True):
        draw_road(ax, scenario, x_max=120)
        full = MultiPoint(before.safe_sets[k].vertices[:, :2]).convex_hull
        ax.plot(*full.exterior.xy, color="0.35", ls="--", lw=1, label="reachable")
        if k < len(after.safe_sets) and not after.safe_sets[k].is_empty:
            draw_contract(ax, after.safe_sets[k].footprint(), label="safe reachable")
        draw_vehicles(ax, first.states[k], scenario)
        areas = [r.safe_sets[k].footprint().area for r in (before, after) if k < len(r.safe_sets)]
        ax.set_title(
            f"t = {k * scenario.dt:.1f} s, area {' -> '.join(f'{a:.0f}' for a in areas)} m²"
        )
    axes[0].legend(loc="upper right", ncols=4, fontsize=8)
    OUTPUT.parent.mkdir(exist_ok=True)
    fig.savefig(OUTPUT, dpi=130)
    print(f"saved {OUTPUT}")


if __name__ == "__main__":
    main()
