"""Contracts after one counterexample for both rule sets and driving styles, as in Fig. 3."""

from pathlib import Path

import matplotlib.pyplot as plt

from safety_contracts.falsification import find_counterexample
from safety_contracts.parameters import AGGRESSIVE, NORMAL, Scenario
from safety_contracts.reachability import update_contract
from safety_contracts.rules import RELAXED, STRICT, initial_contract
from safety_contracts.visualization import draw_contract, draw_road, draw_vehicles

OUTPUT = Path("outputs/rules.png")


def main():
    fig, axes = plt.subplots(4, 1, figsize=(11, 8), layout="constrained")
    cases = [
        (f"{rule_name} rules, {driver_name} driving", rules, driver)
        for rule_name, rules in {"relaxed": RELAXED, "strict": STRICT}.items()
        for driver_name, driver in {"normal": NORMAL, "aggressive": AGGRESSIVE}.items()
    ]
    for ax, (name, rules, driver) in zip(axes, cases, strict=True):
        scenario = Scenario(driver=driver)
        k = scenario.steps
        contract = initial_contract(scenario, rules)
        first, _ = find_counterexample(scenario, contract, collision_steps=(k,))
        result = update_contract(scenario, contract, first.states[:, 1:], rules)
        draw_road(ax, scenario, x_max=120)
        draw_vehicles(ax, first.states[k], scenario)
        if result.is_empty:
            summary = f"empty at step {len(result.safe_sets) - 1}"
        else:
            region = result.safe_sets[k].footprint()
            draw_contract(ax, region)
            second, _ = find_counterexample(scenario, result.contract, collision_steps=(k,))
            cost = "none" if second is None else f"{second.cost:.2f}"
            summary = (
                f"area {region.area:.0f} m², J {first.cost:.2f} -> {cost}, "
                f"goal reachable: {result.reaches(scenario.ego_goal)}"
            )
        ax.set_title(f"{name}: {summary}")
        print(f"{name}: {summary}")
    OUTPUT.parent.mkdir(exist_ok=True)
    fig.savefig(OUTPUT, dpi=130)
    print(f"saved {OUTPUT}")


if __name__ == "__main__":
    main()
