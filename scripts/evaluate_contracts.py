"""Collision rates of ego plans with and without contracts, for normal driving.

Needs the results of scripts/run_synthesis.py, see docs/results.md.
"""

import argparse
import json
from pathlib import Path

import numpy as np

from safety_contracts.contract import Contract
from safety_contracts.evaluation import Planner, drive, sample_targets, smooth_disturbances
from safety_contracts.falsification import make_pool
from safety_contracts.parameters import Scenario
from safety_contracts.rules import RELAXED, STRICT, initial_contract
from safety_contracts.simulation import sample_disturbances


def load(path: Path) -> Contract:
    return Contract.from_dict(json.loads(path.read_text())["contract"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plans", type=int, default=60)
    parser.add_argument("--samples", type=int, default=500)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--input", type=Path, default=Path("outputs"))
    args = parser.parse_args()

    scenario = Scenario()
    rng = np.random.default_rng(args.seed)
    targets = sample_targets(scenario, args.plans, rng)
    noise = sample_disturbances(scenario, args.samples, rng)
    # All contracts face the same targets and the same disturbances.
    traffic = {
        "no disturbance": 0 * noise[:1],
        "noise, 0.3 std": 0.3 * noise,
        "noise, 1 std": noise,
        "smooth, J = 40": smooth_disturbances(scenario, args.samples, 40, rng),
        "smooth, J = 160": smooth_disturbances(scenario, args.samples, 160, rng),
    }
    contracts = {
        "none": Contract.unrestricted(scenario.steps),
        "relaxed, rules only": initial_contract(scenario, RELAXED),
        "relaxed, synthesized": load(args.input / "synthesis/relaxed_normal.json"),
        "strict, rules only": initial_contract(scenario, STRICT),
        "strict, synthesized": load(args.input / "synthesis/strict_normal.json"),
        "strict, no final update": load(args.input / "no_final_update/strict_normal.json"),
    }
    print("any = all collisions, reg = among samples in which the traffic kept its limits,")
    print("+btw = collisions seen only between time steps, ± = standard error over the plans\n")
    records = []
    with make_pool(args.workers) as pool:
        for goal in (False, True):
            for name, contract in contracts.items():
                planner = Planner(scenario, contract, goal)
                plans = [p for p in map(planner.plan, targets) if p is not None]
                kind = "to the goal" if goal else "varied"
                print(f"{kind}, contract {name}: {len(plans)} of {len(targets)} plans found")
                if not plans:
                    continue
                excess = max(contract.violation(p.states) for p in plans)
                if excess > 1e-4:
                    raise RuntimeError(f"A plan violates its contract by {excess}")
                for label, w in traffic.items():
                    futures = [pool.submit(drive, scenario, p, w) for p in plans]
                    results = [f.result() for f in futures]
                    hit, steps, regular = (
                        np.array([getattr(r, key) for r in results])
                        for key in ("anytime", "at_steps", "regular")
                    )
                    error = hit.mean(axis=1).std(ddof=1) / np.sqrt(len(plans))
                    record = {
                        "ego": kind,
                        "contract": name,
                        "traffic": label,
                        "rate": hit.mean(),
                        "standard_error": error,
                        "regular_share": regular.mean(),
                        "regular_rate": hit[regular].mean() if regular.any() else None,
                        "regular_collisions": int(hit[regular].sum()),
                        "between_steps_only": (hit & ~steps).mean(),
                    }
                    records.append(record)
                    print(
                        f"  {label:16} any {hit.mean():7.3%} ±{error:.2%}   "
                        f"reg {record['regular_rate'] or 0:7.3%} "
                        f"({record['regular_collisions']} of {regular.sum()})   "
                        f"+btw {record['between_steps_only']:.3%}",
                        flush=True,
                    )
    path = args.input / "evaluation.json"
    path.write_text(json.dumps(records, indent=1))
    print(f"saved {path}")


if __name__ == "__main__":
    main()
