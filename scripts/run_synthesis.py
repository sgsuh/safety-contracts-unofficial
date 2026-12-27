"""Synthesize a contract for one rule set and driving style and store the history as JSON."""

import argparse
import time
from dataclasses import replace
from pathlib import Path

from safety_contracts.parameters import AGGRESSIVE, NORMAL, Scenario
from safety_contracts.rules import RELAXED, STRICT
from safety_contracts.synthesis import synthesize

RULES = {"strict": STRICT, "relaxed": RELAXED}
DRIVERS = {"normal": NORMAL, "aggressive": AGGRESSIVE}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("rules", choices=RULES)
    parser.add_argument("driver", choices=DRIVERS)
    parser.add_argument("--max-iterations", type=int, default=30)
    parser.add_argument("--time-gap", type=float, help="safe gap to other cars in seconds")
    parser.add_argument(
        "--skip-final-update",
        action="store_true",
        help="do not update the contract with the last counterexample, unlike the paper",
    )
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--output", type=Path, default=Path("outputs/synthesis"))
    args = parser.parse_args()
    rules = RULES[args.rules]
    if args.time_gap is not None:
        rules = replace(rules, safe_time_gap=args.time_gap)

    start = time.perf_counter()

    def report(index, iteration):
        c = iteration.counterexample
        print(
            f"{time.perf_counter() - start:6.1f} s  iteration {index}: vehicle {c.vehicle}, "
            f"step {c.collision_step}, J = {c.cost:.2f}, "
            f"log-likelihood = {c.log_likelihood:.1f}, area = {iteration.final_area:.1f} m²",
            flush=True,
        )

    result = synthesize(
        Scenario(driver=DRIVERS[args.driver]),
        rules,
        max_iterations=args.max_iterations,
        workers=args.workers,
        final_update=not args.skip_final_update,
        on_iteration=report,
    )
    path = args.output / f"{args.rules}_{args.driver}.json"
    result.save(path)
    print(
        f"{args.rules} rules, {args.driver} driving: stopped with '{result.stop_reason}' after "
        f"{len(result.iterations)} counterexamples, goal reachable: {result.goal_reachable}, "
        f"success: {result.success}; saved {path}"
    )


if __name__ == "__main__":
    main()
