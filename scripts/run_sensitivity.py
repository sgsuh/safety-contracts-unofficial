"""Repeat the synthesis with other values for the parameters that the paper does not give.

One parameter is changed at a time. Finished runs are stored and skipped the next time.
"""

import argparse
import json
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
from pathlib import Path

from safety_contracts.falsification import COLLISION_STEPS
from safety_contracts.parameters import AGGRESSIVE, Box, Scenario
from safety_contracts.rules import RELAXED, STRICT
from safety_contracts.synthesis import EMPTY, LOG_LIKELIHOOD_THRESHOLD, UNLIKELY, synthesize

RULES = {"relaxed": RELAXED, "strict": STRICT}
THRESHOLDS = (-265.0, -285.0, -305.0, -325.0, -345.0)


def ego_speed(low, high):
    base = Scenario().ego_initial
    box = Box((*base.lower[:3], low), (*base.upper[:3], high))
    return {"scenario": {"ego_initial": box}}


def traffic_speed(speed):
    cars = tuple((*car[:3], speed) for car in Scenario().traffic_initial)
    return {"scenario": {"traffic_initial": cars}}


def ego_inputs(steer, braking, accel):
    return {"scenario": {"ego_input_lower": (-steer, -braking), "ego_input_upper": (steer, accel)}}


VARIANTS = {
    # The lowest threshold also gives the results for all higher ones.
    "base": {"threshold": min(THRESHOLDS)},
    "ego speed 8-10 m/s": ego_speed(8.0, 10.0),
    "ego speed 10-12 m/s": ego_speed(10.0, 12.0),
    "traffic speed 9 m/s": traffic_speed(9.0),
    "traffic speed 11 m/s": traffic_speed(11.0),
    "ego steering 0.10 rad": ego_inputs(0.10, 6.0, 3.0),
    "ego steering 0.20 rad": ego_inputs(0.20, 6.0, 3.0),
    "ego acceleration -4..2 m/s²": ego_inputs(0.15, 4.0, 2.0),
    "ego acceleration -8..4 m/s²": ego_inputs(0.15, 8.0, 4.0),
    "collision step 60 only": {"collision_steps": (60,)},
    "5 collision steps": {"collision_steps": (12, 24, 36, 48, 60)},
}
AGGRESSIVE_GAPS = {f"time gap {gap} s": gap for gap in (0.25, 1.0)}


def file_name(case, variant):
    text = f"{case} {variant}".replace("²", "2").replace("/", "")
    return "_".join(text.split()) + ".json"


def run(case, variant, output, workers):
    path = output / file_name(case, variant)
    if path.exists():
        return
    if case == "aggressive":
        rules = replace(RELAXED, safe_time_gap=AGGRESSIVE_GAPS[variant])
        result = synthesize(Scenario(driver=AGGRESSIVE), rules, max_iterations=80, workers=workers)
    else:
        options = VARIANTS[variant]
        result = synthesize(
            Scenario(**options.get("scenario", {})),
            RULES[case],
            threshold=options.get("threshold", LOG_LIKELIHOOD_THRESHOLD),
            collision_steps=options.get("collision_steps", COLLISION_STEPS),
            max_iterations=40,
            workers=workers,
        )
    result.save(path)
    print(f"{case}, {variant}: {len(result.iterations)}, {result.stop_reason}", flush=True)


def outcome(iterations, stop_reason, threshold=LOG_LIKELIHOOD_THRESHOLD):
    """Count, outcome and areas for a threshold that is not below the one of the run."""
    for n, iteration in enumerate(iterations):
        if iteration["log_likelihood"] < threshold:
            iterations = iterations[: n + 1]
            if iteration["final_area"] > 0:
                stop_reason = UNLIKELY
            break
    last = iterations[-1]
    result = {
        "counterexamples": len(iterations),
        "outcome": stop_reason,
        "area": last["final_area"],
        "goal": last["goal_reachable"],
    }
    if last["log_likelihood"] < threshold and len(iterations) > 1:
        # What remains without the final update.
        result |= {
            "area_without": iterations[-2]["final_area"],
            "goal_without": iterations[-2]["goal_reachable"],
        }
    return result


def describe(r):
    def goal(reachable):
        return "goal" if reachable else "no goal"

    if r["outcome"] == EMPTY:
        text = f"{r['counterexamples']}, empty"
    else:
        text = f"{r['counterexamples']}, {r['area']:.1f} m², {goal(r['goal'])}"
        if r["outcome"] != UNLIKELY:
            text += f" ({r['outcome']})"
    if "area_without" in r:
        text += f" / {r['area_without']:.1f} m², {goal(r['goal_without'])}"
    return text


def summarize(output):
    """Print Markdown tables: result, then the result without the final update."""

    def load(case, variant):
        data = json.loads((output / file_name(case, variant)).read_text())
        return data["iterations"], data["stop_reason"]

    print("\n| Change | Relaxed | Strict |\n|---|---|---|")
    for variant in VARIANTS:
        cells = [describe(outcome(*load(case, variant))) for case in RULES]
        print(f"| {variant} | {cells[0]} | {cells[1]} |")
    print("\n| Threshold | Relaxed | Strict |\n|---|---|---|")
    for threshold in THRESHOLDS:
        cells = [describe(outcome(*load(case, "base"), threshold)) for case in RULES]
        print(f"| {threshold:.0f} | {cells[0]} | {cells[1]} |")
    print("\n| Relaxed rules, aggressive driving | Result |\n|---|---|")
    for variant in AGGRESSIVE_GAPS:
        print(f"| {variant} | {describe(outcome(*load('aggressive', variant)))} |")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("outputs/sensitivity"))
    parser.add_argument("--jobs", type=int, default=2, help="synthesis runs at the same time")
    parser.add_argument("--workers", type=int, default=8, help="processes per run, 1 GB each")
    args = parser.parse_args()
    runs = [(case, variant) for variant in VARIANTS for case in RULES]
    runs += [("aggressive", variant) for variant in AGGRESSIVE_GAPS]
    with ThreadPoolExecutor(args.jobs) as pool:
        futures = [pool.submit(run, *r, args.output, args.workers) for r in runs]
        for future in futures:
            future.result()
    summarize(args.output)


if __name__ == "__main__":
    main()
