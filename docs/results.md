# Results

Comparison with Section 5 of the paper, for two rule sets and two driving styles. Many parameters are
not given in the paper and were chosen or read off its figures ([formulation.md](formulation.md),
section 8), so agreement in numbers is partly luck. The trends are what can be compared.

## Outcome of the four cases

| Rules | Driving | Counterexamples | Outcome | Paper |
|---|---|---|---|---|
| relaxed | normal | 17 | below the threshold, goal reachable | 14, below the threshold |
| strict | normal | 2 | below the threshold, **goal not reachable** | 5, below the threshold |
| strict | aggressive | 4 | empty contract | empty contract |
| relaxed | aggressive | 38 | empty contract | empty contract, about 15 in Fig. 4 |

![Likelihood of the counterexamples](images/likelihood.png)

The red crosses mark empty contracts, the dotted line is the threshold.

![Area of the safe set at the last time step](images/areas.png)

## What agrees

- Every case ends the same way as in the paper: normal driving falls below the likelihood threshold,
  aggressive driving ends with an empty contract.
- Contracts shrink with every update, and strict rules give much smaller ones.
- With relaxed rules, the likelihood falls much more slowly for aggressive driving.
- Strict rules need far fewer counterexamples than relaxed ones.

## What differs

- **Strict rules, normal driving do not give a usable contract.** The goal is still reachable after
  the first update. The second counterexample is already below the threshold, but Algorithm 1 also
  updates the contract with it, and this last update removes the goal
  ([see below](#skipping-the-final-update)).
- **The likelihood falls for aggressive driving as well**, to -270 (relaxed) and -276 (strict), while
  it stays between -225 and -198 in the paper. Part of this seems to be a matter of definition. The
  largest possible value over all 61 time steps is -224.2, so the paper probably sums over fewer
  steps ([formulation.md](formulation.md), section 4). Summed until the first overlap (middle panel),
  our curves also exceed -224.2, are no longer monotone, and stay near -220 for the first 20
  iterations with relaxed rules and aggressive driving. The guess does not explain everything: our
  curve has spikes from early collisions, up to -134, and still falls towards the end.
- **The threshold** of -305 is applied to the sum over all time steps. Summed until the first overlap,
  the last value for relaxed rules and normal driving would be -303.7, so at least one more
  counterexample would have been needed. The other outcomes would not change.
- **Counterexample counts** differ, most of all for relaxed rules and aggressive driving. There, 36 of
  the 38 counterexamples involve the rear car and push the contract forward in small steps, until a
  braking front car blocks what is left.
- **Aggressive driving does not give a smaller contract at equal iterations.** The paper reports
  smaller contracts in Fig. 3. Here the areas are larger at first, and smaller only from the 15th
  update on for relaxed rules.

![Contracts of all cases, counterpart of Fig. 3](images/cases.png)

![Iterations for relaxed rules and normal driving, counterpart of Fig. 1](images/iterations.png)

## Sensitivity to the safe time gap

The time gap of rules 2 and 3 is not given in the paper; 0.5 s is our choice. The table shows the
number of counterexamples and the outcome.

| Case | 0.25 s | 0.5 s | 1.0 s |
|---|---|---|---|
| relaxed, normal | 17, goal reachable | 17, goal reachable | 17, goal not reachable |
| strict, normal | 4, goal reachable | 2, goal not reachable | 1, empty |
| strict, aggressive | 8, empty | 4, empty | 1, empty |

The strict cases depend strongly on this value. With 0.25 s, strict rules and normal driving succeed
after 4 counterexamples, close to the 5 of the paper. This is not evidence that the authors used
0.25 s. Relaxed rules with aggressive driving were not run for other gaps.

## Skipping the final update

The synthesis stops once the most likely counterexample is below the threshold. The contract at that
point already meets the goal of the synthesis, yet Algorithm 1 tightens it once more. The option
`--skip-final-update` leaves this out. The default follows the paper.

| Case | With final update (paper) | Without |
|---|---|---|
| strict, normal, 0.5 s | 6.6 m², goal not reachable | 18.3 m², **goal reachable** |
| strict, normal, 0.25 s | 17.0 m², goal reachable | 23.1 m², goal reachable |
| relaxed, normal, 0.5 s | 81.5 m², goal reachable | 82.2 m², goal reachable |
| strict, aggressive, 0.25 s | empty | 0.1 m², goal not reachable |

The areas are those of the safe set at the last time step. The other two cases with aggressive
driving become empty before the threshold is reached, so the option does not affect them.

The price is that the contract still allows the last collision found. For strict rules and normal
driving, that collision has J = 207, against a threshold of 161.5. A search over 12 collision times
instead of 4 found no more likely one. How acceptable this is depends on the threshold, which is
itself uncertain.

## Limits

- Falsification is a local search over 4 collision times and 6 initial guesses. A missed collision is
  possible, so a finished synthesis is not a proof of safety.
- Safety holds at the time steps only, for the traffic trajectories of the counterexamples.
- The likelihood threshold compares densities. It is not a bound on the probability of a collision.
- Small numerical changes can alter the sequence of counterexamples. An earlier version of the solver
  setup needed 3 instead of 4 for strict rules and aggressive driving.
- Each case was run with one scenario and one set of parameters, apart from the time gap.

## Reproducing

```sh
docker compose run --rm dev python scripts/run_synthesis.py relaxed normal
docker compose run --rm dev python scripts/run_synthesis.py strict normal
docker compose run --rm dev python scripts/run_synthesis.py strict aggressive
docker compose run --rm dev python scripts/run_synthesis.py relaxed aggressive --max-iterations 80
docker compose run --rm dev python scripts/plot_results.py    # docs/images/
```

For the contracts without the final update, add `--skip-final-update --output outputs/no_final_update`.
For another time gap, add `--time-gap 0.25 --output outputs/gap_0.25`. A run uses 8 worker processes
with about 1 GB of memory each (`--workers`).
