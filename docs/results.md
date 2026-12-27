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

## Driving with the contracts

This experiment is not in the paper. It checks whether an ego vehicle that obeys a contract really
collides less (`scripts/evaluate_contracts.py`, normal driving, time gap 0.5 s). The ego plans once,
ignores the traffic and follows the plan. Safety has to come from the contract alone. The traffic
reacts to the ego with its driver model plus one of these disturbances:

- white noise with the variances of the paper, or with 0.3 times the standard deviation,
- smooth disturbances with a fixed cost J, such as steady acceleration or drifting. J = 160 is just
  below the threshold of 161.5, so the contract claims to cover it.

### Varied plans

60 plans towards random positions on the road, each with the same 500 disturbances. A contract should
make every plan it allows safe. The table gives the share of drives with a collision.

| Contract | No disturbance | Noise, 0.3 std | Noise, 1 std | Smooth, J = 40 | Smooth, J = 160 |
|---|---|---|---|---|---|
| none | 20.0% | 21.4% | 23.3% | 18.3% | 18.8% |
| relaxed, rules only | 20.0% | 22.0% | 23.7% | 18.9% | 19.3% |
| relaxed, synthesized | 0 | 0 | 0 | 0.02% | 4.4% |
| strict, rules only | 31.7% | 31.6% | 28.0% | 25.2% | 25.0% |
| strict, synthesized | 0 | 0 | 0 | 0 | 5.4% |
| strict, no final update | 0 | 0 | 0 | 0.09% | 5.0% |

Rates without a synthesized contract have a standard error of 3 to 6 percentage points, because there
are only 60 plans. They also depend on how the random targets are chosen.

- **The synthesized contracts prevent the collisions; the rules alone do not.** Strict rules even
  raise the rate here, as they keep the ego in the lane of the traffic. Rules 2 and 3 only act
  through the updates.
- **Contracts do not cover traffic outside the assumptions.** With J = 160, 4 to 5% of the drives still
  collide. In all of them, a traffic car had left the limits that the falsification imposes on it
  (center within 2.5 m of the centerline, heading within 0.5 rad, speed up to 20 m/s). In a separate
  sample of 266 such collisions, it was always the front car, spinning off the road and back.
- **No collision occurred while the traffic kept these limits**: 0 in about 28,000 to 29,000 drives
  for each synthesized contract, against 20 to 53% without one. This is weaker than it looks, since
  only 6% (full noise) and 15% (J = 160) of the disturbances stay within the limits, and all plans
  share the same disturbances.
- **Collisions between time steps** that are missed at the time steps are rare: at most 0.3% of the
  drives, and at most 0.13% with a synthesized contract, all of them with traffic outside the limits.

### Plans to the goal

Plans that simply drive to the goal are safe without any contract: they stay between the two cars. The
rate is 0 for all disturbances except J = 160, where it is 4.2% with and without contracts, again only
with traffic outside the limits. In this scenario, the contracts matter for an ego vehicle that does
something else. For the strict contract with the final update, no plan to the goal exists.

## Limits

- Falsification is a local search over 4 collision times and 6 initial guesses. A missed collision is
  possible, so a finished synthesis is not a proof of safety.
- Safety holds at the time steps only, for the traffic trajectories of the counterexamples, and for
  traffic that keeps the state limits of the falsification.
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
docker compose run --rm dev python scripts/run_synthesis.py strict normal \
    --skip-final-update --output outputs/no_final_update
docker compose run --rm dev python scripts/evaluate_contracts.py    # driving, about 4 minutes
```

For another time gap, add `--time-gap 0.25 --output outputs/gap_0.25`. A run uses 8 worker processes
with about 1 GB of memory each (`--workers`).
