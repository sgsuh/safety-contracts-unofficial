# Formulation

This document fixes the equations and parameters used by this reimplementation. Labels show where
each item comes from:

- **[paper]**: stated in the paper.
- **[corrected]**: the paper's text contains an apparent error, fixed here.
- **[figure]**: read off a figure, approximate.
- **[ours]**: not specified in the paper; our choice, provisional until the experiments run.

## 1. Notation

| Symbol | Meaning |
|---|---|
| `i = 0`, `i = 1..N` | ego vehicle, traffic vehicles (`N = 2`: rear and front) |
| `k = 0..T` | time step, `t = k h` |
| `x = (p_x, p_y, θ, v)` | position of the vehicle center, heading, speed |
| `u = (δ, a)` | steering angle, acceleration |
| `w = (w_δ, w_a)` | disturbance of one traffic vehicle |
| `ℓ`, `L_w` | wheelbase, road length (the paper uses `L` for both) |
| `W` | lane width |
| `C_k` | contract at step `k`, a set of half-spaces `aᵀx⁰ ≤ b` |

Road frame [paper, Table 1]: `x` along the road, `y = 0` on the centerline, right lane at
`-W ≤ y ≤ 0`. The figures use a different frame, `y_figure = y + W`.

## 2. Vehicle models

**All vehicles** [paper]: `ṗ_x = v cos θ`, `ṗ_y = v sin θ`, `θ̇ = (v/ℓ) tan δ`, `v̇ = a`.

**Traffic input** [paper]: `δ = δ_pp + w_δ`, `a = a_idm + w_a`, with `w ~ N(0, diag(σ_δ, σ_a))`.
The values `σ` are variances. `w` is one sample per time step, interpolated linearly [ours].

**IDM** (standard form; the paper only cites it), with bumper gap `s` and closing speed `Δv`:

```
a_idm = a [1 - (v/v_ref)^4 - (s*/s)²],   s* = s0 + max(0, v t_h + v Δv / (2 sqrt(a b)))
```

- `s` reaches zero in a collision, so it is bounded below by 0.5 m [ours].
- A vehicle counts as a leader only if it is ahead, within the perception range and laterally
  overlapping. The interaction terms of all leaders are summed; the closest one dominates [ours].
- Braking is limited to 9 m/s², roughly the friction limit [ours]. The plain IDM is unbounded.
- All switches and maxima are smoothed, which keeps the model C¹ as the paper requires [ours].
- The model does not prevent negative speeds; the state limits in section 8 do.

**Pure pursuit** [ours, variant]: `δ_pp = atan(2 ℓ sin η / s_look)` with
`η = atan2(y_target - p_y, s_look) - θ`, which stays smooth for any lateral offset.

## 3. Falsification

Find the most likely disturbance that leads to a collision while the ego respects the contract:

```
minimize    J = Σ_{k=0..T} w_kᵀ Σ⁻¹ w_k                       over x, u, w
subject to  x_{k+1} - x_k = h/6 (f_k + 4 f_mid + f_{k+1})
            x_k ∈ X, u_k ∈ U, x_0 ∈ X_0
            a_jᵀ x⁰_k ≤ b_j   for all half-spaces in C_k
            collision(x⁰_kc, x^i_kc) ≤ 1                      (section 5)
```

- Midpoint [corrected]: `f_mid` is evaluated at `(x_k + x_{k+1})/2 + h/8 (f_k - f_{k+1})`. The paper
  prints `u` instead of `x` and a plus sign.
- `J` is minimized [corrected]; the paper writes `arg max J`.
- `h` is fixed [ours]. The paper optimizes `h`, but contracts are indexed by `k`, so a varying `h`
  would make the same `C_k` refer to different times.
- Because `h` is fixed, the collision step `kc` is taken from a coarse grid and the most likely
  solution is kept [ours]. The paper constrains only the final step.
- One problem is solved per traffic vehicle [paper: pairwise collisions, solved sequentially].
- The problem has poor local optima: the driver model brakes for an ego vehicle in its lane, so a
  rear collision looks very unlikely unless the ego leaves the lane and returns. Each problem is
  therefore solved from six initial guesses (keep lane, swerve, change lane; two speeds) [ours].
- The collision value is bounded by 0.98 instead of 1 to absorb solver tolerances, and a term
  `1e-4 |u|²` makes the ego inputs unique [ours]. `J` is reported without that term.
- All vehicle centers stay at least half a width plus the edge margin inside the road [ours].
- Every solution is simulated again and must overlap with the exact rectangles, otherwise it is
  rejected [ours].

## 4. Likelihood threshold

The chance constraint is `p(w̄) ≥ α T`, hence `log p(w̄) ≥ log α + log T` [corrected; the paper
prints a minus sign]. It is checked after the optimization [paper].

The paper does not give `α`. Fig. 4 shows a threshold of -305 for a log-likelihood
"normalized on |Σ|". We read this as dropping the `|Σ|` term [ours]:

```
log p_norm = -(T + 1) n_w/2 · log 2π - J/2,   n_w = 4
```

With `T = 60` the maximum is -224.2, which matches the first iterations in Fig. 4, and the
threshold corresponds to `J ≤ 161.5`.

Some curves in Fig. 4 rise above -224.2, up to -198, although `J` cannot be negative. The figure is
embedded as a bitmap of 1634 × 960 pixels, which allows reading it to about ±0.3 and comparing
explanations:

| Reading | Largest value, normal / aggressive | Fits Fig. 4 |
|---|---|---|
| without `log abs(Σ)` | -224.2 / -224.2 | the start of all curves, not the values above |
| with `log abs(Σ)` | 56.7 / -378.3 | no, all curves start at -224.2 |
| `log abs(Σ)` counted once | -219.6 / -226.7 | no, same reason |
| without `log abs(Σ)`, over a varying number of steps `m` | `-3.676 m` | yes |

The last reading is the most likely one [ours]. Each step contributes `-2 log 2π = -3.676`, so fewer
steps give a larger value. The strongest evidence is the second point of both strict curves: they
share the value -216.9 although their variances differ by a factor of 25 to 50. This suggests
`J ≈ 0`, and 59 steps give -216.87. If the sum stops at the first overlap of the vehicles, our own
counterexamples also exceed -224.2 (`docs/results.md`). It remains a guess: any value fits some
combination of `m` and `J`, and the paper does not mention it.

We keep the sum over all `T + 1` steps, with zero disturbance after the collision step. Densities
over different numbers of steps are not comparable: a collision at step 15 would gain 165 over one
at step 60 without being more likely in any useful sense.

## 5. Collision condition [corrected]

Vehicles are replaced by inscribed ellipses with half axes `A = diag(length/2, width/2)`:

```
C_i = R(θ_i) A,  z̃ = C_0⁻¹ (p¹ - p⁰),  M = C_0⁻¹ C_1,  M = P Q (polar decomposition, Q rotation)

z̃ᵀ (M + Q)⁻ᵀ (M + Q)⁻¹ z̃ ≤ 1
```

Changes to Lemma 1 of the paper: `R_1` (undefined there) is `Q`; `C_1` is transformed by `C_0⁻¹`;
the two inverse factors are swapped; half lengths replace full lengths.

*Why it is sound.* In the scaled frame the ellipses are the unit disc and `M·disc = P·disc`. They
overlap iff `dᵀz̃ ≤ |d| + |P d|` for all `d`. The condition above describes the ellipse
`(P + I)·disc`, whose support function `|(P + I) d|` is at most `|d| + |P d|`. So the condition
implies that the ellipses overlap, and therefore the vehicles. The converse does not hold: a few
grazing collisions are missed. This is the direction falsification needs, and the opposite of the
implication printed in the paper. `tests/test_collision.py` checks it numerically.

## 6. Reachability and contract update

For `k = 0`, `F_0 = X_0 ∩ C'_0`. For `k ≥ 1`, with `C'` the previous contract:

```
F_k      = Reach(h, F_safe,k-1) ∩ C'_k
O_k^i    = B'(x_k^i, rules) ⊕ (-B_ego)          obstacle for the ego center
C_k      = C'_k ∩ {one half-space per vehicle i whose O_k^i meets F_k}
F_safe,k = F_k ∩ C_k
```

- `B_ego` covers the ego footprint for all headings in `F_k` [ours]. The paper writes `B(F_k)`.
- Half-spaces are chosen among the facets of `O_k^i`, keeping the side away from the obstacle, so
  that the area of `F_safe,k` projected on `(p_x, p_y)` is largest [ours; the paper maximizes
  volume]. `a` therefore has no heading or speed component.
- The last counterexample, which falls below the threshold, still updates the contract
  [paper, repeat-until loop].

- Constraints are added only up to the collision step, because the traffic motion after a collision
  is meaningless [ours].

### Set representation [ours]

Sets are **polytopes** `{x : A x ≤ b}` in the four ego states with a fixed set of 44 face directions
plus the faces of the state limits and the contract. The paper uses zonotopes (CORA) and polytopes
(MPT). A fixed set of directions keeps the size constant over the horizon, represents contracts
exactly at the step where they apply, and gives vertices, hence exact projected areas.

For each direction `d`, `max dᵀx` after one step is bounded from above:

- `v cos θ` lies between `v cos θ_max` and `v` for `v ≥ 0` (a slack covers small negative speeds
  inside a step).
- `v sin θ` is bounded by McCormick planes over the speed and heading ranges of the step, and
  `sin θ` by a line with an explicit error bound.
- The yaw rate is any value in `±v_max tan δ_max / ℓ`, the acceleration any value within its limits.
- The state at the start of the step enters through the vertices, the inputs through an integral
  that is convex in time and therefore bounded by the trapezoidal rule.

State limits are applied at every time step, as in the falsification problem. The result contains
every trajectory that respects the limits at the time steps. It is an over-approximation, so
"goal reachable" may be wrong, while "goal not reachable" and "empty" are conclusive, apart from
sets with an inscribed radius below 1e-7, which are treated as empty.

The sets hold at the time steps, not in between. At 10 m/s the ego moves 0.8 m per step.

### Synthesis loop

`synthesis.py` alternates falsification and contract updates, as in Algorithm 1. It stops when

- the most likely counterexample is below the likelihood threshold, after a final update [paper]
  that can be switched off with `final_update=False` [ours],
- no counterexample is found [ours; this does not prove safety, as the search is local],
- the contract leaves no ego behavior, which the paper calls inconclusive, or
- an iteration limit is reached [ours].

The synthesis succeeds only in the first two cases, and only if the goal set intersects the final
safe set.

## 7. Rules of the road

| # | Rule | Implementation |
|---|---|---|
| 1 | Keep right | initial contract, strict only: `p_y ≤ -(width/2 + margin)` |
| 2 | Gap to the car ahead `≥ ε_x^safe v⁰` | extends every traffic car to its rear |
| 3 | Gap to the car behind `≥ ε_x^safe v⁰` | extends every traffic car to its front, strict only |
| 4 | Do not cross solid lines | no effect, no solid lines in the scenario |
| 5 | Overtake left only when safe | not implemented |
| 6 | When overtaken: keep right, `a ≤ 0` | not implemented |
| 7 | Lateral gap to oncoming traffic | no effect, no oncoming traffic in the scenario |
| 8 | `abs(v⁰ - v̄) ≤ ε_v`, `v⁰ ≤ ε_v^legal` | initial contract, with constant `v̄` [ours] |

"Relaxed" disables rules 1 and 3 [paper].

- Rule 1 [figure]: Table 1 only asks for the vehicle center to be right of the centerline, but the
  strict contracts in Fig. 3 end 1 m before it. The whole vehicle is therefore kept in the lane. The
  bound `p_x ≤ L_w` of Table 1 is dropped, since it would act as an artificial wall [ours].
- Rules 2 and 3 [ours]: the paper only says that they modify the footprint `B'`. The footprint is
  extended along the road, so gaps are measured between bumpers and apply to cars that overlap
  laterally. Table 1 measures between centers and applies within one lane width.
- The gaps depend on the ego speed. The largest speed in `F_k` is used, which is conservative.
- Rules 5 and 6 are conditional and non-convex, and rule 6 constrains inputs. The paper does not
  explain how they become an extended footprint. See the draft below.

### Overtaking rules 5 and 6: draft, not implemented

These rules are left out on purpose. The draft below shows how they could be added, and a first check
suggests that they would not lead to overtaking in this scenario, only to larger gaps.

Table 1 of the paper, with `Δx = p_x⁰ - p_x^i` and lane width `W`:

```
5: p_y⁰ - p_y^i > W,  v⁰ > v^i          if v^i > 0, abs(Δx) ≤ ε_x^ov,
                                         and no car j with abs(p_x^j - p_x^i) ≤ ε_x^so, p_y⁰ - p_y^j ≤ W
6: a⁰ ≤ 0,  p_y^i - p_y⁰ ≥ W,  p_y⁰ ≤ 0  if v^i > 0, abs(Δx) ≤ ε_x^ov, p_y^i - p_y⁰ ≤ 1.5 W
```

**Problems of the printed form**

- Rule 5 says what to do when overtaking is safe, but not what follows when it is not.
- The condition of rule 6 has no lower bound on `p_y^i - p_y⁰`. A car in the same lane triggers it, and
  `p_y^i - p_y⁰ ≥ W` is then impossible without changing lanes. Rules 5 and 6 also contradict each
  other for the same car.
- Rule 6 limits the input `a⁰`, but contracts only limit states.
- In the strict rule set, rule 1 keeps the ego in the right lane, so it can never overtake.

**Which rule applies** [ours]. The counterexample fixes the traffic states, so conditions on the traffic
alone can be evaluated before the contract is updated. Rule 5 applies to cars with `p_y^i ≤ 0` (right
lane), rule 6 to cars with `p_y^i > 0` (left lane). Each car then has exactly one of them.

**Rule 5 as an obstacle** [ours]. Next to a car in the right lane, the ego may only be a lane width to its
left. The forbidden ego centers are a box that reaches beyond the right road edge:

```
B_5 = { abs(Δx) ≤ ε_x^ov,  p_y⁰ ≤ p_y^i + W }
```

If another car `j` in the left lane has `abs(p_x^j - p_x^i) ≤ ε_x^so`, overtaking is not safe and the box
covers the full road width.

**Rule 6 as an obstacle** [ours]. Next to a car in the left lane, the ego has to be in the right lane, a lane
width to its right:

```
B_6 = { abs(Δx) ≤ ε_x^ov,  p_y⁰ ≥ min(p_y^i - W, 0) }
```

**Contract update.** The obstacle becomes `conv(O_k^i ∪ B)`, with `O_k^i` from section 6 including the
gaps of rules 2 and 3. The existing choice of one facet then has a meaning:

| Facet | Meaning | Extra constraint |
|---|---|---|
| rear or front | stay behind or ahead | none |
| left (rule 5) | overtake | `v⁰ ≥ v^i` |
| right (rule 6) | let the car overtake | `a⁰ ≤ 0` if the car is faster than the slowest ego in `F_k` |

`v⁰ ≥ v^i` is a half-space on the ego state and fits the present contract. The limit on `a⁰` does not. The
contract would get an upper acceleration limit for every time step, which the falsification, the
reachable sets and the planner of the driving experiment all have to respect.

**Parameters.** The paper gives neither `ε_x^ov` nor `ε_x^so`. Provisional values are 10 m and 20 m (2 s at
10 m/s). At the start, the distance between centers is at least 14.5 m to the front car and 16 m to
the rear car. A larger `ε_x^ov` would exclude initial ego states.

**Expected effect.** As a first check, the stored counterexamples of `docs/results.md` were replayed with
these obstacles, without the extra constraints, the test for a blocking car `j` and new
counterexamples. For relaxed rules, only the first 17 were used. The table shows the area of the
final safe set.

| Case | Without rules 5, 6 | `ε_x^ov` = 10 m | `ε_x^ov` = 14 m |
|---|---|---|---|
| relaxed, normal | 81.5 m² | 54.6 m² | 25.8 m² |
| relaxed, aggressive | 51.0 m² | 23.1 m² | empty |
| strict, normal | 6.6 m² | 6.4 m² | 1.1 m² |
| strict, aggressive | empty | empty | empty |

The facet for overtaking was never chosen, and the one for being overtaken at most twice per run.
A lane width beside a car in the right lane leaves a strip of 0.75 m, which had less area than the
space behind or ahead in all cases. In this scenario, rules 5 and 6 would therefore mostly act as a larger gap to both
cars, which also brings back rule 3 in the relaxed set. A visible overtaking maneuver would need a
different scenario, with a longer horizon and a slower front car, and a choice of facets that does not only
look at the area of a single time step.

## 8. Parameters

### Traffic behavior [paper, Table 2]

| Parameter | Normal | Aggressive |
|---|---|---|
| `v_ref` (m/s) | 10 | **15** [ours; paper: 1.5] |
| `a`, `b` (m/s²) | 1, 3 | 4, 6 |
| `s0` (m), `t_h` (s) | 1, 0.1 | 0.5, 0.05 |
| `s_look` (m) | 15 | 10 |
| perception range (m) | 100 | 100 |
| `σ_δ` (rad²), `σ_a` (m²/s⁴) | 0.1, 0.1 | 5, 2.5 |

The printed aggressive `v_ref` of 1.5 m/s is not usable at highway speed: at 10 m/s the IDM free-road
term alone gives about -7900 m/s². Reading it as a typo for 15 or as a factor of 1.5 on the normal
value both give 15 m/s. It stays configurable.

The disturbance variances are kept as printed, but they are large. In 1000 random rollouts with
`scripts/demo_simulation.py`, the final lateral standard deviation of a traffic car is about 2.2 m
for normal and 16 m for aggressive driving, and at least one traffic car leaves the road in 69% and
100% of the rollouts. Two consequences:

- Random rollouts do not resemble realistic traffic, so only the most likely disturbances found by
  falsification are meaningful.
- With the reading of Fig. 4 in section 4, a random rollout has a normalized log-likelihood of
  -347 ± 11, below the threshold of -305. The threshold compares densities and is not the
  probability of a collision.

### Scenario and vehicle

| Parameter | Value | Source |
|---|---|---|
| `W` | 3.5 m | [figure] |
| `L_w` | 80 m | [figure], plotted range |
| Ego initial position | `p_x ∈ [22.5, 28.5]`, `p_y ∈ [-2.3, -1.3]` | [figure] |
| Ego goal position | `p_x ∈ [72.5, 76.5]`, `p_y ∈ [-2.3, -1.5]` | [figure] |
| Traffic initial position | `p_x = 6.5` and `43`, `p_y = -1.5` | [figure] |
| Initial headings | 0 | [ours] |
| Initial speeds | ego `[9, 11]`, traffic 10 m/s | [ours] |
| `T`, `h` | 60, 0.08 s (4.8 s) | [ours], from Figs. 3 and 4 |
| Length, width, wheelbase | 4.5, 1.8, 2.7 m | [ours], typical passenger car |
| Margin to the road edge | 0.1 m | [ours]; centers stay 1 m from the edge in Fig. 3 |
| Ego input limits | `abs(δ) ≤ 0.15` rad, `-6 ≤ a ≤ 3` m/s² | [ours] |
| Traffic steering limit | `abs(δ) ≤ 0.6` rad, disturbance included | [ours]; keeps `tan δ` regular |
| State limits | `abs(θ) ≤ 0.5` rad, `0 ≤ v ≤ 20` m/s | [ours] |
| `ε_x^safe` | 0.5 s | [ours], rough fit to the rear gap in Fig. 3(c) |
| `ε_y^safe` | 0.5 m | [ours], inactive |
| `v̄`, `ε_v`, `ε_v^legal` | 10, 5, 15 m/s | [ours] |

The initial speeds are plausible rather than known: an ego at about 10 m/s covers the distance from
the initial to the goal set in 4.8 s.

## 9. Tools

| Paper | Here | Check |
|---|---|---|
| Drake, SNOPT | CasADi, IPOPT | `tests/test_toolchain.py`, `tests/test_falsification.py` |
| CORA (zonotopes) | own polytope propagation, SciPy (HiGHS, Qhull) | `tests/test_reachability.py`, against random trajectories |
| MPT (polytopes) | SciPy, Shapely in the `(p_x, p_y)` plane | `tests/test_reachability.py` |

## 10. What can be reproduced

With this many unspecified values, the counterexample counts of the paper (14 relaxed, 5 strict, for
normal driving) are not expected to match. The targets are the trends: contracts shrink over the
iterations; the likelihood falls for normal driving but stays high for aggressive driving, where the
contract becomes empty; strict rules give smaller contracts.
