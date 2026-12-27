# safety-contracts-unofficial

[![CI](https://github.com/sgsuh/safety-contracts-unofficial/actions/workflows/ci.yml/badge.svg)](https://github.com/sgsuh/safety-contracts-unofficial/actions/workflows/ci.yml)

An **unofficial** reimplementation of

> J. DeCastro, L. Liebenwein, C.-I. Vasile, R. Tedrake, S. Karaman, D. Rus.
> *Counterexample-Guided Safety Contracts for Autonomous Driving.* WAFR 2018.
> [[PDF]](https://jadecastro.github.io/WAFR_2018.pdf)

This project is not affiliated with or endorsed by the authors, the Toyota Research Institute or MIT.

**Status:** the full method runs for the leading/trailing car scenario of the paper. All four cases
end as in the paper (normal driving falls below the likelihood threshold, aggressive driving empties
the contract), but the numbers differ and one contract no longer reaches the goal.
In simulated drives, plans that obey a synthesized contract avoid the collisions that plans without
one run into, as long as the traffic keeps the limits assumed in the synthesis.
[docs/results.md](docs/results.md) has the comparison and the experiments.

![Likelihood of the counterexamples](docs/images/likelihood.png)

[docs/formulation.md](docs/formulation.md) lists the equations, the corrections made to the paper,
and every parameter that the paper does not specify.

## Differences from the paper

- **Tools**: CasADi and IPOPT replace Drake and SNOPT; an own polytope propagation with SciPy and
  Shapely replaces CORA and MPT.
- **Corrections**: some printed equations do not work as stated, among them the collision condition
  of Lemma 1, the collocation midpoint and the sign in the chance constraint.
- **Chosen values**: vehicle size, input limits, initial speeds, the safe time gap and others are not
  in the paper. The printed reference speed for aggressive driving (1.5 m/s) is replaced by 15 m/s.
- **Likelihood**: summed over all time steps, with the threshold read off Fig. 4. The paper probably
  sums over fewer steps when a collision happens earlier, but does not say so.
- **Rules of the road**: the overtaking rules 5 and 6 are left out on purpose, with a draft and
  the reasons in the formulation. Rules 4 and 7 have no
  effect in this scenario.

Details are in [docs/formulation.md](docs/formulation.md).

## Development

Everything runs in Docker:

```sh
docker compose build
docker compose run --rm dev pytest
docker compose run --rm dev python scripts/demo_simulation.py      # outputs/simulation.png
docker compose run --rm dev python scripts/demo_falsification.py   # outputs/falsification.png
docker compose run --rm dev python scripts/demo_reachability.py    # outputs/reachability.png
docker compose run --rm dev python scripts/demo_rules.py           # outputs/rules.png
docker compose run --rm dev python scripts/run_synthesis.py relaxed normal   # outputs/synthesis/
docker compose run --rm dev python scripts/plot_results.py         # docs/images/, after all four cases
docker compose run --rm dev python scripts/evaluate_contracts.py   # collision rates, see docs/results.md
docker compose run --rm dev ruff check .
docker compose run --rm dev ruff format .
```

If your user or group id is not 1000, set `HOST_UID` and `HOST_GID`.

## Citation

Please cite the original paper:

```bibtex
@incollection{decastro2020counterexample,
  title     = {Counterexample-Guided Safety Contracts for Autonomous Driving},
  author    = {DeCastro, Jonathan and Liebenwein, Lucas and Vasile, Cristian-Ioan and
               Tedrake, Russ and Karaman, Sertac and Rus, Daniela},
  booktitle = {Algorithmic Foundations of Robotics XIII},
  series    = {Springer Proceedings in Advanced Robotics},
  publisher = {Springer International Publishing},
  pages     = {939--955},
  year      = {2020},
  doi       = {10.1007/978-3-030-44051-0_54}
}
```

The paper was presented at WAFR 2018; the proceedings appeared in 2020.

## License

Apache-2.0, see [LICENSE](LICENSE).
