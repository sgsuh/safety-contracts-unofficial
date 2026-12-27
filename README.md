# safety-contracts-unofficial

An **unofficial** reimplementation of

> J. DeCastro, L. Liebenwein, C.-I. Vasile, R. Tedrake, S. Karaman, D. Rus.
> *Counterexample-Guided Safety Contracts for Autonomous Driving.* WAFR 2018.
> [[PDF]](https://jadecastro.github.io/WAFR_2018.pdf)

This project is not affiliated with or endorsed by the authors, the Toyota Research Institute or MIT.

**Status:** early development. The full synthesis loop runs for the leading/trailing car scenario of
the paper; a systematic comparison with the published results is still missing.

[docs/formulation.md](docs/formulation.md) lists the equations, the corrections made to the paper,
and every parameter that the paper does not specify.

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
docker compose run --rm dev ruff check .
docker compose run --rm dev ruff format .
```

If your user or group id is not 1000, set `HOST_UID` and `HOST_GID`.

## License

Apache-2.0, see [LICENSE](LICENSE).
