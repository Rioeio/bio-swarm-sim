# bio-swarm-sim: Antigravity Mission Brief

Drop this file in the repo root. Run missions in order, one per agent task. Do not start a mission until the previous one's gate passes.

## Global rules (paste into Antigravity workspace rules)

- Python 3.11+, numpy/scipy/numba stack. Run all commands from `build/` until Mission 3 moves the code.
- Write clean code. No docstrings, no comment blocks, no banner comments. Type hints only.
- Never weaken an assertion to make a test pass. Fix the code or fix the metric.
- Every behavioral claim is tested across multiple seeds, not one.
- One commit per mission. Commit message format: `fix:`, `refactor:`, `test:`, `ci:`, `docs:`.
- After each mission, run the gate commands and paste the output into the task artifact. No "should work" claims.
- Env for tests: `SDL_VIDEODRIVER=dummy MPLBACKEND=Agg`.

## Baseline (verified on a fresh clone, Python 3.12, pinned deps)

- `pytest`: 78 passed, 1 failed (`tests/test_phase3.py::test_relay_agents_maintain_connectivity_and_tolerate_loss`, deterministic).
- Relay scenario over 20 seeds: swarm disconnected in all 20 (2 to 6 components at r=28). Raw λ₂ was `5e-16` on some seeds, so `lam2 > 0.0` passed on rounding noise.
- `pip wheel .` fails: `readme = "../README.md"` is outside the project root.
- `c1_gamma`, `c2_gamma` in config are never read.
- Vicsek and Couzin models live inside `tests/test_reproduction.py`, not the library.

---

## Mission 1: Fix the connectivity metric (60 min)

Files: `build/core/metrics.py`, `build/tests/test_core.py`, `build/tests/test_phase3.py`

Tasks:
1. Add `connected_component_count(pos, alive, r_comm, world_size, boundary) -> int` using `scipy.sparse.csgraph.connected_components` on a sparse adjacency built from `query_pairs`.
2. Add `is_connected(...) -> bool` using it.
3. Rewrite `algebraic_connectivity`: return `0.0` if the graph has more than one component; otherwise compute λ₂ from a sparse Laplacian (`scipy.sparse.csgraph.laplacian`). Use dense `eigvalsh` when `n_alive <= 400`, else `scipy.sparse.linalg.eigsh` on the shifted operator. Clamp values below `1e-9` to `0.0`.
4. Add unit tests: two separated clusters give `0.0` and 2 components; a ring of N nodes matches the analytic `2 - 2cos(2π/N)`; a path graph matches `2 - 2cos(π/N)`; N=2000 random connected geometric graph completes under 2 s.
5. Replace every `lam2 > 0.0` assertion in tests with `is_connected(...)`.

Gate:
```
cd build && pytest tests/test_core.py -q
grep -rn "lam2 > 0.0" tests/   # must return nothing
```

## Mission 2: Make the relay behavior actually connect (90 min)

Files: `build/behaviors/heterogeneous.py`, `build/tests/test_phase3.py`

Context: scenario is 10 agents, 6 scouts encircling targets at (70,100) and (130,100), 4 relays, walled 200x200, `r_interact=24`, connectivity radius 28. Currently never connected.

Tasks:
1. Write a diagnostic script `build/scripts/diagnose_relay.py` that runs 20 seeds for 250 steps and prints component count, relay positions, and the scout cluster gap. Run it first and record the output.
2. Fix `compute_relay_force` so relays drive toward the midpoints of the largest inter-component gap (or the Fiedler-vector cut), and hold position once the gap is below `0.9 * r_comm`. Relays must never leave the bridge region to chase scouts that are already linked.
3. Replace the single-seed test with a parametrized multi-seed test: connected at t=250 in at least 18 of 20 seeds; after killing 2 scouts and 2 relays, finite state and `is_connected` for the survivors in at least 14 of 20 seeds.
4. If a feasible fix needs more than 4 relays for a 60-unit gap at r=28, change the scenario (more relays or closer targets) and say so in the commit message. Do not lower the bar silently.

Gate:
```
cd build && python scripts/diagnose_relay.py
pytest tests/test_phase3.py -q
```

## Mission 3: Packaging and layout (90 min)

Target layout:
```
pyproject.toml
src/bioswarm/{core,behaviors,bridge,viz}/
scripts/
tests/
web/  docs/  research/
```

Tasks:
1. `git mv` the packages into `src/bioswarm/`. Move `build/tests` to `tests/`, `build/scripts` to `scripts/`, `build/config.yaml` to `src/bioswarm/config.yaml` (package data) with a copy kept as `configs/default.yaml`.
2. Rewrite imports to `from bioswarm.core.config import ...` across source, tests, and scripts. Use a mechanical rewrite, then run the suite.
3. Root `pyproject.toml`: setuptools with `[tool.setuptools.packages.find] where = ["src"]`, `readme = "README.md"`, `license = "MIT"`.
4. Dependencies: ranges only (`numpy>=2.0,<3`, `scipy>=1.13`, `numba>=0.60`, `pyyaml>=6`). Extras: `viz = [pygame, pillow]`, `plots = [matplotlib]`, `sweep = [pandas, pyarrow]`, `dev = [pytest, pytest-cov, ruff, mypy]`, `all`. Move exact pins to `requirements-lock.txt`.
5. Update `Makefile` and README paths. Delete `build/REPORT.md`.
6. Fix `.gitignore` (remove the `build/` special cases; ignore real `build/` and `dist/`).

Gate:
```
pip install -e ".[dev]"
pytest -q
python -m build   # wheel and sdist both produced
python -c "import bioswarm; print(bioswarm.__file__)"
```

## Mission 4: CI (45 min)

File: `.github/workflows/ci.yml`

Tasks:
1. Matrix: `ubuntu-latest`, `windows-latest` x Python `3.11`, `3.12`.
2. `actions/setup-python` with `cache: pip`.
3. Steps: install `.[dev,viz,plots,sweep]`, `ruff check`, `ruff format --check`, `mypy src/bioswarm/core`, `pytest --cov=bioswarm --cov-report=term-missing`.
4. Separate `benchmarks` job (ubuntu only) using `pytest-benchmark` with `--benchmark-compare-fail=mean:25%` against a committed baseline in `.benchmarks/`.
5. Add `ruff` and `mypy` config to `pyproject.toml`. Fix what they flag in `core/` only; do not mass-reformat unrelated files in this mission.

Gate: push a branch, confirm every matrix cell is green in the Actions UI.

## Mission 5: Remove claims the code does not back (90 min)

Tasks:
1. Gamma term: implement the γ-agent navigational feedback in `core/flocking.py` using `c1_gamma`, `c2_gamma` and a goal position/velocity in `SimState`, with a test that a flock converges to a static goal and tracks a moving one. If this is out of scope, delete both parameters from `FlockingConfig`, `config.yaml`, and validation instead.
2. Move the Vicsek and Couzin models out of `tests/test_reproduction.py` into `src/bioswarm/models/{vicsek,couzin}.py`. Tests import them. Add a Vicsek sweep that estimates the critical noise per N and write the numbers to `docs/results/vicsek_critical.csv`.
3. Rename the README section "Verified" to "Qualitative reproductions" unless a quantitative comparison with a cited value is added.
4. Make README test counts, benchmark table, and figures generated: add `scripts/update_readme_stats.py` that fills marked regions from `pytest --collect-only -q` and the benchmark JSON.
5. Fix `CITATION.cff`: real author name, add `version`, `date-released`.

Gate:
```
pytest -q
python scripts/update_readme_stats.py && git diff --stat README.md
```

## Mission 6: Test robustness and web demo (60 min)

Tasks:
1. Audit tests for single-seed behavioral assertions (`grep -rn "seed=" tests/`). Convert each into a multi-seed success-rate assertion with the threshold documented in the test name, for example `test_encircle_converges_in_90pct_of_seeds`.
2. Add a golden-trajectory test: run 200 steps with seed 42 and compare final positions to a stored `.npz` at `atol=1e-9`. Regenerate only via an explicit script.
3. Web demo: add a banner in `web/index.html` stating it is an illustrative JS reimplementation, not the Python engine. Optionally export a Python trajectory to JSON and let the page replay it.
4. Collapse `research/` into `docs/research/`, keep `SYNTHESIS.md` and `09_audit.md`, and add an index. Check that every number quoted there matches current code output or remove it.

Gate:
```
pytest -q -n auto   # add pytest-xdist to dev extras
```

---

## Definition of done

- `pytest` green on Windows and Linux, Python 3.11 and 3.12.
- `pip install .` and `python -m build` succeed from the repo root.
- No test asserts `lam2 > 0.0`; connectivity uses `is_connected`.
- Relay scenario connected in at least 18/20 seeds.
- README numbers are generated, not typed.
- No unused config fields.
