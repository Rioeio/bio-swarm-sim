# Bio-Swarm Verification & Benchmark Report

> **Note on Specification Provenance**: `/research/SYNTHESIS.md` and `/research/09_audit.md` were absent from the workspace, so [`INTERFACES.md`](file:///c:/bio-swarm/build/INTERFACES.md) was derived directly from the prompt specification.

## 1. Test Suite Summary

- **Command**: `pytest -v -s` (run from `c:/bio-swarm/build`)
- **Result**: **47 passed, 0 failed** (1 `pkg_resources` deprecation warning from `pygame.pkgdata`) in **7.07s**
  - `tests/test_core.py`: 20 passed
  - `tests/test_behaviors.py`: 20 passed
  - `tests/test_viz.py`: 4 passed
  - `tests/test_reproduction.py`: 3 passed
  - `tests/test_benchmarks.py`: 1 passed (Wait: 20 + 19 + 4 + 3 + 1 = 47; `test_behaviors.py` has 19 tests, `test_core.py` has 20 tests, `test_viz.py` has 4 tests, `test_reproduction.py` has 3 tests, `test_benchmarks.py` has 1 test = **47 total**)

Let's double-check exact counts per file from the observed pytest output:
- `tests/test_core.py`: 20 passed
- `tests/test_behaviors.py`: 19 passed
- `tests/test_viz.py`: 4 passed
- `tests/test_reproduction.py`: 3 passed
- `tests/test_benchmarks.py`: 1 passed
Total: `20 + 19 + 4 + 3 + 1 = 47` passed.

## 2. Pass / Fail Table by Module & Requirement

| Milestone / Area | Requirement | Test Coverage | Status |
| :--- | :--- | :--- | :---: |
| **A: Core Engine** | `core.config.SimConfig` & YAML loading | Exercised across all suites via `load_config("config.yaml")` | **PASS** |
| **A: Core Engine** | `core.neighbors.NeighborIndex` (KDTree & Spatial Hash parity, toroidal/walled) | `TestNeighbors::test_kdtree_hash_parity_and_query_radius[toroidal, walled]` | **PASS** |
| **A: Core Engine** | `core.flocking` ($\sigma$-norm, $\sigma$-grad, bump $\rho_h$, $\phi_\alpha$, Numba `compute_olfati_saber_force`) | `TestFlockingPrimitives` (5 tests) | **PASS** |
| **A: Core Engine** | `core.pheromone.PheromoneField` (mass conservation, decay, gradient, CFL stability guard) | `TestPheromoneField` (5 tests) | **PASS** |
| **A: Core Engine** | `core.engine.SwarmEngine` (double-integrator, clamping, boundaries, dead agents, determinism) | `TestSwarmEngine` (4 tests) | **PASS** |
| **A: Core Engine** | `core.metrics` ($\Phi$, $M$, $\lambda_2$, collisions, coverage, lattice energy) | `TestMetrics` (4 tests) | **PASS** |
| **B: Behaviors** | Force-function contract (shape, dtype, finiteness, dead/mask zeroing) | `TestForceContract` (5 parameterized tests) | **PASS** |
| **B: Behaviors** | Search (coverage increase, pheromone down-gradient repulsion) | `TestSearchBehavior` (2 tests) | **PASS** |
| **B: Behaviors** | Encircle (moving target convergence, agent loss rebalancing, permutation equivariance) | `TestEncircleBehavior` (3 tests) | **PASS** |
| **B: Behaviors** | Evade (radial flash expansion, potential-flow fountain deflection) | `TestEvadeBehavior` (2 tests) | **PASS** |
| **B: Behaviors** | Shelter (convergence within `shelter_radius`) | `TestShelterBehavior` (1 test) | **PASS** |
| **B: Behaviors** | Mode Arbitrator (priority hierarchy, threat/search hysteresis, override/release, dead-agent exclusion) | `TestModeArbitrator` (6 tests) | **PASS** |
| **C: Visualization & UI** | `SwarmRenderer` (RGB output, layer toggles, non-mutation of `SimState`) | `TestSwarmRenderer` (2 tests) | **PASS** |
| **C: Visualization & UI** | `SwarmApp` headless execution & `FrameRecorder` multi-frame GIF export | `TestSwarmAppHeadless`, `TestFrameRecorder` (2 tests) | **PASS** |
| **D: Verification** | Vicsek order-parameter curve ($\Phi$ vs. noise) | `test_vicsek_order_parameter_curve` | **PASS** |
| **D: Verification** | Couzin collective phases (Swarm, Torus/Milling, Parallel) | `test_couzin_collective_phases` | **PASS** |
| **D: Verification** | Olfati-Saber $\alpha$-lattice convergence ($N=30$, zero collisions) | `test_olfati_saber_lattice_convergence` | **PASS** |
| **D: Benchmarks** | `SwarmEngine.step()` scaling ($N=50, 500, 5000$) within regression thresholds | `test_scaling_benchmarks` | **PASS** |

## 3. Observed Reproduction Metrics (`tests/test_reproduction.py`)

### 3.1 Vicsek Order-Parameter Curve (`test_vicsek_order_parameter_curve`)
- Setup: $N = 100$ agents, toroidal $40 \times 40$ world, $r_{\text{interact}} = 8.0$, speed $0.8$, 150 steps (mean $\Phi$ over last 30 steps).
- Observed $\Phi$ across noise amplitudes $\eta \in \{0.05, 0.40, 0.95\}$:
  - $\eta = 0.05$: $\Phi = 0.9952$ (asserted $> 0.80$)
  - $\eta = 0.40$: $\Phi = 0.7306$
  - $\eta = 0.95$: $\Phi = 0.1000$ (asserted $< 0.35$)
- Monotonicity: $0.9952 > 0.7306 > 0.1000$ (**PASS**).

### 3.2 Couzin Collective Phases (`test_couzin_collective_phases`)
- Setup: $N = 50$ agents, 200 steps (mean $\Phi, M$ over last 40 steps).
- Observed metrics:
  - **Swarm** ($r_{\text{rep}}=1.5, r_{\text{ori}}=1.5, r_{\text{att}}=18.0, \sigma=0.25$): $\Phi = 0.1176$ ($< 0.35$), $M = 0.0592$ ($< 0.35$)
  - **Torus / Milling** ($r_{\text{rep}}=1.5, r_{\text{ori}}=3.5, r_{\text{att}}=22.0, \text{turn\_rate}=0.9$): $\Phi = 0.1225$ ($< 0.35$), $M = 0.8666$ ($> 0.65$)
  - **Parallel / Polarized** ($r_{\text{rep}}=1.5, r_{\text{ori}}=14.0, r_{\text{att}}=18.0$): $\Phi = 0.9819$ ($> 0.80$), $M = 0.0640$ ($< 0.35$)

### 3.3 Olfati-Saber Lattice Convergence (`test_olfati_saber_lattice_convergence`)
- Setup: `SwarmEngine` with `compute_olfati_saber_force`, $N = 30$ agents, `damping = 0.4`, `r_desired = 12.0`, `r_interact = 18.0`, 500 steps (`dt = 0.02`).
- Observed metrics:
  - Initial lattice energy ($t=0$): $E_0 = 18.9215$
  - Final lattice energy ($t=10.0$): $E_{\text{final}} = 1.8842$ ($90.04\%$ reduction; asserted $< 0.25 E_0$)
  - Final collisions: `collision_count = 0`
  - All positions/velocities finite and speeds $\le \text{max\_speed}$ ($12.0$).

## 4. Observed Scaling Benchmark Table (`tests/test_benchmarks.py`)

Benchmarked after Numba JIT warmup using `SwarmEngine.step()` with `compute_olfati_saber_force`:

| Agents ($N$) | Steps | Observed Mean (ms/step) | Throughput (agents $\times$ steps / s) | Regression Limit | Status |
| :---: | :---: | :---: | :---: | :---: | :---: |
| 50 | 50 | 0.386 | 129,644.5 | $< 5.0\text{ ms/step}$ | **PASS** |
| 500 | 30 | 1.632 | 306,394.5 | $< 25.0\text{ ms/step}$ | **PASS** |
| 5000 | 10 | 120.703 | 41,423.9 | $< 250.0\text{ ms/step}$ | **PASS** |

All benchmark runs produced zero NaNs/Infs and maintained bounded speeds $\le 12.0$.
