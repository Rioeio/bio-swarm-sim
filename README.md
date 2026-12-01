# bio-swarm-sim

A modular, deterministic 2D multi-agent swarm simulation engine in Python, grounded in mathematical models of collective motion, ethology, and decentralized coordination.

![Swarm Demo](docs/figures/swarm_demo.gif)

## Overview

`bio-swarm-sim` translates formal bio-inspired swarm models into a testable, config-driven simulation engine:

- **Olfati-Saber $\alpha$-Lattice Flocking (`core/flocking.py`)**: Smooth $\sigma$-norm distance metrics, $C^1$ cosine bump functions ($\rho_h$), and pairwise attraction/repulsion + velocity alignment (Numba-accelerated).
- **Reaction-Diffusion Digital Pheromones (`core/pheromone.py`)**: Eulerian 2D scalar field supporting isotropic diffusion, linear decay, agent deposition, and spatial gradient sampling (with toroidal and walled boundaries + CFL stability guard).
- **Spatial Neighbor Indexing (`core/neighbors.py`)**: Configurable `kdtree` and spatial `hash` neighbor lookup with toroidal/walled parity.
- **5-State Behavioral FSM (`behaviors/state_machine.py`, `behaviors/forces.py`)**: Priority-based mode arbitration with hysteresis across `FLOCK`, `SEARCH`, `ENCIRCLE`, `EVADE`, and `SHELTER` modes (including flash expansion, fountain-effect evasion, and Hungarian optimal slot assignment for encirclement).
- **Honest Sensing & Topological $k$-NN (`core/sensing.py`)**: Configurable limited FOV (blind zones), Gaussian position/velocity noise, sensor dropout, packet loss, communication step delays, and metric vs. topological ($k=6\text{--}7$) neighbor graphs.
- **3D Quadrotor Dynamics & Wind (`core/dynamics3d.py`)**: 3D flocking with thrust saturation, tilt-angle bounds, first-order attitude lag, and steady + gusting 3D wind fields.
- **Multi-Flavor & Particle Stigmergy (`core/pheromone.py`, `behaviors/baselines.py`)**: Multi-channel Eulerian grids (`explore`, `target`, `hazard`) with CFL verification, Lagrangian `ParticlePheromoneField`, and baseline Random Walk / Lawnmower controllers.
- **Quantitative Metrics & Reproducibility (`core/metrics.py`, `core/config.py`)**: Tracks Vicsek polarization ($\Phi$), angular momentum ($M$), algebraic connectivity ($\lambda_2$), collision count, minimum separation, coverage fraction, lattice energy, time-to-encircle, and post-loss recovery time, alongside deterministic `seed` + SHA-256 `config_hash` logging.
- **Visualization & Export (`viz/`)**: Pygame-based renderer (`viz/renderer.py`), application runner (`viz/app.py`), and multi-frame GIF exporter (`viz/exporter.py`), supporting headless execution.

## Quickstart

```bash
# Run full test suite (63 unit, reproduction, failure-injection, Tier 2, and scaling tests)
make test

# Run deterministic seeded demo (logs config_hash + metrics JSON, exports swarm_demo.gif)
make demo

# Regenerate all Tier 1 scientific reproduction & failure-injection plots
make plots
```

*(On Windows without `make`, run `cd build && pytest -v`, `python build/scripts/demo.py`, or `python build/scripts/generate_tier1_plots.py`.)*

## Reproduced Results & Failure-Injection Studies

### 1. Vicsek Model: Order Parameter vs. Noise (Finite-Size Study)
Sweeping angular noise $\eta$ at fixed density $\rho = 0.0625$ across $N \in \{50, 100, 250, 500\}$ shows the order-disorder transition sharpening as system size $N$ increases.

![Vicsek Finite-Size Study](docs/figures/vicsek_finite_size.png)

### 2. Couzin Collective Phases (Zone-Width Sweep)
Sweeping orientation ($r_{\text{ori}}$) and attraction ($r_{\text{att}}$) radii reproduces the **Swarm** (low $\Phi$, low $M$), **Torus / Milling** (low $\Phi$, high $M$), and **Parallel** (high $\Phi$, low $M$) regimes.

![Couzin Phase Sweep](docs/figures/couzin_phases.png)

### 3. Olfati-Saber $\alpha$-Lattice Convergence vs. Fragmentation
Properly tuned interaction range and gains ($r_{\text{interact}}=18, c_1^\alpha=1.5$) converge to low lattice energy $E(t)$ while preserving algebraic connectivity ($\lambda_2 > 0$), whereas under-tuned cutoff/gains fragment into disconnected clusters ($\lambda_2 \to 0$).

![Olfati-Saber Convergence and Fragmentation](docs/figures/olfati_saber_convergence.png)

### 4. Failure-Injection Study (10%, 30%, and 50% Mid-Run Agent Loss)
Killing 10%, 30%, or 50% of agents mid-run ($t = 3.0\text{s}$) during both flocking and encirclement demonstrates graceful degradation of $\lambda_2(t)$, collision-free minimum separation, and rapid recovery of polarization $\Phi(t)$ and encirclement radial error.

![Failure Injection Study](docs/figures/failure_injection.png)

## Technical Depth & Realistic Constraints

### 5. Honest Sensing: Metric vs. Topological $k$-NN Under Impairments
Compares ideal 360° metric flocking against topological $k=7$ nearest neighbors, both with and without realistic onboard impairments (240° FOV blind zone, Gaussian pos/vel noise, 10% dropout, 2-step communication delay).

![Honest Sensing Comparison](docs/figures/sensing_comparison.png)

### 6. Scalable Neighbor Indexing ($N = 100 \to 10{,}000$)
Head-to-head build + query scaling of SciPy `cKDTree` vs. the Numba-compiled spatial hash grid at fixed agent density $\rho$.

![Neighbor Scaling](docs/figures/neighbor_scaling.png)

### 7. Stigmergy Coverage Baselines & 3D Quadrotor Wind Response
Compares ACO pheromone-repulsion search against Lawnmower and Random Walk baselines, alongside 3D quadrotor flocking enforcing a 30° tilt-saturation limit under turbulent wind gusts.

![Stigmergy and Quadrotor 3D](docs/figures/stigmergy_quadrotor.png)

## Scaling Benchmarks

Benchmarked after Numba JIT warmup (`tests/test_benchmarks.py`):

| Agents ($N$) | Steps | Mean Step Time (ms) | Throughput (agent-steps/s) |
| :---: | :---: | :---: | :---: |
| 50 | 50 | 0.501 | 99,793 |
| 500 | 30 | 2.629 | 190,164 |
| 5,000 | 10 | 110.536 | 45,234 |

## Repository Structure

```text
bio-swarm-sim/
├── build/
│   ├── core/               # Engine, config (+ config_hash), sensing, 3D quadrotor dynamics, flocking, neighbors, pheromones, metrics
│   ├── behaviors/          # Behavioral force laws (Hungarian encirclement), 5-mode FSM, and coverage baselines
│   ├── viz/                # Renderer, app runner, and GIF exporter
│   ├── scripts/            # Reproducible demo & Tier 1/Tier 2 plot generation
│   ├── tests/              # Unit, reproduction, failure-injection, Tier 2, benchmark, and viz tests
│   ├── config.yaml         # Default simulation parameters
│   ├── INTERFACES.md       # Shared interface & schema contract
│   └── pyproject.toml      # Pytest configuration
├── docs/
│   └── figures/            # Demo GIF, metrics JSON, and Tier 1 reproduction plots
├── research/
│   ├── 01_ethology.md ... 08_simulation_landscape.md
│   ├── 09_audit.md         # Cross-document symbol & consistency audit
│   └── SYNTHESIS.md        # Unified notation & verified mathematical catalog
└── Makefile                # One-command test, demo, and plot targets
```

## Research Foundation

All equations, symbol conventions, and model assumptions are documented in [`research/SYNTHESIS.md`](research/SYNTHESIS.md) and the accompanying domain notes (`research/01_*.md` – `09_audit.md`).
