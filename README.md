# bio-swarm-sim

A modular, deterministic multi-agent swarm simulation engine in Python—spanning bio-inspired collective motion, honest onboard sensing, 3D quadrotor constraints, decentralized multi-hop gossip arbitration, Search-and-Rescue (SAR) with CMA-ES policy tuning, deterministic trajectory replay, and a ROS 2 / PX4 MAVSDK sim-to-real bridge.

![Swarm Demo](docs/figures/swarm_demo.gif)

> **Interactive Browser Demo:** Open [`web/index.html`](web/index.html) directly in any modern browser for a live interactive simulation with parameter sliders, pheromone overlays, and clickable targets/threats.

---

## Architecture

```mermaid
flowchart LR
    subgraph Core["core/ (Physics, Sensing & Optimization)"]
        CFG["SimConfig + config_hash"]
        ENG["SwarmEngine (2D) & QuadrotorEngineAdapter (3D)"]
        SEN["SensingModel (FOV, k-NN, Delay, Noise, Dropout)"]
        NBR["NeighborIndex (cKDTree + Numba Spatial Hash)"]
        PHR["PheromoneField (Multi-Flavor + Particle)"]
        OPT["CMAESOptimizer"]
    end

    subgraph Behaviors["behaviors/ (Decentralized Control)"]
        FSM["ModeArbitrator & GossipModeArbitrator"]
        FRC["Forces (Olfati-Saber, Hungarian Encircle, Evade, Shelter)"]
        HET["Heterogeneous Roles (SCOUT / RELAY, Multi-Target)"]
        SAR["SearchAndRescueScenario + Baselines"]
    end

    subgraph VizBridge["viz/ & bridge/ (Replay, UI & Sim-to-Real)"]
        VIZ["SwarmApp + SwarmRenderer + TrajectoryReplay (.npz)"]
        BRG["ROS 2 REP-103 Twist + PX4 MAVSDK NED + OffboardWatchdog"]
    end

    CFG --> ENG
    SEN --> ENG
    NBR --> ENG
    PHR --> ENG
    ENG <--> FSM
    FSM --> FRC
    FSM --> HET
    SAR --> ENG
    OPT --> SAR
    ENG --> VIZ
    ENG --> BRG
```

---

## Key Capabilities

### Core Physics, Sensing & Dynamics
- **Olfati-Saber $\alpha$-Lattice Flocking (`core/flocking.py`)**: Smooth $\sigma$-norm distance metrics, $C^1$ cosine bump functions ($\rho_h$), and pairwise attraction/repulsion + velocity alignment (Numba-accelerated).
- **Honest Onboard Sensing (`core/sensing.py`)**: Configurable limited field of view (posterior blind zones), topological $k$-nearest neighbors ($k = 6\text{--}7$) vs. metric radius, Gaussian position/velocity noise, sensor dropout, packet loss, and communication delays.
- **3D Quadrotor Dynamics & Wind (`core/dynamics3d.py`)**: `QuadrotorSwarm3D` and `QuadrotorEngineAdapter` enforcing total thrust bounds, 30° tilt-angle saturation, first-order attitude lag, and steady + turbulent 3D wind gusts.
- **Scalable Neighbor Search (`core/neighbors.py`)**: SciPy `cKDTree` with Numba-accelerated pair expansion and Numba spatial hash grid benchmarked from $N = 100$ to $10{,}000$.
- **Multi-Flavor & Particle Stigmergy (`core/pheromone.py`)**: Eulerian reaction-diffusion solver with explicit CFL stability guard (`explore`, `target`, `hazard` channels) alongside Lagrangian `ParticlePheromoneField`.

### Decentralized Coordination, SAR & Learning
- **Decentralized Multi-Hop Gossip (`behaviors/state_machine.py`)**: `ModeArbitrator` and `GossipModeArbitrator` replace global oracle target/threat reads with local sensor detection, TTL/hop-bounded peer gossip, and dual-threshold hysteresis across `FLOCK`, `SEARCH`, `ENCIRCLE`, `EVADE`, and `SHELTER`.
- **Optimal Encirclement & Heterogeneous Roles (`behaviors/forces.py`, `behaviors/heterogeneous.py`)**: Hungarian (`linear_sum_assignment`) slot assignment for single- and multi-target encirclement, multi-threat evasion, and adaptive `SCOUT` / `RELAY` connectivity bridging under agent attrition.
- **Search-and-Rescue & Coverage Baselines (`behaviors/sar.py`, `behaviors/baselines.py`)**: Obstacle-avoidance SAR with hidden-target discovery benchmarked against `RandomWalkController` and `LawnmowerController`.
- **Closed-Loop CMA-ES Tuning (`core/optimizer.py`, `scripts/tune_cmaes.py`)**: Pure-NumPy $(\mu, \lambda)$-CMA-ES tuning controller gains against multi-seed SAR coverage, discovery latency, and safety penalties.
- **Parallel Experiment Runner (`scripts/sweep.py`)**: `ProcessPoolExecutor` parameter sweeps exporting structured CSV/Parquet datasets (`docs/results/`) and phase diagrams.

### Visualization, Replay & Sim-to-Real Bridge
- **Interactive Visualization & Deterministic Replay (`viz/`)**: Pygame `SwarmApp` & `SwarmRenderer` with live parameter perturbation hotkeys, GIF/MP4 export (`FrameRecorder`), and `.npz` recording/scrubbing (`TrajectoryRecorder`, `TrajectoryReplay`).
- **ROS 2 / PX4 Sim-to-Real Bridge (`bridge/adapters.py`)**: Dependency-isolated adapters mapping `SimState` ($N \le 20$) to ROS 2 REP-103 `TwistCommand`, PX4 `VelocityNedCommand` (`rep103_to_ned`), `Ros2TwistPublisher`, `MavsdkOffboardBridge`, and fail-safe hover via `OffboardWatchdog`.
- **Reproducibility & Quantitative Metrics (`core/config.py`, `core/metrics.py`)**: Deterministic `seed` + SHA-256 `config_hash` logging alongside polarization ($\Phi$), angular momentum ($M$), algebraic connectivity ($\lambda_2$), collision count, minimum separation, coverage fraction, lattice energy, time-to-encircle, and post-loss recovery time.

---

## Installation & Quickstart

The suite currently contains <!-- BEGIN:TEST_COUNT -->98<!-- END:TEST_COUNT --> automated tests.

```bash
# 1. Install package with all extras (or use pip install -r requirements-lock.txt for exact pins)
pip install -e ".[all]"

# 2. Run the full test suite (unit, phase, reproduction, failure-injection & benchmark tests)
make test

# 3. Run deterministic seeded demo (logs config_hash + metrics JSON, exports swarm_demo.gif)
make demo

# 4. Regenerate all Tier 1-3 scientific plots
make plots

# 5. Run parallel parameter sweep (exports CSV, Parquet, and phase diagram)
make sweep
```

*(On Windows without `make`, run commands directly from the repo root: `pytest -v`, `python scripts/demo.py`, `python scripts/generate_tier1_plots.py`, `python scripts/generate_tier2_plots.py`, `python scripts/generate_tier3_plots.py`, `python scripts/sweep.py`.)*

---

## Qualitative Reproductions & Technical Studies

### 1. Vicsek Model: Order Parameter vs. Noise (Finite-Size Study)
Sweeping angular noise $\eta$ at fixed density $\rho = 0.0625$ across $N \in \{50, 100, 250, 500\}$ shows the order-disorder transition sharpening as system size $N$ increases, with finite-size critical noise estimates exported to [`docs/results/vicsek_critical.csv`](docs/results/vicsek_critical.csv).

<!-- BEGIN:VICSEK_TABLE -->
| $N$ | Box $L$ | $\eta_c$ ($\Phi = 0.5$) | $\eta_{\chi\text{ peak}}$ | Max $\chi$ |
| :---: | :---: | :---: | :---: | :---: |
| 50 | 28.28 | 0.5775 | 0.700 | 0.138 |
| 100 | 40.00 | 0.5595 | 0.700 | 0.297 |
| 250 | 63.25 | 0.5207 | 0.550 | 2.093 |
| 500 | 89.44 | 0.5150 | 0.600 | 2.486 |
<!-- END:VICSEK_TABLE -->

![Vicsek Finite-Size Study](docs/figures/vicsek_finite_size.png)

### 2. Couzin Collective Phases (Zone-Width Sweep)
Sweeping orientation ($r_{\text{ori}}$) and attraction ($r_{\text{att}}$) radii reproduces the **Swarm** (low $\Phi$, low $M$), **Torus / Milling** (low $\Phi$, high $M$), and **Parallel** (high $\Phi$, low $M$) regimes.

![Couzin Phase Sweep](docs/figures/couzin_phases.png)

### 3. Olfati-Saber $\alpha$-Lattice Convergence vs. Fragmentation
Properly tuned interaction range and gains ($r_{\text{interact}}=18, c_1^\alpha=1.5$) converge to low lattice energy $E(t)$ while preserving algebraic connectivity ($\lambda_2 > 0$), whereas under-tuned cutoff/gains fragment into disconnected clusters.

![Olfati-Saber Convergence and Fragmentation](docs/figures/olfati_saber_convergence.png)

### 4. Failure-Injection Study (10%, 30%, and 50% Mid-Run Agent Loss)
Killing 10%, 30%, or 50% of agents mid-run ($t = 3.0\text{s}$) during both flocking and encirclement demonstrates graceful degradation of $\lambda_2(t)$, collision-free minimum separation, and rapid recovery of encirclement radial error.

![Failure Injection Study](docs/figures/failure_injection.png)

### 5. Honest Sensing: Metric vs. Topological $k$-NN Under Impairments
Compares ideal 360° metric flocking against topological $k=7$ nearest neighbors, both with and without realistic onboard impairments (240° FOV blind zone, Gaussian pos/vel noise, 10% dropout, 2-step communication delay).

![Honest Sensing Comparison](docs/figures/sensing_comparison.png)

### 6. Scalable Neighbor Indexing ($N = 100 \to 10{,}000$)
Head-to-head build + query scaling of SciPy `cKDTree` (with Numba pair expansion) vs. the Numba spatial hash grid at fixed agent density $\rho$.

![Neighbor Scaling](docs/figures/neighbor_scaling.png)

### 7. Stigmergy Coverage Baselines & 3D Quadrotor Wind Response
Compares ACO pheromone-repulsion search against Lawnmower and Random Walk baselines, alongside 3D quadrotor flocking enforcing a 30° tilt-saturation limit under turbulent wind gusts.

![Stigmergy and Quadrotor 3D](docs/figures/stigmergy_quadrotor.png)

### 8. Search-and-Rescue Benchmark & CMA-ES Optimization
Obstacle-avoiding ACO Swarm SAR benchmarked against Lawnmower and Random Walk baselines, plus closed-loop CMA-ES parameter tuning improving SAR objective loss and explored coverage.

![SAR Benchmark](docs/figures/sar_benchmark.png)
![CMA-ES Optimization](docs/figures/cmaes_optimization.png)

### 9. Parallel Parameter Sweep Phase Diagram
Multi-core `ProcessPoolExecutor` sweep across $r_{\text{interact}}$ and $c_1^\alpha$, exported to [`docs/results/sweep_results.csv`](docs/results/sweep_results.csv) and [`docs/results/sweep_results.parquet`](docs/results/sweep_results.parquet).

![Sweep Phase Diagram](docs/figures/sweep_phase_diagram.png)

---

## Scaling Benchmarks

Benchmarked after Numba JIT warmup (`tests/test_benchmarks.py`):

<!-- BEGIN:BENCHMARK_TABLE -->
| Agents ($N$) | Steps | Mean Step Time (ms) | Throughput (agent-steps/s) |
| :---: | :---: | :---: | :---: |
| 50 | 50 | 0.200 | 249,945 |
| 500 | 30 | 1.416 | 353,166 |
| 5,000 | 10 | 41.790 | 119,644 |
<!-- END:BENCHMARK_TABLE -->

## Generated Figures

<!-- BEGIN:FIGURES_TABLE -->
| Figure Artifact | Format | Size (KB) |
| :--- | :---: | :---: |
| [`cmaes_optimization.png`](docs/figures/cmaes_optimization.png) | `PNG` | 112.2 |
| [`couzin_phases.png`](docs/figures/couzin_phases.png) | `PNG` | 65.1 |
| [`failure_injection.png`](docs/figures/failure_injection.png) | `PNG` | 224.8 |
| [`neighbor_scaling.png`](docs/figures/neighbor_scaling.png) | `PNG` | 69.2 |
| [`olfati_saber_convergence.png`](docs/figures/olfati_saber_convergence.png) | `PNG` | 99.9 |
| [`sar_benchmark.png`](docs/figures/sar_benchmark.png) | `PNG` | 114.9 |
| [`sensing_comparison.png`](docs/figures/sensing_comparison.png) | `PNG` | 169.8 |
| [`stigmergy_quadrotor.png`](docs/figures/stigmergy_quadrotor.png) | `PNG` | 118.5 |
| [`swarm_demo.gif`](docs/figures/swarm_demo.gif) | `GIF` | 5332.3 |
| [`sweep_phase_diagram.png`](docs/figures/sweep_phase_diagram.png) | `PNG` | 62.6 |
| [`vicsek_finite_size.png`](docs/figures/vicsek_finite_size.png) | `PNG` | 98.2 |
<!-- END:FIGURES_TABLE -->

---

## Validity, Scope & CI

- **Model Validity & Limitations:** See [`docs/VALIDITY.md`](docs/VALIDITY.md) for a breakdown of what is verified against analytical theory/published benchmarks, what remains heuristic/contested, and known modeling simplifications.
- **Continuous Integration:** GitHub Actions ([`.github/workflows/ci.yml`](.github/workflows/ci.yml)) runs the full <!-- BEGIN:TEST_COUNT -->98<!-- END:TEST_COUNT -->-test `pytest` suite and benchmark regression checks on every push and pull request to `main`.
- **Civilian & Academic Scope:** Strictly focused on search-and-rescue, environmental coverage, and collision-free collective navigation.

---

## Repository Structure

```text
bio-swarm-sim/
├── .github/workflows/      # CI pipeline (pytest + benchmark regression)
├── src/bioswarm/
│   ├── core/               # Engine, config (+ config_hash), sensing, 3D quadrotor, flocking, neighbors, pheromones, metrics, CMA-ES
│   ├── behaviors/          # Forces (Hungarian encircle), FSM + gossip arbitration, heterogeneous roles, SAR, baselines
│   ├── bridge/             # ROS 2 REP-103 Twist, PX4 MAVSDK NED, and OffboardWatchdog adapters
│   ├── viz/                # Pygame app, renderer, GIF/MP4 exporter, and deterministic .npz replay
│   ├── models/             # Vicsek and Couzin collective motion reference models + critical-noise sweep
│   └── config.yaml         # Packaged default simulation parameters
├── configs/
│   └── default.yaml        # Default simulation parameters copy
├── scripts/                # Demo runner, Tier 1-3 plot generators, Vicsek sweep, CMA-ES tuner, sweep, README updater
├── tests/                  # Unit, phase (1-6), reproduction, failure-injection, benchmark, and viz tests
├── docs/
│   ├── INTERFACES.md       # Shared interface & schema contract
│   ├── VALIDITY.md         # Verified, contested, and simplified modeling assumptions
│   ├── figures/            # Demo GIF, metrics JSON, and Tier 1-3 scientific plots
│   └── results/            # Parallel sweep outputs (CSV & Parquet)
├── research/               # Ethology, collective motion, Olfati-Saber, stigmergy, Phase 1-6 study specs & syntheses
├── web/                    # Standalone interactive HTML5/Canvas browser simulator (index.html)
├── CITATION.cff            # Citation metadata
├── LICENSE                 # MIT License
├── Makefile                # One-command test, demo, plots, and sweep targets
├── pyproject.toml          # Package metadata, extras & pytest configuration
└── requirements-lock.txt   # Exact pinned Python dependencies
```

## Citation & License

Released under the [MIT License](LICENSE). If you use this project in academic work, see [`CITATION.cff`](CITATION.cff).
