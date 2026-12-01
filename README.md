# bio-swarm-sim

A modular, deterministic 2D multi-agent swarm simulation engine in Python, grounded in mathematical models of collective motion, ethology, and decentralized coordination.

## Overview

`bio-swarm-sim` translates formal bio-inspired swarm models into a testable, config-driven simulation engine:

- **Olfati-Saber $\alpha$-Lattice Flocking (`core/flocking.py`)**: Smooth $\sigma$-norm distance metrics, $C^1$ cosine bump functions ($\rho_h$), and pairwise attraction/repulsion + velocity alignment.
- **Reaction-Diffusion Digital Pheromones (`core/pheromone.py`)**: Eulerian 2D scalar field supporting isotropic diffusion, linear decay, agent deposition, and spatial gradient sampling (with toroidal and walled boundaries).
- **Spatial Neighbor Indexing (`core/neighbors.py`)**: Configurable `kdtree` and spatial `hash` neighbor lookup.
- **5-State Behavioral FSM (`behaviors/state_machine.py`, `behaviors/forces.py`)**: Priority-based mode arbitration with hysteresis across `FLOCK`, `SEARCH`, `ENCIRCLE`, `EVADE`, and `SHELTER` modes (including flash expansion and fountain-effect evasion).
- **Visualization & Export (`viz/`)**: Pygame-based renderer (`viz/renderer.py`), application runner (`viz/app.py`), and multi-frame GIF exporter (`viz/exporter.py`), supporting headless execution.
- **Swarm Metrics (`core/metrics.py`)**: Vicsek polarization ($\Phi$), angular momentum ($m_{\text{group}}$), algebraic connectivity ($\lambda_2$), lattice energy, coverage fraction, and collision counts.

## Repository Structure

```text
bio-swarm-sim/
├── build/
│   ├── core/               # Engine, config, state, flocking, neighbors, pheromone, metrics
│   ├── behaviors/          # Behavioral force laws & 5-mode finite-state machine
│   ├── viz/                # Renderer, app runner, and GIF exporter
│   ├── tests/              # Unit & integration tests (core, behaviors, viz)
│   ├── config.yaml         # Default simulation parameters
│   ├── INTERFACES.md       # Shared interface & schema contract
│   └── pyproject.toml      # Pytest configuration
└── research/
    ├── 01_ethology.md ... 08_simulation_landscape.md
    ├── 09_audit.md         # Cross-document symbol & consistency audit
    └── SYNTHESIS.md        # Unified notation & verified mathematical catalog
```

## Quickstart

Run the test suite from `build/`:

```bash
cd build
pytest -v
```

Configuration parameters (world size, boundary conditions, flocking gains, pheromone diffusion/decay, and behavioral radii) are defined in [`build/config.yaml`](build/config.yaml) and documented in [`build/INTERFACES.md`](build/INTERFACES.md).

## Research Foundation

All equations, symbol conventions, and model assumptions are documented in [`research/SYNTHESIS.md`](research/SYNTHESIS.md) and the accompanying domain notes (`research/01_*.md` – `09_audit.md`).
