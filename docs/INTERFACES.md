# Shared Interface Contract (`docs/INTERFACES.md`)

All modules live under `src/bioswarm/` (installed as `bioswarm`).
Imports use `bioswarm.core.*`, `bioswarm.behaviors.*`, `bioswarm.bridge.*`, `bioswarm.viz.*`, `bioswarm.models.*`.
All interface changes must be recorded here before modifying dependent modules.

## 1. Enums & Constants

```python
from enum import IntEnum

class Mode(IntEnum):
    FLOCK = 0
    SEARCH = 1
    ENCIRCLE = 2
    EVADE = 3
    SHELTER = 4

class Role(IntEnum):
    SCOUT = 0
    RELAY = 1
```

## 2. Configuration Schema (`core.config.SimConfig`)

Loaded from a single YAML file via `load_config(path: str | Path) -> SimConfig`.

```yaml
seed: 42
world:
  width: 200.0
  height: 200.0
  boundary: "toroidal"   # "toroidal" | "walled"
sim:
  dt: 0.02
  n_agents: 50
  max_speed: 12.0
  max_accel: 25.0
  damping: 0.1
  r_collision: 1.5
neighbors:
  r_interact: 18.0
  r_desired: 12.0
  method: "kdtree"       # "kdtree" | "hash"
flocking:
  eps: 0.1
  a: 5.0
  b: 5.0
  h: 0.2
  c1_alpha: 1.5
  c2_alpha: 0.8
  c1_gamma: 0.5
  c2_gamma: 0.5
pheromone:
  grid_w: 50
  grid_h: 50
  diffusion: 2.0
  decay: 0.05
  deposit_rate: 1.0
  repulsion_gain: 18.0
behaviors:
  encircle_radius: 25.0
  encircle_gain: 2.5
  encircle_tangential_speed: 6.0
  evade_radius: 30.0
  evade_gain: 40.0
  fountain_gain: 20.0
  shelter_gain: 2.0
  shelter_radius: 15.0
  threat_detect_radius: 35.0
  threat_clear_radius: 50.0
  target_detect_radius: 60.0
viz:
  width_px: 1000
  height_px: 700
  fps: 60
  headless: false
  record_path: ""
```

## 3. Simulation State (`core.state.SimState`)

```python
@dataclass
class SimState:
    N: int
    pos: np.ndarray          # float64 (N, 2)
    vel: np.ndarray          # float64 (N, 2)
    acc: np.ndarray          # float64 (N, 2)
    mode: np.ndarray         # int32 (N,) values from Mode
    alive: np.ndarray        # bool (N,)
    step_count: int
    sim_time: float
    pheromone: np.ndarray    # float64 (grid_h, grid_w)
    visited: np.ndarray      # bool (grid_h, grid_w)
    target_pos: np.ndarray   # float64 (2,)
    target_vel: np.ndarray   # float64 (2,)
    threat_pos: np.ndarray   # float64 (2,)
    threat_vel: np.ndarray   # float64 (2,)
    shelter_pos: np.ndarray  # float64 (2,)
    obstacles: np.ndarray    # float64 (M, 3) -> (x, y, radius)
    altitude: np.ndarray | None = None   # float64 (N,) 2.5D/3D z position
    vel_z: np.ndarray | None = None      # float64 (N,) 2.5D/3D z velocity
    wind_vec: np.ndarray | None = None   # float64 (N, 3) sampled wind
    roles: np.ndarray | None = None      # int32 (N,) values from Role
    targets: np.ndarray | None = None    # float64 (Kt, 2) multi-target positions
    threats: np.ndarray | None = None    # float64 (Kh, 2) multi-threat positions
```

## 4. Spatial Neighbor Query API (`core.neighbors.NeighborIndex`)

- `build_neighbor_index(pos: np.ndarray, alive: np.ndarray, r_max: float, world_size: tuple[float, float], boundary: str, method: str = "kdtree") -> NeighborIndex`
- `NeighborIndex.query_pairs(r: float) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]`
  Returns `(src, dst, dx, dy)` where `src, dst` are `int64 (K,)` alive agent indices (`src != dst`, `0 < dist(src, dst) <= r`), and `dx, dy` are `float64 (K,)` displacement vectors `pos[dst] - pos[src]` respecting minimum-image convention if `boundary == "toroidal"`.
- `NeighborIndex.query_radius(i: int, r: float) -> np.ndarray`
  Returns `int64` array of alive neighbor indices `j != i` within `r`.

## 5. Force-Function Signature

All force functions in `core` and `behaviors` MUST conform to:

```python
def compute_<name>_force(
    state: SimState,
    neighbors: NeighborIndex,
    cfg: SimConfig,
    mask: np.ndarray | None = None,
) -> np.ndarray:
    ...
```

- Returns `np.ndarray` of shape `(state.N, 2)`, `float64`.
- Entries where `~state.alive` or (`mask is not None and ~mask`) MUST be `0.0`.
- Returned forces are finite (no NaN or Inf).

## 6. Pheromone Field Solver (`core.pheromone.PheromoneField`)

- `PheromoneField(grid_w: int, grid_h: int, world_w: float, world_h: float, diffusion: float, decay: float, boundary: str)`
- `max_stable_dt() -> float`: returns `1.0 / (4.0 * D / min(dx, dy)**2 + decay)` (or `inf` if `D == 0 and decay == 0`).
- `verify_stability(dt: float) -> None`: raises `ValueError` if `dt > max_stable_dt()`.
- `deposit(pos: np.ndarray, alive: np.ndarray, amount: float, dt: float) -> None`
- `step(dt: float) -> None`: verifies stability for actual `dt`, advances diffusion + decay.
- `sample_gradient(pos: np.ndarray) -> np.ndarray`: returns `(N, 2)` finite-difference gradient at agent positions.

## 7. Engine Step & Double-Integrator (`core.engine.SwarmEngine`)

- `SwarmEngine(cfg: SimConfig, force_fn: ForceCallback | None = None, sensing_cfg: SensingConfig | None = None)`
  When `sensing_cfg` is provided, `step()` uses `SensingModel` (`SensedNeighborIndex`) for neighbor queries and stores `last_sensed_edges`.
- `QuadrotorEngineAdapter(quad_cfg: QuadrotorConfig, sim_cfg: SimConfig | None = None)` in `core.dynamics3d`:
  Exposes `.state` (`SimState` with `altitude`, `vel_z`, `wind_vec`), `.step(dt)`, and `.quad` (`QuadrotorSwarm3D`) for unified 3D/viz/metrics compatibility.
- `step(dt: float | None = None) -> SimState`: fixed-timestep update independent of rendering.
  - Integrates `acc = clip_norm(total_force - damping * vel, max_accel)`
  - `vel = clip_norm(vel + acc * dt, max_speed)`
  - `pos = apply_boundary(pos + vel * dt, world, boundary)`
  - Updates `pheromone` and `visited`.
- `set_force_callback(fn: ForceCallback) -> None`

## 8. Metrics API (`core.metrics`)

- `polarization(vel: np.ndarray, alive: np.ndarray) -> float`
- `angular_momentum(pos: np.ndarray, vel: np.ndarray, alive: np.ndarray) -> float`
- `algebraic_connectivity(pos: np.ndarray, alive: np.ndarray, r_comm: float, world_size: tuple[float, float], boundary: str) -> float`
- `collision_count(pos: np.ndarray, alive: np.ndarray, r_collision: float, world_size: tuple[float, float], boundary: str) -> int`
- `coverage_fraction(visited: np.ndarray) -> float`
- `lattice_energy(pos: np.ndarray, alive: np.ndarray, r_desired: float, r_interact: float, world_size: tuple[float, float], boundary: str) -> float`
- `compute_metrics(state: SimState, cfg: SimConfig) -> dict[str, float | int]`
