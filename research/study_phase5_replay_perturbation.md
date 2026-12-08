# Phase 5 Study: Interactive Phase-Transition Perturbation & Deterministic Replay Inspector

**Scope Constraint:** Decentralized Bio-Swarm Robotics Study (`n_agents <= 20`).  
**Inspected Sources:**
- `c:\bio-swarm\build\viz\app.py` (`SwarmApp`)
- `c:\bio-swarm\build\viz\renderer.py` (`SwarmRenderer`)
- `c:\bio-swarm\build\viz\exporter.py` (`FrameRecorder`)
- `c:\bio-swarm\build\tests\test_viz.py`
- Supporting core contracts: `core/config.py`, `core/state.py`, `core/engine.py`, `core/sensing.py`

---

## 1. Research Question (RQ5) & Hypothesis (H5)

### RQ5
Can live interactive parameter perturbations (sensing noise, dropout probability, interaction radius `r_interact`, wind vector, and `topology_mode`) be integrated into `SwarmApp` alongside a deterministic `.npz` trajectory recorder and bidirectional frame scrubber such that:
1. Operators can trigger and observe order–disorder / metric–topological phase transitions in real time via hotkeys and HUD telemetry, and
2. Headless or interactive replay from the recorded `.npz` artifact reproduces both the exact `SimState` sequence and rendered metrics with bit-level / float64 parity?

### H5 (Falsifiable Hypothesis)
If `SwarmApp` records (a) canonical `SimConfig` + `SensingConfig` metadata (`config_hash(cfg)`), (b) per-step `SimState` arrays in a structured `.npz` archive, and (c) timestamped perturbation events keyed by `step_count`, then for `n_agents <= 20`:
1. **Trajectory Parity:** Replaying the `.npz` trajectory or re-running `SwarmEngine` headlessly with the recorded seed and perturbation event log yields **bit-exact** (`np.array_equal`) agreement on `pos`, `vel`, `acc`, `mode`, `alive`, `pheromone`, `visited`, `wind_vec`, and `step_count` across all steps $t \in [0, T]$.
2. **Scrubbing Idempotence:** Seeking forward or backward to any frame $t$ in `SwarmRenderer` produces identical `compute_metrics(state, cfg)` values and identical trail/sparkline history windows as sequential forward playback to step $t$, without mutating `SimState`.

---

## 2. Gap Analysis

### 2.1 `SwarmApp` (`c:\bio-swarm\build\viz\app.py`)
| Area | Current Implementation | Phase 5 Gap |
| :--- | :--- | :--- |
| **Engine & Sensing Wiring** | `SwarmEngine(cfg, self.force_fn)` is instantiated without `sensing_cfg` (`app.py:38`, `53`). | `self.engine.sensing_model` is `None`; `pos_noise_std`, `vel_noise_std`, `dropout_prob`, `topology_mode`, `r_sense`, and `fov_rad` cannot be perturbed or visualized. |
| **Live Perturbation Hotkeys** | `_handle_event` only supports `Space` (pause), `R` (reset), `0`/`1-5` (force `Mode`), `H`/`T`/`V` (visual toggles), `K` (kill 10%), and mouse clicks for `target_pos`/`threat_pos`/`shelter_pos` (`app.py:66-105`). | Missing hotkeys to perturb `pos_noise_std` / `vel_noise_std`, `dropout_prob`, `r_interact` (and `r_sense`), `wind_vec`, and `topology_mode` (`"metric"` $\leftrightarrow$ `"topological"`), as well as replay scrubbing controls (`Left`/`Right`, `Home`/`End`, `[`/`]`). |
| **Replay & Scrubbing Loop** | `run()` couples `self.engine.step(dt)` directly to wall-clock `accumulator` (`app.py:136-144`) and only exports `.gif`/`.mp4` via `FrameRecorder` (`app.py:40-44`, `156-176`). | No `replay_path` / `--replay` CLI flag, no `.npz` trajectory load/save path, no paused frame-stepping or bidirectional scrubbing state machine (`cursor_idx`), and no perturbation event log for deterministic re-simulation. |
| **Wall-Clock vs. Deterministic Stepping** | In non-headless mode, `frame_elapsed = min(clock.tick(fps) / 1000.0, 0.1)` (`app.py:132`) drives `while accumulator >= dt` (`app.py:138`). | Variable `frame_elapsed` changes how many physics steps occur per rendered frame; `.npz` recording must record per-physics-step (at `step_count`), not per-render-frame. |

### 2.2 `SwarmRenderer` (`c:\bio-swarm\build\viz\renderer.py`)
| Area | Current Implementation | Phase 5 Gap |
| :--- | :--- | :--- |
| **HUD Telemetry** | `_draw_hud` displays `Step`, `t`, `Alive`, `Arbitration`, 3 sparklines (`polarization`, `algebraic_connectivity`, `coverage_fraction`), `Mode Counts`, and static `Controls` (`renderer.py:336-412`). | Does not display active perturbation parameters (`topology_mode`, `r_interact`, `pos_noise_std`, `dropout_prob`, mean `wind_vec`) or replay scrubber bar (`frame t / T`, `[REPLAY]` badge). |
| **Sensing & Edge Overlays** | `render()` accepts `edges`, `fov_rad`, and `r_sense` (`renderer.py:421-423`), and has `show_fov`, `show_edges`, `show_wind`, `show_altitude` flags (`renderer.py:49-52`). | `SwarmApp.run()` never passes `edges=self.engine.last_sensed_edges`, `fov_rad`, or `r_sense` to `renderer.render(...)`, and `_handle_event` has no hotkeys to toggle `show_edges`, `show_fov`, or `show_wind`. |
| **Bidirectional Scrubbing History** | `_record_state` appends to `self._trails` (`deque(maxlen=24)`) and `self._history` (`deque(maxlen=160)`) only when `state.step_count != self._last_step` (`renderer.py:114-120`). | Append-only deques corrupt trails and sparklines when scrubbing backward ($t \to t - 1$) or jumping ($t_a \to t_b$). Scrubbing requires either stateless window slicing from the `.npz` trajectory buffer or `renderer.reset()` + window backfill $[t - W, t]$. |

### 2.3 `FrameRecorder` (`c:\bio-swarm\build\viz\exporter.py`) & `test_viz.py`
| Area | Current Implementation | Phase 5 Gap |
| :--- | :--- | :--- |
| **Export Formats** | `FrameRecorder` only buffers RGB `uint8` frames (`(H, W, 3)`) and saves `.gif` or `.mp4` (`exporter.py:6-53`). | No structured numerical trajectory recorder (`.npz`) for `SimState` arrays, config metadata, or perturbation events. |
| **Test Coverage (`tests/test_viz.py`)** | Tests `SwarmRenderer` immutability & toggles, `FrameRecorder` `.gif` export, and `SwarmApp` headless `max_steps=15` `.gif` export (`test_viz.py:47-155`). | No tests for `.npz` round-trip schema, live-vs-headless parity, bidirectional scrubbing idempotence, or perturbation hotkey bounds/invariants. |

---

## 3. Interactive Perturbation Design (Hotkeys & HUD Telemetry)

All live perturbations must respect `validate_config(cfg)` (`core/config.py:116-142`) and `SensingConfig` invariants (`core/sensing.py:17-26`):

| Parameter | Target Field | Proposed Hotkeys | Bounds / Invariant Guard |
| :--- | :--- | :--- | :--- |
| **Sensing Noise** | `sensing_cfg.pos_noise_std` | `N` / `Shift+N` ($\pm 0.25\text{ m}$) | `>= 0.0` (e.g., clamped to `[0.0, 5.0]`) |
| **Dropout Prob** | `sensing_cfg.dropout_prob` | `D` / `Shift+D` ($\pm 0.05$) | Clamped to `[0.0, 0.95]` |
| **Interaction Radius** | `cfg.neighbors.r_interact` & `sensing_cfg.r_sense` | `[` / `]` ($\pm 2.0\text{ m}$) | `r_desired <= r_interact`; if `boundary == "toroidal"`, `< 0.5 * min(width, height)` (`config.py:127-130`) |
| **Wind Vector** | `state.wind_vec` (shape `(N, 2)` or `(N, 3)`) | `Arrow` keys or `W` / `Shift+W` ($\Delta w_x, \Delta w_y = \pm 0.5\text{ m/s}$) | Initialized to zeros if `None`; zeroed on `R` reset unless locked |
| **Topology Mode** | `sensing_cfg.topology_mode` | `M` (toggle `"metric"` $\leftrightarrow$ `"topological"`) | Validated in `{"metric", "topological"}` (`sensing.py:65`) |
| **Replay Scrubbing** | `replay_cursor` | `,` / `.` (step $\mp 1$), `Shift+,` / `Shift+.` ($\mp 10$), `Home`/`End` | Clamped to `[0, T - 1]`; auto-pauses on scrub |

**HUD Telemetry Additions (`SwarmRenderer._draw_hud`):**
- Add a compact **Perturbations** block showing: `Topo: metric|topo(k=7)`, `r_int: XX.Xm`, `Noise: X.XXm`, `Drop: XX%`, and `Wind: (wx, wy)`.
- When in replay mode, render a **Replay Scrubber** bar (`Frame t / T`) and `[REPLAY]` status tag in the header.
- Pass `edges=self.engine.last_sensed_edges`, `fov_rad`, and `r_sense` from `SwarmApp.run()` into `SwarmRenderer.render(...)`.

---

## 4. Proposed `.npz` Trajectory Schema (`n_agents <= 20`)

To guarantee deterministic replay and bidirectional scrubbing without re-running physics during scrubbing, a `TrajectoryRecorder` (or `.npz` backend alongside `FrameRecorder`) should store compressed NumPy arrays (`np.savez_compressed`) keyed by step index `t = 0 .. T-1`:

### 4.1 Required Arrays & Dtypes
Let $T$ be the number of recorded steps, $N \le 20$ (`cfg.sim.n_agents`), and $(H_g, W_g)$ be `(cfg.pheromone.grid_h, cfg.pheromone.grid_w)`:

| Key | Shape | Dtype | Description |
| :--- | :--- | :--- | :--- |
| `step_count` | `(T,)` | `int64` | Monotonic simulation step index |
| `sim_time` | `(T,)` | `float64` | Simulation clock `state.sim_time` |
| `pos` | `(T, N, 2)` | `float64` | Agent positions |
| `vel` | `(T, N, 2)` | `float64` | Agent velocities |
| `acc` | `(T, N, 2)` | `float64` | Agent accelerations |
| `mode` | `(T, N)` | `int32` | `Mode` enum values |
| `alive` | `(T, N)` | `bool` | Alive mask |
| `pheromone` | `(T, H_g, W_g)` | `float64` | Pheromone concentration grid |
| `visited` | `(T, H_g, W_g)` | `bool` | Coverage visited mask |
| `target_pos` | `(T, 2)` | `float64` | Target marker position |
| `threat_pos` | `(T, 2)` | `float64` | Threat marker position |
| `shelter_pos` | `(T, 2)` | `float64` | Shelter marker position |
| `wind_vec` | `(T, N, 2)` | `float64` | Per-agent wind vector (zeros if `None`) |
| `metrics_polarization` | `(T,)` | `float64` | Cached order parameter |
| `metrics_alg_conn` | `(T,)` | `float64` | Cached algebraic connectivity |
| `metrics_coverage` | `(T,)` | `float64` | Cached coverage fraction |
| `meta_json` | `()` (0-d scalar) | `str` (`<U...`) | JSON string containing `schema_version`, `config_hash(cfg)`, full `asdict(cfg)`, `asdict(sensing_cfg)`, `seed`, and `events` list |

**Perturbation Event Log (`meta_json["events"]`):**
Each interactive perturbation (hotkey, mouse click, `K` kill) appends a deterministic record:
```json
{"step": 142, "kind": "sensing_param", "field": "dropout_prob", "value": 0.25}
```
This enables **two** replay modes:
1. **Snapshot Scrubbing (O(1) random access):** Directly hydrates `SimState` from frame `t` of the `.npz` for instant bidirectional scrubbing.
2. **Re-Simulation Parity Check:** Replays `SwarmEngine` from `seed` + `cfg` + `events` headlessly and verifies exact match against the `.npz` arrays.

**Memory Footprint (`n_agents <= 20`, $H_g = W_g = 50$, $T = 1000$ steps):**
- Agent kinematics (`pos`, `vel`, `acc`, `wind_vec`): $1000 \times 20 \times 2 \times 8\text{ B} \times 4 \approx 1.28\text{ MB}$ uncompressed.
- Pheromone + visited grids: $1000 \times 50 \times 50 \times (8 + 1)\text{ B} \approx 22.5\text{ MB}$ uncompressed (~2–4 MB compressed with `np.savez_compressed`).

---

## 5. Replay-Parity Verification Protocol (`n_agents <= 20`)

To falsify or confirm **H5**, the test suite (`tests/test_viz.py` or a dedicated `tests/test_replay_parity.py`) should execute the following 4-stage protocol:

1. **Deterministic Dual-Run Parity (Live-Mode Event Injection vs. Headless Re-Simulation):**
   - Construct a `SimConfig` with `n_agents <= 20` (e.g., `n_agents=16`, `seed=42`) and a `SensingConfig`.
   - Run **Session A** (`SwarmApp` with `headless=True`, `max_steps=100`, `.npz` recording enabled) while injecting a scripted sequence of perturbation events at fixed steps (e.g., step 20: `topology_mode="topological"`, step 40: `pos_noise_std=0.5`, step 60: `dropout_prob=0.15`, step 80: `wind_vec=[1.0, -0.5]`, `r_interact=22.0`).
   - Run **Session B** (headless `SwarmEngine` initialized from the `.npz` `meta_json`, applying `meta_json["events"]` at each matching `step_count`).
   - **Assertion:** For every step $t \in [0, 99]$, assert `np.array_equal` (bit-exact) on `pos`, `vel`, `acc`, `mode`, `alive`, `pheromone`, `visited`, `wind_vec`, and `step_count`.

2. **Snapshot Hydration & Metrics Parity:**
   - Load the `.npz` into `ReplayInspector` and hydrate `SimState` at random indices $t \in \{0, 25, 50, 75, 99\}$.
   - Recompute `m = compute_metrics(state_t, cfg)` and assert `np.isclose(..., rtol=0.0, atol=1e-15)` against `metrics_polarization[t]`, `metrics_alg_conn[t]`, and `metrics_coverage[t]`.

3. **Bidirectional Scrubbing Idempotence:**
   - Render frames sequentially $t = 0 \to 50$ and capture `rgb_forward_50`.
   - Scrub forward to $t = 80$, then backward to $t = 50$ (rebuilding `SwarmRenderer` trail/sparkline window from $[50 - W, 50]$), and capture `rgb_scrub_50`.
   - **Assertion:** `np.array_equal(rgb_forward_50, rgb_scrub_50)` must be `True` (pixel-exact).

4. **Invariant Guard Tests:**
   - Verify that hotkey perturbations cannot set `r_interact < r_desired`, `r_interact >= 0.5 * min(width, height)` (toroidal), `dropout_prob` outside `[0.0, 1.0)`, or `pos_noise_std < 0.0`.
