# Phase 1 Study: Honest Onboard Sensing & 3D Quadrotor Unification (`n_agents <= 20`)

## 1. Research Question (RQ1) & Hypothesis (H1)

### RQ1
In decentralized multi-agent swarms of size $N \le 20$, how do **honest onboard sensing/communication constraints**—specifically posterior blind zones ($\text{FOV} < 2\pi$), topological $k$-nearest-neighbor ($k \in \{6, 7\}$) versus metric ($r_{\text{sense}}$) interaction graphs, communication delay $\tau = \text{comm\_delay\_steps} \cdot \Delta t$, packet/sensor dropout ($p_{\text{drop}}$), and relative state noise ($\sigma_{\text{pos}}, \sigma_{\text{vel}}$)—interact with **3D quadrotor physical actuation limits** (thrust bounds $[T_{\min}, T_{\max}]$, tilt cone $\theta_{\max}$, first-order attitude lag $\tau_{\text{att}}$, and spatiotemporal wind gusts) to govern collective order ($\Phi$), algebraic connectivity ($\lambda_2$), safety (collision rate / minimum separation), and trajectory/altitude tracking error?

### H1 (Falsifiable Hypotheses)
1. **H1a (Topological vs. Metric Resilience under Blind Zones & Dropout):** For $N \le 20$ agents, topological $k$-NN ($k \in \{6, 7\}$ bounded by $r_{\text{sense}}$) preserves higher algebraic connectivity ($\lambda_2$) and lower fragmentation than pure metric $r_{\text{sense}}$ under sparse density and posterior blind zones ($\text{FOV} \in [\frac{2\pi}{3}, \frac{4\pi}{3}]$), because each agent maintains bounded out-degree rather than losing all neighbors when inter-agent spacing approaches $r_{\text{sense}}$. However, when $\text{FOV} < \pi$ and $p_{\text{drop}} > 0.2$, directed asymmetry degrades $\Phi$ and increases $\lambda_2$ variance.
2. **H1b (Delay-Induced Instability & Attitude Lag Coupling):** Communication delay $\tau > 0$ combined with quadrotor attitude lag $\tau_{\text{att}}$ (`attitude_tau = 0.12` s) introduces phase lag into velocity-matching ($c_{2,\alpha} \rho (\mathbf{v}_j - \mathbf{v}_i)$) and collision-avoidance terms, causing oscillatory overshoot in $\Phi$ and reduced minimum separation when $\tau + \tau_{\text{att}}$ becomes comparable to the braking timescale $v_{\max} / a_{\max}$.
3. **H1c (Wind Gusts & Thrust/Tilt Saturation):** Under `WindField` gusts ($a_{\text{gust}} \ge 2.0\text{ m/s}$) and drag (`drag_coeff = 0.25`), thrust/tilt saturation ($\theta_{\max} = 30^\circ$, `max_thrust_accel = 20.0` m/s²) clips lateral corrective accelerations, increasing tracking error and collision risk relative to an unconstrained 2D double-integrator baseline.

---

## 2. Codebase Gap Analysis: Wired vs. Missing

Inspected modules in `c:/bio-swarm/build/`: `INTERFACES.md`, `core/sensing.py`, `core/engine.py`, `core/flocking.py`, `core/neighbors.py`, `core/dynamics3d.py`, `core/metrics.py`, `core/state.py`, `behaviors/state_machine.py`, `behaviors/forces.py`, `viz/renderer.py`, and `viz/app.py`.

| Component | What Is Already Wired | What Is Missing / Disconnected |
| :--- | :--- | :--- |
| **`SwarmEngine`** (`core/engine.py`) | Accepts `sensing_cfg: SensingConfig \| None`. When set, `step()` calls `SensingModel.observe_neighbors()`, stores `self.last_sensed_edges`, and wraps them in `SensedNeighborIndex` passed to `force_fn`. | **1. Velocity noise & delay bypass:** `SensedNeighborIndex` only exposes `(src, dst, dx, dy)` via `query_pairs(r)` and `query_radius(i, r)`. Default `_default_force` (`compute_olfati_saber_force` in `core/flocking.py`) reads `state.vel[j]` (true current velocity) rather than `edges.nbr_vel` (delayed + noisy velocity). Thus `vel_noise_std` and velocity `comm_delay_steps` are **silently bypassed** unless a caller manually wires `compute_sensed_flocking_force` (`core/sensing.py`).<br>**2. No 3D/sensing unification:** `SwarmEngine` only runs 2D double-integrator dynamics. |
| **`ModeArbitrator` & `GossipModeArbitrator`** (`behaviors/state_machine.py`) | `ModeArbitrator` uses `neighbors.query_pairs(cfg.neighbors.r_interact)` for degree-based `FLOCK`/`SEARCH` hysteresis. `GossipModeArbitrator` adds local target/threat range checks and multi-hop neighbor gossip over `neighbors.query_pairs()` with `ttl` and `max_hops`. | **1. Global oracle in `ModeArbitrator`:** `ModeArbitrator.update_modes()` computes exact distances to `state.threat_pos` and `state.target_pos` for all agents (no FOV, no noise, no delay).<br>**2. Partial oracle in `GossipModeArbitrator`:** Uses `d_thrt_true` / `d_targ_true` isotropically (ignores `fov_rad`, `pos_noise_std`, `dropout_prob`, `comm_delay_steps` on target/threat observation) and writes exact `state.threat_pos` / `state.target_pos` into `*_pos_est` on direct detection.<br>**3. `SwarmApp` default:** `viz/app.py` instantiates `ModeArbitrator()`, not `GossipModeArbitrator`. |
| **`QuadrotorEngineAdapter` & `QuadrotorSwarm3D`** (`core/dynamics3d.py`) | `QuadrotorSwarm3D` implements 3D Olfati-Saber flocking + altitude PD hold, thrust saturation (`min_thrust_accel`, `max_thrust_accel`), tilt cone (`max_tilt_rad`), first-order attitude lag (`attitude_tau`), and `WindField` drag. `QuadrotorEngineAdapter` exposes `.state` (`SimState` with `altitude`, `vel_z`, `wind_vec`), `.step(dt)`, and `.cfg` for viz/metrics compatibility. | **1. No `SensingModel` integration:** `QuadrotorSwarm3D._compute_3d_flocking_cmd()` builds an ideal `cKDTree` over true 3D `self.pos` and `self.vel`—no `SensingConfig`, no FOV blind zone, no topological $k$-NN, no comm delay, no dropout/noise.<br>**2. No `force_fn` / `ModeArbitrator` support:** `QuadrotorEngineAdapter` ignores behavior modes (`SEARCH`, `ENCIRCLE`, `EVADE`, `SHELTER`) and does not accept `force_fn` or `sensing_cfg`.<br>**3. No 3D metrics:** `compute_metrics(adapter.state, adapter.cfg)` evaluates 2D `pos`/`vel` only (ignoring `altitude`, `vel_z`, tilt saturation events, and 3D separation). |
| **`SwarmRenderer` & `SwarmApp`** (`viz/renderer.py`, `viz/app.py`) | `SwarmRenderer` already has `show_fov`, `show_edges`, `show_wind`, `show_altitude` flags and `render(..., edges=..., fov_rad=..., r_sense=...)` implementation (draws FOV cone lines, sensed edges, wind compass, altitude-scaled agent triangles). Verified in `tests/test_phase1.py`. | **1. Not wired in `SwarmApp`:** `viz/app.py` never passes `edges=self.engine.last_sensed_edges`, `fov_rad`, or `r_sense` to `renderer.render()`, and has no keyboard toggles for `show_fov`, `show_edges`, `show_wind`, `show_altitude`, nor CLI/config option to run `QuadrotorEngineAdapter` or `SensingConfig`.<br>**2. 2D-projected edge drawing:** `_draw_edges` renders all `SensedEdges` uniformly without distinguishing dropped/delayed edges or 3D altitude. |

---

## 3. Proposed `INTERFACES.md` Deltas (Proposal Only — Do Not Edit `INTERFACES.md`)

1. **Extend `SensedNeighborIndex` (`core/sensing.py`)** with a velocity-aware query or accessor:
   - Add `query_pairs_with_vel(r: float) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]` returning `(src, dst, dx, dy, nbr_vel)` so `compute_olfati_saber_force` and `behaviors.forces` can consume delayed/noisy `nbr_vel` without breaking the existing 4-tuple `NeighborIndex.query_pairs(r)` contract.
2. **Extend `SimConfig` (`core/config.py`)** with optional `sensing:` and `quadrotor:` sections (or document `SensingConfig` and `QuadrotorConfig` in Section 2 of `INTERFACES.md` as first-class config blocks).
3. **Unify `QuadrotorEngineAdapter` (`core/dynamics3d.py`)** with `SwarmEngine` contract:
   - Signature: `QuadrotorEngineAdapter(quad_cfg: QuadrotorConfig, sim_cfg: SimConfig | None = None, sensing_cfg: SensingConfig | None = None, force_fn: ForceCallback | None = None)`
   - Expose `last_sensed_edges: SensedEdges | None` and `sensing_model: SensingModel | None`.
   - Support 3D honest sensing (3D `SensingModel` or planar FOV + vertical `r_sense` cone) inside `_compute_3d_flocking_cmd()`.
4. **Add 3D & Tracking Metrics (`core/metrics.py`)**:
   - `altitude_rmse(altitude: np.ndarray, alive: np.ndarray, z_ref: float) -> float`
   - `saturation_fraction(quad: QuadrotorSwarm3D) -> float` (fraction of alive agents hitting `max_tilt_rad` or `max_thrust_accel`)
   - Optional `compute_metrics_3d(adapter: QuadrotorEngineAdapter) -> dict[str, float | int]`

---

## 4. Controlled Experimental Protocol (`n_agents <= 20`)

### 4.1 Fixed Simulation & Physical Constants
- **Swarm size:** $N = 20$ (with small-swarm sensitivity check at $N = 12$).
- **World & Time:** $200\text{ m} \times 200\text{ m}$ (2D) / $200 \times 200 \times 80\text{ m}$ (3D), $\Delta t = 0.02\text{ s}$, horizon $T = 30\text{ s}$ (1500 steps), `r_desired = 12.0` m, `r_interact = 18.0` m (2D) / `20.0` m (3D), `r_collision = 1.5` m, `max_speed = 12.0` m/s.
- **Replication:** $n_{\text{seeds}} = 20$ independent random seeds per condition.

### 4.2 Independent Variables (Factorial / One-at-a-Time Sweeps)
1. **Interaction Topology:**
   - `metric`: $r_{\text{sense}} \in \{18.0, 22.0\}\text{ m}$
   - `topological`: $k_{\text{topo}} \in \{6, 7\}$ (bounded by $r_{\text{sense}} = 22.0\text{ m}$)
2. **Field of View ($\text{FOV}$):** $\{2\pi\text{ (omnidirectional)}, \frac{4\pi}{3}\ (240^\circ), \pi\ (180^\circ), \frac{2\pi}{3}\ (120^\circ)\}$
3. **Impairments (Delay, Dropout, Noise):**
   - `comm_delay_steps` $\in \{0, 2, 5, 10\}$ ($\tau \in \{0, 40, 100, 200\}\text{ ms}$)
   - `dropout_prob` $\in \{0.0, 0.1, 0.25\}$; `pos_noise_std` $\in \{0.0, 0.2, 0.5\}\text{ m}$; `vel_noise_std` $\in \{0.0, 0.1, 0.3\}\text{ m/s}$
4. **3D Quadrotor Physics & Wind:**
   - Baseline: 2D double-integrator (`SwarmEngine`) vs. 3D quadrotor (`QuadrotorEngineAdapter`)
   - `attitude_tau` $\in \{0.02, 0.12, 0.25\}\text{ s}$, `max_tilt_rad` $\in \{20^\circ, 30^\circ, 45^\circ\}$
   - `WindField`: calm (`steady=(0,0,0), gust_amp=0.0`), nominal (`steady=(1.5,-0.5,0), gust_amp=2.0`), severe (`steady=(3.0,-1.5,0), gust_amp=4.0`)

### 4.3 Dependent Variables (Metrics)
- **Order ($\Phi$):** `polarization(state.vel, state.alive)` averaged over steady-state window $t \in [20, 30]\text{ s}$.
- **Connectivity ($\lambda_2$):** `algebraic_connectivity(...)` (Fiedler value of sensing/comm graph) mean and fraction of steps with $\lambda_2 = 0$ (fragmentation rate).
- **Safety:** Cumulative `collision_count` per agent-second and `minimum_separation` (5th percentile across steps).
- **Tracking & Actuation:** Altitude RMSE $\sqrt{\frac{1}{N_{\text{alive}}} \sum (z_i - z_{\text{ref}})^2}$, velocity tracking error $\|\mathbf{v}_i - \mathbf{v}_{\text{flock\_ideal}}\|$, and tilt/thrust saturation fraction.

### 4.4 Statistical Comparison vs. Global-Perception Baseline
- **Global-Perception Baseline:** `sensing_cfg=None` (omnidirectional $\text{FOV}=2\pi$, metric $r_{\text{interact}}$, $\tau=0$, zero noise/dropout) with `SwarmEngine` (2D) and `QuadrotorSwarm3D` (3D).
- **Paired Tests:** Compare each degraded/3D condition against its matched-seed global baseline using **paired Wilcoxon signed-rank tests** (non-parametric, $\alpha = 0.05$ with Holm-Bonferroni correction across sweep levels) and report **Cliff's $\delta$** effect sizes alongside median and IQR.

### 4.5 Validation Test Specifications
1. **Velocity-Impairment Wiring Test (`tests/test_phase1.py`):** Verify that with `SwarmEngine(..., sensing_cfg=SensingConfig(vel_noise_std=0.5, comm_delay_steps=5))`, the force output differs from `vel_noise_std=0.0, comm_delay_steps=0` (currently **fails** for default `_default_force` due to `compute_olfati_saber_force` reading `state.vel` directly).
2. **FOV Blind-Zone Asymmetry Test:** Place agent $i$ moving $+x$ and agent $j$ directly behind at $(-5, 0)$ with $\text{FOV} = \pi$; assert $(i, j) \notin \text{SensedEdges}$ while $(j, i)$ is retained if $j$ faces $+x$.
3. **Topological $k$-NN Degree Cap Test:** With $N = 20$ clustered within $r_{\text{sense}}$, `topology_mode="topological"`, `k_topo=6`, `dropout_prob=0.0`, `fov_rad=2*pi`, assert out-degree $\le 6$ for every agent.
4. **Quadrotor Saturation & Lag Invariant Test:** Under `gust_amp=4.0`, assert `quad.tilt_angles_rad() <= max_tilt_rad + 1e-9`, `min_thrust_accel <= ||thrust|| <= max_thrust_accel`, and finite `altitude`/`wind_vec` in `QuadrotorEngineAdapter.state`.
5. **Renderer Non-Mutation & Overlay Test:** Assert `SwarmRenderer.render(..., edges=..., fov_rad=..., r_sense=...)` produces valid `(H, W, 3)` RGB output without mutating `state.pos` or `state.vel`.
