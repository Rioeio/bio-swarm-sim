# Decentralized Bio-Swarm Robotics Study: Master Synthesis (`n_agents <= 20`)

**Scope:** Decentralized Bio-Swarm Robotics Study (`n_agents <= 20`)  
**Source Reports:** [`study_phase1_sensing_3d.md`](file:///c:/bio-swarm/research/study_phase1_sensing_3d.md), [`study_phase2_gossip_arbitration.md`](file:///c:/bio-swarm/research/study_phase2_gossip_arbitration.md), [`study_phase3_roles_attrition.md`](file:///c:/bio-swarm/research/study_phase3_roles_attrition.md), [`study_phase4_cmaes_optimization.md`](file:///c:/bio-swarm/research/study_phase4_cmaes_optimization.md), [`study_phase5_replay_perturbation.md`](file:///c:/bio-swarm/research/study_phase5_replay_perturbation.md), [`study_phase6_sim2real_bridge.md`](file:///c:/bio-swarm/research/study_phase6_sim2real_bridge.md)  
**Constraint:** Read-only audit of `c:\bio-swarm\build\`; all `INTERFACES.md` and `build/bridge/` additions below are consolidated specifications.

---

## 1. Executive Overview & Baseline State

### 1.1 Study Scope & Arc
All six phases of this study are strictly scoped to small, resource-constrained swarms of size **$N \le 20$** (`n_agents <= 20`). Together, the six phases form a cohesive progression from physical onboard sensing and actuation up to hardware-ready offboard control:
1. **Phase 1 (Sensing & 3D Dynamics):** Couples honest onboard sensing (FOV blind zones, topological $k$-NN vs. metric graphs, delay, dropout, noise) with 3D quadrotor actuation limits and wind gusts.
2. **Phase 2 (Decentralized Arbitration):** Replaces global `SimState` oracle reads in `ModeArbitrator` and `behaviors/forces.py` with local sensor-radius detection and synchronous, double-buffered multi-hop neighbor gossip (`BeliefTable`) with dual-threshold hysteresis.
3. **Phase 3 (Heterogeneity & Attrition):** Scales decentralized allocation to $K_t \ge 2$ targets and $K_h \ge 1$ threats using local utility + gossip and adaptive `SCOUT` $\leftrightarrow$ `RELAY` role switching to preserve algebraic connectivity ($\lambda_2 > 0$) under up to $40\%$ mid-mission attrition.
4. **Phase 4 (Closed-Loop Policy Optimization):** Uses $(\mu, \lambda)$-`CMAESOptimizer` with a multi-seed median composite objective to jointly tune flocking, pheromone, behavior, and gossip parameters for Search-and-Rescue (SAR).
5. **Phase 5 (Interactive Perturbation & Replay):** Integrates live parameter perturbation hotkeys, HUD telemetry, deterministic `.npz` trajectory + event logging, and idempotent bidirectional frame scrubbing into `SwarmApp` and `SwarmRenderer`.
6. **Phase 6 (Sim-to-Real Bridge):** Specifies a dependency-isolated `asyncio` middleware bridge (`build/bridge/`) mapping 2D/2.5D `SimState` kinematics to **ROS 2 REP-103 ENU** (`geometry_msgs/Twist`) and **PX4 MAVSDK NED** (`VelocityNedYaw`) at $\ge 20\text{ Hz}$ with saturation and per-agent heartbeat watchdogs.

### 1.2 Observed `pytest` Baseline
When running `pytest` from `c:\bio-swarm\build`, the observed baseline is **`68 passed, 1 failed`**:
- **Failing Test:** `test_tier3.py::TestSearchAndRescue::test_sar_strategies_run_and_aco_locates_target` (`n_agents=18`, `steps=700`, `seed=42`), failing at `assert res_aco.discovered is True`.
- **Observed Baseline Output:** `discovered = False`, `time_to_find_s = None`, `final_coverage = 0.1304`, `obstacle_collisions = 0`.
- **Root Cause:** With `dt = 0.02` s (`steps = 700` $\Rightarrow T = 14.0$ s), agents spawn around `(32, 32)` while `hidden_target = (90, 95)` (`detect_radius = 22.0` m) requires $\ge 63.6\text{ m}$ of net displacement. `compute_search_force` hardcodes `cruise_speed = 0.5 * max_speed` ($6.0\text{ m/s}$, minimum transit $10.6\text{ s}$), and `default_sar_obstacles()` places an obstacle at `[65.0, 75.0, 11.0]` directly along the line of sight with `hazard` pheromone (`amount=40.0`) and `repulsion_gain=18.0`, scattering agents laterally to only $13.04\%$ coverage.

---

## 2. Master RQ1–RQ6 & H1–H6 Experimental Matrix

| Phase | Research Question | Falsifiable Hypothesis | Controlled Baseline | Independent Variables (`n_agents <= 20`) | Primary Quantitative Metrics | Statistical Tests / Verification Criteria |
| :---: | :--- | :--- | :--- | :--- | :--- | :--- |
| **1** | **RQ1:** How do honest onboard sensing/comm constraints (FOV blind zones, topological $k$-NN vs. metric, delay $\tau$, dropout $p_{\text{drop}}$, noise) interact with 3D quadrotor limits ($T_{\min}/T_{\max}$, $\theta_{\max}$, $\tau_{\text{att}}$, wind) to govern order, connectivity, safety, and tracking? | **H1a:** Topological $k$-NN ($k \in \{6,7\}$) preserves higher $\lambda_2$ and lower fragmentation than metric $r_{\text{sense}}$ under sparse density and blind zones, though $\text{FOV}<\pi$ & $p_{\text{drop}}>0.2$ degrade $\Phi$.<br>**H1b:** $\tau + \tau_{\text{att}}$ induces oscillatory $\Phi$ overshoot and lower min separation.<br>**H1c:** Wind gusts ($a_{\text{gust}} \ge 2.0\text{ m/s}$) + tilt/thrust saturation increase tracking error and collision risk vs. 2D baseline. | Global-perception baseline (`sensing_cfg=None`, $\text{FOV}=2\pi$, metric $r_{\text{interact}}$, $\tau=0$, zero noise/drop) on `SwarmEngine` (2D) & `QuadrotorSwarm3D` (3D). | $N \in \{12, 20\}$; topology (`metric` $r_{\text{sense}} \in \{18, 22\}\text{ m}$, `topological` $k \in \{6, 7\}$); $\text{FOV} \in \{2\pi, \frac{4\pi}{3}, \pi, \frac{2\pi}{3}\}$; `comm_delay_steps` $\in \{0,2,5,10\}$; `dropout_prob` $\in \{0, 0.1, 0.25\}$; `pos/vel_noise_std`; `attitude_tau` $\in \{0.02, 0.12, 0.25\}\text{ s}$; `max_tilt_rad` $\in \{20^\circ, 30^\circ, 45^\circ\}$; `WindField` (calm/nominal/severe); 20 seeds. | Order $\Phi$ (`polarization` over $t\in[20,30]\text{ s}$); $\lambda_2$ mean & fragmentation rate ($\lambda_2=0$); `collision_count` / agent-s & 5th-pct `minimum_separation`; altitude RMSE, velocity tracking error, tilt/thrust saturation fraction. | Paired Wilcoxon signed-rank tests vs. matched-seed global baseline ($\alpha=0.05$, Holm-Bonferroni correction); Cliff's $\delta$ effect sizes, median & IQR. |
| **2** | **RQ2:** Can global oracle reads in `ModeArbitrator` be replaced by local sensor-radius detection + timestamped multi-hop gossip `(entity_id, pos_est, timestamp, hop_count)` over lossy, delayed `SensedEdges` with dual-threshold hysteresis while preserving oracle parity? | **H2:** Under connected graphs of diameter $D$: (1) global convergence occurs in $O(D(1+\tau)/(1-p_{\text{loss}}))$ steps; (2) dual-threshold hysteresis cuts mode chattering by $\ge 70\%$; (3) steady-state mode parity is $\ge 95\%$ at $p_{\text{loss}}=0.0$ and degrades gracefully at $p_{\text{loss}}=0.3$ without stale loops. | Oracle `ModeArbitrator` with identical `SimConfig`, `seed`, and `SensingConfig` for neighbor forces. | $N \in \{6, 12, 20\}$; `packet_loss_prob` $p_{\text{loss}} \in \{0.0, 0.1, 0.3\}$; `comm_delay_steps` $\tau \in \{0, 1, 2\}$; `ttl` $\in \{1.0, 2.0, 5.0\}\text{ s}$; `max_hops` $\in \{2, 4, 6\}$; Scenarios A (line/tree wave) & B (dynamic closed-loop); 20 seeds/cell. | Wave propagation speed $v_{\text{wave}}$; convergence latency $T_{\text{conv}}$; mode chattering rate $R_{\text{chat}}$; oracle mode parity; `collision_count`, $\min d_{\text{threat}}$, `polarization`, $\lambda_2$. | Paired Wilcoxon signed-rank tests (oracle vs. gossip on matched seeds); Kruskal-Wallis across $p_{\text{loss}}/\tau$ treatments; median & IQR. |
| **3** | **RQ3:** In swarms ($N \le 20$) facing $K_t \ge 2$ targets and $K_h \ge 1$ threats, how can decentralized utility allocation and adaptive `SCOUT` $\leftrightarrow$ `RELAY` switching maintain $\lambda_2 > 0$ and multi-target encirclement under up to $40\%$ attrition? | **H3:** Decentralized utility allocation + local Fiedler ($\mathbf{v}_2$)/cut-vertex `SCOUT` $\leftrightarrow$ `RELAY` switching will: (1) preserve $\lambda_2 > 0$ at $\ge 85\%$ vs. $<40\%$ homogeneous at $40\%$ attrition; (2) achieve higher encirclement completion & fairness ($J \ge 0.85$); (3) sustain post-attrition area-coverage resilience. | 3-way comparison: Homogeneous (`SCOUT` only) vs. Static-Role Heterogeneous (`heterogeneous.py`) vs. Adaptive Heterogeneous. | $N \in \{12, 16, 20\}$; $K_t \in \{2, 3, 4\}$ targets; $K_h \in \{1, 2, 3\}$ threats; attrition at $t=5.0\text{ s}$ of $0\%, 20\%, 40\%$ under uniform random vs. targeted `RELAY` kill; 20 seeds/cell. | $\lambda_2$ survival rate ($\lambda_2(t_{\text{end}}) > 0$) & recovery time $\tau_{\text{rec}}$; multi-target encirclement completion & radial error; Jain's fairness index $J$; coverage resilience $C_{\text{post}}/C_{\text{pre}}$; `collision_count == 0`. | Kruskal-Wallis with Holm-Bonferroni Mann-Whitney $U$ post-hoc ($\alpha=0.05$) for $\lambda_2$, $J$, completion; Fisher's exact test for binary $\lambda_2 > 0$ survival. |
| **4** | **RQ4:** Can joint closed-loop $(\mu, \lambda)$-`CMAESOptimizer` tuning of flocking, pheromone, behavior, and gossip parameters improve multi-objective SAR ($T_{\text{find}}, C, N_{\text{col}}, E_u, \lambda_2$) on held-out seeds ($N \le 20$) vs. `config.yaml` defaults? | **H4:** Optimizing $\theta \in \mathbb{R}^{10}$ via a multi-seed median composite cost $F(\theta)$ achieves significant reductions ($p < 0.05$) in $J(\theta)$ and failure-to-discover rate vs. `config.yaml` defaults while keeping $N_{\text{col}} \approx 0$ and $\bar{\lambda}_2 \ge \lambda_{\min}$. | `config.yaml` defaults ($\theta_{\text{default}}$) evaluated on the same 30 held-out test seeds. | $N \in \{10, 15, 18, 20\}$; horizons `steps` $\in \{700, 1200\}$; 10-D $\theta$ (`r_desired`, `r_interact_ratio`, `c1_alpha`, `c2_alpha`, `diffusion`, `decay`, `repulsion_gain`, `encircle_gain`, `min_flock_neighbors`, `gossip_ttl`); 7 train seeds, 3 CMA-ES restarts, 30 held-out seeds. | Composite cost $J_s(\theta)$; discovery success rate (%); censored $T_{\text{find}}$; `final_coverage`; total $N_{\text{col}}$; control effort $E_u$; mean $\bar{\lambda}_2$. | Two-sided paired Wilcoxon signed-rank test on 30 held-out seeds with Holm-Bonferroni correction ($\alpha=0.05$); rank-biserial correlation $r_{\text{rb}}$ ($|r_{\text{rb}}| \ge 0.3$), median & IQR. |
| **5** | **RQ5:** Can live parameter perturbations and a deterministic `.npz` recorder + bidirectional scrubber be integrated into `SwarmApp` so operators trigger phase transitions in real time and replay reproduces exact `SimState` and metrics? | **H5:** Recording canonical `SimConfig`/`SensingConfig` (`config_hash`), per-step `SimState` arrays, and step-keyed perturbation `events` yields bit-exact (`np.array_equal`) trajectory parity and idempotent scrubbing without mutating `SimState`. | Sequential forward playback from step $0$ to $t$ and live `SwarmApp(headless=True)` run. | Scripted perturbation sequence (`topology_mode`, `pos_noise_std`, `dropout_prob`, `wind_vec`, `r_interact`) at fixed `step_count`; scrub jumps ($0 \to 50$, $80 \to 50$). | Bit-exact state parity (`pos`, `vel`, `acc`, `mode`, `alive`, `pheromone`, `visited`, `wind_vec`, `step_count`); metrics parity (`atol=1e-15`); pixel-exact RGB frame parity (`np.array_equal`). | Deterministic unit & integration assertions (`np.array_equal`, `np.isclose` at `1e-15`, config invariant bound checks). |
| **6** | **RQ6:** Can a dependency-isolated `asyncio` bridge map 2D/2.5D `SimState` commands to ROS 2 REP-103 ENU (`Twist`) and PX4 MAVSDK NED (`VelocityNedYaw`) at $\ge 20\text{ Hz}$ ($N \le 20$) with frame consistency, saturation, and fail-safe hover? | **H6:** Vectorized NumPy transforms, norm/yaw-rate saturation, and per-agent monotonic watchdogs dispatch non-blocking setpoints at $20\text{–}50\text{ Hz}$ with $<1\text{ ms}$ compute overhead/tick and isolate stalled transports to hover within one watchdog period. | Ideal zero-latency pass-through (`MockTransport` nominal) & analytical ENU/NED/FLU reference values. | $N = 20$ agents from `SwarmEngine` & `QuadrotorEngineAdapter` at $50\text{ Hz}$; injected per-agent clock timeout ($>0.30\text{ s}$) and stalled `asyncio` send ($>\text{send\_timeout\_s}$); `NaN`/`Inf`/`alive=False` inputs. | Sustained dispatch rate ($\ge 20\text{ Hz}$); transform round-trip error ($<10^{-12}$); peer isolation (0 missed peer dispatches); watchdog trip/recovery hysteresis ($K_{\text{recover}}=3$). | Mocked-middleware `pytest` + `pytest-asyncio` suite (zero live ROS 2 / PX4), monkeypatched `rclpy`/`mavsdk` stubs. |

---

## 3. Cross-Phase Codebase Gap & Dependency Map

### 3.1 Cross-Phase Architectural Gaps (Audited in `c:\bio-swarm\build\`)

| Phase | Module / File | Exact Architectural Gap Found |
| :---: | :--- | :--- |
| **1** | `core/engine.py`, `core/sensing.py`, `core/flocking.py` | **`SensedNeighborIndex` velocity bypass:** `SensedNeighborIndex` only exposes `(src, dst, dx, dy)` via `query_pairs(r)`. Default `_default_force` (`compute_olfati_saber_force`) reads true `state.vel[j]` rather than `edges.nbr_vel`, silently bypassing `vel_noise_std` and velocity `comm_delay_steps` unless `compute_sensed_flocking_force` is manually wired. |
| **1** | `core/dynamics3d.py`, `core/metrics.py` | **3D/Sensing/Behavior isolation:** `QuadrotorSwarm3D._compute_3d_flocking_cmd()` builds an ideal `cKDTree` over true 3D `pos`/`vel` (no `SensingConfig`, FOV, $k$-NN, delay, or dropout). `QuadrotorEngineAdapter` ignores `force_fn`/`ModeArbitrator`, and `compute_metrics` evaluates 2D kinematics only. |
| **2** | `behaviors/state_machine.py` | **Oracle reads & sequential gossip mutation:** `ModeArbitrator` reads exact global `state.threat_pos`, `state.target_pos`, and `self.shelter_active`. `GossipModeArbitrator` uses hardcoded dual-channel arrays (no `entity_id` `BeliefTable` or `shelter_pos`), mutates `known`/`pos_est`/`stamp`/`hops` *in place* inside `_gossip_channel` (breaking 1-hop synchronous propagation and permutation invariance), applies noiseless/omnidirectional local detection, and lacks dual-threshold hysteresis on `ENCIRCLE`. |
| **2** | `behaviors/forces.py` | **Downstream oracle leakage:** `compute_encircle_force`, `compute_evade_force`, and `compute_shelter_force` still read exact global `state.target_pos`/`vel`, `state.threat_pos`/`vel`, and `state.shelter_pos` instead of per-agent gossiped `pos_est`. |
| **3** | `behaviors/heterogeneous.py`, `core/state.py`, `tests/test_phase3.py` | **Centralized assignment & fragile relay bridge:** `compute_multitarget_encircle_force` uses global `linear_sum_assignment` with round-robin `idx % kt` replication and mutates `state.target_pos`. `compute_multithreat_evade_force` sums across all $K_h$ threats regardless of range and mutates `state.threat_pos`. `compute_relay_force` hardcodes a straight-line bridge between `targets[0]` and `targets[1]` with static roles (no `SCOUT` $\leftrightarrow$ `RELAY` switching). `SimState` lacks `targets_vel`/`threats_vel`/`target_assign`, and `test_phase3.py` does not assert $\lambda_2 > 0$ after the $40\%$ kill. |
| **4** | `behaviors/sar.py`, `core/optimizer.py`, `behaviors/forces.py` | **SAR decoupling & baseline failure:** `SearchAndRescueScenario` hardcodes `self.discovered` rather than invoking `ModeArbitrator`/`GossipModeArbitrator`; `compute_search_force` ignores `FlockingConfig` and hardcodes `cruise_speed = 0.5 * max_speed`, separation `12.0`, hazard `8.0`, and obstacle `clearance=9.0, gain=80.0` (causing the `test_tier3.py` failure). `SARResult` omits inter-agent `collision_count`, control effort $E_u$, and $\lambda_2$. `CMAESOptimizer` lacks a `SimConfig` codec, CFL-safe pheromone bounds, and multi-seed batching. |
| **5** | `viz/app.py`, `viz/renderer.py`, `viz/exporter.py`, `tests/test_viz.py` | **Unwired sensing, append-only deques, no `.npz`:** `SwarmApp` instantiates `SwarmEngine` without `sensing_cfg`, never passes `edges`, `fov_rad`, or `r_sense` to `SwarmRenderer.render()`, and lacks perturbation hotkeys and replay scrubbing controls. `SwarmRenderer` uses append-only `_trails` and `_history` deques that corrupt backward/random scrubbing. `FrameRecorder` exports only `.gif`/`.mp4`, with no `.npz` trajectory/event schema. |
| **6** | `build/bridge/` *(missing)* | **No Sim-to-Real Bridge:** `build/bridge/` does not exist yet—no `asyncio` `SwarmBridge`, ENU $\leftrightarrow$ NED / FLU transforms, velocity/yaw-rate saturation & deadband, per-agent `HeartbeatWatchdog`, or lazy-imported `Ros2TwistTransport` / `Px4MavsdkTransport` / `MockTransport`. |

### 3.2 Cross-Phase Dependency Chain
```mermaid
flowchart LR
    P1["Phase 1: Honest Sensing & 3D<br/>(SensedNeighborIndex + QuadrotorEngineAdapter)"] --> P2["Phase 2: Decentralized Gossip<br/>(BeliefTable + Double-Buffered Pull + Forces)"]
    P2 --> P3["Phase 3: Multi-Target & Attrition<br/>(Utility Alloc + Adaptive SCOUT/RELAY)"]
    P1 --> P4["Phase 4: CMA-ES SAR Optimization<br/>(Coupled Config + Gossip/Flock Tuning)"]
    P2 --> P4
    P3 --> P4
    P1 --> P5["Phase 5: Perturbation & Replay<br/>(Sensing Hotkeys + .npz + Scrubbing)"]
    P2 --> P5
    P1 --> P6["Phase 6: Sim-to-Real Bridge<br/>(SimState 2D/2.5D -> ROS2/PX4 + Watchdog)"]
```

---

## 4. Proposed `INTERFACES.md` Contract Roadmap (Read-Only Spec)

> **Note:** All contracts below are consolidated proposals across Phases 1–6; `c:\bio-swarm\build\INTERFACES.md` has **not** been modified.

### 4.1 Core Config & Sensing (`core/config.py`, `core/sensing.py`, `core/dynamics3d.py`)
- **`SimConfig` (`core/config.py`):** Add optional `sensing: SensingConfig | None` and `quadrotor: QuadrotorConfig | None` sections.
- **`BehaviorsConfig` (`core/config.py`):** Add `relay_min_ratio: float = 0.2`, `relay_comm_margin: float = 0.85`, `alloc_hysteresis: float = 0.15`, and `role_cooldown_s: float = 1.0`.
- **`GossipConfig` (`behaviors/state_machine.py`):** `ttl: float = 2.0`, `max_hops: int = 6`, `sensor_range_target: float = 60.0`, `sensor_range_threat: float = 35.0`, `sensor_range_shelter: float = 40.0`, `target_clear_radius: float = 75.0`, `entity_pos_noise_std: float = 0.0`.
- **`SensedNeighborIndex.query_pairs_with_vel(r: float)` (`core/sensing.py`):** Returns `(src, dst, dx, dy, nbr_vel)` so `compute_olfati_saber_force` and behavior forces consume delayed/noisy neighbor velocities without breaking the existing 4-tuple `NeighborIndex.query_pairs(r)` contract.
- **`QuadrotorEngineAdapter` (`core/dynamics3d.py`):** Unify signature with `SwarmEngine`:
  ```python
  QuadrotorEngineAdapter(
      quad_cfg: QuadrotorConfig,
      sim_cfg: SimConfig | None = None,
      sensing_cfg: SensingConfig | None = None,
      force_fn: ForceCallback | None = None,
  )
  ```
  Exposes `last_sensed_edges: SensedEdges | None` and `sensing_model: SensingModel | None`.

### 4.2 State & Decentralized Belief Schema (`core/state.py`, `behaviors/state_machine.py`)
- **`SimState` Optional Fields (`core/state.py`):**
  - `targets_vel: np.ndarray | None = None` (`float64 (Kt, 2)`)
  - `threats_vel: np.ndarray | None = None` (`float64 (Kh, 2)`)
  - `target_assign: np.ndarray | None = None` (`int32 (N,)`, `-1` if unassigned / `RELAY`)
- **`EntityType` & `BeliefTable` (`behaviors/state_machine.py`):**
  - `EntityType(IntEnum)`: `TARGET = 0`, `THREAT = 1`, `SHELTER = 2`.
  - `BeliefTable`: vectorized `(N, K)` per-agent store with `entity_ids: int32 (K,)`, `entity_types: int32 (K,)`, `known: bool (N, K)`, `pos_est: float64 (N, K, 2)`, `timestamp: float64 (N, K)`, `hop_count: int32 (N, K)`, updated via TTL expiry $\to$ local sensing $\to$ double-buffered pull over `SensedEdges`.

### 4.3 Metrics Extensions (`core/metrics.py`)
- **Phase 1 (3D & Actuation):** `altitude_rmse(altitude, alive, z_ref) -> float`, `saturation_fraction(quad) -> float`, `compute_metrics_3d(adapter) -> dict[str, float | int]`.
- **Phase 3 (Multi-Target & Attrition):** `multitarget_encircle_completion(pos, alive, targets, r_enc, tol, min_agents_per_target) -> dict[str, float]`, `allocation_fairness(target_assign, alive, roles, kt) -> float` (Jain's index), `connectivity_survival_rate(lam2_series, threshold=1e-4) -> float`.

### 4.4 Trajectory Replay & Perturbation Schema (`viz/`)
- **`TrajectoryRecorder` (`.npz` Archive):** Stores `step_count (T,)`, `sim_time (T,)`, `pos (T,N,2)`, `vel (T,N,2)`, `acc (T,N,2)`, `mode (T,N)`, `alive (T,N)`, `pheromone (T,Hg,Wg)`, `visited (T,Hg,Wg)`, `target_pos (T,2)`, `threat_pos (T,2)`, `shelter_pos (T,2)`, `wind_vec (T,N,2)`, `metrics_polarization (T,)`, `metrics_alg_conn (T,)`, `metrics_coverage (T,)`, and `meta_json` (`schema_version`, `config_hash(cfg)`, `asdict(cfg)`, `asdict(sensing_cfg)`, `seed`, and step-keyed `events` list).
- **`SwarmRenderer` Scrubbing Contract:** Window-sliced backfill `[t - W, t]` or `renderer.reset()` on non-monotonic jumps so `render()` remains idempotent and non-mutating.

### 4.5 Sim-to-Real Bridge Package (`build/bridge/`)
- **Module Layout:** `bridge/{__init__.py, config.py, types.py, transforms.py, watchdog.py, bridge.py}` + `bridge/transports/{base.py, ros2.py, px4.py, mock.py}` (lazy imports for `rclpy`, `geometry_msgs`, `mavsdk`).
- **Contracts:** `BridgeConfig` (`rate_hz >= 20`, velocity/yaw-rate saturation limits, `v_yaw_min` deadband, `heartbeat_timeout_s = 0.30`, `K_recover = 3`); `AgentCommand`, `AgentTelemetry`, `WatchdogState` (`INIT`, `NOMINAL`, `HOVER_FALLBACK`, `OFFLINE`); `AgentTransport` Protocol (`connect`, `send_velocity`, `read_telemetry`, `close`).

---

## 5. Phase-Gated Validation & CI Plan

Each phase is gated on deterministic unit/invariant tests plus (for Phases 1–4) statistical acceptance criteria on $N \le 20$ swarms before advancing:

1. **Phase 1 Gate (`tests/test_phase1.py`):**
   - **Unit/Invariant:** `SwarmEngine` with `vel_noise_std=0.5, comm_delay_steps=5` produces distinct forces from zero-noise/delay default; FOV blind-zone asymmetry holds for $\text{FOV}=\pi$; topological $k=6$ caps out-degree $\le 6$; `QuadrotorSwarm3D` respects `tilt <= max_tilt_rad` and `[min_thrust_accel, max_thrust_accel]` under `gust_amp=4.0`; `SwarmRenderer` does not mutate `SimState`.
   - **Statistical:** Paired Wilcoxon ($n=20$ seeds, Holm-Bonferroni $\alpha=0.05$) confirms H1a–H1c trends vs. global-perception 2D/3D baselines.
2. **Phase 2 Gate (`tests/test_phase2.py`):**
   - **Unit/Invariant:** Double-buffered `_gossip_channel` propagates strictly 1 hop per step and is invariant to agent-index permutation; `TTL` expiry and `max_hops` prevent stale loops; `ENCIRCLE` and `EVADE` exhibit dual-threshold hysteresis; `behaviors/forces.py` consumes local `pos_est` without global oracle reads.
   - **Statistical:** Line/tree wave speed matches $O(D(1+\tau)/(1-p_{\text{loss}}))$; chattering reduced $\ge 70\%$; oracle mode parity $\ge 95\%$ at $p_{\text{loss}}=0.0$.
3. **Phase 3 Gate (`tests/test_phase3.py`, `test_failure_injection.py`):**
   - **Unit/Invariant:** No mutation of `state.target_pos`/`threat_pos`; dynamic `SCOUT` $\to$ `RELAY` promotion triggers on cut-vertex / relay loss; `collision_count == 0` and finite states across all runs; post-attrition $\lambda_2 > 0$ explicitly asserted after $40\%$ kill.
   - **Statistical:** Adaptive Heterogeneous achieves $\ge 85\%$ $\lambda_2 > 0$ survival at $40\%$ attrition (vs. $<40\%$ homogeneous) and Jain's fairness $J \ge 0.85$ (Kruskal-Wallis + Mann-Whitney $U$ / Fisher's exact, $\alpha=0.05$).
4. **Phase 4 Gate (`tests/test_tier3.py` + CMA-ES benchmark):**
   - **Unit/Invariant:** `SimConfig` codec enforces CFL-safe `diffusion`/`decay` bounds (`validate_config` passes); closed-loop SAR wires `GossipModeArbitrator` and logs $E_u$, inter-agent $N_{\text{col}}$, and $\lambda_2$.
   - **Statistical:** Optimized $\theta^*$ from 7 train seeds ($R=3$ restarts) achieves $p_{\text{adj}} < 0.05$ ($|r_{\text{rb}}| \ge 0.3$) reduction in composite $J$ on 30 held-out seeds, higher discovery rate than `config.yaml` at $N=18, \text{steps}=700$ (resolving the `test_tier3.py` baseline failure), median $\bar{\lambda}_2 \ge \lambda_{\min}$, and median $N_{\text{col}} = 0$.
5. **Phase 5 Gate (`tests/test_viz.py` / `test_replay_parity.py`):**
   - **Deterministic Parity:** Live `SwarmApp(headless=True)` with scripted perturbation events vs. headless `SwarmEngine` re-simulation yields `np.array_equal` bit-exact parity across `pos`, `vel`, `acc`, `mode`, `alive`, `pheromone`, `visited`, `wind_vec`, `step_count`.
   - **Scrubbing & Bounds:** `compute_metrics` matches cached `.npz` metrics within `atol=1e-15`; backward scrub ($0 \to 50$ vs. $0 \to 80 \to 50$) yields pixel-exact `np.array_equal` RGB frames; hotkeys respect `validate_config` bounds.
6. **Phase 6 Gate (`tests/test_bridge_*.py`, zero live ROS 2 / PX4):**
   - **Transforms & Safety:** ENU $\leftrightarrow$ NED round-trip error $< 10^{-12}$; cardinal N/E/S/W headings and $\dot{\psi}_{\text{NED}} = -\dot{\psi}_{\text{ENU}}$ verified; low-speed deadband, shortest-arc yaw-rate clamp, and `alive=False`/`NaN`/`Inf` hover guards pass.
   - **Asyncio & Watchdog:** $N=20$ agents at $50\text{ Hz}$ sustain $\ge 20\text{ Hz}$ with zero missed peer dispatches when 1 agent hangs (`asyncio.sleep > send_timeout_s`); stalled heartbeat trips `HOVER_FALLBACK` for that agent only and recovers after $K_{\text{recover}}=3$ heartbeats; monkeypatched `rclpy`/`mavsdk` stubs verify `Twist` and `VelocityNedYaw` field mappings.
