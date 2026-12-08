# Phase 4 Study: Closed-Loop Multi-Objective CMA-ES Policy Optimization (`n_agents <= 20`)

## 1. Research Question & Hypothesis

### RQ4
Can joint closed-loop optimization of flocking, stigmergic search, and decentralized mode-arbitration parameters via `(mu, lambda)-CMA-ES` (`CMAESOptimizer` in `core/optimizer.py`) across stochastic training seeds significantly improve multi-objective Search-and-Rescue (SAR) performance—specifically discovery time $T_{\text{find}}$, spatial coverage $C$, collision safety $N_{\text{col}}$, control effort $\sum \|a_i\|^2 \Delta t$, and graph connectivity $\lambda_2$—on held-out seeds for small swarms ($N \le 20$) compared to the `config.yaml` defaults?

### H4 (Falsifiable Hypothesis)
Jointly optimizing the coupled parameter vector $\theta \in \mathbb{R}^d$ (spanning `FlockingConfig`, `PheromoneConfig`, `BehaviorsConfig`, `NeighborsConfig`, and `ModeArbitrator` / `GossipModeArbitrator` thresholds) using a multi-seed **median** composite objective inside `CMAESOptimizer` will:
1. Achieve statistically significant reductions ($p < 0.05$, paired Wilcoxon signed-rank test on held-out seeds) in the composite objective $J(\theta)$ and failure-to-discover rate relative to `config.yaml` defaults (which fail to discover the target at `n_agents=18`, `steps=700`, `seed=42`).
2. Maintain zero or near-zero collision counts ($N_{\text{col}} \approx 0$) and algebraic connectivity $\lambda_2 \ge \lambda_{\min}$ without excessive control effort $\sum \|a_i\|^2 \Delta t$.

---

## 2. Baseline Diagnostic Observation (`test_tier3.py` Failure)

When running `pytest` from `c:\bio-swarm\build`, `test_tier3.py::TestSearchAndRescue::test_sar_strategies_run_and_aco_locates_target` (`n_agents=18`, `steps=700`, `seed=42`) failed at `assert res_aco.discovered is True`. Direct execution of the baseline confirms:
- `discovered = False`, `time_to_find_s = None`, `final_coverage = 0.1304`, `obstacle_collisions = 0`.

**Root-Cause Mechanics from Source Inspection:**
1. **Horizon vs. Travel Budget:** With `dt = 0.02` (`config.yaml`), `steps = 700` spans only $T = 14.0\text{ s}$. Agents spawn in $[18, 46] \times [18, 46]$ around `(32, 32)`, while `hidden_target = (90, 95)` with `detect_radius = 22.0` requires at least $\approx 63.6\text{ m}$ of net displacement.
2. **Sub-maximal Search Cruise Speed:** `compute_search_force` (`behaviors/forces.py:121`) hardcodes `cruise_speed = 0.5 * cfg.sim.max_speed` ($6.0\text{ m/s}$), leaving a minimum straight-line transit time of $10.6\text{ s}$.
3. **Obstacle & Pheromone Deflection:** `default_sar_obstacles()` places an obstacle at `[65.0, 75.0, 11.0]` directly along the line of sight from `(32, 32)` to `(90, 95)`, surrounded by `hazard` pheromone (`amount=40.0`) and `compute_obstacle_avoidance_force(..., clearance=9.0, gain=80.0)`. Combined with default `pheromone.repulsion_gain = 18.0` and `decay = 0.05`, agents scatter laterally and cover only $13.04\%$ of the $200 \times 200$ arena within $14.0\text{ s}$.

This baseline failure underscores why hand-tuned `config.yaml` defaults are suboptimal for $N \le 20$ SAR and motivates closed-loop policy optimization.

---

## 3. Multi-Objective Composite Formulation

For a candidate parameter vector $\theta$ evaluated on a single seed $s$ over $K$ simulation steps ($\Delta t = \text{cfg.sim.dt}$, horizon $T = K \Delta t$), define the per-seed normalized scalar cost:

$$
J_s(\theta) = w_T \frac{\tilde{T}_{\text{find}}(s)}{T} + w_C \bigl(1 - C_{\text{final}}(s)\bigr) + w_{\text{col}} \frac{N_{\text{col}}(s)}{N \cdot K} + w_u \frac{E_u(s)}{N \cdot T \cdot a_{\max}^2} + w_\lambda \max\bigl(0, \lambda_{\min} - \bar{\lambda}_2(s)\bigr)
$$

where:
- **Discovery Time $\tilde{T}_{\text{find}}(s)$:** Equals `res.time_to_find_s` if `res.discovered` is `True`, else a censored penalty $T + T_{\text{pen}}$ (e.g., $1.5 T$) so non-discovering policies are strictly dominated by discovering policies.
- **Coverage $C_{\text{final}}(s)$:** `coverage_fraction(state.visited)` $\in [0, 1]$ at step $K$.
- **Collisions $N_{\text{col}}(s)$:** Sum of cumulative inter-agent collisions (`collision_count` over steps) and obstacle collisions (`obstacle_collision_count`).
- **Control Effort $E_u(s)$:** $\sum_{t=1}^{K} \sum_{i \in \text{alive}} \|a_i(t)\|^2 \Delta t$, normalized by $N \cdot T \cdot \text{max\_accel}^2$.
- **Connectivity Deficit:** $\max(0, \lambda_{\min} - \bar{\lambda}_2(s))$, where $\bar{\lambda}_2(s)$ is the time-averaged `algebraic_connectivity` (Fiedler value of the $r_{\text{interact}}$-graph) and $\lambda_{\min} > 0$ is the target minimum connectivity threshold (e.g., $\lambda_{\min} = 0.2$).

**Multi-Seed Aggregation (Noise-Robust Objective):**
To prevent overfitting to a single initial spawn and suppress outlier sensitivity, `objective_fn(theta)` evaluates $\theta$ across a fixed training seed batch $\mathcal{S}_{\text{train}}$ and returns the **sample median**:

$$
F(\theta) = \operatorname{median}_{s \in \mathcal{S}_{\text{train}}} J_s(\theta)
$$

---

## 4. Gap Analysis: `CMAESOptimizer` vs. `SearchAndRescueScenario` & `ModeArbitrator`

| Component | Current Implementation | Identified Gap for Phase 4 | Required Bridge (Outside `build/` or Future Phase) |
| :--- | :--- | :--- | :--- |
| **`CMAESOptimizer`** (`core/optimizer.py`) | Pure-NumPy $(\mu, \lambda)$-CMA-ES (`ask`, `tell`, `optimize`) over $\mathbb{R}^d$ with box clipping (`bounds_low`, `bounds_high`) and scalar `objective_fn(x) -> float`. | 1. No `SimConfig` parameterization/codec (vector $\leftrightarrow$ nested dataclass fields).<br>2. No numerical stability guard for `pheromone` CFL condition (`validate_config` raises `ValueError` if `dt > 1 / (4*D/h^2 + decay)`).<br>3. No built-in multi-seed batching or parallel worker evaluation.<br>4. No logging of per-component metrics ($T_{\text{find}}, C, N_{\text{col}}, E_u, \lambda_2$). | Build an external evaluation wrapper `evaluate_policy(x, seeds)` that maps $\theta \to (\text{SimConfig}, \text{ArbitratorParams})$, enforces CFL-safe bounds on `diffusion`/`decay`, runs seeds, and logs component breakdowns. |
| **`SearchAndRescueScenario`** (`behaviors/sar.py`) | Hardcodes `Mode.SEARCH` $\to$ `Mode.ENCIRCLE` using a centralized boolean `self.discovered` (`sar.py:152-154, 185-188`). Does **not** instantiate `ModeArbitrator` or `GossipModeArbitrator`. | 1. **Flocking & Arbitration Decoupling:** `compute_search_force` (`forces.py:98-124`) ignores `FlockingConfig` (`c1_alpha`, `c2_alpha`, `a`, `b`, `h`) and `ModeArbitrator.min_flock_neighbors`. Optimizing flocking or arbitration parameters has zero effect on the current `SearchAndRescueScenario`!<br>2. **Hardcoded Search Gains:** `cruise_speed = 0.5 * max_speed`, separation `gain = 12.0`, hazard gradient gain `8.0`, and obstacle `clearance = 9.0, gain = 80.0` are hardcoded literals rather than `SimConfig` fields.<br>3. **Missing Telemetry:** `SARResult` records `time_to_find_s`, `final_coverage`, and `obstacle_collisions`, but does **not** track inter-agent `collision_count`, control effort $\sum \|a_i\|^2 \Delta t$, or `algebraic_connectivity` $\lambda_2$. | Wire `ModeArbitrator` / `GossipModeArbitrator` into a closed-loop SAR evaluation harness (using `make_behavior_force_callback` + obstacle avoidance), expose search cruise fraction & separation gain as tunable parameters, and record $E_u$, inter-agent $N_{\text{col}}$, and $\lambda_2(t)$ per step. |
| **`ModeArbitrator` / `GossipModeArbitrator`** (`behaviors/state_machine.py`) | Implements priority state machine (`EVADE > SHELTER > ENCIRCLE > SEARCH > FLOCK`) with `min_flock_neighbors` hysteresis and multi-hop gossip (`ttl`, `max_hops`, `sensor_range_target`). | 1. Not invoked by `SearchAndRescueScenario`.<br>2. `search_active=True` bypasses `min_flock_neighbors` hysteresis (`state_machine.py:75-76`), preventing `FLOCK` $\leftrightarrow$ `SEARCH` transitions unless `search_active=False`. | Evaluate closed-loop SAR with `GossipModeArbitrator(search_active=False)` so `min_flock_neighbors`, `ttl`, `max_hops`, and `r_interact` actively govern exploration-cohesion trade-offs and decentralized target propagation. |

---

## 5. Tunable Parameter Space $\theta$

To jointly optimize flocking, stigmergic search, and decentralized arbitration without violating `validate_config` (`core/config.py:116-142`), define a bounded $d=10$ (or $d=12$) continuous/rounded vector $\theta$:

| Parameter | Config / Component | `config.yaml` Default | Proposed Bounds `[low, high]` | Role in Closed-Loop SAR |
| :--- | :--- | :---: | :---: | :--- |
| `r_desired` | `neighbors.r_desired` | `12.0` | `[6.0, 18.0]` | Equilibrium inter-agent spacing |
| `r_interact_ratio` | `r_interact / r_desired` | `1.5` | `[1.2, 2.5]` | Guarantees `r_interact >= r_desired` |
| `c1_alpha` | `flocking.c1_alpha` | `1.5` | `[0.2, 4.0]` | Flocking attraction/repulsion gain |
| `c2_alpha` | `flocking.c2_alpha` | `0.8` | `[0.1, 3.0]` | Velocity alignment gain |
| `diffusion` | `pheromone.diffusion` | `2.0` | `[0.1, 4.0]` | Spatial spread of visited trails (CFL-safe at `dt=0.02`, `h=4.0`) |
| `decay` | `pheromone.decay` | `0.05` | `[0.005, 0.25]` | Trail memory horizon |
| `repulsion_gain` | `pheromone.repulsion_gain` | `18.0` | `[2.0, 50.0]` | Anti-pheromone exploration drive |
| `encircle_gain` | `behaviors.encircle_gain` | `2.5` | `[0.5, 8.0]` | Perimeter capture responsiveness |
| `min_flock_neighbors` | `ModeArbitrator` (rounded int) | `2` | `[1, 5]` | `FLOCK` $\leftrightarrow$ `SEARCH` degree threshold |
| `gossip_ttl` | `GossipModeArbitrator.ttl` | `2.0` | `[0.5, 8.0]` | Belief persistence across hops |

*(Note: At `grid_w=50, world=200`, $h_{\min}=4.0\text{ m}$, so `diffusion <= 4.0` and `decay <= 0.25` give $\text{denom} \le 1.25 \implies \Delta t_{\max} \ge 0.8\text{ s} \gg 0.02\text{ s}$, guaranteeing `validate_config` passes.)*

---

## 6. Controlled Experimental Protocol (`n_agents <= 20`)

### 6.1 Simulation Regime & Budget
- **Swarm Sizes:** Primary benchmark at $N = 18$ (matching `test_tier3.py`), with generalization sweeps at $N \in \{10, 15, 20\}$.
- **Arena & Horizon:** $200 \times 200$ walled world, `dt = 0.02`, `steps = 700` ($T = 14.0\text{ s}$, matching `test_tier3.py`) and extended `steps = 1200` ($T = 24.0\text{ s}$) to separate speed limits from policy quality.
- **CMA-ES Budget:** `popsize = 12` (or default $4 + \lfloor 3 \ln(d+1) \rfloor = 11$ for $d=10$), `max_iters = 25`, `sigma0 = 0.25` in normalized $[0, 1]^d$ coordinates (mapped linearly to `[low, high]` to equalize step-size scaling across parameters).

### 6.2 Train vs. Held-Out Seed Split
- **Training Seeds ($\mathcal{S}_{\text{train}}$):** $M_{\text{train}} = 7$ fixed seeds (e.g., `101..107`) used exclusively inside `objective_fn` to compute $\operatorname{median}_{s \in \mathcal{S}_{\text{train}}} J_s(\theta)$.
- **CMA-ES Optimizer Restarts:** Run $R = 3$ independent `CMAESConfig.seed` restarts (`seed in {42, 43, 44}`) to guard against premature convergence; select $\theta^*$ with lowest training median $J$.
- **Held-Out Evaluation Seeds ($\mathcal{S}_{\text{test}}$):** $M_{\text{test}} = 30$ strictly disjoint seeds (e.g., `1000..1029`), evaluated identically on both $\theta_{\text{default}}$ (`config.yaml`) and $\theta^*$ (CMA-ES optimized).

### 6.3 Statistical Reporting & Hypothesis Testing
Because $T_{\text{find}}$ is right-censored on non-discovering runs and $N_{\text{col}}, \lambda_2$ are non-Gaussian:
1. **Descriptive Statistics:** Report **Median** and **Interquartile Range (IQR: $Q_{25}\text{--}Q_{75}$)** for $J(\theta)$, $T_{\text{find}}$, $C_{\text{final}}$, $N_{\text{col}}$, $E_u$, and $\bar{\lambda}_2$, plus **Discovery Success Rate** ($\%$).
2. **Paired Non-Parametric Significance Testing:** On the $M_{\text{test}} = 30$ matched seeds, apply the **two-sided Wilcoxon signed-rank test** between $\theta^*$ and $\theta_{\text{default}}$ for each metric, with **Holm-Bonferroni** family-wise error correction ($\alpha = 0.05$).
3. **Effect Size:** Report **matched-pairs rank-biserial correlation** $r_{\text{rb}}$ (or Cliff's $\delta$) alongside $p$-values to quantify practical magnitude.
4. **Acceptance Criteria for H4:** H4 is supported if $\theta^*$ achieves (a) statistically significant reduction in composite $J$ ($p_{\text{adj}} < 0.05$, $|r_{\text{rb}}| \ge 0.3$), (b) higher discovery rate than `config.yaml` defaults at $N=18, \text{steps}=700$, and (c) median $\bar{\lambda}_2 \ge \lambda_{\min}$ with median $N_{\text{col}} = 0$.
