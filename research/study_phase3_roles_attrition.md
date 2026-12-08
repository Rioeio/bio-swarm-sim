# Phase 3 Research Study: Multi-Target / Multi-Threat Allocation & Heterogeneous Connectivity Maintenance under Attrition

**Scope:** Decentralized Bio-Swarm Robotics Study ($N \le 20$ agents)  
**Target Artifact:** `c:/bio-swarm/research/study_phase3_roles_attrition.md`  
**Codebase Audited (Read-Only):** `build/INTERFACES.md`, `build/core/state.py`, `build/behaviors/forces.py`, `build/behaviors/state_machine.py`, `build/behaviors/heterogeneous.py`, `build/core/metrics.py`, `build/tests/test_phase3.py`, `build/tests/test_failure_injection.py`.

---

## 1. Research Question (RQ3) & Hypothesis (H3)

- **RQ3:** In a resource-constrained swarm ($N \le 20$) operating against $K_t \ge 2$ targets and $K_h \ge 1$ threats with limited communication radius $r_{\text{interact}}$, how can decentralized utility-based task allocation and heterogeneous role specialization (`Role.SCOUT` vs. `Role.RELAY`) maintain global graph connectivity ($\lambda_2(\mathbf{L}) > 0$) and multi-target encirclement performance under up to $40\%$ mid-mission agent attrition?
- **H3:** A decentralized architecture combining (1) local utility-based target allocation with neighbor-gossiped load/threat awareness and (2) adaptive `SCOUT` $\leftrightarrow$ `RELAY` role switching driven by local Fiedler-vector ($\mathbf{v}_2$) / cut-vertex bridge estimation will:
  1. Preserve $\lambda_2(\mathbf{L}) > 0$ at significantly higher rates than a homogeneous baseline or static-role relay chain after $20\%$–$40\%$ mid-mission attrition.
  2. Achieve higher multi-target encirclement completion and allocation fairness (Jain's index $J \ge 0.85$) without centralized Hungarian assignment.
  3. Maintain higher area-coverage resilience post-attrition by dynamically reassigning surplus scouts to bridge split sub-swarms.

---

## 2. Gap Analysis: `SimState` Contract vs. Current Implementation

Although `INTERFACES.md` and `core/state.py` declare `roles: (N,)`, `targets: (Kt, 2)`, and `threats: (Kh, 2)`, the current behavior, force, state-machine, and metric modules exhibit structural gaps relative to RQ3/H3:

| Component | Current State in `build/` | Gap Relative to Phase 3 (RQ3 / H3) |
| :--- | :--- | :--- |
| **`core/state.py`** | `SimState` defines optional `roles`, `targets`, `threats` (default `None`). `create_initial_state()` leaves all three as `None`. | No `targets_vel: (Kt, 2)` or `threats_vel: (Kh, 2)` for moving multi-target/multi-threat scenarios; no initialization helper for heterogeneous roles. |
| **`behaviors/forces.py`** | `compute_encircle_force` and `compute_evade_force` read only scalar `state.target_pos` / `target_vel` and `state.threat_pos` / `threat_vel`. Encirclement uses centralized `linear_sum_assignment` over all active agents. | Strictly single-target and single-threat; centralized global slot assignment violates decentralized sensing/communication constraints. |
| **`behaviors/state_machine.py`** | `ModeArbitrator` and `GossipModeArbitrator` only inspect `state.target_pos` and `state.threat_pos`; `_MODE_FORCE_FN` dispatches only to single-target/threat force functions. | `state.roles`, `state.targets`, and `state.threats` are completely ignored. `GossipModeArbitrator` tracks only one `target_pos_est` and one `threat_pos_est` per agent. |
| **`behaviors/heterogeneous.py`** | Provides `compute_multitarget_encircle_force`, `compute_multithreat_evade_force`, and `compute_relay_force`. | **Centralized & fragile:** (1) `compute_multitarget_encircle_force` runs global `linear_sum_assignment` with round-robin `idx % kt` replication, ignoring threat risk and local gossip, and temporarily mutates `state.target_pos`. (2) `compute_multithreat_evade_force` linearly sums `compute_evade_force` across *all* $K_h$ threats regardless of range (slow $1/r$ source decay perturbs distant agents) and mutates `state.threat_pos`. (3) `compute_relay_force` hardcodes a straight-line bridge only between `targets[0]` and `targets[1]` using global indices; it fails for $K_t > 2$, ignores `r_interact` chain-length feasibility, and never promotes `SCOUT` $\to$ `RELAY` when relays die. |
| **`core/metrics.py`** | Computes `polarization`, `angular_momentum`, `algebraic_connectivity`, `collision_count`, `minimum_separation`, `coverage_fraction`, `lattice_energy`, `time_to_encircle`, `recovery_time_after_loss`. | Missing multi-target encirclement completion rate, target-assignment fairness (Jain's index), $\lambda_2$ survival rate, and role-distribution / coverage resilience metrics. |
| **`tests/test_phase3.py` & `test_failure_injection.py`** | `test_phase3.py` tests $N \in \{10, 12, 16\}$ with static roles; `test_failure_injection.py` tests $N=30$ single-target/flocking only. | `test_relay_agents_maintain_connectivity_and_tolerate_loss` checks `lam2 > 0.0` *before* the $40\%$ kill, and only checks `np.isfinite(pos)` *after* the kill—connectivity survival under attrition is untested. |

---

## 3. Proposed `INTERFACES.md` Extensions & Decentralized Algorithms

*Note: All proposals below are design specifications; no files in `build/` are modified.*

### 3.1 Proposed `INTERFACES.md` Additions

1. **`SimState` Optional Fields (`core.state.SimState`):**
   - `targets_vel: np.ndarray | None = None` — `float64 (Kt, 2)` per-target velocities.
   - `threats_vel: np.ndarray | None = None` — `float64 (Kh, 2)` per-threat velocities.
   - `target_assign: np.ndarray | None = None` — `int32 (N,)` current assigned target index (`-1` if unassigned / `RELAY`).
2. **`BehaviorsConfig` Parameters (`core.config.BehaviorsConfig`):**
   - `relay_min_ratio: float = 0.2` — minimum target relay fraction under normal operation.
   - `relay_comm_margin: float = 0.85` — fraction of `r_interact` used as max safe hop spacing for relay chains.
   - `alloc_hysteresis: float = 0.15` — utility margin required to switch target assignment.
   - `role_cooldown_s: float = 1.0` — minimum dwell time between `SCOUT` $\leftrightarrow$ `RELAY` transitions.
3. **Metrics API (`core.metrics`):**
   - `multitarget_encircle_completion(pos, alive, targets, r_enc, tol, min_agents_per_target) -> dict[str, float]`
   - `allocation_fairness(target_assign, alive, roles, kt) -> float` (Jain's fairness index over scout counts per target)
   - `connectivity_survival_rate(lam2_series, threshold=1e-4) -> float`

### 3.2 Algorithm 1: Decentralized Utility-Based Multi-Target & Multi-Threat Allocation

Each alive `SCOUT` $i$ maintains a local belief table over detected/gossiped targets $\{k \in \{0,\dots,K_t-1\}\}$ and threats $\{m \in \{0,\dots,K_h-1\}\}$ (extending `GossipModeArbitrator` to fixed-capacity arrays `(N, Kt, ...)` and `(N, Kh, ...)` exchanged via `neighbors.query_pairs(r_interact)`).

- **Local Threat Evade:** Agent $i$ evaluates evasion only over threats within `threat_detect_radius` (with hysteresis `threat_clear_radius`), using per-threat $(\mathbf{x}_{h,m}, \mathbf{v}_{h,m})$ without mutating `state.threat_pos`.
- **Decentralized Target Utility:** For each known target $k$, agent $i$ computes:
  $$U_i(k) = \frac{w_p \, p_k}{1 + \|\mathbf{x}_i - \hat{\mathbf{x}}_{t,k}\|_2 / R_{\text{enc}}} - w_n \, \hat{n}_{i,k} - w_h \sum_{m \in \mathcal{H}_i} \exp\!\left(-\frac{\|\hat{\mathbf{x}}_{t,k} - \hat{\mathbf{x}}_{h,m}\|_2^2}{2 r_{\text{evade}}^2}\right)$$
  where $\hat{n}_{i,k}$ is the number of 1-hop/gossiped neighbors currently assigned to target $k$, $p_k$ is target priority, and $\mathcal{H}_i$ is the local threat set.
- **Hysteresis Switching:** Agent $i$ switches from current target $k_{\text{cur}}$ to $k^* = \arg\max_k U_i(k)$ only if $U_i(k^*) > U_i(k_{\text{cur}}) + \Delta U_{\text{hyst}}$. Once assigned, encirclement uses local cyclic-pursuit / radial-tangential control around $\hat{\mathbf{x}}_{t,k^*}$ using only neighbors assigned to the same target $k^*$.

### 3.3 Algorithm 2: Adaptive `SCOUT` $\leftrightarrow$ `RELAY` Role Switching & Bridge Control

To preserve $\lambda_2(\mathbf{L}) > 0$ under up to $40\%$ attrition without global target hardcoding:

1. **Decentralized Connectivity Monitoring:**
   - Each agent runs a synchronous 1-hop gossip / decentralized power iteration (Yang et al., 2010) on the local communication graph ($r_{\text{comm}} = r_{\text{interact}}$) to estimate its component of the Fiedler vector $v_{2,i}$ and local algebraic connectivity $\hat{\lambda}_2$.
   - Additionally, agents detect **bridge vulnerability** locally: if an agent's neighbors form $\ge 2$ disconnected sub-neighborhoods (local 1-hop articulation/cut-vertex check) or if a `RELAY` neighbor disappears (`alive` drops), adjacent `SCOUT`s detect a connectivity gap.
2. **Dynamic Role Promotion (`SCOUT` $\to$ `RELAY`):**
   - If $\hat{\lambda}_2 < \lambda_{\text{thresh}}$ or a local cut-vertex/relay loss is detected, the `SCOUT` with the highest bridge centrality (most balanced neighbor split between differing `target_assign` clusters, tie-broken by lowest target-slot deficit and agent ID) promotes to `Role.RELAY` (subject to `role_cooldown_s`).
   - Conversely, if $\hat{\lambda}_2 > 2 \lambda_{\text{thresh}}$ and local neighbor degree $\ge 3$ for `role_cooldown_s`, redundant `RELAY`s demote back to `Role.SCOUT` to restore encirclement/search capacity.
3. **Multi-Cluster Relay Bridge Force:**
   - Instead of hardcoding `targets[0]` and `targets[1]`, each `RELAY` $i$ identifies the two largest/farthest neighbor clusters (or uses the local Fiedler-gradient ascent direction $\nabla_{\mathbf{x}_i} \lambda_2(\mathbf{L}) \propto \sum_{j \in \mathcal{N}_i} (v_{2,i} - v_{2,j})^2 (\mathbf{x}_j - \mathbf{x}_i)$ combined with midpoint attraction to its two highest-Fiedler-gap neighbors).
   - This naturally forms Steiner-like multi-target bridges for arbitrary $K_t \ge 2$ and automatically re-centers remaining relays after mid-mission attrition.

---

## 4. Controlled Experimental Protocol ($N \le 20$)

### 4.1 Independent Variables & Baselines

- **Swarm Size:** $N \in \{12, 16, 20\}$ in a $200 \times 200\text{ m}$ walled arena (`r_interact = 24.0 m`, `r_desired = 12.0 m`, `encircle_radius = 12.0 m`, `dt = 0.02 s`).
- **Task Complexity:** $K_t \in \{2, 3, 4\}$ targets (separated by $60$–$100\text{ m}$, exceeding $r_{\text{interact}}$ so relays are strictly necessary for $\lambda_2 > 0$) and $K_h \in \{1, 2, 3\}$ moving/static threats.
- **Controller Conditions (3-way comparison):**
  1. **Homogeneous Baseline:** All agents `Role.SCOUT` running decentralized multi-target encirclement + evade (no relays).
  2. **Static-Role Heterogeneous (Current `heterogeneous.py`):** Fixed `SCOUT`/`RELAY` split (e.g., $70\%/30\%$), no role switching.
  3. **Adaptive Heterogeneous (Proposed):** Decentralized utility allocation + Fiedler/cut-vertex `SCOUT` $\leftrightarrow$ `RELAY` switching.
- **Attrition Regimes (injected at $t_{\text{kill}} = 5.0\text{ s}$, step 250, total horizon $15.0\text{ s}$ / 750 steps):**
  - **Severity:** $0\%$ (control), $20\%$, $40\%$ agent loss.
  - **Failure Mode:** (a) Uniform random kill; (b) Targeted relay kill (preferentially removing `RELAY` agents to stress-test dynamic promotion).
- **Replication:** $n_{\text{seeds}} = 20$ random seeds per cell.

### 4.2 Primary Dependent Metrics & Success Criteria

1. **$\lambda_2$ Survival Rate:** Fraction of runs where $\lambda_2(\mathbf{L}(t_{\text{end}})) > 0$, plus post-kill recovery time $\tau_{\text{rec}}$ (`recovery_time_after_loss` to $90\%$ of pre-kill $\lambda_2$). *H3 criterion:* Adaptive Heterogeneous achieves $\ge 85\%$ survival at $40\%$ attrition vs. $< 40\%$ for Homogeneous.
2. **Multi-Target Encirclement Completion:** Fraction of targets $k \in \{0,\dots,K_t-1\}$ with $\ge 2$ alive scouts within `encircle_radius ± 3.0 m` at $t_{\text{end}}$, plus mean radial error.
3. **Allocation Fairness:** Jain's fairness index across target-assigned scout counts $\{n_k\}_{k=0}^{K_t-1}$:
   $$J = \frac{\left(\sum_{k=1}^{K_t} n_k\right)^2}{K_t \sum_{k=1}^{K_t} n_k^2} \in \left[\frac{1}{K_t}, 1\right]$$
4. **Coverage Resilience:** Ratio $C_{\text{post}} / C_{\text{pre}}$ of `coverage_fraction` growth rate after $t_{\text{kill}}$ relative to the $0\%$ attrition baseline.
5. **Safety Invariant:** Zero collisions (`collision_count == 0`) and finite states across all runs.

### 4.3 Statistical Analysis Plan

- Compare the three controller conditions across attrition levels using Kruskal–Wallis tests with Holm–Bonferroni-corrected Mann–Whitney $U$ post-hoc pairwise comparisons ($\alpha = 0.05$) for $\lambda_2$, fairness $J$, and completion rate, and Fisher's exact test for binary $\lambda_2 > 0$ survival rates.
