# Phase 2 Research Study: Decentralized Discovery & Multi-Hop Gossip Mode Arbitration

**Scope & Constraints:** `n_agents <= 20`, read-only inspection of `c:\bio-swarm\build\`. This document analyzes the current `ModeArbitrator` and `GossipModeArbitrator` implementations, proposes an updated `INTERFACES.md` belief-table contract, and defines a controlled experimental protocol for lossy, delayed multi-hop gossip arbitration.

---

## 1. Research Question (RQ2) & Hypothesis (H2)

### Research Question (RQ2)
> **RQ2:** Can global oracle reads (`target_pos`, `threat_pos`, `shelter_pos`) in `ModeArbitrator` be replaced by **local sensor-radius detection** combined with **timestamped multi-hop neighbor gossip** `(entity_id, pos_est, timestamp, hop_count)` over lossy and delayed `SensedEdges`—bounded by `TTL` and `max_hops` with dual-threshold hysteresis—while preserving behavioral parity with the oracle baseline and preventing mode chattering for swarms of size $N \le 20$?

### Hypothesis (H2)
> **H2:** Under connected topologies with graph diameter $D$ and packet-loss probability $p_{\text{loss}} \in \{0.0, 0.1, 0.3\}$:
> 1. **Convergence Latency ($O(D)$):** A synchronous timestamped gossip protocol achieves global alert convergence across the reachable connected component in $O\left(\frac{D \cdot (1 + \tau_{\text{delay}})}{1 - p_{\text{loss}}}\right)$ steps, with wave propagation speed scaling linearly with interaction radius $r_{\text{interact}}$ and inversely with step delay.
> 2. **Chattering Suppression:** Dual-threshold hysteresis (e.g., `threat_detect_radius` $\le$ `threat_clear_radius`, and analogous entry/exit thresholds for `ENCIRCLE` and `SEARCH`) reduces spurious per-agent mode transitions by $\ge 70\%$ near threshold boundaries and under transient packet loss compared to single-threshold arbitration.
> 3. **Oracle Parity & Graceful Degradation:** At $p_{\text{loss}} = 0.0$, decentralized gossip achieves $\ge 95\%$ steady-state mode agreement with the oracle `ModeArbitrator` once the alert wave traverses $D$; at $p_{\text{loss}} = 0.3$, survival/clearance and encirclement metrics degrade gracefully without divergence or infinite-loop stale-belief circulation (guaranteed by monotonic `timestamp` ordering, `TTL` expiry, and `max_hops` bounding).

---

## 2. Gap Analysis: Current `ModeArbitrator` & `GossipModeArbitrator`

Inspection of `c:\bio-swarm\build\behaviors\state_machine.py`, `c:\bio-swarm\build\core\sensing.py`, `c:\bio-swarm\build\core\state.py`, `c:\bio-swarm\build\behaviors\forces.py`, and `c:\bio-swarm\build\INTERFACES.md` reveals two tiers of gaps: **(A) Oracle coupling in `ModeArbitrator`** and **(B) Remaining architectural gaps in the prototype `GossipModeArbitrator` and downstream forces**.

### A. Oracle Gaps in `ModeArbitrator` (`behaviors/state_machine.py:24-95`)
1. **Global Entity Reads:** Lines 61–62 compute `dist_threat` and `dist_target` for *all* alive agents directly from `state.threat_pos` and `state.target_pos`, assuming infinite-range, zero-latency, noiseless global knowledge.
2. **Global Shelter Flag:** Line 71 uses a centralized boolean `self.shelter_active` rather than local detection of `state.shelter_pos` or gossiped shelter alerts.
3. **Asymmetric Sensing:** While `SwarmEngine.step()` (`core/engine.py:107-110`) passes `SensedNeighborIndex` (incorporating `fov_rad`, `dropout_prob`, `packet_loss_prob`, `comm_delay_steps`, and noise) into `neighbors`, `ModeArbitrator` only uses `neighbors.query_pairs(cfg.neighbors.r_interact)` for neighbor degree `deg`, while still reading entity positions from the global `SimState` oracle.

### B. Remaining Gaps in `GossipModeArbitrator` (`behaviors/state_machine.py:115-250`) & Downstream Modules
1. **Hardcoded Dual-Channel Arrays vs. `entity_id`-Keyed Belief Table:**
   `GossipModeArbitrator` maintains separate `target_*` and `threat_*` arrays (`target_known`, `target_pos_est`, `target_stamp`, `target_hops`, and `threat_*`). It lacks a unified `(entity_id, pos_est, timestamp, hop_count)` schema, cannot represent `shelter_pos` discovery, and cannot scale to `state.targets` ($K_t$) or `state.threats` ($K_h$) in `SimState`.
2. **In-Place Sequential Mutation During `_gossip_channel` (`state_machine.py:166-171`):**
   `_gossip_channel` iterates `for s_i, d_i in zip(src[cand], dst[cand]):` and mutates `known[s_i]`, `pos_est[s_i]`, `stamp[s_i]`, and `hops[s_i]` *in place*. Depending on edge ordering in `src`, a newly received belief at agent `s_i` can be immediately re-gossiped within the *same* `update_modes` call, violating synchronous 1-hop-per-round propagation and breaking agent-index permutation invariance.
3. **Noiseless / Omnidirectional Local Detection (`state_machine.py:190-207`):**
   Local detection checks exact Euclidean distance to `state.threat_pos` and `state.target_pos` without applying `SensingConfig` measurement noise (`pos_noise_std`), FOV limits (`fov_rad`), or detection dropout (`dropout_prob`).
4. **Missing Dual-Threshold Hysteresis on `ENCIRCLE` (`state_machine.py:228`):**
   `Mode.EVADE` uses dual-threshold hysteresis (`threat_detect_radius` vs. `threat_clear_radius`), and `Mode.FLOCK <-> Mode.SEARCH` uses neighbor-count hysteresis (`min_flock_neighbors` vs. `min_flock_neighbors + 1`). However, `in_encircle` is triggered solely by `self.target_known[alive_idx]`, causing abrupt mode flips on `ttl` boundary jitter without a spatial or confidence hysteresis band.
5. **Downstream Force Oracle Leakage (`behaviors/forces.py:141, 193, 213, 217, 261`):**
   Even when `GossipModeArbitrator` selects modes decentralizedly, `compute_encircle_force`, `compute_evade_force`, and `compute_shelter_force` still read exact `state.target_pos`, `state.target_vel`, `state.threat_pos`, `state.threat_vel`, and `state.shelter_pos` from `SimState`. True end-to-end decentralization requires force functions to optionally consume each agent's local `pos_est` (and finite-differenced or gossiped velocity estimate) rather than global `SimState` fields.
6. **Undocumented Contract in `INTERFACES.md`:**
   `c:\bio-swarm\build\INTERFACES.md` does not yet specify `ModeArbitrator`, `GossipModeArbitrator`, `GossipConfig`, or the per-agent belief-table structure.

---

## 3. Proposed `INTERFACES.md` Extension & Belief-Table Schema

> **Note:** Per Phase 2 constraints, `c:\bio-swarm\build\INTERFACES.md` is **not** modified here; the following is the proposed interface specification for Phase 2 implementation.

### 3.1 Entity & Belief-Table Schema (`core.state` / `behaviors.state_machine`)

```python
class EntityType(IntEnum):
    TARGET = 0
    THREAT = 1
    SHELTER = 2

@dataclass
class GossipConfig:
    ttl: float = 2.0                        # Belief time-to-live (s)
    max_hops: int = 6                       # Maximum hop count from detector
    sensor_range_target: float = 60.0       # Local target sensor radius (m)
    sensor_range_threat: float = 35.0       # Local threat sensor radius (m)
    sensor_range_shelter: float = 40.0      # Local shelter sensor radius (m)
    target_clear_radius: float = 75.0       # Exit hysteresis radius for ENCIRCLE (m)
    entity_pos_noise_std: float = 0.0       # Local entity-detection noise (m)

@dataclass
class BeliefTable:
    """Vectorized per-agent belief store over K tracked entities (N, K)."""
    entity_ids: np.ndarray    # int32 (K,)   unique entity IDs
    entity_types: np.ndarray  # int32 (K,)   EntityType values
    known: np.ndarray         # bool (N, K)  valid & unexpired belief mask
    pos_est: np.ndarray       # float64 (N, K, 2) estimated world position
    timestamp: np.ndarray     # float64 (N, K)    origin observation sim_time (-inf if unknown)
    hop_count: np.ndarray     # int32 (N, K)      0 for direct observation, +1 per hop
```

### 3.2 Synchronous Gossip Update Contract
To guarantee deterministic 1-hop-per-step wave propagation and permutation equivariance over `SensedEdges` (`src`, `dst`):
1. **TTL Expiry:** For all $(i, k)$, if `(sim_time - timestamp[i, k]) > ttl`, set `known[i, k] = False`.
2. **Local Sensing:** Alive agents within `sensor_range_<type>` (and optional `fov_rad` / `dropout_prob`) set `known[i, k] = True`, `pos_est[i, k] = noisy_obs`, `timestamp[i, k] = sim_time`, `hop_count[i, k] = 0`.
3. **Double-Buffered Pull over `SensedEdges`:** Snapshot `(known_prev, pos_prev, stamp_prev, hops_prev)` before iterating edges. An edge `(src=i, dst=j)` is eligible iff:
   - `known_prev[j, k]` is `True`
   - `hops_prev[j, k] + 1 <= max_hops`
   - `(stamp_prev[j, k] > stamp_prev[i, k])` OR `(stamp_prev[j, k] == stamp_prev[i, k] and hops_prev[j, k] + 1 < hops_prev[i, k])`
   If multiple neighbors `j` satisfy this for `(i, k)`, select the one maximizing `(stamp_prev[j, k], -hops_prev[j, k])`.
4. **Dual-Threshold Hysteresis Arbitration:**
   - `EVADE`: enter if `known[i, threat] & (d_thrt_est <= threat_detect_radius)`; hold if `(prev_mode == EVADE) & known[i, threat] & (d_thrt_est < threat_clear_radius)`.
   - `SHELTER`: enter if `~in_evade & shelter_known & (d_shlt_est <= shelter_detect_radius)` (or local shelter trigger).
   - `ENCIRCLE`: enter if `~in_evade & ~in_shelter & known[i, target] & (d_targ_est <= target_detect_radius)`; hold if `(prev_mode == ENCIRCLE) & known[i, target] & (d_targ_est < target_clear_radius)`.
   - `SEARCH` vs `FLOCK`: degree hysteresis `deg < min_flock_neighbors` (enter) vs `deg < min_flock_neighbors + 1` (exit).

---

## 4. Controlled Experimental Protocol (`n_agents <= 20`)

### 4.1 Independent Variables & Fixed Parameters
- **Swarm Size:** $N \in \{6, 12, 20\}$ (strictly $N \le 20$).
- **Packet Loss Probability (`SensingConfig.packet_loss_prob`):** $p_{\text{loss}} \in \{0.0, 0.1, 0.3\}$.
- **Communication Delay (`SensingConfig.comm_delay_steps`):** $\tau \in \{0, 1, 2\}$ steps ($\Delta t = 0.02\text{ s}$).
- **Gossip Bounds:** `ttl` $\in \{1.0, 2.0, 5.0\}\text{ s}$, `max_hops` $\in \{2, 4, 6\}$.
- **Arbitrator Baseline:** Oracle `ModeArbitrator` vs. `GossipModeArbitrator` (with identical `SimConfig`, `seed`, and `SensingConfig` for neighbor forces).
- **Replication:** $20$ random seeds per condition ($3 \times 3 \times 3 \times 20 = 540$ runs per scenario).

### 4.2 Experimental Scenarios
1. **Scenario A — Controlled Line/Tree Graph ($O(D)$ Wave Benchmark):**
   - $N \in \{6, 12, 20\}$ agents arranged in a connected chain/cluster with spacing $14\text{ m} < r_{\text{interact}} = 18\text{ m}$ (diameter $D = N - 1$ in chain, $D \approx \lceil \log N \rceil$ in 2D cluster) plus 1 isolated control agent beyond $r_{\text{interact}}$.
   - Target/threat placed within `sensor_range` of Agent 0 only.
   - Run for $T = 5.0\text{ s}$ ($250$ steps) with positions fixed or slowly drifting to isolate communication dynamics.
2. **Scenario B — Dynamic Closed-Loop Engagement (`SwarmEngine`):**
   - $N = 20$ agents in a $200 \times 200\text{ m}$ walled or toroidal arena (`dt = 0.02`, $T = 20.0\text{ s}$).
   - Moving threat enters detection range at $t = 4.0\text{ s}$ and retreats at $t = 12.0\text{ s}$; target remains active at $(0.75W, 0.75H)$.
   - Compare `GossipModeArbitrator` against Oracle `ModeArbitrator` across $p_{\text{loss}} \in \{0.0, 0.1, 0.3\}$.

### 4.3 Quantitative Metrics & Statistical Analysis
| Metric | Definition | Hypothesis Target |
| :--- | :--- | :--- |
| **Wave Propagation Speed ($v_{\text{wave}}$)** | Linear regression slope of `(Euclidean distance from source)` and `(hop distance)` vs. `first_known_time[i]` | $\approx 1\text{ hop / }(1+\tau)\Delta t$ at $p_{\text{loss}}=0$; scales as $(1 - p_{\text{loss}})$ |
| **$O(D)$ Convergence Latency ($T_{\text{conv}}$)** | Time until $100\%$ of reachable component has `known == True` and matches target/evade mode | Linear in $D$, bounded by $O(D(1+\tau)/(1-p_{\text{loss}}))$ |
| **Mode Chattering Rate ($R_{\text{chat}}$)** | Mean mode transitions per agent per second: $\frac{1}{N T}\sum_{i,t} \mathbb{I}[m_i(t) \ne m_i(t-1)]$ | $\ge 70\%$ lower with dual-threshold hysteresis vs. single-threshold |
| **Oracle Mode Parity ($\text{Parity}$)** | Fraction of $(i, t)$ post-convergence where `mode_gossip[i, t] == mode_oracle[i, t]` | $\ge 0.95$ at $p_{\text{loss}}=0.0$; monotonic degradation at $0.1, 0.3$ |
| **Physical Safety & Task Parity** | `collision_count`, minimum threat distance $\min_{i,t} d(x_i, x_{\text{threat}})$, `polarization`, `algebraic_connectivity` | No collisions; $\min d_{\text{threat}}$ within $10\%$ of oracle at $p_{\text{loss}} \le 0.1$ |

Statistical comparison across $p_{\text{loss}}$ levels will use paired Wilcoxon signed-rank tests (same `seed` across oracle vs. gossip) and Kruskal–Wallis tests across loss/delay treatments, reporting median and interquartile range (IQR).
