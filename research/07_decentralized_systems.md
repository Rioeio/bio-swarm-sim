# 07 — Decentralized Systems for Bio-Inspired Swarms

## 1) Summary

Decentralized swarms operate without global positioning (GPS) or central coordinators by combining local sensing, peer-to-peer communication, and distributed agreement protocols `[ESTABLISHED]`. Relative localization in GPS-denied environments relies on ultra-wideband (UWB) two-way ranging (TWR) or time-difference-of-arrival (TDOA) fused with inertial odometry (Guo et al., 2019; Xu et al., 2022), lightweight optical flow (McGuire et al., 2019), event-based cameras for microsecond-latency dynamic obstacle avoidance (Falanga et al., 2020; Gallego et al., 2022), and onboard vision-based bearing/pose estimation (Schilling et al., 2021) `[ESTABLISHED]`. Agents fuse local states via asynchronous randomized gossip (Boyd et al., 2006) or linear consensus over switching topologies (Jadbabaie et al., 2003; Olfati-Saber et al., 2007) `[ESTABLISHED]`. Under packet loss, quantization, and bounded time delays, convergence is preserved through uniformly jointly connected graphs (Moreau, 2005), event-triggered updates (Dimarogonas et al., 2012), and quantized consensus (Kashyap et al., 2007) `[ESTABLISHED]`. Finally, fault tolerance and self-healing topologies rely on decentralized estimation and control of algebraic connectivity $\lambda_2(L)$ (Fiedler, 1973; Yang et al., 2010; Zavlanos et al., 2011), $k$-connectivity maintenance (Luo & Sycara, 2019), and Byzantine-resilient filtering such as W-MSR (LeBlanc et al., 2013) or distributed ledgers (Strobel et al., 2020) `[ESTABLISHED]`.

---

## 2) Key Findings

### 2.1 Relative Localization Without Global GPS
- **UWB Ranging (TWR vs. TDOA) and Visual–Inertial Fusion:** Double-sided two-way ranging (DS-TWR) eliminates inter-node clock synchronization requirements by cancelling clock skew across multi-packet exchanges, making it suited for decentralized peer-to-peer (P2P) relative localization, whereas TDOA scales to higher agent counts via single-packet blinks but requires sub-nanosecond synchronization across fixed anchors (Guo et al., 2019, *IEEE Trans. Cybern.*, DOI: `10.1109/TCYB.2019.2905570`; Qorvo/Decawave hardware specifications) `[ESTABLISHED]`. Fusing UWB ranging with onboard odometry or omnidirectional visual–inertial odometry (VIO) resolves range-only geometric ambiguities and achieves centimeter-level relative pose accuracy without motion capture or GPS (Guo et al., 2019; Xu et al., 2022, *IEEE Trans. Robot.*, DOI: `10.1109/TRO.2022.3182503`) `[ESTABLISHED]`.
- **Optical Flow & Minimalist Navigation:** Resource-constrained micro air vehicles (e.g., 33 g quadrotors) can explore unknown GPS-denied environments and home to a beacon using only optical flow, inertial sensing, and simple inter-robot wireless ranging/communication (Swarm Gradient Bug Algorithm) without full SLAM (McGuire et al., 2019, *Sci. Robot.*, DOI: `10.1126/scirobotics.aaw9710`) `[ESTABLISHED]`.
- **Event Cameras:** Neuromorphic event cameras asynchronously report per-pixel log-intensity changes with microsecond temporal resolution and high dynamic range, enabling quadrotors to perceive and evade fast dynamic obstacles at latencies far below standard frame-based cameras (Falanga et al., 2020, *Sci. Robot.*, DOI: `10.1126/scirobotics.aaz9712`; Gallego et al., 2022, *IEEE TPAMI*, DOI: `10.1109/TPAMI.2020.3008413`) `[ESTABLISHED]`. Application of event cameras to dense multi-agent swarm relative pose estimation remains an active, less mature area compared to single-agent obstacle avoidance `[SPECULATIVE]`.
- **Bearing-Only / Vision-Based Relative Pose:** Communication-free outdoor drone flocking is achievable using onboard multi-camera fisheye arrays and lightweight CNN detectors (e.g., YOLOv3-tiny variants) that extract unit bearing vectors and apparent bounding-box scale (using known agent physical dimensions) to estimate 3D relative positions and velocities (Schilling et al., 2021, *IEEE RA-L*, DOI: `10.1109/LRA.2021.3062298`) `[ESTABLISHED]`.

### 2.2 Gossip Protocols & Average Consensus
- **Nearest-Neighbor Consensus on Switching Topologies:** Agents updating headings or states via local neighbor averaging converge to global consensus even when the interaction graph switches over time, provided the union of graphs across bounded time intervals is jointly connected (Jadbabaie et al., 2003, *IEEE TAC*, DOI: `10.1109/TAC.2003.812781`; Moreau, 2005, *IEEE TAC*, DOI: `10.1109/TAC.2004.841888`) `[ESTABLISHED]`.
- **Laplacian Consensus Dynamics:** In continuous-time linear consensus, the convergence rate to the global average is governed by the algebraic connectivity $\lambda_2(L)$ of the undirected communication graph (Olfati-Saber & Murray, 2004, *IEEE TAC*, DOI: `10.1109/TAC.2004.834113`; Olfati-Saber et al., 2007, *Proc. IEEE*, DOI: `10.1109/JPROC.2006.887293`) `[ESTABLISHED]`.
- **Randomized Gossip:** Asynchronous pairwise averaging between randomly selected neighbors converges to the global average in expectation and high probability, with convergence time governed by the second-largest eigenvalue $\lambda_2(W)$ of the expected averaging matrix $W$ (Boyd et al., 2006, *IEEE Trans. Inf. Theory*, DOI: `10.1109/TIT.2006.874516`) `[ESTABLISHED]`.

### 2.3 Communication-Limited Swarms (Packet Loss, Bandwidth, Delays, Asynchrony)
- **Time Delays:** Undirected consensus networks remain stable under constant uniform communication delays $\tau$ if and only if $\tau < \pi / (2 \lambda_{\max}(L))$, where $\lambda_{\max}(L)$ is the largest Laplacian eigenvalue (Olfati-Saber & Murray, 2004, *IEEE TAC*, DOI: `10.1109/TAC.2004.834113`) `[ESTABLISHED]`.
- **Packet Loss & Asynchronous Updates:** Random link failures and asynchronous updates can be modeled as time-varying directed graphs; consensus is preserved almost surely if the expected graph remains connected or if links reappear within bounded windows (Moreau, 2005, *IEEE TAC*, DOI: `10.1109/TAC.2004.841888`; Boyd et al., 2006) `[ESTABLISHED]`.
- **Bandwidth & Quantization:** Under finite-bit communication, standard real-valued averaging stalls or oscillates; integer-preserving randomized quantized consensus converges to within $\pm 1$ quantization step of the true average while preserving the sum of states (Kashyap et al., 2007, *Automatica*, DOI: `10.1016/j.automatica.2007.01.002`) `[ESTABLISHED]`.
- **Event-Triggered Control:** Replacing periodic broadcasts with state-dependent event triggers (broadcasting only when local estimation error exceeds a threshold) dramatically reduces channel utilization while guaranteeing asymptotic consensus and avoiding Zeno behavior (Dimarogonas et al., 2012, *IEEE TAC*, DOI: `10.1109/TAC.2011.2174666`) `[ESTABLISHED]`.

### 2.4 Fault Tolerance & Self-Healing Topology
- **Algebraic Connectivity ($\lambda_2(L)$) Estimation and Control:** The Fiedler value $\lambda_2(L)$ quantifies both graph connectedness and resilience to edge/node loss (Fiedler, 1973, *Czech. Math. J.*, DOI: `10.21136/CMJ.1973.101168`) `[ESTABLISHED]`. Agents can estimate $\lambda_2(L)$ and the Fiedler eigenvector $v_2$ locally using decentralized power iteration + consensus, then apply gradient-based potential fields to maintain $\lambda_2(L) > \epsilon_{\min}$ during motion (Yang et al., 2010, *Automatica*, DOI: `10.1016/j.automatica.2009.11.012`; Zavlanos et al., 2011, *Proc. IEEE*, DOI: `10.1109/JPROC.2011.2157884`) `[ESTABLISHED]`.
- **$k$-Connectivity Maintenance:** Maintaining $\lambda_2(L) > 0$ only guarantees 1-connectivity (a single node failure can partition the swarm). Decentralized $k$-connectivity controllers enforce at least $k$ vertex-disjoint paths between any pair of agents, enabling survival against up to $k-1$ simultaneous crash faults (Luo & Sycara, 2019, *IEEE/RSJ IROS*, DOI: `10.1109/IROS40897.2019.8968058`) `[ESTABLISHED]`.
- **Byzantine Fault Tolerance (BFT):** Standard linear consensus fails completely if even one adversarial or malfunctioning agent injects arbitrary values. Weighted-Mean-Subsequence-Reduced (W-MSR) filtering discards the $F$ largest and $F$ smallest neighbor values at each step, guaranteeing resilient consensus if the network is $(2F+1)$-robust (LeBlanc et al., 2013, *IEEE JSAC*, DOI: `10.1109/JSAC.2013.130413`) `[ESTABLISHED]`. Alternatively, lightweight blockchain/smart-contract consensus protocols secure swarm decision-making against Byzantine robots at the cost of higher communication and compute overhead (Strobel et al., 2020, *Front. Robot. AI*, DOI: `10.3389/frobt.2020.00054`) `[CONTESTED — trade-off between BFT guarantees and real-time bandwidth/compute limits on micro-UAVs]`.

---

## 3) Equations

### 3.1 UWB Double-Sided Two-Way Ranging (DS-TWR)
From the symmetric/asymmetric DS-TWR time-of-flight formulation (Guo et al., 2019, DOI: `10.1109/TCYB.2019.2905570`; Qorvo DW1000/DW3000):

$$\hat{\tau}_{\text{tof}} = \frac{T_{\text{round},1} T_{\text{round},2} - T_{\text{reply},1} T_{\text{reply},2}}{T_{\text{round},1} + T_{\text{round},2} + T_{\text{reply},1} + T_{\text{reply},2}}, \qquad \hat{d}_{ij} = c \, \hat{\tau}_{\text{tof}}$$

- $\hat{\tau}_{\text{tof}}$: estimated one-way time of flight ($\text{s}$).
- $T_{\text{round},1}, T_{\text{round},2}$: measured round-trip times at initiator $i$ and responder $j$ ($\text{s}$).
- $T_{\text{reply},1}, T_{\text{reply},2}$: measured reply turnaround times at $j$ and $i$ ($\text{s}$).
- $\hat{d}_{ij}$: estimated Euclidean range between agents $i$ and $j$ ($\text{m}$).
- $c$: speed of light ($2.99792458 \times 10^8\ \text{m/s}$).

### 3.2 Vision-Based Bearing & Apparent-Scale Relative Position
From Schilling et al. (2021, DOI: `10.1109/LRA.2021.3062298`), given a bounding-box detection of neighbor $j$ of known physical diameter $D_0$:

$$\mathbf{u}_{ij} = \frac{\mathbf{K}^{-1} \tilde{\mathbf{p}}_{\text{pix}}}{\|\mathbf{K}^{-1} \tilde{\mathbf{p}}_{\text{pix}}\|_2}, \qquad \hat{r}_{ij} = \frac{f \, D_0}{s_{\text{pix}}}, \qquad \hat{\mathbf{p}}_{ij} = \hat{r}_{ij} \, \mathbf{u}_{ij}$$

- $\mathbf{u}_{ij} \in \mathbb{R}^3$: unit bearing vector from $i$ to $j$ in camera frame (dimensionless).
- $\mathbf{K} \in \mathbb{R}^{3\times 3}$: calibrated camera intrinsic matrix ($\text{px}$).
- $\tilde{\mathbf{p}}_{\text{pix}} = [u, v, 1]^\top$: homogeneous pixel coordinates of detection center ($\text{px}$).
- $f$: effective focal length ($\text{px}$); $D_0$: known physical agent width ($\text{m}$); $s_{\text{pix}}$: detected bounding-box width ($\text{px}$).
- $\hat{\mathbf{p}}_{ij} \in \mathbb{R}^3$: estimated relative position vector ($\text{m}$).

### 3.3 Continuous-Time & Time-Delayed Laplacian Consensus
From Olfati-Saber & Murray (2004, DOI: `10.1109/TAC.2004.834113`) and Olfati-Saber et al. (2007, DOI: `10.1109/JPROC.2006.887293`):

$$\dot{x}_i(t) = \sum_{j \in \mathcal{N}_i(t)} a_{ij}(t)\big(x_j(t - \tau) - x_i(t - \tau)\big), \qquad \dot{\mathbf{x}}(t) = -\mathbf{L}(t)\mathbf{x}(t - \tau)$$

where $\mathbf{L} = \mathbf{D} - \mathbf{A}$ is the graph Laplacian ($\mathbf{D} = \text{diag}(\sum_j a_{ij})$). For an undirected, fixed graph ($\tau = 0$), disagreement $\|\mathbf{x}(t) - \bar{x}\mathbf{1}\|_2 \le \|\mathbf{x}(0) - \bar{x}\mathbf{1}\|_2 e^{-\lambda_2(L) t}$. Stability under uniform delay $\tau > 0$ requires:

$$0 \le \tau < \frac{\pi}{2 \, \lambda_{\max}(\mathbf{L})}$$

- $x_i(t) \in \mathbb{R}$: scalar state of agent $i$ at time $t$ (units depend on state, e.g., $\text{rad}$, $\text{m}$, or dimensionless).
- $a_{ij}(t) \ge 0$: adjacency weight between $i$ and $j$ ($\text{s}^{-1}$).
- $\mathbf{L} \in \mathbb{R}^{N \times N}$: graph Laplacian ($\text{s}^{-1}$); $\lambda_2(\mathbf{L})$: algebraic connectivity ($\text{s}^{-1}$); $\lambda_{\max}(\mathbf{L})$: largest eigenvalue ($\text{s}^{-1}$).
- $\tau$: uniform communication delay ($\text{s}$).

### 3.4 Randomized Gossip Convergence Rate
From Boyd et al. (2006, DOI: `10.1109/TIT.2006.874516`), when node $i$ wakes at Poisson rate and averages with neighbor $j$ chosen with probability $P_{ij}$:

$$\mathbf{x}(k+1) = \mathbf{W}(k)\mathbf{x}(k), \qquad \mathbf{W}(k) = \mathbf{I} - \frac{1}{2}(\mathbf{e}_i - \mathbf{e}_j)(\mathbf{e}_i - \mathbf{e}_j)^\top$$

The $\varepsilon$-averaging time $T_{\text{ave}}(\varepsilon)$ satisfies:

$$T_{\text{ave}}(\varepsilon) = \Theta\!\left(\frac{\log \varepsilon^{-1}}{\log \lambda_2(\mathbb{E}[\mathbf{W}])^{-1}}\right)$$

- $\mathbf{x}(k) \in \mathbb{R}^N$: state vector after $k$ gossip ticks.
- $\mathbf{W}(k) \in \mathbb{R}^{N \times N}$: doubly stochastic pairwise averaging matrix (dimensionless).
- $\lambda_2(\mathbb{E}[\mathbf{W}])$: second-largest eigenvalue of the expected averaging matrix (dimensionless, $< 1$).
- $\varepsilon \in (0, 1)$: relative error tolerance (dimensionless).

### 3.5 Decentralized $\lambda_2(L)$ Connectivity Potential
From Yang et al. (2010, DOI: `10.1016/j.automatica.2009.11.012`) and Zavlanos et al. (2011, DOI: `10.1109/JPROC.2011.2157884`), using the local Fiedler vector estimate $\tilde{v}_{2,i}$:

$$\mathbf{u}_i^{\text{conn}} = k_c \sum_{j \in \mathcal{N}_i} \frac{\partial a_{ij}}{\partial \mathbf{p}_i} \big(\tilde{v}_{2,i} - \tilde{v}_{2,j}\big)^2 \cdot \mathbb{I}\big(\tilde{\lambda}_2 < \lambda_2^{\text{min}} + \delta\big)$$

- $\mathbf{u}_i^{\text{conn}} \in \mathbb{R}^d$: connectivity-preserving control input ($\text{m/s}$ or $\text{m/s}^2$).
- $k_c > 0$: connectivity gain; $\tilde{v}_{2,i}$: agent $i$'s local estimate of the Fiedler eigenvector component (dimensionless).
- $\tilde{\lambda}_2$: local estimate of $\lambda_2(\mathbf{L})$ ($\text{s}^{-1}$); $\lambda_2^{\text{min}}$: minimum desired algebraic connectivity ($\text{s}^{-1}$); $\delta > 0$: hysteresis margin ($\text{s}^{-1}$).

---

## 4) Algorithm Pseudocode

### 4.1 Asynchronous Randomized Gossip with W-MSR Byzantine Filtering
Combines randomized gossip (Boyd et al., 2006) with W-MSR outlier rejection (LeBlanc et al., 2013):

```text
State per agent i: x_i (local estimate), F (max assumed Byzantine neighbors), buffer M_i
On periodic or Poisson tick at agent i:
  1. Broadcast (i, x_i) to 1-hop neighbors N_i (subject to packet loss p_loss and delay tau)
  2. Collect recent neighbor values S_i = {x_j : j in N_i}
  3. Sort S_i in ascending order
  4. Remove up to F values strictly greater than x_i (starting from largest)
  5. Remove up to F values strictly less than x_i (starting from smallest)
  6. Let R_i be the remaining filtered neighbor set
  7. If R_i is non-empty:
       Pick random j in R_i (gossip) OR average over all j in R_i (W-MSR):
       x_i <- (1 - alpha) * x_i + alpha * mean(R_i)   // alpha in (0, 1]
```

### 4.2 Decentralized $\lambda_2(L)$ Estimation & Self-Healing Connectivity Controller
Based on Yang et al. (2010) and Zavlanos et al. (2011):

```text
State per agent i: position p_i, Fiedler estimate v_i (initialized randomly), eigenvalue estimate lam2_i
Every control step dt:
  1. Measure relative positions p_ij for neighbors j in N_i (via UWB+VIO or vision)
  2. Compute edge weights a_ij = exp(-||p_ij||^2 / (2 * sigma^2)) if ||p_ij|| < R_comm else 0
  3. // Decentralized power iteration for Fiedler vector (orthogonalized against 1)
     v_mean_i <- consensus_estimate_of_mean(v)     // via local neighbor averaging
     v_i <- v_i - v_mean_i                         // project out nullspace of L
     v_i <- v_i + gamma * sum_{j in N_i} a_ij * (v_j - v_i)
     v_norm_i <- sqrt(N * consensus_estimate_of_mean(v^2))
     v_i <- v_i / max(v_norm_i, eps)
  4. Estimate local Rayleigh quotient: lam2_i <- (sum_j a_ij * (v_i - v_j)^2) / (v_i^2 + eps)
  5. // Self-healing control action
     If lam2_i < lam2_min:
       u_conn_i <- k_c * sum_{j in N_i} (grad_{p_i} a_ij) * (v_i - v_j)^2
     Else:
       u_conn_i <- 0
  6. Combine u_i = u_task_i + u_conn_i + u_collision_avoidance_i
```

---

## 5) Known Limitations / Failure Modes

1. **UWB Non-Line-of-Sight (NLoS) & Multipath:** Indoor walls, metal structures, and body shadowing introduce positive range biases ($0.2$–$2.0\ \text{m}$) and packet dropouts, requiring outlier gating (e.g., Mahalanobis distance in EKF) and IMU/VIO fusion (Guo et al., 2019; Xu et al., 2022) `[ESTABLISHED]`.
2. **TWR TDMA Slot Starvation:** Peer-to-peer DS-TWR requires time-division multiple access (TDMA); as swarm size $N$ grows beyond ~15–20 agents, per-pair update rates drop from $>100\ \text{Hz}$ to $10$–$30\ \text{Hz}$ (Qorvo/Bitcraze Swarm Ranging) `[ESTABLISHED]`.
3. **Optical Flow & Vision Scale Ambiguity / Motion Blur:** Optical flow requires textured surfaces and known height-above-ground (e.g., via 1D ToF laser) to recover metric velocity (McGuire et al., 2019) `[ESTABLISHED]`. Frame-based vision-only relative pose degrades under extreme motion blur, direct sun glare, or occlusion of neighbors (Schilling et al., 2021) `[ESTABLISHED]`.
4. **Delay-Induced Instability in Consensus:** If communication delay $\tau$ exceeds $\pi / (2 \lambda_{\max}(L))$, linear consensus oscillates and diverges (Olfati-Saber & Murray, 2004) `[ESTABLISHED]`.
5. **Single-Link Fragility vs. $k$-Connectivity Overhead:** Maintaining $\lambda_2(L) > 0$ (1-connectivity) leaves the swarm vulnerable to a single node crash partitioning the network; however, enforcing $k$-connectivity ($k \ge 2$) restricts swarm dispersion and increases collision density (Luo & Sycara, 2019) `[ESTABLISHED]`.
6. **Byzantine Spoofing & Sybil Attacks:** W-MSR fails if the graph lacks $(2F+1)$-robustness or if a single faulty node can forge multiple identities (Sybil attack) without cryptographic authentication (LeBlanc et al., 2013; Strobel et al., 2020) `[ESTABLISHED]`.

---

## 6) Parameter Ranges from Literature

| Subsystem / Parameter | Typical Range | Context / Notes | Source |
| :--- | :--- | :--- | :--- |
| UWB DS-TWR relative range error | $\pm 0.05\text{–}0.10\ \text{m}$ (short LoS); $\pm 0.10\text{–}0.30\ \text{m}$ (general) | DW1000 / DW3000 ($3.5\text{–}8\ \text{GHz}$, $6.8\ \text{Mbps}$) | Qorvo / Decawave specs; Guo et al. (2019) `[ESTABLISHED]` |
| UWB P2P TWR swarm update rate | $100\text{–}250\ \text{Hz}$ ($N=1$); $10\text{–}30\ \text{Hz}$ ($N=10\text{–}20$) | Limited by TDMA slot sharing | Qorvo / Bitcraze Swarm Ranging `[ESTABLISHED]` |
| Visual–Inertial–UWB relative pose error | $\sim 0.01\text{–}0.05\ \text{m}$ (centimeter-level) | Omni-Swarm decentralized graph optimization | Xu et al. (2022) `[ESTABLISHED]` |
| Vision-only CNN flocking rate | $\ge 8\text{–}30\ \text{Hz}$ onboard | YOLOv3-tiny (13 conv layers) on Jetson TX2 | Schilling et al. (2021) `[ESTABLISHED]` |
| Event camera latency / dynamic range | $\sim 1\text{–}10\ \mu\text{s}$ latency; $>120\ \text{dB}$ DR | Asynchronous per-pixel brightness events | Gallego et al. (2022); Falanga et al. (2020) `[ESTABLISHED]` |
| Tiny MAV optical-flow swarm mass | $\sim 33\ \text{g}$ | Crazyflie + optical flow + 1D ToF + radio | McGuire et al. (2019) `[ESTABLISHED]` |
| Consensus delay stability bound | $\tau < \pi / (2 \lambda_{\max}(L))$ | Continuous-time undirected Laplacian | Olfati-Saber & Murray (2004) `[ESTABLISHED]` |
| Byzantine-resilient graph condition | $(2F+1)$-robustness | Tolerates up to $F$ Byzantine neighbors via W-MSR | LeBlanc et al. (2013) `[ESTABLISHED]` |

---

## 7) Implementation Notes for a 2D/3D Simulator

1. **Decouple Physics Tick from Sensor/Comm Ticks:** Run rigid-body/kinematic integration at $100\text{–}500\ \text{Hz}$ ($\Delta t = 2\text{–}10\ \text{ms}$), while modeling UWB TWR at $10\text{–}50\ \text{Hz}$ (scaled inversely with local neighbor density $N_{\text{local}}$ to emulate TDMA contention), optical flow at $50\text{–}100\ \text{Hz}$, and vision-based bearing detection at $10\text{–}30\ \text{Hz}$.
2. **Realistic Noise & Channel Models:**
   - **UWB:** Add zero-mean Gaussian noise ($\sigma_r \approx 0.05\text{–}0.15\ \text{m}$), plus a heavy-tailed positive NLoS bias ($+0.3\text{–}1.5\ \text{m}$) whenever ray-casting detects an obstacle or another agent body between $i$ and $j$.
   - **Bearing-only Vision:** Apply field-of-view masking, occlusion ray-checks, angular noise ($\sigma_\theta \approx 1^\circ\text{–}3^\circ$), and bounding-box scale noise ($\propto r^2$).
   - **Wireless Channel:** Model packet loss $p_{\text{loss}}(r)$ as a sigmoid of range $r$ and local channel load, and buffer messages in a priority queue by arrival time $t_{\text{send}} + \tau_{ij}$ to simulate asynchronous delays.
3. **State Estimation & Consensus:** Give each simulated agent its own local state dictionary (no global array reads!) and an EKF or factor-graph estimator fusing noisy IMU/odometry with UWB/vision measurements. Use W-MSR filtering on consensus states when testing fault injection.
4. **Topology & Fault Injection:** Track $\lambda_2(L)$ and vertex connectivity $\kappa(G)$ at the simulator observer level (for logging/metrics) while agents only use decentralized power-iteration estimates $\tilde{\lambda}_2$ for control. Support runtime crash faults (agent stops transmitting/moving) and Byzantine faults (agent broadcasts adversarial or NaN/oscillating states).

---

## 8) Reading List

1. **Boyd, S., Ghosh, A., Prabhakar, B., & Shah, D. (2006).** Randomized gossip algorithms. *IEEE Transactions on Information Theory*, 52(6), 2508–2530. DOI: [10.1109/TIT.2006.874516](https://doi.org/10.1109/TIT.2006.874516)
2. **Dimarogonas, D. V., Frazzoli, E., & Johansson, K. H. (2012).** Distributed event-triggered control for multi-agent systems. *IEEE Transactions on Automatic Control*, 57(5), 1291–1297. DOI: [10.1109/TAC.2011.2174666](https://doi.org/10.1109/TAC.2011.2174666)
3. **Falanga, D., Kleber, K., & Scaramuzza, D. (2020).** Dynamic obstacle avoidance for quadrotors with event cameras. *Science Robotics*, 5(40), eaaz9712. DOI: [10.1126/scirobotics.aaz9712](https://doi.org/10.1126/scirobotics.aaz9712)
4. **Fiedler, M. (1973).** Algebraic connectivity of graphs. *Czechoslovak Mathematical Journal*, 23(2), 298–305. DOI: [10.21136/CMJ.1973.101168](https://doi.org/10.21136/CMJ.1973.101168)
5. **Gallego, G., Delbruck, T., Orchard, G., Bartolozzi, C., Taba, B., Censi, A., Leutenegger, S., Davison, A. J., Conradt, J., Daniilidis, K., & Scaramuzza, D. (2022).** Event-based vision: A survey. *IEEE Transactions on Pattern Analysis and Machine Intelligence*, 44(1), 154–180. DOI: [10.1109/TPAMI.2020.3008413](https://doi.org/10.1109/TPAMI.2020.3008413)
6. **Guo, K.-X., Li, X.-X., & Xie, L.-H. (2019).** Ultra-wideband and odometry-based cooperative relative localization with application to multi-UAV formation control. *IEEE Transactions on Cybernetics*, 50(6), 2590–2603. DOI: [10.1109/TCYB.2019.2905570](https://doi.org/10.1109/TCYB.2019.2905570)
7. **Jadbabaie, A., Lin, J., & Morse, A. S. (2003).** Coordination of groups of mobile autonomous agents using nearest neighbor rules. *IEEE Transactions on Automatic Control*, 48(6), 988–1001. DOI: [10.1109/TAC.2003.812781](https://doi.org/10.1109/TAC.2003.812781)
8. **Kashyap, A., Başar, T., & Srikant, R. (2007).** Quantized consensus. *Automatica*, 43(7), 1192–1203. DOI: [10.1016/j.automatica.2007.01.002](https://doi.org/10.1016/j.automatica.2007.01.002)
9. **LeBlanc, H. J., Zhang, H., Koutsoukos, X., & Sundaram, S. (2013).** Resilient asymptotic consensus in robust networks. *IEEE Journal on Selected Areas in Communications*, 31(4), 766–781. DOI: [10.1109/JSAC.2013.130413](https://doi.org/10.1109/JSAC.2013.130413)
10. **Luo, W., & Sycara, K. (2019).** Minimum k-connectivity maintenance for robust multi-robot systems. *2019 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)*, 7370–7377. DOI: [10.1109/IROS40897.2019.8968058](https://doi.org/10.1109/IROS40897.2019.8968058)
11. **McGuire, K. N., De Wagter, C., Tuyls, K., Kappen, H. J., & de Croon, G. C. H. E. (2019).** Minimal navigation solution for a swarm of tiny flying robots to explore an unknown environment. *Science Robotics*, 4(35), eaaw9710. DOI: [10.1126/scirobotics.aaw9710](https://doi.org/10.1126/scirobotics.aaw9710)
12. **Moreau, L. (2005).** Stability of multiagent systems with time-dependent communication links. *IEEE Transactions on Automatic Control*, 50(2), 169–182. DOI: [10.1109/TAC.2004.841888](https://doi.org/10.1109/TAC.2004.841888)
13. **Olfati-Saber, R., Fax, J. A., & Murray, R. M. (2007).** Consensus and cooperation in networked multi-agent systems. *Proceedings of the IEEE*, 95(1), 215–233. DOI: [10.1109/JPROC.2006.887293](https://doi.org/10.1109/JPROC.2006.887293)
14. **Olfati-Saber, R., & Murray, R. M. (2004).** Consensus problems in networks of agents with switching topology and time-delays. *IEEE Transactions on Automatic Control*, 49(9), 1520–1533. DOI: [10.1109/TAC.2004.834113](https://doi.org/10.1109/TAC.2004.834113)
15. **Schilling, F., Schiano, F., & Floreano, D. (2021).** Vision-based drone flocking in outdoor environments. *IEEE Robotics and Automation Letters*, 6(2), 2954–2961. DOI: [10.1109/LRA.2021.3062298](https://doi.org/10.1109/LRA.2021.3062298)
16. **Strobel, V., Castelló Ferrer, E., & Dorigo, M. (2020).** Blockchain technology secures robot swarms: A comparison of consensus protocols and their resilience to Byzantine robots. *Frontiers in Robotics and AI*, 7, 54. DOI: [10.3389/frobt.2020.00054](https://doi.org/10.3389/frobt.2020.00054)
17. **Xu, H., Zhang, Y., Zhou, B., Wang, L., Yao, X., Meng, G., & Shen, S. (2022).** Omni-Swarm: A decentralized omnidirectional visual–inertial–UWB state estimation system for aerial swarms. *IEEE Transactions on Robotics*, 38(6), 3374–3394. DOI: [10.1109/TRO.2022.3182503](https://doi.org/10.1109/TRO.2022.3182503)
18. **Yang, P., Freeman, R. A., Gordon, G. J., Lynch, K. M., Srinivasa, S. S., & Sukthankar, R. (2010).** Decentralized estimation and control of graph connectivity for mobile sensor networks. *Automatica*, 46(2), 390–396. DOI: [10.1016/j.automatica.2009.11.012](https://doi.org/10.1016/j.automatica.2009.11.012)
19. **Zavlanos, M. M., Egerstedt, M. B., & Pappas, G. J. (2011).** Graph-theoretic connectivity control of mobile robot networks. *Proceedings of the IEEE*, 99(9), 1525–1540. DOI: [10.1109/JPROC.2011.2157884](https://doi.org/10.1109/JPROC.2011.2157884)
