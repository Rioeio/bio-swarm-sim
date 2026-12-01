# Pursuit-Evasion & Cooperative Encirclement for Bio-Inspired Swarm Robotics

*Scope: Civilian/academic multi-agent swarm robotics and differential-game simulation only.*

---

## 1) Summary

Pursuit-evasion and cooperative encirclement in multi-agent robotics trace back to Rufus Isaacs' continuous-time differential games—notably the Homicidal Chauffeur and Isotropic Rocket models—where Hamilton-Jacobi-Isaacs (HJI) equations govern optimal interception and barrier surfaces (Isaacs, 1965). Because classical HJI solutions suffer from the curse of dimensionality as agent counts grow, modern swarm robotics relies on geometric decomposition: **Apollonius circles** for equal-time reachability under constant-speed holonomic motion, and **Voronoi / dynamic Voronoi partitions** for decentralized area-minimization pursuit (Huang et al., 2011; Zhou et al., 2016; Bakolas & Tsiotras, 2012). For faster evaders ($v_e > v_p$), multiple slower pursuers achieve guaranteed capture by covering the evader's $2\pi$ angular horizon with overlapping Apollonius **occupied angles** $\alpha_i = 2\arcsin(v_p/v_e)$, requiring at least $N_{\min} = \lceil \pi / \arcsin(v_p/v_e) \rceil$ pursuers (Fang et al., 2022; Ramana & Kothari, 2017). Finally, **target-enclosing control** via cyclic pursuit and coupled radial-azimuthal laws enables nonholonomic and second-order agents to maintain stable formations around moving targets with obstacle avoidance (Kim et al., 2010; Li et al., 2022).

---

## 2) Key Findings

- **`[ESTABLISHED]` Classical Differential Games & Dimensionality Bottleneck:** Isaacs (1965) formulated two-player zero-sum pursuit-evasion via the Isaacs-Bellman-Jacobi (HJI) PDE, introducing the *Homicidal Chauffeur* (fast, minimum-turn-radius Dubins pursuer vs. slow omnidirectional evader) and the *Isotropic Rocket* (point-mass pursuer with bounded isotropic thrust and linear viscous drag). Extending exact HJI barrier/value-function synthesis to $N \ge 3$ agents is computationally intractable due to state-space scaling, motivating geometric and decentralized surrogates (Huang et al., 2011, DOI: `10.1109/CDC.2011.6161237`; Zhou et al., 2016, DOI: `10.1016/j.automatica.2016.05.007`).
- **`[ESTABLISHED]` Voronoi Area-Minimization Pursuit:** In bounded, convex planar domains, decentralized pursuers that move to minimize the area (or generalized dominance region) of the evader's Voronoi cell guarantee finite-time capture for equal-speed or faster pursuers without assuming the evader's strategy, requiring only a known evader speed bound (Huang et al., 2011, DOI: `10.1109/CDC.2011.6161237`; Zhou et al., 2016, DOI: `10.1016/j.automatica.2016.05.007`).
- **`[ESTABLISHED]` Dynamic Voronoi & Relay Pursuit:** When a single pursuer cannot maintain capture alone or faces a maneuvering target, *dynamic Voronoi diagrams* (and Zermelo-Voronoi diagrams in drift fields) partition responsibility so the closest/fastest-time pursuer intercepts while teammates reposition in a relay (Bakolas & Tsiotras, 2010, DOI: `10.1016/j.automatica.2010.09.003`; Bakolas & Tsiotras, 2012, DOI: `10.1016/j.automatica.2012.06.003`).
- **`[ESTABLISHED]` Multi-Pursuer Apollonius Geometry & Task Allocation:** For multiple pursuers against one or more evaders, Apollonius circles characterize exact capture points and dominance regions, enabling closed-form optimal evader headings and polynomial-time task allocation (Makkapati & Tsiotras, 2019, DOI: `10.1007/s13235-019-00319-x`; Pachter et al., 2019, DOI: `10.2514/1.I010739`; Garcia et al., 2020, DOI: `10.1109/TAC.2020.3003840`).
- **`[ESTABLISHED]` CRITICAL VERIFICATION — The "`2*arcsin(mu)` Escape-Angle" Claim:**
  - **Verdict:** The loose phrasing *"`2*arcsin(mu)` escape-angle"* is **partially inaccurate / inverted in terminology** and **critically dependent on which way $\mu$ is defined**:
    1. **Occupied/Capture Angle vs. Escape Angle:** In multi-pursuer games against a **faster evader** ($v_e > v_p$), $2\arcsin(v_p/v_e)$ is the **occupied (blocked/capture) angle** $\alpha_i$ subtended by pursuer $P_i$'s Apollonius circle as seen from the evader $E$, **not** the escape angle (Fang et al., 2022, DOI: `10.1109/TCYB.2019.2958548`; Ramana & Kothari, 2017, DOI: `10.2514/1.G000584`). The **open escape angle** left by a single pursuer is $2\pi - 2\arcsin(v_p/v_e)$, and for $N$ pursuers with disjoint sectors it is $\theta_{\text{esc}} = 2\pi - \sum_{i=1}^N \alpha_i$.
    2. **Direction of Speed Ratio $\mu$:** The tangent construction from $E$ to $P_i$'s Apollonius circle **only exists when $v_p < v_e$** (so $\mu_{\text{pe}} = v_p/v_e < 1$, and the Apollonius circle encloses $P_i$ while $E$ lies outside). If instead $\mu_{\text{ep}} = v_e/v_p < 1$ (faster pursuer), $E$ lies **inside** the Apollonius circle, tangents from $E$ do not exist, the evader has **zero** escape angle in an unbounded plane, and $2\arcsin(v_e/v_p)$ is instead the angle subtended at the **pursuer** $P_i$ (Ramana & Kothari, 2017, DOI: `10.2514/1.G000584`; Pachter et al., 2019, DOI: `10.2514/1.I010739`).
    3. **Half-Angle vs. Full Angle:** $\arcsin(v_p/v_e)$ is the **half-angle** between the line-of-sight $EP_i$ and one tangent ray; $2\arcsin(v_p/v_e)$ is the **full subtended angle** between both tangents (Fang et al., 2022, DOI: `10.1109/TCYB.2019.2958548`).
- **`[ESTABLISHED]` Cooperative Target-Enclosing & Bio-Inspired Group Chasing:** Cyclic pursuit (agent $i$ tracks $i-1 \bmod N$ in azimuth while regulating radial distance $D$) achieves provably stable uniform encirclement at spacing $2\pi/N$ (Kim et al., 2010, DOI: `10.1080/00207179.2010.504784`; Kwak et al., 2024, DOI: `10.3390/act13120495`). In bio-inspired group chasing, Janosov et al. (2017, DOI: `10.1088/1367-2630/aa69e7`) showed that swarming chasers with interaction/prediction rules can capture faster prey without explicit Apollonius solvers.
- **`[CONTESTED]` Scalability of Exact Geometric Encirclement in Cluttered/3D Environments:** Exact Apollonius occupied-angle guarantees assume obstacle-free 2D/3D Euclidean motion and instantaneous heading changes; under nonholonomic curvature limits, obstacles, or partial observability, encirclement requires hybrid potential-field or RL controllers whose global capture guarantees are generally local or empirical rather than exact (Li et al., 2022, DOI: `10.3390/app12062876`).

---

## 3) Equations

### 3.1 Isaacs Differential Games (1965)

**Homicidal Chauffeur (Planar Relative Kinematics, Isaacs, 1965):**
$$\dot{x}_r = -\frac{v_p}{R} y_r \phi + v_e \sin\theta, \qquad \dot{y}_r = \frac{v_p}{R} x_r \phi - v_p + v_e \cos\theta$$
- $(x_r, y_r)$: evader position in pursuer-centered body frame ($\text{m}$).
- $v_p, v_e$: constant pursuer and evader speeds ($\text{m/s}$), with dimensionless speed ratio $\gamma = v_e / v_p < 1$.
- $R$: pursuer minimum turning radius ($\text{m}$); $\phi \in [-1, 1]$: normalized steering control (dimensionless).
- $\theta \in (-\pi, \pi]$: evader heading relative to pursuer's forward axis ($\text{rad}$); capture occurs when $\sqrt{x_r^2 + y_r^2} \le \ell$ ($\text{m}$).

**Isotropic Rocket (2D Viscous Medium, Isaacs, 1965):**
$$\dot{x} = u, \qquad \dot{y} = v, \qquad \dot{u} = -k u + a_x, \qquad \dot{v} = -k v + a_y, \qquad a_x^2 + a_y^2 \le \Gamma^2$$
- $(x, y)$: pursuer position ($\text{m}$); $(u, v)$: velocity ($\text{m/s}$).
- $k > 0$: linear viscous drag coefficient ($\text{s}^{-1}$).
- $(a_x, a_y)$: isotropic thrust acceleration ($\text{m/s}^2$) bounded by $\Gamma$ ($\text{m/s}^2$).

### 3.2 Apollonius Circle & Occupied Angle Geometry

For pursuer $P_i$ at $\mathbf{x}_{P,i} \in \mathbb{R}^2$ (speed $v_p$) and evader $E$ at $\mathbf{x}_E \in \mathbb{R}^2$ (speed $v_e$), with separation $d_i = \|\mathbf{x}_{P,i} - \mathbf{x}_E\|_2$ ($\text{m}$), the equal-time locus satisfies $\|\mathbf{z} - \mathbf{x}_E\|_2 / \|\mathbf{z} - \mathbf{x}_{P,i}\|_2 = v_e / v_p$ (Isaacs, 1965; Fang et al., 2022, DOI: `10.1109/TCYB.2019.2958548`).

**Regime A — Faster Evader ($v_e > v_p$, $\mu_{\text{pe}} = v_p / v_e < 1$):**
The Apollonius circle encloses $P_i$:
$$\mathbf{c}_i = \frac{\mathbf{x}_{P,i} - \mu_{\text{pe}}^2 \mathbf{x}_E}{1 - \mu_{\text{pe}}^2}, \qquad r_i = \frac{\mu_{\text{pe}}}{1 - \mu_{\text{pe}}^2} d_i$$
Since $\|\mathbf{c}_i - \mathbf{x}_E\|_2 = \frac{d_i}{1 - \mu_{\text{pe}}^2} > r_i$, two tangents from $E$ to the circle exist. The half-angle is $\arcsin(r_i / \|\mathbf{c}_i - \mathbf{x}_E\|_2) = \arcsin(\mu_{\text{pe}})$, giving the **full occupied angle** at $E$:
$$\alpha_i = 2\arcsin(\mu_{\text{pe}}) = 2\arcsin\!\left(\frac{v_p}{v_e}\right) \quad [\text{rad}]$$
Minimum pursuers for full $2\pi$ encirclement (no escape ray) (Fang et al., 2022; Ramana & Kothari, 2017):
$$N_{\min} = \left\lceil \frac{2\pi}{\alpha_i} \right\rceil = \left\lceil \frac{\pi}{\arcsin(v_p/v_e)} \right\rceil \quad [\text{agents}]$$

**Regime B — Faster Pursuer ($v_p > v_e$, $\mu_{\text{ep}} = v_e / v_p < 1$):**
The Apollonius circle encloses $E$:
$$\mathbf{c}_i = \frac{\mathbf{x}_E - \mu_{\text{ep}}^2 \mathbf{x}_{P,i}}{1 - \mu_{\text{ep}}^2}, \qquad r_i = \frac{\mu_{\text{ep}}}{1 - \mu_{\text{ep}}^2} d_i$$
Here $E$ is strictly inside the circle (no tangents from $E$), while tangents from $P_i$ subtend $2\arcsin(v_e/v_p)$ at $P_i$ (Pachter et al., 2019, DOI: `10.2514/1.I010739`).

### 3.3 Voronoi Area-Minimization Pursuit (Huang et al., 2011; Zhou et al., 2016)

Let $V_E(\mathbf{x}_P, \mathbf{x}_E) \subset \Omega$ be the evader's Voronoi cell in bounded convex domain $\Omega \subset \mathbb{R}^2$, and $A_E = \text{Area}(V_E)$ ($\text{m}^2$). Using Reynolds' transport theorem on the shared Voronoi boundary $\mathcal{B}_i = V_E \cap V_{P,i}$ with outward unit normal $\mathbf{n}_i$ (pointing from $V_E$ into $V_{P,i}$):
$$\frac{\partial A_E}{\partial \mathbf{x}_{P,i}} = \int_{\mathcal{B}_i} \frac{\mathbf{z} - \mathbf{x}_{P,i}}{\|\mathbf{x}_E - \mathbf{x}_{P,i}\|_2} \, ds \quad [\text{m}]$$
The decentralized pursuer velocity $\mathbf{u}_{P,i} \in \mathbb{R}^2$ ($\text{m/s}$) with speed bound $v_p$ aligns with the steepest descent of $A_E$ (Huang et al., 2011; Zhou et al., 2016):
$$\mathbf{u}_{P,i}^* = -v_p \frac{\left(\frac{\partial A_E}{\partial \mathbf{x}_{P,i}}\right)^\top}{\left\|\frac{\partial A_E}{\partial \mathbf{x}_{P,i}}\right\|_2}$$
*(Note: When $\mathcal{B}_i = \emptyset$, pursuer $i$ moves directly toward $\mathbf{x}_E$ or its nearest active boundary.)*

### 3.4 Cyclic-Pursuit Target-Enclosing Control (Kim et al., 2010)

In target-centered polar coordinates $(d_i, \theta_i)$ for agent $i \in \{1, \dots, N\}$ with desired radius $D$ ($\text{m}$) and angular spacing $\Delta\theta = 2\pi / N$ ($\text{rad}$), the reference path errors driving local loop-shaping controllers $K(s)$ are (Kim et al., 2010, DOI: `10.1080/00207179.2010.504784`):
$$e_{d,i}(t) = D - d_i(t) \quad [\text{m}], \qquad e_{\theta,i}(t) = \big(\theta_{i-1}(t) - \theta_i(t)\big) - \frac{2\pi}{N} \quad [\text{rad}]$$
(with $\theta_0 \equiv \theta_N + 2\pi$ modulo $2\pi$).

---

## 4) Algorithm Pseudocode

### Algorithm 1: Hybrid Apollonius-Voronoi Cooperative Pursuit & Encirclement

```text
Inputs:
  Pursuer positions x_P[1..N], max speed v_p
  Evader position x_E, max speed v_e (or bound v_e_max)
  Bounded convex domain Omega (optional; if unbounded and v_e > v_p, use Apollonius)
  Capture radius r_cap

Loop at each simulation step dt:
  If v_p < v_e:   // Faster evader -> Apollonius occupied-angle encirclement (Fang et al., 2022)
    mu_pe <- v_p / v_e
    alpha <- 2 * arcsin(mu_pe)
    Sort pursuers by bearing phi_i = atan2(x_P[i].y - x_E.y, x_P[i].x - x_E.x)
    For each pursuer i (with neighbors i-1, i+1 in cyclic bearing order):
      Compute angular gaps:
        gap_fwd <- wrap_2pi(phi_{i+1} - phi_i)
        gap_bwd <- wrap_2pi(phi_i - phi_{i-1})
      If sum of occupied arcs covers 2*pi (max gap <= alpha):
        // Encirclement achieved -> shrink radius by moving along line-of-sight to E
        u_P[i] <- v_p * normalize(x_E - x_P[i])
      Else:
        // Balance angular gaps to close largest escape sector + advance radially
        omega_tan <- k_ang * (gap_fwd - gap_bwd)
        u_P[i] <- v_p * normalize(normalize(x_E - x_P[i]) + omega_tan * perp(x_E - x_P[i]))

  Else:           // Equal or faster pursuer (v_p >= v_e) -> Voronoi area minimization (Zhou et al., 2016)
    Compute Voronoi partition {V_E, V_P[1..N]} of Omega for {x_E, x_P[1..N]}
    For each pursuer i:
      If shared boundary B_i = V_E intersect V_P[i] is non-empty:
        grad_A <- integral over B_i of (z - x_P[i]) / norm(x_E - x_P[i]) ds
        u_P[i] <- -v_p * normalize(grad_A)
      Else:
        u_P[i] <- v_p * normalize(x_E - x_P[i])

  Update x_P[i] <- x_P[i] + u_P[i] * dt
  If min_i norm(x_P[i] - x_E) <= r_cap:
    Return CAPTURED
```

---

## 5) Known Limitations & Failure Modes

1. **Speed-Ratio Threshold Failure ($N < N_{\min}$):** When $v_e > v_p$ and $N < \lceil \pi / \arcsin(v_p/v_e) \rceil$, a non-empty escape sector always exists; an optimal evader can permanently evade capture in an unbounded plane (Fang et al., 2022, DOI: `10.1109/TCYB.2019.2958548`; Ramana & Kothari, 2017, DOI: `10.2514/1.G000584`).
2. **Non-Convex / Cluttered Domains:** Voronoi area-minimization guarantees assume convex domains $\Omega$; non-convex obstacles can trap pursuers in local minima where $\partial A_E / \partial \mathbf{x}_{P,i} \to \mathbf{0}$ without capture (Zhou et al., 2016, DOI: `10.1016/j.automatica.2016.05.007`).
3. **Nonholonomic & Inertial Lag:** Standard Apollonius circles assume first-order holonomic kinematics (instantaneous velocity direction). Under Dubins turning constraints (Homicidal Chauffeur) or second-order drag/thrust (Isotropic Rocket), actual reachable sets shrink and capture requires larger margins or dynamic Voronoi/HJI corrections (Isaacs, 1965; Li et al., 2022, DOI: `10.3390/app12062876`).
4. **Sensing & Communication Delays:** Decentralized Voronoi and cyclic-pursuit laws require accurate relative positions (and often $v_e$); latency or sensor noise can cause chattering near Voronoi cell boundaries or formation instability (Kim et al., 2010; Bakolas & Tsiotras, 2012).

---

## 6) Parameter Ranges from Literature

| Parameter | Symbol | Typical Range / Value | Context & Source |
| :--- | :--- | :--- | :--- |
| Speed ratio (faster evader) | $\mu_{\text{pe}} = v_p / v_e$ | $0.25 \text{ to } 0.95$ (e.g., $0.5 \Rightarrow \alpha = 60^\circ, N_{\min}=6$) | Multi-pursuer Apollonius encirclement (Fang et al., 2022, DOI: `10.1109/TCYB.2019.2958548`) |
| Speed ratio (faster/equal pursuer) | $\mu_{\text{ep}} = v_e / v_p$ | $0.3 \text{ to } 1.0$ | Voronoi pursuit & Homicidal Chauffeur (Zhou et al., 2016, DOI: `10.1016/j.automatica.2016.05.007`; Isaacs, 1965) |
| Pursuer team size | $N$ | $2 \text{ to } 12+$ agents | Cooperative pursuit & cyclic enclosing (Makkapati & Tsiotras, 2019; Kim et al., 2010) |
| Capture radius | $r_{\text{cap}}$ or $\ell$ | $0.05 \text{ to } 1.0\text{ m}$ (or $0$ point-capture in theory) | Planar robotics & differential games (Zhou et al., 2016; Isaacs, 1965) |
| Desired enclosing radius | $D$ | $1.0 \text{ to } 10.0\text{ m}$ | Target-enclosing cyclic pursuit (Kim et al., 2010; Li et al., 2022, DOI: `10.3390/app12062876`) |
| Viscous drag (Isotropic Rocket) | $k$ | $0.1 \text{ to } 2.0\text{ s}^{-1}$ `[UNVERIFIED — normalized dimensionless units common]` | Isotropic rocket benchmark (Isaacs, 1965) |

---

## 7) Implementation Notes for a 2D/3D Simulator

- **2D vs. 3D Generalization:** In 3D ($\mathbb{R}^3$), the equal-time Apollonius locus becomes an **Apollonius sphere** with the exact same center $\mathbf{c}_i$ and radius $r_i$ formulas; the occupied region becomes a **spherical cone** of half-angle $\arcsin(v_p/v_e)$ and solid angle $\Omega_i = 2\pi(1 - \sqrt{1 - (v_p/v_e)^2})$ `[UNVERIFIED — geometric extension of 2D tangent cone]`. Covering $4\pi\text{ sr}$ requires $N_{\min} > 4\pi / \Omega_i$ pursuers (with sphere-packing overhead).
- **Numerical Stability:** Guard $\mu \to 1^-$ in $1 - \mu^2$ denominators (clamp $\mu \le 1 - 10^{-6}$ or switch to half-plane bisector when $|v_p - v_e| < 10^{-6}$). For Voronoi area gradients, clip the cell against $\Omega$ using Sutherland-Hodgman polygon clipping and evaluate $\int_{\mathcal{B}_i}$ analytically along each straight Voronoi edge segment (no grid discretization needed).
- **Nonholonomic Agents:** Wrap the desired velocity $\mathbf{u}_{P,i}^*$ into heading-rate commands $\dot{\psi}_i = \text{clip}(k_\psi \text{wrap}(\angle \mathbf{u}_{P,i}^* - \psi_i), -\omega_{\max}, \omega_{\max})$ with $\omega_{\max} = v_p / R_{\min}$.

---

## 8) Reading List

1. **Isaacs, R. (1965).** *Differential Games: A Mathematical Theory with Applications to Warfare and Pursuit, Control and Optimization*. John Wiley & Sons. (Foundational text: Homicidal Chauffeur, Isotropic Rocket, HJI equations).
2. **Huang, H., Zhang, W., Ding, J., Stipanović, D. M., & Tomlin, C. J. (2011).** Guaranteed decentralized pursuit-evasion in the plane with multiple pursuers. *50th IEEE CDC-ECC*. DOI: `10.1109/CDC.2011.6161237`.
3. **Zhou, Z., Zhang, W., Ding, J., Huang, H., Stipanović, D. M., & Tomlin, C. J. (2016).** Cooperative pursuit with Voronoi partitions. *Automatica*, 72, 64–72. DOI: `10.1016/j.automatica.2016.05.007`.
4. **Bakolas, E., & Tsiotras, P. (2010).** The Zermelo–Voronoi Diagram: a Dynamic Partition Problem. *Automatica*, 46(12), 2059–2067. DOI: `10.1016/j.automatica.2010.09.003`.
5. **Bakolas, E., & Tsiotras, P. (2012).** Relay pursuit of a maneuvering target using dynamic Voronoi diagrams. *Automatica*, 48(9), 2213–2220. DOI: `10.1016/j.automatica.2012.06.003`.
6. **Makkapati, V. R., & Tsiotras, P. (2019).** Optimal Evading Strategies and Task Allocation in Multi-player Pursuit–Evasion Problems. *Dynamic Games and Applications*. DOI: `10.1007/s13235-019-00319-x`.
7. **Pachter, M., Von Moll, A., Garcia, E., Casbeer, D. W., & Milutinović, D. (2019).** Cooperative Pursuit by Multiple Pursuers of a Single Evader. *Journal of Aerospace Information Systems*. DOI: `10.2514/1.I010739`.
8. **Garcia, E., Casbeer, D. W., Von Moll, A., & Pachter, M. (2020).** Multiple Pursuer Multiple Evader Differential Games. *IEEE Transactions on Automatic Control*. DOI: `10.1109/TAC.2020.3003840`.
9. **Fang, X., Wang, C., Xie, L., & Chen, J. (2022).** Cooperative Pursuit With Multi-Pursuer and One Faster Free-Moving Evader. *IEEE Transactions on Cybernetics*, 52(3), 1405–1414. DOI: `10.1109/TCYB.2019.2958548`.
10. **Ramana, M. V., & Kothari, M. (2017).** Pursuit Strategy to Capture High-Speed Evaders Using Multiple Pursuers. *Journal of Guidance, Control, and Dynamics*. DOI: `10.2514/1.G000584`.
11. **Janosov, M., Virágh, C., Vásárhelyi, G., & Vicsek, T. (2017).** Group chasing tactics: how to catch a faster prey? *New Journal of Physics*, 19, 053003. DOI: `10.1088/1367-2630/aa69e7`.
12. **Kim, T.-H., Hara, S., & Hori, Y. (2010).** Cooperative control of multi-agent dynamical systems in target-enclosing operations using cyclic pursuit strategy. *International Journal of Control*, 83(10), 2040–2052. DOI: `10.1080/00207179.2010.504784`.
13. **Li, X., Liu, X., Wang, G., Han, S., Shi, C., & Che, H. (2022).** Cooperative Target Enclosing and Tracking Control with Obstacles Avoidance for Multiple Nonholonomic Mobile Robots. *Applied Sciences*, 12(6), 2876. DOI: `10.3390/app12062876`.
