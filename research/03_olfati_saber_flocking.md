# Olfati-Saber Flocking (2006) and Follow-Up Literature

## 1) Summary

Reza Olfati-Saber’s 2006 *IEEE Transactions on Automatic Control* paper established a rigorous control-theoretic framework for distributed flocking of double-integrator agents ($\alpha$-agents) in free space and obstacle-laden environments (Olfati-Saber, 2006, *IEEE TAC*, DOI: `10.1109/TAC.2005.864190`) `[ESTABLISHED]`. To eliminate gradient singularities at zero inter-agent distance and enforce finite interaction ranges, the framework introduces the smooth $\sigma$-norm ($\|\cdot\|_\sigma$), a $C^1$ cosine bump function ($\rho_h$), and a sigmoidal action function ($\phi_\alpha$) integrated into a bounded, pairwise potential ($\psi_\alpha$). Three progressive protocols—Algorithm 1 (free-space flocking), Algorithm 2 (navigation via virtual $\gamma$-agent), and Algorithm 3 (obstacle avoidance via projected $\beta$-agents)—yield velocity consensus, collision avoidance, and $\alpha$-lattice or quasi-$\alpha$-lattice formation under Lyapunov/LaSalle stability proofs. However, Algorithm 1 exhibits regular fragmentation without navigational feedback, and practical 2D/3D robotic deployments face lattice local minima, $\beta$-agent boundary deadlocks, switching-topology non-smoothness, and double-integrator actuator saturation, motivating connectivity-preserving and hardware-validated extensions (Zavlanos et al., 2007, *IEEE CDC*, DOI: `10.1109/CDC.2007.4434530`; Vásárhelyi et al., 2018, *Science Robotics*, DOI: `10.1126/scirobotics.aat3536`).

---

## 2) Key Findings

- **Three-Species Agent Architecture** `[ESTABLISHED]`:
  - **$\alpha$-agents**: Physical mobile agents with double-integrator dynamics ($\dot{q}_i = p_i$, $\dot{p}_i = u_i$) that self-organize into geometric lattices (Olfati-Saber, 2006, *IEEE TAC*, DOI: `10.1109/TAC.2005.864190`).
  - **$\beta$-agents**: Virtual obstacle agents instantiated on obstacle boundaries via orthogonal or radial projection of an $\alpha$-agent's state, generating purely local repulsive and velocity-damping forces (Olfati-Saber, 2006, *IEEE TAC*, DOI: `10.1109/TAC.2005.864190`).
  - **$\gamma$-agents**: Virtual navigational leader/target agents $(q_r, p_r)$ providing a group objective to prevent flock fragmentation (Olfati-Saber, 2006, *IEEE TAC*, DOI: `10.1109/TAC.2005.864190`).

- **Singularity-Free, Finite-Range Interaction Geometry** `[ESTABLISHED]`:
  - The $\sigma$-norm $\|z\|_\sigma = \frac{1}{\epsilon}(\sqrt{1 + \epsilon \|z\|^2} - 1)$ is differentiable everywhere—including at $z = 0$—unlike the Euclidean norm $\|z\|$, preventing division-by-zero in gradient-based control (Olfati-Saber, 2006, *IEEE TAC*, DOI: `10.1109/TAC.2005.864190`).
  - Combining the bump function $\rho_h(z)$ with the action function $\phi_\alpha(z)$ produces a smooth pairwise potential $\psi_\alpha(z)$ that vanishes identically for $\|q_j - q_i\|_\sigma \ge r_\alpha$, ensuring $O(k)$ per-agent scalability (Olfati-Saber, 2006, *IEEE TAC*, DOI: `10.1109/TAC.2005.864190`).

- **Stability Proofs and Lattice Formation** `[ESTABLISHED]`:
  - **Theorem 1 (Algorithm 1)**: Under the assumption that the initial Hamiltonian $H(q, p)$ lies in a sublevel set $\Omega_c$ guaranteeing persistent connectivity, all agents asymptotically match velocities, avoid collisions, and converge to a local minimum of the collective potential $V(q)$ (an $\alpha$-lattice or quasi-$\alpha$-lattice) via LaSalle’s Invariance Principle (Olfati-Saber, 2006, *IEEE TAC*, DOI: `10.1109/TAC.2005.864190`).
  - **Theorem 2 (Algorithm 2)**: Adding $\gamma$-agent navigational feedback ($u_i^\gamma$) eliminates the need for initial connectivity assumptions when all agents sense the $\gamma$-agent, guaranteeing cohesion, velocity matching, and collision avoidance for generic initial states (Olfati-Saber, 2006, *IEEE TAC*, DOI: `10.1109/TAC.2005.864190`).
  - **Theorem 3 (Algorithm 3 & Quasi-Lattice Geometry)**: Extending the Hamiltonian with $\beta$-agent obstacle potentials guarantees collision-free navigation around convex/smooth obstacles and convergence toward $\delta$-lattices / quasi-$\alpha$-lattices in $m \in \{1, 2, 3\}$ dimensions (Olfati-Saber, 2006, *IEEE TAC*, DOI: `10.1109/TAC.2005.864190`).

- **Fragmentation vs. Connectivity Preservation** `[ESTABLISHED]`:
  - Without navigational feedback, Algorithm 1 generically undergoes **regular fragmentation** into disconnected sub-flocks when initial agents are dispersed or kinetic energy exceeds local potential wells (Olfati-Saber, 2006, *IEEE TAC*, DOI: `10.1109/TAC.2005.864190`).
  - Follow-up works addressed this without requiring a global $\gamma$-agent by using unbounded barrier potentials at the sensing boundary $r$ to preserve initial graph connectivity (Zavlanos et al., 2007, *IEEE CDC*, DOI: `10.1109/CDC.2007.4434530`; Su et al., 2009, *IEEE TAC*, DOI: `10.1109/TAC.2008.2010897`).

- **Sim-to-Real Gap in Aerial and Ground Swarms** `[ESTABLISHED]`:
  - Real-world autonomous drone flocks require modifying Olfati-Saber's idealized double-integrator law with bounded actuator saturation, communication delay compensation, and evolutionary parameter tuning to prevent oscillations and collisions in confined spaces (Virágh et al., 2014, *Bioinspiration & Biomimetics*, DOI: `10.1088/1748-3182/9/2/025012`; Vásárhelyi et al., 2018, *Science Robotics*, DOI: `10.1126/scirobotics.aat3536`).

---

## 3) Equations

All equations below are from Olfati-Saber (2006, *IEEE TAC*, DOI: `10.1109/TAC.2005.864190`) unless otherwise cited.

### 3.1 Agent Dynamics
Each $\alpha$-agent $i \in \{1, \dots, N\}$ in $\mathbb{R}^m$ ($m \in \{2, 3\}$) obeys double-integrator dynamics:
$$\dot{q}_i = p_i, \qquad \dot{p}_i = u_i$$
- $q_i \in \mathbb{R}^m$: position vector $[\text{m}]$.
- $p_i \in \mathbb{R}^m$: velocity vector $[\text{m/s}]$.
- $u_i \in \mathbb{R}^m$: control acceleration input $[\text{m/s}^2]$.

### 3.2 $\sigma$-Norm and Gradient Vector
$$\|z\|_\sigma = \frac{1}{\epsilon} \left( \sqrt{1 + \epsilon \|z\|^2} - 1 \right), \qquad \sigma_\epsilon(z) = \nabla \|z\|_\sigma = \frac{z}{\sqrt{1 + \epsilon \|z\|^2}}$$
- $\epsilon > 0$: $\sigma$-norm smoothing parameter (dimensionless if $z$ is normalized, or $[\text{m}^{-2}]$; note $\lim_{\epsilon \to 0^+} \|z\|_\sigma$ does not equal $\|z\|$, rather $\|z\|_\sigma \approx \frac{1}{2}\|z\|^2$ for small $\|z\|$ and $\frac{1}{\sqrt{\epsilon}}\|z\|$ for large $\|z\|$).
- $\mathbf{n}_{ij} = \sigma_\epsilon(q_j - q_i) = \frac{q_j - q_i}{\sqrt{1 + \epsilon \|q_j - q_i\|^2}}$: smoothed direction vector from $i$ to $j$ satisfying $\|\mathbf{n}_{ij}\| < 1/\sqrt{\epsilon}$ (unit-bounded when $\epsilon$ is factored, dimensionless).
- Interaction radii in $\sigma$-norm: $r_\alpha = \|r\|_\sigma$, $d_\alpha = \|d\|_\sigma$, $r_\beta = \|r'\|_\sigma$, $d_\beta = \|d'\|_\sigma$, where $r, d, r', d'$ are Euclidean radii $[\text{m}]$.

### 3.3 Bump Function and Spatial Adjacency Matrix
$$\rho_h(z) = \begin{cases} 1, & z \in [0, h) \\ \frac{1}{2} \left[ 1 + \cos\left( \pi \frac{z - h}{1 - h} \right) \right], & z \in [h, 1] \\ 0, & \text{otherwise} \end{cases}$$
- $h \in (0, 1)$: bump transition threshold (dimensionless).
- $\alpha$-agent adjacency weight: $a_{ij}(q) = \rho_h\left(\frac{\|q_j - q_i\|_\sigma}{r_\alpha}\right) \in [0, 1]$, with $a_{ii}(q) = 0$.
- Neighbor set: $\mathcal{N}_i^\alpha = \{ j \neq i : \|q_j - q_i\| < r \}$.

### 3.4 Action Function $\phi_\alpha(z)$ and Pairwise Potential $\psi_\alpha(z)$
$$\phi_\alpha(z) = \rho_h\left(\frac{z}{r_\alpha}\right) \phi(z - d_\alpha)$$
$$\phi(z) = \frac{1}{2} \left[ (a + b) \sigma_1(z + c) + (a - b) \right], \qquad \sigma_1(z) = \frac{z}{\sqrt{1 + z^2}}, \qquad c = \frac{|a - b|}{\sqrt{4ab}}$$
$$\psi_\alpha(z) = \int_{d_\alpha}^{z} \phi_\alpha(s)\, ds$$
- $0 < a \le b$: attraction/repulsion gain parameters; $c$ ensures $\phi(0) = 0$, so $\phi_\alpha(d_\alpha) = 0$ and $\psi_\alpha(z)$ attains its global minimum $0$ at $z = d_\alpha$.

### 3.5 Control Protocols (Algorithms 1, 2, 3)
**Algorithm 1** (Free-space flocking):
$$u_i = u_i^\alpha = c_1^\alpha \sum_{j \in \mathcal{N}_i^\alpha} \phi_\alpha(\|q_j - q_i\|_\sigma)\,\mathbf{n}_{ij} + c_2^\alpha \sum_{j \in \mathcal{N}_i^\alpha} a_{ij}(q)(p_j - p_i)$$

**Algorithm 2** (Flocking with $\gamma$-agent navigation):
$$u_i = u_i^\alpha + u_i^\gamma, \qquad u_i^\gamma = -c_1^\gamma \sigma_1(q_i - q_r) - c_2^\gamma (p_i - p_r)$$
*(or with indicator $b_i(q) \in \{0, 1\}$ / linear position term $-c_1^\gamma (q_i - q_r) - c_2^\gamma (p_i - p_r)$ depending on bounded vs. unbounded navigation potential; Olfati-Saber, 2006, *IEEE TAC*, DOI: `10.1109/TAC.2005.864190`)*.

**Algorithm 3** (Flocking with $\beta$-agent obstacle avoidance):
$$u_i = u_i^\alpha + u_i^\beta + u_i^\gamma$$
$$u_i^\beta = c_1^\beta \sum_{k \in \mathcal{N}_i^\beta} \phi_\beta(\|\hat{q}_{i,k} - q_i\|_\sigma)\,\hat{\mathbf{n}}_{i,k} + c_2^\beta \sum_{k \in \mathcal{N}_i^\beta} b_{i,k}(q)(\hat{p}_{i,k} - p_i)$$
- $\phi_\beta(z) = \rho_h(z / d_\beta)\big(\sigma_1(z - d_\beta) - 1\big) \le 0$ (purely repulsive for $z < d_\beta$, vanishing for $z \ge d_\beta$); $b_{i,k}(q) = \rho_h(\|\hat{q}_{i,k} - q_i\|_\sigma / d_\beta)$.
- $c_1^\alpha, c_2^\alpha, c_1^\beta, c_2^\beta, c_1^\gamma, c_2^\gamma > 0$: scalar control gains ($[\text{s}^{-2}]$ or $[\text{m/s}^2]$ for position terms, $[\text{s}^{-1}]$ for velocity damping terms).

### 3.6 $\beta$-Agent Kinematic Projections
- **Hyperplane obstacle** (normal $a_k$, $\|a_k\|=1$, point $y_k$, projection $P_k = I - a_k a_k^T$):
  $$\hat{q}_{i,k} = P_k q_i + (I - P_k) y_k, \qquad \hat{p}_{i,k} = P_k p_i$$
- **Spherical obstacle** (center $c_k$, radius $R_k$, $\mu = R_k / \|q_i - c_k\|$, surface normal $a_{ik} = (q_i - c_k)/\|q_i - c_k\|$, $P_k = I - a_{ik} a_{ik}^T$):
  $$\hat{q}_{i,k} = \mu q_i + (1 - \mu) c_k = c_k + R_k \frac{q_i - c_k}{\|q_i - c_k\|}, \qquad \hat{p}_{i,k} = \mu P_k p_i$$

### 3.7 Collective Hamiltonian (Lyapunov Candidate)
$$H(q, p) = V(q) + \frac{1}{2} \sum_{i=1}^{N} \|p_i - p_r\|^2, \qquad V(q) = \frac{1}{2} \sum_{i=1}^{N} \sum_{j \neq i} \psi_\alpha(\|q_j - q_i\|_\sigma) + \sum_{i=1}^{N} V_\gamma(q_i - q_r) + \sum_{i=1}^{N} \sum_{k \in \mathcal{O}} \psi_\beta(\|\hat{q}_{i,k} - q_i\|_\sigma)$$
Under Algorithms 1–3, $\dot{H}(q,p) \le 0$ along trajectories (with velocity consensus $L_\alpha(q)$ and $\beta$-damping dissipating energy; Olfati-Saber, 2006, *IEEE TAC*, DOI: `10.1109/TAC.2005.864190`).

---

## 4) Algorithm Pseudocode

Below is the unified discrete-time implementation structure for Algorithms 1, 2, and 3 (Olfati-Saber, 2006, *IEEE TAC*, DOI: `10.1109/TAC.2005.864190`).

```text
ALGORITHM: Olfati-Saber Flocking (Modes: ALG_1, ALG_2, ALG_3)
INPUT:
  States {(q_i, p_i)}_{i=1..N}, target (q_r, p_r), obstacles {O_k},
  Params: d, r, d_prime, r_prime, eps, h, a, b, gains (c1_a, c2_a, c1_b, c2_b, c1_g, c2_g)

PRECOMPUTE:
  r_alpha = sigma_norm(r, eps)
  d_alpha = sigma_norm(d, eps)
  d_beta  = sigma_norm(d_prime, eps)
  c       = abs(a - b) / sqrt(4 * a * b)

FOR each agent i = 1..N (can execute in parallel):
  u_alpha = zeros(m)
  u_beta  = zeros(m)
  u_gamma = zeros(m)

  // 1. Alpha-agent interactions (Algorithms 1, 2, 3)
  FOR each agent j != i:
    dq = q_j - q_i
    IF norm(dq) < r:
      z_ij = sigma_norm(dq, eps)
      n_ij = dq / sqrt(1 + eps * dot(dq, dq))
      a_ij = rho_h(z_ij / r_alpha, h)
      phi_a = a_ij * 0.5 * ((a + b) * sigma_1(z_ij - d_alpha + c) + (a - b))
      u_alpha += c1_a * phi_a * n_ij + c2_a * a_ij * (p_j - p_i)

  // 2. Gamma-agent navigation (Algorithms 2, 3)
  IF mode IN {ALG_2, ALG_3}:
    u_gamma = -c1_g * sigma_1_vec(q_i - q_r) - c2_g * (p_i - p_r)

  // 3. Beta-agent obstacle avoidance (Algorithm 3)
  IF mode == ALG_3:
    FOR each obstacle O_k within sensing range r_prime:
      (q_ik, p_ik) = project_onto_obstacle(q_i, p_i, O_k)
      dq_ik = q_ik - q_i
      IF norm(dq_ik) < r_prime:
        z_ik = sigma_norm(dq_ik, eps)
        n_ik = dq_ik / sqrt(1 + eps * dot(dq_ik, dq_ik))
        b_ik = rho_h(z_ik / d_beta, h)
        phi_b = b_ik * (sigma_1(z_ik - d_beta) - 1.0)
        u_beta += c1_b * phi_b * n_ik + c2_b * b_ik * (p_ik - p_i)

  // 4. Total control and integration
  u_i = u_alpha + u_beta + u_gamma
  // Optional hardware guard: u_i = saturate(u_i, u_max)
  p_i_next = p_i + dt * u_i
  q_i_next = q_i + dt * p_i_next   // Semi-implicit (symplectic) Euler
```

---

## 5) Known Limitations and Failure Modes

1. **Regular Fragmentation in Algorithm 1** `[ESTABLISHED]`:
   - Without $\gamma$-agent navigational feedback, Algorithm 1 generically splits into multiple disconnected sub-flocks if initial inter-agent distances exceed $r$ or initial kinetic energy overcomes the finite well depth of $\psi_\alpha$ (Olfati-Saber, 2006, *IEEE TAC*, DOI: `10.1109/TAC.2005.864190`).
   - *Mitigation*: Use Algorithm 2/3 with a virtual leader, or replace $\psi_\alpha$ with an unbounded connectivity-preserving potential as $\|q_j - q_i\| \to r^-$ (Zavlanos et al., 2007, *IEEE CDC*, DOI: `10.1109/CDC.2007.4434530`; Su et al., 2009, *IEEE TAC*, DOI: `10.1109/TAC.2008.2010897`).

2. **Lattice Defects and Local Minima** `[ESTABLISHED]`:
   - The collective potential $V(q)$ is non-convex with many local minima; flocks frequently converge to deformed **quasi-$\alpha$-lattices** or metastable states with topological defects (e.g., 5- or 7-neighbor defects in 2D) rather than a globally optimal $\alpha$-lattice (Olfati-Saber, 2006, *IEEE TAC*, DOI: `10.1109/TAC.2005.864190`).
   - Near obstacles, $\gamma$-attraction and $\beta$-repulsion can cancel exactly, trapping agents in deadlock equilibria (Vásárhelyi et al., 2018, *Science Robotics*, DOI: `10.1126/scirobotics.aat3536`).

3. **$\beta$-Agent Boundary and Non-Convex Obstacle Issues** `[ESTABLISHED]`:
   - Exact $\beta$-agent projections are only closed-form and smooth for simple convex primitives (hyperplanes, spheres). Near corners, edges of polyhedra, or non-convex obstacles, the closest-point projection $( \hat{q}_{i,k}, \hat{p}_{i,k} )$ becomes non-unique or discontinuous, causing chattering, wall-pinning, or boundary seepage (Olfati-Saber, 2006, *IEEE TAC*, DOI: `10.1109/TAC.2005.864190`; Vásárhelyi et al., 2018, *Science Robotics*, DOI: `10.1126/scirobotics.aat3536`).
   - In narrow corridors, opposing $\beta$-agent fields compress the flock below $d$, potentially inducing inter-agent collisions if $c_1^\beta \gg c_1^\alpha$.

4. **Non-Smooth vs. Smooth Potentials & Switching Topologies** `[ESTABLISHED]`:
   - While $\rho_h$ makes $a_{ij}(q)$ and $\phi_\alpha$ $C^1$-smooth across the boundary $r$, many implementations use hard indicator neighborhoods or non-smooth Euclidean potentials (Tanner et al., 2007, *IEEE TAC*, DOI: `10.1109/TAC.2007.895948`). Switching topologies in non-smooth variants require Filippov differential inclusions and nonsmooth LaSalle analysis; in discrete-time simulation, hard cutoffs cause velocity jitter.

5. **Double-Integrator Input Saturation** `[ESTABLISHED]`:
   - Olfati-Saber (2006) assumes unbounded $u_i \in \mathbb{R}^m$. Under physical actuator limits $\|u_i\| \le u_{\max}$, the Hamiltonian dissipation proof ($\dot{H} \le 0$) breaks down: agents approaching at high relative speed may lack sufficient braking authority to avoid collisions, or cohesive forces may saturate while leading agents pull away (Ren, 2008, *IEEE TAC*, DOI: `10.1109/TAC.2008.924162`; Abdessameud & Tayebi, 2010, *Systems & Control Letters*, DOI: `10.1016/j.sysconle.2010.06.019`).

---

## 6) Parameter Ranges from Literature

| Parameter | Symbol | Benchmark / Literature Value | Role / Notes | Source |
| :--- | :---: | :--- | :--- | :--- |
| Desired spacing | $d$ | $7.0\text{ m}$ (or $5$–$10\text{ m}$ in UAVs) | Equilibrium $\alpha$-lattice edge length | Olfati-Saber (2006, *IEEE TAC*, DOI: `10.1109/TAC.2005.864190`); Virágh et al. (2014, DOI: `10.1088/1748-3182/9/2/025012`) |
| Interaction radius | $r$ | $1.2\,d = 8.4\text{ m}$ (ratio $r/d \in [1.2, 1.5]$) | Cutoff for $\alpha$-neighbor sensing | Olfati-Saber (2006, *IEEE TAC*, DOI: `10.1109/TAC.2005.864190`) |
| Obstacle spacing | $d'$ | $0.6\,d = 4.2\text{ m}$ (typ. $0.5\,d$–$0.8\,d$) | Nominal $\alpha$-to-$\beta$ clearance | Olfati-Saber (2006, *IEEE TAC*, DOI: `10.1109/TAC.2005.864190`) `[CONTESTED: task-dependent]` |
| Obstacle sensing | $r'$ | $1.2\,d' = 5.04\text{ m}$ | Cutoff for $\beta$-agent activation | Olfati-Saber (2006, *IEEE TAC*, DOI: `10.1109/TAC.2005.864190`) |
| $\sigma$-norm smoothing | $\epsilon$ | $0.1$ (typ. $0.05$–$0.2$) | Prevents singularity at $\|z\|=0$ | Olfati-Saber (2006, *IEEE TAC*, DOI: `10.1109/TAC.2005.864190`) |
| Bump threshold | $h$ | $0.2$ (for $\alpha$), $0.9$ (for $\beta$) | Smooth cosine taper start in $[0,1]$ | Olfati-Saber (2006, *IEEE TAC*, DOI: `10.1109/TAC.2005.864190`) |
| Action gains | $a, b$ | $a = 5.0,\; b = 5.0$ ($0 < a \le b$) | Shapes $\phi(z)$ attraction/repulsion | Olfati-Saber (2006, *IEEE TAC*, DOI: `10.1109/TAC.2005.864190`) |
| Control gains | $c_1^\alpha, c_2^\alpha$ | $c_1^\alpha \in [1, 30]$, $c_2^\alpha = 2\sqrt{c_1^\alpha}$ (critical damping) | Balances potential stiffness vs. velocity consensus | Olfati-Saber (2006, *IEEE TAC*, DOI: `10.1109/TAC.2005.864190`) `[UNVERIFIED: exact critical damping heuristic]` |

---

## 7) Implementation Notes for a 2D/3D Simulator

1. **Symplectic Integration**: Use semi-implicit Euler ($p_i^{k+1} = p_i^k + \Delta t\, u_i^k$, $q_i^{k+1} = q_i^k + \Delta t\, p_i^{k+1}$) or RK4 with $\Delta t \le 0.02\text{ s}$ to preserve Hamiltonian energy behavior; explicit Euler injects artificial energy and destabilizes lattices (Olfati-Saber, 2006, *IEEE TAC*, DOI: `10.1109/TAC.2005.864190`) `[ESTABLISHED]`.
2. **Spatial Hashing / KD-Tree**: For $N > 100$ agents, avoid $O(N^2)$ pairwise checks by indexing $q_i$ in a uniform grid of cell size $r$ (2D/3D) to achieve $O(N)$ neighbor lookup.
3. **$\sigma$-Norm Consistency**: Always convert Euclidean thresholds ($r, d, r', d'$) via $r_\alpha = \|r\|_\sigma$ *before* evaluating $\rho_h(z/r_\alpha)$ and $\phi_\alpha(z - d_\alpha)$; mixing Euclidean and $\sigma$-norm distances shifts the equilibrium spacing away from $d$ (Olfati-Saber, 2006, *IEEE TAC*, DOI: `10.1109/TAC.2005.864190`).
4. **Smooth Complex Obstacles**: For arbitrary 2D/3D polygons or meshes, represent obstacles as signed distance fields (SDFs) or sample surface points as discrete $\beta$-agents with surface normals, and add a small tangential swirl or stochastic perturbation to break deadlock symmetry (Vásárhelyi et al., 2018, *Science Robotics*, DOI: `10.1126/scirobotics.aat3536`).
5. **Actuator & Speed Clamping**: Enforce $\|u_i\| \le u_{\max}$ and $\|p_i\| \le v_{\max}$, and scale $d'$ safely above the braking distance $v_{\max}^2 / (2 u_{\max})$ to prevent obstacle penetration under saturation (Abdessameud & Tayebi, 2010, *Systems & Control Letters*, DOI: `10.1016/j.sysconle.2010.06.019`; Virágh et al., 2014, *Bioinspiration & Biomimetics*, DOI: `10.1088/1748-3182/9/2/025012`).

---

## 8) Reading List

1. **Olfati-Saber, R. (2006).** "Flocking for Multi-Agent Dynamic Systems: Algorithms and Theory." *IEEE Transactions on Automatic Control*, 51(3), 401–420. DOI: [`10.1109/TAC.2005.864190`](https://doi.org/10.1109/TAC.2005.864190) — Foundational $\alpha/\beta/\gamma$-agent framework, $\sigma$-norm, Algorithms 1–3, and Lyapunov proofs.
2. **Tanner, H. G., Jadbabaie, A., & Pappas, G. J. (2007).** "Flocking in Fixed and Switching Networks." *IEEE Transactions on Automatic Control*, 52(5), 863–868. DOI: [`10.1109/TAC.2007.895948`](https://doi.org/10.1109/TAC.2007.895948) — Nonsmooth stability analysis for flocking under switching proximity graphs.
3. **Zavlanos, M. M., Jadbabaie, A., & Pappas, G. J. (2007).** "Flocking While Preserving Network Connectivity." *Proceedings of the 46th IEEE Conference on Decision and Control (CDC)*, pp. 2919–2924. DOI: [`10.1109/CDC.2007.4434530`](https://doi.org/10.1109/CDC.2007.4434530) — Potential-based connectivity preservation preventing fragmentation.
4. **Ren, W. (2008).** "On Consensus Algorithms for Double-Integrator Dynamics." *IEEE Transactions on Automatic Control*, 53(6), 1503–1509. DOI: [`10.1109/TAC.2008.924162`](https://doi.org/10.1109/TAC.2008.924162) — Consensus and velocity-matching theory for second-order agents.
5. **Su, H., Wang, X., & Lin, Z. (2009).** "Flocking of Multi-Agents With a Virtual Leader." *IEEE Transactions on Automatic Control*, 54(2), 293–307. DOI: [`10.1109/TAC.2008.2010897`](https://doi.org/10.1109/TAC.2008.2010897) — Flocking with a virtual leader under partial connectivity / informed-agent subsets.
6. **Abdessameud, A., & Tayebi, A. (2010).** "On Consensus Algorithms for Double-Integrator Dynamics Without Velocity Measurements and With Input Constraints." *Systems & Control Letters*, 59(12), 812–821. DOI: [`10.1016/j.sysconle.2010.06.019`](https://doi.org/10.1016/j.sysconle.2010.06.019) — Handling actuator input saturation in double-integrator swarms.
7. **Virágh, C., Vásárhelyi, G., Tarcai, N., Szörényi, T., Somorjai, G., Nepusz, T., & Vicsek, T. (2014).** "Flocking Algorithm for Autonomous Flying Robots." *Bioinspiration & Biomimetics*, 9(2), 025012. DOI: [`10.1088/1748-3182/9/2/025012`](https://doi.org/10.1088/1748-3182/9/2/025012) — Adapting potential/velocity-matching flocking to real quadrotors with delays and noise.
8. **Vásárhelyi, G., Virágh, C., Somorjai, G., Nepusz, T., Eiben, A. E., & Vicsek, T. (2018).** "Optimized Flocking of Autonomous Drones in Confined Environments." *Science Robotics*, 3(20), eaat3536. DOI: [`10.1126/scirobotics.aat3536`](https://doi.org/10.1126/scirobotics.aat3536) — Hardware-validated flocking of 30 autonomous drones with obstacle avoidance and evolutionary tuning.
