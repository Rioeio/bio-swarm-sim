# Stigmergy and Reaction-Diffusion Fields for Swarm Robotics Simulation

## 1) Summary

Stigmergy—indirect agent coordination through persistent environmental modifications—provides a decentralized, scalable mechanism for swarm foraging, coverage, and task allocation without global state or high-bandwidth communication (Parunak et al., 2002; Payton et al., 2001). In discrete-time swarm robotics, digital pheromones are typically implemented on spatial graphs or grids with three coupled operators: deposition (aggregation), spatial propagation (diffusion), and exponential evaporation (decay) (Parunak et al., 2002; Sauter et al., 2005). Continuous-space analogs are governed by reaction-diffusion partial differential equations (PDEs), including linear diffusion-decay-source fields, nonlinear pattern-forming Gray-Scott systems (Pearson, 1993), and Keller-Segel chemotaxis models (Keller & Segel, 1970). For 2D and 3D Eulerian grid solvers, explicit Forward Euler integration is strictly constrained by the parabolic Courant-Friedrichs-Lewy (CFL) / von Neumann stability bound $\Delta t \le \frac{\Delta x^2}{2 d D}$, whereas Crank-Nicolson and Alternating Direction Implicit (ADI) schemes relax time-step limits at the cost of linear solves or dimensional splitting (Crank & Nicolson, 1947; Peaceman & Rachford, 1955). Eulerian grids excel for dense swarms with fixed spatial resolution, whereas Lagrangian particle/Smoothed Particle Hydrodynamics (SPH) or agent-carried pheromones scale with active agent or marker count (Monaghan, 2005; Krishnan & Mahadevan, 2026).

---

## 2) Key Findings

- **Digital Pheromones in Swarm Robotics `[ESTABLISHED]`:** Parunak et al. (2002, *AAMAS*, DOI: `10.1145/544741.544843`; *AIAA*, DOI: `10.2514/6.2002-3446`) and Sauter et al. (2005, *AAMAS*, DOI: `10.1145/1082473.1082610`) formalized digital pheromones as multi-flavor scalar fields maintained on a network of "place agents" undergoing deposition, neighbor-to-neighbor propagation, and multiplicative evaporation. Payton et al. (2001, *Autonomous Robots*, DOI: `10.1023/A:1012411712038`) demonstrated an alternative hardware-oriented "pheromone robotics" paradigm using short-range infrared transceivers where robots themselves act as mobile pheromone beacons, avoiding fixed environmental infrastructure.
- **Ant Foraging and Ant Colony Optimization (ACO) `[ESTABLISHED]`:** Goss et al. (1989, *Naturwissenschaften*, DOI: `10.1007/BF00462870`) and Deneubourg et al. (1990, *J. Insect Behavior*, DOI: `10.1007/BF01417909`) established that binary-bridge shortcut selection in *Linepithema humile* (Argentine ants) emerges from nonlinear positive feedback in trail choice coupled with round-trip travel time differences. Dorigo et al. (1996, *IEEE Trans. SMC-B*, DOI: `10.1109/3477.484436`) generalized this into Ant System (AS), combining pheromone intensity $\tau_{ij}^\alpha$ with local heuristic visibility $\eta_{ij}^\beta$ and global evaporation $\rho$.
- **Continuum Trail-Following and Reaction-Diffusion PDEs `[ESTABLISHED]`:** Edelstein-Keshet (1994, *J. Math. Biol.*, DOI: `10.1007/BF00160163`) and Watmough & Edelstein-Keshet (1995, *J. Math. Biol.*, DOI: `10.1007/BF00163038`; *J. Theor. Biol.*, DOI: `10.1006/jtbi.1995.0205`) formulated continuum PDE models of trail propagation and trunk-trail formation, showing how individual turning/fidelity rules determine macroscopic trail stability. General morphogenetic and chemotactic aggregation behaviors are captured by the Gray-Scott reaction-diffusion system (Pearson, 1993, *Science*, DOI: `10.1126/science.261.5118.189`) and the Keller-Segel chemotaxis PDEs (Keller & Segel, 1970, *J. Theor. Biol.*, DOI: `10.1016/0022-5193(70)90092-5`).
- **Numerical Stability of Diffusion Solvers `[ESTABLISHED]`:** Under von Neumann stability analysis on a uniform $d$-dimensional Cartesian grid ($\Delta x = \Delta y = \Delta z$), explicit Forward Euler for $\partial_t \phi = D \nabla^2 \phi$ requires $\Delta t \le \frac{\Delta x^2}{2 d D}$ (i.e., $\frac{\Delta x^2}{4D}$ in 2D and $\frac{\Delta x^2}{6D}$ in 3D) (Crank & Nicolson, 1947, DOI: `10.1017/S0305004100023197`). Crank-Nicolson is unconditionally $L_2$-stable in 2D/3D, but large $\Delta t$ relative to $\Delta x^2 / D$ induces non-decaying spatial oscillations and requires solving a coupled sparse linear system (Crank & Nicolson, 1947). Peaceman-Rachford ADI is unconditionally stable in 2D using $O(N)$ tridiagonal solves per line, but naive Peaceman-Rachford extensions to 3D lose unconditional stability and require Douglas-Rachford or stabilized splitting (Peaceman & Rachford, 1955, *J. SIAM*, DOI: `10.1137/0103003`).
- **Eulerian vs. Lagrangian Representations `[CONTESTED]`:** Whether Eulerian grids or Lagrangian particle/agent-carried representations are superior depends on swarm density, domain size, and hardware constraints. Eulerian grids offer $O(1)$ spatial lookup and exact PDE operators for dense swarms, but memory scales as $O(L^d / \Delta x^d)$ (Royal Society Open Science, 2024, DOI: `10.1098/rsos.240755`). Lagrangian SPH (Monaghan, 2005, *Rep. Prog. Phys.*, DOI: `10.1088/0034-4885/68/8/R01`) and agent-carried virtual beacons (Payton et al., 2001; Krishnan & Mahadevan, 2026, arXiv:2601.04111, DOI: `10.48550/arXiv.2601.04111`) avoid fixed domain discretization and scale with active marker count $M$, but incur $O(M \log M)$ or spatial-hashing neighbor-search overhead and kernel-smoothing approximation errors.

---

## 3) Equations

### 3.1 Discrete Digital Pheromone Field (Parunak et al., 2002; Sauter et al., 2005)

At place agent (grid cell) $p$ and discrete step $t$ for pheromone flavor $f$:

$$s(\Phi_f, p, t) = E_f \left[ s(\Phi_f, p, t-1) + d(\Phi_f, p, t) + g(\Phi_f, p, t) \right]$$

$$g(\Phi_f, p, t) = \sum_{p' \in N(p)} G_f \, s(\Phi_f, p', t-1)$$

- $s(\Phi_f, p, t)$: Pheromone concentration of flavor $f$ at place $p$, time $t$ [dimensionless concentration units].
- $d(\Phi_f, p, t)$: External deposits by agents at place $p$ during $(t-1, t]$ [concentration units].
- $g(\Phi_f, p, t)$: Propagated input from neighbor set $N(p)$ [concentration units].
- $E_f \in (0, 1)$: Evaporation retention factor per step ($1 - E_f$ is evaporation rate) [dimensionless].
- $G_f \in [0, 1)$: Propagation (diffusion) fraction distributed to neighbors [dimensionless].
- $T_f \ge 0$: Cutoff threshold below which $s(\Phi_f, p, t)$ is truncated to $0$ [concentration units].

### 3.2 Ant Colony Foraging & Ant System (Deneubourg et al., 1990; Dorigo et al., 1996)

**Binary-bridge choice probability** (Deneubourg et al., 1990, DOI: `10.1007/BF01417909`):

$$P_A = \frac{(k + A)^n}{(k + A)^n + (k + B)^n}, \quad P_B = 1 - P_A$$

- $A, B$: Pheromone counts/concentrations on branch $A$ and branch $B$ [dimensionless].
- $k$: Intrinsic attraction threshold (baseline noise/exploration) [dimensionless].
- $n$: Nonlinearity exponent ($n \approx 2$ for *L. humile*) [dimensionless].

**Ant System edge transition and update** (Dorigo et al., 1996, DOI: `10.1109/3477.484436`):

$$p_{ij}^k(t) = \frac{[\tau_{ij}(t)]^\alpha [\eta_{ij}]^\beta}{\sum_{l \in \mathcal{N}_i^k} [\tau_{il}(t)]^\alpha [\eta_{il}]^\beta}, \quad \tau_{ij}(t+1) = (1 - \rho)\tau_{ij}(t) + \sum_{k=1}^{m} \Delta \tau_{ij}^k$$

- $\tau_{ij}(t)$: Pheromone intensity on edge $(i, j)$ at iteration $t$ [dimensionless].
- $\eta_{ij} = 1/d_{ij}$: Heuristic visibility (inverse edge length) [$\text{m}^{-1}$ or inverse cost].
- $\alpha, \beta$: Pheromone and heuristic exponential weights [dimensionless].
- $\rho \in (0, 1]$: Pheromone evaporation rate [dimensionless].
- $\Delta \tau_{ij}^k = Q / L_k$ if ant $k$ traverses $(i, j)$ (Ant-cycle), where $Q$ is intensity constant and $L_k$ is tour length.

### 3.3 Reaction-Diffusion & Chemotaxis PDEs

**Linear Pheromone Reaction-Diffusion PDE** (Edelstein-Keshet, 1994, DOI: `10.1007/BF00160163`; Krishnan & Mahadevan, 2026, DOI: `10.48550/arXiv.2601.04111`):

$$\frac{\partial \phi(\mathbf{x}, t)}{\partial t} = D \nabla^2 \phi(\mathbf{x}, t) - \lambda \phi(\mathbf{x}, t) + \sum_{i=1}^{N} q_i(t) \, \delta(\mathbf{x} - \mathbf{x}_i(t))$$

- $\phi(\mathbf{x}, t)$: Scalar pheromone concentration at position $\mathbf{x} \in \mathbb{R}^d$, time $t$ [$\text{mol}\,\text{m}^{-d}$ or $\text{units}\,\text{m}^{-d}$].
- $D$: Isotropic diffusion coefficient [$\text{m}^2\,\text{s}^{-1}$].
- $\lambda$: Linear evaporation/decay rate [$\text{s}^{-1}$].
- $q_i(t)$: Deposition rate of agent $i$ at position $\mathbf{x}_i(t)$ [$\text{units}\,\text{s}^{-1}$].

**Gray-Scott Reaction-Diffusion System** (Pearson, 1993, DOI: `10.1126/science.261.5118.189`):

$$\frac{\partial U}{\partial t} = D_u \nabla^2 U - U V^2 + F(1 - U), \quad \frac{\partial V}{\partial t} = D_v \nabla^2 V + U V^2 - (F + k) V$$

- $U, V$: Dimensionless concentrations of substrate and autocatalyst.
- $D_u, D_v$: Dimensionless diffusion coefficients.
- $F$: Dimensionless feed rate of $U$.
- $k$: Dimensionless kill/removal rate of $V$.

**Keller-Segel Chemotaxis System** (Keller & Segel, 1970, DOI: `10.1016/0022-5193(70)90092-5`):

$$\frac{\partial \rho}{\partial t} = \nabla \cdot \left( D_\rho \nabla \rho - \chi \rho \nabla \phi \right), \quad \frac{\partial \phi}{\partial t} = D_\phi \nabla^2 \phi + \alpha \rho - \lambda \phi$$

- $\rho(\mathbf{x}, t)$: Agent/cell density [$\text{agents}\,\text{m}^{-d}$].
- $D_\rho$: Agent random motility (diffusivity) [$\text{m}^2\,\text{s}^{-1}$].
- $\chi$: Chemotactic sensitivity coefficient [$\text{m}^2\,\text{s}^{-1}\,\text{unit}^{-1}$].
- $\alpha$: Pheromone production rate per agent [$\text{units}\,\text{agent}^{-1}\,\text{s}^{-1}$].

### 3.4 Numerical Stability Bounds (Explicit Euler, Crank-Nicolson, ADI)

For the $d$-dimensional isotropic diffusion equation $\partial_t \phi = D \nabla^2 \phi$ on a uniform grid with spacing $\Delta x = \Delta y = \Delta z$:

- **Explicit Forward Euler (FTCS) CFL / von Neumann Stability Bound** `[ESTABLISHED]`:
  $$r = \frac{D \Delta t}{\Delta x^2} \le \frac{1}{2d} \iff \Delta t \le \frac{\Delta x^2}{2 d D}$$
  Specifically, $\Delta t \le \frac{\Delta x^2}{4D}$ in 2D ($d=2$) and $\Delta t \le \frac{\Delta x^2}{6D}$ in 3D ($d=3$).
- **Linear Reaction-Diffusion Explicit Bound** (`[UNVERIFIED]` for general combined stencil; standard von Neumann shift): Adding $-\lambda \phi$ shifts the amplification factor $G(\mathbf{k}) = 1 - 4r \sum_{j=1}^d \sin^2(k_j \Delta x / 2) - \lambda \Delta t$, requiring $4 d r + \lambda \Delta t \le 2$ to avoid sign-flipping oscillations.
- **Crank-Nicolson** (Crank & Nicolson, 1947, DOI: `10.1017/S0305004100023197`): Amplification factor $|G(\mathbf{k})| \le 1$ for all $\Delta t > 0$ (unconditionally $L_2$-stable in 1D, 2D, and 3D), but $\Delta t \gg \frac{\Delta x^2}{2D}$ causes $G(\mathbf{k}) \to -1$ at high wavenumbers, producing spurious spatial oscillations.
- **Peaceman-Rachford ADI (2D)** (Peaceman & Rachford, 1955, DOI: `10.1137/0103003`): Unconditionally stable in 2D with $O(\Delta t^2, \Delta x^2)$ accuracy; naive 3D extension is conditionally stable and requires Douglas-Rachford splitting for unconditional 3D stability.

---

## 4) Algorithm Pseudocode

### 4.1 2D/3D Eulerian Reaction-Diffusion Step (Explicit FTCS with Sub-stepping)

```text
function STEP_EULERIAN_FIELD(phi, agents, dx, dt_sim, D, lambda, d):
    // Enforce CFL stability bound: dt_sub <= dx^2 / (2 * d * D)
    dt_max <- 0.9 * (dx * dx) / (2.0 * d * D)
    n_sub  <- max(1, ceil(dt_sim / dt_max))
    dt     <- dt_sim / n_sub
    r      <- D * dt / (dx * dx)

    for step = 1 to n_sub:
        // 1. Deposit agent sources onto nearest/trilinear grid cells
        S <- zeros_like(phi)
        for agent in agents:
            idx <- world_to_grid(agent.pos, dx)
            S[idx] <- S[idx] + agent.deposit_rate / (dx^d)

        // 2. Compute discrete Laplacian (5-point in 2D, 7-point in 3D) with Neumann BCs
        L <- discrete_laplacian_neumann(phi)

        // 3. Explicit Euler update + decay + source + non-negativity clamp
        phi <- max(0.0, phi + dt * (D * L - lambda * phi + S))
    return phi
```

### 4.2 2D Peaceman-Rachford ADI Step (for Stiff Diffusion / Large $\Delta t$)

```text
function STEP_ADI_2D(phi, S, dx, dt, D, lambda):
    rx <- D * dt / (2.0 * dx * dx)
    ry <- D * dt / (2.0 * dx * dx)
    decay_half <- 0.5 * lambda * dt

    // Half-step 1: Implicit in X, Explicit in Y
    // Solve tridiagonal system along each row y using Thomas algorithm (O(Nx) per row)
    for y = 0 to Ny - 1:
        rhs_x <- phi[:, y] + ry * laplacian_y(phi, y) - decay_half * phi[:, y] + 0.5 * dt * S[:, y]
        phi_half[:, y] <- solve_tridiagonal_1d(rx, rhs_x)

    // Half-step 2: Explicit in X, Implicit in Y
    // Solve tridiagonal system along each column x using Thomas algorithm (O(Ny) per col)
    for x = 0 to Nx - 1:
        rhs_y <- phi_half[x, :] + rx * laplacian_x(phi_half, x) - decay_half * phi_half[x, :] + 0.5 * dt * S[x, :]
        phi_next[x, :] <- solve_tridiagonal_1d(ry, rhs_y)

    return max(0.0, phi_next)
```

---

## 5) Known Limitations and Failure Modes

1. **Premature Convergence / Stagnation `[ESTABLISHED]`:** In ACO and digital pheromone systems, excessive positive feedback ($\alpha \gg \beta$ or too-slow evaporation $\rho \to 0, E_f \to 1$) locks the swarm onto suboptimal paths and prevents adaptation to dynamic obstacles or moving targets (Dorigo et al., 1996, DOI: `10.1109/3477.484436`; Sauter et al., 2005, DOI: `10.1145/1082473.1082610`).
2. **Chemotactic Finite-Time Blow-Up `[ESTABLISHED]`:** In the 2D Keller-Segel model, when total agent mass exceeds the critical threshold $8\pi D_\rho D_\phi / (\chi \alpha)$ (in normalized units, $8\pi$), solutions collapse into Dirac-delta singularities in finite time (Dolbeault & Perthame, 2004, *C. R. Math.*, DOI: `10.1016/j.crma.2004.08.011`). In swarm simulators, this manifests as agents piling into a single cell unless steric repulsion or saturation is enforced.
3. **CFL Instability and Numerical Oscillations `[ESTABLISHED]`:** Violating $\Delta t \le \frac{\Delta x^2}{2 d D}$ in explicit Euler causes exponential checkerboard blow-up. Conversely, using Crank-Nicolson with $\Delta t \gg \frac{\Delta x^2}{2D}$ produces non-physical negative concentrations and ringing near sharp point sources (Crank & Nicolson, 1947, DOI: `10.1017/S0305004100023197`).
4. **3D Memory and Bandwidth Bottleneck `[ESTABLISHED]`:** Dense Eulerian 3D grids scale as $O(N_x N_y N_z)$ per pheromone flavor; fine resolution ($\Delta x$ small) causes both memory pressure and quadratic time-step contraction ($\Delta t \propto \Delta x^2$) in explicit solvers.
5. **Spatial Saturation in Dense Swarms `[ESTABLISHED]`:** Physical or virtual pheromone channels saturate when robot density is high, degrading gradient resolution and causing congestion along trunk trails (Watmough & Edelstein-Keshet, 1995; Dryad dataset DOI: `10.5061/dryad.bc4b0kk`).

---

## 6) Parameter Ranges from Literature

| Model / System | Parameter | Literature Value / Range | Notes & Source |
| :--- | :--- | :--- | :--- |
| **Ant System (ACO)** | $\alpha$ (pheromone weight) | $1.0$ (typical); $0.5 - 2.0$ | $\alpha \gg 1$ risks stagnation (Dorigo et al., 1996, DOI: `10.1109/3477.484436`) |
| **Ant System (ACO)** | $\beta$ (heuristic weight) | $2.0 - 5.0$ ($\beta = 5$ standard) | Balances local visibility vs. trail (Dorigo et al., 1996) |
| **Ant System (ACO)** | $\rho$ (evaporation rate) | $0.5$ (typical); $0.1 - 0.9$ | Prevents infinite accumulation (Dorigo et al., 1996) |
| **Ant System (ACO)** | $Q$ (deposit constant) | $100$ | Problem-scale dependent (Dorigo et al., 1996) |
| **Argentine Ant Bridge** | $k$ (threshold), $n$ (exponent) | $k \approx 20$, $n \approx 2$ | Fitted to *L. humile* experiments (Deneubourg et al., 1990, DOI: `10.1007/BF01417909`) |
| **Digital Pheromones** | $E_f$ (retention), $G_f$ (spread) | $E_f \in (0, 1)$, $G_f \in [0, 1)$ | Tuned to agent speed & sensing radius (Parunak et al., 2002, DOI: `10.1145/544741.544843`) |
| **Gray-Scott (2D/3D)** | $D_u, D_v$ (dimensionless) | $D_u = 2 \times 10^{-5}$, $D_v = 1 \times 10^{-5}$ | $D_u / D_v = 2$ standard ratio (Pearson, 1993, DOI: `10.1126/science.261.5118.189`) |
| **Gray-Scott (2D/3D)** | $F$ (feed), $k$ (kill) | $F \in [0.01, 0.08]$, $k \in [0.04, 0.07]$ | Produces spots, stripes, mitosis, chaos (Pearson, 1993) |

---

## 7) Implementation Notes for a 2D/3D Simulator

- **Eulerian vs. Lagrangian Trade-off:**
  - **Eulerian Grid (Recommended for dense swarms & multi-flavor fields):** Memory is $O(N_{\text{flavors}} \prod_{j=1}^d N_j)$ and compute per step is $O(N_{\text{flavors}} \prod_{j=1}^d N_j)$ independent of swarm size $N_{\text{agents}}$. Ideal for 2D ($512 \times 512$ float32 $\approx 1\,\text{MB}$/flavor) and coarse-to-medium 3D ($128^3$ float32 $\approx 8\,\text{MB}$/flavor).
  - **Lagrangian / SPH / Agent-Carried (Recommended for sparse, large-domain 3D):** Memory is $O(M)$ for $M$ active pheromone packets (or $O(N_{\text{agents}})$ if agent-carried beacons as in Payton et al., 2001). Compute is $O(M)$ for evaporation and $O(M k_{\text{nbr}})$ for SPH kernel diffusion (Monaghan, 2005, DOI: `10.1088/0034-4885/68/8/R01`) via spatial hashing, avoiding empty-voxel updates in large 3D environments.
- **Solver Selection:** Use sub-stepped Explicit FTCS when $r = \frac{D \Delta t_{\text{sim}}}{\Delta x^2}$ is small ($n_{\text{sub}} \le 4$), as it vectorizes trivially on CPU (NumPy/SIMD) and GPU (compute shaders). Switch to 2D Peaceman-Rachford ADI or 3D Douglas-Rachford ADI when high diffusivity $D$ or fine $\Delta x$ forces excessive explicit sub-steps.
- **Gradient Sensing & Aliasing:** Agents should sample $\phi$ and $\nabla \phi$ using bilinear (2D) or trilinear (3D) interpolation rather than nearest-cell lookup to avoid grid-axis bias in agent steering (`[UNVERIFIED]` standard numerical practice). Enforce $\phi \ge 0$ after every update and apply a cutoff threshold $T_f$ (Parunak et al., 2002) if using sparse/active-tile Eulerian grids.

---

## 8) Reading List

1. Parunak, H. V. D., Brueckner, S., & Sauter, J. (2002). Digital Pheromone Mechanisms for Coordination of Unmanned Vehicles. *AAMAS '02*, pp. 449–450. DOI: `10.1145/544741.544843`
2. Parunak, H. V. D., Brueckner, S., & Sauter, J. (2002). Digital Pheromones for Autonomous Coordination of Swarming UAV's. *AIAA*, DOI: `10.2514/6.2002-3446`
3. Sauter, J. A., Matthews, R., Parunak, H. V. D., & Brueckner, S. A. (2005). Performance of digital pheromones for swarming vehicle control. *AAMAS '05*, pp. 903–910. DOI: `10.1145/1082473.1082610`
4. Payton, D. W., Daily, M. J., Estowski, R., Howard, M. D., & Lee, C. (2001). Pheromone Robotics. *Autonomous Robots*, 11(3), 319–324. DOI: `10.1023/A:1012411712038`
5. Goss, S., Aron, S., Deneubourg, J.-L., & Pasteels, J. M. (1989). Self-organized shortcuts in the Argentine ant. *Naturwissenschaften*, 76(12), 579–581. DOI: `10.1007/BF00462870`
6. Deneubourg, J.-L., Aron, S., Goss, S., & Pasteels, J.-M. (1990). The self-organizing exploratory pattern of the Argentine ant. *Journal of Insect Behavior*, 3, 159–168. DOI: `10.1007/BF01417909`
7. Dorigo, M., Maniezzo, V., & Colorni, A. (1996). The Ant System: Optimization by a Colony of Cooperating Agents. *IEEE Trans. SMC-B*, 26(1), 29–41. DOI: `10.1109/3477.484436`
8. Edelstein-Keshet, L. (1994). Simple models for trail-following behaviour; trunk trails versus individual foragers. *Journal of Mathematical Biology*, 32, 303–328. DOI: `10.1007/BF00160163`
9. Watmough, J., & Edelstein-Keshet, L. (1995). Modelling the formation of trail networks by foraging ants. *Journal of Theoretical Biology*, 176(3), 357–371. DOI: `10.1006/jtbi.1995.0205`
10. Pearson, J. E. (1993). Complex Patterns in a Simple System. *Science*, 261(5118), 189–192. DOI: `10.1126/science.261.5118.189`
11. Keller, E. F., & Segel, L. A. (1970). Initiation of slime mold aggregation viewed as an instability. *Journal of Theoretical Biology*, 26(3), 399–415. DOI: `10.1016/0022-5193(70)90092-5`
12. Dolbeault, J., & Perthame, B. (2004). Optimal critical mass in the two dimensional Keller–Segel model in $\mathbb{R}^2$. *Comptes Rendus Mathematique*, 339(9), 611–616. DOI: `10.1016/j.crma.2004.08.011`
13. Crank, J., & Nicolson, P. (1947). A practical method for numerical evaluation of solutions of partial differential equations of the heat-conduction type. *Math. Proc. Cambridge Philos. Soc.*, 43(1), 50–67. DOI: `10.1017/S0305004100023197`
14. Peaceman, D. W., & Rachford, H. H. (1955). The numerical solution of parabolic and elliptic differential equations. *J. Soc. Ind. Appl. Math.*, 3(1), 28–41. DOI: `10.1137/0103003`
15. Monaghan, J. J. (2005). Smoothed particle hydrodynamics. *Reports on Progress in Physics*, 68(8), 1703–1759. DOI: `10.1088/0034-4885/68/8/R01`
16. Krishnan, V., & Mahadevan, L. (2026). Stigmergic optimal transport. arXiv:2601.04111. DOI: `10.48550/arXiv.2601.04111`
