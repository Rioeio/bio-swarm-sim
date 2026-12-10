# Bio-Inspired Multi-Agent Swarm Simulator — Unified Technical Synthesis

**Scope:** Simulation and civilian/academic swarm robotics only (no weapon payloads, strike coordination, air-defense saturation, or jamming).  
**Sources:** Technical audit [`09_audit.md`](09_audit.md) synthesizing archived literature surveys `01_ethology.md`–`08_simulation_landscape.md`.

---

## 1. Unified Notation Table

All symbol collisions identified in `09_audit.md` across `01`–`08` are resolved below. Every equation in Sections 2–6 adheres strictly to this unified symbol set.

| Unified Symbol | Meaning | Units | Resolves Collisions Across `01`–`08` |
| :--- | :--- | :--- | :--- |
| $d_{\text{dim}}$ | Spatial dimension ($d_{\text{dim}} \in \{2, 3\}$) | dimensionless | Disambiguates $d$ (`02,05,06,07,08` dim) vs. $d$ (`03` lattice spacing, `04` separation) |
| $\mathbf{x}_i, \mathbf{v}_i, \mathbf{u}_i$ | Position, velocity, acceleration/control of agent $i$ | $\text{m}$, $\text{m/s}$, $\text{m/s}^2$ | Standardizes $\mathbf{x}_i/\mathbf{p}_i/q_i$ and $\mathbf{v}_i/p_i$ across `01`–`08` |
| $\hat{\mathbf{v}}_i$ | Unit heading vector $\mathbf{v}_i / \|\mathbf{v}_i\|_2$ | dimensionless | Disambiguates $\hat{\mathbf{s}}_i$ (`01`), $\hat{\mathbf{v}}_i$ (`02,08`), $\hat{\mathbf{h}}_i$ (`06`) |
| $\Phi$ | Vicsek polarization order parameter $\in [0, 1]$ | dimensionless | Disambiguates $\Phi$ (`01,02,08` polarization) vs. $\Phi_f$ (`05` flavor) vs. $\phi$ (`03,04,05,08`) |
| $m_{\text{group}}$ | Couzin group angular momentum (milling) $\in [0, 1]$ | dimensionless | Consistent across `02,08` |
| $\phi_{\text{RD}}(\mathbf{x}, t)$ | Scalar reaction-diffusion / pheromone concentration | $\text{units}/\text{m}^{d_{\text{dim}}}$ | Disambiguates $\phi$ (`05` field) vs. $\phi_\alpha,\phi_\beta$ (`03`) vs. $\phi$ (`04` steering) |
| $\phi_{\text{imp}}(\mathbf{q})$ | Spatial importance/density weight in Voronoi coverage | $\text{m}^{-d_{\text{dim}}}$ | Disambiguates $\phi(\mathbf{q})$ (`08` coverage) from $\phi_{\text{RD}}$ |
| $\phi_\alpha, \phi_\beta$ | Olfati-Saber action functions ($\alpha$-lattice, $\beta$-obstacle) | dimensionless | Preserved for Olfati-Saber (`03`) |
| $\psi_{\text{steer}}$ | Normalized steering control $\in [-1, 1]$ or heading angle | dimensionless / $\text{rad}$ | Disambiguates $\phi$ (`04` Homicidal Chauffeur steering) |
| $\varphi_i$ | Azimuthal bearing angle of agent $i$ relative to target | $\text{rad}$ | Disambiguates $\phi_i$ (`04` bearing) from $\phi_{\text{RD}}, \phi_\alpha$ |
| $\rho_{\text{agent}}$ | Local agent number density | $\text{agents}/\text{m}^{d_{\text{dim}}}$ | Disambiguates $\rho$ (`01,02,05` density) vs. $\rho_h$ (`03`) vs. $\rho_{\text{evap}}$ (`05`) |
| $\rho_h(z)$ | Olfati-Saber $C^1$ cosine bump function | dimensionless | Preserved for Olfati-Saber (`03`) |
| $\rho_{\text{evap}}$ | Discrete ACO / digital pheromone evaporation rate | dimensionless | Disambiguates $\rho$ (`05` ACO) from $\rho_{\text{agent}}$ |
| $h_{\text{bump}}$ | Olfati-Saber bump transition threshold $\in (0, 1)$ | dimensionless | Disambiguates $h$ (`03` bump) vs. $h$ (`08` cell width) |
| $\Delta x_{\text{cell}}$ | Uniform spatial-hash grid cell width | $\text{m}$ | Disambiguates $h$ (`08` spatial hash) from $h_{\text{bump}}$ |
| $\Delta x_{\text{PDE}}$ | Eulerian PDE grid spacing | $\text{m}$ | Explicit PDE grid resolution (`05`) |
| $\alpha_{\text{aco}}, \beta_{\text{aco}}$ | ACO pheromone and heuristic exponential weights | dimensionless | Disambiguates $\alpha, \beta$ (`05`) from `01,02,03,04,06,07` |
| $\alpha_{\text{TT}}, \beta_{\text{TT}}$ | Toner–Tu linear pumping ($\text{s}^{-1}$) and saturation ($\text{s}/\text{m}^2$) | $\text{s}^{-1}$, $\text{s}/\text{m}^2$ | Disambiguates $\alpha, \beta$ (`02` Toner–Tu) |
| $\beta_{\text{CS}}$ | Cucker–Smale communication decay exponent | dimensionless | Disambiguates $\beta$ (`02` Cucker–Smale) |
| $\theta_{\text{occ}}$ | Apollonius full occupied angle $2\arcsin(\mu_{\text{pe}})$ | $\text{rad}$ | Disambiguates $\alpha_i$ (`04` occupied angle) |
| $\theta_{\text{blind}}$ | Posterior visual blind-zone full angle | $\text{rad}$ | Disambiguates $\alpha_b$ (`02`) and $\beta_{\text{blind}}$ (`06`) |
| $\gamma_{\text{damp}}$ | Linear velocity damping coefficient | $\text{s}^{-1}$ | Disambiguates $\gamma$ (`01`) from `03,04,07` |
| $\gamma_{\text{pi}}$ | Decentralized power-iteration step size ($< 1/d_{\max}$) | dimensionless | Disambiguates $\gamma$ (`07`) |
| $\mu_{\text{pe}}, \mu_{\text{ep}}$ | Pursuit speed ratios: $\mu_{\text{pe}} = v_p/v_e$, $\mu_{\text{ep}} = v_e/v_p$ | dimensionless | Disambiguates $\gamma$ (`04` Eq. 3.1) and $\mu$ (`01,03,04`) |
| $\mu_{\text{proj}}$ | Spherical obstacle projection ratio $R_k / \|\mathbf{x}_i - \mathbf{c}_k\|_2$ | dimensionless | Disambiguates $\mu$ (`03` sphere projection) |
| $d_{\text{lat}}, r_{\text{lat}}$ | Olfati-Saber desired lattice spacing and $\alpha$-cutoff radius | $\text{m}$ | Disambiguates $d, r$ (`03`) from $d_{\text{dim}}$ and $r_r, r_o, r_a$ |
| $d_{\text{obs}}, r_{\text{obs}}$ | Olfati-Saber desired obstacle clearance and $\beta$-cutoff | $\text{m}$ | Disambiguates $d', r'$ (`03`) |
| $r_{\text{sense}}$ | General metric sensing / communication radius | $\text{m}$ | Disambiguates $R, r$ across `01,02,06,07,08` |
| $r_r, r_o, r_a$ | Couzin repulsion, orientation, and attraction radii | $\text{m}$ (or $\text{BL}$) | Preserved for Couzin (`02`) |
| $R_{\text{turn}}$ | Minimum Dubins turning radius | $\text{m}$ | Disambiguates $R$ (`04`) from Vicsek radius $R$ (`02`) |
| $R_{\text{enc}}$ | Desired target-enclosing radius | $\text{m}$ | Disambiguates $D$ (`04` cyclic pursuit) from diffusivity $D$ |
| $D_{\text{diff}}$ | Isotropic pheromone diffusion coefficient | $\text{m}^2/\text{s}$ | Disambiguates $D$ (`05`) from $D$ (`04,07`) |
| $c_{\text{diff}}$ | Diffusion CFL / Courant number $D_{\text{diff}} \Delta t / \Delta x_{\text{PDE}}^2$ | dimensionless | Disambiguates $r$ (`05`) from radius $r$ |
| $\lambda_{\text{evap}}$ | Continuous pheromone linear decay rate | $\text{s}^{-1}$ | Disambiguates $\lambda$ (`05`) from $\lambda_2(\mathbf{L})$ and $\lambda_1,\lambda_2,\lambda_3$ |
| $\mathbf{L}, \lambda_2(\mathbf{L})$ | Graph Laplacian ($\mathbf{D}_{\text{deg}} - \mathbf{A}$) and Fiedler algebraic connectivity | $\text{s}^{-1}$ or dim. | Disambiguates $L$ (`01,02,06` span) vs. $L_k$ (`05` tour) vs. $\mathbf{L}$ (`07,08`) |
| $L_{\text{dom}}$ | Linear domain / flock spatial span | $\text{m}$ | Disambiguates $L$ (`01,02,06`) |
| $\mathcal{H}(\mathbf{x}, \mathbf{v})$ | Olfati-Saber collective Hamiltonian | $\text{J/kg}$ | Disambiguates $H$ (`03`) from $H$ (`01` hornets, `08` coverage) |
| $J_{\text{cov}}$ | Voronoi coverage cost functional | $\text{m}^2$ | Disambiguates $H$ (`08` coverage) |
| $N_H(t)$ | Recruited hornet count at marked site | agents | Disambiguates $H(t)$ (`01`) |
| $k_{\text{topo}}$ | Topological nearest-neighbor count ($6$–$7$ in starlings) | agents | Disambiguates $k$ (`01,02,04,05,06`) |
| $k_{\text{drag}}$ | Linear viscous drag coefficient (Isotropic Rocket) | $\text{s}^{-1}$ | Disambiguates $k$ (`04`) |

---

## 2. Verified Model Catalog

All equations below incorporate the audit fixes from `09_audit.md` and use the unified notation from Section 1.

### 2.1 Collective Motion & Flocking Models

1. **Vicsek Self-Propelled Particle Model** `[ESTABLISHED]` (Vicsek et al., 1995; Grégoire & Chaté, 2004; Chaté et al., 2008)
   - **Audit Fix (`09_audit.md` #4, #11):** Vectorial noise includes $v_0$ (`eta * v0 * n_i * zeta_i`) to prevent $33\times$ noise inflation when $v_0 = 0.03$, uses self-inclusive neighbor set $S_i(t) = \{j : \|\mathbf{x}_j - \mathbf{x}_i\|_2 \le r_{\text{sense}}\}$ without double-counting $i$, and uses dimension-agnostic unit-vector averaging for $d_{\text{dim}} \in \{2, 3\}$:
     $$\mathbf{v}_i(t + \Delta t) = v_0 \operatorname{normalize}\!\left(\sum_{j \in S_i(t)} \mathbf{v}_j(t) + \eta_{\text{vec}} \, v_0 \, |S_i(t)| \, \boldsymbol{\zeta}_i(t)\right), \qquad \mathbf{x}_i(t + \Delta t) = \mathbf{x}_i(t) + \mathbf{v}_i(t + \Delta t)\,\Delta t$$
     where $\boldsymbol{\zeta}_i(t) \sim \mathcal{U}(S^{d_{\text{dim}}-1})$ and $\eta_{\text{vec}} \in [0, 1]$. For scalar noise ($\eta_{\text{ang}} \in [0, 2\pi]$), $\hat{\mathbf{v}}_i(t+\Delta t) = \mathcal{R}_{\Delta\theta_i}\!\left(\operatorname{normalize}\sum_{j \in S_i(t)} \hat{\mathbf{v}}_j(t)\right)$.

2. **Couzin Zonal Model (2D/3D)** `[ESTABLISHED]` (Couzin et al., 2002)
   - Excludes neighbors within rear blind cone $\theta_{\text{blind}}$. Strict priority: Repulsion ($Z_r$, $r \le r_r$) overrides Orientation ($Z_o$, $r_r < r \le r_o$) + Attraction ($Z_a$, $r_o < r \le r_a$):
     $$\mathbf{d}_i(t+\Delta t) = \begin{cases} -\sum_{j \in Z_r(i)} \frac{\mathbf{x}_j - \mathbf{x}_i}{\|\mathbf{x}_j - \mathbf{x}_i\|_2 + \epsilon_{\text{reg}}}, & Z_r(i) \neq \emptyset \\ \sum_{j \in Z_o(i)} \hat{\mathbf{v}}_j + \sum_{j \in Z_a(i)} \frac{\mathbf{x}_j - \mathbf{x}_i}{\|\mathbf{x}_j - \mathbf{x}_i\|_2 + \epsilon_{\text{reg}}}, & Z_r(i)=\emptyset,\; Z_o \cup Z_a \neq \emptyset \\ \hat{\mathbf{v}}_i(t), & \text{otherwise} \end{cases}$$
   - Perturbed by angular Gaussian noise $\mathcal{N}(0, \sigma_{\text{ang}}^2)$ and clamped to $\theta_{\max}\Delta t$ via quaternion SLERP / Rodrigues rotation in 3D.

3. **Reynolds Boids (Dimensionally Consistent)** `[ESTABLISHED]` (Reynolds, 1987)
   - **Audit Fix (`09_audit.md` #9):** Adds $\epsilon_{\text{reg}}$ singularity guard to separation and specifies exact weight units ($w_{\text{sep}}$ $[\text{m}^2/\text{s}^2]$, $w_{\text{ali}}$ $[\text{s}^{-1}]$, $w_{\text{coh}}$ $[\text{s}^{-2}]$):
     $$\mathbf{u}_i = \operatorname{clip}\!\left(w_{\text{sep}}\mathbf{F}_{\text{sep},i} + w_{\text{ali}}\mathbf{F}_{\text{ali},i} + w_{\text{coh}}\mathbf{F}_{\text{coh},i},\; u_{\max}\right)$$
     $$\mathbf{F}_{\text{sep},i} = \frac{1}{|N_{\text{sep}}|}\sum_{j \in N_{\text{sep}}} \frac{\mathbf{x}_i - \mathbf{x}_j}{\|\mathbf{x}_i - \mathbf{x}_j\|_2^2 + \epsilon_{\text{reg}}^2}, \quad \mathbf{F}_{\text{ali},i} = \bar{\mathbf{v}}_{N_i} - \mathbf{v}_i, \quad \mathbf{F}_{\text{coh},i} = \bar{\mathbf{x}}_{N_i} - \mathbf{x}_i$$

4. **Cucker–Smale Velocity Consensus** `[ESTABLISHED]` (Cucker & Smale, 2007)
   - $\dot{\mathbf{x}}_i = \mathbf{v}_i$, $\dot{\mathbf{v}}_i = \frac{K_{\text{CS}}}{N} \sum_{j=1}^N \frac{\mathbf{v}_j - \mathbf{v}_i}{(\sigma_{\text{CS}}^2 + \|\mathbf{x}_j - \mathbf{x}_i\|_2^2)^{\beta_{\text{CS}}}}$. Unconditional flocking for $\beta_{\text{CS}} < 1/2$; conditional for $\beta_{\text{CS}} \ge 1/2$.

5. **Olfati-Saber $\alpha/\beta/\gamma$ Flocking (Algorithms 1–3)** `[ESTABLISHED]` (Olfati-Saber, 2006)
   - **Audit Fix (`09_audit.md` #8, #17):** Coordinates normalized by unit length $1\text{ m}$ so $\sigma$-norm $\|\mathbf{z}\|_\sigma = \frac{1}{\epsilon_\sigma}(\sqrt{1+\epsilon_\sigma\|\mathbf{z}\|_2^2}-1)$ is dimensionless; vector $\sigma_1(\mathbf{z}) = \mathbf{z}/\sqrt{1+\|\mathbf{z}\|_2^2}$; obstacle sensing cutoff aligned to $r_{\text{obs}} = d_{\text{obs}}$ so $\rho_h(\|\hat{\mathbf{x}}_{i,k}-\mathbf{x}_i\|_\sigma / d_{\beta,\sigma}, h_{\text{bump}})$ has no dead-code branch; note $c_2^\alpha = 2\sqrt{c_1^\alpha}$ `[UNVERIFIED]` only critically damps a single Laplacian mode with $\lambda_k(\mathbf{L}) = 1$:
     $$\mathbf{u}_i = \mathbf{u}_i^\alpha + \mathbf{u}_i^\beta + \mathbf{u}_i^\gamma$$
     $$\mathbf{u}_i^\alpha = c_1^\alpha \sum_{j \in \mathcal{N}_i^\alpha} \phi_\alpha(\|\mathbf{x}_j - \mathbf{x}_i\|_\sigma)\,\mathbf{n}_{ij} + c_2^\alpha \sum_{j \in \mathcal{N}_i^\alpha} a_{ij}(\mathbf{x})(\mathbf{v}_j - \mathbf{v}_i)$$
     $$\mathbf{u}_i^\beta = c_1^\beta \sum_{k \in \mathcal{N}_i^\beta} \phi_\beta(\|\hat{\mathbf{x}}_{i,k} - \mathbf{x}_i\|_\sigma)\,\hat{\mathbf{n}}_{i,k} + c_2^\beta \sum_{k \in \mathcal{N}_i^\beta} b_{i,k}(\mathbf{x})(\hat{\mathbf{v}}_{i,k} - \mathbf{v}_i), \quad \mathbf{u}_i^\gamma = -c_1^\gamma \sigma_1(\mathbf{x}_i - \mathbf{x}_r) - c_2^\gamma (\mathbf{v}_i - \mathbf{v}_r)$$

6. **Toner–Tu Hydrodynamic Equations** `[ESTABLISHED]` (Toner & Tu, 1995, 1998)
   - Continuum PDEs ($\partial_t \rho_{\text{agent}} + \nabla\cdot(\rho_{\text{agent}}\mathbf{v}) = 0$) with $(\alpha_{\text{TT}} - \beta_{\text{TT}}|\mathbf{v}|^2)\mathbf{v}$ proving true 2D long-range orientational order and giant number fluctuations.

### 2.2 Pursuit-Evasion & Encirclement Models

7. **Apollonius Occupied-Angle Encirclement** `[ESTABLISHED]` (Isaacs, 1965; Ramana & Kothari, 2017; Fang et al., 2022)
   - **Audit Fix (`09_audit.md` #6):** For faster evader ($v_e > v_p$, $\mu_{\text{pe}} = v_p/v_e < 1$), each pursuer subtends full occupied angle $\theta_{\text{occ},i} = 2\arcsin(\mu_{\text{pe}})$, requiring $N_{\min} = \lceil \pi / \arcsin(\mu_{\text{pe}}) \rceil$ pursuers in 2D (3D spherical-cone solid angle $\Omega_i = 2\pi(1 - \sqrt{1 - \mu_{\text{pe}}^2})$ `[UNVERIFIED]`). Tangential gap-balancing uses normalized CCW perpendicular `perp(normalize(x_P[i] - x_E))` where `perp(v) = (-v.y, v.x)`:
     $$\mathbf{u}_{P,i} = v_p \operatorname{normalize}\!\Big(\operatorname{normalize}(\mathbf{x}_E - \mathbf{x}_{P,i}) + k_{\text{ang}}(\text{gap}_{\text{fwd},i} - \text{gap}_{\text{bwd},i})\,\operatorname{perp}\big(\operatorname{normalize}(\mathbf{x}_{P,i} - \mathbf{x}_E)\big)\Big)$$

8. **Voronoi Area-Minimization Pursuit** `[ESTABLISHED]` (Huang et al., 2011; Zhou et al., 2016)
   - **Audit Fix (`09_audit.md` #2 — CRITICAL):** Corrected gradient sign so steepest descent $\mathbf{u}_{P,i}^* = -v_p \operatorname{normalize}(\partial A_E / \partial \mathbf{x}_{P,i})$ shrinks the evader's Voronoi area $A_E$ and steers pursuers **toward** $E$:
     $$\frac{\partial A_E}{\partial \mathbf{x}_{P,i}} = \int_{\mathcal{B}_i} \frac{\mathbf{x}_{P,i} - \mathbf{z}}{\|\mathbf{x}_E - \mathbf{x}_{P,i}\|_2} \, ds$$

9. **Cyclic-Pursuit Target Enclosing** `[ESTABLISHED]` (Kim et al., 2010; Park, Kim, & Kim, 2024, DOI: `10.3390/act13120495`)
   - **Audit Fix (`09_audit.md` #3 — HIGH):** Corrected attribution from Kwak et al. to **Park et al. (2024)**. Radial error $e_{d,i} = R_{\text{enc}} - d_i$ and azimuthal error $e_{\varphi,i} = (\varphi_{i-1} - \varphi_i) - 2\pi/N$ drive loop-shaping controllers.

### 2.3 Stigmergy & Reaction-Diffusion Models

10. **Linear Pheromone Reaction-Diffusion PDE & Digital Pheromones** `[ESTABLISHED]` (Parunak et al., 2002; Sauter et al., 2005; Edelstein-Keshet, 1994)
    - **Audit Fix (`09_audit.md` #1 — CRITICAL, #16 — LOW):** Removed erroneous `10.1098/rsos.240755` citation; Eulerian memory scales as $O(N_{\text{flavors}} L_{\text{dom}}^{d_{\text{dim}}} / \Delta x_{\text{PDE}}^{d_{\text{dim}}})$ (Crank & Nicolson, 1947; Hunt et al., 2019, `10.1098/rsos.190225`).
    - PDE: $\partial_t \phi_{\text{RD}} = D_{\text{diff}} \nabla^2 \phi_{\text{RD}} - \lambda_{\text{evap}} \phi_{\text{RD}} + \sum_{i=1}^N q_i(t)\delta(\mathbf{x} - \mathbf{x}_i(t))$.
    - Explicit FTCS requires $c_{\text{diff}} = D_{\text{diff}}\Delta t / \Delta x_{\text{PDE}}^2 \le \frac{1}{2 d_{\text{dim}}}$ (and $4 d_{\text{dim}} c_{\text{diff}} + \lambda_{\text{evap}}\Delta t \le 2$). For 2D Peaceman-Rachford ADI, fold `0.5 * lambda_evap * dt` into the tridiagonal diagonal (`1 + 2*rx + 0.5*lambda_evap*dt`) for unconditional stability.
    - Also includes **Keller–Segel** chemotaxis (Keller & Segel, 1970) and **Gray–Scott** pattern formation (Pearson, 1993).

### 2.4 Anti-Predator, Ethology & Decentralized Consensus Models

11. **Anti-Predator Suite (Trafalgar Flash Expansion, Fountain Maneuver, Selfish Herd)** `[ESTABLISHED]` (Treherne & Foster, 1981; Hall et al., 1986; Romey & Lamb, 2015; Viscido et al., 2002)
    - **Audit Fix (`09_audit.md` #10, #12):** Double-buffered synchronous state updates (`CRUISE` / `FOUNTAIN` / `FLASH` + refractory cooldown $\tau_{\text{cool}}$); 3D fountain maneuver includes collinear fallback (agent lateral velocity or orthogonal unit vector when $\mathbf{v}_p \parallel \hat{\mathbf{u}}_{ip}$). Starling turn-wave speed reconciled to 10–40 m/s (typically $>20\text{ m/s}$, Attanasi et al., 2014 *Nature Physics*; 13–14 m/s in Cavagna et al., 2010). Abstract confusion-effect log-Gaussian law (`06` Eq. 3.6) retained as `[SPECULATIVE]`.

12. **Ethology Models (Heat-Balling, Shimmering, Locust, Army Ant, Midge)** `[ESTABLISHED]` / `[SPECULATIVE]`
    - **Audit Fix (`09_audit.md` #12, #13, #15):** Heat-balling convective loss $-h_{\text{conv}} A_{\text{ball}}(T - T_{\text{amb}})$ moved outside per-bee loop; $\text{CO}_2$ ODE $\frac{dX_{\text{CO}_2}}{dt} = \frac{N_b \dot{q}_{\text{CO}_2}}{V_{\text{ball}}} - k_{\text{vent}}(X_{\text{CO}_2} - X_{\text{amb}})$ added (`[SPECULATIVE]`). *A. dorsata* shimmering speed jump $0.317 \to 0.514\text{ m/s}$ noted as $+62.1\%$ relative increase (`01` `~41.5%` flagged for verification).

13. **Decentralized Consensus, W-MSR & $\lambda_2(\mathbf{L})$ Connectivity Control** `[ESTABLISHED]` (Olfati-Saber & Murray, 2004; Boyd et al., 2006; Yang et al., 2010; LeBlanc et al., 2013)
    - **Audit Fix (`09_audit.md` #5 — HIGH):** Decentralized $\tilde{\lambda}_2$ estimator computes global Rayleigh quotient via consensus on both numerator and denominator (`lam2_i = consensus_mean(sum_j a_ij (v_i - v_j)^2) / max(consensus_mean(v^2), eps)`), and constrains power-iteration step size $0 < \gamma_{\text{pi}} < 1 / d_{\max}$ (recommended $\gamma_{\text{pi}} = 0.4 / d_{\max}$). Uniform delay stability: $\tau < \pi / (2\lambda_{\max}(\mathbf{L}))$.

---

## 3. Recommended Architecture

A **tiered, dimension-agnostic (`d_dim in {2, 3}`), Structure-of-Arrays (SoA)** simulator architecture separates decentralized agent controllers from physics integration, spatial indexing, and environmental fields (`07`, `08`):

```
+-------------------------------------------------------------------------+
|                   SIMULATOR ORCHESTRATOR (Double-Buffered)              |
|  Config: d_dim in {2,3}, fidelity in {kinematic, double_int, 6dof}      |
+-----------------------------------+-------------------------------------+
                                    |
        +---------------------------+---------------------------+
        v                           v                           v
+------------------+    +-----------------------+    +--------------------+
| SPATIAL INDEXING |    | ENVIRONMENT & FIELDS  |    | METRICS & FAULT    |
| - Uniform Hash   |    | - Eulerian RD Grid    |    |   OBSERVER         |
|   Grid O(N)      |    |   (FTCS sub-step /    |    | - Phi, m_group,    |
|   (h = r_max)    |    |    2D ADI / 3D DR-ADI)|    |   lambda_2(L),     |
| - KD-Tree        |    | - Lagrangian SPH/Pkt  |    |   J_cov, C_col     |
|   O(N log N)     |    |   (sparse 3D)         |    | - Crash/Byzantine  |
|   (k-NN / het.)  |    | - SDF Obstacles       |    |   fault injection  |
+--------+---------+    +-----------+-----------+    +--------------------+
         |                          |
         +------------+-------------+
                      v
+-------------------------------------------------------------------------+
|               DECENTRALIZED AGENT CONTROLLER LAYER (Per-Agent)          |
|  - Strictly local state dict (no global array reads by agents)          |
|  - Sensor/Comm Sim: UWB DS-TWR (10-50 Hz), VIO, Bearing Vision, P2P     |
|    async priority queue (delay tau_ij, loss p_loss(r))                  |
|  - State Estimation & Consensus: EKF + W-MSR + Decentralized lambda_2   |
|  - Behavior Mode FSM: FLOCK | COVERAGE | ENCIRCLE | EVADE | SHELTER     |
+-----------------------------------+-------------------------------------+
                                    | u_i (cmd)
                                    v
+-------------------------------------------------------------------------+
|                       PHYSICS INTEGRATION TIERS                         |
|  Tier 1 (10-50 Hz):  Kinematic / Vicsek / Couzin (O(N), 10^4-10^6)      |
|  Tier 2 (50-200 Hz): Double-Integrator Symplectic Euler (O(N), 10^3-10^4)|
|  Tier 3 (240+ Hz):   6-DOF Rigid-Body + Downwash Ellipsoid (10-10^2)    |
+-------------------------------------------------------------------------+
```

- **Spatial Indexing (`08`):** Default to **Uniform Spatial Hashing** ($\Delta x_{\text{cell}} = r_{\text{sense}}$, checking $3^2=9$ cells in 2D, $3^3=27$ in 3D) with prime-XOR hash and parallel radix sort for $O(N)$ metric queries. Switch to **KD-Tree** ($O(N \log N)$) for topological $k_{\text{topo}}$-NN (`FLOCK` starling mode) or heterogeneous radii.
- **Physics Tiers (`08`):** Decouple control tick ($20\text{–}50\text{ Hz}$) from physics tick:
  - *Tier 1 (Kinematic)*: Bulk phase transitions & $10^4\text{–}10^6$ agent scaling (JAX/Taichi/Numba).
  - *Tier 2 (Double-Integrator)*: Symplectic (semi-implicit) Euler ($\Delta t \le 0.02\text{ s}$) for Olfati-Saber, Cucker-Smale, and decentralized $\lambda_2$ control.
  - *Tier 3 (6-DOF Rigid Body)*: Export/bridge via ROS 2 / Gazebo or `gym-pybullet-drones` ($\Delta t \le 4.17\text{ ms}$) with Preiss et al. (2017) ellipsoidal downwash exclusion zones in 3D.
- **Reaction-Diffusion Layer (`05`):** Use sub-stepped Explicit FTCS when $n_{\text{sub}} \le 4$; switch to 2D Peaceman-Rachford ADI (with implicit decay on tridiagonal diagonal) or 3D Douglas-Rachford ADI for stiff diffusion. Use bilinear/trilinear interpolation for $\phi_{\text{RD}}$ and $\nabla\phi_{\text{RD}}$ sampling. For sparse large-domain 3D, use Lagrangian SPH / agent-carried beacons.
- **Decentralized Controller Isolation (`07`):** Agents read only local sensor/comm buffers (UWB DS-TWR with NLoS ray-cast bias, bearing vision with occlusion/FOV, async message queue with delay $\tau_{ij}$ and loss $p_{\text{loss}}$). Ground-truth metrics ($\lambda_2(\mathbf{L})$, $\Phi$, $C_{\text{col}}$) are computed exclusively by the observer.

---

## 4. Parameter Table with Sources

| Parameter | Symbol | Recommended Default | Literature Range | Units | Citation |
| :--- | :--- | :--- | :--- | :--- | :--- |
| Topological neighbor count | $k_{\text{topo}}$ | $7$ | $6\text{–}7$ | agents | Ballerini et al. (2008) `[ESTABLISHED]` |
| Vicsek cruise speed | $v_0$ | $0.5$ (or $0.03$) | $0.03\text{–}0.5$ $r_{\text{sense}}/\Delta t$ | $\text{m/s}$ | Vicsek et al. (1995); Chaté et al. (2008) `[ESTABLISHED]` |
| Vicsek vectorial noise | $\eta_{\text{vec}}$ | $0.3$ | $0.0\text{–}1.0$ | dimensionless | Chaté et al. (2008) `[ESTABLISHED]` |
| Couzin zone radii | $r_r, r_o, r_a$ | $1, 5, 18$ | $r_r=1$, $r_o \in [1, 16]$, $r_a \in [16, 20]$ | $\text{BL}$ | Couzin et al. (2002) `[ESTABLISHED]` |
| Posterior blind angle | $\theta_{\text{blind}}$ | $\pi/3$ ($60^\circ$) | $60^\circ\text{–}90^\circ$ | $\text{rad}$ | Hall et al. (1986); Couzin et al. (2002) `[ESTABLISHED]` |
| Cucker–Smale decay | $\beta_{\text{CS}}$ | $0.4$ | $< 0.5$ (uncond.), $\ge 0.5$ (cond.) | dimensionless | Cucker & Smale (2007) `[ESTABLISHED]` |
| Olfati-Saber lattice spacing | $d_{\text{lat}}$ | $7.0$ | $5.0\text{–}10.0$ (UAVs) | $\text{m}$ | Olfati-Saber (2006); Virágh et al. (2014) `[ESTABLISHED]` |
| Olfati-Saber cutoff / obstacle | $r_{\text{lat}}, d_{\text{obs}}$ | $1.2\,d_{\text{lat}}, 0.6\,d_{\text{lat}}$ | $r_{\text{lat}}/d_{\text{lat}} \in [1.2, 1.5]$ | $\text{m}$ | Olfati-Saber (2006) `[ESTABLISHED]` |
| Olfati-Saber $\sigma$-norm / bump | $\epsilon_\sigma, h_{\text{bump}}$ | $0.1$, $0.2$ ($\alpha$) / $0.9$ ($\beta$) | $\epsilon_\sigma \in [0.05, 0.2]$, $h \in (0,1)$ | dimensionless | Olfati-Saber (2006) `[ESTABLISHED]` |
| Olfati-Saber gains | $c_1^\alpha, c_2^\alpha$ | $10.0, 2\sqrt{10}$ | $c_1^\alpha \in [1, 30]$ | $\text{s}^{-2}, \text{s}^{-1}$ | Olfati-Saber (2006) `[UNVERIFIED: heuristic]` |
| Pursuit speed ratio (evader faster) | $\mu_{\text{pe}} = v_p/v_e$ | $0.5$ ($N_{\min}=6$) | $0.25\text{–}0.95$ | dimensionless | Fang et al. (2022) `[ESTABLISHED]` |
| Target-enclosing radius | $R_{\text{enc}}$ | $3.0$ | $1.0\text{–}10.0$ | $\text{m}$ | Kim et al. (2010); Li et al. (2022) `[ESTABLISHED]` |
| Isotropic Rocket viscous drag | $k_{\text{drag}}$ | $0.5$ | $0.1\text{–}2.0$ | $\text{s}^{-1}$ | Isaacs (1965) `[UNVERIFIED]` |
| ACO weights & evaporation | $\alpha_{\text{aco}}, \beta_{\text{aco}}, \rho_{\text{evap}}$ | $1.0, 3.0, 0.5$ | $\alpha \in [0.5,2]$, $\beta \in [2,5]$, $\rho \in [0.1,0.9]$ | dimensionless | Dorigo et al. (1996) `[ESTABLISHED]` |
| Flash expansion quorum | $K_{\text{thresh}}$ | $4$ (for $k_{\text{nbr}}\approx 24$) | $\ge 4$ alerted neighbors | agents | Romey & Lamb (2015) `[ESTABLISHED]` |
| UWB DS-TWR range noise (LoS) | $\sigma_{\text{UWB}}$ | $0.08$ | $0.05\text{–}0.10$ (LoS); $0.10\text{–}0.30$ (gen.) | $\text{m}$ | Guo et al. (2019) `[ESTABLISHED]` |
| Physics time step | $\Delta t$ | $0.01$ (Tier 2); $0.004$ (Tier 3) | $1\text{–}10\text{ ms}$ (rigid); $20\text{–}100\text{ ms}$ (2D) | $\text{s}$ | Pitonáková et al. (2018); Panerati et al. (2021) `[ESTABLISHED]` |

---

## 5. Behavior-Mode Specifications

### 5.1 `FLOCK`
- **Bio-Inspiration:** *Sturnus vulgaris* murmurations (topological $k \approx 6\text{–}7$ neighbors, scale-free velocity correlations; Ballerini et al., 2008; Cavagna et al., 2010) and fish schools (Couzin et al., 2002).
- **Math / Controller:** Tier 1 uses topological Vicsek ($k_{\text{topo}}=7$) or Couzin zonal model; Tier 2 uses Olfati-Saber Algorithm 2/3 ($\mathbf{u}_i^\alpha + \mathbf{u}_i^\beta + \mathbf{u}_i^\gamma$) with $\lambda_2(\mathbf{L})$ connectivity maintenance ($\mathbf{u}_i^{\text{conn}}$ when $\tilde{\lambda}_2 < \lambda_2^{\min}$).
- **Switching / Trigger Conditions:** Default transit/patrol mode when no active threat ($d_{\text{threat}} > R_{\text{det}}$), no encirclement target assigned, and no shelter/cluster cue is active. Transitions to `PREDATOR-EVADE` on threat detection or `COVERAGE/SEARCH` on exploration tasking.
- **Failure Modes:** Regular fragmentation in Algorithm 1 without $\gamma$-leader or connectivity barrier; traveling band instabilities in pure metric Vicsek; actuator saturation breaking $\dot{\mathcal{H}} \le 0$.
- **Key Metrics:** Polarization $\Phi > 0.80$, algebraic connectivity $\lambda_2(\mathbf{L}) > 0$, collision count $C_{\text{col}} = 0$.

### 5.2 `COVERAGE/SEARCH`
- **Bio-Inspiration:** *Eciton burchellii* phalanx raids & bidirectional lane formation (Couzin & Franks, 2003), Argentine ant trail-selection & digital pheromones (Deneubourg et al., 1990; Parunak et al., 2002), and *Micro-UAV* gradient-bug exploration (McGuire et al., 2019).
- **Math / Controller:** Agents deposit repulsive "visited" pheromone $\phi_{\text{RD,vis}}$ and attractive "target/frontier" pheromone $\phi_{\text{RD,tgt}}$ on the Eulerian RD grid ($\partial_t \phi_{\text{RD}} = D_{\text{diff}}\nabla^2\phi_{\text{RD}} - \lambda_{\text{evap}}\phi_{\text{RD}} + S$). Steering follows $-\nabla\phi_{\text{RD,vis}} + \nabla\phi_{\text{RD,tgt}}$ combined with Lloyd/Voronoi centroidal descent $\mathbf{u}_i \propto (\mathbf{c}_{V_i} - \mathbf{x}_i)$ minimizing $J_{\text{cov}} = \sum_i \int_{V_i} \|\mathbf{q} - \mathbf{x}_i\|_2^2 \phi_{\text{imp}}(\mathbf{q})\,d\mathbf{q}$, plus lateral lane avoidance for oncoming agents.
- **Switching / Trigger Conditions:** Entered when assigned area-exploration or environmental-monitoring objective; exits to `ENCIRCLE-A-MOVING-POINT` upon target/source localization or `CLUSTER/SHELTER` upon energy/weather threshold.
- **Failure Modes:** ACO/pheromone stagnation ($\alpha_{\text{aco}} \gg \beta_{\text{aco}}$ or $\rho_{\text{evap}} \to 0$); Keller-Segel finite-time blow-up without steric repulsion; CFL blow-up if $\Delta t > \Delta x_{\text{PDE}}^2 / (2 d_{\text{dim}} D_{\text{diff}})$; head-on lane deadlocks.
- **Key Metrics:** Voronoi coverage cost $J_{\text{cov}}$ monotonic decrease, area coverage fraction tracked via `coverage_fraction`, zero CFL/negative-concentration violations.

### 5.3 `ENCIRCLE-A-MOVING-POINT`
- **Bio-Inspiration:** Cooperative group chasing of faster prey (Janosov et al., 2017) and honeybee defensive envelopment (Ono et al., 1995).
- **Math / Controller:**
  - *If $v_p < v_e$ ($\mu_{\text{pe}} < 1$):* Apollonius occupied-angle encirclement (Fang et al., 2022) with CCW tangential gap balancing (`perp(normalize(x_P[i] - x_E))`) until $\max_i \text{gap}_i \le 2\arcsin(\mu_{\text{pe}})$, then radial contraction.
  - *If $v_p \ge v_e$:* Voronoi area-minimization pursuit (Zhou et al., 2016) with audit-corrected gradient $\frac{\partial A_E}{\partial \mathbf{x}_{P,i}} = \int_{\mathcal{B}_i} \frac{\mathbf{x}_{P,i} - \mathbf{z}}{\|\mathbf{x}_E - \mathbf{x}_{P,i}\|_2} ds$.
  - *Formation Hold:* Cyclic pursuit (Kim et al., 2010; Park et al., 2024) regulating $e_{d,i} = R_{\text{enc}} - d_i \to 0$ and $e_{\varphi,i} = (\varphi_{i-1} - \varphi_i) - 2\pi/N \to 0$.
- **Switching / Trigger Conditions:** Triggered when a target point/cooperative payload/tracked object $(\mathbf{x}_E, \mathbf{v}_E)$ is designated and $N \ge N_{\min} = \lceil \pi / \arcsin(\mu_{\text{pe}}) \rceil$ (when $v_e > v_p$). Reverts to `FLOCK` if target is lost or $N < N_{\min}$.
- **Failure Modes:** Escape sector exists if $N < N_{\min}$; non-convex obstacles trap Voronoi gradient at $\mathbf{0}$; singularity as $\mu_{\text{pe}} \to 1^-$ (clamp $\mu_{\text{pe}} \le 1 - 10^{-6}$).
- **Key Metrics:** Open escape angle $\theta_{\text{esc}} = 0\text{ rad}$, evader Voronoi area $A_E \to 0$, radial error $|e_{d,i}| < 0.1\,R_{\text{enc}}$, angular spacing error $|e_{\varphi,i}| < 5^\circ$.

### 5.4 `PREDATOR-EVADE`
- **Bio-Inspiration:** *Halobates* Trafalgar wave (Treherne & Foster, 1981), *Dineutes* flash expansion quorum (Romey & Lamb, 2015), fish school fountain maneuver (Hall et al., 1986), *Apis dorsata* shimmering wave (Kastberger et al., 2014), and selfish-herd domain-of-danger compression (Hamilton, 1971; Viscido et al., 2002).
- **Math / Controller:** Synchronous double-buffered FSM (`CRUISE` $\to$ `FLASH` $\to$ `FOUNTAIN` $\to$ `CRUISE` with cooldown $\tau_{\text{cool}}$):
  - `FLASH` triggered if $\|\mathbf{x}_i - \mathbf{x}_p\|_2 < R_{\text{det}}$ OR $\sum_{j \in \mathcal{N}_i} \mathbb{I}(\text{state}_j = \text{FLASH}) \ge K_{\text{thresh}}$: radial burst $\mathbf{a}_i^{\text{FE}} = a_{\text{burst}} \operatorname{unit}(w_p \hat{\mathbf{u}}_{ip,\text{away}} + w_c \hat{\mathbf{u}}_{ic,\text{away}})$ for $\tau_{\text{FE}}$.
  - `FOUNTAIN` triggered if $R_{\text{det}} \le \|\mathbf{x}_i - \mathbf{x}_p\|_2 < R_{\text{fountain}}$: steer at $\pi - \theta_{\text{blind}}/2$ from $\hat{\mathbf{u}}_{ip}$ away from $\mathbf{v}_p$ (with 3D collinear fallback).
- **Switching / Trigger Conditions:** Entered from any mode upon direct threat detection ($< R_{\text{det}}$) or Trafalgar quorum ($\ge K_{\text{thresh}}$); returns to `FLOCK` or `CLUSTER/SHELTER` after threat clears and $\tau_{\text{cool}}$ expires.
- **Failure Modes:** False-alarm cascades if $K_{\text{thresh}} < 3$; oddity effect if one agent diverges in speed/appearance; multi-pursuer flank trapping during fountain split.
- **Key Metrics:** Survival rate, information wave speed $c_s > v_p$, false-alarm cascade rate $< 5\%$, re-coalescence time post-evasion, $C_{\text{col}} = 0$.

### 5.5 `CLUSTER/SHELTER`
- **Bio-Inspiration:** *Apis cerana japonica* heat-balling (Ono et al., 1995; Sugahara & Sakamoto, 2009), *Chironomus riparius* harmonic marker confinement (Kelley & Ouellette, 2013; Attanasi et al., 2014), and *Schistocerca gregaria* density-driven phase transition (Buhl et al., 2006).
- **Math / Controller:** Confined harmonic attraction toward shelter/marker $\mathbf{x}_0$ plus local velocity damping and steric repulsion:
  $$\mathbf{u}_i = -k_{\text{conf}}(\mathbf{x}_i - \mathbf{x}_0) - \gamma_{\text{damp}}\mathbf{v}_i + \mathbf{u}_i^{\text{rep}} + \boldsymbol{\xi}_i(t)$$
  with optional Couzin milling regime ($\Delta r_o$ tuned for high $m_{\text{group}}$, low $\Phi$) or Olfati-Saber $\alpha$-lattice packing around $\mathbf{x}_0$.
- **Switching / Trigger Conditions:** Triggered by low-battery/shelter command, adverse environmental gradient, or stationary station-keeping at marker $\mathbf{x}_0$. Exits to `FLOCK` or `COVERAGE/SEARCH` on mission resume.
- **Failure Modes:** Marker loss causes rapid diffusive dispersal; excessive density without steric repulsion causes collisions; milling deadlock if $\Delta r_o$ is too narrow to exit.
- **Key Metrics:** Mean radius of gyration $R_g$ bounded around $\mathbf{x}_0$, angular momentum $m_{\text{group}} \ge 0.7$ (if milling), zero collisions $C_{\text{col}} = 0$, local density $\rho_{\text{agent}}$ below hardware collision limit.

---

## 6. Metrics and Test Plan

### 6.1 Quantitative Metrics & Thresholds

| Metric | Formula | Target / Pass Threshold |
| :--- | :--- | :--- |
| Polarization | $\Phi = \frac{1}{N}\left\|\sum_{i=1}^N \hat{\mathbf{v}}_i\right\|$ | $\Phi > 0.80$ (`FLOCK` / parallel); $\Phi < 0.35$ (`CLUSTER` milling) |
| Angular Momentum | $m_{\text{group}} = \frac{1}{N}\left\|\sum_{i=1}^N \hat{\mathbf{r}}_{i,\text{cm}} \times \hat{\mathbf{v}}_i\right\|$ | $m_{\text{group}} > 0.65$ (`CLUSTER` torus) |
| Algebraic Connectivity | $\lambda_2(\mathbf{L})$ (second eigenvalue of $\mathbf{D}_{\text{deg}}-\mathbf{A}$) | $\lambda_2(\mathbf{L}) > 0$ (connected); $\|\tilde{\lambda}_2 - \lambda_2\| / \lambda_2 < 0.15$ |
| Voronoi Coverage Cost | $J_{\text{cov}} = \sum_i \int_{V_i} \|\mathbf{q}-\mathbf{x}_i\|_2^2 \phi_{\text{imp}}(\mathbf{q})\,d\mathbf{q}$ | Monotonic decrease; $\ge 90\%$ area covered |
| Encirclement Closure | $\theta_{\text{esc}} = 2\pi - \sum_i \theta_{\text{occ},i}$ (non-overlapping) | $\theta_{\text{esc}} = 0$, $|e_{d,i}| < 0.1 R_{\text{enc}}$ |
| Safety / Collisions | $C_{\text{col}}(t) = \sum_{i<j}\mathbb{I}(\|\mathbf{x}_i-\mathbf{x}_j\|_2 < 2 R_{\text{body}})$ | $C_{\text{col}}(t) = 0$ (Tier 2/3) |

### 6.2 Unit, Integration, and Benchmark Test Suite

1. **Unit Tests (Math & Audit Fixes):**
   - *Vicsek Noise Scaling:* Verify vectorial noise term scales with $v_0$ and no self-double-counting occurs; reproduce order-disorder transition near $\eta_c$ in 2D and 3D.
   - *Voronoi Gradient Sign:* 1D/2D analytical test ($x_E=0, x_P=2$) confirming $\partial A_E / \partial x_P > 0$ and $\mathbf{u}_P^* < 0$ (steers toward $E$); check $\mu_{\text{pe}} \to 1^-$ guard.
   - *Apollonius CCW `perp()`:* Verify `gap_fwd > gap_bwd` produces CCW tangential velocity around $E$.
   - *Spatial Hash & KD-Tree:* Exact parity with $O(N^2)$ brute-force neighbor search in 2D and 3D (including periodic minimum-image).
   - *RD Solver Stability:* Explicit FTCS respects $c_{\text{diff}} \le 1/(2 d_{\text{dim}})$; 2D ADI remains stable and non-negative for $c_{\text{diff}} = 10$ with implicit decay.
   - *Decentralized $\tilde{\lambda}_2$ & W-MSR:* Verify $\tilde{\lambda}_2$ matches centralized $\lambda_2(\mathbf{L})$ within 15% on random geometric graphs without nodal blow-up, and W-MSR rejects $F$ Byzantine nodes on $(2F+1)$-robust graphs.
2. **Integration Tests (Behavior Modes & Faults):**
   - *Mode Transitions:* `FLOCK` $\to$ `PREDATOR-EVADE` (`FLASH` quorum $K_{\text{thresh}}=4$ vs. false-alarm $K=1$) $\to$ `FLOCK` re-coalescence.
   - *Synchronous Double-Buffering:* Permuting agent index order produces identical trajectories within floating-point tolerance.
   - *Sim-to-Real Perturbations:* Inject UWB NLoS bias, packet loss $p_{\text{loss}}$, and delay $\tau < \pi/(2\lambda_{\max}(\mathbf{L}))$; verify graceful degradation.
3. **Performance Benchmarks:**
   - Scaling benchmarks across $N \in \{50, 500, 5000\}$ agents in `tests/test_benchmarks.py` and `docs/results/benchmark_stats.json` (plus neighbor-index scaling up to $N = 10{,}000$ in `tests/test_tier2.py`).

---

## 7. Open Questions & Unverified Items

- **Unverified / Speculative Items Carried Forward:**
  1. `06` Eq. 3.6: Logarithmic-Gaussian confusion-effect law $\sigma_{\text{err}}(N_{\text{vis}}) = \sigma_0 + \alpha\ln(N_{\text{vis}})$ is an abstract simulator parameterization (`[SPECULATIVE]`).
  2. `04` Sec. 7: 3D Apollonius spherical-cone solid-angle bound $\Omega_i = 2\pi(1-\sqrt{1-\mu_{\text{pe}}^2})$ and $4\pi/\Omega_i$ sphere-packing bound (`[UNVERIFIED]`).
  3. `04` Sec. 6: Isotropic Rocket viscous drag range $k_{\text{drag}} \in [0.1, 2.0]\text{ s}^{-1}$ (`[UNVERIFIED]`).
  4. `03` Sec. 6: Olfati-Saber critical damping heuristic $c_2^\alpha = 2\sqrt{c_1^\alpha}$ only damps a single Laplacian mode $\lambda_k(\mathbf{L}) = 1$ (`[UNVERIFIED]`).
  5. `01` Sec. 3: Heat-balling $\text{CO}_2$ accumulation/ventilation ODE and *A. dorsata* $0.317 \to 0.514\text{ m/s}$ percentage (`~41.5%` in `01` vs. `+62.1%` arithmetic) (`[SPECULATIVE]` / needs check against Kastberger et al., 2014).
  6. `08` Sec. 5: JAX static-shape neighbor-padding capacity `K_max` truncation risk (`[UNVERIFIED]`).
  7. **Contested Biology/Physics:** Mechanism of scale-free criticality in starlings/midges (true critical tuning vs. finite-size/environmental driving); degree of CFD/downwash fidelity needed for dense 3D quadrotor sim-to-real transfer.

---

## 8. Prioritized Build Backlog

### P0 — Core Engine, Spatial Index & Verified Math Primitives
1. **SoA State & Double-Buffered Stepper (`2D`/`3D`):** Contiguous `(N, d_dim)` arrays for positions, velocities, accelerations, and FSM states; synchronous commit.
2. **Spatial Indexing:** $O(N)$ uniform spatial hash grid (2D/3D, periodic minimum-image support) + $O(N\log N)$ KD-tree for topological $k_{\text{topo}}$-NN.
3. **Tier 1 & Tier 2 Physics Integrators:** Kinematic unit-vector/SLERP stepper + double-integrator symplectic Euler ($\Delta t \le 0.02\text{ s}$) with actuator/speed clamping.
4. **Core Unit Test Suite:** Automated tests for all Section 6.2 audit fixes (Vicsek $v_0$ noise, Voronoi gradient sign, Apollonius CCW `perp()`, spatial-index brute-force parity).

### P1 — Decentralized Sensing, RD Fields & Behavior Modes
5. **Eulerian Reaction-Diffusion Layer:** Multi-flavor 2D/3D grid with sub-stepped FTCS, 2D ADI (implicit decay on diagonal), bilinear/trilinear gradient sampling, and CFL guard.
6. **Decentralized Controller & Comm Layer:** Per-agent isolated state dicts, UWB DS-TWR + NLoS bias, async delayed message queue, W-MSR Byzantine filter, and consensus-normalized $\tilde{\lambda}_2$ estimator ($\gamma_{\text{pi}} < 1/d_{\max}$).
7. **All 5 Behavior Modes:** Implement `FLOCK`, `COVERAGE/SEARCH`, `ENCIRCLE-A-MOVING-POINT`, `PREDATOR-EVADE`, and `CLUSTER/SHELTER` with FSM transitions and SDF obstacle $\beta$-projections.
8. **Observer Metrics Pipeline:** Real-time logging of $\Phi$, $m_{\text{group}}$, $\lambda_2(\mathbf{L})$, $J_{\text{cov}}$, $\theta_{\text{esc}}$, and $C_{\text{col}}$.

### P2 — Tier 3 Fidelity, Sparse 3D & Benchmarks
9. **Tier 3 6-DOF & Downwash Bridge:** `gym-pybullet-drones` / ROS 2 Gazebo adapter with ellipsoidal downwash exclusion zones (`08`).
10. **Lagrangian SPH / Agent-Carried Pheromones:** Sparse 3D stigmergy backend for large domains where Eulerian grids exceed memory budgets (`05`).
11. **Sim-to-Real & Fault-Injection Benchmarks:** Automated sweeps over packet loss, delay bounds, $F$ Byzantine agents, and pseudo-reality perturbations (`07`, `08`).
