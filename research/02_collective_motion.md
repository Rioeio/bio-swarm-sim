# Collective Motion Models for Bio-Inspired Multi-Agent Swarms

**Scope:** Academic and civilian swarm robotics simulation (non-military).  
**Status Tags:** `[ESTABLISHED]` = replicated consensus; `[CONTESTED]` = active methodological or empirical debate; `[SPECULATIVE]` = theoretical/untested in large-scale physical swarms.

---

## 1) Summary

Collective motion models explain how local, decentralized interactions among self-propelled agents produce macroscopic order—flocks, schools, and rotating tori—without centralized control (Vicsek et al., 1995, *Phys. Rev. Lett.*, `doi:10.1103/PhysRevLett.75.1226`; Couzin et al., 2002, *J. Theor. Biol.*, `doi:10.1006/jtbi.2002.3065`) `[ESTABLISHED]`. Across scales, six foundational frameworks anchor the literature: (1) Reynolds Boids (1987, *SIGGRAPH*, `doi:10.1145/37402.37406`) introduced separation, alignment, and cohesion heuristics; (2) the Vicsek model (1995) formalized minimal alignment under noise; (3) the Couzin zonal model (2002) mapped concentric metric shells and blind angles to four dynamical regimes; (4) the Cucker–Smale model (2007, *IEEE Trans. Autom. Control*, `doi:10.1109/TAC.2007.895842`) established rigorous algebraic conditions for velocity consensus; (5) Toner–Tu hydrodynamic theory (1995, *Phys. Rev. Lett.*, `doi:10.1103/PhysRevLett.75.4326`; 1998, *Phys. Rev. E*, `doi:10.1103/PhysRevE.58.4828`) proved true long-range orientational order in 2D nonequilibrium active matter; and (6) topological/Voronoi interaction models (Ballerini et al., 2008, *PNAS*, `doi:10.1073/pnas.0711437105`; Ginelli & Chaté, 2010, *Phys. Rev. Lett.*, `doi:10.1103/PhysRevLett.105.168103`) showed that metric-free neighbor selection suppresses density instabilities.

---

## 2) Key Findings

### 2.1 Vicsek Model (1995): Noise, Phase-Transition Order, and Finite-Size Effects
* **Minimal Alignment Dynamics:** Point particles move at constant speed $v_0$ and update headings to match the average velocity of neighbors within metric radius $R$ plus noise $\eta$ (Vicsek et al., 1995, *Phys. Rev. Lett.*, `doi:10.1103/PhysRevLett.75.1226`) `[ESTABLISHED]`.
* **Scalar vs. Vectorial Noise:** Scalar (angular) noise perturbs the mean neighbor angle directly, whereas vectorial (extrinsic) noise adds a random vector to the neighbor velocity sum prior to normalization (Grégoire & Chaté, 2004, *Phys. Rev. Lett.*, `doi:10.1103/PhysRevLett.92.025702`; Chaté et al., 2008, *Phys. Rev. E*, `doi:10.1103/PhysRevE.77.046113`) `[ESTABLISHED]`.
* **Phase-Transition Order (First-Order vs. Continuous):** Vicsek et al. (1995) originally reported a continuous second-order transition `[CONTESTED]`. Grégoire & Chaté (2004, *Phys. Rev. Lett.*, `doi:10.1103/PhysRevLett.92.025702`) and Chaté et al. (2008, *Phys. Rev. E*, `doi:10.1103/PhysRevE.77.046113`) demonstrated that in the asymptotic large-system limit ($L \gg \Lambda_c$), both vectorial and scalar noise models exhibit a **discontinuous (first-order-like)** transition characterized by phase coexistence, hysteresis, negative Binder cumulant dips, and high-density traveling bands `[ESTABLISHED]`.
* **Finite-Size Effects:** On small domains ($L < \Lambda_c$), traveling bands cannot form and the transition *appears* continuous; because the instability wavelength $\Lambda_c$ is much larger under scalar noise than vectorial noise, finite-size artifacts persist to larger $N$ under scalar noise (Chaté et al., 2008, *Phys. Rev. E*, `doi:10.1103/PhysRevE.77.046113`; Baglietto & Albano, 2009, *Phys. Rev. E*, `doi:10.1103/PhysRevE.80.050103`; Ginelli, 2016, *Eur. Phys. J. Spec. Top.*, `doi:10.1140/epjst/e2016-60066-8`) `[ESTABLISHED]`. Some studies argue that specific update rules or forward-vs-backward updates can restore continuous transitions (Aldana et al., 2007, *Phys. Rev. Lett.*, `doi:10.1103/PhysRevLett.98.095702`) `[CONTESTED]`.

### 2.2 Couzin Zonal Model (2002)
* **Hierarchical Concentric Zones:** Agents partition space into three non-overlapping shells—Zone of Repulsion ($r_r$), Zone of Orientation ($r_o$), and Zone of Attraction ($r_a$)—excluding a rear blind angle $\alpha_b$ (Couzin et al., 2002, *J. Theor. Biol.*, `doi:10.1006/jtbi.2002.3065`) `[ESTABLISHED]`. Repulsion strictly overrides orientation and attraction to prevent collisions (Couzin et al., 2002) `[ESTABLISHED]`.
* **Four Collective Regimes:** Varying the orientation width $\Delta r_o = r_o - r_r$ and attraction width $\Delta r_a = r_a - r_o$ yields four emergent regimes measured by group polarization $p_{\text{group}}$ and angular momentum $m_{\text{group}}$ (Couzin et al., 2002, *J. Theor. Biol.*, `doi:10.1006/jtbi.2002.3065`) `[ESTABLISHED]`:
  1. **Swarm:** High density, low $p_{\text{group}}$, low $m_{\text{group}}$ (disordered aggregation when $\Delta r_o$ is small).
  2. **Torus (Milling):** Low $p_{\text{group}}$, high $m_{\text{group}}$ (agents rotate around an empty core at intermediate $\Delta r_o$ and sufficient $\Delta r_a$ with blind angle).
  3. **Dynamic Parallel Group:** High $p_{\text{group}}$, low $m_{\text{group}}$, mobile and shape-shifting.
  4. **Highly Parallel Group:** Very high $p_{\text{group}} \to 1$, low $m_{\text{group}}$, rigid aligned formation.
* **Hysteresis & Collective Memory:** Transitions between torus and parallel regimes exhibit hysteresis, meaning group history acts as a form of collective memory (Couzin et al., 2002, *J. Theor. Biol.*, `doi:10.1006/jtbi.2002.3065`) `[ESTABLISHED]`.

### 2.3 Cucker–Smale Model (2007)
* **Distance-Weighted Velocity Consensus:** Unlike Vicsek's fixed-speed normalization, Cucker–Smale models second-order acceleration toward neighbors weighted by an algebraically decaying communication kernel $\psi(\|x_j - x_i\|)$ (Cucker & Smale, 2007, *IEEE Trans. Autom. Control*, `doi:10.1109/TAC.2007.895842`) `[ESTABLISHED]`.
* **Unconditional vs. Conditional Flocking:** When the decay exponent satisfies $\beta < 1/2$, **unconditional flocking** occurs: all velocities converge exponentially to the mean velocity and inter-agent distances remain uniformly bounded for *any* initial positions and velocities (Cucker & Smale, 2007, *IEEE Trans. Autom. Control*, `doi:10.1109/TAC.2007.895842`) `[ESTABLISHED]`. When $\beta \ge 1/2$, **conditional flocking** occurs: flocking is guaranteed only if initial velocity dispersion is sufficiently small relative to initial spatial diameter; otherwise the flock can fragment (Cucker & Smale, 2007) `[ESTABLISHED]`.

### 2.4 Reynolds Boids (1987)
* **Three Steering Behaviors:** Flocking animation emerges from summing three local steering forces: **Separation** (steer away from crowded local flockmates), **Alignment** (steer toward average heading of local flockmates), and **Cohesion** (steer toward average position/center of mass of local flockmates), subject to maximum speed and acceleration clamping (Reynolds, 1987, *ACM SIGGRAPH Comput. Graph.*, `doi:10.1145/37402.37406`) `[ESTABLISHED]`.
* **Extensibility:** Boids provides a modular architectural template for obstacle avoidance and goal-seeking via prioritized acceleration allocation (Reynolds, 1987) `[ESTABLISHED]`.

### 2.5 Toner–Tu Hydrodynamic Theory (1995, 1998)
* **Continuum Equations without Galilean Invariance:** Coarse-graining Vicsek-class flocks yields a continuity equation for density $\rho(\mathbf{r},t)$ and a Navier–Stokes-like velocity equation for $\mathbf{v}(\mathbf{r},t)$ that breaks Galilean invariance due to momentum exchange with a background substrate/fluid, introducing three independent convective nonlinearities $\lambda_1, \lambda_2, \lambda_3$ and a Landau-type active propulsion term $(\alpha - \beta|\mathbf{v}|^2)\mathbf{v}$ (Toner & Tu, 1995, *Phys. Rev. Lett.*, `doi:10.1103/PhysRevLett.75.4326`; Toner & Tu, 1998, *Phys. Rev. E*, `doi:10.1103/PhysRevE.58.4828`) `[ESTABLISHED]`.
* **Evading Mermin–Wagner in 2D:** In thermal equilibrium, the Mermin–Wagner theorem forbids spontaneous breaking of continuous rotational symmetry in $d \le 2$ `[ESTABLISHED]`. Toner & Tu (1995, 1998) proved that nonequilibrium self-advection couples density and orientation fluctuations, making nonlinearities relevant for $d < 4$ and stabilizing **true long-range orientational order in 2D** alongside **giant number fluctuations** ($\Delta N \sim N^\alpha$ with $\alpha > 1/2$) `[ESTABLISHED]`.

### 2.6 Topological vs. Metric vs. Voronoi Neighbors
* **Topological Distance in Starlings:** Field reconstruction of European starling (*Sturnus vulgaris*) flocks ($N \approx 400\text{–}2600$) showed each bird interacts with a fixed topological number of nearest neighbors ($n_c \approx 6\text{–}7$), independent of flock density, rather than all neighbors within a fixed metric radius (Ballerini et al., 2008, *PNAS*, `doi:10.1073/pnas.0711437105`) `[ESTABLISHED]`. Topological interactions preserve flock cohesion under predator-induced density changes (Ballerini et al., 2008) `[ESTABLISHED]`.
* **Voronoi Tessellation:** Metric-free alignment with **Voronoi neighbors** (Delaunay dual) suppresses the high-density traveling bands and phase separation characteristic of metric Vicsek models, yielding more homogeneous ordered phases (Ginelli & Chaté, 2010, *Phys. Rev. Lett.*, `doi:10.1103/PhysRevLett.105.168103`) `[ESTABLISHED]`.
* **Visual Sensory Networks:** Empirical tracking of fish schools indicates that visual occlusion and angular subtense—which correlate with Voronoi/topological structure at moderate densities—govern information transfer more accurately than pure metric or $k$-NN rules (Strandburg-Peshkin et al., 2013, *Curr. Biol.*, `doi:10.1016/j.cub.2013.07.059`) `[CONTESTED]`.

---

## 3) Equations (with Symbol Definitions and Units)

### 3.1 Vicsek Model (2D Discrete-Time)
**Position update** (Vicsek et al., 1995, `doi:10.1103/PhysRevLett.75.1226`):
$$\mathbf{x}_i(t + \Delta t) = \mathbf{x}_i(t) + \mathbf{v}_i(t)\,\Delta t$$

**Scalar (angular) noise heading update** (Vicsek et al., 1995):
$$\theta_i(t + \Delta t) = \operatorname{arg}\!\left(\sum_{j \in S_i(t)} e^{i\theta_j(t)}\right) + \xi_i(t), \quad \xi_i(t) \sim \mathcal{U}\!\left[-\frac{\eta}{2}, \frac{\eta}{2}\right]$$

**Vectorial noise velocity update** (Grégoire & Chaté, 2004, `doi:10.1103/PhysRevLett.92.025702`; Chaté et al., 2008, `doi:10.1103/PhysRevE.77.046113`):
$$\mathbf{v}_i(t + \Delta t) = v_0 \frac{\sum_{j \in S_i(t)} \mathbf{v}_j(t) + \eta\, n_i(t)\, \boldsymbol{\zeta}_i(t)}{\left\|\sum_{j \in S_i(t)} \mathbf{v}_j(t) + \eta\, n_i(t)\, \boldsymbol{\zeta}_i(t)\right\|}$$

* $\mathbf{x}_i(t) \in \mathbb{R}^2$ (or $\mathbb{R}^3$): position of agent $i$ $[\text{m}$ or $\text{BL}$ (body lengths)$]$.
* $\mathbf{v}_i(t) = v_0(\cos\theta_i, \sin\theta_i)$: velocity vector with constant speed $v_0$ $[\text{m/s}$ or $\text{BL/s}]$.
* $S_i(t) = \{j : \|\mathbf{x}_j(t) - \mathbf{x}_i(t)\| \le R\}$: metric neighborhood (including $i$), $n_i(t) = |S_i(t)|$ $[\text{dimensionless}]$.
* $R$: interaction radius $[\text{m}$ or $\text{BL}]$.
* $\eta \in [0, 2\pi]$ (scalar) or $[0, 1]$ (normalized): noise amplitude $[\text{rad}$ or $\text{dimensionless}]$.
* $\boldsymbol{\zeta}_i(t)$: random unit vector uniformly distributed on $S^{d-1}$ $[\text{dimensionless}]$.
* $\Delta t$: discrete time step $[\text{s}]$.

### 3.2 Couzin Zonal Model (3D/2D)
For neighbors $j \neq i$ outside the rear blind cone (angular offset $< \pi - \alpha_b/2$ from $\hat{\mathbf{v}}_i$) (Couzin et al., 2002, `doi:10.1006/jtbi.2002.3065`):

$$\mathbf{d}_i(t + \Delta t) = \begin{cases}
-\displaystyle\sum_{j \in Z_r(i)} \frac{\mathbf{x}_j - \mathbf{x}_i}{\|\mathbf{x}_j - \mathbf{x}_i\|}, & \text{if } Z_r(i) \neq \emptyset \\[10pt]
\displaystyle\sum_{j \in Z_o(i)} \frac{\mathbf{v}_j}{\|\mathbf{v}_j\|} + \sum_{j \in Z_a(i)} \frac{\mathbf{x}_j - \mathbf{x}_i}{\|\mathbf{x}_j - \mathbf{x}_i\|}, & \text{if } Z_r(i) = \emptyset \text{ and } Z_o(i) \cup Z_a(i) \neq \emptyset \\[10pt]
\hat{\mathbf{v}}_i(t), & \text{otherwise}
\end{cases}$$

Desired unit direction $\hat{\mathbf{d}}_i = \mathbf{d}_i / \|\mathbf{d}_i\|$ is perturbed by spherical/angular Gaussian noise $\mathcal{N}(0, \sigma^2)$ and clamped by maximum turn angle $\theta_{\max}\Delta t$ per step, then $\mathbf{x}_i(t+\Delta t) = \mathbf{x}_i(t) + s\,\hat{\mathbf{v}}_i(t+\Delta t)\,\Delta t$ (Couzin et al., 2002).

* $Z_r, Z_o, Z_a$: sets of visible neighbors in $(0, r_r]$, $(r_r, r_o]$, and $(r_o, r_a]$ respectively; $r_r, r_o, r_a$ $[\text{BL}$ or $\text{m}]$.
* $s$: constant cruise speed $[\text{BL/s}$ or $\text{m/s}]$.
* $\theta_{\max}$: maximum angular turning rate $[\text{rad/s}$ or $\text{deg/s}]$.
* $\sigma$: angular noise standard deviation $[\text{rad}]$.
* $\alpha_b$: rear blind angle $[\text{deg}$ or $\text{rad}]$ (perception field $2\pi - \alpha_b$).

### 3.3 Cucker–Smale Model
Continuous-time second-order ODEs (Cucker & Smale, 2007, `doi:10.1109/TAC.2007.895842`):
$$\frac{d\mathbf{x}_i}{dt} = \mathbf{v}_i, \qquad \frac{d\mathbf{v}_i}{dt} = \frac{K}{N} \sum_{j=1}^N \psi(\|\mathbf{x}_j - \mathbf{x}_i\|)(\mathbf{v}_j - \mathbf{v}_i)$$
$$\psi(r) = \frac{1}{(\sigma^2 + r^2)^\beta} \quad (\text{canonical } \sigma = 1)$$

* $\mathbf{x}_i, \mathbf{v}_i \in \mathbb{R}^d$: position $[\text{m}]$ and velocity $[\text{m/s}]$.
* $K > 0$: alignment coupling strength $[\text{s}^{-1}]$.
* $\sigma > 0$: spatial regularization scale $[\text{m}]$ (often normalized $\sigma = 1$).
* $\beta \ge 0$: communication decay exponent $[\text{dimensionless}]$ ($\beta < 1/2$ unconditional flocking; $\beta \ge 1/2$ conditional flocking).

### 3.4 Reynolds Boids
Desired steering acceleration $\mathbf{a}_i$ (Reynolds, 1987, `doi:10.1145/37402.37406`):
$$\mathbf{a}_i = \operatorname{clip}\!\left(w_{\text{sep}}\mathbf{F}_{\text{sep},i} + w_{\text{ali}}\mathbf{F}_{\text{ali},i} + w_{\text{coh}}\mathbf{F}_{\text{coh},i},\; a_{\max}\right)$$
$$\mathbf{F}_{\text{sep},i} = \frac{1}{|N_{\text{sep}}|}\sum_{j \in N_{\text{sep}}} \frac{\mathbf{x}_i - \mathbf{x}_j}{\|\mathbf{x}_i - \mathbf{x}_j\|^2}, \quad \mathbf{F}_{\text{ali},i} = \left(\frac{1}{|N_i|}\sum_{j \in N_i}\mathbf{v}_j\right) - \mathbf{v}_i, \quad \mathbf{F}_{\text{coh},i} = \left(\frac{1}{|N_i|}\sum_{j \in N_i}\mathbf{x}_j\right) - \mathbf{x}_i$$

* $w_{\text{sep}}, w_{\text{ali}}, w_{\text{coh}}$: behavioral weights $[\text{s}^{-2}$ or $\text{s}^{-1}$ depending on force normalization$]$.
* $a_{\max}$: maximum steering acceleration $[\text{m/s}^2]$; speed is clamped to $v \in [v_{\min}, v_{\max}]$ $[\text{m/s}]$.

### 3.5 Toner–Tu Hydrodynamic Equations
Continuity and momentum equations in $d$ dimensions (Toner & Tu, 1998, `doi:10.1103/PhysRevE.58.4828`):
$$\partial_t \rho + \nabla \cdot (\rho \mathbf{v}) = 0$$
$$\partial_t \mathbf{v} + \lambda_1 (\mathbf{v} \cdot \nabla)\mathbf{v} + \lambda_2 (\nabla \cdot \mathbf{v})\mathbf{v} + \lambda_3 \nabla(|\mathbf{v}|^2) = (\alpha - \beta|\mathbf{v}|^2)\mathbf{v} - \nabla P(\rho) - \mathbf{v}(\mathbf{v}\cdot\nabla P_2(\rho, |\mathbf{v}|)) + D_B \nabla(\nabla\cdot\mathbf{v}) + D_T \nabla^2\mathbf{v} + D_2 (\mathbf{v}\cdot\nabla)^2\mathbf{v} + \mathbf{f}$$

* $\rho(\mathbf{r}, t)$: local number density field $[\text{m}^{-d}]$.
* $\mathbf{v}(\mathbf{r}, t)$: coarse-grained velocity field $[\text{m/s}]$.
* $\lambda_1, \lambda_2, \lambda_3$: non-Galilean convective coefficients $[\text{dimensionless}]$.
* $\alpha$: linear active pumping/damping coefficient $[\text{s}^{-1}]$ ($\alpha > 0$ drives ordered speed $v_0 = \sqrt{\alpha/\beta}$).
* $\beta$: nonlinear saturation coefficient $[\text{s/m}^2]$.
* $P, P_2$: isotropic and anisotropic pressure functions $[\text{m}^2/\text{s}^2$, $\text{dimensionless}]$.
* $D_B, D_T, D_2$: bulk, shear, and anisotropic viscosities $[\text{m}^2/\text{s}]$.
* $\mathbf{f}(\mathbf{r}, t)$: zero-mean Gaussian spatiotemporal noise $[\text{m/s}^2]$.

---

## 4) Algorithm Pseudocode

### 4.1 Unified Discrete-Time Swarm Step (Supports Vicsek, Couzin, Boids, Cucker–Smale)
```text
FUNCTION StepSwarm(agents, model_type, neighbor_mode, params, dt):
  // 1. Spatial index for neighbor lookup
  IF neighbor_mode == "metric":
    index = BuildUniformGridOrKDTree(agents.positions, cell_size=params.R_max)
  ELSE IF neighbor_mode == "topological_knn":
    index = BuildKDTree(agents.positions)
  ELSE IF neighbor_mode == "voronoi":
    neighbors_map = ComputeDelaunayNeighbors(agents.positions) // periodic or bounded

  new_positions = []
  new_velocities = []

  // 2. Synchronous update over all agents i = 1..N
  FOR i IN 0 .. len(agents) - 1:
    nbrs = QueryNeighbors(i, agents, index, neighbor_mode, params)
    nbrs = FilterBlindAngle(i, nbrs, params.blind_angle) // if Couzin/visual

    IF model_type == "vicsek":
      sum_v = SUM(agents[j].vel for j in nbrs) + agents[i].vel
      IF params.noise_type == "vectorial":
        v_dir = Normalize(sum_v + params.eta * len(nbrs) * RandomUnitVector(d))
      ELSE: // scalar noise
        v_dir = RotateByRandomAngle(Normalize(sum_v), params.eta)
      v_next = params.v0 * v_dir

    ELSE IF model_type == "couzin":
      Z_r = [j for j in nbrs if dist(i, j) <= params.r_r]
      IF len(Z_r) > 0:
        d_des = -SUM(Normalize(agents[j].pos - agents[i].pos) for j in Z_r)
      ELSE:
        Z_o = [j for j in nbrs if params.r_r < dist(i, j) <= params.r_o]
        Z_a = [j for j in nbrs if params.r_o < dist(i, j) <= params.r_a]
        d_des = SUM(Normalize(agents[j].vel) for j in Z_o)
              + SUM(Normalize(agents[j].pos - agents[i].pos) for j in Z_a)
        IF len(Z_o) + len(Z_a) == 0: d_des = Normalize(agents[i].vel)
      d_noisy = AddAngularGaussianNoise(Normalize(d_des), params.sigma)
      v_dir = SlerpClampTurn(Normalize(agents[i].vel), d_noisy, params.theta_max * dt)
      v_next = params.s * v_dir

    ELSE IF model_type == "cucker_smale":
      acc = (params.K / len(agents)) * SUM(
              ((params.sigma^2 + dist_sq(i, j))^(-params.beta)) * (agents[j].vel - agents[i].vel)
              for j in 0 .. len(agents) - 1)
      v_next = agents[i].vel + acc * dt

    ELSE IF model_type == "boids":
      acc = ClipNorm(params.w_sep * F_sep(i, nbrs)
                   + params.w_ali * F_ali(i, nbrs)
                   + params.w_coh * F_coh(i, nbrs), params.a_max)
      v_next = ClampSpeed(agents[i].vel + acc * dt, params.v_min, params.v_max)

    x_next = WrapOrBound(agents[i].pos + v_next * dt, params.domain)
    new_positions.append(x_next)
    new_velocities.append(v_next)

  CommitSynchronous(agents, new_positions, new_velocities)
```

---

## 5) Known Limitations & Failure Modes

* **Metric Dispersion & Fragmentation:** Pure metric alignment (Vicsek without cohesion) loses group cohesion near the order-disorder transition and fragments in unbounded space (Grégoire & Chaté, 2004, *Phys. Rev. Lett.*, `doi:10.1103/PhysRevLett.92.025702`) `[ESTABLISHED]`.
* **Traveling Band Instabilities:** Metric Vicsek models form dense, unstable solitary bands near $\eta_c$, causing strong density heterogeneity rather than uniform flocking (Chaté et al., 2008, *Phys. Rev. E*, `doi:10.1103/PhysRevE.77.046113`) `[ESTABLISHED]`.
* **Cucker–Smale Collisions & Unbounded Dispersion:** Standard Cucker–Smale lacks short-range repulsion (allowing inter-agent collisions) and disperses permanently if $\beta \ge 1/2$ with insufficient initial alignment (Cucker & Smale, 2007, *IEEE Trans. Autom. Control*, `doi:10.1109/TAC.2007.895842`) `[ESTABLISHED]`.
* **$O(N^2)$ Scaling vs. Topological Cost:** Exact Cucker–Smale and naive metric queries scale as $O(N^2)$ `[ESTABLISHED]`; 3D Voronoi/Delaunay tessellation is $O(N \log N)$ to $O(N^2)$ worst-case and sensitive to degeneracies `[UNVERIFIED]`.
* **Blind-Angle Deadlocks & Milling:** Excessive rear blind angles ($\alpha_b$) or overly narrow $\Delta r_o$ trap Couzin swarms in persistent torus/milling states or cause rear-approach collisions (Couzin et al., 2002, *J. Theor. Biol.*, `doi:10.1006/jtbi.2002.3065`) `[ESTABLISHED]`.
* **Hydrodynamic Breakdown at Small $N$:** Toner–Tu continuum predictions assume large $N$ and long wavelengths; discrete finite-size effects dominate typical robotic swarms ($N \sim 10\text{–}100$) (Ginelli, 2016, *Eur. Phys. J. Spec. Top.*, `doi:10.1140/epjst/e2016-60066-8`) `[ESTABLISHED]`.

---

## 6) Parameter Ranges from Literature

| Model | Parameter | Typical / Literature Range | Source |
| :--- | :--- | :--- | :--- |
| **Vicsek (2D)** | Speed $v_0$ | $0.03\text{–}0.5$ (in units of $R/\Delta t$; e.g., $0.03$ in 1995, $0.5$ in 2008) | Vicsek et al., 1995 (`doi:10.1103/PhysRevLett.75.1226`); Chaté et al., 2008 (`doi:10.1103/PhysRevE.77.046113`) `[ESTABLISHED]` |
| **Vicsek (2D)** | Density $\rho_0 = N/L^2$ | $0.1\text{–}4.0$ particles/$R^2$ | Vicsek et al., 1995; Chaté et al., 2008 `[ESTABLISHED]` |
| **Vicsek (2D)** | Noise $\eta$ | $0.0\text{–}5.0$ rad (scalar) or $0.0\text{–}1.0$ (normalized vectorial) | Vicsek et al., 1995; Chaté et al., 2008 `[ESTABLISHED]` |
| **Couzin** | Group size $N$ | $100$ (baseline) | Couzin et al., 2002 (`doi:10.1006/jtbi.2002.3065`) `[ESTABLISHED]` |
| **Couzin** | Zone radii $r_r, r_o, r_a$ | $r_r = 1\text{ BL}$, $\Delta r_o \in [0, 15]\text{ BL}$ (e.g., $r_o \approx 3.5$), $r_a \approx 16\text{–}20\text{ BL}$ | Couzin et al., 2002 (`doi:10.1006/jtbi.2002.3065`) `[ESTABLISHED]` |
| **Couzin** | Speed $s$, turn rate $\theta_{\max}$, $\Delta t$ | $s = 3\text{ BL/s}$, $\Delta t = 0.1\text{ s}$, $\sigma = 0.05\text{–}0.1\text{ rad}$, field of view $270^\circ$ ($\alpha_b \approx 90^\circ$) | Couzin et al., 2002 (`doi:10.1006/jtbi.2002.3065`) `[ESTABLISHED]` |
| **Cucker–Smale** | Decay exponent $\beta$ | $\beta < 0.5$ (unconditional); $\beta \ge 0.5$ (conditional) | Cucker & Smale, 2007 (`doi:10.1109/TAC.2007.895842`) `[ESTABLISHED]` |
| **Topological** | Neighbor count $n_c$ | $6\text{–}7$ nearest neighbors (starlings) | Ballerini et al., 2008 (`doi:10.1073/pnas.0711437105`) `[ESTABLISHED]` |

---

## 7) Implementation Notes for a 2D/3D Simulator

1. **Spatial Hashing / Neighbor Acceleration:** Use a uniform spatial hash grid with cell size $\ge R_{\max}$ for metric queries ($O(N)$ average per step) and a $k$-d tree or bounded-radius search for topological $k$-NN (`Ballerini et al., 2008`, `doi:10.1073/pnas.0711437105`) `[UNVERIFIED]`.
2. **Synchronous vs. Asynchronous Updates:** Standard Vicsek and Couzin benchmarks assume synchronous updates (compute all $\mathbf{v}_i(t+\Delta t)$ from state at $t$, then commit) (Vicsek et al., 1995; Couzin et al., 2002) `[ESTABLISHED]`. Mixing synchronous and asynchronous updates shifts $\eta_c$ (Chaté et al., 2008, `doi:10.1103/PhysRevE.77.046113`) `[ESTABLISHED]`.
3. **3D Rotation & Turning Clamping:** In 3D Couzin/Boids, avoid Euler-angle gimbal lock by clamping turn rate via quaternion SLERP or Rodrigues' rotation formula around $\hat{\mathbf{v}}_i \times \hat{\mathbf{d}}_i$ `[UNVERIFIED]`.
4. **Periodic Boundary Conditions & Minimum-Image Convention:** For bulk phase-transition studies (Vicsek, Voronoi), wrap positions modulo $L$ and compute pairwise displacements using minimum-image convention $\Delta x \leftarrow \Delta x - L\,\operatorname{round}(\Delta x / L)$ (Chaté et al., 2008, `doi:10.1103/PhysRevE.77.046113`) `[ESTABLISHED]`.
5. **Order Parameters to Log:** Track polarization $p(t) = \frac{1}{N}\left\|\sum_{i=1}^N \hat{\mathbf{v}}_i(t)\right\|$, angular momentum/milling $m(t) = \frac{1}{N}\left\|\sum_{i=1}^N \hat{\mathbf{r}}_{i,\text{cm}}(t) \times \hat{\mathbf{v}}_i(t)\right\|$ (Couzin et al., 2002, `doi:10.1006/jtbi.2002.3065`), and Binder cumulant $G_L = 1 - \langle p^4 \rangle / (3\langle p^2 \rangle^2)$ to detect first-order vs. continuous transitions (Chaté et al., 2008, `doi:10.1103/PhysRevE.77.046113`) `[ESTABLISHED]`.
6. **System-Size Scaling:** To avoid finite-size artifacts in metric Vicsek simulations, verify $L \gg \Lambda_c$ (typically $L \ge 128\text{–}512\,R$ for vectorial noise, larger for scalar noise) (Chaté et al., 2008; Ginelli, 2016, `doi:10.1140/epjst/e2016-60066-8`) `[ESTABLISHED]`.

---

## 8) Reading List

1. **Reynolds, C. W. (1987).** Flocks, herds, and schools: A distributed behavioral model. *ACM SIGGRAPH Computer Graphics*, 21(4), 25–34. `doi:10.1145/37402.37406`
2. **Vicsek, T., Czirók, A., Ben-Jacob, E., Cohen, I., & Shochet, O. (1995).** Novel type of phase transition in a system of self-driven particles. *Physical Review Letters*, 75(6), 1226–1229. `doi:10.1103/PhysRevLett.75.1226`
3. **Toner, J., & Tu, Y. (1995).** Long-range order in a two-dimensional dynamical XY model: How birds fly together. *Physical Review Letters*, 75(23), 4326–4329. `doi:10.1103/PhysRevLett.75.4326`
4. **Toner, J., & Tu, Y. (1998).** Flocks, herds, and schools: A quantitative theory of flocking. *Physical Review E*, 58(4), 4828–4858. `doi:10.1103/PhysRevE.58.4828`
5. **Couzin, I. D., Krause, J., James, R., Ruxton, G. D., & Franks, N. R. (2002).** Collective memory and spatial sorting in animal groups. *Journal of Theoretical Biology*, 218(1), 1–11. `doi:10.1006/jtbi.2002.3065`
6. **Grégoire, G., & Chaté, H. (2004).** Onset of collective and cohesive motion. *Physical Review Letters*, 92(2), 025702. `doi:10.1103/PhysRevLett.92.025702`
7. **Aldana, M., Dossetti, V., Huepe, C., Kenkre, V. M., & Larralde, H. (2007).** Phase transitions in systems of self-propelled agents and related network models. *Physical Review Letters*, 98(9), 095702. `doi:10.1103/PhysRevLett.98.095702`
8. **Cucker, F., & Smale, S. (2007).** Emergent behavior in flocks. *IEEE Transactions on Automatic Control*, 52(5), 852–862. `doi:10.1109/TAC.2007.895842`
9. **Chaté, H., Ginelli, F., Grégoire, G., & Raynaud, F. (2008).** Collective motion of self-propelled particles interacting without cohesion. *Physical Review E*, 77(4), 046113. `doi:10.1103/PhysRevE.77.046113`
10. **Ballerini, M., et al. (2008).** Interaction ruling animal collective behavior depends on topological rather than metric distance: Evidence from a field study. *PNAS*, 105(4), 1232–1237. `doi:10.1073/pnas.0711437105`
11. **Baglietto, G., & Albano, E. V. (2009).** Nature of the order-disorder transition in the Vicsek model for the collective motion of self-propelled particles. *Physical Review E*, 80(5), 050103(R). `doi:10.1103/PhysRevE.80.050103`
12. **Ginelli, F., & Chaté, H. (2010).** Relevance of metric-free interactions in flocking phenomena. *Physical Review Letters*, 105(16), 168103. `doi:10.1103/PhysRevLett.105.168103`
13. **Strandburg-Peshkin, A., et al. (2013).** Visual sensory networks and effective information transfer in animal groups. *Current Biology*, 23(17), R709–R711. `doi:10.1016/j.cub.2013.07.059`
14. **Ginelli, F. (2016).** The physics of the Vicsek model. *The European Physical Journal Special Topics*, 225(11–12), 2099–2117. `doi:10.1140/epjst/e2016-60066-8`
