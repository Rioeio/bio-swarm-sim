# 08. Simulation and Software Landscape for Bio-Inspired Swarms

*(Scope: Simulation and civilian/academic swarm robotics only.)*

---

## 1) Summary

The swarm simulation landscape spans a spectrum from abstract, high-throughput agent-based models (ABMs) to high-fidelity multi-physics robotics engines. `[ESTABLISHED]` At the abstract end, frameworks such as NetLogo (Tisue & Wilensky, 2004), Mesa (Masad & Kazil, 2015), PySwarms (Miranda, 2018), and custom NumPy/Numba/JAX/Taichi engines simulate $10^3$–$10^6$ point-mass or double-integrator agents using $O(N)$ uniform spatial hashing (Green, 2010; Hu et al., 2019). `[ESTABLISHED]` At the robotics end, ARGoS (Pinciroli et al., 2012) achieves faster-than-real-time 2D-dynamics simulation of 10,000 wheeled robots via spatial partitioning and multi-engine threading, whereas Gazebo/ROS 2 (Koenig & Howard, 2004; Macenski et al., 2022), Webots (Michel, 2004), and `gym-pybullet-drones` (Panerati et al., 2021) provide 6-DOF rigid-body dynamics, sensor models, and downwash approximations for $10^1$–$10^2$ agents. `[ESTABLISHED]` Quantitative swarm evaluation relies on standardized order parameters—Vicsek polarization $\Phi$, Couzin angular momentum $m_{\text{group}}$, Fiedler algebraic connectivity $\lambda_2$, Voronoi coverage cost $H$, collision counts, and nearest-neighbor distance—to benchmark collective behavior and bridge the sim-to-real reality gap (Ligot & Birattari, 2020).

---

## 2) Key Findings

### 2.1 Existing Swarm Simulators
* **ARGoS (Multi-Engine Swarm Simulator):** `[ESTABLISHED]` Designed specifically for heterogeneous swarm robotics, ARGoS partitions the simulated arena into sub-spaces assigned to multiple parallel physics engines (e.g., 2D kinematics, 2D dynamics, 3D ODE) and decouples control threads from physics updates, simulating 10,000 wheeled robots at $0.6\times$ wall-clock time (40% faster than real time) using 16 threads (Pinciroli et al., 2012, *Swarm Intelligence*, `10.1007/s11721-012-0072-5`). In comparative benchmarks of 1–50 robots, ARGoS achieved the highest real-time factor (RTF) and lowest CPU/memory footprint in simple scenes (Pitonáková et al., 2018, *TAROS*, `10.1007/978-3-319-96728-8_30`).
* **Gazebo + ROS 2:** `[ESTABLISHED]` Gazebo provides 3D rigid-body dynamics (ODE, Bullet, DART, Simbody) with a client-server (`gzserver`/`gzclient`) split (Koenig & Howard, 2004, *IROS*, `10.1109/IROS.2004.1389727`), integrated into ROS 2 middleware via DDS for distributed multi-robot communication (Macenski et al., 2022, *Science Robotics*, `10.1126/scirobotics.abm6074`). In headless mode on complex 3D industrial meshes (~41,600 vertices), Gazebo outperformed ARGoS in RTF, though GUI rendering and small time-step requirements ($\Delta t = 10\text{ ms}$) limit large-swarm scaling (Pitonáková et al., 2018, *TAROS*, `10.1007/978-3-319-96728-8_30`).
* **Webots:** `[ESTABLISHED]` Webots is an ODE-based 3D mobile robot simulator supporting multi-sensor suites, realistic actuator models, and cross-compilation to hardware (Michel, 2004, *Int. J. Adv. Robot. Syst.*, `10.5772/5618`). Like Gazebo, its monolithic 3D rigid-body solver restricts practical real-time swarm sizes to tens of robots (Dias et al., 2021, *Sensors*, `10.3390/s21062062`).
* **gym-pybullet-drones:** `[ESTABLISHED]` Built on Bullet Physics and the OpenAI Gym API, `gym-pybullet-drones` models 6-DOF quadrotor rigid-body dynamics, motor RPMs, ground effect, and inter-agent aerodynamic downwash for multi-agent reinforcement learning (MARL) and control (Panerati et al., 2021, *IROS*, `10.1109/IROS51168.2021.9635857`).
* **Mesa (Python ABM):** `[ESTABLISHED]` Mesa provides modular agent schedulers, grid/continuous spaces, and browser visualization for Python-based agent-based modeling (Masad & Kazil, 2015, *SciPy*, `10.25080/Majora-7b98e3ed-009`; Kazil et al., 2020, *SBP-BRiMS*, `10.1007/978-3-030-61255-9_30`). Pure-Python object-oriented stepping incurs interpreter overhead for large continuous-space swarms `[UNVERIFIED — general Python loop overhead]`.
* **NetLogo:** `[ESTABLISHED]` NetLogo runs on the JVM with a synchronous "turtle-patch-link" paradigm, bridging education and complexity research for hundreds to thousands of 2D/3D agents (Tisue & Wilensky, 2004, *ICCS*, https://ccl.northwestern.edu/netlogo/).
* **PySwarms & Custom Array/GPU Boids Engines:** `[ESTABLISHED]` PySwarms implements vectorized NumPy Particle Swarm Optimization (PSO) topologies (Miranda, 2018, *JOSS*, `10.21105/joss.00433`). For custom Boids (Reynolds, 1987, *SIGGRAPH*, `10.1145/37402.37406`) and Vicsek/Couzin models, JIT/GPU ecosystems—Numba LLVM compilation (Lam et al., 2015, *LLVM '15*, `10.1145/2833157.2833162`), JAX `jit`/`vmap`/XLA (Bradbury et al., 2018, http://github.com/google/jax), and Taichi spatially sparse/GPU kernels (Hu et al., 2019, *ACM TOG*, `10.1145/3355089.3356506`)—replace per-agent Python objects with contiguous Structure-of-Arrays (SoA) tensors.

### 2.2 Physics Fidelity Levels
* **Point-Mass / Kinematic (First-Order):** `[ESTABLISHED]` Agents update positions directly from desired velocity headings at constant speed, as in the Vicsek (1995, *PRL*, `10.1103/PhysRevLett.75.1226`) and Couzin (2002, *J. Theor. Biol.*, `10.1006/jtbi.2002.3065`) models. Ideal for phase-transition and topological interaction studies, but ignores inertia and actuator limits.
* **Double-Integrator (Second-Order):** `[ESTABLISHED]` Agents obey $\ddot{\mathbf{p}}_i = \mathbf{u}_i$ (acceleration/force control), enabling rigorous Lyapunov stability, consensus, and collision-avoidance proofs (Olfati-Saber, 2006, *IEEE TAC*, `10.1109/TAC.2005.864190`).
* **6-DOF Rigid Body:** `[ESTABLISHED]` Incorporates mass, inertia tensor, Euler/quaternion attitude dynamics, and contact/friction constraints (Koenig & Howard, 2004, `10.1109/IROS.2004.1389727`; Panerati et al., 2021, `10.1109/IROS51168.2021.9635857`). Required for attitude-coupled platforms such as quadrotors, where high-level double-integrator planners are tracked by low-level 6-DOF controllers (Preiss et al., 2017, *ICRA*, `10.1109/ICRA.2017.7989376`).
* **Aerodynamic / Fluid-Structure Interaction:** `[CONTESTED]` While simplified analytical downwash ellipsoids/cylinders improve multi-quadrotor safety in dense 3D flight (Preiss et al., 2017, *arXiv:1704.04852*, `10.48550/arXiv.1704.04852`; Panerati et al., 2021, `10.1109/IROS51168.2021.9635857`), full CFD/fluid-structure coupling remains computationally prohibitive for swarms, and the degree of aerodynamic fidelity required for sim-to-real transfer depends strongly on agent spacing and Reynolds number `[UNVERIFIED — general CFD scaling]`.

### 2.3 Performance, Spatial Indexing & Scaling
* **Uniform Grid / Spatial Hashing ($O(N)$):** `[ESTABLISHED]` Dividing space into cells of width $h \ge r_{\text{int}}$ (interaction radius) and hashing cell coordinates $(p_x, p_y, p_z)$ into a finite table enables $O(N)$ neighbor queries (Teschner et al., 2003, *VMV*). On GPUs, rebuilding a sorted cell-index array via parallel radix sort every step avoids pointer chasing and scales to tens of thousands to millions of particles (Green, 2010, *NVIDIA CUDA Whitepaper*).
* **KD-Trees & BVHs ($O(N \log N)$):** `[ESTABLISHED]` Multidimensional binary search trees (KD-trees) support $O(N \log N)$ construction and $O(\log N)$ average-case range/k-NN queries, excelling when agent density is highly non-uniform or interaction radii vary widely (Bentley, 1975, *CACM*, `10.1145/361002.361007`). However, tree rebuilds/refits under rapid deformation or motion incur higher overhead than uniform spatial hashing (Teschner et al., 2003, *VMV*).

### 2.4 2D vs. 3D Trade-offs
* `[ESTABLISHED]` In 2D uniform grids, each agent checks $3^2 = 9$ neighboring cells, whereas 3D requires checking $3^3 = 27$ cells (3$\times$ stencil overhead) plus 3D rotation representations (quaternions/rotation matrices instead of scalar heading $\theta$) (Green, 2010, *NVIDIA CUDA Whitepaper*; Couzin et al., 2002, `10.1006/jtbi.2002.3065`).
* `[ESTABLISHED]` 3D aerial swarms introduce vertical coupling hazards—most notably rotor downwash, which creates asymmetric vertical exclusion zones (Preiss et al., 2017, `10.48550/arXiv.1704.04852`)—whereas 2D ground swarms face persistent planar congestion and physical contact friction (Pinciroli et al., 2012, `10.1007/s11721-012-0072-5`).

---

## 3) Equations (with Symbol Definitions and Units)

### 3.1 Physics Fidelity Models
1. **Kinematic / Vicsek Update** (Vicsek et al., 1995, *PRL*, `10.1103/PhysRevLett.75.1226`):
   $$\mathbf{p}_i(t + \Delta t) = \mathbf{p}_i(t) + v_0 \hat{\mathbf{v}}_i(t) \Delta t, \quad \theta_i(t + \Delta t) = \langle \theta_j(t) \rangle_{j \in \mathcal{N}_i(r)} + \Delta \theta_i$$
   * $\mathbf{p}_i \in \mathbb{R}^d$ ($d \in \{2,3\}$): position of agent $i$ ($\text{m}$).
   * $v_0$: constant speed ($\text{m s}^{-1}$); $\hat{\mathbf{v}}_i$: unit heading vector (dimensionless).
   * $\Delta t$: discrete time step ($\text{s}$); $\mathcal{N}_i(r)$: metric neighbor set within radius $r$ ($\text{m}$); $\Delta \theta_i \in [-\eta/2, \eta/2]$: angular noise ($\text{rad}$).

2. **Double-Integrator Dynamics** (Olfati-Saber, 2006, *IEEE TAC*, `10.1109/TAC.2005.864190`):
   $$\dot{\mathbf{p}}_i = \mathbf{v}_i, \quad \dot{\mathbf{v}}_i = \mathbf{u}_i$$
   * $\mathbf{v}_i \in \mathbb{R}^d$: velocity ($\text{m s}^{-1}$); $\mathbf{u}_i \in \mathbb{R}^d$: control acceleration ($\text{m s}^{-2}$).

3. **6-DOF Quadrotor Rigid-Body Dynamics** (Panerati et al., 2021, *IROS*, `10.1109/IROS51168.2021.9635857`):
   $$m \ddot{\mathbf{p}}_i = \mathbf{R}_i \mathbf{F}_{\text{thrust}, i} - m g \hat{\mathbf{e}}_3 + \mathbf{F}_{\text{drag}, i} + \mathbf{F}_{\text{dw}, i}, \quad \mathbf{J} \dot{\boldsymbol{\omega}}_i = \boldsymbol{\tau}_i - \boldsymbol{\omega}_i \times (\mathbf{J} \boldsymbol{\omega}_i)$$
   * $m$: mass ($\text{kg}$); $\mathbf{R}_i \in SO(3)$: body-to-world rotation matrix (dimensionless); $g$: gravitational acceleration ($\text{m s}^{-2}$).
   * $\mathbf{F}_{\text{thrust}, i}, \mathbf{F}_{\text{drag}, i}, \mathbf{F}_{\text{dw}, i}$: thrust, drag, and downwash forces ($\text{N}$).
   * $\mathbf{J} \in \mathbb{R}^{3 \times 3}$: inertia tensor ($\text{kg m}^2$); $\boldsymbol{\omega}_i$: angular velocity ($\text{rad s}^{-1}$); $\boldsymbol{\tau}_i$: body torque ($\text{N m}$).

### 3.2 Spatial Hashing Function
(Teschner et al., 2003, *VMV*):
$$\operatorname{hash}(c_x, c_y, c_z) = \big((c_x \cdot p_1) \oplus (c_y \cdot p_2) \oplus (c_z \cdot p_3)\big) \bmod n_{\text{table}}$$
* $c_x, c_y, c_z \in \mathbb{Z}$: integer grid cell coordinates $\lfloor p_k / h \rfloor$ for cell width $h$ ($\text{m}$).
* $p_1, p_2, p_3$: large distinct prime integers (e.g., $73856093, 19349663, 83492791$) (dimensionless).
* $\oplus$: bitwise XOR; $n_{\text{table}}$: hash table size (dimensionless).

### 3.3 Swarm Evaluation Metrics
1. **Vicsek Polarization Order Parameter $\Phi$** (Vicsek et al., 1995, `10.1103/PhysRevLett.75.1226`; Couzin et al., 2002, `10.1006/jtbi.2002.3065`):
   $$\Phi = \frac{1}{N} \left\| \sum_{i=1}^{N} \frac{\mathbf{v}_i}{\|\mathbf{v}_i\|} \right\| \in [0, 1]$$
   * $N$: number of agents (dimensionless); $\mathbf{v}_i$: velocity of agent $i$ ($\text{m s}^{-1}$). $\Phi \to 1$ indicates aligned flocking; $\Phi \to 0$ indicates disordered or milling motion.

2. **Group Angular Momentum $m_{\text{group}}$** (Couzin et al., 2002, *J. Theor. Biol.*, `10.1006/jtbi.2002.3065`):
   $$m_{\text{group}} = \frac{1}{N} \left\| \sum_{i=1}^{N} \hat{\mathbf{r}}_{i,\text{cm}} \times \hat{\mathbf{v}}_i \right\| \in [0, 1], \quad \hat{\mathbf{r}}_{i,\text{cm}} = \frac{\mathbf{p}_i - \mathbf{p}_{\text{cm}}}{\|\mathbf{p}_i - \mathbf{p}_{\text{cm}}\|}$$
   * $\mathbf{p}_{\text{cm}} = \frac{1}{N}\sum_{i=1}^N \mathbf{p}_i$: swarm centroid ($\text{m}$); $\hat{\mathbf{r}}_{i,\text{cm}}, \hat{\mathbf{v}}_i$: unit relative position and velocity vectors (dimensionless). High $m_{\text{group}}$ with low $\Phi$ characterizes a torus/milling state.

3. **Algebraic Connectivity $\lambda_2$ (Fiedler Value)** (Fiedler, 1973, *Czech. Math. J.*, `10.21136/CMJ.1973.101168`; Zavlanos et al., 2011, *Proc. IEEE*, `10.1109/JPROC.2011.2157884`):
   $$\mathbf{L} = \mathbf{D} - \mathbf{A}, \quad 0 = \lambda_1 \le \lambda_2(\mathbf{L}) \le \dots \le \lambda_N(\mathbf{L})$$
   * $\mathbf{A} \in \mathbb{R}^{N \times N}$: adjacency matrix of the communication/sensing graph (dimensionless); $\mathbf{D}$: degree matrix; $\mathbf{L}$: graph Laplacian. $\lambda_2(\mathbf{L}) > 0$ if and only if the swarm graph is connected.

4. **Voronoi Area Coverage Cost $H$** (Cortés et al., 2004, *IEEE TRA*, `10.1109/TRA.2004.824698`):
   $$H(\mathbf{p}_1, \dots, \mathbf{p}_N) = \sum_{i=1}^{N} \int_{V_i} \|\mathbf{q} - \mathbf{p}_i\|^2 \phi(\mathbf{q})\, d\mathbf{q}$$
   * $V_i$: Voronoi cell of agent $i$ ($\text{m}^d$); $\mathbf{q} \in Q$: domain point ($\text{m}$); $\phi(\mathbf{q})$: spatial density/importance weighting ($\text{m}^{-d}$ or $\text{s}^{-1}\text{m}^{-d}$); units of $H$ are $\text{m}^2$ when $\int_Q \phi(\mathbf{q})\,d\mathbf{q} = 1$.

5. **Collision Count $C_{\text{col}}$ & Mean Nearest-Neighbor Distance $\bar{d}_{\text{nn}}$** `[ESTABLISHED]`:
   $$C_{\text{col}}(t) = \sum_{i < j} \mathbb{I}\big(\|\mathbf{p}_i(t) - \mathbf{p}_j(t)\| < 2 R_{\text{body}}\big), \quad \bar{d}_{\text{nn}}(t) = \frac{1}{N}\sum_{i=1}^{N} \min_{j \neq i} \|\mathbf{p}_i(t) - \mathbf{p}_j(t)\|$$
   * $R_{\text{body}}$: agent collision radius ($\text{m}$); $\bar{d}_{\text{nn}}$ ($\text{m}$) measures spatial cohesion (Olfati-Saber, 2006, `10.1109/TAC.2005.864190`; Preiss et al., 2017, `10.1109/ICRA.2017.7989376`).

---

## 4) Algorithm Pseudocode

### GPU / Vectorized $O(N)$ Uniform-Grid Swarm Step
*(Adapted from Green, 2010, NVIDIA CUDA Whitepaper; Teschner et al., 2003, VMV)*

```text
INPUT: positions P[N, d], velocities V[N, d], cell_size h >= r_max, dt
1. FOR each agent i in 0..N-1 (parallel):
     cell[i] <- floor(P[i] / h)
     key[i]  <- hash(cell[i])          // or Morton / linear grid index
2. (key_sorted, idx_sorted) <- RadixSort(key, [0..N-1])
3. cell_start[0..n_cells-1] <- -1; cell_end[0..n_cells-1] <- -1
   FOR each sorted slot s in 0..N-1 (parallel):
     k <- key_sorted[s]
     IF s == 0 OR k != key_sorted[s-1]: cell_start[k] <- s
     IF s == N-1 OR k != key_sorted[s+1]: cell_end[k] <- s + 1
4. FOR each agent i in 0..N-1 (parallel):
     a_i <- 0
     FOR delta in {-1, 0, +1}^d:       // 9 cells in 2D, 27 cells in 3D
       k_nb <- hash(cell[i] + delta)
       FOR s in cell_start[k_nb] .. cell_end[k_nb] - 1:
         j <- idx_sorted[s]
         IF j != i AND ||P[j] - P[i]|| < r_max:
           a_i <- a_i + InteractionForce(P[i], V[i], P[j], V[j])
     V_next[i], P_next[i] <- Integrate(P[i], V[i], a_i, dt)
5. RETURN P_next, V_next
```

---

## 5) Known Limitations / Failure Modes

* **The Sim-to-Real Reality Gap:** `[ESTABLISHED]` Controllers evolved or tuned in idealized simulators degrade significantly when transferred to physical robots due to unmodeled actuator lag, sensor noise, battery voltage drop, and surface friction; injecting "pseudo-reality" perturbations in simulation is required to mimic reality-gap rank inversions (Ligot & Birattari, 2020, *Swarm Intelligence*, `10.1007/s11721-019-00175-w`).
* **Physics Solver Instability at Large $\Delta t$:** `[ESTABLISHED]` Rigid-body engines (e.g., Gazebo/ODE) exhibit spurious oscillations ("rocking" on flat planes) if $\Delta t$ is too large ($\Delta t = 100\text{ ms}$), requiring $\Delta t \le 10\text{ ms}$ at the cost of $10\times$ compute (Pitonáková et al., 2018, *TAROS*, `10.1007/978-3-319-96728-8_30`).
* **Unmodeled Aerodynamic Downwash in 3D:** `[ESTABLISHED]` Point-mass or naive spherical collision bounds fail for stacked 3D quadrotors because rotor downwash extends vertically much farther than horizontal body radius, destabilizing lower vehicles (Preiss et al., 2017, *arXiv:1704.04852*, `10.48550/arXiv.1704.04852`).
* **Spatial Hash Collisions & Dense Cell Bottlenecks:** `[ESTABLISHED]` If hash table size $n_{\text{table}} \lesssim N$ or if agents collapse into a single cell (high local density), hash collisions or $O(k^2)$ intra-cell loops degrade $O(N)$ spatial hashing toward $O(N^2)$ (Teschner et al., 2003, *VMV*; Green, 2010, *NVIDIA CUDA Whitepaper*).
* **JAX Static-Shape Recompilation:** `[UNVERIFIED — XLA compilation behavior]` In JAX, variable-length neighbor lists trigger XLA recompilation unless padded to fixed capacity `K_max` per agent or fixed cell capacity, risking silent neighbor truncation if `K_max` is exceeded.

---

## 6) Parameter Ranges from Literature

| Parameter / Metric | Typical Literature Range | Context / Simulator | Citation |
| :--- | :--- | :--- | :--- |
| Physics time step $\Delta t$ | $1\text{–}10\text{ ms}$ (rigid body); $100\text{ ms}$ (2D swarm) | Gazebo vs. ARGoS / V-REP | Pitonáková et al., 2018 (`10.1007/978-3-319-96728-8_30`) |
| PyBullet physics / control freq | $240\text{ Hz}$ physics; $48\text{ Hz}$ control | `gym-pybullet-drones` | Panerati et al., 2021 (`10.1109/IROS51168.2021.9635857`) |
| Swarm size $N$ (real-time) | $10\text{–}50$ (3D Gazebo/V-REP); $10^4$ (ARGoS 2D) | Multi-robot benchmarks | Pitonáková et al., 2018; Pinciroli et al., 2012 (`10.1007/s11721-012-0072-5`) |
| Spatial hash table size $n_{\text{table}}$ | $n_{\text{table}} > N$ (low load factor, prime) | Deformable/particle hashing | Teschner et al., 2003 (*VMV*) |
| Grid cell width $h$ | $h \approx r_{\text{int}}$ (interaction / smoothing radius) | Uniform grid neighbor search | Green, 2010 (*NVIDIA CUDA*) |
| Order parameters $\Phi, m_{\text{group}}$ | $\Phi \in [0,1]$, $m_{\text{group}} \in [0,1]$ | Vicsek / Couzin phase maps | Vicsek et al., 1995; Couzin et al., 2002 |

---

## 7) Implementation Notes for a 2D/3D Simulator

1. **Tiered Physics Backend (`dimension` & `fidelity` flags):** `[ESTABLISHED]` Decouple the behavioral/control step from the physics integrator so the same swarm policy can be prototyped on fast $O(N)$ point-mass/double-integrator arrays (JAX/Taichi/Numba) and validated on 6-DOF rigid-body engines (ARGoS, Gazebo, or `gym-pybullet-drones`) (Pinciroli et al., 2012, `10.1007/s11721-012-0072-5`; Panerati et al., 2021, `10.1109/IROS51168.2021.9635857`).
2. **Dimension-Agnostic SoA Memory Layout:** `[ESTABLISHED]` Store state as contiguous `(N, d)` arrays (`d = 2` or `3`) rather than Python agent objects to enable SIMD/LLVM vectorization (Numba) or GPU kernel fusion (Taichi/JAX) (Lam et al., 2015, `10.1145/2833157.2833162`; Hu et al., 2019, `10.1145/3355089.3356506`).
3. **Hybrid Spatial Indexing:** `[ESTABLISHED]` Use a uniform spatial hash grid ($O(N)$) with cell size $h = r_{\text{max}}$ for homogeneous-radius swarms (Green, 2010), and fall back to a KD-tree ($O(N \log N)$) only when agents have heterogeneous sensing radii spanning orders of magnitude (Bentley, 1975, `10.1145/361002.361007`).
4. **3D-Specific Safety & Metric Hooks:** `[ESTABLISHED]` In 3D mode, support anisotropic ellipsoidal exclusion zones for downwash (Preiss et al., 2017, `10.48550/arXiv.1704.04852`), and log $\Phi$, $m_{\text{group}}$, $\lambda_2$, $C_{\text{col}}$, and $\bar{d}_{\text{nn}}$ at fixed evaluation intervals for sim-to-real comparison (Ligot & Birattari, 2020, `10.1007/s11721-019-00175-w`).

---

## 8) Reading List

1. **Pinciroli, C., et al. (2012).** ARGoS: a modular, parallel, multi-engine simulator for multi-robot systems. *Swarm Intelligence*, 6(4), 271–295. DOI: `10.1007/s11721-012-0072-5`
2. **Pitonáková, L., Giuliani, M., Pipe, A., & Winfield, A. (2018).** Feature and Performance Comparison of the V-REP, Gazebo and ARGoS Robot Simulators. *TAROS 2018*, pp. 357–368. DOI: `10.1007/978-3-319-96728-8_30`
3. **Koenig, N., & Howard, A. (2004).** Design and use paradigms for Gazebo, an open-source multi-robot simulator. *IEEE/RSJ IROS*, pp. 2149–2154. DOI: `10.1109/IROS.2004.1389727`
4. **Macenski, S., Foote, T., Gerkey, B., Lalancette, C., & Woodall, W. (2022).** Robot Operating System 2: Design, architecture, and uses in the wild. *Science Robotics*, 7(66), eabm6074. DOI: `10.1126/scirobotics.abm6074`
5. **Michel, O. (2004).** Cyberbotics Ltd. Webots™: Professional Mobile Robot Simulation. *Int. J. Adv. Robot. Syst.*, 1(1), 39–42. DOI: `10.5772/5618`
6. **Panerati, J., Zheng, H., Zhou, S., Xu, J., Prorok, A., & Schoellig, A. P. (2021).** Learning to Fly—a Gym Environment with PyBullet Physics for Reinforcement Learning of Multi-agent Quadcopter Control. *IEEE/RSJ IROS*, pp. 7512–7519. DOI: `10.1109/IROS51168.2021.9635857`
7. **Masad, D., & Kazil, J. (2015).** Mesa: An Agent-Based Modeling Framework. *SciPy Proceedings*, pp. 51–58. DOI: `10.25080/Majora-7b98e3ed-009`
8. **Kazil, J., Masad, D., & Crooks, A. (2020).** Utilizing Python for Agent-Based Modeling: The Mesa Framework. *SBP-BRiMS 2020*, pp. 308–317. DOI: `10.1007/978-3-030-61255-9_30`
9. **Tisue, S., & Wilensky, U. (2004).** NetLogo: A simple environment for modeling complexity. *ICCS 2004*. URL: https://ccl.northwestern.edu/netlogo/
10. **Miranda, L. J. V. (2018).** PySwarms: a research toolkit for Particle Swarm Optimization in Python. *JOSS*, 3(21), 433. DOI: `10.21105/joss.00433`
11. **Hu, Y., Li, T.-M., Anderson, L., Ragan-Kelley, J., & Durand, F. (2019).** Taichi: a language for high-performance computation on spatially sparse data structures. *ACM Trans. Graph.*, 38(6), 201. DOI: `10.1145/3355089.3356506`
12. **Lam, S.-K., Pitrou, A., & Seibert, S. (2015).** Numba: a LLVM-based Python JIT compiler. *LLVM '15*, Article 7. DOI: `10.1145/2833157.2833162`
13. **Bradbury, J., et al. (2018).** JAX: composable transformations of Python+NumPy programs. URL: http://github.com/google/jax
14. **Reynolds, C. W. (1987).** Flocks, herds and schools: A distributed behavioral model. *ACM SIGGRAPH*, 21(4), 25–34. DOI: `10.1145/37402.37406`
15. **Vicsek, T., Czirók, A., Ben-Jacob, E., Cohen, I., & Shochet, O. (1995).** Novel type of phase transition in a system of self-driven particles. *Phys. Rev. Lett.*, 75(6), 1226–1229. DOI: `10.1103/PhysRevLett.75.1226`
16. **Couzin, I. D., Krause, J., James, R., Ruxton, G. D., & Franks, N. R. (2002).** Collective memory and spatial sorting in animal groups. *J. Theor. Biol.*, 218(1), 1–11. DOI: `10.1006/jtbi.2002.3065`
17. **Olfati-Saber, R. (2006).** Flocking for multi-agent dynamic systems: algorithms and theory. *IEEE Trans. Autom. Control*, 51(3), 401–420. DOI: `10.1109/TAC.2005.864190`
18. **Fiedler, M. (1973).** Algebraic connectivity of graphs. *Czechoslovak Math. J.*, 23(2), 298–305. DOI: `10.21136/CMJ.1973.101168`
19. **Zavlanos, M. M., Egerstedt, M. B., & Pappas, G. J. (2011).** Graph-theoretic connectivity control of mobile robot networks. *Proc. IEEE*, 99(9), 1525–1540. DOI: `10.1109/JPROC.2011.2157884`
20. **Cortés, J., Martínez, S., Karatas, T., & Bullo, F. (2004).** Coverage control for mobile sensing networks. *IEEE Trans. Robot. Autom.*, 20(2), 243–255. DOI: `10.1109/TRA.2004.824698`
21. **Teschner, M., Heidelberger, B., Müller, M., Pomeranets, D., & Gross, M. (2003).** Optimized spatial hashing for collision detection of deformable objects. *VMV 2003*, pp. 47–54.
22. **Green, S. (2010).** Particle simulation using CUDA. *NVIDIA CUDA SDK Whitepaper*.
23. **Bentley, J. L. (1975).** Multidimensional binary search trees used for associative searching. *Commun. ACM*, 18(9), 509–517. DOI: `10.1145/361002.361007`
24. **Preiss, J. A., Hönig, W., Sukhatme, G. S., & Ayanian, N. (2017).** Crazyswarm: A large nano-quadcopter swarm. *IEEE ICRA*, pp. 3299–3304. DOI: `10.1109/ICRA.2017.7989376` (Companion downwash paper: `10.48550/arXiv.1704.04852`).
25. **Ligot, A., & Birattari, M. (2020).** Simulation-only experiments to mimic the effects of the reality gap in the automatic design of robot swarms. *Swarm Intelligence*, 14, 1–24. DOI: `10.1007/s11721-019-00175-w`
26. **Dias, P. G. F., et al. (2021).** Swarm Robotics: A Perspective on the Latest Reviewed Concepts and Applications. *Sensors*, 21(6), 2062. DOI: `10.3390/s21062062`
