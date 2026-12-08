# Model Validity, Assumptions, and Scope

This document summarizes what is **verified against analytical theory or published benchmarks**, what remains **contested or heuristic**, and what is **simplified** in `bio-swarm-sim`.

---

## 1. Verified Against Theory & Published Models

- **Vicsek Alignment & Finite-Size Scaling (`tests/test_reproduction.py`, `docs/figures/vicsek_finite_size.png`):**
  - Reproduces monotonic polarization decay $\Phi(\eta)$ across angular noise $\eta \in [0.05, 0.95]$ and confirms transition sharpening as system size increases ($N = 50 \to 500$ at fixed density $\rho = 0.0625$).
- **Couzin Collective Regimes (`tests/test_reproduction.py`, `docs/figures/couzin_phases.png`):**
  - Reproduces Swarm ($\Phi < 0.35, M < 0.35$), Torus / Milling ($\Phi < 0.35, M > 0.65$), and Parallel ($\Phi > 0.80, M < 0.35$) phases by sweeping $r_{\text{ori}}$ and $r_{\text{att}}$.
- **Olfati-Saber $\alpha$-Lattice Flocking (`core/flocking.py`, `tests/test_core.py`, `docs/figures/olfati_saber_convergence.png`):**
  - Implements smooth $\sigma$-norm, $C^1$ cosine bump $\rho_h$, and sigmoidal pairwise action $\phi_\alpha$. Verified lattice energy decay ($>90\%$ reduction) with zero collisions under tuned gains, and explicit fragmentation ($\lambda_2 \to 0$) under under-tuned cutoff/gains.
- **Eulerian Reaction-Diffusion Stability (`core/pheromone.py`, `tests/test_core.py`):**
  - Enforces explicit forward-Euler CFL stability $\Delta t \le (4D/h_{\min}^2 + \lambda)^{-1}$, verifies discrete mass conservation ($\lambda = 0$), and verifies exact exponential decay ($D = 0$).
- **Decentralized Resilience (`tests/test_failure_injection.py`, `docs/figures/failure_injection.png`):**
  - Empirically validates graceful degradation and collision-free recovery under **10%, 30%, and 50%** mid-run agent kills in both flocking and Hungarian-assigned encirclement.

---

## 2. Contested / Heuristic Elements

- **Vicsek Phase Transition Order:** Whether the continuous-to-discontinuous transition in finite-size 2D Vicsek models appears second-order vs. weakly first-order depends strongly on boundary conditions, density, and noise type (angular vs. vectorial). We report finite-size curves directly rather than asserting universal criticality.
- **Pheromone-Repulsion ACO Search vs. Optimal Coverage:** Gradient-descent repulsion from an `explore` pheromone field outperforms random walks in unvisited-area discovery, though structured boustrophedon (lawnmower) paths remain competitive in obstacle-free rectangular domains when agent loss does not occur.
- **Critical Damping Heuristic ($c_2^\alpha = 2\sqrt{c_1^\alpha}$):** Only critically damps a single graph Laplacian eigenmode ($\lambda_k(\mathbf{L}) = 1$), not the full spectrum of a dynamic proximity graph.

---

## 3. Known Simplifications & Scope Boundaries

- **2D Planar Point-Mass Baseline (`core/engine.py`):** Default 2D engine integrates clamped double-integrator kinematics ($\ddot{\mathbf{x}} = \text{clip}(\mathbf{u} - \gamma \mathbf{v})$) without aerodynamic downwash or rigid-body inertia.
- **3D Quadrotor Abstraction (`core/dynamics3d.py`):** Models thrust magnitude bounds, tilt-angle limits ($\theta \le 30^\circ$), first-order attitude lag ($\tau_{\text{att}}$), and spatiotemporal wind gusts, while omitting rotor-blade aerodynamics, battery discharge, and ground-effect turbulence.
- **Sensor Impairments (`core/sensing.py`):** Models blind-zone FOV, Gaussian measurement noise, Bernoulli dropout/packet loss, and fixed-step integer delays; does not simulate multi-path UWB reflections or asynchronous clock skew.
- **Civilian & Academic Scope:** Strictly scoped to search-and-rescue, environmental coverage, and collision-free collective navigation. No tactical targeting, payload delivery, or adversarial jamming behaviors are modeled.
