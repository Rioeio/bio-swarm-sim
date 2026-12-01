# 09 — Technical & Editorial Audit (`01`–`08`)

**Scope:** Full technical, mathematical, editorial, citation, and schema audit of `01_ethology.md` through `08_simulation_landscape.md`.

---

## 1. Executive Audit Summary

Across the 8 research reports (`01`–`08`), the overall technical quality and adherence to the civilian/academic scope are strong: **zero out-of-scope weaponization content** (warheads, payloads, strike coordination, air-defense saturation, or jamming) appears in any file, and all 8 files contain the required 8-section structure.

However, technical verification uncovered **2 `CRITICAL`**, **4 `HIGH`**, **7 `MEDIUM`**, and **4 `LOW`** issues that must be resolved before compiling the unified specification and simulator architecture:
1. **Hallucinated / Wrong DOI (`CRITICAL`)**: `05_stigmergy_reaction_diffusion.md` (line 15) cites `DOI: 10.1098/rsos.240755` for Eulerian grid memory scaling, which actually resolves to a **southern pine beetle genome assembly** paper (Copeland et al., 2024).
2. **Inverted Gradient Sign in Pursuit-Evasion (`CRITICAL`)**: `04_pursuit_evasion.md` (Eq. 3.3, line 66; Pseudocode lines 111–112) has an **inverted sign** in $\partial A_E / \partial \mathbf{x}_{P,i}$, causing the steepest-descent controller to steer pursuers **away** from the evader (maximizing $A_E$ instead of minimizing it).
3. **Misattributed Citation (`HIGH`)**: `04_pursuit_evasion.md` (line 24) cites `Kwak et al., 2024, DOI: 10.3390/act13120495`, which actually belongs to **Park, Kim, & Kim (2024)** (*Actuators* 13(12):495) and is missing from Section 8.
4. **Summary Word-Count Violation (`MEDIUM`)**: `01_ethology.md` Summary is **212 words** (limit: `< 200 words`).
5. **Cross-File Symbol Collisions (`HIGH`)**: Symbols $\Phi/\phi$, $\rho$, $\alpha$, $\beta$, $\gamma$, $\mu$, $d$, $r$, $R$, $H$, $L$, $k$, and $h$ are overloaded with conflicting physical meanings and units across `01`–`08`.

---

## 2. Severity-Ranked Issue List

### `CRITICAL`

1. **Wrong / Hallucinated DOI in `05_stigmergy_reaction_diffusion.md`**
   - **Location:** [05_stigmergy_reaction_diffusion.md](file:///c:/bio-swarm/research/05_stigmergy_reaction_diffusion.md#L15) (Section 2, line 15).
   - **Finding:** Cites `(Royal Society Open Science, 2024, DOI: 10.1098/rsos.240755)` for Eulerian grid memory scaling $O(L^d / \Delta x^d)$. Spot-check confirms `10.1098/rsos.240755` is Copeland et al. (2024), *"Genome assembly of the southern pine beetle (Dendroctonus frontalis Zimmerman)..."*—completely unrelated, and absent from Section 8.
   - **Fix:** Remove `10.1098/rsos.240755` and cite standard PDE discretization/stencil complexity or Crank & Nicolson (1947) / Hunt et al. (2019, `10.1098/rsos.190225`).

2. **Inverted Sign in Voronoi Area-Minimization Gradient in `04_pursuit_evasion.md`**
   - **Location:** [04_pursuit_evasion.md](file:///c:/bio-swarm/research/04_pursuit_evasion.md#L65-L68) (Section 3.3, lines 65–68) and [lines 111–112](file:///c:/bio-swarm/research/04_pursuit_evasion.md#L111-L112) (Section 4).
   - **Finding:** Eq. 3.3 writes $\frac{\partial A_E}{\partial \mathbf{x}_{P,i}} = \int_{\mathcal{B}_i} \frac{\mathbf{z} - \mathbf{x}_{P,i}}{\|\mathbf{x}_E - \mathbf{x}_{P,i}\|_2} \, ds$. In 1D with $x_E = 0$, $x_P = 2$, boundary $z = 1$, moving $P$ right ($\delta x_P > 0$) *increases* $A_E$ ($\partial A_E / \partial x_P = +1/2 > 0$), yet $(z - x_P)/\|x_E - x_P\| = -1/2 < 0$. Consequently, $\mathbf{u}_{P,i}^* = -v_p \operatorname{normalize}(\partial A_E / \partial \mathbf{x}_{P,i})$ drives the pursuer **away** from the evader!
   - **Fix:** Negate the integrand to $\frac{\mathbf{x}_{P,i} - \mathbf{z}}{\|\mathbf{x}_E - \mathbf{x}_{P,i}\|_2}$ in both Eq. 3.3 (line 66) and Pseudocode line 111.

---

### `HIGH`

3. **Misattributed Author & Missing Reading List Entry in `04_pursuit_evasion.md`**
   - **Location:** [04_pursuit_evasion.md](file:///c:/bio-swarm/research/04_pursuit_evasion.md#L24) (Section 2, line 24).
   - **Finding:** Cites `Kwak et al., 2024, DOI: 10.3390/act13120495`. Verification confirms `10.3390/act13120495` is **Park, J.-G., Kim, Y., & Kim, T.-H. (2024)**, *"Distributed Coordination D-Stabilization in Cyclic Pursuit Formations of Dynamical Multi-Agent Systems"*, *Actuators* 13(12), 495. It is also omitted from Section 8.
   - **Fix:** Replace `Kwak et al., 2024` with `Park et al., 2024` and add the full citation to Section 8.

4. **Vicsek Vectorial Noise Magnitude & Neighbor Double-Counting in `02_collective_motion.md`**
   - **Location:** [02_collective_motion.md](file:///c:/bio-swarm/research/02_collective_motion.md#L143-L145) (Section 4.1, lines 143–145).
   - **Finding:** Line 143 computes `sum_v = SUM(agents[j].vel for j in nbrs) + agents[i].vel`, which double-counts `i` if `QueryNeighbors` includes `i`, and has `len(nbrs) + 1` terms if it excludes `i`. More critically, line 145 adds `params.eta * len(nbrs) * RandomUnitVector(d)` without multiplying by `params.v0`! For $v_0 = 0.03$ (Vicsek 1995), omitting $v_0$ inflates the noise-to-signal ratio by $33\times$.
   - **Fix:** Ensure `nbrs` includes `i` (or use `len(nbrs) + 1`) and multiply the noise term by `params.v0`: `params.eta * params.v0 * n_i * RandomUnitVector(d)`.

5. **Decentralized $\lambda_2(L)$ Local Rayleigh Quotient & Unbounded Step Size in `07_decentralized_systems.md`**
   - **Location:** [07_decentralized_systems.md](file:///c:/bio-swarm/research/07_decentralized_systems.md#L128-L131) (Section 4.2, lines 128–131).
   - **Finding:** Line 131 computes `lam2_i <- (sum_j a_ij * (v_i - v_j)^2) / (v_i^2 + eps)` using only agent $i$'s local degree sum and local $v_i^2$. If $v_i \approx 0$ (near a Fiedler nodal line), `lam2_i` blows up; it does not match the global Rayleigh quotient $\mathbf{v}^\top L \mathbf{v} / \|\mathbf{v}\|^2$. Also, line 128 (`v_i + gamma * sum a_ij (v_j - v_i)`) diverges unless $0 < \gamma < 1 / \lambda_{\max}(L)$ is enforced.
   - **Fix:** Compute numerator via consensus (`consensus_estimate_of_mean(sum_j a_ij * (v_i - v_j)^2)`) and divide by `v_norm_i^2 / N` (or `consensus_estimate_of_mean(v^2)`), and constrain $\gamma < 1 / d_{\max}$ (e.g., $\gamma < 1 / (2 d_{\max})$).

6. **Pseudocode `perp()` Sign & Distance Scaling in `04_pursuit_evasion.md`**
   - **Location:** [04_pursuit_evasion.md](file:///c:/bio-swarm/research/04_pursuit_evasion.md#L104-L105) (Section 4, lines 104–105).
   - **Finding:** `omega_tan <- k_ang * (gap_fwd - gap_bwd)` and `perp(x_E - x_P[i])` is unnormalized (scaling tangential effort by distance $d_i$) and points clockwise if `perp(v) = (-v.y, v.x)` (whereas `gap_fwd > gap_bwd` requires increasing bearing $\phi_i$, i.e., CCW `perp(x_P[i] - x_E)`).
   - **Fix:** Use `perp(normalize(x_P[i] - x_E))` with explicit CCW convention.

---

### `MEDIUM`

7. **Summary Word-Count Violation in `01_ethology.md`**
   - **Location:** [01_ethology.md](file:///c:/bio-swarm/research/01_ethology.md#L9) (Section 1, line 9).
   - **Finding:** Summary is **212 words**, exceeding the `< 200 words` schema requirement.
   - **Fix:** Trim ~20 words from Section 1 (e.g., condense species binomials or parenthetical citations in the summary).

8. **$\sigma$-Norm Units & Redundant `r_prime` Check in `03_olfati_saber_flocking.md`**
   - **Location:** [03_olfati_saber_flocking.md](file:///c:/bio-swarm/research/03_olfati_saber_flocking.md#L47-L48) (Section 3.2) and [lines 126–133](file:///c:/bio-swarm/research/03_olfati_saber_flocking.md#L126-L133) (Section 4).
   - **Finding:** If $q_i$ is in $[\text{m}]$ and $\epsilon$ is in $[\text{m}^{-2}]$, then $\|z\|_\sigma$ has units $[\text{m}^2]$ and $\mathbf{n}_{ij}$ has units $[\text{m}]$ (not dimensionless). Also, line 68 applies scalar $\sigma_1(z)$ to vector $q_i - q_r$ without defining vector $\sigma_1$. In Section 4 (lines 126–133), checking `r_prime` then evaluating `rho_h(z_ik / d_beta, h)` makes `r_prime` ($1.2 d'$) dead code since $\rho_h(z/d_\beta) = 0$ for all $z \ge d_\beta$.
   - **Fix:** Note that Olfati-Saber (2006) treats coordinates as dimensionless (or normalizes by unit length $1\text{ m}$), define $\sigma_1(\mathbf{z}) = \mathbf{z}/\sqrt{1+\|\mathbf{z}\|^2}$, and align `r_prime` vs. `d_beta` in pseudocode.

9. **Reynolds Boids Force Units & Dimensional Consistency in `02_collective_motion.md`**
   - **Location:** [02_collective_motion.md](file:///c:/bio-swarm/research/02_collective_motion.md#L100-L102) (Section 3.4, lines 100–102).
   - **Finding:** $\mathbf{F}_{\text{sep}}$ has units $[\text{m}^{-1}]$ (and lacks a $1/(\|\mathbf{x}_i - \mathbf{x}_j\|^2 + \epsilon)$ singularity guard), $\mathbf{F}_{\text{ali}}$ has $[\text{m/s}]$, and $\mathbf{F}_{\text{coh}}$ has $[\text{m}]$. Line 102 lists weight units as $[\text{s}^{-2}$ or $\text{s}^{-1}]$, omitting $[\text{m}^2/\text{s}^2]$ needed for $w_{\text{sep}}\mathbf{F}_{\text{sep}}$.
   - **Fix:** Normalize direction vectors or specify exact weight units ($[\text{m}^2/\text{s}^2]$, $[\text{s}^{-1}]$, $[\text{s}^{-2}]$) and add $\epsilon$ regularization.

10. **In-Place State Mutation & Unhandled Collinear Edge Case in `06_anti_predator_confusion.md`**
    - **Location:** [06_anti_predator_confusion.md](file:///c:/bio-swarm/research/06_anti_predator_confusion.md#L81-L105) (Section 4, lines 81–105).
    - **Finding:** `agents[i].state = "FLASH"` mutates state in-place during the loop, breaking synchronous update semantics. Also `cross_or_perp_away_from(u_ip, pursuer.vel)` is zero when `pursuer.vel` $\parallel$ `u_ip`.
    - **Fix:** Double-buffer `state` updates and add the fallback from Section 7 (use agent's lateral velocity or random orthogonal unit vector when collinear).

11. **2D Vicsek Angle Averaging in 3D Equation in `08_simulation_landscape.md`**
    - **Location:** [08_simulation_landscape.md](file:///c:/bio-swarm/research/08_simulation_landscape.md#L44-L47) (Section 3.1, lines 44–47).
    - **Finding:** Writes $\mathbf{p}_i \in \mathbb{R}^d$ ($d \in \{2, 3\}$) alongside 2D scalar angle update $\theta_i(t+\Delta t) = \langle \theta_j(t) \rangle + \Delta \theta_i$, which is invalid in 3D and wraps incorrectly at $\pm \pi$ in 2D if computed as an arithmetic mean.
    - **Fix:** Use unit-vector averaging $\hat{\mathbf{v}}_i(t+\Delta t) = \mathcal{R}_{\Delta\theta_i}\!\left(\operatorname{normalize}\sum_{j \in \mathcal{N}_i} \hat{\mathbf{v}}_j(t)\right)$ for general $d \in \{2, 3\}$.

12. **Starling Evasion Wave Speed Conflict & *A. dorsata* Percentage in `01_ethology.md` vs. `06`**
    - **Location:** [01_ethology.md](file:///c:/bio-swarm/research/01_ethology.md#L30-L38) (lines 30, 38, 160, 165) vs. [06_anti_predator_confusion.md](file:///c:/bio-swarm/research/06_anti_predator_confusion.md#L15-L142).
    - **Finding:** `01` cites Cavagna et al. (2010) for 13–14 m/s evasion waves, whereas `06` cites Attanasi et al. (2014) for 10–40 m/s (typically >20 m/s). Also, `01` line 30 claims accelerating from $0.317\text{ m/s}$ to $0.514\text{ m/s}$ is `~41.5%`, whereas $(0.514 - 0.317)/0.317 = 62.1\%$ (and $(0.514 - 0.317)/0.514 = 38.3\%$).
    - **Fix:** Reconcile starling wave speed with Attanasi et al. (2014) (15–40 m/s) and verify/correct the 41.5% figure against Kastberger et al. (2014).

13. **Heat-Balling Pseudocode Per-Bee Convective Loss & Missing $\text{CO}_2$ ODE in `01_ethology.md`**
    - **Location:** [01_ethology.md](file:///c:/bio-swarm/research/01_ethology.md#L66-L68) (Eq. 3.5) and [lines 118–122](file:///c:/bio-swarm/research/01_ethology.md#L118-L122) (Section 4).
    - **Finding:** Eq. 3.5 introduces $X_{\text{CO}_2}(t)$ without an evolution equation. Pseudocode line 121 subtracts `env.loss_rate` inside the per-bee loop, making convective heat loss scale with $N_b$ rather than surface area $A$.
    - **Fix:** Move convective loss outside the `for a in agents:` loop and add a simple accumulation/ventilation ODE for $X_{\text{CO}_2}(t)$.

---

### `LOW`

14. **Missing Reading List Entries & Unresolved Citation Artifacts**
    - `01_ethology.md`: `Kastberger et al., 2012` (line 30) not in Section 8; `Butail et al. (2012)` (line 186) lists `*J. R. Soc. Interface* / *PLoS ONE*` (verified: *J. R. Soc. Interface*, 9(75), 2624–2638); `Ono et al. (2003)` DOI `10.1038/424637a` is verified valid—remove `[UNVERIFIED_DOI_STRING]` on line 17 and add DOI to line 194.
    - `05_stigmergy_reaction_diffusion.md`: `Dryad dataset DOI: 10.5061/dryad.bc4b0kk` (line 156) is valid (Hunt, Jones, & Hauert, 2019), but missing from Section 8.
    - `07_decentralized_systems.md`: `Qorvo / Bitcraze Swarm Ranging` (lines 12, 38, 145, 157–158) has no Section 8 reference.

15. **Missing Epistemic Tags in `01_ethology.md` & Malformed `[speed]` Tag**
    - **Location:** [01_ethology.md](file:///c:/bio-swarm/research/01_ethology.md#L165) (line 165) and Sections 1, 3, 5, 7.
    - **Finding:** Line 165 has `[speed]` instead of `[ESTABLISHED]`. Eq. 3.6 and Eq. 3.7 are stylized ODE/wave-speed models synthesized from empirical papers without `[SPECULATIVE]`/`[UNVERIFIED]` tags.

16. **ADI Decay Splitting Condition in `05_stigmergy_reaction_diffusion.md`**
    - **Location:** [05_stigmergy_reaction_diffusion.md](file:///c:/bio-swarm/research/05_stigmergy_reaction_diffusion.md#L128-L143) (Section 4.2).
    - **Finding:** Explicit treatment of `decay_half = 0.5 * lambda * dt` on the RHS is only conditionally stable for $\lambda \Delta t \le 2$; moving it to the tridiagonal diagonal (`1 + 2*rx + 0.5*lambda*dt`) preserves unconditional stability.

17. **Critical Damping Heuristic Scope in `03_olfati_saber_flocking.md`**
    - **Location:** [03_olfati_saber_flocking.md](file:///c:/bio-swarm/research/03_olfati_saber_flocking.md#L178) (Section 6, line 178).
    - **Finding:** Already tagged `[UNVERIFIED]`; note for unified specification that $c_2^\alpha = 2\sqrt{c_1^\alpha}$ only critically damps a single mode with $\lambda_k(L) = 1$, not all graph Laplacian modes simultaneously.

---

## 3. Cross-File Notation Conflict Table

| Symbol | Meanings Across Files (`01`–`08`) | Recommended Unified Symbol |
| :--- | :--- | :--- |
| **$\Phi, \phi$** | `01,02,08`: Polarization order param; `03`: Action function $\phi_\alpha, \phi_\beta$; `04`: Steering $\phi$ / bearing $\phi_i$; `05`: Flavor $\Phi_f$ / field $\phi(\mathbf{x},t)$; `08`: Coverage weight $\phi(\mathbf{q})$ | $\Phi \in [0,1]$ (polarization); $\phi_{\text{RD}}(\mathbf{x},t)$ (pheromone field); $\phi_\alpha, \phi_\beta$ (Olfati-Saber action) |
| **$\rho$** | `01,02`: Agent density; `03`: Bump function $\rho_h$; `05`: ACO evaporation rate **and** Keller-Segel density | $\rho_{\text{agent}}$ (density); $\rho_h$ (bump); $\rho_{\text{evap}}$ (ACO evaporation) |
| **$\alpha$** | `01`: Alignment coupling; `02`: Toner-Tu pumping / GNF exponent; `03`: Physical agent species; `04`: Apollonius occupied angle; `05`: ACO weight / KS production; `06`: Confusion slope; `07`: Gossip step | $\theta_{\text{occ}}$ (Apollonius angle); $\alpha_{\text{aco}}, \alpha_{\text{step}}$ (weights/steps) |
| **$\beta$** | `01`: $\text{CO}_2$ thermal slope; `02`: Cucker-Smale exponent / Toner-Tu saturation; `03`: Obstacle agent species; `05`: ACO weight; `06`: Blind angle $\beta_{\text{blind}}$ | $\beta_{\text{CS}}$ (Cucker-Smale); $\theta_{\text{blind}}$ (blind angle); $\beta_{\text{aco}}$ |
| **$\gamma$** | `01`: Damping; `03`: Leader agent species; `04`: Speed ratio $v_e/v_p$; `07`: Power-iteration step | $\gamma_{\text{damp}}$ (damping); $\mu_{\text{ep}}$ (speed ratio); $\gamma_{\text{pi}}$ |
| **$\mu$** | `01`: Hornet departure rate; `03`: Sphere projection ratio $R_k/\|q_i-c_k\|$; `04`: Speed ratio ($\mu_{\text{pe}}, \mu_{\text{ep}}$) | $\mu_{\text{pe}} = v_p/v_e$, $\mu_{\text{ep}} = v_e/v_p$ (speed ratios); $\mu_{\text{proj}}$ (sphere) |
| **$d, D$** | `02,05,06,07,08`: Spatial dim $d \in \{2,3\}$; `03`: Lattice spacing $d$ (dim is $m$); `04`: Separation $d_i$, enclosing radius $D$; `05`: Diffusivity $D$; `07`: Degree matrix $\mathbf{D}$, width $D_0$ | $d_{\text{dim}} \in \{2,3\}$; $d_{\text{lat}}$ (Olfati-Saber spacing); $D_{\text{diff}}$ (diffusivity); $R_{\text{enc}}$ (enclosing radius) |
| **$r, R$** | `01,02`: Interaction radii $R, R_a, r_r, r_o, r_a$; `03`: Cutoff $r$, sphere $R_k$; `04`: Turning $R$, Apollonius $r_i$; `05`: Diffusion number $r = D\Delta t/\Delta x^2$ | $r_{\text{sense}}, r_r, r_o, r_a$ (interaction); $R_{\text{turn}}$ (Dubins); $c_{\text{diff}}$ (diffusion CFL number) |
| **$H$** | `01`: Hornet count $H(t)$; `03`: Hamiltonian $H(q,p)$; `08`: Voronoi coverage cost $H$ | $N_H(t)$ (hornets); $\mathcal{H}(q,p)$ (Hamiltonian); $J_{\text{cov}}$ (coverage cost) |
| **$L$** | `01,02,06`: Domain/flock span; `05`: Tour length $L_k$ / discrete Laplacian; `07,08`: Graph Laplacian $\mathbf{L}$ | $L_{\text{dom}}$ (domain/span); $\mathbf{L}$ (graph Laplacian); $\nabla_h^2$ (discrete Laplacian) |
| **$h$** | `03`: Bump threshold $h \in (0,1)$; `08`: Spatial hash cell width $h$ | $h_{\text{bump}}$ (Olfati-Saber); $\Delta x_{\text{cell}}$ (spatial hash width) |

---

## 4. Schema & Citation Completeness Matrix (`01`–`08`)

| File | 8 Sections | Summary Words (<200) | Epistemic Tags | Scope Clean (No Weapons) | Citation / DOI Integrity |
| :--- | :---: | :---: | :---: | :---: | :---: |
| `01_ethology.md` | PASS (8/8) | **FAIL (212)** | PARTIAL (Sec 1,3,5,7 untagged; `[speed]` typo) | PASS | PARTIAL (Ono 2003 DOI valid but flagged; Kastberger 2012 missing; Butail 2012 venue) |
| `02_collective_motion.md` | PASS (8/8) | PASS (152) | PASS | PASS | PASS |
| `03_olfati_saber_flocking.md` | PASS (8/8) | PASS (154) | PASS (minor: Sec 3 eqs) | PASS | PASS |
| `04_pursuit_evasion.md` | PASS (8/8) | PASS (164) | PASS | PASS | **FAIL** (`Kwak et al., 2024` misattributed; `10.3390/act13120495` is Park et al. 2024, missing from Sec 8) |
| `05_stigmergy_reaction_diffusion.md` | PASS (8/8) | PASS (186) | PASS | PASS | **FAIL** (`10.1098/rsos.240755` is wrong/beetle genome; Dryad DOI missing from Sec 8) |
| `06_anti_predator_confusion.md` | PASS (8/8) | PASS (197) | PASS | PASS | PASS |
| `07_decentralized_systems.md` | PASS (8/8) | PASS (189) | PASS | PASS | PASS (minor: Qorvo/Bitcraze not in Sec 8) |
| `08_simulation_landscape.md` | PASS (8/8) | PASS (157) | PASS | PASS | PASS |

---

## 5. Top Unverified Items & Recommended Corrections for Unified Specification

1. **Fix `04_pursuit_evasion.md` Voronoi Gradient Sign**: Use $\frac{\partial A_E}{\partial \mathbf{x}_{P,i}} = \int_{\mathcal{B}_i} \frac{\mathbf{x}_{P,i} - \mathbf{z}}{\|\mathbf{x}_E - \mathbf{x}_{P,i}\|_2} ds$ so steepest descent actually shrinks the evader's Voronoi cell.
2. **Purge Wrong Citation in `05_stigmergy_reaction_diffusion.md`**: Drop `10.1098/rsos.240755` and attribute `10.3390/act13120495` in `04` to **Park, Kim, & Kim (2024)**.
3. **Fix `02` Vicsek Vectorial Noise & `07` Local Rayleigh Quotient**: Include $v_0$ in Vicsek vectorial noise (`eta * v0 * n_i * zeta_i`), and use consensus-aggregated numerator/denominator for $\tilde{\lambda}_2$ in `07` with $\gamma < 1 / d_{\max}$.
4. **Adopt the Unified Symbol Table (Section 3 above)**: Enforce disambiguated symbols across the synthesized architecture (especially $d_{\text{dim}}$ vs. $d_{\text{lat}}$ vs. $D_{\text{diff}}$, $\Phi$ vs. $\phi_{\text{RD}}$, $h_{\text{bump}}$ vs. $\Delta x_{\text{cell}}$, and $\mu_{\text{pe}}$ vs. $\mu_{\text{ep}}$).
5. **Preserve `[SPECULATIVE]` / `[UNVERIFIED]` Flags**: Carry forward explicit uncertainty tags for `06` Eq. 3.6 (confusion log-Gaussian law), `04` Eq. 3.2 3D solid-angle sphere-packing bound, `04` Isotropic Rocket drag range $k \in [0.1, 2.0]\text{ s}^{-1}$, `03` critical damping heuristic $c_2^\alpha = 2\sqrt{c_1^\alpha}$, `01` Eq. 3.6–3.7 stylized ODEs, and `08` JAX static-shape padding note.
