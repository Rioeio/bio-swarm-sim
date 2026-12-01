# Anti-Predator & Confusion-Effect Dynamics in Bio-Inspired Swarms

## 1) Summary

Collective anti-predator behaviors enable decentralized animal groups—from insect swarms and fish schools to starling murmurations—to reduce individual predation risk without centralized control. Empirical and theoretical studies establish four primary mechanisms: (1) **Trafalgar effect & flash expansion**, where early threat detection propagates faster than an approaching pursuer, triggering rapid radial dispersion above a quorum threshold (Treherne & Foster, 1981; Romey & Lamb, 2015); (2) **fountain maneuver**, where a coherent group splits symmetrically around an approaching pursuer while maintaining visual contact near the edge of its blind zone (Hall et al., 1986; Magurran & Pitcher, 1987); (3) **selfish herd dynamics**, where individuals minimize their Voronoi "domain of danger" via local aggregation rules (Hamilton, 1971; Viscido et al., 2002); and (4) **predator confusion**, where high target density, phenotypic uniformity, and unpredictable motion degrade multi-target visual tracking (Landeau & Terborgh, 1986; Ioannou et al., 2008; Scott-Samuel et al., 2015). Large-scale 3D tracking reveals that starling flocks exhibit scale-free correlations and undamped turn waves (Cavagna et al., 2010; Attanasi et al., 2014), whereas laboratory midge swarms exhibit short-range correlations confined by an effective harmonic potential (Kelley & Ouellette, 2013). These principles directly inform resilient, collision-free evasion in civilian and academic swarm robotics.

---

## 2) Key Findings

- **Trafalgar Effect (Information Wave Outpacing Threat):** `[ESTABLISHED]` In marine insect flotillas (*Halobates robustus*), predator-avoidance behavior is transmitted across the group faster than the physical approach speed of the predator, giving interior individuals advance warning before direct threat detection (Treherne & Foster, 1981, *Animal Behaviour*, DOI: `10.1016/S0003-3472(81)80028-0`).
- **Flash Expansion & Social Thresholds:** `[ESTABLISHED]` Flash expansion is an explosive, short-duration outward acceleration away from a threat or group centroid, followed by re-aggregation (Magurran & Pitcher, 1987, *Proc. R. Soc. B*, DOI: `10.1098/rspb.1987.0004`; Romey et al., 2015, *Animal Behaviour*, DOI: `10.1016/j.anbehav.2015.09.025`). In whirligig beetle (*Dineutes discolor*) swarms of 24 individuals, flash expansion behaves as a quorum/threshold event: 1–2 alerted individuals rarely trigger a collective response, whereas $\ge 4$ alerted individuals reliably induce whole-group expansion, suppressing false alarms (Romey & Lamb, 2015, *PLOS ONE*, DOI: `10.1371/journal.pone.0136467`).
- **Fountain Maneuver Geometry:** `[ESTABLISHED]` When a pursuer approaches from behind or bisects a school, prey split into two streams that curve outward and back around the pursuer's flanks, rejoining behind its tail (Partridge, 1982, *Scientific American*, DOI: `10.1038/scientificamerican0682-114`; Pitcher & Parrish, 1993, *Behaviour of Teleost Fishes*, Ch. 12). Empirical and modeling tests confirm that individuals maintain headings near the boundary of their posterior visual blind zone (~$130^\circ\text{--}155^\circ$ from the pursuer's line of sight, corresponding to a ~$60^\circ$ blind angle) to keep the threat in view while maximizing lateral separation (Hall et al., 1986, *Marine Biology*, DOI: `10.1007/BF00397579`).
- **Selfish Herd & Domain of Danger:** `[ESTABLISHED]` Individuals reduce predation risk by moving to shrink their Voronoi "domain of danger" (the region closer to themselves than to any neighbor) (Hamilton, 1971, *J. Theor. Biol.*, DOI: `10.1016/0022-5193(71)90189-5`). `[CONTESTED]` While simple nearest-neighbor attraction fails to reliably reduce risk under realistic spatial configurations (Morton et al., 1994, *J. Theor. Biol.*, DOI: `10.1006/jtbi.1994.1051`), movement rules integrating multiple neighbors (e.g., Time-Minimizing or local-crowded-horizon rules) successfully compress domains of danger in simulation (Viscido et al., 2002, *J. Theor. Biol.*, DOI: `10.1006/jtbi.2002.3025`).
- **Starling Murmurations (Scale-Free Correlations & Undamped Waves):** `[ESTABLISHED]` 3D stereo-tracking of wild European starling (*Sturnus vulgaris*) flocks shows that velocity-fluctuation correlation lengths $\xi$ scale linearly with flock linear size $L$ ($\xi \approx 0.35 L$ for orientation, $0.36 L$ for speed), indicating scale-free coordination independent of flock size (Cavagna et al., 2010, *PNAS*, DOI: `10.1073/pnas.1005766107`). During collective turns, directional changes propagate linearly across the flock as undamped waves at speeds of ~10–40 m/s, governed by behavioral inertia (Attanasi et al., 2014, *Nature Physics*, DOI: `10.1038/nphys3035`). `[CONTESTED]` Whether starling flocks are strictly tuned to a thermodynamic critical point or achieve scale-free correlations via dynamic/topological mechanisms remains debated in statistical physics reviews.
- **Midge Swarms (Confined Potential vs. Environmental Driving):** `[ESTABLISHED]` In laboratory *Chironomus riparius* midge swarms, individuals lack global polarization but remain bound within an effective large-scale harmonic potential well, exhibiting virial-like kinetic-to-potential balance and short-range velocity correlations (Kelley & Ouellette, 2013, *Scientific Reports*, DOI: `10.1038/srep01073`). `[CONTESTED]` Wild midge swarms exhibit long-range correlations scaling with swarm size $N$ (Attanasi et al., 2014, *Nature Physics*, DOI: `10.1038/nphys3035` / *PLOS Comput. Biol.*), a discrepancy attributed to external environmental perturbations (e.g., wind gusts, light gradients) present in the wild but absent in static lab enclosures.
- **Abstract Tracking-Ambiguity / Confusion Effect:** `[ESTABLISHED]` Predator strike success declines sharply with increasing prey group size (e.g., largemouth bass hunting silvery minnows in schools of $\ge 8$ individuals) unless an "odd" phenotypically distinct target is present (Landeau & Terborgh, 1986, *Animal Behaviour*, DOI: `10.1016/S0003-3472(86)80208-1`). Connectionist neural-network models (Krakauer, 1995, *Behav. Ecol. Sociobiol.*, DOI: `10.1007/BF00177338`) and empirical stickleback–*Daphnia* tracking experiments confirm that multiple similar moving targets overload perceptual bottlenecks, increasing spatial targeting error (Ioannou et al., 2008, *Behavioral Ecology*, DOI: `10.1093/beheco/arm109`). Higher target density, unpredictable trajectories, and speed variation further degrade multi-target visual tracking (Scott-Samuel et al., 2015, *Behav. Ecol. Sociobiol.*, DOI: `10.1007/s00265-015-1885-1`; Hogan et al., 2016, *Behavioral Ecology*, DOI: `10.1093/beheco/arw081`; Hogan et al., 2017, *Animal Behaviour*, DOI: `10.1016/j.anbehav.2016.11.022`).

---

## 3) Equations

### 3.1 Selfish Herd Domain of Danger (Hamilton, 1971; Viscido et al., 2002)
For agent $i$ at position $\mathbf{x}_i \in \mathbb{R}^d$ ($d \in \{2,3\}$) within a group of $N$ agents, its Voronoi cell (domain of danger) is:
$$V_i = \left\{ \mathbf{y} \in \Omega \;\middle|\; \|\mathbf{y} - \mathbf{x}_i\|_2 \le \|\mathbf{y} - \mathbf{x}_j\|_2 \;\;\forall j \neq i \right\}$$
- $\mathbf{x}_i, \mathbf{x}_j$: agent positions ($\text{m}$).
- $\Omega \subset \mathbb{R}^d$: bounded arena or convex hull ($\text{m}^d$).
- $A_i = \text{Measure}(V_i)$: area ($\text{m}^2$) in 2D or volume ($\text{m}^3$) in 3D representing relative predation risk under random-appearance ambush (Hamilton, 1971, DOI: `10.1016/0022-5193(71)90189-5`; Viscido et al., 2002, DOI: `10.1006/jtbi.2002.3025`).

### 3.2 Fountain Maneuver Steering Law (Hall et al., 1986)
Given pursuer position $\mathbf{x}_p$ and agent position $\mathbf{x}_i$, let $\hat{\mathbf{u}}_{ip} = \frac{\mathbf{x}_p - \mathbf{x}_i}{\|\mathbf{x}_p - \mathbf{x}_i\|_2}$ be the unit vector toward the pursuer. The desired escape heading $\hat{\mathbf{h}}_i^*$ places the pursuer at the edge of agent $i$'s posterior blind angle $\beta_{\text{blind}}$:
$$\cos\left(\pi - \frac{\beta_{\text{blind}}}{2}\right) = \hat{\mathbf{h}}_i^* \cdot \hat{\mathbf{u}}_{ip}$$
In 2D (or the local plane spanned by $\hat{\mathbf{u}}_{ip}$ and the agent's lateral normal $\hat{\mathbf{n}}_i$), the agent turns by signed angle $\pm \left(\pi - \frac{\beta_{\text{blind}}}{2}\right)$ away from $\hat{\mathbf{u}}_{ip}$, choosing the sign that increases lateral distance from the pursuer's velocity vector $\mathbf{v}_p$ (Hall et al., 1986, DOI: `10.1007/BF00397579`).
- $\beta_{\text{blind}}$: posterior blind-zone full angle ($\text{rad}$ or $^\circ$, typically $60^\circ$).
- $\hat{\mathbf{h}}_i^*$: desired unit heading vector (dimensionless).

### 3.3 Flash Expansion Threshold & Radial Acceleration (Romey & Lamb, 2015; Romey et al., 2015)
Let $s_i(t) \in \{0, 1\}$ denote whether agent $i$ is in an alerted escape state. Agent $i$ transitions to $s_i = 1$ if it directly detects a pursuer within $R_{\text{det}}$ OR if the count of alerted topological/metric neighbors exceeds threshold $K_{\text{thresh}}$:
$$s_i(t + \Delta t) = \mathbb{I}\left( \|\mathbf{x}_i - \mathbf{x}_p\|_2 < R_{\text{det}} \;\lor\; \sum_{j \in \mathcal{N}_i} s_j(t) \ge K_{\text{thresh}} \right)$$
While $s_i = 1$ (for duration $\tau_{\text{FE}}$), normal cohesion is suppressed and agent $i$ accelerates radially away from both the threat and local group centroid $\bar{\mathbf{x}}_i$:
$$\mathbf{a}_i^{\text{FE}} = a_{\text{burst}} \cdot \text{unit}\left( w_p \frac{\mathbf{x}_i - \mathbf{x}_p}{\|\mathbf{x}_i - \mathbf{x}_p\|_2 + \epsilon} + w_c \frac{\mathbf{x}_i - \bar{\mathbf{x}}_i}{\|\mathbf{x}_i - \bar{\mathbf{x}}_i\|_2 + \epsilon} \right)$$
- $R_{\text{det}}$: threat detection radius ($\text{m}$).
- $K_{\text{thresh}}$: quorum threshold of alerted neighbors (dimensionless count, e.g., $\ge 4$ in $N=24$ whirligigs; Romey & Lamb, 2015, DOI: `10.1371/journal.pone.0136467`).
- $a_{\text{burst}}$: burst acceleration ($\text{m/s}^2$); $w_p, w_c$: dimensionless weights; $\epsilon > 0$: numerical regularizer ($\text{m}$).

### 3.4 Scale-Free Velocity Correlation & Undamped Turn Wave (Cavagna et al., 2010; Attanasi et al., 2014)
Defining velocity fluctuations $\delta \mathbf{v}_i = \mathbf{v}_i - \frac{1}{N}\sum_{k=1}^N \mathbf{v}_k$, the connected spatial correlation function is:
$$C(r) = \frac{1}{c_0} \frac{\sum_{i \neq j} \delta \mathbf{v}_i \cdot \delta \mathbf{v}_j \, \delta(r - r_{ij})}{\sum_{i \neq j} \delta(r - r_{ij})}$$
where $r_{ij} = \|\mathbf{x}_i - \mathbf{x}_j\|_2$ ($\text{m}$) and $c_0$ normalizes $C(0) = 1$. The correlation length $\xi$ (first zero-crossing $C(\xi) = 0$) satisfies:
$$\xi = a L$$
with $a \approx 0.35$ for orientation and $a \approx 0.36$ for speed in starling flocks of linear span $L$ ($\text{m}$) (Cavagna et al., 2010, DOI: `10.1073/pnas.1005766107`). Collective turns propagate linearly with distance $x(t) = c_s t$ at wave speed $c_s$ ($\text{m/s}$) (Attanasi et al., 2014, DOI: `10.1038/nphys3035`).

### 3.5 Midge Swarm Harmonic Confinement (Kelley & Ouellette, 2013)
In laboratory midge swarms, average radial acceleration toward the swarm center $\mathbf{x}_0$ scales linearly with displacement:
$$\langle \mathbf{a}_i(\mathbf{r}_i) \rangle = -k_{\text{eff}} (\mathbf{x}_i - \mathbf{x}_0)$$
corresponding to an effective harmonic potential $U(\mathbf{r}_i) = \frac{1}{2} k_{\text{eff}} \|\mathbf{x}_i - \mathbf{x}_0\|_2^2$, where $k_{\text{eff}}$ ($\text{s}^{-2}$) is the effective spring stiffness (Kelley & Ouellette, 2013, DOI: `10.1038/srep01073`).

### 3.6 Abstract Tracking-Ambiguity / Confusion-Effect Error (Ioannou et al., 2008; Krakauer, 1995)
In abstract multi-target tracking, a pursuer's spatial targeting error $\sigma_{\text{err}}$ ($\text{m}$) increases monotonically with the number of visually similar targets $N_{\text{vis}}$ inside its perceptual window, reducing capture probability $P_{\text{cap}}$:
$$\sigma_{\text{err}}(N_{\text{vis}}) = \sigma_0 + \alpha \ln(N_{\text{vis}}) \quad \text{or} \quad P_{\text{cap}}(N_{\text{vis}}) \propto \exp\left(-\frac{\sigma_{\text{err}}(N_{\text{vis}})^2}{2 r_{\text{catch}}^2}\right)$$
`[SPECULATIVE]` Note: While Ioannou et al. (2008, DOI: `10.1093/beheco/arm109`) and Krakauer (1995, DOI: `10.1007/BF00177338`) establish that targeting error increases and strike success decreases with $N_{\text{vis}}$ due to neural/perceptual bottlenecks, the exact logarithmic-Gaussian functional form above is an abstract simulator parameterization rather than a universal closed-form biological law.
- $\sigma_0$: baseline single-target error ($\text{m}$); $\alpha$: confusion scaling factor ($\text{m}$); $r_{\text{catch}}$: capture radius ($\text{m}$).

---

## 4) Algorithm Pseudocode

```python
# Decentralized Anti-Predator Swarm Step (2D/3D)
# Combines Selfish-Herd Cohesion, Quorum Flash Expansion, and Fountain Evasion

def step_agent(i, agents, pursuer, dt, params):
    pos_i, vel_i = agents[i].pos, agents[i].vel
    neighbors = get_topological_or_metric_neighbors(i, agents, params.k_topo, params.r_sense)

    # 1. Threat detection & Trafalgar social-contagion quorum (Romey & Lamb, 2015)
    dist_p = norm(pursuer.pos - pos_i)
    direct_threat = (dist_p < params.r_detect)
    alerted_neighbors = sum(1 for j in neighbors if agents[j].state == "FLASH")

    if direct_threat or (alerted_neighbors >= params.k_quorum):
        if agents[i].cooldown <= 0:
            agents[i].state = "FLASH"
            agents[i].timer = params.tau_flash
    elif dist_p < params.r_fountain:
        agents[i].state = "FOUNTAIN"
    else:
        agents[i].state = "CRUISE"

    # 2. Compute steering acceleration based on state
    if agents[i].state == "FLASH":
        # Radial burst away from threat & local centroid (Magurran & Pitcher, 1987)
        centroid = mean([agents[j].pos for j in neighbors]) if neighbors else pos_i
        dir_away_p = unit(pos_i - pursuer.pos)
        dir_away_c = unit(pos_i - centroid)
        a_cmd = params.a_burst * unit(params.w_p * dir_away_p + params.w_c * dir_away_c)
        agents[i].timer -= dt
        if agents[i].timer <= 0:
            agents[i].state = "CRUISE"
            agents[i].cooldown = params.tau_cooldown

    elif agents[i].state == "FOUNTAIN":
        # Steer to keep pursuer at edge of posterior blind angle (Hall et al., 1986)
        u_ip = unit(pursuer.pos - pos_i)
        lateral = cross_or_perp_away_from(u_ip, pursuer.vel)
        theta_escape = pi - 0.5 * params.beta_blind  # e.g., 150 deg from u_ip
        h_star = cos(theta_escape) * u_ip + sin(theta_escape) * lateral
        a_cmd = params.k_turn * (params.v_cruise * h_star - vel_i) + separation_force(i, neighbors)

    else:  # CRUISE: Selfish-herd / flocking cohesion (Viscido et al., 2002; Cavagna et al., 2010)
        a_align = params.w_align * (mean_vel(neighbors) - vel_i)
        a_cohere = params.w_cohere * local_crowded_horizon_dir(i, neighbors)
        a_sep = params.w_sep * separation_force(i, neighbors)
        a_cmd = a_align + a_cohere + a_sep

    # 3. Integrate bounded kinematics
    vel_next = clamp_speed(vel_i + a_cmd * dt, params.v_min, params.v_max)
    pos_next = pos_i + vel_next * dt
    return pos_next, vel_next
```

---

## 5) Known Limitations / Failure Modes

- **False-Alarm Cascades & Energy Exhaustion:** `[ESTABLISHED]` If the flash-expansion quorum threshold $K_{\text{thresh}}$ is set too low ($K_{\text{thresh}} = 1$ or $2$), noisy sensor readings trigger unnecessary group-wide dispersions, fragmenting the swarm and wasting energy (Romey & Lamb, 2015, DOI: `10.1371/journal.pone.0136467`).
- **Oddity Breakdown of Confusion Effect:** `[ESTABLISHED]` Any agent whose appearance, speed, or trajectory differs markedly from the group ("oddity effect") breaks the predator's tracking ambiguity and suffers disproportionately high targeting success (Landeau & Terborgh, 1986, DOI: `10.1016/S0003-3472(86)80208-1`).
- **Selfish Herd Edge-Lock & Fragmentation:** `[ESTABLISHED]` Simple nearest-neighbor selfish-herd rules can trap agents in small isolated clusters rather than forming a single cohesive group, failing to reduce average domain of danger (Morton et al., 1994, DOI: `10.1006/jtbi.1994.1051`; Viscido et al., 2002, DOI: `10.1006/jtbi.2002.3025`).
- **Fountain Maneuver Breakdown Under Multi-Pursuer Attacks:** `[SPECULATIVE]` The classic fountain maneuver assumes a single directional threat; simultaneous attacks from opposite flanks can trap split sub-groups between pursuers (inferred from Hall et al., 1986 single-predator geometry, DOI: `10.1007/BF00397579`).
- **Lab-to-Wild Correlation Mismatch:** `[ESTABLISHED]` Purely local, unperturbed attraction models (like static lab midge swarms) produce short-range correlations and fail to reproduce the scale-free response of wild swarms unless environmental driving or topological alignment is included (Kelley & Ouellette, 2013, DOI: `10.1038/srep01073`; Attanasi et al., 2014, DOI: `10.1038/nphys3035`).

---

## 6) Parameter Ranges from Literature

| Parameter | Symbol | Empirical / Literature Value | Context / Organism | Source |
| :--- | :--- | :--- | :--- | :--- |
| Posterior blind angle | $\beta_{\text{blind}}$ | $\approx 60^\circ$ (escape heading $\sim 130^\circ\text{--}155^\circ$ from threat) | Fish school fountain maneuver | Hall et al., 1986 (DOI: `10.1007/BF00397579`) |
| Flash expansion quorum | $K_{\text{thresh}}$ | $\ge 4$ alerted individuals (out of $N=24$) | Whirligig beetle swarms | Romey & Lamb, 2015 (DOI: `10.1371/journal.pone.0136467`) |
| Confusion group-size threshold | $N_{\text{conf}}$ | $\ge 8$ individuals (sharp drop in capture) | Largemouth bass on minnows | Landeau & Terborgh, 1986 (DOI: `10.1016/S0003-3472(86)80208-1`) |
| Correlation-to-size ratio | $a = \xi / L$ | $0.35$ (orientation), $0.36$ (speed) | Wild starling flocks | Cavagna et al., 2010 (DOI: `10.1073/pnas.1005766107`) |
| Turn-wave propagation speed | $c_s$ | $\sim 10\text{--}40\text{ m/s}$ (typically $>20\text{ m/s}$) | Wild starling murmurations | Attanasi et al., 2014 (DOI: `10.1038/nphys3035`) |
| Topological neighbor count | $n_c$ | $\sim 6\text{--}7$ nearest neighbors | Wild starling flocks | Cavagna et al., 2010 (DOI: `10.1073/pnas.1005766107`) |

---

## 7) Implementation Notes for a 2D/3D Simulator

- **Neighbor Queries (`k_topo` vs. Metric):** Use a $k$-d tree or spatial hash grid to support both metric radii ($r_{\text{sense}}$) for flash-expansion contagion and topological $k$-nearest neighbors ($k_{\text{topo}} \approx 6\text{--}7$) for starling-like alignment (Cavagna et al., 2010, DOI: `10.1073/pnas.1005766107`).
- **3D Fountain Plane Selection:** In 2D, the lateral escape normal to $\hat{\mathbf{u}}_{ip}$ has two choices (left/right). In 3D, project the pursuer's velocity $\mathbf{v}_p$ onto the plane orthogonal to $\hat{\mathbf{u}}_{ip}$ and steer along the component away from $\mathbf{v}_p$ (or use agent $i$'s current lateral velocity to break symmetry smoothly when $\mathbf{v}_p \parallel \hat{\mathbf{u}}_{ip}$).
- **Voronoi Domain of Danger Efficiency:** Exact 3D Voronoi tessellation at every timestep is $O(N \log N)$ to $O(N^2)$ and unnecessary for decentralized agents; approximate the selfish-herd gradient using the **local crowded horizon** (weighted sum of unit vectors to neighbors within $r_{\text{sense}}$) as validated by Viscido et al. (2002, DOI: `10.1006/jtbi.2002.3025`).
- **Cooldown & Re-Aggregation Hysteresis:** Include a refractory cooldown $\tau_{\text{cooldown}}$ after `FLASH` state expires so agents do not immediately re-trigger on lingering neighbor alerts and can smoothly re-coalesce under selfish-herd cohesion.
- **Abstract Pursuer Confusion Module:** To benchmark swarm evasion without modeling biological vision, implement an abstract multi-target tracker for the pursuer that computes targeting error $\sigma_{\text{err}}$ as a function of target count $N_{\text{vis}}$ inside its field of view, angular velocity dispersion, and target-appearance similarity (Ioannou et al., 2008, DOI: `10.1093/beheco/arm109`; Scott-Samuel et al., 2015, DOI: `10.1007/s00265-015-1885-1`).

---

## 8) Reading List

1. **Attanasi, A., Cavagna, A., Del Castello, L., et al. (2014).** Information transfer and behavioural inertia in starling flocks. *Nature Physics*, 10, 691–696. DOI: `10.1038/nphys3035`
2. **Cavagna, A., Cimarelli, A., Giardina, I., et al. (2010).** Scale-free correlations in starling flocks. *PNAS*, 107(26), 11865–11870. DOI: `10.1073/pnas.1005766107`
3. **Hall, S. J., Wardle, C. S., & MacLennan, D. N. (1986).** Predator evasion in a fish school: test of a model for the fountain effect. *Marine Biology*, 91, 143–148. DOI: `10.1007/BF00397579`
4. **Hamilton, W. D. (1971).** Geometry for the selfish herd. *Journal of Theoretical Biology*, 31(2), 295–311. DOI: `10.1016/0022-5193(71)90189-5`
5. **Hogan, B. G., Cuthill, I. C., & Scott-Samuel, N. E. (2016).** Dazzle camouflage, target tracking, and the confusion effect. *Behavioral Ecology*, 27(5), 1547–1551. DOI: `10.1093/beheco/arw081`
6. **Hogan, B. G., Cuthill, I. C., & Scott-Samuel, N. E. (2017).** Dazzle camouflage and the confusion effect: the influence of varying speed on target tracking. *Animal Behaviour*, 123, 349–353. DOI: `10.1016/j.anbehav.2016.11.022`
7. **Ioannou, C. C., Tosh, C. R., Neville, L., & Krause, J. (2008).** The confusion effect—from neural networks to reduced predation risk. *Behavioral Ecology*, 19(1), 126–130. DOI: `10.1093/beheco/arm109`
8. **Kelley, D. H., & Ouellette, N. T. (2013).** Emergent dynamics of laboratory insect swarms. *Scientific Reports*, 3, 1073. DOI: `10.1038/srep01073`
9. **Krakauer, D. C. (1995).** Groups confuse predators by exploiting perceptual bottlenecks: a connectionist model of the confusion effect. *Behavioral Ecology and Sociobiology*, 36, 421–429. DOI: `10.1007/BF00177338`
10. **Landeau, L., & Terborgh, J. (1986).** Oddity and the 'confusion effect' in predation. *Animal Behaviour*, 34(5), 1372–1380. DOI: `10.1016/S0003-3472(86)80208-1`
11. **Magurran, A. E., & Pitcher, T. J. (1987).** Provenance, shoal size and the sociobiology of predator-evasion behaviour in minnow shoals. *Proceedings of the Royal Society B*, 229(1257), 439–465. DOI: `10.1098/rspb.1987.0004`
12. **Morton, T. L., Haefner, J. W., Nugala, V., Decino, R. D., & Mendes, L. (1994).** The selfish herd revisited: Do simple movement rules reduce relative predation risk? *Journal of Theoretical Biology*, 167(1), 73–79. DOI: `10.1006/jtbi.1994.1051`
13. **Partridge, B. L. (1982).** The structure and function of fish schools. *Scientific American*, 246(6), 114–123. DOI: `10.1038/scientificamerican0682-114`
14. **Romey, W. L., & Lamb, A. R. (2015).** Flash expansion threshold in whirligig swarms. *PLOS ONE*, 10(8), e0136467. DOI: `10.1371/journal.pone.0136467`
15. **Romey, W. L., Smith, A. L., & Buhl, J. (2015).** Flash expansion and the repulsive herd. *Animal Behaviour*, 110, 171–178. DOI: `10.1016/j.anbehav.2015.09.025`
16. **Scott-Samuel, N. E., Holmes, G., Baddeley, R., & Cuthill, I. C. (2015).** Moving in groups: how density and unpredictable motion affect predation risk. *Behavioral Ecology and Sociobiology*, 69, 867–872. DOI: `10.1007/s00265-015-1885-1`
17. **Treherne, J. E., & Foster, W. A. (1981).** Group transmission of predator avoidance behaviour in a marine insect: the Trafalgar effect. *Animal Behaviour*, 29(3), 911–917. DOI: `10.1016/S0003-3472(81)80028-0`
18. **Viscido, S. V., Miller, M., & Wethey, D. S. (2002).** The dilemma of the selfish herd: the search for a realistic movement rule. *Journal of Theoretical Biology*, 217(2), 183–194. DOI: `10.1006/jtbi.2002.3025`
