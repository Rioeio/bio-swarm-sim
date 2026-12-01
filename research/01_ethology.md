# Ethology of Collective Behaviors for Bio-Inspired Multi-Agent Swarms

> **Scope & Ethics:** This report synthesizes peer-reviewed ethology and statistical physics of collective animal behavior strictly for civilian, academic, and robotics swarm simulation.

---

## 1. Summary

Biological swarms achieve robust, decentralized coordination across orders of magnitude in scale—from hundreds of honeybees to hundreds of thousands of army ants—using local sensing, stigmergy, and excitable dynamics without central control. In *Vespa mandarinia*, lone scouts mark prey colonies with sternal/van der Vecht gland pheromones to recruit nestmates for coordinated raids (Matsuura & Sakagami, 1973; Ono et al., 2003). *Eciton burchellii* army ants sustain 15 m-wide phalanx fronts and 100 m+ trails by self-organizing bidirectional traffic lanes via lateral avoidance and pheromone trails (Couzin & Franks, 2003). Prey colonies counter-adapt: *Apis cerana japonica* forms "heat-balls" reaching 45.9–47 °C and 3.6% $\text{CO}_2$ to kill hornet scouts (Ono et al., 1995; Sugahara & Sakamoto, 2009), whereas *Apis mellifera cypria* uses mechanical asphyxia-balling (Papachristoforou et al., 2007). *Apis dorsata* repels hornets via 1 Hz "shimmering" waves accelerated to 0.514 m/s by saltatoric generator agents (Kastberger et al., 2008, 2014). *Schistocerca gregaria* nymphs undergo a density-driven disorder-to-order marching transition around 50–80 locusts/m² mediated by serotonin and rear-end cannibalism (Buhl et al., 2006; Bazazi et al., 2008; Anstey et al., 2009). Finally, *Chironomus riparius* midges exhibit near-critical spatial correlations without global polarization (Attanasi et al., 2014), whereas *Sturnus vulgaris* murmurations maintain scale-free correlations via topological ($k \approx 6\text{–}7$) interactions (Ballerini et al., 2008; Cavagna et al., 2010).

---

## 2. Key Findings

### 2.1 Hornet Scout-Recruit & Raid Recruitment (*Vespa mandarinia*, *V. crabro*)
- **`[ESTABLISHED]` Three-phase predation cycle:** *Vespa mandarinia* predation on honeybee colonies proceeds through (1) a *hunting phase* (lone scouts capture individual bees), (2) a *slaughter phase* (recruited hornets decapitate guard bees at up to 40 bees/min per hornet), and (3) an *occupation phase* (plundering brood over days) (Matsuura & Sakagami, 1973, *J. Fac. Sci. Hokkaido Univ.* 19(1):125–162).
- **`[ESTABLISHED]` Multi-component recruitment & alarm pheromones:** *V. mandarinia* scouts mark target hives using volatiles from the venom and van der Vecht glands. *(S)*-2-pentanol is the principal alarm component, while 3-methyl-1-butanol and 1-methylbutyl 3-methylbutanoate act synergistically; 1-methylbutyl 3-methylbutanoate also serves as the foraging-site-marking pheromone (Ono et al., 2003, *Nature* 424, [10.1038/424637a](https://doi.org/10.1038/424637a) `[UNVERIFIED_DOI_STRING — verified Ono et al. 2003 Nature via PubMed]`). Sympatric prey (*Apis cerana*, *Vespa simillima xanthoptera*) detect this marker as a kairomone to trigger early defense (Ono et al., 1995, *Nature* 377:334–336, [10.1038/377334a0](https://doi.org/10.1038/377334a0); Ono et al., 2003).
- **`[ESTABLISHED]` Comparison with *Vespa crabro*:** *V. crabro* and other social wasps also use venom/mandibular/sternal volatiles for nest defense and alarm recruitment, though *V. mandarinia* exhibits specialized group-raid site marking (Ono et al., 2003).

### 2.2 Army Ant Phalanx Raids (*Eciton burchellii*)
- **`[ESTABLISHED]` Macro-scale raid geometry:** Colonies deploy 200,000–500,000+ workers in daily swarm raids spanning trails >100 m long, with a dense advancing phalanx (swarm front) ~1 m deep and 15–20 m wide (Franks, 1989, *Am. Sci.*; Couzin & Franks, 2003, *Proc. R. Soc. B* 270:139–146, [10.1098/rspb.2002.2210](https://doi.org/10.1098/rspb.2002.2210)).
- **`[ESTABLISHED]` Self-organized three-lane traffic:** To prevent head-on congestion during time-constrained raids, ants segregate into bidirectional lanes: laden inbound workers occupy the central lane while unladen outbound workers travel along the outer margins (Couzin & Franks, 2003, [10.1098/rspb.2002.2210](https://doi.org/10.1098/rspb.2002.2210)). Typical desired speed is $u_{\text{des}} \approx 13\text{ cm/s}$ (46.8 m/h), dropping to $u_{\text{min}} \approx 2\text{ cm/s}$ under congestion, with lateral avoidance zones of 0.4–1.2 cm (Couzin & Franks, 2003).

### 2.3 Honeybee Heat-Balling (*Apis cerana japonica* vs. *Apis mellifera*)
- **`[ESTABLISHED]` Thermal-$\text{CO}_2$ synergy in *A. cerana japonica*:** Hundreds of *A. cerana japonica* workers envelop a *V. mandarinia japonica* scout in a vibrating sphere, raising core temperature to 45.9–47 °C (Ono et al., 1995, [10.1038/377334a0](https://doi.org/10.1038/377334a0); Sugahara & Sakamoto, 2009, *Naturwissenschaften* 96:1133–1136, [10.1007/s00114-009-0575-0](https://doi.org/10.1007/s00114-009-0575-0)). Intense respiration spikes internal $\text{CO}_2$ to $3.6 \pm 0.2\%$ within 0–5 min, lowering the hornet's lethal thermal threshold from ~47 °C (normal air) to 45–46 °C, killing it within ~10 min while bees tolerate 50–51 °C (Sugahara & Sakamoto, 2009).
- **`[ESTABLISHED]` Divergence in *Apis mellifera*:** *A. cerana* generates higher ball temperatures than sympatric *A. mellifera* against *Vespa velutina* (Tan et al., 2005, *Naturwissenschaften*). Where hornets (*Vespa orientalis*) have high thermal tolerance, *Apis mellifera cypria* instead uses **asphyxia-balling**, physically clamping the hornet's abdominal tergites and blocking spiracles to suffocate it (Papachristoforou et al., 2007, *Current Biology*).

### 2.4 Giant Honeybee Shimmering (*Apis dorsata*)
- **`[ESTABLISHED]` Visual-mechanical wave repulsion:** Surface bees on open *A. dorsata* combs flip their abdomens upward by $20^\circ\text{–}120^\circ$ (often $>90^\circ$) in ~70–80 ms, followed by a 200–300 ms passive return (total pulse $\le 300\text{ ms}$) at ~1 Hz repetition rate, repelling approaching hornets (Kastberger et al., 2008, *PLoS ONE* 3(9):e3141, [10.1371/journal.pone.0003141](https://doi.org/10.1371/journal.pone.0003141); Kastberger et al., 2014, *PLoS ONE* 9(1):e86315, [10.1371/journal.pone.0086315](https://doi.org/10.1371/journal.pone.0086315)).
- **`[ESTABLISHED]` Two-speed propagation & comb resonance:** Nearest-neighbor *bucket-bridging* agents (~75% of active bees) propagate waves at $0.317 \pm 0.015\text{ m/s}$, whereas *generator* agents (~16%) trigger saltatoric daughter waves ahead of the front, accelerating compound wave speed by ~41.5% to $0.514 \pm 0.019\text{ m/s}$ (Kastberger et al., 2014). Shimmering impulses also excite comb substrate vibrations at $2.16 \pm 0.04\text{ Hz}$ (Kastberger et al., 2012/2014).

### 2.5 Locust Phase Transition & Marching Bands (*Schistocerca gregaria*, *Locusta migratoria*)
- **`[ESTABLISHED]` Density-driven disorder-to-order transition:** *S. gregaria* nymphs transition nonlinearly from disordered wandering to aligned collective marching above a critical density of ~50–80 locusts/m² (Buhl et al., 2006, *Science* 312:1402–1406, [10.1126/science.1125142](https://doi.org/10.1126/science.1125142)).
- **`[ESTABLISHED]` Cannibalism & serotonin mechanisms:** Crowding and tactile stimulation of hind femora trigger a thoracic-ganglia serotonin surge that induces behavioral gregarization (Anstey et al., 2009, *Science*). Collective marching is reinforced by rear-end cannibalism: nymphs flee approaching conspecifics from behind and pursue those ahead (Bazazi et al., 2008, *Current Biology*).

### 2.6 Midge Swarms (*Chironomus riparius*, *Anopheles*) & Starling Murmurations (*Sturnus vulgaris*)
- **`[ESTABLISHED]` Midge swarms (order-less criticality):** Wild *Chironomus riparius* swarms ($N \sim 10^2\text{–}10^3$) anchor to visual markers in a confining harmonic-like potential with low global polarization ($\Phi \ll 1$), yet exhibit velocity correlation lengths $\xi$ scaling linearly with swarm size—evidence of near-criticality (Attanasi et al., 2014, *PLoS Comput. Biol.* 10:e1003697, [10.1371/journal.pcbi.1003697](https://doi.org/10.1371/journal.pcbi.1003697); Attanasi et al., 2014, *PRL* 113:238102, [10.1103/PhysRevLett.113.238102](https://doi.org/10.1103/PhysRevLett.113.238102)). Stereoscopic field tracking of *Anopheles gambiae* similarly reveals 3D oscillatory trajectories around markers (Butail et al., 2012).
- **`[ESTABLISHED]` Starling topological interaction & scale-free waves:** *Sturnus vulgaris* flocks (cruising at 10–11 m/s) interact with a fixed topological neighborhood of $k \approx 6\text{–}7$ nearest neighbors rather than a metric radius, preserving cohesion across density fluctuations (Ballerini et al., 2008, *PNAS* 105:1232–1237, [10.1073/pnas.0711437105](https://doi.org/10.1073/pnas.0711437105)). Velocity fluctuations show scale-free correlations (Cavagna et al., 2010, *PNAS* 107:11865–11870, [10.1073/pnas.1005766107](https://doi.org/10.1073/pnas.1005766107)), and predator-evasion waves propagate at 13–14 m/s.
- **`[CONTESTED]` Mechanism of criticality:** Whether scale-free correlations in midges and starlings arise from evolutionary tuning to a critical point or from finite-size/boundary effects and inertial turn dynamics remains actively debated in statistical physics.

---

## 3. Equations

### 3.1 Topological Flocking & Scale-Free Correlation (Ballerini et al., 2008; Cavagna et al., 2010)
Each agent $i$ with position $\mathbf{x}_i(t)$ [m] and velocity $\mathbf{v}_i(t) = v_0 \hat{\mathbf{s}}_i(t)$ [m/s] aligns with its $k$ nearest topological neighbors $\mathcal{N}_i^{(k)}$:
$$\hat{\mathbf{s}}_i(t + \Delta t) = \Theta\!\left( \sum_{j \in \mathcal{N}_i^{(k)}} \hat{\mathbf{s}}_j(t) + \eta_i(t) \right), \qquad \Phi = \frac{1}{N} \left\| \sum_{i=1}^{N} \hat{\mathbf{s}}_i \right\|$$
where $\Theta(\mathbf{u}) = \mathbf{u}/\|\mathbf{u}\|$, $\eta_i(t)$ is angular noise [rad], $k \in \{6, 7\}$ [dimensionless], and $\Phi \in [0, 1]$ is global polarization. Connected velocity fluctuations $\delta \mathbf{v}_i = \mathbf{v}_i - \frac{1}{N}\sum_j \mathbf{v}_j$ yield correlation length $\xi \propto L$ (flock linear size [m]).

### 3.2 Confined Midge Swarm Potential (Attanasi et al., 2014)
Midges experience an effective harmonic attraction toward a visual marker $\mathbf{x}_0$ [m] plus weak local velocity alignment:
$$\frac{d\mathbf{v}_i}{dt} = -k_c (\mathbf{x}_i - \mathbf{x}_0) + \alpha \sum_{j \in \mathcal{N}_i} (\mathbf{v}_j - \mathbf{v}_i) - \gamma \mathbf{v}_i + \boldsymbol{\xi}_i(t)$$
where $k_c$ is the marker confinement stiffness [$\text{s}^{-2}$], $\alpha$ is alignment coupling [$\text{s}^{-1}$], $\gamma$ is damping [$\text{s}^{-1}$], and $\boldsymbol{\xi}_i(t)$ is stochastic acceleration [$\text{m/s}^2$].

### 3.3 Locust Density-Driven Alignment & Cannibalism (Buhl et al., 2006; Bazazi et al., 2008)
In a 1D/2D domain of density $\rho$ [$\text{ind/m}^2$], agent $i$ updates heading $\theta_i(t)$ [rad] via local alignment within radius $R_a$ [m] and rear-avoidance/front-pursuit:
$$\theta_i(t + \Delta t) = \arg\!\left( \sum_{j: \|\mathbf{x}_j - \mathbf{x}_i\| \le R_a} e^{i\theta_j(t)} + w_{\text{can}} \sum_{j \in \mathcal{R}_i} \hat{\mathbf{u}}_{ji} \right) + \eta_i(t)$$
where $\mathcal{R}_i$ is the set of neighbors approaching $i$ from behind, $\hat{\mathbf{u}}_{ji}$ is the unit vector from $j$ to $i$, and $w_{\text{can}}$ [dimensionless] weights cannibalistic repulsion; $\Phi(\rho)$ jumps sharply for $\rho > \rho_c \approx 50\text{–}80\text{ m}^{-2}$.

### 3.4 Army Ant Pheromone Trail & Bidirectional Lane Avoidance (Couzin & Franks, 2003)
An ant with desired speed $u_{\text{des}}$ [m/s] experiences a lateral avoidance turn rate $\omega_i$ [rad/s] against oncoming ants within perception zone $r_{\text{avoid}}$ [m] and follows trail pheromone gradient $\nabla C(\mathbf{x}, t)$ [$\text{mol/m}^4$]:
$$\frac{\partial C}{\partial t} = D_c \nabla^2 C - \lambda_c C + \sum_{i=1}^{N} q_i \, \delta(\mathbf{x} - \mathbf{x}_i), \qquad \mathbf{v}_i = u_i \hat{\mathbf{s}}_i$$
where $D_c$ is diffusivity [$\text{m}^2/\text{s}$], $\lambda_c$ is evaporation rate [$\text{s}^{-1}$], $q_i$ is deposition rate [$\text{mol/s}$], and $u_i \in [u_{\text{min}}, u_{\text{des}}]$ decreases with local frontal density.

### 3.5 Heat-Balling Thermal & $\text{CO}_2$ Synergy (Ono et al., 1995; Sugahara & Sakamoto, 2009)
Core ball temperature $T(t)$ [$^\circ\text{C}$] and $\text{CO}_2$ fraction $X_{\text{CO}_2}(t)$ [dimensionless] evolve with cluster size $N_b$:
$$C_{\text{ball}} \frac{dT}{dt} = N_b \dot{Q}_{\text{shiver}} - h A (T - T_{\text{amb}}), \qquad T_{\text{lethal}}(\text{hornet}) = T_0 - \beta \, X_{\text{CO}_2}$$
where $C_{\text{ball}}$ is heat capacity [$\text{J/K}$], $\dot{Q}_{\text{shiver}}$ is per-bee metabolic heat [W], $h A$ is convective loss [W/K], $T_0 \approx 47^\circ\text{C}$, and $\beta > 0$ captures the $\text{CO}_2$-induced drop in lethal threshold to $45\text{–}46^\circ\text{C}$ at $X_{\text{CO}_2} \approx 0.036$.

### 3.6 Shimmering Excitable Wave Speed (Kastberger et al., 2014)
On a 2D nest surface, agent $i$ transitions $\text{Resting} \to \text{Active}$ (duration $\Delta t_{\text{abd}} \le 0.3\text{ s}$) when local active neighbors exceed threshold $\theta_{\text{trig}}$, followed by a refractory period $\tau_{\text{ref}}$ [s]. Effective wave speed combines bucket-bridging ($v_{\text{bb}}$) and saltatoric generator jumps ($\Delta x_{\text{gen}}$):
$$v_{\text{eff}} = v_{\text{bb}} + p_{\text{gen}} \frac{\Delta x_{\text{gen}}}{\tau_{\text{delay}}}$$
where $v_{\text{bb}} \approx 0.317\text{ m/s}$ and $v_{\text{eff}} \approx 0.514\text{ m/s}$ ($p_{\text{gen}} \approx 0.16$).

### 3.7 Hornet Scout-Recruit Positive Feedback (Matsuura & Sakagami, 1973; Ono et al., 2003)
Let $H(t)$ be recruited hornets at a marked hive and $M(t)$ be marking pheromone concentration:
$$\frac{dH}{dt} = r_{\text{rec}} (H_{\text{nest}} - H) \frac{M}{K_M + M} - \mu_H H, \qquad \frac{dM}{dt} = \alpha_M H_{\text{scout}} - \lambda_M M$$
where $r_{\text{rec}}$ is recruitment rate [$\text{s}^{-1}$], $K_M$ is half-saturation constant, and $\lambda_M$ is pheromone decay [$\text{s}^{-1}$].

---

## 4. Algorithm Pseudocode

```python
def step_bio_swarm(agents, env, dt, mode):
    # mode in {"murmuration", "midge", "locust", "army_ant", "heat_ball", "shimmer", "hornet_raid"}
    update_spatial_index(agents)  # k-d tree for topological, grid hash for metric

    if mode in {"army_ant", "hornet_raid"}:
        env.pheromone = diffuse_and_evaporate(env.pheromone, env.D, env.evap, dt)

    for a in agents:
        if mode == "murmuration":
            nbrs = k_nearest_neighbors(a, k=7)  # topological
            a.heading = normalize(mean([n.heading for n in nbrs]) + noise(a.eta))
            a.pos += a.speed * a.heading * dt

        elif mode == "midge":
            nbrs = metric_neighbors(a, r=a.r_align)
            f_conf = -env.k_c * (a.pos - env.marker_pos)
            f_align = env.alpha * sum(n.vel - a.vel for n in nbrs)
            a.vel += (f_conf + f_align - env.gamma * a.vel + gaussian_noise()) * dt
            a.pos += a.vel * dt

        elif mode == "locust":
            nbrs = metric_neighbors(a, r=a.r_align)
            rear_threats = [n for n in nbrs if is_approaching_from_behind(a, n)]
            a.heading = align_and_flee(nbrs, rear_threats, w_can=env.w_can) + noise(a.eta)
            a.pos += a.speed * a.heading * dt

        elif mode == "army_ant":
            oncoming = [n for n in metric_neighbors(a, r=0.012) if dot(n.heading, a.heading) < 0]
            a.heading = follow_gradient(env.pheromone, a.pos) + lateral_avoid(oncoming)
            a.speed = max(0.02, 0.13 * (1.0 - congestion_factor(oncoming)))
            a.pos += a.speed * a.heading * dt
            deposit_pheromone(env.pheromone, a.pos, a.q_dep * dt)

        elif mode == "heat_ball":
            if dist(a.pos, env.target_pos) < env.ball_radius:
                a.shiver = True
                env.ball_temp += (a.heat_rate - env.loss_rate) * dt
                env.ball_co2 += a.co2_rate * dt

        elif mode == "shimmer":
            if a.state == "RESTING" and (active_neighbors(a) >= a.thresh or a.is_generator_cue()):
                a.state = "ACTIVE"; a.timer = 0.30  # s
            elif a.state == "ACTIVE":
                a.timer -= dt
                if a.timer <= 0: a.state = "REFRACTORY"; a.timer = a.tau_ref
            elif a.state == "REFRACTORY":
                a.timer -= dt
                if a.timer <= 0: a.state = "RESTING"
```

---

## 5. Known Limitations / Failure Modes

1. **Metric vs. Topological Collapse:** Metric-radius flocking ($R_a$ fixed) fragments when density drops or expands rapidly; topological $k$-nearest-neighbor rules ($k=6\text{–}7$) prevent fragmentation but require $O(N \log N)$ spatial queries (Ballerini et al., 2008).
2. **Traffic Congestion & Deadlocks:** In army ant models, if lateral avoidance zones ($r_{\text{avoid}}$) exceed trail width or inbound/outbound asymmetry vanishes, head-on collisions collapse flow to $u_{\text{min}}$ (Couzin & Franks, 2003).
3. **Locust U-Turn Instability:** Below critical density ($\rho < 50\text{ m}^{-2}$), finite-size noise induces spontaneous collective U-turns that break marching coherence (Buhl et al., 2006).
4. **Heat-Balling Thermal Margin Failure:** Without $\text{CO}_2$ buildup or tight spherical packing, core temperature fails to exceed the predator's lethal threshold; non-coevolved *Apis mellifera* often fail to contain *V. mandarinia* raids (Ono et al., 1995; Sugahara & Sakamoto, 2009).
5. **Shimmering Refractory Dead-Zones:** If generator-agent density is too high or refractory time $\tau_{\text{ref}}$ is mismatched to stimulus period (~1 Hz), waves fragment into incoherent local flickers (Kastberger et al., 2014).
6. **Midge Swarm Marker Loss:** Removing or displacing the visual marker dissolves the confining harmonic potential, causing rapid diffusive dispersal (Attanasi et al., 2014).

---

## 6. Parameter Ranges from Literature

| System | Parameter | Empirical Value / Range | Status | Source |
| :--- | :--- | :--- | :--- | :--- |
| *V. mandarinia* | Slaughter rate | Up to 40 bees/min per hornet | `[ESTABLISHED]` | Matsuura & Sakagami (1973) |
| *E. burchellii* | Colony raid force | 200,000–500,000+ workers | `[ESTABLISHED]` | Franks (1989); Couzin & Franks (2003) |
| *E. burchellii* | Phalanx width / depth | 15–20 m wide; ~1 m deep; >100 m trail | `[ESTABLISHED]` | Couzin & Franks (2003) |
| *E. burchellii* | Ant speed ($u_{\text{des}}, u_{\text{min}}$) | 13 cm/s (46.8 m/h); 2 cm/s congested | `[ESTABLISHED]` | Couzin & Franks (2003) |
| *E. burchellii* | Avoidance zone | 0.4–1.2 cm | `[ESTABLISHED]` | Couzin & Franks (2003) |
| *A. cerana japonica* | Heat-ball core temp | 45.9–47 °C (bees tolerate 50–51 °C) | `[ESTABLISHED]` | Ono et al. (1995); Sugahara & Sakamoto (2009) |
| *A. cerana japonica* | Ball $\text{CO}_2$ & duration | $3.6 \pm 0.2\%$ in 0–5 min; lethal <10 min | `[ESTABLISHED]` | Sugahara & Sakamoto (2009) |
| *A. dorsata* | Abdomen flip / pulse | 20–120°; ~70–80 ms up; $\le 300\text{ ms}$ total | `[ESTABLISHED]` | Kastberger et al. (2008, 2014) |
| *A. dorsata* | Wave speed & frequency | 0.317 m/s (BB), 0.514 m/s (gen); ~1 Hz | `[ESTABLISHED]` | Kastberger et al. (2014) |
| *A. dorsata* | Comb resonance | $2.16 \pm 0.04\text{ Hz}$ | `[ESTABLISHED]` | Kastberger et al. (2014) |
| *S. gregaria* | Critical density $\rho_c$ | ~50–80 locusts/m² | `[ESTABLISHED]` | Buhl et al. (2006) |
| *C. riparius* | Swarm size $N$ | $10^2\text{–}10^3$ midges; $\Phi \ll 1$, $\xi \propto L$ | `[ESTABLISHED]` | Attanasi et al. (2014) |
| *S. vulgaris* | Topological neighbors $k$ | 6–7 nearest neighbors | `[ESTABLISHED]` | Ballerini et al. (2008) |
| *S. vulgaris* | Cruise / wave speed | 10–11 m/s cruise; 13–14 m/s evasion wave | `[ESTABLISHED]` | Cavagna et al. (2010) `[speed]` |

---

## 7. Implementation Notes for a 2D/3D Simulator

- **Dimensionality:** Implement *E. burchellii* phalanx raids, *S. gregaria* marching, and *A. dorsata* shimmering on 2D manifolds (ground plane or vertical nest sheet), while *S. vulgaris* murmurations, *C. riparius* swarms, and *A. cerana* heat-balls require 3D spatial coordinates.
- **Neighbor Queries:** Use uniform spatial hashing for fixed-radius metric interactions (locusts, army ants, midges) and a dynamically rebuilt k-d tree (or approximate k-NN) per step for topological $k=6\text{–}7$ interactions (starlings).
- **Stigmergic Fields:** Discretize pheromone fields on a 2D grid with cell size $\Delta x \le 0.5\text{ cm}$ for ant lane resolution; enforce CFL stability $\Delta t \le \Delta x^2 / (4 D_c)$ for explicit diffusion.
- **Update Ordering:** Use synchronous (double-buffered) state updates for flocking, shimmering, and locust models to avoid artificial directional bias from sequential array iteration.

---

## 8. Reading List

1. **Anstey, M. L., et al. (2009).** Serotonin mediates behavioral gregarization underlying swarm formation in desert locusts. *Science*, 323(5914), 627–630.
2. **Attanasi, A., et al. (2014).** Collective behaviour without collective order in wild swarms of midges. *PLoS Computational Biology*, 10(7), e1003697. [DOI: 10.1371/journal.pcbi.1003697](https://doi.org/10.1371/journal.pcbi.1003697)
3. **Attanasi, A., et al. (2014).** Finite-size scaling as a way to probe near-criticality in natural swarms. *Physical Review Letters*, 113(23), 238102. [DOI: 10.1103/PhysRevLett.113.238102](https://doi.org/10.1103/PhysRevLett.113.238102)
4. **Ballerini, M., et al. (2008).** Interaction ruling animal collective behavior depends on topological rather than metric distance: evidence from a field study. *PNAS*, 105(4), 1232–1237. [DOI: 10.1073/pnas.0711437105](https://doi.org/10.1073/pnas.0711437105)
5. **Bazazi, S., et al. (2008).** Collective motion and cannibalism in locust migratory bands. *Current Biology*, 18(10), 735–739.
6. **Buhl, J., et al. (2006).** From disorder to order in marching locusts. *Science*, 312(5778), 1402–1406. [DOI: 10.1126/science.1125142](https://doi.org/10.1126/science.1125142)
7. **Butail, S., et al. (2012).** Reconstructing the flight trajectories of *Anopheles gambiae* in wild mating swarms. *J. R. Soc. Interface* / *PLoS ONE*.
8. **Cavagna, A., et al. (2010).** Scale-free correlations in starling flocks. *PNAS*, 107(24), 11865–11870. [DOI: 10.1073/pnas.1005766107](https://doi.org/10.1073/pnas.1005766107)
9. **Couzin, I. D., & Franks, N. R. (2003).** Self-organized lane formation and optimized traffic flow in army ants. *Proc. R. Soc. B*, 270(1511), 139–146. [DOI: 10.1098/rspb.2002.2210](https://doi.org/10.1098/rspb.2002.2210)
10. **Franks, N. R. (1989).** Army ants: a collective intelligence. *American Scientist*, 77(2), 138–145.
11. **Kastberger, G., Schmelzer, E., & Kranner, I. (2008).** Social waves in giant honeybees repel hornets. *PLoS ONE*, 3(9), e3141. [DOI: 10.1371/journal.pone.0003141](https://doi.org/10.1371/journal.pone.0003141)
12. **Kastberger, G., et al. (2014).** Speeding up social waves. Propagation mechanisms of shimmering in giant honeybees. *PLoS ONE*, 9(1), e86315. [DOI: 10.1371/journal.pone.0086315](https://doi.org/10.1371/journal.pone.0086315)
13. **Matsuura, M., & Sakagami, S. F. (1973).** A bionomic sketch of the giant hornet, *Vespa mandarinia*, a serious pest for Japanese apiculture. *J. Fac. Sci. Hokkaido Univ. Ser. VI Zool.*, 19(1), 125–162.
14. **Ono, M., Igarashi, T., Ohno, E., & Sasaki, M. (1995).** Unusual thermal defence by a honeybee against mass attack by hornets. *Nature*, 377, 334–336. [DOI: 10.1038/377334a0](https://doi.org/10.1038/377334a0)
15. **Ono, M., Terabe, H., Hori, H., & Sasaki, M. (2003).** Components of giant hornet alarm pheromone. *Nature*, 424, 637–638.
16. **Papachristoforou, A., et al. (2007).** Smothered to death: hornets asphyxiated by honeybees. *Current Biology*, 17(18), R795–R796.
17. **Sugahara, M., & Sakamoto, F. (2009).** Heat and carbon dioxide generated by honeybees jointly act to kill hornets. *Naturwissenschaften*, 96(9), 1133–1136. [DOI: 10.1007/s00114-009-0575-0](https://doi.org/10.1007/s00114-009-0575-0)
18. **Tan, K., et al. (2005).** Heat-balling in *Apis cerana* and *Apis mellifera* against *Vespa velutina*. *Naturwissenschaften*, 92, 492–495.
