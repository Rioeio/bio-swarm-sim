import numpy as np
from bioswarm.core.config import load_config
from bioswarm.core.engine import SwarmEngine
from bioswarm.core.flocking import compute_olfati_saber_force
from bioswarm.core.metrics import collision_count, lattice_energy
from bioswarm.models.couzin import run_couzin
from bioswarm.models.vicsek import estimate_critical_noise, run_vicsek


def test_vicsek_order_parameter_curve_in_100pct_of_seeds() -> None:
    noise_levels = [0.05, 0.40, 0.95]
    seeds = range(10)
    successes = 0
    for seed in seeds:
        phis = [
            run_vicsek(
                n_agents=100,
                world_size=40.0,
                r_interact=8.0,
                speed=0.8,
                noise_amp=eta,
                steps=150,
                seed=seed,
            )
            for eta in noise_levels
        ]
        if phis[0] > 0.80 and phis[-1] < 0.35 and phis[0] > phis[1] > phis[2]:
            successes += 1

    assert successes == 10


def test_vicsek_critical_noise_estimate() -> None:
    res = estimate_critical_noise(
        n_agents=100,
        density=0.0625,
        r_interact=8.0,
        speed=0.8,
        etas=np.linspace(0.05, 0.95, 10),
        steps=160,
        seeds=(42, 43, 44),
    )
    assert 0.30 < res["eta_c_half"] < 0.75
    assert 0.30 <= res["eta_c_chi_peak"] <= 0.85
    assert res["phi_low_noise"] > 0.80
    assert res["phi_high_noise"] < 0.35


def test_couzin_collective_phases_in_100pct_of_seeds() -> None:
    seeds = range(10)
    swarm_ok = 0
    torus_ok = 0
    parallel_ok = 0
    for seed in seeds:
        phi_swarm, m_swarm = run_couzin(
            n_agents=50,
            r_rep=1.5,
            r_ori=1.5,
            r_att=18.0,
            speed=3.0,
            turn_rate=4.0,
            noise_std=0.25,
            steps=200,
            seed=seed,
            init_vortex=False,
        )
        if phi_swarm < 0.35 and m_swarm < 0.35:
            swarm_ok += 1

        phi_torus, m_torus = run_couzin(
            n_agents=100,
            r_rep=1.5,
            r_ori=4.0,
            r_att=24.0,
            speed=3.0,
            turn_rate=0.7,
            noise_std=0.02,
            steps=200,
            seed=seed,
            init_vortex=True,
        )
        if phi_torus < 0.35 and m_torus > 0.65:
            torus_ok += 1

        phi_parallel, m_parallel = run_couzin(
            n_agents=50,
            r_rep=1.5,
            r_ori=14.0,
            r_att=18.0,
            speed=3.0,
            turn_rate=4.0,
            noise_std=0.02,
            steps=200,
            seed=seed,
            init_vortex=False,
        )
        if phi_parallel > 0.80 and m_parallel < 0.35:
            parallel_ok += 1

    assert swarm_ok == 10
    assert torus_ok == 10
    assert parallel_ok == 10


def test_olfati_saber_lattice_converges_in_80pct_of_seeds() -> None:
    seeds = range(10)
    successes = 0
    for seed in seeds:
        cfg = load_config()
        cfg.seed = seed
        cfg.sim.n_agents = 30
        cfg.sim.damping = 0.4
        engine = SwarmEngine(cfg, force_fn=compute_olfati_saber_force)

        rng = np.random.default_rng(seed)
        engine.state.pos = 100.0 + rng.uniform(-35.0, 35.0, size=(cfg.sim.n_agents, 2))
        engine.state.vel = rng.uniform(-2.0, 2.0, size=(cfg.sim.n_agents, 2))

        world_size = (cfg.world.width, cfg.world.height)
        e0 = lattice_energy(
            engine.state.pos,
            engine.state.alive,
            cfg.neighbors.r_desired,
            cfg.neighbors.r_interact,
            world_size,
            cfg.world.boundary,
        )

        for _ in range(500):
            state = engine.step()
            assert np.all(np.isfinite(state.pos))
            assert np.all(np.isfinite(state.vel))
            speeds = np.linalg.norm(state.vel, axis=1)
            assert np.all(speeds <= cfg.sim.max_speed + 1e-9)

        e_final = lattice_energy(
            engine.state.pos,
            engine.state.alive,
            cfg.neighbors.r_desired,
            cfg.neighbors.r_interact,
            world_size,
            cfg.world.boundary,
        )
        collisions = collision_count(
            engine.state.pos,
            engine.state.alive,
            cfg.sim.r_collision,
            world_size,
            cfg.world.boundary,
        )

        if e0 > 0.0 and e_final < 0.25 * e0 and collisions == 0:
            successes += 1

    assert successes >= 8
