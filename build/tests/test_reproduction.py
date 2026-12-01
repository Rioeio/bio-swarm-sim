import numpy as np
from core.config import load_config
from core.engine import SwarmEngine
from core.flocking import compute_olfati_saber_force
from core.metrics import angular_momentum, collision_count, lattice_energy, polarization
from core.neighbors import build_neighbor_index


def _run_vicsek(
    n_agents: int,
    world_size: float,
    r_interact: float,
    speed: float,
    noise_amp: float,
    steps: int,
    seed: int,
) -> float:
    rng = np.random.default_rng(seed)
    pos = rng.uniform(0.0, world_size, size=(n_agents, 2))
    theta = rng.uniform(-np.pi, np.pi, size=n_agents)
    alive = np.ones(n_agents, dtype=bool)
    dt = 1.0

    phi_tail = []
    for step in range(steps):
        nb = build_neighbor_index(
            pos,
            alive,
            r_interact,
            (world_size, world_size),
            boundary="toroidal",
            method="kdtree",
        )
        src, dst, _, _ = nb.query_pairs(r_interact)

        cos_sum = np.cos(theta).copy()
        sin_sum = np.sin(theta).copy()
        if src.size > 0:
            np.add.at(cos_sum, src, np.cos(theta[dst]))
            np.add.at(sin_sum, src, np.sin(theta[dst]))

        avg_theta = np.arctan2(sin_sum, cos_sum)
        noise = rng.uniform(-noise_amp * np.pi, noise_amp * np.pi, size=n_agents)
        theta = avg_theta + noise

        vel = np.column_stack((np.cos(theta) * speed, np.sin(theta) * speed))
        pos = (pos + vel * dt) % world_size

        if step >= steps - 30:
            phi_tail.append(polarization(vel, alive))

    return float(np.mean(phi_tail))


def _run_couzin_phase(
    n_agents: int,
    r_rep: float,
    r_ori: float,
    r_att: float,
    speed: float,
    turn_rate: float,
    noise_std: float,
    steps: int,
    seed: int,
    init_vortex: bool = False,
) -> tuple[float, float]:
    rng = np.random.default_rng(seed)
    world_size = 200.0
    center = np.array([world_size / 2.0, world_size / 2.0], dtype=np.float64)
    alive = np.ones(n_agents, dtype=bool)
    dt = 0.1

    if init_vortex:
        angles = rng.uniform(0.0, 2.0 * np.pi, size=n_agents)
        radii = rng.uniform(10.0, 16.0, size=n_agents)
        pos = center + np.column_stack((np.cos(angles) * radii, np.sin(angles) * radii))
        theta = angles + np.pi / 2.0
    else:
        pos = center + rng.uniform(-12.0, 12.0, size=(n_agents, 2))
        theta = rng.uniform(-np.pi, np.pi, size=n_agents)

    phi_tail = []
    mom_tail = []
    for step in range(steps):
        nb = build_neighbor_index(
            pos,
            alive,
            r_att,
            (world_size, world_size),
            boundary="walled",
            method="kdtree",
        )
        src, dst, dx, dy = nb.query_pairs(r_att)

        desired = np.column_stack((np.cos(theta), np.sin(theta)))
        if src.size > 0:
            dist = np.hypot(dx, dy)
            rep_mask = dist <= r_rep
            ori_mask = (dist > r_rep) & (dist <= r_ori)
            att_mask = (dist > r_ori) & (dist <= r_att)

            has_rep = np.zeros(n_agents, dtype=bool)
            rep_vec = np.zeros((n_agents, 2), dtype=np.float64)
            if np.any(rep_mask):
                s_r = src[rep_mask]
                d_r = np.maximum(dist[rep_mask], 1e-9)
                np.add.at(rep_vec[:, 0], s_r, -dx[rep_mask] / d_r)
                np.add.at(rep_vec[:, 1], s_r, -dy[rep_mask] / d_r)
                has_rep[s_r] = True

            ori_vec = np.zeros((n_agents, 2), dtype=np.float64)
            att_vec = np.zeros((n_agents, 2), dtype=np.float64)
            ori_cnt = np.zeros(n_agents, dtype=np.float64)
            att_cnt = np.zeros(n_agents, dtype=np.float64)
            if np.any(ori_mask):
                s_o = src[ori_mask]
                j_o = dst[ori_mask]
                np.add.at(ori_vec[:, 0], s_o, np.cos(theta[j_o]))
                np.add.at(ori_vec[:, 1], s_o, np.sin(theta[j_o]))
                np.add.at(ori_cnt, s_o, 1.0)
            if np.any(att_mask):
                s_a = src[att_mask]
                d_a = np.maximum(dist[att_mask], 1e-9)
                np.add.at(att_vec[:, 0], s_a, dx[att_mask] / d_a)
                np.add.at(att_vec[:, 1], s_a, dy[att_mask] / d_a)
                np.add.at(att_cnt, s_a, 1.0)

            for i in range(n_agents):
                if has_rep[i] and np.linalg.norm(rep_vec[i]) > 1e-9:
                    desired[i] = rep_vec[i]
                else:
                    vec = np.zeros(2, dtype=np.float64)
                    if ori_cnt[i] > 0:
                        vec += ori_vec[i] / ori_cnt[i]
                    if att_cnt[i] > 0:
                        vec += 0.5 * (att_vec[i] / att_cnt[i])
                    if np.linalg.norm(vec) > 1e-9:
                        desired[i] = vec

        desired_theta = np.arctan2(desired[:, 1], desired[:, 0])
        diff = (desired_theta - theta + np.pi) % (2.0 * np.pi) - np.pi
        max_turn = turn_rate * dt
        theta = theta + np.clip(diff, -max_turn, max_turn) + rng.normal(0.0, noise_std, size=n_agents)

        vel = np.column_stack((np.cos(theta) * speed, np.sin(theta) * speed))
        pos = pos + vel * dt

        if step >= steps - 40:
            phi_tail.append(polarization(vel, alive))
            mom_tail.append(angular_momentum(pos, vel, alive))

    return float(np.mean(phi_tail)), float(np.mean(mom_tail))


def test_vicsek_order_parameter_curve() -> None:
    noise_levels = [0.05, 0.40, 0.95]
    phis = [
        _run_vicsek(
            n_agents=100,
            world_size=40.0,
            r_interact=8.0,
            speed=0.8,
            noise_amp=eta,
            steps=150,
            seed=42,
        )
        for eta in noise_levels
    ]
    print(f"\n[Vicsek] noise={noise_levels} -> Phi={[round(p, 4) for p in phis]}")
    assert phis[0] > 0.80
    assert phis[-1] < 0.35
    assert phis[0] > phis[1] > phis[2]


def test_couzin_collective_phases() -> None:
    # 1. Swarm phase: no orientation zone, disordered motion
    phi_swarm, m_swarm = _run_couzin_phase(
        n_agents=50,
        r_rep=1.5,
        r_ori=1.5,
        r_att=18.0,
        speed=3.0,
        turn_rate=4.0,
        noise_std=0.25,
        steps=200,
        seed=10,
        init_vortex=False,
    )
    # 2. Torus / Milling phase: local orientation + attraction around vortex
    phi_torus, m_torus = _run_couzin_phase(
        n_agents=50,
        r_rep=1.5,
        r_ori=3.5,
        r_att=22.0,
        speed=3.0,
        turn_rate=0.9,
        noise_std=0.02,
        steps=200,
        seed=20,
        init_vortex=True,
    )
    # 3. Parallel / Polarized phase: wide orientation zone
    phi_parallel, m_parallel = _run_couzin_phase(
        n_agents=50,
        r_rep=1.5,
        r_ori=14.0,
        r_att=18.0,
        speed=3.0,
        turn_rate=4.0,
        noise_std=0.02,
        steps=200,
        seed=30,
        init_vortex=False,
    )

    print(
        "\n[Couzin] "
        f"Swarm(Phi={phi_swarm:.4f}, M={m_swarm:.4f}), "
        f"Torus(Phi={phi_torus:.4f}, M={m_torus:.4f}), "
        f"Parallel(Phi={phi_parallel:.4f}, M={m_parallel:.4f})"
    )

    assert phi_swarm < 0.35 and m_swarm < 0.35
    assert phi_torus < 0.35 and m_torus > 0.65
    assert phi_parallel > 0.80 and m_parallel < 0.35


def test_olfati_saber_lattice_convergence() -> None:
    cfg = load_config("config.yaml")
    cfg.sim.n_agents = 30
    cfg.sim.damping = 0.4
    engine = SwarmEngine(cfg, force_fn=compute_olfati_saber_force)

    # Place 30 agents in a compact cluster with room for r_desired=12 lattice
    rng = np.random.default_rng(cfg.seed)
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

    print(
        f"\n[Olfati-Saber N=30] E0={e0:.4f} -> E_final={e_final:.4f}, collisions={collisions}"
    )
    assert e0 > 0.0
    assert e_final < 0.25 * e0
    assert collisions == 0
