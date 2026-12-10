import numpy as np
import pytest

from bioswarm.behaviors.forces import compute_encircle_force, compute_flock_force
from bioswarm.core.config import FlockingConfig, NeighborsConfig, SimConfig, SimParams, WorldConfig
from bioswarm.core.engine import SwarmEngine
from bioswarm.core.metrics import (
    algebraic_connectivity,
    collision_count,
    minimum_separation,
    polarization,
    recovery_time_after_loss,
)


def _run_flocking_with_kill(kill_fraction: float, seed: int = 101):
    n_agents = 30
    cfg = SimConfig(
        seed=seed,
        world=WorldConfig(width=200.0, height=200.0, boundary="toroidal"),
        sim=SimParams(dt=0.02, n_agents=n_agents, max_speed=12.0, max_accel=25.0, damping=0.4, r_collision=1.5),
        neighbors=NeighborsConfig(r_interact=18.0, r_desired=12.0, method="kdtree"),
        flocking=FlockingConfig(c1_alpha=1.5, c2_alpha=0.8),
    )
    eng = SwarmEngine(cfg, force_fn=compute_flock_force)

    rng = np.random.default_rng(seed)
    cols = 6
    gx, gy = np.meshgrid(np.arange(cols) * 11.0, np.arange((n_agents + cols - 1) // cols) * 11.0)
    grid_pos = np.column_stack((gx.ravel(), gy.ravel()))[:n_agents]
    eng.state.pos[:] = np.array([70.0, 70.0]) + grid_pos + rng.uniform(-1.0, 1.0, size=(n_agents, 2))
    eng.state.vel[:] = np.array([3.5, 0.5]) + rng.normal(0.0, 0.3, size=(n_agents, 2))

    times: list[float] = []
    phi_hist: list[float] = []
    lam2_hist: list[float] = []
    sep_hist: list[float] = []

    kill_step = 150
    loss_time = kill_step * cfg.sim.dt
    n_kill = int(round(n_agents * kill_fraction))

    for step in range(400):
        if step == kill_step and n_kill > 0:
            kill_idx = rng.choice(n_agents, size=n_kill, replace=False)
            eng.state.alive[kill_idx] = False
            eng.state.vel[kill_idx] = 0.0

        state = eng.step()
        times.append(state.sim_time)
        phi_hist.append(polarization(state.vel, state.alive))
        lam2_hist.append(
            algebraic_connectivity(state.pos, state.alive, cfg.neighbors.r_interact, (200.0, 200.0), "toroidal")
        )
        sep_hist.append(minimum_separation(state.pos, state.alive, (200.0, 200.0), "toroidal"))

    return eng.state, cfg, times, phi_hist, lam2_hist, sep_hist, loss_time


@pytest.mark.parametrize("kill_fraction", [0.10, 0.30, 0.50])
def test_flocking_failure_injection_recovers_in_90pct_of_seeds(kill_fraction: float) -> None:
    seeds = range(10)
    successes = 0
    for seed in seeds:
        state, cfg, times, phi_hist, lam2_hist, sep_hist, loss_time = _run_flocking_with_kill(
            kill_fraction, seed=seed
        )

        alive_count = int(np.count_nonzero(state.alive))
        expected_alive = cfg.sim.n_agents - int(round(cfg.sim.n_agents * kill_fraction))
        assert alive_count == expected_alive
        assert np.all(np.isfinite(state.pos))
        assert np.all(np.isfinite(state.vel))

        no_collisions = collision_count(state.pos, state.alive, cfg.sim.r_collision, (200.0, 200.0), "toroidal") == 0
        sep_ok = sep_hist[-1] > cfg.sim.r_collision
        baseline_phi = float(np.mean(phi_hist[120:150]))
        rec_time = recovery_time_after_loss(times, phi_hist, loss_time, baseline_phi, recovery_ratio=0.90, hold_steps=5)
        recovered = rec_time is not None and rec_time >= 0.0
        if no_collisions and sep_ok and recovered:
            successes += 1

    assert successes >= 9


@pytest.mark.parametrize("kill_fraction", [0.10, 0.30, 0.50])
def test_encircle_failure_injection_rebalances_in_90pct_of_seeds(kill_fraction: float) -> None:
    seeds = range(10)
    successes = 0
    for seed in seeds:
        n_agents = 30
        cfg = SimConfig(
            seed=seed,
            world=WorldConfig(width=200.0, height=200.0, boundary="walled"),
            sim=SimParams(dt=0.02, n_agents=n_agents, max_speed=12.0, max_accel=30.0, damping=0.25, r_collision=1.5),
            neighbors=NeighborsConfig(r_interact=20.0, r_desired=12.0, method="kdtree"),
        )
        eng = SwarmEngine(cfg, force_fn=compute_encircle_force)
        eng.state.target_pos = np.array([100.0, 100.0], dtype=np.float64)
        rng = np.random.default_rng(seed)
        angles = np.linspace(0.0, 2.0 * np.pi, n_agents, endpoint=False)
        eng.state.pos[:, 0] = 100.0 + 38.0 * np.cos(angles) + rng.normal(0.0, 1.5, size=n_agents)
        eng.state.pos[:, 1] = 100.0 + 38.0 * np.sin(angles) + rng.normal(0.0, 1.5, size=n_agents)
        eng.state.vel[:] = 0.0

        for step in range(400):
            if step == 180:
                n_kill = int(round(n_agents * kill_fraction))
                kill_idx = rng.choice(n_agents, size=n_kill, replace=False)
                eng.state.alive[kill_idx] = False
                eng.state.vel[kill_idx] = 0.0
            eng.step()

        alive = eng.state.alive
        radii = np.linalg.norm(eng.state.pos[alive] - eng.state.target_pos, axis=1)
        mean_err = float(np.mean(np.abs(radii - cfg.behaviors.encircle_radius)))
        no_collisions = collision_count(eng.state.pos, alive, cfg.sim.r_collision, (200.0, 200.0), "walled") == 0
        if mean_err < 5.0 and no_collisions:
            successes += 1

    assert successes >= 9
