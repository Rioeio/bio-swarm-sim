import numpy as np

from bioswarm.behaviors.heterogeneous import (
    compute_multitarget_encircle_force,
    compute_multithreat_evade_force,
    compute_relay_force,
)
from bioswarm.core.config import NeighborsConfig, SimConfig, SimParams, WorldConfig
from bioswarm.core.engine import SwarmEngine
from bioswarm.core.metrics import is_connected
from bioswarm.core.neighbors import build_neighbor_index
from bioswarm.core.state import Role


def test_multitarget_encircle_splits_agents_across_targets_max_20():
    cfg = SimConfig(
        seed=10,
        world=WorldConfig(width=200.0, height=200.0, boundary="walled"),
        sim=SimParams(n_agents=16, dt=0.02, max_speed=12.0),
    )
    eng = SwarmEngine(cfg, force_fn=compute_multitarget_encircle_force)
    eng.state.targets = np.array([[60.0, 100.0], [140.0, 100.0]], dtype=np.float64)

    for _ in range(250):
        eng.step()

    d0 = np.linalg.norm(eng.state.pos - eng.state.targets[0], axis=1)
    d1 = np.linalg.norm(eng.state.pos - eng.state.targets[1], axis=1)
    near_t0 = int(np.count_nonzero(d0 < d1))
    near_t1 = int(np.count_nonzero(d1 <= d0))
    assert near_t0 == 8 and near_t1 == 8
    assert np.all(np.isfinite(eng.state.pos))


def test_multithreat_evade_repels_from_both_threats():
    cfg = SimConfig(
        seed=3,
        world=WorldConfig(width=200.0, height=200.0, boundary="walled"),
        sim=SimParams(n_agents=12, dt=0.02),
    )
    eng = SwarmEngine(cfg)
    eng.state.threats = np.array([[90.0, 100.0], [110.0, 100.0]], dtype=np.float64)
    eng.state.pos[:6] = np.array([82.0, 100.0]) + np.random.default_rng(1).uniform(-2.0, 2.0, size=(6, 2))
    eng.state.pos[6:] = np.array([118.0, 100.0]) + np.random.default_rng(2).uniform(-2.0, 2.0, size=(6, 2))

    nb = build_neighbor_index(eng.state.pos, eng.state.alive, cfg.neighbors.r_interact, (200.0, 200.0), "walled")
    f = compute_multithreat_evade_force(eng.state, nb, cfg)
    assert np.all(f[:6, 0] < 0.0)
    assert np.all(f[6:, 0] > 0.0)


def _run_relay_scenario(
    seed: int, steps: int = 600, kill_after: int = 0
) -> tuple[SwarmEngine, bool, bool]:
    cfg = SimConfig(
        seed=seed,
        world=WorldConfig(width=200.0, height=200.0, boundary="walled"),
        sim=SimParams(n_agents=10, dt=0.02, max_speed=12.0),
        neighbors=NeighborsConfig(r_interact=24.0, r_desired=12.0),
    )
    cfg.behaviors.encircle_radius = 12.0

    def force_cb(state, neighbors, c):
        roles = state.roles
        scout_mask = state.alive & (roles == int(Role.SCOUT))
        relay_mask = state.alive & (roles == int(Role.RELAY))
        return compute_multitarget_encircle_force(
            state, neighbors, c, mask=scout_mask
        ) + compute_relay_force(state, neighbors, c, mask=relay_mask)

    eng = SwarmEngine(cfg, force_fn=force_cb)
    eng.state.targets = np.array([[70.0, 100.0], [130.0, 100.0]], dtype=np.float64)
    roles = np.zeros(10, dtype=np.int32)
    roles[6:] = int(Role.RELAY)  # 6 scouts, 4 relays
    eng.state.roles = roles

    for _ in range(steps):
        eng.step()

    pre_connected = is_connected(eng.state.pos, eng.state.alive, 28.0, (200.0, 200.0), "walled")
    post_connected = pre_connected
    if kill_after > 0:
        eng.state.alive[[0, 1, 6, 7]] = False
        for _ in range(kill_after):
            eng.step()
        post_connected = is_connected(
            eng.state.pos, eng.state.alive, 28.0, (200.0, 200.0), "walled"
        )

    return eng, pre_connected, post_connected


def test_relay_agents_connect_in_90pct_of_seeds():
    # 600 steps (12s at max_speed=12) allows agents spawned across 200x200 to reach the bridge
    connected_count = 0
    for seed in range(20):
        eng, pre_connected, _ = _run_relay_scenario(seed=seed, steps=600)
        assert np.all(np.isfinite(eng.state.pos))
        if pre_connected:
            connected_count += 1
    assert connected_count >= 18, f"Expected >=18/20 connected seeds, got {connected_count}/20"


def test_relay_agents_tolerate_loss_in_70pct_of_seeds():
    # Lose 40% of agents (2 scouts + 2 relays) and verify survivor connectivity recovery
    post_connected_count = 0
    for seed in range(20):
        eng, _, post_connected = _run_relay_scenario(seed=seed, steps=600, kill_after=100)
        assert np.all(np.isfinite(eng.state.pos))
        assert np.all(np.isfinite(eng.state.vel))
        if post_connected:
            post_connected_count += 1
    assert post_connected_count >= 14, (
        f"Expected >=14/20 post-loss connected seeds, got {post_connected_count}/20"
    )
