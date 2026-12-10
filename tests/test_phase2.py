import numpy as np

from bioswarm.behaviors.state_machine import GossipModeArbitrator, make_behavior_force_callback
from bioswarm.core.config import SimConfig, SimParams, WorldConfig
from bioswarm.core.engine import SwarmEngine
from bioswarm.core.neighbors import build_neighbor_index
from bioswarm.core.sensing import SensingConfig
from bioswarm.core.state import Mode


def test_gossip_multihop_propagation_and_isolation_max_20():
    cfg = SimConfig(
        seed=12,
        world=WorldConfig(width=200.0, height=200.0, boundary="walled"),
        sim=SimParams(n_agents=6, dt=0.02),
    )
    eng = SwarmEngine(cfg)
    # Chain of 5 connected agents (spacing 14m < r_interact=18m) + 1 isolated agent at x=180
    eng.state.pos[:] = np.array([
        [20.0, 100.0],
        [34.0, 100.0],
        [48.0, 100.0],
        [62.0, 100.0],
        [76.0, 100.0],
        [180.0, 100.0],
    ])
    eng.state.target_pos = np.array([18.0, 100.0])
    eng.state.threat_pos = np.array([180.0, 180.0])  # out of range of chain

    arb = GossipModeArbitrator(
        n_agents=6,
        sensor_range_target=10.0,
        sensor_range_threat=10.0,
        ttl=5.0,
        max_hops=6,
    )
    nb = build_neighbor_index(eng.state.pos, eng.state.alive, cfg.neighbors.r_interact, (200.0, 200.0), "walled")

    # Step 1: only agent 0 detects target; gossip propagates 1 hop per update
    for step in range(5):
        eng.state.sim_time = 0.1 * (step + 1)
        arb.update_modes(eng.state, nb, cfg)

    assert np.all(arb.target_known[:5])
    assert not arb.target_known[5]
    assert np.all(eng.state.mode[:5] == int(Mode.ENCIRCLE))
    assert eng.state.mode[5] != int(Mode.ENCIRCLE)


def test_gossip_runs_under_packet_loss_in_100pct_of_seeds() -> None:
    seeds = range(10)
    successes = 0
    for seed in seeds:
        cfg = SimConfig(seed=seed, sim=SimParams(n_agents=16, dt=0.02))
        scfg = SensingConfig(r_sense=20.0, packet_loss_prob=0.15, comm_delay_steps=1)
        arb = GossipModeArbitrator(n_agents=16, ttl=0.5, max_hops=4)
        eng = SwarmEngine(cfg, force_fn=make_behavior_force_callback(arb), sensing_cfg=scfg)

        for _ in range(30):
            eng.step()

        if np.all(np.isfinite(eng.state.pos)) and np.all(np.isfinite(eng.state.vel)):
            successes += 1

    assert successes == 10
