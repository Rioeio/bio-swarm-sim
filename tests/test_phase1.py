import math
import numpy as np

from bioswarm.behaviors.state_machine import ModeArbitrator, make_behavior_force_callback
from bioswarm.core.config import SimConfig, SimParams
from bioswarm.core.dynamics3d import QuadrotorConfig, QuadrotorEngineAdapter, WindField
from bioswarm.core.engine import SwarmEngine
from bioswarm.core.metrics import compute_metrics
from bioswarm.core.sensing import SensingConfig
from bioswarm.viz.renderer import SwarmRenderer


def test_honest_sensing_engine_integration_in_100pct_of_seeds() -> None:
    seeds = range(10)
    successes = 0
    for seed in seeds:
        cfg = SimConfig(seed=seed, sim=SimParams(n_agents=20, dt=0.02, max_speed=12.0))
        scfg = SensingConfig(
            topology_mode="topological",
            k_topo=5,
            r_sense=22.0,
            fov_rad=math.radians(240.0),
            pos_noise_std=0.2,
            vel_noise_std=0.1,
            dropout_prob=0.1,
            comm_delay_steps=2,
        )
        arb = ModeArbitrator()
        eng = SwarmEngine(cfg, force_fn=make_behavior_force_callback(arb), sensing_cfg=scfg)

        for _ in range(40):
            eng.step()

        speeds = np.linalg.norm(eng.state.vel, axis=1)
        if (
            eng.last_sensed_edges is not None
            and np.all(np.isfinite(eng.state.pos))
            and np.all(np.isfinite(eng.state.vel))
            and np.all(speeds <= cfg.sim.max_speed + 1e-9)
        ):
            successes += 1

    assert successes == 10


def test_quadrotor_adapter_and_viz_overlays_in_100pct_of_seeds() -> None:
    seeds = range(5)
    successes = 0
    for seed in seeds:
        qcfg = QuadrotorConfig(seed=seed, n_agents=16, wind=WindField(steady=(2.0, -1.0, 0.0), gust_amp=1.5))
        adapter = QuadrotorEngineAdapter(qcfg)
        for _ in range(25):
            adapter.step()

        assert adapter.state.altitude is not None
        assert adapter.state.wind_vec is not None
        assert adapter.state.step_count == 25

        pos_before = adapter.state.pos.copy()
        renderer = SwarmRenderer(adapter.cfg)
        renderer.show_fov = True
        renderer.show_edges = True
        renderer.show_wind = True
        renderer.show_altitude = True

        metrics = compute_metrics(adapter.state, adapter.cfg)
        frame = renderer.render(
            adapter.state,
            metrics,
            return_rgb=True,
            fov_rad=math.radians(180.0),
            r_sense=20.0,
        )
        if (
            frame is not None
            and frame.shape == (adapter.cfg.viz.height_px, adapter.cfg.viz.width_px, 3)
            and np.array_equal(adapter.state.pos, pos_before)
        ):
            successes += 1

    assert successes == 5
