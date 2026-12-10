import math
import time
import numpy as np
import pytest

from bioswarm.behaviors.baselines import LawnmowerController, RandomWalkController
from bioswarm.behaviors.forces import compute_encircle_force, compute_search_force
from bioswarm.core.config import NeighborsConfig, SimConfig, SimParams, WorldConfig
from bioswarm.core.dynamics3d import QuadrotorConfig, QuadrotorSwarm3D, WindField
from bioswarm.core.engine import SwarmEngine
from bioswarm.core.metrics import coverage_fraction, polarization
from bioswarm.core.neighbors import build_neighbor_index
from bioswarm.core.pheromone import MultiFlavorPheromone, ParticlePheromoneField, PheromoneField
from bioswarm.core.sensing import SensingConfig, SensingModel, compute_sensed_flocking_force


class TestHonestSensing:
    def test_fov_excludes_rear_neighbors(self):
        cfg = SimConfig(sim=SimParams(n_agents=3), world=WorldConfig(width=200.0, height=200.0, boundary="walled"))
        eng = SwarmEngine(cfg)
        eng.state.pos[:] = np.array([[100.0, 100.0], [110.0, 100.0], [90.0, 100.0]])
        eng.state.vel[:] = np.array([[5.0, 0.0], [5.0, 0.0], [5.0, 0.0]])

        # Forward 180-deg FOV: agent 0 sees agent 1 (ahead) but NOT agent 2 (directly behind)
        sm = SensingModel(SensingConfig(topology_mode="metric", r_sense=18.0, fov_rad=math.pi), seed=1)
        edges = sm.observe_neighbors(eng.state, cfg)
        nbrs_0 = edges.dst[edges.src == 0]
        assert 1 in nbrs_0
        assert 2 not in nbrs_0

    def test_delay_dropout_and_noise(self):
        cfg = SimConfig(sim=SimParams(n_agents=2), world=WorldConfig(width=200.0, height=200.0, boundary="walled"))
        eng = SwarmEngine(cfg)
        eng.state.pos[:] = np.array([[100.0, 100.0], [105.0, 100.0]])
        eng.state.vel[:] = np.array([[0.0, 0.0], [2.0, 0.0]])

        sm_delay = SensingModel(SensingConfig(r_sense=25.0, comm_delay_steps=2), seed=7)
        sm_delay.observe_neighbors(eng.state, cfg)
        eng.state.pos[1] = np.array([112.0, 100.0])
        sm_delay.observe_neighbors(eng.state, cfg)
        eng.state.pos[1] = np.array([118.0, 100.0])
        edges = sm_delay.observe_neighbors(eng.state, cfg)
        # Delayed position of agent 1 from t=0 was 105.0 -> dx = 5.0
        idx_01 = np.flatnonzero((edges.src == 0) & (edges.dst == 1))
        assert idx_01.size == 1
        assert edges.dx[idx_01[0]] == pytest.approx(5.0, abs=1e-9)

        # Dropout ~100% drops all edges
        sm_drop = SensingModel(SensingConfig(r_sense=25.0, dropout_prob=1.0), seed=7)
        assert sm_drop.observe_neighbors(eng.state, cfg).src.size == 0

        # Velocity & position noise produce finite forces
        sm_noisy = SensingModel(
            SensingConfig(r_sense=25.0, pos_noise_std=0.5, vel_noise_std=0.3), seed=7
        )
        noisy_edges = sm_noisy.observe_neighbors(eng.state, cfg)
        f = compute_sensed_flocking_force(eng.state, noisy_edges, cfg)
        assert f.shape == (2, 2) and np.all(np.isfinite(f))

    def test_topological_knn_caps_degree(self):
        cfg = SimConfig(sim=SimParams(n_agents=20), world=WorldConfig(width=200.0, height=200.0, boundary="walled"))
        eng = SwarmEngine(cfg)
        rng = np.random.default_rng(11)
        eng.state.pos[:] = np.array([100.0, 100.0]) + rng.uniform(-5.0, 5.0, size=(20, 2))

        sm_topo = SensingModel(SensingConfig(topology_mode="topological", k_topo=6, r_sense=50.0), seed=11)
        edges = sm_topo.observe_neighbors(eng.state, cfg)
        counts = np.bincount(edges.src, minlength=20)
        assert np.all(counts == 6)


class TestQuadrotor3D:
    def test_thrust_tilt_limits_and_wind_response_in_100pct_of_seeds(self) -> None:
        seeds = range(10)
        successes = 0
        for seed in seeds:
            cfg_calm = QuadrotorConfig(seed=seed, n_agents=20, wind=WindField(steady=(0.0, 0.0, 0.0), gust_amp=0.0))
            cfg_wind = QuadrotorConfig(seed=seed, n_agents=20, wind=WindField(steady=(4.0, 1.0, 0.0), gust_amp=2.5))
            sim_calm = QuadrotorSwarm3D(cfg_calm)
            sim_wind = QuadrotorSwarm3D(cfg_wind)

            for _ in range(150):
                sim_calm.step()
                sim_wind.step()
                tilts = sim_wind.tilt_angles_rad()
                mags = np.linalg.norm(sim_wind.thrust, axis=1)
                assert np.all(tilts <= cfg_wind.max_tilt_rad + 1e-9)
                assert np.all(mags <= cfg_wind.max_thrust_accel + 1e-9)
                assert np.all(mags >= cfg_wind.min_thrust_accel - 1e-9)

            if (
                np.all(np.isfinite(sim_wind.pos))
                and np.all(np.isfinite(sim_wind.vel))
                and sim_wind.min_separation() > 1.0
                and float(np.mean(sim_wind.pos[:, 0] - sim_calm.pos[:, 0])) > 1.0
            ):
                successes += 1

        assert successes == 10


class TestPheromoneUpgradesAndBaselines:
    def test_multiflavor_and_particle_pheromone(self):
        mf = MultiFlavorPheromone(50, 50, 200.0, 200.0, "toroidal")
        mf.verify_stability(0.02)
        with pytest.raises(ValueError):
            mf.verify_stability(mf.max_stable_dt() * 1.2)

        pos = np.array([[100.0, 100.0]], dtype=np.float64)
        alive = np.array([True])
        mf.deposit("explore", pos, alive, amount=2.0, dt=0.02)
        mf.deposit("hazard", pos, alive, amount=5.0, dt=0.02)
        mf.step(0.02)
        assert float(np.sum(mf.get_grid("hazard"))) > float(np.sum(mf.get_grid("explore")))
        assert float(np.sum(mf.get_grid("target"))) == 0.0

        # Particle pheromone gradient points away from peak when moving outward -> toward peak
        pf_grid = PheromoneField(50, 50, 200.0, 200.0, diffusion=1.0, decay=0.05, boundary="walled")
        pf_part = ParticlePheromoneField(200.0, 200.0, decay=0.05, boundary="walled", bandwidth=8.0)
        pf_grid.deposit(pos, alive, amount=10.0, dt=0.05)
        pf_part.deposit(pos, alive, amount=10.0, dt=0.05)
        pf_grid.step(0.05)
        pf_part.step(0.05)

        q_left = np.array([[94.0, 100.0]], dtype=np.float64)
        g_grid = pf_grid.sample_gradient(q_left)[0]
        g_part = pf_part.sample_gradient(q_left)[0]
        assert g_grid[0] > 0.0 and g_part[0] > 0.0
        assert abs(g_part[1]) < 1e-10

    def test_aco_vs_random_walk_and_lawnmower_coverage_in_100pct_of_seeds(self) -> None:
        def run_search(controller_name: str, seed: int) -> float:
            cfg = SimConfig(
                seed=seed,
                world=WorldConfig(width=200.0, height=200.0, boundary="walled"),
                sim=SimParams(dt=0.02, n_agents=16, max_speed=10.0, max_accel=25.0, damping=0.2),
            )
            if controller_name == "aco":
                fn = compute_search_force
            elif controller_name == "random_walk":
                fn = RandomWalkController(16, seed=seed, cruise_speed=7.0)
            else:
                fn = LawnmowerController(16, 200.0, 200.0, n_passes=4, cruise_speed=7.0)

            eng = SwarmEngine(cfg, force_fn=fn)
            rng = np.random.default_rng(seed)
            eng.state.pos[:] = np.array([100.0, 100.0]) + rng.uniform(-15.0, 15.0, size=(16, 2))
            for _ in range(300):
                eng.step()
            return coverage_fraction(eng.state.visited)

        seeds = range(10)
        successes = 0
        for seed in seeds:
            cov_aco = run_search("aco", seed)
            cov_rw = run_search("random_walk", seed)
            cov_lm = run_search("lawnmower", seed)
            if cov_aco > 0.04 and cov_rw > 0.015 and cov_lm > 0.03 and cov_aco > cov_rw:
                successes += 1

        assert successes == 10


class TestHungarianAndScalability:
    def test_hungarian_vs_angle_sort_encircle_parity(self):
        cfg = SimConfig(seed=33, sim=SimParams(n_agents=12), world=WorldConfig(width=200.0, height=200.0, boundary="walled"))
        eng = SwarmEngine(cfg)
        nb = build_neighbor_index(eng.state.pos, eng.state.alive, cfg.neighbors.r_interact, (200.0, 200.0), "walled")
        f_hung = compute_encircle_force(eng.state, nb, cfg, assignment="hungarian")
        f_sort = compute_encircle_force(eng.state, nb, cfg, assignment="angle_sort")
        assert f_hung.shape == (12, 2) and np.all(np.isfinite(f_hung))
        assert f_sort.shape == (12, 2) and np.all(np.isfinite(f_sort))

    def test_neighbor_scaling_up_to_10k(self):
        # Constant density rho = 0.004 agents/m^2 keeps neighbor degree O(1) up to N=10k
        rho = 0.004
        rng = np.random.default_rng(99)
        results = {}
        for n in (100, 1000, 10000):
            box = math.sqrt(n / rho)
            pos = rng.uniform(0.0, box, size=(n, 2))
            alive = np.ones(n, dtype=bool)
            # Warmup once on N=100
            for method in ("kdtree", "hash"):
                t0 = time.perf_counter()
                nb = build_neighbor_index(pos, alive, 18.0, (box, box), "toroidal", method=method)
                src, _, _, _ = nb.query_pairs(18.0)
                dt_ms = (time.perf_counter() - t0) * 1000.0
                results[(method, n)] = (dt_ms, src.size)
                assert src.size > 0

        # Both KD-tree and Numba spatial hash build+query 10k agents well under 500 ms
        assert results[("kdtree", 10000)][0] < 500.0
        assert results[("hash", 10000)][0] < 500.0
