import numpy as np
import pandas as pd

from bioswarm.behaviors.sar import SearchAndRescueScenario, compute_obstacle_avoidance_force, default_sar_obstacles
from bioswarm.core.config import SimConfig, SimParams, WorldConfig, load_config
from bioswarm.core.engine import SwarmEngine
from bioswarm.core.optimizer import CMAESConfig, CMAESOptimizer
from scripts.sweep import _eval_sweep_point, plot_phase_diagram


class TestSearchAndRescue:
    def test_obstacle_avoidance_repels_outward(self):
        cfg = SimConfig(sim=SimParams(n_agents=2), world=WorldConfig(width=200.0, height=200.0, boundary="walled"))
        eng = SwarmEngine(cfg)
        obs = np.array([[100.0, 100.0, 10.0]], dtype=np.float64)
        eng.state.pos[:] = np.array([[112.0, 100.0], [180.0, 180.0]])
        eng.state.vel[:] = np.array([[-2.0, 0.0], [0.0, 0.0]])
        f = compute_obstacle_avoidance_force(eng.state, obs, clearance=6.0, gain=40.0)
        assert f[0, 0] > 0.0
        assert np.allclose(f[1], 0.0)

    def test_sar_strategies_aco_discovers_target_in_80pct_of_seeds(self) -> None:
        seeds = range(10)
        successes = 0
        for seed in seeds:
            cfg = load_config()
            cfg.seed = seed
            cfg.sim.n_agents = 18
            res_aco = SearchAndRescueScenario(cfg, strategy="aco").run(steps=1200)
            res_rw = SearchAndRescueScenario(cfg, strategy="random_walk").run(steps=250)
            res_lm = SearchAndRescueScenario(cfg, strategy="lawnmower").run(steps=250)

            if (
                res_aco.final_coverage > 0.10
                and res_rw.final_coverage > 0.01
                and res_lm.final_coverage > 0.02
                and res_aco.final_coverage > res_rw.final_coverage
                and res_aco.discovered is True
                and res_aco.time_to_find_s is not None
                and res_aco.time_to_find_s > 0.0
                and res_aco.obstacle_collisions == 0
            ):
                successes += 1

        assert successes >= 8


class TestCMAESOptimizer:
    def test_cmaes_minimizes_quadratic_bowl_in_100pct_of_seeds(self) -> None:
        target = np.array([2.5, -1.5, 0.8])

        def sphere(x: np.ndarray) -> float:
            return float(np.sum((x - target) ** 2))

        seeds = range(10)
        successes = 0
        for seed in seeds:
            opt = CMAESOptimizer(
                CMAESConfig(
                    mean_init=np.zeros(3),
                    sigma0=1.0,
                    bounds_low=np.full(3, -5.0),
                    bounds_high=np.full(3, 5.0),
                    popsize=10,
                    max_iters=35,
                    seed=seed,
                )
            )
            res = opt.optimize(sphere)
            if res.best_fitness < 1e-3 and res.history_best[-1] <= res.history_best[0]:
                successes += 1

        assert successes == 10


class TestSweepRunner:
    def test_eval_sweep_point_and_parquet_csv_export(self, tmp_path):
        rows = [
            _eval_sweep_point((16.0, 0.8, 42, 40)),
            _eval_sweep_point((16.0, 2.0, 43, 40)),
            _eval_sweep_point((22.0, 0.8, 44, 40)),
            _eval_sweep_point((22.0, 2.0, 45, 40)),
        ]
        df = pd.DataFrame(rows)
        assert len(df) == 4
        assert "config_hash" in df.columns

        csv_p = tmp_path / "sweep.csv"
        pq_p = tmp_path / "sweep.parquet"
        fig_p = tmp_path / "phase.png"
        df.to_csv(csv_p, index=False)
        df.to_parquet(pq_p, index=False)
        plot_phase_diagram(df, fig_p)

        df_read = pd.read_parquet(pq_p)
        assert len(df_read) == 4
        assert fig_p.exists() and fig_p.stat().st_size > 0
