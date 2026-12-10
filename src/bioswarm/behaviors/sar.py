"""Search-and-Rescue (SAR) scenario with obstacles, hidden target, and baseline comparisons."""

from __future__ import annotations

from dataclasses import dataclass, replace
import math
import numpy as np

from bioswarm.behaviors.baselines import LawnmowerController, RandomWalkController
from bioswarm.behaviors.forces import compute_encircle_force, compute_search_force
from bioswarm.core.config import SimConfig
from bioswarm.core.engine import SwarmEngine
from bioswarm.core.metrics import coverage_fraction, time_to_encircle
from bioswarm.core.pheromone import MultiFlavorPheromone
from bioswarm.core.state import Mode, SimState


def compute_obstacle_avoidance_force(
    state: SimState,
    obstacles: np.ndarray,
    clearance: float = 9.0,
    gain: float = 80.0,
) -> np.ndarray:
    """Smooth radial + velocity-damped + tangential potential repulsion from circular obstacles."""
    force = np.zeros((state.N, 2), dtype=np.float64)
    if obstacles.size == 0 or not np.any(state.alive):
        return force

    idx = np.flatnonzero(state.alive)
    pos = state.pos[idx]
    vel = state.vel[idx]

    for k in range(obstacles.shape[0]):
        cx, cy, rad = float(obstacles[k, 0]), float(obstacles[k, 1]), float(obstacles[k, 2])
        diff = pos - np.array([cx, cy], dtype=np.float64)
        dist = np.linalg.norm(diff, axis=1)
        surf_dist = dist - rad
        active_obs = surf_dist < clearance
        if not np.any(active_obs):
            continue

        d_act = np.maximum(dist[active_obs], 1e-6)
        n_vec = diff[active_obs] / d_act[:, None]
        v_act = vel[active_obs]
        v_rad = np.sum(v_act * n_vec, axis=1)
        # Brake inward radial velocity sharply as agent approaches obstacle surface
        brake = np.where(v_rad < 0.0, -3.0 * v_rad, 0.0)[:, None] * n_vec

        t_vec = np.column_stack((-n_vec[:, 1], n_vec[:, 0]))
        slide_sign = np.where(
            np.sum(v_act * t_vec, axis=1) >= 0.0, 1.0, -1.0
        )[:, None]
        penetration = np.maximum(0.0, clearance - surf_dist[active_obs]) / max(clearance, 1e-6)
        mag = gain * (penetration / np.maximum(1.0 - 0.85 * penetration, 0.08))
        force[idx[active_obs]] += mag[:, None] * (n_vec + 0.35 * slide_sign * t_vec) + brake

    force[~state.alive] = 0.0
    return force


def obstacle_collision_count(pos: np.ndarray, alive: np.ndarray, obstacles: np.ndarray) -> int:
    if obstacles.size == 0 or not np.any(alive):
        return 0
    pts = pos[alive]
    count = 0
    for k in range(obstacles.shape[0]):
        d = np.hypot(pts[:, 0] - obstacles[k, 0], pts[:, 1] - obstacles[k, 1])
        count += int(np.count_nonzero(d < obstacles[k, 2]))
    return count


def default_sar_obstacles() -> np.ndarray:
    return np.array(
        [
            [65.0, 75.0, 11.0],
            [115.0, 60.0, 12.0],
            [95.0, 130.0, 13.0],
            [145.0, 115.0, 10.0],
        ],
        dtype=np.float64,
    )


@dataclass
class SARResult:
    strategy: str
    seed: int
    discovered: bool
    time_to_find_s: float | None
    time_to_encircle_s: float | None
    final_coverage: float
    obstacle_collisions: int
    coverage_times: list[float]
    coverage_curve: list[float]


class SearchAndRescueScenario:
    """Civilian SAR benchmark: locate hidden target amidst obstacles and secure perimeter."""

    def __init__(
        self,
        cfg: SimConfig,
        strategy: str = "aco",
        obstacles: np.ndarray | None = None,
        hidden_target: tuple[float, float] = (90.0, 95.0),
        detect_radius: float = 22.0,
    ) -> None:
        if strategy not in ("aco", "random_walk", "lawnmower"):
            raise ValueError(f"Unsupported SAR strategy: {strategy}")
        self.cfg = replace(cfg, world=replace(cfg.world, boundary="walled"))
        self.strategy = strategy
        self.obstacles = default_sar_obstacles() if obstacles is None else np.asarray(obstacles, dtype=np.float64)
        self.hidden_target = np.array(hidden_target, dtype=np.float64)
        self.detect_radius = float(detect_radius)

        self.engine = SwarmEngine(self.cfg)
        self.engine.state.obstacles = self.obstacles
        self.engine.state.target_pos = self.hidden_target.copy()
        self.engine.state.mode[:] = int(Mode.SEARCH)

        # Spawn agents in the lower-left staging area clear of obstacles
        rng = np.random.default_rng(cfg.seed)
        n = cfg.sim.n_agents
        self.engine.state.pos[:] = np.array([32.0, 32.0]) + rng.uniform(-14.0, 14.0, size=(n, 2))
        self.engine.state.vel[:] = rng.uniform(-1.5, 1.5, size=(n, 2))

        self.multi_pheromone = MultiFlavorPheromone(
            cfg.pheromone.grid_w,
            cfg.pheromone.grid_h,
            cfg.world.width,
            cfg.world.height,
            cfg.world.boundary,
        )
        # Seed static hazard markers around obstacle perimeters
        if self.obstacles.shape[0] > 0:
            obs_xy = self.obstacles[:, :2]
            obs_alive = np.ones(obs_xy.shape[0], dtype=bool)
            self.multi_pheromone.deposit("hazard", obs_xy, obs_alive, amount=40.0, dt=0.05)

        self.discovered = False
        self.discovery_time: float | None = None

        self._rw = RandomWalkController(n, seed=cfg.seed) if strategy == "random_walk" else None
        self._lm = (
            LawnmowerController(n, cfg.world.width, cfg.world.height, n_passes=4, cruise_speed=8.0)
            if strategy == "lawnmower"
            else None
        )
        self.engine.set_force_callback(self._force_callback)

    def _force_callback(self, state: SimState, neighbors, cfg: SimConfig) -> np.ndarray:
        if self.discovered and self.strategy == "aco":
            f_main = compute_encircle_force(state, neighbors, cfg, assignment="hungarian")
        elif self.strategy == "aco":
            f_main = compute_search_force(state, neighbors, cfg)
            # Repel from hazard channel near obstacles
            haz_grad = self.multi_pheromone.sample_gradient("hazard", state.pos)
            f_main -= 8.0 * haz_grad
        elif self.strategy == "random_walk":
            assert self._rw is not None
            f_main = self._rw(state, neighbors, cfg)
        else:
            assert self._lm is not None
            f_main = self._lm(state, neighbors, cfg)

        f_obs = compute_obstacle_avoidance_force(state, self.obstacles, clearance=9.0, gain=80.0)
        return f_main + f_obs

    def run(self, steps: int = 500) -> SARResult:
        times: list[float] = []
        cov_curve: list[float] = []
        radii_hist: list[float] = []
        obs_hits = 0

        for _ in range(steps):
            s = self.engine.step()
            times.append(s.sim_time)
            cov_curve.append(coverage_fraction(s.visited))
            obs_hits += obstacle_collision_count(s.pos, s.alive, self.obstacles)

            alive_pts = s.pos[s.alive]
            if alive_pts.shape[0] > 0:
                dists = np.linalg.norm(alive_pts - self.hidden_target[None, :], axis=1)
                radii_hist.append(float(np.mean(dists)))
                if not self.discovered and float(np.min(dists)) <= self.detect_radius:
                    self.discovered = True
                    self.discovery_time = float(s.sim_time)
                    s.mode[:] = int(Mode.ENCIRCLE)
                    self.multi_pheromone.deposit(
                        "target",
                        self.hidden_target[None, :],
                        np.array([True]),
                        amount=50.0,
                        dt=self.cfg.sim.dt,
                    )
            else:
                radii_hist.append(float("nan"))

        t_enc = None
        if self.discovered:
            t_enc = time_to_encircle(
                times, radii_hist, self.cfg.behaviors.encircle_radius, tol=6.0, hold_steps=8
            )

        return SARResult(
            strategy=self.strategy,
            seed=self.cfg.seed,
            discovered=self.discovered,
            time_to_find_s=self.discovery_time,
            time_to_encircle_s=t_enc,
            final_coverage=cov_curve[-1] if cov_curve else 0.0,
            obstacle_collisions=obs_hits,
            coverage_times=times,
            coverage_curve=cov_curve,
        )
