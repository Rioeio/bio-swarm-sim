"""Baseline search controllers (random walk & lawnmower) for coverage benchmarking vs. ACO."""

from __future__ import annotations

import math
import numpy as np

from bioswarm.behaviors.forces import _active_mask, _separation_force
from bioswarm.core.config import SimConfig
from bioswarm.core.neighbors import NeighborIndex
from bioswarm.core.state import SimState


class RandomWalkController:
    """Correlated random walk baseline with local collision avoidance."""

    def __init__(self, n_agents: int, seed: int = 42, turn_std: float = 0.22, cruise_speed: float = 7.0) -> None:
        self.rng = np.random.default_rng(seed)
        self.angles = self.rng.uniform(0.0, 2.0 * math.pi, size=n_agents)
        self.turn_std = float(turn_std)
        self.cruise_speed = float(cruise_speed)

    def __call__(
        self,
        state: SimState,
        neighbors: NeighborIndex,
        cfg: SimConfig,
        mask: np.ndarray | None = None,
    ) -> np.ndarray:
        active = _active_mask(state, mask)
        force = np.zeros((state.N, 2), dtype=np.float64)
        idx = np.flatnonzero(active)
        if idx.size == 0:
            return force
        self.angles[idx] += self.rng.normal(0.0, self.turn_std, size=idx.size)
        v_des = self.cruise_speed * np.column_stack((np.cos(self.angles[idx]), np.sin(self.angles[idx])))
        force[idx] = 1.5 * (v_des - state.vel[idx])
        force += _separation_force(state, neighbors, active, r_sep=2.0 * cfg.sim.r_collision, gain=15.0)
        force[~active] = 0.0
        return force


class LawnmowerController:
    """Partitioned boustrophedon (lawnmower) sweep baseline across horizontal strips."""

    def __init__(self, n_agents: int, world_w: float, world_h: float, n_passes: int = 6, cruise_speed: float = 7.0) -> None:
        self.n_agents = n_agents
        self.world_w = float(world_w)
        self.world_h = float(world_h)
        self.n_passes = max(2, int(n_passes))
        self.cruise_speed = float(cruise_speed)
        self._wp_idx = np.zeros(n_agents, dtype=np.int64)
        self._waypoints = self._build_strip_waypoints()

    def _build_strip_waypoints(self) -> list[np.ndarray]:
        strip_h = self.world_h / max(1, self.n_agents)
        margin_x = 0.05 * self.world_w
        all_wps: list[np.ndarray] = []
        for i in range(self.n_agents):
            y0 = i * strip_h + 0.15 * strip_h
            y1 = (i + 1) * strip_h - 0.15 * strip_h
            ys = np.linspace(y0, y1, self.n_passes)
            wps = []
            for p, y in enumerate(ys):
                if p % 2 == 0:
                    wps.append([margin_x, y])
                    wps.append([self.world_w - margin_x, y])
                else:
                    wps.append([self.world_w - margin_x, y])
                    wps.append([margin_x, y])
            all_wps.append(np.asarray(wps, dtype=np.float64))
        return all_wps

    def __call__(
        self,
        state: SimState,
        neighbors: NeighborIndex,
        cfg: SimConfig,
        mask: np.ndarray | None = None,
    ) -> np.ndarray:
        active = _active_mask(state, mask)
        force = np.zeros((state.N, 2), dtype=np.float64)
        idx = np.flatnonzero(active)
        if idx.size == 0:
            return force

        for i in idx:
            wps = self._waypoints[i]
            wi = int(self._wp_idx[i] % len(wps))
            target = wps[wi]
            diff = target - state.pos[i]
            dist = float(np.hypot(diff[0], diff[1]))
            if dist < 4.0:
                self._wp_idx[i] = (wi + 1) % len(wps)
                target = wps[int(self._wp_idx[i])]
                diff = target - state.pos[i]
                dist = float(np.hypot(diff[0], diff[1]))
            dir_vec = diff / max(dist, 1e-6)
            v_des = self.cruise_speed * dir_vec
            force[i] = 2.0 * (v_des - state.vel[i])

        force += _separation_force(state, neighbors, active, r_sep=2.0 * cfg.sim.r_collision, gain=15.0)
        force[~active] = 0.0
        return force
