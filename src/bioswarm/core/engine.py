from collections.abc import Callable
from typing import Any

import numpy as np

from bioswarm.core.config import SimConfig
from bioswarm.core.flocking import compute_olfati_saber_force
from bioswarm.core.neighbors import NeighborIndex, build_neighbor_index
from bioswarm.core.pheromone import PheromoneField
from bioswarm.core.sensing import SensedEdges, SensedNeighborIndex, SensingConfig, SensingModel
from bioswarm.core.state import SimState, create_initial_state

ForceCallback = Callable[[SimState, Any, SimConfig], np.ndarray]


def _clip_norm(arr: np.ndarray, max_norm: float) -> np.ndarray:
    if max_norm <= 0.0:
        return np.zeros_like(arr)
    norms = np.linalg.norm(arr, axis=1, keepdims=True)
    scale = np.where(norms > max_norm, max_norm / np.maximum(norms, 1e-12), 1.0)
    return arr * scale


def _apply_boundary(
    pos: np.ndarray,
    vel: np.ndarray,
    world_w: float,
    world_h: float,
    boundary: str,
) -> tuple[np.ndarray, np.ndarray]:
    if boundary == "toroidal":
        pos[:, 0] %= world_w
        pos[:, 1] %= world_h
        return pos, vel

    for axis, limit in ((0, world_w), (1, world_h)):
        low = pos[:, axis] < 0.0
        if np.any(low):
            pos[low, axis] = -pos[low, axis]
            vel[low, axis] = -vel[low, axis]
        high = pos[:, axis] > limit
        if np.any(high):
            pos[high, axis] = 2.0 * limit - pos[high, axis]
            vel[high, axis] = -vel[high, axis]
        np.clip(pos[:, axis], 0.0, limit, out=pos[:, axis])

    return pos, vel


class SwarmEngine:
    def __init__(
        self,
        cfg: SimConfig,
        force_fn: ForceCallback | None = None,
        sensing_cfg: SensingConfig | None = None,
    ) -> None:
        self.cfg = cfg
        self.rng = np.random.default_rng(cfg.seed)
        self.state = create_initial_state(cfg, self.rng)
        self.pheromone_field = PheromoneField(
            grid_w=cfg.pheromone.grid_w,
            grid_h=cfg.pheromone.grid_h,
            world_w=cfg.world.width,
            world_h=cfg.world.height,
            diffusion=cfg.pheromone.diffusion,
            decay=cfg.pheromone.decay,
            boundary=cfg.world.boundary,
        )
        self.state.pheromone = self.pheromone_field.grid
        self.sensing_model: SensingModel | None = (
            SensingModel(sensing_cfg, seed=cfg.seed) if sensing_cfg is not None else None
        )
        self.last_sensed_edges: SensedEdges | None = None
        self.force_fn: ForceCallback = force_fn if force_fn is not None else self._default_force

    @staticmethod
    def _default_force(state: SimState, neighbors: NeighborIndex, cfg: SimConfig) -> np.ndarray:
        return compute_olfati_saber_force(state, neighbors, cfg)

    def set_force_callback(self, fn: ForceCallback) -> None:
        self.force_fn = fn

    def _mark_visited(self) -> None:
        idx = np.flatnonzero(self.state.alive)
        if idx.size == 0:
            return
        gw = self.cfg.pheromone.grid_w
        gh = self.cfg.pheromone.grid_h
        dx = self.cfg.world.width / gw
        dy = self.cfg.world.height / gh
        gx = np.floor(self.state.pos[idx, 0] / dx).astype(np.int64)
        gy = np.floor(self.state.pos[idx, 1] / dy).astype(np.int64)
        if self.cfg.world.boundary == "toroidal":
            gx %= gw
            gy %= gh
        else:
            np.clip(gx, 0, gw - 1, out=gx)
            np.clip(gy, 0, gh - 1, out=gy)
        self.state.visited[gy, gx] = True

    def step(self, dt: float | None = None) -> SimState:
        step_dt = self.cfg.sim.dt if dt is None else float(dt)
        self.pheromone_field.verify_stability(step_dt)

        world_size = (self.cfg.world.width, self.cfg.world.height)
        if self.sensing_model is not None:
            edges = self.sensing_model.observe_neighbors(self.state, self.cfg)
            self.last_sensed_edges = edges
            neighbors: NeighborIndex | SensedNeighborIndex = SensedNeighborIndex(
                self.state.N, edges
            )
        else:
            neighbors = build_neighbor_index(
                self.state.pos,
                self.state.alive,
                self.cfg.neighbors.r_interact,
                world_size,
                self.cfg.world.boundary,
                self.cfg.neighbors.method,
            )

        total_force = self.force_fn(self.state, neighbors, self.cfg)
        alive = self.state.alive
        total_force[~alive] = 0.0

        raw_acc = total_force - self.cfg.sim.damping * self.state.vel
        acc = _clip_norm(raw_acc, self.cfg.sim.max_accel)
        acc[~alive] = 0.0

        vel = _clip_norm(self.state.vel + acc * step_dt, self.cfg.sim.max_speed)
        vel[~alive] = 0.0

        pos = self.state.pos + vel * step_dt
        pos, vel = _apply_boundary(
            pos, vel, self.cfg.world.width, self.cfg.world.height, self.cfg.world.boundary
        )
        pos[~alive] = self.state.pos[~alive]

        self.state.acc = acc
        self.state.vel = vel
        self.state.pos = pos

        self.pheromone_field.deposit(
            self.state.pos, alive, self.cfg.pheromone.deposit_rate, step_dt
        )
        self.pheromone_field.step(step_dt)
        self._mark_visited()

        self.state.step_count += 1
        self.state.sim_time += step_dt
        return self.state
