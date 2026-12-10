"""Honest neighbor sensing models: limited FOV, noise, dropout, delay, and topological k-NN."""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

import numpy as np

from bioswarm.core.config import SimConfig
from bioswarm.core.flocking import bump_function, phi_alpha, sigma_grad, sigma_norm
from bioswarm.core.neighbors import build_neighbor_index
from bioswarm.core.state import SimState


@dataclass
class SensingConfig:
    topology_mode: str = "metric"  # "metric" | "topological"
    k_topo: int = 7  # topological nearest neighbors (typical 6-7 in starlings)
    r_sense: float = 18.0  # max sensing/comm range
    fov_rad: float = 2.0 * math.pi  # full field of view; < 2*pi creates posterior blind zone
    pos_noise_std: float = 0.0  # additive relative-position noise (m)
    vel_noise_std: float = 0.0  # additive neighbor-velocity noise (m/s)
    dropout_prob: float = 0.0  # probability a neighbor detection drops out
    packet_loss_prob: float = 0.0  # probability a comm packet is lost
    comm_delay_steps: int = 0  # integer step delay on neighbor state


@dataclass
class SensedEdges:
    src: np.ndarray
    dst: np.ndarray
    dx: np.ndarray
    dy: np.ndarray
    nbr_vel: np.ndarray


class SensedNeighborIndex:
    """NeighborIndex-compatible view over SensedEdges for honest-sensing integration."""

    def __init__(self, n_agents: int, edges: SensedEdges) -> None:
        self.n_agents = int(n_agents)
        self.edges = edges
        self._dists = (
            np.hypot(edges.dx, edges.dy) if edges.src.size > 0 else np.empty(0, dtype=np.float64)
        )

    def query_pairs(self, r: float) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        if self.edges.src.size == 0:
            empty_i = np.empty(0, dtype=np.int64)
            empty_f = np.empty(0, dtype=np.float64)
            return empty_i, empty_i, empty_f, empty_f
        mask = (self._dists > 0.0) & (self._dists <= r)
        return self.edges.src[mask], self.edges.dst[mask], self.edges.dx[mask], self.edges.dy[mask]

    def query_radius(self, i: int, r: float) -> np.ndarray:
        if self.edges.src.size == 0:
            return np.empty(0, dtype=np.int64)
        mask = (self.edges.src == i) & (self._dists > 0.0) & (self._dists <= r)
        return np.asarray(self.edges.dst[mask], dtype=np.int64)


class SensingModel:
    """Models realistic onboard sensing & communication impairments for swarm agents."""

    def __init__(self, sensing_cfg: SensingConfig, seed: int = 42) -> None:
        if sensing_cfg.topology_mode not in ("metric", "topological"):
            raise ValueError(f"Unsupported topology_mode: {sensing_cfg.topology_mode}")
        self.cfg = sensing_cfg
        self.rng = np.random.default_rng(seed)
        maxlen = max(1, int(sensing_cfg.comm_delay_steps) + 1)
        self._history: deque[tuple[np.ndarray, np.ndarray, np.ndarray]] = deque(maxlen=maxlen)

    def reset(self) -> None:
        self._history.clear()

    def observe_neighbors(self, state: SimState, sim_cfg: SimConfig) -> SensedEdges:
        self._history.append((state.pos.copy(), state.vel.copy(), state.alive.copy()))

        if self.cfg.comm_delay_steps > 0 and len(self._history) > self.cfg.comm_delay_steps:
            delayed_pos, delayed_vel, delayed_alive = self._history[0]
        else:
            delayed_pos, delayed_vel, delayed_alive = self._history[-1]

        # Build neighbor graph from delayed neighbor positions + current alive mask
        eff_alive = state.alive & delayed_alive
        world_size = (sim_cfg.world.width, sim_cfg.world.height)
        nb = build_neighbor_index(
            delayed_pos,
            eff_alive,
            self.cfg.r_sense,
            world_size,
            sim_cfg.world.boundary,
            method="kdtree",
        )

        if self.cfg.topology_mode == "topological":
            src, dst, dx, dy = nb.query_knn(self.cfg.k_topo, r_max=self.cfg.r_sense)
        else:
            src, dst, dx, dy = nb.query_pairs(self.cfg.r_sense)

        if src.size == 0:
            return SensedEdges(
                src=src,
                dst=dst,
                dx=dx,
                dy=dy,
                nbr_vel=np.empty((0, 2), dtype=np.float64),
            )

        # Re-anchor dx, dy relative to ego agent's CURRENT position for accurate bearing/FOV
        if self.cfg.comm_delay_steps > 0:
            dx = delayed_pos[dst, 0] - state.pos[src, 0]
            dy = delayed_pos[dst, 1] - state.pos[src, 1]
            if sim_cfg.world.boundary == "toroidal":
                dx -= sim_cfg.world.width * np.round(dx / sim_cfg.world.width)
                dy -= sim_cfg.world.height * np.round(dy / sim_cfg.world.height)

        keep = np.ones(src.size, dtype=bool)

        # 1. Limited Field of View (posterior blind zone relative to ego velocity)
        if self.cfg.fov_rad < 2.0 * math.pi - 1e-9:
            half_fov = 0.5 * self.cfg.fov_rad
            v_ego = state.vel[src]
            v_norm = np.linalg.norm(v_ego, axis=1)
            d_norm = np.hypot(dx, dy)
            valid_heading = (v_norm > 1e-8) & (d_norm > 1e-8)
            cos_ang = np.ones(src.size, dtype=np.float64)
            cos_ang[valid_heading] = (
                v_ego[valid_heading, 0] * dx[valid_heading]
                + v_ego[valid_heading, 1] * dy[valid_heading]
            ) / (v_norm[valid_heading] * d_norm[valid_heading])
            cos_ang = np.clip(cos_ang, -1.0, 1.0)
            bearings = np.arccos(cos_ang)
            keep &= (~valid_heading) | (bearings <= half_fov)

        # 2. Sensor dropout + communication packet loss
        p_drop = 1.0 - (1.0 - self.cfg.dropout_prob) * (1.0 - self.cfg.packet_loss_prob)
        if p_drop > 0.0:
            keep &= self.rng.random(src.size) >= p_drop

        src = src[keep]
        dst = dst[keep]
        dx = dx[keep]
        dy = dy[keep]
        nbr_vel = delayed_vel[dst].copy()

        # 3. Additive position and velocity measurement noise
        if src.size > 0:
            if self.cfg.pos_noise_std > 0.0:
                dx = dx + self.rng.normal(0.0, self.cfg.pos_noise_std, size=dx.shape)
                dy = dy + self.rng.normal(0.0, self.cfg.pos_noise_std, size=dy.shape)
            if self.cfg.vel_noise_std > 0.0:
                nbr_vel = nbr_vel + self.rng.normal(0.0, self.cfg.vel_noise_std, size=nbr_vel.shape)

        return SensedEdges(src=src, dst=dst, dx=dx, dy=dy, nbr_vel=nbr_vel)


def compute_sensed_flocking_force(
    state: SimState,
    edges: SensedEdges,
    cfg: SimConfig,
) -> np.ndarray:
    """Compute Olfati-Saber flocking force from noisy/delayed/FOV-limited sensed edges."""
    if edges.src.size == 0:
        return np.zeros((state.N, 2), dtype=np.float64)

    f = np.zeros((state.N, 2), dtype=np.float64)
    eps = cfg.flocking.eps
    r_alpha = float(sigma_norm(cfg.neighbors.r_interact, eps=eps))
    d_alpha = float(sigma_norm(cfg.neighbors.r_desired, eps=eps))

    dvec = np.column_stack((edges.dx, edges.dy))
    z = sigma_norm(dvec, eps=eps)
    grad = sigma_grad(dvec, eps=eps)
    rho = bump_function(z / r_alpha, h=cfg.flocking.h)
    phi_a = phi_alpha(
        z,
        r_alpha=r_alpha,
        d_alpha=d_alpha,
        a=cfg.flocking.a,
        b=cfg.flocking.b,
        h=cfg.flocking.h,
    )

    dv = edges.nbr_vel - state.vel[edges.src]
    pair_f = (
        cfg.flocking.c1_alpha * phi_a[:, None] * grad + cfg.flocking.c2_alpha * rho[:, None] * dv
    )

    np.add.at(f, edges.src, pair_f)
    f[~state.alive] = 0.0
    return f
