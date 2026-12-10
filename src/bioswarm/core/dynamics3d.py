"""3D quadrotor swarm dynamics with thrust/tilt saturation, attitude lag, and wind gusts."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import TYPE_CHECKING

import numpy as np
from scipy.spatial import cKDTree

from bioswarm.core.flocking import bump_function, phi_alpha, sigma_grad, sigma_norm

if TYPE_CHECKING:
    from bioswarm.core.config import SimConfig


@dataclass
class WindField:
    """Spatiotemporal 3D wind field combining steady flow and periodic gust bursts."""

    steady: tuple[float, float, float] = (1.5, -0.5, 0.0)
    gust_amp: float = 2.0
    gust_freq_hz: float = 0.25
    gust_wavelength: float = 60.0

    def sample(self, pos: np.ndarray, time: float) -> np.ndarray:
        n = pos.shape[0]
        base = np.broadcast_to(np.asarray(self.steady, dtype=np.float64), (n, 3)).copy()
        if self.gust_amp <= 0.0:
            return base
        phase = (
            2.0 * math.pi * (self.gust_freq_hz * time + pos[:, 0] / max(self.gust_wavelength, 1e-6))
        )
        gust_x = self.gust_amp * np.sin(phase)
        gust_y = (
            0.5 * self.gust_amp * np.cos(0.7 * phase + pos[:, 1] / max(self.gust_wavelength, 1e-6))
        )
        gust_z = 0.25 * self.gust_amp * np.sin(1.3 * phase)
        base[:, 0] += gust_x
        base[:, 1] += gust_y
        base[:, 2] += gust_z
        return base


@dataclass
class QuadrotorConfig:
    seed: int = 42
    n_agents: int = 30
    dt: float = 0.02
    world_size: tuple[float, float, float] = (200.0, 200.0, 80.0)
    gravity: float = 9.81
    max_thrust_accel: float = 20.0
    min_thrust_accel: float = 1.0
    max_tilt_rad: float = math.radians(30.0)
    attitude_tau: float = 0.12
    drag_coeff: float = 0.25
    max_speed: float = 12.0
    r_interact: float = 20.0
    r_desired: float = 12.0
    c1_alpha: float = 1.5
    c2_alpha: float = 0.8
    eps: float = 0.1
    a: float = 5.0
    b: float = 5.0
    h: float = 0.2
    z_ref: float = 35.0
    kz_p: float = 1.2
    kz_d: float = 1.0
    wind: WindField = field(default_factory=WindField)


class QuadrotorSwarm3D:
    """3D multi-quadrotor simulator with constrained thrust vectoring and wind drag."""

    def __init__(self, cfg: QuadrotorConfig) -> None:
        self.cfg = cfg
        self.rng = np.random.default_rng(cfg.seed)
        n = cfg.n_agents
        wx, wy, wz = cfg.world_size

        self.pos = np.column_stack(
            (
                self.rng.uniform(0.3 * wx, 0.7 * wx, size=n),
                self.rng.uniform(0.3 * wy, 0.7 * wy, size=n),
                self.rng.uniform(max(5.0, cfg.z_ref - 8.0), min(wz - 5.0, cfg.z_ref + 8.0), size=n),
            )
        ).astype(np.float64)
        self.vel = self.rng.normal(0.0, 0.5, size=(n, 3)).astype(np.float64)
        self.alive = np.ones(n, dtype=bool)
        # Specific thrust vector T/m initialized to hover [0, 0, g]
        self.thrust = np.zeros((n, 3), dtype=np.float64)
        self.thrust[:, 2] = cfg.gravity
        self.sim_time = 0.0
        self.step_count = 0

    def _saturate_thrust(self, thrust_cmd: np.ndarray) -> np.ndarray:
        """Enforce max tilt angle relative to +z and total thrust magnitude bounds."""
        out = thrust_cmd.copy()
        tz = np.maximum(out[:, 2], 0.2 * self.cfg.gravity)
        out[:, 2] = tz

        max_horiz = np.tan(self.cfg.max_tilt_rad) * tz
        horiz_norm = np.hypot(out[:, 0], out[:, 1])
        scale_xy = np.where(horiz_norm > max_horiz, max_horiz / np.maximum(horiz_norm, 1e-12), 1.0)
        out[:, 0] *= scale_xy
        out[:, 1] *= scale_xy

        mag = np.linalg.norm(out, axis=1)
        high = mag > self.cfg.max_thrust_accel
        if np.any(high):
            out[high] *= (self.cfg.max_thrust_accel / mag[high])[:, None]
        low = mag < self.cfg.min_thrust_accel
        if np.any(low):
            safe = np.maximum(mag[low], 1e-12)
            out[low] *= (self.cfg.min_thrust_accel / safe)[:, None]
        return out

    def tilt_angles_rad(self) -> np.ndarray:
        horiz = np.hypot(self.thrust[:, 0], self.thrust[:, 1])
        return np.arctan2(horiz, np.maximum(self.thrust[:, 2], 1e-12))

    def _compute_3d_flocking_cmd(self) -> np.ndarray:
        idx = np.flatnonzero(self.alive)
        cmd = np.zeros((self.cfg.n_agents, 3), dtype=np.float64)
        if idx.size >= 2:
            tree = cKDTree(self.pos[idx])
            pairs = tree.query_pairs(self.cfg.r_interact, output_type="ndarray")
            if pairs.shape[0] > 0:
                a_idx = idx[pairs[:, 0]]
                b_idx = idx[pairs[:, 1]]
                src = np.concatenate((a_idx, b_idx))
                dst = np.concatenate((b_idx, a_idx))
                dvec = self.pos[dst] - self.pos[src]
                d2 = np.sum(dvec * dvec, axis=1)
                keep = (d2 > 0.0) & (d2 <= self.cfg.r_interact * self.cfg.r_interact)
                if np.any(keep):
                    src = src[keep]
                    dst = dst[keep]
                    dvec = dvec[keep]
                    r_alpha = float(sigma_norm(self.cfg.r_interact, eps=self.cfg.eps))
                    d_alpha = float(sigma_norm(self.cfg.r_desired, eps=self.cfg.eps))
                    z = sigma_norm(dvec, eps=self.cfg.eps)
                    grad = sigma_grad(dvec, eps=self.cfg.eps)
                    rho = bump_function(z / r_alpha, h=self.cfg.h)
                    phi_a = phi_alpha(
                        z,
                        r_alpha=r_alpha,
                        d_alpha=d_alpha,
                        a=self.cfg.a,
                        b=self.cfg.b,
                        h=self.cfg.h,
                    )
                    dv = self.vel[dst] - self.vel[src]
                    pair_f = (
                        self.cfg.c1_alpha * phi_a[:, None] * grad
                        + self.cfg.c2_alpha * rho[:, None] * dv
                    )
                    np.add.at(cmd, src, pair_f)

        # Gentle altitude-layer hold
        cmd[:, 2] += (
            self.cfg.kz_p * (self.cfg.z_ref - self.pos[:, 2]) - self.cfg.kz_d * self.vel[:, 2]
        )
        cmd[~self.alive] = 0.0
        return cmd

    def step(self, dt: float | None = None) -> None:
        step_dt = self.cfg.dt if dt is None else float(dt)
        alive = self.alive

        a_cmd = self._compute_3d_flocking_cmd()
        thrust_des = a_cmd.copy()
        thrust_des[:, 2] += self.cfg.gravity
        thrust_des = self._saturate_thrust(thrust_des)

        alpha_lag = min(1.0, step_dt / max(self.cfg.attitude_tau, 1e-6))
        self.thrust[alive] += alpha_lag * (thrust_des[alive] - self.thrust[alive])
        self.thrust[alive] = self._saturate_thrust(self.thrust[alive])
        self.thrust[~alive] = 0.0

        v_wind = self.cfg.wind.sample(self.pos, self.sim_time)
        a_wind = -self.cfg.drag_coeff * (self.vel - v_wind)
        net_acc = self.thrust + a_wind
        net_acc[:, 2] -= self.cfg.gravity
        net_acc[~alive] = 0.0

        self.vel[alive] += net_acc[alive] * step_dt
        speeds = np.linalg.norm(self.vel, axis=1)
        over = alive & (speeds > self.cfg.max_speed)
        if np.any(over):
            self.vel[over] *= (self.cfg.max_speed / speeds[over])[:, None]
        self.vel[~alive] = 0.0

        self.pos[alive] += self.vel[alive] * step_dt
        for axis, lim in enumerate(self.cfg.world_size):
            low = alive & (self.pos[:, axis] < 0.0)
            if np.any(low):
                self.pos[low, axis] = -self.pos[low, axis]
                self.vel[low, axis] = -self.vel[low, axis]
            high = alive & (self.pos[:, axis] > lim)
            if np.any(high):
                self.pos[high, axis] = 2.0 * lim - self.pos[high, axis]
                self.vel[high, axis] = -self.vel[high, axis]
            np.clip(self.pos[alive, axis], 0.0, lim, out=self.pos[alive, axis])

        self.step_count += 1
        self.sim_time += step_dt

    def min_separation(self) -> float:
        idx = np.flatnonzero(self.alive)
        if idx.size < 2:
            return float("inf")
        tree = cKDTree(self.pos[idx])
        dists, _ = tree.query(self.pos[idx], k=2)
        return float(np.min(dists[:, 1]))


class QuadrotorEngineAdapter:
    """Adapter exposing QuadrotorSwarm3D through the 2D SimState/SwarmEngine interface."""

    def __init__(self, quad_cfg: QuadrotorConfig, sim_cfg: SimConfig | None = None) -> None:
        from bioswarm.core.config import NeighborsConfig, SimConfig, SimParams, WorldConfig

        self.quad = QuadrotorSwarm3D(quad_cfg)
        self.cfg: SimConfig
        if sim_cfg is None:
            wx, wy, _ = quad_cfg.world_size
            self.cfg = SimConfig(
                seed=quad_cfg.seed,
                world=WorldConfig(width=wx, height=wy, boundary="walled"),
                sim=SimParams(
                    dt=quad_cfg.dt, n_agents=quad_cfg.n_agents, max_speed=quad_cfg.max_speed
                ),
                neighbors=NeighborsConfig(
                    r_interact=quad_cfg.r_interact, r_desired=quad_cfg.r_desired
                ),
            )
        else:
            self.cfg = sim_cfg
        from bioswarm.core.state import create_initial_state

        self.state = create_initial_state(self.cfg, np.random.default_rng(quad_cfg.seed))
        self._sync_state()

    def _sync_state(self) -> None:
        self.state.pos = self.quad.pos[:, :2].copy()
        self.state.vel = self.quad.vel[:, :2].copy()
        self.state.alive = self.quad.alive.copy()
        self.state.altitude = self.quad.pos[:, 2].copy()
        self.state.vel_z = self.quad.vel[:, 2].copy()
        self.state.wind_vec = self.quad.cfg.wind.sample(self.quad.pos, self.quad.sim_time)
        self.state.step_count = self.quad.step_count
        self.state.sim_time = self.quad.sim_time

        idx = np.flatnonzero(self.state.alive)
        if idx.size > 0:
            gw = self.cfg.pheromone.grid_w
            gh = self.cfg.pheromone.grid_h
            dx = self.cfg.world.width / gw
            dy = self.cfg.world.height / gh
            gx = np.clip(np.floor(self.state.pos[idx, 0] / dx).astype(np.int64), 0, gw - 1)
            gy = np.clip(np.floor(self.state.pos[idx, 1] / dy).astype(np.int64), 0, gh - 1)
            self.state.visited[gy, gx] = True

    def step(self, dt: float | None = None):
        self.quad.step(dt)
        self._sync_state()
        return self.state
