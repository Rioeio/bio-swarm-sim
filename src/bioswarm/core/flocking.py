import math
from typing import overload

import numpy as np
from numba import njit

from bioswarm.core.config import SimConfig
from bioswarm.core.neighbors import NeighborIndex
from bioswarm.core.state import SimState


@overload
def sigma_norm(z: float, eps: float = 0.1) -> float: ...
@overload
def sigma_norm(z: np.ndarray, eps: float = 0.1) -> np.ndarray: ...
@overload
def sigma_norm(z: np.ndarray | float, eps: float = 0.1) -> np.ndarray | float: ...


def sigma_norm(z: np.ndarray | float, eps: float = 0.1) -> np.ndarray | float:
    arr = np.asarray(z, dtype=np.float64)
    sq = np.sum(arr * arr, axis=-1) if arr.ndim >= 2 else arr * arr
    val = (np.sqrt(1.0 + eps * sq) - 1.0) / eps
    return float(val) if np.ndim(z) == 0 else val


def sigma_grad(z: np.ndarray, eps: float = 0.1) -> np.ndarray:
    arr = np.asarray(z, dtype=np.float64)
    if arr.ndim == 1:
        sq = float(np.sum(arr * arr))
        return arr / math.sqrt(1.0 + eps * sq)
    sq = np.sum(arr * arr, axis=-1, keepdims=True)
    return np.asarray(arr / np.sqrt(1.0 + eps * sq), dtype=np.float64)


@overload
def bump_function(z: float, h: float = 0.2) -> float: ...
@overload
def bump_function(z: np.ndarray, h: float = 0.2) -> np.ndarray: ...
@overload
def bump_function(z: np.ndarray | float, h: float = 0.2) -> np.ndarray | float: ...


def bump_function(z: np.ndarray | float, h: float = 0.2) -> np.ndarray | float:
    arr = np.asarray(z, dtype=np.float64)
    out = np.zeros_like(arr, dtype=np.float64)
    in_flat = (arr >= 0.0) & (arr < h)
    in_cos = (arr >= h) & (arr <= 1.0)
    out = np.where(in_flat, 1.0, out)
    out = np.where(in_cos, 0.5 * (1.0 + np.cos(np.pi * (arr - h) / (1.0 - h))), out)
    return float(out) if np.ndim(z) == 0 else out


@overload
def phi_alpha(
    z: float,
    r_alpha: float,
    d_alpha: float,
    a: float = 5.0,
    b: float = 5.0,
    h: float = 0.2,
) -> float: ...
@overload
def phi_alpha(
    z: np.ndarray,
    r_alpha: float,
    d_alpha: float,
    a: float = 5.0,
    b: float = 5.0,
    h: float = 0.2,
) -> np.ndarray: ...
@overload
def phi_alpha(
    z: np.ndarray | float,
    r_alpha: float,
    d_alpha: float,
    a: float = 5.0,
    b: float = 5.0,
    h: float = 0.2,
) -> np.ndarray | float: ...


def phi_alpha(
    z: np.ndarray | float,
    r_alpha: float,
    d_alpha: float,
    a: float = 5.0,
    b: float = 5.0,
    h: float = 0.2,
) -> np.ndarray | float:
    arr = np.asarray(z, dtype=np.float64)
    c = abs(a - b) / math.sqrt(4.0 * a * b)
    shifted = (arr - d_alpha) + c
    sig1 = shifted / np.sqrt(1.0 + shifted * shifted)
    phi = 0.5 * ((a + b) * sig1 + (a - b))
    val = bump_function(arr / r_alpha, h=h) * phi
    return float(val) if np.ndim(z) == 0 else val


@njit(cache=True)
def _bump_scalar(z: float, h: float) -> float:
    if z < 0.0 or z > 1.0:
        return 0.0
    if z < h:
        return 1.0
    return 0.5 * (1.0 + math.cos(math.pi * (z - h) / (1.0 - h)))


@njit(cache=True)
def _olfati_saber_kernel(
    n_agents: int,
    src: np.ndarray,
    dst: np.ndarray,
    dx: np.ndarray,
    dy: np.ndarray,
    vel: np.ndarray,
    active: np.ndarray,
    eps: float,
    a: float,
    b: float,
    h: float,
    r_alpha: float,
    d_alpha: float,
    c1_alpha: float,
    c2_alpha: float,
) -> np.ndarray:
    force = np.zeros((n_agents, 2), dtype=np.float64)
    c = abs(a - b) / math.sqrt(4.0 * a * b)

    for k in range(src.shape[0]):
        i = src[k]
        if not active[i]:
            continue
        j = dst[k]
        qx = dx[k]
        qy = dy[k]
        r_sq = qx * qx + qy * qy
        denom = math.sqrt(1.0 + eps * r_sq)
        q_sigma = (denom - 1.0) / eps

        a_ij = _bump_scalar(q_sigma / r_alpha, h)
        if a_ij == 0.0:
            continue

        shifted = (q_sigma - d_alpha) + c
        sig1 = shifted / math.sqrt(1.0 + shifted * shifted)
        phi = a_ij * 0.5 * ((a + b) * sig1 + (a - b))

        nx = qx / denom
        ny = qy / denom

        force[i, 0] += c1_alpha * phi * nx + c2_alpha * a_ij * (vel[j, 0] - vel[i, 0])
        force[i, 1] += c1_alpha * phi * ny + c2_alpha * a_ij * (vel[j, 1] - vel[i, 1])

    return force


def compute_gamma_force(
    state: SimState,
    cfg: SimConfig,
    mask: np.ndarray | None = None,
) -> np.ndarray:
    force = np.zeros((state.N, 2), dtype=np.float64)
    if state.goal_pos is None:
        return force
    active = state.alive if mask is None else (state.alive & mask)
    if not np.any(active):
        return force

    goal_pos = np.asarray(state.goal_pos, dtype=np.float64)
    goal_vel = (
        np.zeros(2, dtype=np.float64)
        if state.goal_vel is None
        else np.asarray(state.goal_vel, dtype=np.float64)
    )
    dq = state.pos[active] - goal_pos[None, :]
    if cfg.world.boundary == "toroidal":
        w, h = cfg.world.width, cfg.world.height
        dq[:, 0] -= w * np.round(dq[:, 0] / w)
        dq[:, 1] -= h * np.round(dq[:, 1] / h)

    dv = state.vel[active] - goal_vel[None, :]
    fl = cfg.flocking
    force[active] = -fl.c1_gamma * sigma_grad(dq, eps=1.0) - fl.c2_gamma * dv
    return force


def compute_olfati_saber_force(
    state: SimState,
    neighbors: NeighborIndex,
    cfg: SimConfig,
    mask: np.ndarray | None = None,
) -> np.ndarray:
    active = state.alive if mask is None else (state.alive & mask)
    if not np.any(active):
        return np.zeros((state.N, 2), dtype=np.float64)

    src, dst, dx, dy = neighbors.query_pairs(cfg.neighbors.r_interact)
    if src.size == 0:
        force = np.zeros((state.N, 2), dtype=np.float64)
    else:
        fl = cfg.flocking
        r_alpha = float(sigma_norm(cfg.neighbors.r_interact, eps=fl.eps))
        d_alpha = float(sigma_norm(cfg.neighbors.r_desired, eps=fl.eps))

        force = _olfati_saber_kernel(
            state.N,
            src,
            dst,
            dx,
            dy,
            state.vel,
            active,
            fl.eps,
            fl.a,
            fl.b,
            fl.h,
            r_alpha,
            d_alpha,
            fl.c1_alpha,
            fl.c2_alpha,
        )

    if state.goal_pos is not None:
        force += compute_gamma_force(state, cfg, mask=mask)
    return force
