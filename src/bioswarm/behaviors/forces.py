import math
import numpy as np
from scipy.optimize import linear_sum_assignment
from bioswarm.core.config import SimConfig
from bioswarm.core.flocking import compute_olfati_saber_force
from bioswarm.core.neighbors import NeighborIndex
from bioswarm.core.state import SimState


def _active_mask(state: SimState, mask: np.ndarray | None) -> np.ndarray:
    return state.alive if mask is None else (state.alive & mask)


def _displacement(src: np.ndarray, dst: np.ndarray, cfg: SimConfig) -> np.ndarray:
    diff = dst - src
    if cfg.world.boundary == "toroidal":
        w, h = cfg.world.width, cfg.world.height
        diff[..., 0] -= w * np.round(diff[..., 0] / w)
        diff[..., 1] -= h * np.round(diff[..., 1] / h)
    return diff


def _separation_force(
    state: SimState,
    neighbors: NeighborIndex,
    active: np.ndarray,
    r_sep: float,
    gain: float,
) -> np.ndarray:
    force = np.zeros((state.N, 2), dtype=np.float64)
    if r_sep <= 0.0 or gain <= 0.0 or not np.any(active):
        return force
    src, _, dx, dy = neighbors.query_pairs(r_sep)
    if src.size == 0:
        return force
    keep = active[src]
    if not np.any(keep):
        return force
    src = src[keep]
    dx = dx[keep]
    dy = dy[keep]
    dist = np.hypot(dx, dy)
    safe_dist = np.maximum(dist, 1e-6)
    # Cap close-range repulsion factor so overlapping agents do not produce singular forces
    mag = gain * (1.0 - dist / r_sep) / np.maximum(dist / r_sep, 0.25)
    fx = -mag * (dx / safe_dist)
    fy = -mag * (dy / safe_dist)
    np.add.at(force[:, 0], src, fx)
    np.add.at(force[:, 1], src, fy)
    return force


def _sample_pheromone_gradient(
    pheromone: np.ndarray, pos: np.ndarray, cfg: SimConfig
) -> np.ndarray:
    n = pos.shape[0]
    grad = np.zeros((n, 2), dtype=np.float64)
    if n == 0:
        return grad
    gh, gw = pheromone.shape
    dx = cfg.world.width / gw
    dy = cfg.world.height / gh
    gx = np.floor(pos[:, 0] / dx).astype(np.int64)
    gy = np.floor(pos[:, 1] / dy).astype(np.int64)
    if cfg.world.boundary == "toroidal":
        gx %= gw
        gy %= gh
        xm = (gx - 1) % gw
        xp = (gx + 1) % gw
        ym = (gy - 1) % gh
        yp = (gy + 1) % gh
        span_x = 2.0 * dx if gw > 1 else 1.0
        span_y = 2.0 * dy if gh > 1 else 1.0
    else:
        np.clip(gx, 0, gw - 1, out=gx)
        np.clip(gy, 0, gh - 1, out=gy)
        xm = np.maximum(gx - 1, 0)
        xp = np.minimum(gx + 1, gw - 1)
        ym = np.maximum(gy - 1, 0)
        yp = np.minimum(gy + 1, gh - 1)
        span_x = np.maximum(xp - xm, 1) * dx
        span_y = np.maximum(yp - ym, 1) * dy

    grad[:, 0] = (pheromone[gy, xp] - pheromone[gy, xm]) / span_x
    grad[:, 1] = (pheromone[yp, gx] - pheromone[ym, gx]) / span_y
    return grad


def compute_flock_force(
    state: SimState,
    neighbors: NeighborIndex,
    cfg: SimConfig,
    mask: np.ndarray | None = None,
) -> np.ndarray:
    return compute_olfati_saber_force(state, neighbors, cfg, mask=mask)


def compute_search_force(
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

    grad = _sample_pheromone_gradient(state.pheromone, state.pos[idx], cfg)
    force[idx] = -cfg.pheromone.repulsion_gain * grad

    r_sep = min(cfg.neighbors.r_desired, max(2.5 * cfg.sim.r_collision, 0.5 * cfg.neighbors.r_desired))
    force += _separation_force(state, neighbors, active, r_sep=r_sep, gain=12.0)

    vel = state.vel[idx]
    speed = np.linalg.norm(vel, axis=1, keepdims=True)
    fallback_angles = (idx.astype(np.float64) * 2.399963229728653) % (2.0 * math.pi)
    fallback_dir = np.column_stack((np.cos(fallback_angles), np.sin(fallback_angles)))
    heading = np.where(speed > 1e-6, vel / np.maximum(speed, 1e-6), fallback_dir)
    cruise_speed = 0.5 * cfg.sim.max_speed
    force[idx] += 1.5 * (cruise_speed * heading - vel)
    force[~active] = 0.0
    return force


def compute_encircle_force(
    state: SimState,
    neighbors: NeighborIndex,
    cfg: SimConfig,
    mask: np.ndarray | None = None,
    assignment: str = "hungarian",
) -> np.ndarray:
    active = _active_mask(state, mask)
    force = np.zeros((state.N, 2), dtype=np.float64)
    idx = np.flatnonzero(active)
    k_alive = idx.size
    if k_alive == 0:
        return force

    rel = _displacement(state.target_pos[None, :], state.pos[idx], cfg)
    r = np.linalg.norm(rel, axis=1)
    angles = np.arctan2(rel[:, 1], rel[:, 0])
    radius = cfg.behaviors.encircle_radius
    v_tan = cfg.behaviors.encircle_tangential_speed

    if assignment == "hungarian":
        # Canonical polar pre-order ensures exact permutation equivariance even on cost ties
        order = np.argsort(angles)
        cand_idx = idx[order]
        cand_rel = rel[order]
        cand_r = r[order]
        cand_angles = angles[order]

        slot_offsets = (2.0 * math.pi / k_alive) * np.arange(k_alive, dtype=np.float64)
        phase_diffs = cand_angles - slot_offsets
        phi0 = math.atan2(float(np.sum(np.sin(phase_diffs))), float(np.sum(np.cos(phase_diffs))))
        slot_angles = phi0 + slot_offsets
        slot_rel = np.column_stack((radius * np.cos(slot_angles), radius * np.sin(slot_angles)))

        # Optimal 1-to-1 slot assignment via Hungarian algorithm
        diff_mat = cand_rel[:, None, :] - slot_rel[None, :, :]
        cost = np.sum(diff_mat * diff_mat, axis=2)
        row_ind, col_ind = linear_sum_assignment(cost)
        assigned_idx = cand_idx[row_ind]
        assigned_rel = cand_rel[row_ind]
        assigned_r = cand_r[row_ind]
        assigned_angles = cand_angles[row_ind]
        target_angles = slot_angles[col_ind]
    else:
        order = np.argsort(angles)
        assigned_idx = idx[order]
        assigned_angles = angles[order]
        assigned_r = r[order]
        assigned_rel = rel[order]
        slot_offsets = (2.0 * math.pi / k_alive) * np.arange(k_alive, dtype=np.float64)
        phase_diffs = assigned_angles - slot_offsets
        phi0 = math.atan2(float(np.sum(np.sin(phase_diffs))), float(np.sum(np.cos(phase_diffs))))
        target_angles = phi0 + slot_offsets

    ang_err = (target_angles - assigned_angles + math.pi) % (2.0 * math.pi) - math.pi

    safe_r = np.maximum(assigned_r, 1e-6)
    e_r = np.where(
        assigned_r[:, None] > 1e-6,
        assigned_rel / safe_r[:, None],
        np.column_stack((np.cos(target_angles), np.sin(target_angles))),
    )
    e_t = np.column_stack((-e_r[:, 1], e_r[:, 0]))

    radial_speed = 0.8 * (radius - assigned_r)
    tangential_speed = v_tan + 0.6 * radius * ang_err
    v_des = state.target_vel[None, :] + radial_speed[:, None] * e_r + tangential_speed[:, None] * e_t

    force[assigned_idx] = cfg.behaviors.encircle_gain * (v_des - state.vel[assigned_idx])
    force += _separation_force(state, neighbors, active, r_sep=2.5 * cfg.sim.r_collision, gain=15.0)
    force[~active] = 0.0
    return force


def compute_evade_force(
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

    r_vec = _displacement(state.threat_pos[None, :], state.pos[idx], cfg)
    r = np.linalg.norm(r_vec, axis=1)
    safe_r = np.maximum(r, 1e-6)

    u_mag = float(np.linalg.norm(state.threat_vel))
    if u_mag > 1e-6:
        u_hat = state.threat_vel / u_mag
    else:
        u_hat = np.array([1.0, 0.0], dtype=np.float64)
    n_hat = np.array([-u_hat[1], u_hat[0]], dtype=np.float64)

    e_r = np.where(r[:, None] > 1e-6, r_vec / safe_r[:, None], n_hat[None, :])
    r_evade = max(cfg.behaviors.evade_radius, 1.0)
    flash = (cfg.behaviors.evade_gain / (1.0 + (r / r_evade) ** 2))[:, None] * e_r

    # Threat-relative source + doublet potential flow splits agents laterally around approaching threat
    r_reg = np.sqrt(r * r + (0.35 * r_evade) ** 2)
    source = (r_evade / r_reg)[:, None] * e_r
    if u_mag > 1e-6:
        x_par = r_vec @ u_hat
        y_perp = r_vec @ n_hat
        cos_theta = x_par / safe_r
        doublet = ((r_evade / r_reg) ** 2)[:, None] * (2.0 * cos_theta[:, None] * e_r - u_hat[None, :])
        side = np.where(y_perp >= 0.0, 1.0, -1.0)
        ahead_center = (x_par > 0.0) & (np.abs(y_perp) < 0.25 * r_evade)
        lateral_split = np.where(ahead_center[:, None], 0.5 * side[:, None] * n_hat[None, :], 0.0)
        fountain = cfg.behaviors.fountain_gain * (0.5 * source + 0.5 * doublet + lateral_split)
    else:
        fountain = cfg.behaviors.fountain_gain * source

    force[idx] = flash + fountain
    force += _separation_force(state, neighbors, active, r_sep=2.0 * cfg.sim.r_collision, gain=10.0)
    force[~active] = 0.0
    return force


def compute_shelter_force(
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

    to_shelter = _displacement(state.pos[idx], state.shelter_pos[None, :], cfg)
    dist = np.linalg.norm(to_shelter, axis=1)
    safe_dist = np.maximum(dist, 1e-6)
    dir_to_shelter = np.where(dist[:, None] > 1e-6, to_shelter / safe_dist[:, None], 0.0)

    r_shelter = max(cfg.behaviors.shelter_radius, 1e-6)
    inside = dist <= r_shelter
    desired_speed = np.where(
        inside,
        (dist / r_shelter) * (0.5 * cfg.sim.max_speed),
        cfg.sim.max_speed,
    )
    v_des = desired_speed[:, None] * dir_to_shelter

    force[idx] = cfg.behaviors.shelter_gain * (v_des - state.vel[idx])
    force += _separation_force(state, neighbors, active, r_sep=2.5 * cfg.sim.r_collision, gain=15.0)
    force[~active] = 0.0
    return force
