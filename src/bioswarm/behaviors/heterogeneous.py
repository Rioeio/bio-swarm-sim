import numpy as np
from scipy.optimize import linear_sum_assignment

from bioswarm.behaviors.forces import (
    _active_mask,
    _displacement,
    _separation_force,
    compute_encircle_force,
    compute_evade_force,
)
from bioswarm.core.config import SimConfig
from bioswarm.core.neighbors import NeighborIndex
from bioswarm.core.state import Role, SimState


def compute_multitarget_encircle_force(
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

    targets = state.targets if state.targets is not None and state.targets.shape[0] > 0 else state.target_pos[None, :]
    kt = targets.shape[0]
    if kt == 1:
        orig = state.target_pos
        state.target_pos = targets[0]
        force = compute_encircle_force(state, neighbors, cfg, mask=active)
        state.target_pos = orig
        return force

    # Balanced Hungarian assignment replicating targets across agent slots
    slot_target_idx = np.arange(idx.size) % kt
    slot_pos = targets[slot_target_idx]
    diff = _displacement(state.pos[idx][:, None, :], slot_pos[None, :, :], cfg)
    cost = np.linalg.norm(diff, axis=2)
    row_ind, col_ind = linear_sum_assignment(cost)
    assigned_t = slot_target_idx[col_ind]

    orig_target = state.target_pos
    for t_i in range(kt):
        sub_idx = idx[row_ind[assigned_t == t_i]]
        if sub_idx.size == 0:
            continue
        sub_mask = np.zeros(state.N, dtype=bool)
        sub_mask[sub_idx] = True
        state.target_pos = targets[t_i]
        force += compute_encircle_force(state, neighbors, cfg, mask=sub_mask)
    state.target_pos = orig_target
    force[~active] = 0.0
    return force


def compute_multithreat_evade_force(
    state: SimState,
    neighbors: NeighborIndex,
    cfg: SimConfig,
    mask: np.ndarray | None = None,
) -> np.ndarray:
    active = _active_mask(state, mask)
    force = np.zeros((state.N, 2), dtype=np.float64)
    if not np.any(active):
        return force

    threats = state.threats if state.threats is not None and state.threats.shape[0] > 0 else state.threat_pos[None, :]
    orig_threat = state.threat_pos
    for k in range(threats.shape[0]):
        state.threat_pos = threats[k]
        force += compute_evade_force(state, neighbors, cfg, mask=active)
    state.threat_pos = orig_threat
    force[~active] = 0.0
    return force


def compute_relay_force(
    state: SimState,
    neighbors: NeighborIndex,
    cfg: SimConfig,
    mask: np.ndarray | None = None,
) -> np.ndarray:
    """Position RELAY agents along bridges between separated SCOUT clusters."""
    active = _active_mask(state, mask)
    force = np.zeros((state.N, 2), dtype=np.float64)
    idx = np.flatnonzero(active)
    if idx.size == 0:
        return force

    roles = state.roles if state.roles is not None else np.zeros(state.N, dtype=np.int32)
    scout_idx = np.flatnonzero(state.alive & (roles == int(Role.SCOUT)))
    if scout_idx.size < 2:
        scout_idx = np.flatnonzero(state.alive)
    if scout_idx.size == 0:
        return force

    scout_pos = state.pos[scout_idx]
    targets = state.targets if state.targets is not None and state.targets.shape[0] >= 2 else None
    if targets is not None:
        # Bridge between the two farthest active targets / scout anchors
        c0 = targets[0]
        c1 = targets[1]
    else:
        # Find two farthest scouts as bridge endpoints
        dmat = np.linalg.norm(_displacement(scout_pos[:, None, :], scout_pos[None, :, :], cfg), axis=2)
        a_i, b_i = np.unravel_index(int(np.argmax(dmat)), dmat.shape)
        c0 = scout_pos[a_i]
        c1 = scout_pos[b_i]

    k_rel = idx.size
    fracs = np.linspace(1.0 / (k_rel + 1), k_rel / (k_rel + 1), k_rel)
    bridge_vec = _displacement(c0[None, :], c1[None, :], cfg)[0]
    for r_k, a_idx in enumerate(idx):
        anchor = c0 + fracs[r_k] * bridge_vec
        err = _displacement(state.pos[a_idx : a_idx + 1], anchor[None, :], cfg)[0]
        force[a_idx] = 2.0 * err - 0.8 * state.vel[a_idx]

    force += _separation_force(state, neighbors, active, r_sep=2.0 * cfg.sim.r_collision, gain=15.0)
    force[~active] = 0.0
    return force
