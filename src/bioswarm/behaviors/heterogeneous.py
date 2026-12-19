import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import connected_components, minimum_spanning_tree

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
    """Position RELAY agents along MST bridges between disconnected agent components."""
    active = _active_mask(state, mask)
    force = np.zeros((state.N, 2), dtype=np.float64)
    idx = np.flatnonzero(active)
    if idx.size == 0:
        return force

    alive_idx = np.flatnonzero(state.alive)
    if alive_idx.size < 2:
        return force

    r_link = cfg.neighbors.r_interact
    alive_pos = state.pos[alive_idx]
    diff_all = _displacement(alive_pos[:, None, :], alive_pos[None, :, :], cfg)
    dmat_all = np.linalg.norm(diff_all, axis=2)
    adj_all = dmat_all <= r_link
    n_all_comp, _ = connected_components(csr_matrix(adj_all), directed=False)

    if n_all_comp == 1:
        force[idx] = -2.0 * state.vel[idx]
        force += _separation_force(
            state, neighbors, active, r_sep=2.0 * cfg.sim.r_collision, gain=15.0
        )
        force[~active] = 0.0
        return force

    alive_pos_map = {int(g): k for k, g in enumerate(alive_idx)}
    essential: list[int] = []
    free_relays: list[int] = []
    for g_idx in idx:
        k = alive_pos_map[int(g_idx)]
        keep = np.ones(alive_idx.size, dtype=bool)
        keep[k] = False
        n_without, _ = connected_components(csr_matrix(adj_all[np.ix_(keep, keep)]), directed=False)
        deg = int(np.count_nonzero(adj_all[k])) - 1
        if deg >= 2 and n_without > n_all_comp:
            essential.append(int(g_idx))
        else:
            free_relays.append(int(g_idx))

    if essential:
        ess_arr = np.asarray(essential, dtype=np.intp)
        force[ess_arr] = -2.0 * state.vel[ess_arr]

    if not free_relays:
        force += _separation_force(
            state, neighbors, active, r_sep=2.0 * cfg.sim.r_collision, gain=15.0
        )
        force[~active] = 0.0
        return force

    free_arr = np.asarray(free_relays, dtype=np.intp)
    free_set = set(free_relays)
    anchor_agents = np.asarray([int(g) for g in alive_idx if int(g) not in free_set], dtype=np.intp)
    if anchor_agents.size < 2:
        roles = state.roles if state.roles is not None else np.zeros(state.N, dtype=np.int32)
        anchor_agents = np.flatnonzero(state.alive & (roles == int(Role.SCOUT)))
        if anchor_agents.size == 0:
            anchor_agents = alive_idx

    anc_pos = state.pos[anchor_agents]
    diff_a = _displacement(anc_pos[:, None, :], anc_pos[None, :, :], cfg)
    dmat_a = np.linalg.norm(diff_a, axis=2)
    n_comp, labels = connected_components(csr_matrix(dmat_a <= r_link), directed=False)

    anchors: list[np.ndarray] = []
    if n_comp >= 2:
        comp_members = [np.flatnonzero(labels == c) for c in range(n_comp)]
        rows: list[int] = []
        cols: list[int] = []
        data: list[float] = []
        pair_map: dict[tuple[int, int], tuple[int, int, float]] = {}
        for ca in range(n_comp):
            for cb in range(ca + 1, n_comp):
                sub = dmat_a[np.ix_(comp_members[ca], comp_members[cb])]
                flat_i = int(np.argmin(sub))
                ia, ib = np.unravel_index(flat_i, sub.shape)
                u, v = int(comp_members[ca][ia]), int(comp_members[cb][ib])
                d = float(sub[ia, ib])
                rows.append(ca)
                cols.append(cb)
                data.append(max(d, 1e-6))
                pair_map[(ca, cb)] = (u, v, d)

        mst = minimum_spanning_tree(csr_matrix((data, (rows, cols)), shape=(n_comp, n_comp)))
        coo = mst.tocoo()
        edges: list[tuple[np.ndarray, np.ndarray, float]] = []
        for ca, cb in zip(coo.row, coo.col, strict=True):
            a, b = (int(ca), int(cb)) if ca < cb else (int(cb), int(ca))
            u, v, dist_uv = pair_map[(a, b)]
            edges.append((anc_pos[u], anc_pos[v], dist_uv))
        edges.sort(key=lambda e: e[2], reverse=True)

        k_rel = free_arr.size
        used_edges = edges[: min(k_rel, len(edges))]
        counts = [1] * len(used_edges)
        for _ in range(k_rel - len(used_edges)):
            best_e = max(
                range(len(used_edges)),
                key=lambda e_i: used_edges[e_i][2] / (counts[e_i] + 1),
            )
            counts[best_e] += 1

        for (p0, p1, _), cnt in zip(used_edges, counts, strict=True):
            vec = _displacement(p0[None, :], p1[None, :], cfg)[0]
            for frac in np.linspace(1.0 / (cnt + 1), cnt / (cnt + 1), cnt):
                anchors.append(p0 + frac * vec)
    else:
        centroid = np.mean(anc_pos, axis=0)
        anchors = [centroid] * free_arr.size

    anchor_arr = np.asarray(anchors, dtype=np.float64)
    cost_diff = _displacement(state.pos[free_arr][:, None, :], anchor_arr[None, :, :], cfg)
    cost = np.sum(cost_diff * cost_diff, axis=2)
    row_ind, col_ind = linear_sum_assignment(cost)
    for r_i, c_i in zip(row_ind, col_ind, strict=True):
        a_idx = free_arr[r_i]
        err = _displacement(state.pos[a_idx : a_idx + 1], anchor_arr[c_i : c_i + 1], cfg)[0]
        force[a_idx] = 2.5 * err - 1.2 * state.vel[a_idx]

    force += _separation_force(state, neighbors, active, r_sep=2.0 * cfg.sim.r_collision, gain=15.0)
    force[~active] = 0.0
    return force
