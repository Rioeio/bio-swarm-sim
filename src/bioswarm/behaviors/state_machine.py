import numpy as np
from bioswarm.behaviors.forces import (
    _displacement,
    compute_encircle_force,
    compute_evade_force,
    compute_flock_force,
    compute_search_force,
    compute_shelter_force,
)
from bioswarm.core.config import SimConfig
from bioswarm.core.engine import ForceCallback
from bioswarm.core.neighbors import NeighborIndex
from bioswarm.core.state import Mode, SimState

_MODE_FORCE_FN = {
    Mode.FLOCK: compute_flock_force,
    Mode.SEARCH: compute_search_force,
    Mode.ENCIRCLE: compute_encircle_force,
    Mode.EVADE: compute_evade_force,
    Mode.SHELTER: compute_shelter_force,
}


class ModeArbitrator:
    def __init__(
        self,
        min_flock_neighbors: int = 2,
        shelter_active: bool = False,
        search_active: bool = False,
        forced_mode: Mode | None = None,
    ) -> None:
        self.min_flock_neighbors = int(min_flock_neighbors)
        self.shelter_active = bool(shelter_active)
        self.search_active = bool(search_active)
        self._forced_mode: Mode | None = Mode(forced_mode) if forced_mode is not None else None

    def force_mode(self, mode: Mode | None) -> None:
        self._forced_mode = Mode(mode) if mode is not None else None

    def set_shelter_active(self, active: bool) -> None:
        self.shelter_active = bool(active)

    def set_search_active(self, active: bool) -> None:
        self.search_active = bool(active)

    def update_modes(
        self, state: SimState, neighbors: NeighborIndex, cfg: SimConfig
    ) -> np.ndarray:
        alive_idx = np.flatnonzero(state.alive)
        if alive_idx.size == 0:
            return state.mode

        if self._forced_mode is not None:
            state.mode[alive_idx] = int(self._forced_mode)
            return state.mode

        pos = state.pos[alive_idx]
        prev_mode = state.mode[alive_idx]
        next_mode = np.empty(alive_idx.size, dtype=np.int32)

        dist_threat = np.linalg.norm(_displacement(state.threat_pos[None, :], pos, cfg), axis=1)
        dist_target = np.linalg.norm(_displacement(state.target_pos[None, :], pos, cfg), axis=1)

        src, _, _, _ = neighbors.query_pairs(cfg.neighbors.r_interact)
        deg = np.bincount(src, minlength=state.N)[alive_idx] if src.size > 0 else np.zeros(alive_idx.size, dtype=np.int64)

        evade_enter = dist_threat <= cfg.behaviors.threat_detect_radius
        evade_hold = (prev_mode == int(Mode.EVADE)) & (dist_threat < cfg.behaviors.threat_clear_radius)
        in_evade = evade_enter | evade_hold

        in_shelter = (~in_evade) & self.shelter_active
        in_encircle = (~in_evade) & (~in_shelter) & (dist_target <= cfg.behaviors.target_detect_radius)

        in_default = ~(in_evade | in_shelter | in_encircle)
        if self.search_active:
            in_search = in_default
        else:
            was_search = prev_mode == int(Mode.SEARCH)
            # Hysteresis: require one extra neighbor to return from SEARCH to FLOCK
            need_search = np.where(
                was_search,
                deg < (self.min_flock_neighbors + 1),
                deg < self.min_flock_neighbors,
            )
            in_search = in_default & need_search

        next_mode[:] = int(Mode.FLOCK)
        next_mode[in_search] = int(Mode.SEARCH)
        next_mode[in_encircle] = int(Mode.ENCIRCLE)
        next_mode[in_shelter] = int(Mode.SHELTER)
        next_mode[in_evade] = int(Mode.EVADE)

        state.mode[alive_idx] = next_mode
        return state.mode


def make_behavior_force_callback(
    arbitrator: ModeArbitrator | None = None,
) -> ForceCallback:
    arb = arbitrator if arbitrator is not None else ModeArbitrator()

    def _callback(state: SimState, neighbors: NeighborIndex, cfg: SimConfig) -> np.ndarray:
        arb.update_modes(state, neighbors, cfg)
        total = np.zeros((state.N, 2), dtype=np.float64)
        for mode, fn in _MODE_FORCE_FN.items():
            mask = state.alive & (state.mode == int(mode))
            if np.any(mask):
                total += fn(state, neighbors, cfg, mask=mask)
        total[~state.alive] = 0.0
        return np.nan_to_num(total, nan=0.0, posinf=0.0, neginf=0.0)

    return _callback


class GossipModeArbitrator(ModeArbitrator):
    """Decentralized mode arbitrator with local sensing and multi-hop neighbor gossip."""

    def __init__(
        self,
        n_agents: int,
        min_flock_neighbors: int = 2,
        shelter_active: bool = False,
        search_active: bool = False,
        forced_mode: Mode | None = None,
        sensor_range_target: float | None = None,
        sensor_range_threat: float | None = None,
        ttl: float = 2.0,
        max_hops: int = 6,
    ) -> None:
        super().__init__(min_flock_neighbors, shelter_active, search_active, forced_mode)
        self.n_agents = int(n_agents)
        self.sensor_range_target = sensor_range_target
        self.sensor_range_threat = sensor_range_threat
        self.ttl = float(ttl)
        self.max_hops = int(max_hops)

        self.target_known = np.zeros(self.n_agents, dtype=bool)
        self.target_pos_est = np.zeros((self.n_agents, 2), dtype=np.float64)
        self.target_stamp = np.full(self.n_agents, -1e9, dtype=np.float64)
        self.target_hops = np.zeros(self.n_agents, dtype=np.int32)

        self.threat_known = np.zeros(self.n_agents, dtype=bool)
        self.threat_pos_est = np.zeros((self.n_agents, 2), dtype=np.float64)
        self.threat_stamp = np.full(self.n_agents, -1e9, dtype=np.float64)
        self.threat_hops = np.zeros(self.n_agents, dtype=np.int32)

    def _gossip_channel(
        self,
        alive_idx: np.ndarray,
        src: np.ndarray,
        dst: np.ndarray,
        sim_time: float,
        known: np.ndarray,
        pos_est: np.ndarray,
        stamp: np.ndarray,
        hops: np.ndarray,
    ) -> None:
        expired = (sim_time - stamp) > self.ttl
        known[expired] = False
        if src.size == 0:
            return
        # Pull newer valid beliefs from neighbors (dst -> src)
        cand = known[dst] & (hops[dst] + 1 <= self.max_hops) & (stamp[dst] > stamp[src])
        if not np.any(cand):
            return
        for s_i, d_i in zip(src[cand], dst[cand]):
            if stamp[d_i] > stamp[s_i]:
                known[s_i] = True
                pos_est[s_i] = pos_est[d_i]
                stamp[s_i] = stamp[d_i]
                hops[s_i] = hops[d_i] + 1
        known[~np.isin(np.arange(self.n_agents), alive_idx)] = False

    def update_modes(
        self, state: SimState, neighbors: NeighborIndex, cfg: SimConfig
    ) -> np.ndarray:
        alive_idx = np.flatnonzero(state.alive)
        if alive_idx.size == 0:
            return state.mode

        if self._forced_mode is not None:
            state.mode[alive_idx] = int(self._forced_mode)
            return state.mode

        t_now = float(state.sim_time)
        pos = state.pos[alive_idx]
        r_targ = self.sensor_range_target if self.sensor_range_target is not None else cfg.behaviors.target_detect_radius
        r_thrt = self.sensor_range_threat if self.sensor_range_threat is not None else cfg.behaviors.threat_detect_radius

        d_thrt_true = np.linalg.norm(_displacement(state.threat_pos[None, :], pos, cfg), axis=1)
        d_targ_true = np.linalg.norm(_displacement(state.target_pos[None, :], pos, cfg), axis=1)

        obs_thrt = d_thrt_true <= r_thrt
        if np.any(obs_thrt):
            idx_t = alive_idx[obs_thrt]
            self.threat_known[idx_t] = True
            self.threat_pos_est[idx_t] = state.threat_pos
            self.threat_stamp[idx_t] = t_now
            self.threat_hops[idx_t] = 0

        obs_targ = d_targ_true <= r_targ
        if np.any(obs_targ):
            idx_g = alive_idx[obs_targ]
            self.target_known[idx_g] = True
            self.target_pos_est[idx_g] = state.target_pos
            self.target_stamp[idx_g] = t_now
            self.target_hops[idx_g] = 0

        src, dst, _, _ = neighbors.query_pairs(cfg.neighbors.r_interact)
        self._gossip_channel(
            alive_idx, src, dst, t_now,
            self.threat_known, self.threat_pos_est, self.threat_stamp, self.threat_hops,
        )
        self._gossip_channel(
            alive_idx, src, dst, t_now,
            self.target_known, self.target_pos_est, self.target_stamp, self.target_hops,
        )

        prev_mode = state.mode[alive_idx]
        next_mode = np.empty(alive_idx.size, dtype=np.int32)

        d_thrt_est = np.linalg.norm(_displacement(self.threat_pos_est[alive_idx], pos, cfg), axis=1)
        evade_enter = self.threat_known[alive_idx] & (d_thrt_est <= cfg.behaviors.threat_detect_radius)
        evade_hold = (prev_mode == int(Mode.EVADE)) & self.threat_known[alive_idx] & (d_thrt_est < cfg.behaviors.threat_clear_radius)
        in_evade = evade_enter | evade_hold

        in_shelter = (~in_evade) & self.shelter_active
        in_encircle = (~in_evade) & (~in_shelter) & self.target_known[alive_idx]

        deg = np.bincount(src, minlength=state.N)[alive_idx] if src.size > 0 else np.zeros(alive_idx.size, dtype=np.int64)
        in_default = ~(in_evade | in_shelter | in_encircle)
        if self.search_active:
            in_search = in_default
        else:
            was_search = prev_mode == int(Mode.SEARCH)
            need_search = np.where(
                was_search,
                deg < (self.min_flock_neighbors + 1),
                deg < self.min_flock_neighbors,
            )
            in_search = in_default & need_search

        next_mode[:] = int(Mode.FLOCK)
        next_mode[in_search] = int(Mode.SEARCH)
        next_mode[in_encircle] = int(Mode.ENCIRCLE)
        next_mode[in_shelter] = int(Mode.SHELTER)
        next_mode[in_evade] = int(Mode.EVADE)

        state.mode[alive_idx] = next_mode
        return state.mode
