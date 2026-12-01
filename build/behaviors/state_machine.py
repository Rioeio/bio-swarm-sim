import numpy as np
from behaviors.forces import (
    _displacement,
    compute_encircle_force,
    compute_evade_force,
    compute_flock_force,
    compute_search_force,
    compute_shelter_force,
)
from core.config import SimConfig
from core.engine import ForceCallback
from core.neighbors import NeighborIndex
from core.state import Mode, SimState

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
