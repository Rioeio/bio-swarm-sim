import numpy as np
from core.config import SimConfig
from core.neighbors import build_neighbor_index
from core.state import SimState


def polarization(vel: np.ndarray, alive: np.ndarray) -> float:
    idx = np.flatnonzero(alive)
    if idx.size == 0:
        return 0.0
    v = vel[idx]
    norms = np.linalg.norm(v, axis=1, keepdims=True)
    unit = np.divide(v, norms, out=np.zeros_like(v), where=norms > 1e-12)
    return float(np.linalg.norm(np.sum(unit, axis=0)) / idx.size)


def angular_momentum(pos: np.ndarray, vel: np.ndarray, alive: np.ndarray) -> float:
    idx = np.flatnonzero(alive)
    if idx.size < 2:
        return 0.0
    p = pos[idx]
    v = vel[idx]
    r = p - np.mean(p, axis=0, keepdims=True)
    r_norm = np.linalg.norm(r, axis=1)
    v_norm = np.linalg.norm(v, axis=1)
    denom = r_norm * v_norm
    cross = r[:, 0] * v[:, 1] - r[:, 1] * v[:, 0]
    valid = denom > 1e-12
    if not np.any(valid):
        return 0.0
    return float(abs(np.sum(cross[valid] / denom[valid])) / idx.size)


def algebraic_connectivity(
    pos: np.ndarray,
    alive: np.ndarray,
    r_comm: float,
    world_size: tuple[float, float],
    boundary: str,
) -> float:
    idx = np.flatnonzero(alive)
    n_alive = idx.size
    if n_alive < 2:
        return 0.0

    nb = build_neighbor_index(pos, alive, r_comm, world_size, boundary, method="kdtree")
    src, dst, _, _ = nb.query_pairs(r_comm)
    if src.size == 0:
        return 0.0

    remap = np.full(pos.shape[0], -1, dtype=np.int64)
    remap[idx] = np.arange(n_alive, dtype=np.int64)
    u = remap[src]
    v = remap[dst]

    adj = np.zeros((n_alive, n_alive), dtype=np.float64)
    adj[u, v] = 1.0
    lap = np.diag(np.sum(adj, axis=1)) - adj
    evals = np.linalg.eigvalsh(lap)
    return float(max(0.0, evals[1]))


def collision_count(
    pos: np.ndarray,
    alive: np.ndarray,
    r_collision: float,
    world_size: tuple[float, float],
    boundary: str,
) -> int:
    if np.count_nonzero(alive) < 2:
        return 0
    nb = build_neighbor_index(pos, alive, r_collision, world_size, boundary, method="kdtree")
    src, _, _, _ = nb.query_pairs(r_collision)
    return int(src.size // 2)


def coverage_fraction(visited: np.ndarray) -> float:
    if visited.size == 0:
        return 0.0
    return float(np.mean(visited))


def lattice_energy(
    pos: np.ndarray,
    alive: np.ndarray,
    r_desired: float,
    r_interact: float,
    world_size: tuple[float, float],
    boundary: str,
) -> float:
    if np.count_nonzero(alive) < 2:
        return 0.0
    nb = build_neighbor_index(pos, alive, r_interact, world_size, boundary, method="kdtree")
    _, _, dx, dy = nb.query_pairs(r_interact)
    if dx.size == 0:
        return 0.0
    dist = np.hypot(dx, dy)
    return float(np.mean((dist - r_desired) ** 2))


def compute_metrics(state: SimState, cfg: SimConfig) -> dict[str, float | int]:
    world_size = (cfg.world.width, cfg.world.height)
    boundary = cfg.world.boundary
    return {
        "polarization": polarization(state.vel, state.alive),
        "angular_momentum": angular_momentum(state.pos, state.vel, state.alive),
        "algebraic_connectivity": algebraic_connectivity(
            state.pos, state.alive, cfg.neighbors.r_interact, world_size, boundary
        ),
        "collision_count": collision_count(
            state.pos, state.alive, cfg.sim.r_collision, world_size, boundary
        ),
        "coverage_fraction": coverage_fraction(state.visited),
        "lattice_energy": lattice_energy(
            state.pos, state.alive, cfg.neighbors.r_desired, cfg.neighbors.r_interact, world_size, boundary
        ),
    }
