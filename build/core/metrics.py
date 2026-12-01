import numpy as np
from scipy.spatial import cKDTree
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


def minimum_separation(
    pos: np.ndarray,
    alive: np.ndarray,
    world_size: tuple[float, float],
    boundary: str,
) -> float:
    """Return the minimum pairwise Euclidean distance among alive agents."""
    idx = np.flatnonzero(alive)
    if idx.size < 2:
        return float("inf")
    pts = np.asarray(pos[idx], dtype=np.float64)
    w, h = float(world_size[0]), float(world_size[1])
    if boundary == "toroidal":
        pts = np.column_stack((np.mod(pts[:, 0], w), np.mod(pts[:, 1], h)))
        tree = cKDTree(pts, boxsize=(w, h))
    else:
        tree = cKDTree(pts)
    dists, _ = tree.query(pts, k=2)
    return float(np.min(dists[:, 1]))


def time_to_encircle(
    times: np.ndarray | list[float],
    mean_radii: np.ndarray | list[float],
    target_radius: float,
    tol: float = 3.0,
    hold_steps: int = 10,
) -> float | None:
    """Return first time when mean radial distance stays within tol of target_radius."""
    t_arr = np.asarray(times, dtype=np.float64)
    r_arr = np.asarray(mean_radii, dtype=np.float64)
    if t_arr.size == 0 or r_arr.size != t_arr.size or hold_steps < 1:
        return None
    within = np.abs(r_arr - float(target_radius)) <= float(tol)
    streak = 0
    for i, ok in enumerate(within):
        streak = streak + 1 if ok else 0
        if streak >= hold_steps:
            return float(t_arr[i - hold_steps + 1])
    return None


def recovery_time_after_loss(
    times: np.ndarray | list[float],
    metric_series: np.ndarray | list[float],
    loss_time: float,
    baseline_value: float,
    recovery_ratio: float = 0.9,
    hold_steps: int = 5,
) -> float | None:
    """Return elapsed time after loss_time until metric_series recovers to threshold."""
    t_arr = np.asarray(times, dtype=np.float64)
    m_arr = np.asarray(metric_series, dtype=np.float64)
    if t_arr.size == 0 or m_arr.size != t_arr.size or hold_steps < 1:
        return None
    threshold = float(recovery_ratio) * float(baseline_value)
    post_mask = t_arr > float(loss_time)
    if not np.any(post_mask):
        return None
    post_t = t_arr[post_mask]
    post_m = m_arr[post_mask]
    streak = 0
    for i, val in enumerate(post_m):
        streak = streak + 1 if val >= threshold else 0
        if streak >= hold_steps:
            return float(post_t[i - hold_steps + 1] - float(loss_time))
    return None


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
        "min_separation": minimum_separation(
            state.pos, state.alive, world_size, boundary
        ),
        "coverage_fraction": coverage_fraction(state.visited),
        "lattice_energy": lattice_energy(
            state.pos, state.alive, cfg.neighbors.r_desired, cfg.neighbors.r_interact, world_size, boundary
        ),
    }
