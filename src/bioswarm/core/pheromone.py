import math

import numpy as np
from numba import njit
from scipy.spatial import cKDTree


@njit(cache=True)
def _diffuse_decay_step(
    grid: np.ndarray,
    dt: float,
    diffusion: float,
    decay: float,
    inv_dx2: float,
    inv_dy2: float,
    toroidal: bool,
) -> np.ndarray:
    gh, gw = grid.shape
    out = np.empty_like(grid)
    for y in range(gh):
        if toroidal:
            ym = (y - 1) % gh
            yp = (y + 1) % gh
        else:
            ym = y - 1 if y > 0 else 0
            yp = y + 1 if y < gh - 1 else gh - 1
        for x in range(gw):
            if toroidal:
                xm = (x - 1) % gw
                xp = (x + 1) % gw
            else:
                xm = x - 1 if x > 0 else 0
                xp = x + 1 if x < gw - 1 else gw - 1

            c = grid[y, x]
            lap = (grid[y, xp] - 2.0 * c + grid[y, xm]) * inv_dx2 + (
                grid[yp, x] - 2.0 * c + grid[ym, x]
            ) * inv_dy2
            val = c + dt * (diffusion * lap - decay * c)
            out[y, x] = val if val > 0.0 else 0.0
    return out


class PheromoneField:
    def __init__(
        self,
        grid_w: int,
        grid_h: int,
        world_w: float,
        world_h: float,
        diffusion: float,
        decay: float,
        boundary: str,
    ) -> None:
        self.grid_w = int(grid_w)
        self.grid_h = int(grid_h)
        self.world_w = float(world_w)
        self.world_h = float(world_h)
        self.diffusion = float(diffusion)
        self.decay = float(decay)
        self.boundary = boundary
        self._toroidal = boundary == "toroidal"
        self.dx = self.world_w / self.grid_w
        self.dy = self.world_h / self.grid_h
        self.grid = np.zeros((self.grid_h, self.grid_w), dtype=np.float64)

    def max_stable_dt(self) -> float:
        h_min = min(self.dx, self.dy)
        denom = 4.0 * self.diffusion / (h_min * h_min) + self.decay
        if denom <= 0.0:
            return float("inf")
        return 1.0 / denom

    def verify_stability(self, dt: float) -> None:
        max_dt = self.max_stable_dt()
        if dt > max_dt:
            raise ValueError(f"dt={dt} exceeds max_stable_dt={max_dt:.6g}")

    def deposit(self, pos: np.ndarray, alive: np.ndarray, amount: float, dt: float) -> None:
        if amount == 0.0 or dt == 0.0:
            return
        idx = np.flatnonzero(alive)
        if idx.size == 0:
            return
        gx = np.floor(pos[idx, 0] / self.dx).astype(np.int64)
        gy = np.floor(pos[idx, 1] / self.dy).astype(np.int64)
        if self._toroidal:
            gx %= self.grid_w
            gy %= self.grid_h
        else:
            np.clip(gx, 0, self.grid_w - 1, out=gx)
            np.clip(gy, 0, self.grid_h - 1, out=gy)
        np.add.at(self.grid, (gy, gx), amount * dt)

    def step(self, dt: float) -> None:
        self.verify_stability(dt)
        nxt = _diffuse_decay_step(
            self.grid,
            float(dt),
            self.diffusion,
            self.decay,
            1.0 / (self.dx * self.dx),
            1.0 / (self.dy * self.dy),
            self._toroidal,
        )
        self.grid[:] = nxt

    def sample_gradient(self, pos: np.ndarray) -> np.ndarray:
        n = pos.shape[0]
        grad = np.zeros((n, 2), dtype=np.float64)
        if n == 0:
            return grad

        gx = np.floor(pos[:, 0] / self.dx).astype(np.int64)
        gy = np.floor(pos[:, 1] / self.dy).astype(np.int64)
        if self._toroidal:
            gx %= self.grid_w
            gy %= self.grid_h
            xm = (gx - 1) % self.grid_w
            xp = (gx + 1) % self.grid_w
            ym = (gy - 1) % self.grid_h
            yp = (gy + 1) % self.grid_h
            span_x = 2.0 * self.dx if self.grid_w > 1 else 1.0
            span_y = 2.0 * self.dy if self.grid_h > 1 else 1.0
        else:
            np.clip(gx, 0, self.grid_w - 1, out=gx)
            np.clip(gy, 0, self.grid_h - 1, out=gy)
            xm = np.maximum(gx - 1, 0)
            xp = np.minimum(gx + 1, self.grid_w - 1)
            ym = np.maximum(gy - 1, 0)
            yp = np.minimum(gy + 1, self.grid_h - 1)
            span_x = np.maximum(xp - xm, 1) * self.dx
            span_y = np.maximum(yp - ym, 1) * self.dy

        grad[:, 0] = (self.grid[gy, xp] - self.grid[gy, xm]) / span_x
        grad[:, 1] = (self.grid[yp, gx] - self.grid[ym, gx]) / span_y
        return grad


DEFAULT_FLAVORS = ("explore", "target", "hazard")


class MultiFlavorPheromone:
    """Multi-channel Eulerian pheromone field supporting explore, target, and hazard flavors."""

    def __init__(
        self,
        grid_w: int,
        grid_h: int,
        world_w: float,
        world_h: float,
        boundary: str,
        flavor_params: dict[str, tuple[float, float]] | None = None,
    ) -> None:
        params = flavor_params or {
            "explore": (2.0, 0.05),
            "target": (1.5, 0.08),
            "hazard": (1.0, 0.03),
        }
        self.channels: dict[str, PheromoneField] = {
            name: PheromoneField(
                grid_w=grid_w,
                grid_h=grid_h,
                world_w=world_w,
                world_h=world_h,
                diffusion=float(diff),
                decay=float(dec),
                boundary=boundary,
            )
            for name, (diff, dec) in params.items()
        }

    def max_stable_dt(self) -> float:
        return min(ch.max_stable_dt() for ch in self.channels.values())

    def verify_stability(self, dt: float) -> None:
        for name, ch in self.channels.items():
            max_dt = ch.max_stable_dt()
            if dt > max_dt:
                raise ValueError(f"Channel '{name}' dt={dt} exceeds max_stable_dt={max_dt:.6g}")

    def deposit(
        self, flavor: str, pos: np.ndarray, alive: np.ndarray, amount: float, dt: float
    ) -> None:
        self.channels[flavor].deposit(pos, alive, amount, dt)

    def step(self, dt: float) -> None:
        self.verify_stability(dt)
        for ch in self.channels.values():
            ch.step(dt)

    def sample_gradient(self, flavor: str, pos: np.ndarray) -> np.ndarray:
        return self.channels[flavor].sample_gradient(pos)

    def get_grid(self, flavor: str) -> np.ndarray:
        return self.channels[flavor].grid


class ParticlePheromoneField:
    """Lagrangian particle-based stigmergy with Gaussian kernel gradient evaluation."""

    def __init__(
        self,
        world_w: float,
        world_h: float,
        decay: float,
        boundary: str,
        bandwidth: float = 6.0,
        min_strength: float = 1e-4,
        max_particles: int = 8000,
    ) -> None:
        self.world_w = float(world_w)
        self.world_h = float(world_h)
        self.decay = float(decay)
        self.boundary = boundary
        self._toroidal = boundary == "toroidal"
        self.bandwidth = float(bandwidth)
        self.min_strength = float(min_strength)
        self.max_particles = int(max_particles)
        self.pos = np.empty((0, 2), dtype=np.float64)
        self.strength = np.empty(0, dtype=np.float64)

    def count(self) -> int:
        return int(self.strength.size)

    def deposit(self, pos: np.ndarray, alive: np.ndarray, amount: float, dt: float) -> None:
        if amount == 0.0 or dt == 0.0:
            return
        idx = np.flatnonzero(alive)
        if idx.size == 0:
            return
        pts = np.asarray(pos[idx], dtype=np.float64).copy()
        if self._toroidal:
            pts[:, 0] %= self.world_w
            pts[:, 1] %= self.world_h
        else:
            np.clip(pts[:, 0], 0.0, self.world_w, out=pts[:, 0])
            np.clip(pts[:, 1], 0.0, self.world_h, out=pts[:, 1])

        w_new = np.full(idx.size, float(amount) * float(dt), dtype=np.float64)
        if self.pos.shape[0] == 0:
            self.pos = pts
            self.strength = w_new
        else:
            self.pos = np.vstack((self.pos, pts))
            self.strength = np.concatenate((self.strength, w_new))

        if self.strength.size > self.max_particles:
            drop = self.strength.size - self.max_particles
            self.pos = self.pos[drop:]
            self.strength = self.strength[drop:]

    def step(self, dt: float) -> None:
        if self.strength.size == 0:
            return
        self.strength *= math.exp(-self.decay * float(dt))
        keep = self.strength >= self.min_strength
        if not np.all(keep):
            self.pos = self.pos[keep]
            self.strength = self.strength[keep]

    def sample_gradient(self, query_pos: np.ndarray) -> np.ndarray:
        n = query_pos.shape[0]
        grad = np.zeros((n, 2), dtype=np.float64)
        if n == 0 or self.pos.shape[0] == 0:
            return grad

        q = np.asarray(query_pos, dtype=np.float64).copy()
        if self._toroidal:
            q[:, 0] %= self.world_w
            q[:, 1] %= self.world_h
            tree = cKDTree(self.pos, boxsize=(self.world_w, self.world_h))
        else:
            tree = cKDTree(self.pos)

        r_cut = 3.0 * self.bandwidth
        inv_bw2 = 1.0 / (self.bandwidth * self.bandwidth)
        hits_list = tree.query_ball_point(q, r_cut)
        for i, hits in enumerate(hits_list):
            if not hits:
                continue
            h_idx = np.asarray(hits, dtype=np.int64)
            dx = q[i, 0] - self.pos[h_idx, 0]
            dy = q[i, 1] - self.pos[h_idx, 1]
            if self._toroidal:
                dx -= self.world_w * np.round(dx / self.world_w)
                dy -= self.world_h * np.round(dy / self.world_h)
            d2 = dx * dx + dy * dy
            w_k = self.strength[h_idx] * np.exp(-0.5 * d2 * inv_bw2)
            # Gradient of sum_j s_j exp(-||x - p_j||^2 / (2 bw^2)) wrt x
            grad[i, 0] = float(-np.sum(w_k * dx) * inv_bw2)
            grad[i, 1] = float(-np.sum(w_k * dy) * inv_bw2)
        return grad
