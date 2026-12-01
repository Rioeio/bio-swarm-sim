import math
import numpy as np
from numba import njit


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
