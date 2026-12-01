import math
import numpy as np
from numba import njit
from scipy.spatial import cKDTree


@njit(cache=True)
def _build_grid_hash(pos: np.ndarray, alive_idx: np.ndarray, cell_w: float, cell_h: float, nx: int, ny: int) -> tuple[np.ndarray, np.ndarray]:
    head = np.full(nx * ny, -1, dtype=np.int64)
    nxt = np.full(alive_idx.shape[0], -1, dtype=np.int64)
    for k in range(alive_idx.shape[0]):
        i = alive_idx[k]
        cx = int(math.floor(pos[i, 0] / cell_w)) % nx
        cy = int(math.floor(pos[i, 1] / cell_h)) % ny
        if cx < 0:
            cx += nx
        if cy < 0:
            cy += ny
        cid = cy * nx + cx
        nxt[k] = head[cid]
        head[cid] = k
    return head, nxt


@njit(cache=True)
def _hash_query_pairs(
    pos: np.ndarray,
    alive_idx: np.ndarray,
    head: np.ndarray,
    nxt: np.ndarray,
    cell_w: float,
    cell_h: float,
    nx: int,
    ny: int,
    w: float,
    h: float,
    toroidal: bool,
    r: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    n_alive = alive_idx.shape[0]
    r_sq = r * r
    kx = int(math.ceil(r / cell_w))
    ky = int(math.ceil(r / cell_h))
    if kx * 2 + 1 >= nx:
        kx = (nx - 1) // 2
    if ky * 2 + 1 >= ny:
        ky = (ny - 1) // 2

    # First pass: count pairs to allocate exact output arrays
    count = 0
    for k in range(n_alive):
        i = alive_idx[k]
        xi = pos[i, 0]
        yi = pos[i, 1]
        cx = int(math.floor(xi / cell_w))
        cy = int(math.floor(yi / cell_h))
        if toroidal:
            cx %= nx
            cy %= ny
        else:
            cx = min(max(cx, 0), nx - 1)
            cy = min(max(cy, 0), ny - 1)

        dx_max = nx - 1 - kx if (toroidal and kx * 2 + 1 >= nx) else kx
        dy_max = ny - 1 - ky if (toroidal and ky * 2 + 1 >= ny) else ky

        for oy in range(-ky, dy_max + 1):
            ny_c = cy + oy
            if toroidal:
                ny_c %= ny
            elif ny_c < 0 or ny_c >= ny:
                continue
            for ox in range(-kx, dx_max + 1):
                nx_c = cx + ox
                if toroidal:
                    nx_c %= nx
                elif nx_c < 0 or nx_c >= nx:
                    continue
                m = head[ny_c * nx + nx_c]
                while m != -1:
                    j = alive_idx[m]
                    if j != i:
                        dx = pos[j, 0] - xi
                        dy = pos[j, 1] - yi
                        if toroidal:
                            dx -= w * round(dx / w)
                            dy -= h * round(dy / h)
                        d2 = dx * dx + dy * dy
                        if 0.0 < d2 <= r_sq:
                            count += 1
                    m = nxt[m]

    src = np.empty(count, dtype=np.int64)
    dst = np.empty(count, dtype=np.int64)
    dx_out = np.empty(count, dtype=np.float64)
    dy_out = np.empty(count, dtype=np.float64)

    idx = 0
    for k in range(n_alive):
        i = alive_idx[k]
        xi = pos[i, 0]
        yi = pos[i, 1]
        cx = int(math.floor(xi / cell_w))
        cy = int(math.floor(yi / cell_h))
        if toroidal:
            cx %= nx
            cy %= ny
        else:
            cx = min(max(cx, 0), nx - 1)
            cy = min(max(cy, 0), ny - 1)

        dx_max = nx - 1 - kx if (toroidal and kx * 2 + 1 >= nx) else kx
        dy_max = ny - 1 - ky if (toroidal and ky * 2 + 1 >= ny) else ky

        for oy in range(-ky, dy_max + 1):
            ny_c = cy + oy
            if toroidal:
                ny_c %= ny
            elif ny_c < 0 or ny_c >= ny:
                continue
            for ox in range(-kx, dx_max + 1):
                nx_c = cx + ox
                if toroidal:
                    nx_c %= nx
                elif nx_c < 0 or nx_c >= nx:
                    continue
                m = head[ny_c * nx + nx_c]
                while m != -1:
                    j = alive_idx[m]
                    if j != i:
                        dx = pos[j, 0] - xi
                        dy = pos[j, 1] - yi
                        if toroidal:
                            dx -= w * round(dx / w)
                            dy -= h * round(dy / h)
                        d2 = dx * dx + dy * dy
                        if 0.0 < d2 <= r_sq:
                            src[idx] = i
                            dst[idx] = j
                            dx_out[idx] = dx
                            dy_out[idx] = dy
                            idx += 1
                    m = nxt[m]

    return src, dst, dx_out, dy_out


class NeighborIndex:
    def __init__(
        self,
        pos: np.ndarray,
        alive: np.ndarray,
        r_max: float,
        world_size: tuple[float, float],
        boundary: str,
        method: str,
    ) -> None:
        self.pos = np.asarray(pos, dtype=np.float64)
        self.alive = np.asarray(alive, dtype=bool)
        self.alive_idx = np.flatnonzero(self.alive).astype(np.int64)
        self.r_max = float(r_max)
        self.world_size = (float(world_size[0]), float(world_size[1]))
        self.boundary = boundary
        self.method = method
        self._toroidal = boundary == "toroidal"

        self._tree: cKDTree | None = None
        self._head: np.ndarray | None = None
        self._nxt: np.ndarray | None = None
        self._nx = 1
        self._ny = 1
        self._cell_w = self.world_size[0]
        self._cell_h = self.world_size[1]

        if self.alive_idx.size == 0:
            return

        w, h = self.world_size
        if method == "kdtree":
            pts = self.pos[self.alive_idx].copy()
            if self._toroidal:
                pts[:, 0] %= w
                pts[:, 1] %= h
                self._tree = cKDTree(pts, boxsize=self.world_size)
            else:
                self._tree = cKDTree(pts)
        elif method == "hash":
            cell_target = max(self.r_max, 1e-6)
            self._nx = max(1, int(math.floor(w / cell_target)))
            self._ny = max(1, int(math.floor(h / cell_target)))
            self._cell_w = w / self._nx
            self._cell_h = h / self._ny
            pts = self.pos
            if self._toroidal:
                pts = self.pos.copy()
                pts[self.alive_idx, 0] %= w
                pts[self.alive_idx, 1] %= h
            self._head, self._nxt = _build_grid_hash(
                pts, self.alive_idx, self._cell_w, self._cell_h, self._nx, self._ny
            )
        else:
            raise ValueError(f"Unknown neighbor query method: {method}")

    def query_pairs(self, r: float) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        if self.alive_idx.size < 2 or r <= 0.0:
            empty_i = np.empty(0, dtype=np.int64)
            empty_f = np.empty(0, dtype=np.float64)
            return empty_i, empty_i.copy(), empty_f, empty_f.copy()

        w, h = self.world_size
        if self.method == "kdtree":
            assert self._tree is not None
            pairs = self._tree.query_pairs(r, output_type="ndarray")
            if pairs.shape[0] == 0:
                empty_i = np.empty(0, dtype=np.int64)
                empty_f = np.empty(0, dtype=np.float64)
                return empty_i, empty_i.copy(), empty_f, empty_f.copy()

            a = self.alive_idx[pairs[:, 0]]
            b = self.alive_idx[pairs[:, 1]]
            src = np.concatenate((a, b)).astype(np.int64)
            dst = np.concatenate((b, a)).astype(np.int64)

            dx = self.pos[dst, 0] - self.pos[src, 0]
            dy = self.pos[dst, 1] - self.pos[src, 1]
            if self._toroidal:
                dx -= w * np.round(dx / w)
                dy -= h * np.round(dy / h)

            d2 = dx * dx + dy * dy
            keep = (d2 > 0.0) & (d2 <= r * r)
            return src[keep], dst[keep], dx[keep], dy[keep]

        assert self._head is not None and self._nxt is not None
        return _hash_query_pairs(
            self.pos,
            self.alive_idx,
            self._head,
            self._nxt,
            self._cell_w,
            self._cell_h,
            self._nx,
            self._ny,
            w,
            h,
            self._toroidal,
            float(r),
        )

    def query_radius(self, i: int, r: float) -> np.ndarray:
        if i < 0 or i >= self.pos.shape[0] or not self.alive[i] or r <= 0.0 or self.alive_idx.size < 2:
            return np.empty(0, dtype=np.int64)

        w, h = self.world_size
        if self.method == "kdtree":
            assert self._tree is not None
            q = self.pos[i].copy()
            if self._toroidal:
                q[0] %= w
                q[1] %= h
            hits = self._tree.query_ball_point(q, r)
            if not hits:
                return np.empty(0, dtype=np.int64)
            cand = self.alive_idx[np.asarray(hits, dtype=np.int64)]
            cand = cand[cand != i]
            if cand.size == 0:
                return cand
            dx = self.pos[cand, 0] - self.pos[i, 0]
            dy = self.pos[cand, 1] - self.pos[i, 1]
            if self._toroidal:
                dx -= w * np.round(dx / w)
                dy -= h * np.round(dy / h)
            d2 = dx * dx + dy * dy
            return cand[(d2 > 0.0) & (d2 <= r * r)]

        # Vectorized fallback for single-agent query in hash mode
        dx = self.pos[self.alive_idx, 0] - self.pos[i, 0]
        dy = self.pos[self.alive_idx, 1] - self.pos[i, 1]
        if self._toroidal:
            dx -= w * np.round(dx / w)
            dy -= h * np.round(dy / h)
        d2 = dx * dx + dy * dy
        return self.alive_idx[(self.alive_idx != i) & (d2 > 0.0) & (d2 <= r * r)]


def build_neighbor_index(
    pos: np.ndarray,
    alive: np.ndarray,
    r_max: float,
    world_size: tuple[float, float],
    boundary: str,
    method: str = "kdtree",
) -> NeighborIndex:
    return NeighborIndex(pos, alive, r_max, world_size, boundary, method)
