from pathlib import Path
import numpy as np
from bioswarm.core.state import SimState


class TrajectoryRecorder:
    def __init__(self) -> None:
        self._pos: list[np.ndarray] = []
        self._vel: list[np.ndarray] = []
        self._mode: list[np.ndarray] = []
        self._alive: list[np.ndarray] = []
        self._sim_time: list[float] = []
        self._step_count: list[int] = []

    def record(self, state: SimState) -> None:
        self._pos.append(state.pos.copy())
        self._vel.append(state.vel.copy())
        self._mode.append(state.mode.copy())
        self._alive.append(state.alive.copy())
        self._sim_time.append(float(state.sim_time))
        self._step_count.append(int(state.step_count))

    def save(self, path: str | Path) -> Path:
        out = Path(path)
        out.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(
            out,
            pos=np.asarray(self._pos, dtype=np.float64),
            vel=np.asarray(self._vel, dtype=np.float64),
            mode=np.asarray(self._mode, dtype=np.int32),
            alive=np.asarray(self._alive, dtype=bool),
            sim_time=np.asarray(self._sim_time, dtype=np.float64),
            step_count=np.asarray(self._step_count, dtype=np.int64),
        )
        return out


class TrajectoryReplay:
    def __init__(self, path: str | Path) -> None:
        data = np.load(Path(path))
        self.pos = data["pos"]
        self.vel = data["vel"]
        self.mode = data["mode"]
        self.alive = data["alive"]
        self.sim_time = data["sim_time"]
        self.step_count = data["step_count"]
        self.cursor = 0

    @property
    def n_frames(self) -> int:
        return int(self.pos.shape[0])

    def apply_frame(self, state: SimState, index: int) -> int:
        if self.n_frames == 0:
            return 0
        idx = int(np.clip(index, 0, self.n_frames - 1))
        self.cursor = idx
        state.pos = self.pos[idx].copy()
        state.vel = self.vel[idx].copy()
        state.mode = self.mode[idx].copy()
        state.alive = self.alive[idx].copy()
        state.sim_time = float(self.sim_time[idx])
        state.step_count = int(self.step_count[idx])
        return idx
