from dataclasses import dataclass
from enum import IntEnum

import numpy as np

from bioswarm.core.config import SimConfig


class Mode(IntEnum):
    FLOCK = 0
    SEARCH = 1
    ENCIRCLE = 2
    EVADE = 3
    SHELTER = 4


class Role(IntEnum):
    SCOUT = 0
    RELAY = 1


@dataclass
class SimState:
    N: int
    pos: np.ndarray
    vel: np.ndarray
    acc: np.ndarray
    mode: np.ndarray
    alive: np.ndarray
    step_count: int
    sim_time: float
    pheromone: np.ndarray
    visited: np.ndarray
    target_pos: np.ndarray
    target_vel: np.ndarray
    threat_pos: np.ndarray
    threat_vel: np.ndarray
    shelter_pos: np.ndarray
    obstacles: np.ndarray
    altitude: np.ndarray | None = None
    vel_z: np.ndarray | None = None
    wind_vec: np.ndarray | None = None
    roles: np.ndarray | None = None
    targets: np.ndarray | None = None
    threats: np.ndarray | None = None
    goal_pos: np.ndarray | None = None
    goal_vel: np.ndarray | None = None


def create_initial_state(cfg: SimConfig, rng: np.random.Generator) -> SimState:
    N = cfg.sim.n_agents
    w, h = cfg.world.width, cfg.world.height

    pos = rng.uniform(
        low=np.array([0.0, 0.0], dtype=np.float64),
        high=np.array([w, h], dtype=np.float64),
        size=(N, 2),
    )
    angles = rng.uniform(0.0, 2.0 * np.pi, size=N)
    speeds = rng.uniform(0.2 * cfg.sim.max_speed, 0.6 * cfg.sim.max_speed, size=N)
    vel = np.column_stack((np.cos(angles) * speeds, np.sin(angles) * speeds)).astype(np.float64)

    return SimState(
        N=N,
        pos=pos.astype(np.float64),
        vel=vel,
        acc=np.zeros((N, 2), dtype=np.float64),
        mode=np.full(N, Mode.FLOCK, dtype=np.int32),
        alive=np.ones(N, dtype=bool),
        step_count=0,
        sim_time=0.0,
        pheromone=np.zeros((cfg.pheromone.grid_h, cfg.pheromone.grid_w), dtype=np.float64),
        visited=np.zeros((cfg.pheromone.grid_h, cfg.pheromone.grid_w), dtype=bool),
        target_pos=np.array([0.75 * w, 0.75 * h], dtype=np.float64),
        target_vel=np.zeros(2, dtype=np.float64),
        threat_pos=np.array([0.25 * w, 0.25 * h], dtype=np.float64),
        threat_vel=np.zeros(2, dtype=np.float64),
        shelter_pos=np.array([0.5 * w, 0.5 * h], dtype=np.float64),
        obstacles=np.zeros((0, 3), dtype=np.float64),
    )
