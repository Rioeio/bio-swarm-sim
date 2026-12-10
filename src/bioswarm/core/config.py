import hashlib
import json
from dataclasses import asdict, dataclass, field
from pathlib import Path

import yaml


@dataclass
class WorldConfig:
    width: float = 200.0
    height: float = 200.0
    boundary: str = "toroidal"


@dataclass
class SimParams:
    dt: float = 0.02
    n_agents: int = 50
    max_speed: float = 12.0
    max_accel: float = 25.0
    damping: float = 0.1
    r_collision: float = 1.5


@dataclass
class NeighborsConfig:
    r_interact: float = 18.0
    r_desired: float = 12.0
    method: str = "kdtree"


@dataclass
class FlockingConfig:
    eps: float = 0.1
    a: float = 5.0
    b: float = 5.0
    h: float = 0.2
    c1_alpha: float = 1.5
    c2_alpha: float = 0.8
    c1_gamma: float = 0.5
    c2_gamma: float = 0.5


@dataclass
class PheromoneConfig:
    grid_w: int = 50
    grid_h: int = 50
    diffusion: float = 2.0
    decay: float = 0.05
    deposit_rate: float = 1.0
    repulsion_gain: float = 18.0


@dataclass
class BehaviorsConfig:
    encircle_radius: float = 25.0
    encircle_gain: float = 2.5
    encircle_tangential_speed: float = 6.0
    evade_radius: float = 30.0
    evade_gain: float = 40.0
    fountain_gain: float = 20.0
    shelter_gain: float = 2.0
    shelter_radius: float = 15.0
    threat_detect_radius: float = 35.0
    threat_clear_radius: float = 50.0
    target_detect_radius: float = 60.0


@dataclass
class VizConfig:
    width_px: int = 1000
    height_px: int = 700
    fps: int = 60
    headless: bool = False
    record_path: str = ""


@dataclass
class SimConfig:
    seed: int = 42
    world: WorldConfig = field(default_factory=WorldConfig)
    sim: SimParams = field(default_factory=SimParams)
    neighbors: NeighborsConfig = field(default_factory=NeighborsConfig)
    flocking: FlockingConfig = field(default_factory=FlockingConfig)
    pheromone: PheromoneConfig = field(default_factory=PheromoneConfig)
    behaviors: BehaviorsConfig = field(default_factory=BehaviorsConfig)
    viz: VizConfig = field(default_factory=VizConfig)


DEFAULT_CONFIG_PATH = Path(__file__).resolve().parents[1] / "config.yaml"


def load_config(path: str | Path | None = None) -> SimConfig:
    target = DEFAULT_CONFIG_PATH if path is None else Path(path)
    with open(target, encoding="utf-8") as f:
        raw = yaml.safe_load(f) or {}

    world = WorldConfig(**raw.get("world", {}))
    if world.boundary not in ("toroidal", "walled"):
        raise ValueError(f"Unsupported boundary: {world.boundary}")

    neighbors = NeighborsConfig(**raw.get("neighbors", {}))
    if neighbors.method not in ("kdtree", "hash"):
        raise ValueError(f"Unsupported neighbor method: {neighbors.method}")

    cfg = SimConfig(
        seed=int(raw.get("seed", 42)),
        world=world,
        sim=SimParams(**raw.get("sim", {})),
        neighbors=neighbors,
        flocking=FlockingConfig(**raw.get("flocking", {})),
        pheromone=PheromoneConfig(**raw.get("pheromone", {})),
        behaviors=BehaviorsConfig(**raw.get("behaviors", {})),
        viz=VizConfig(**raw.get("viz", {})),
    )
    validate_config(cfg)
    return cfg


def validate_config(cfg: SimConfig) -> None:
    if cfg.world.width <= 0.0 or cfg.world.height <= 0.0:
        raise ValueError("world.width and world.height must be positive")
    if cfg.world.boundary not in ("toroidal", "walled"):
        raise ValueError(f"Unsupported boundary: {cfg.world.boundary}")
    if cfg.sim.dt <= 0.0:
        raise ValueError("sim.dt must be positive")
    if cfg.sim.n_agents < 1:
        raise ValueError("sim.n_agents must be >= 1")
    if cfg.sim.max_speed <= 0.0 or cfg.sim.max_accel <= 0.0 or cfg.sim.damping < 0.0:
        raise ValueError("sim.max_speed, max_accel must be > 0 and damping >= 0")
    if cfg.neighbors.r_desired <= 0.0 or cfg.neighbors.r_interact < cfg.neighbors.r_desired:
        raise ValueError("neighbors must satisfy 0 < r_desired <= r_interact")
    if cfg.world.boundary == "toroidal" and cfg.neighbors.r_interact >= 0.5 * min(
        cfg.world.width, cfg.world.height
    ):
        raise ValueError(
            "neighbors.r_interact must be < 0.5 * min(width, height) for toroidal minimum-image"
        )
    if cfg.pheromone.grid_w < 2 or cfg.pheromone.grid_h < 2:
        raise ValueError("pheromone.grid_w and grid_h must be >= 2")
    if cfg.pheromone.diffusion < 0.0 or cfg.pheromone.decay < 0.0:
        raise ValueError("pheromone.diffusion and decay must be >= 0")
    dx = cfg.world.width / cfg.pheromone.grid_w
    dy = cfg.world.height / cfg.pheromone.grid_h
    h_min = min(dx, dy)
    denom = 4.0 * cfg.pheromone.diffusion / (h_min * h_min) + cfg.pheromone.decay
    if denom > 0.0 and cfg.sim.dt > 1.0 / denom:
        raise ValueError(f"sim.dt={cfg.sim.dt} exceeds pheromone max_stable_dt={1.0 / denom:.6g}")
    if cfg.behaviors.threat_detect_radius >= cfg.behaviors.threat_clear_radius:
        raise ValueError(
            "behaviors.threat_detect_radius must be < threat_clear_radius for hysteresis"
        )
    if cfg.flocking.c1_gamma < 0.0 or cfg.flocking.c2_gamma < 0.0:
        raise ValueError("flocking.c1_gamma and c2_gamma must be >= 0")


def config_hash(cfg: SimConfig, length: int = 12) -> str:
    """Return a deterministic SHA-256 hex digest of the canonical config."""
    payload = json.dumps(asdict(cfg), sort_keys=True, separators=(",", ":"))
    digest = hashlib.sha256(payload.encode("utf-8")).hexdigest()
    return digest[:length] if length > 0 else digest
