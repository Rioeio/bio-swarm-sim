import argparse
import json
from pathlib import Path
import numpy as np

from bioswarm.core.config import SimConfig, config_hash, load_config
from bioswarm.core.engine import SwarmEngine
from bioswarm.core.flocking import compute_olfati_saber_force

DEFAULT_FIXTURE_PATH = (
    Path(__file__).resolve().parents[1] / "tests" / "fixtures" / "golden_seed42_200steps.npz"
)


def run_golden_trajectory(
    steps: int = 200,
    seed: int = 42,
    record_frames: bool = False,
) -> tuple[SimConfig, np.ndarray, np.ndarray, list[dict[str, object]]]:
    cfg = load_config()
    cfg.seed = seed
    engine = SwarmEngine(cfg, force_fn=compute_olfati_saber_force)
    frames: list[dict[str, object]] = []
    for _ in range(steps):
        engine.step()
        if record_frames:
            frames.append(
                {
                    "pos": engine.state.pos.tolist(),
                    "vel": engine.state.vel.tolist(),
                }
            )
    return cfg, engine.state.pos.copy(), engine.state.vel.copy(), frames


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--json", type=Path, default=None)
    args = parser.parse_args()

    cfg, pos, vel, frames = run_golden_trajectory(
        steps=200, seed=42, record_frames=args.json is not None
    )
    DEFAULT_FIXTURE_PATH.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        DEFAULT_FIXTURE_PATH,
        pos=pos,
        vel=vel,
        steps=np.int64(200),
        seed=np.int64(cfg.seed),
        config_hash=np.array(config_hash(cfg)),
    )
    print(f"Wrote {DEFAULT_FIXTURE_PATH} (hash={config_hash(cfg)}, shape={pos.shape})")

    if args.json is not None:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        payload = {"seed": cfg.seed, "config_hash": config_hash(cfg), "frames": frames}
        args.json.write_text(json.dumps(payload), encoding="utf-8")
        print(f"Wrote {args.json} ({len(frames)} frames)")


if __name__ == "__main__":
    main()
