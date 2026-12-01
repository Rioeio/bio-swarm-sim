"""One-command reproducible swarm demo with config-hash logging and GIF export."""

from __future__ import annotations

import json
from pathlib import Path
import sys

import numpy as np

BUILD_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = BUILD_DIR.parent
if str(BUILD_DIR) not in sys.path:
    sys.path.insert(0, str(BUILD_DIR))

from behaviors.forces import (
    compute_encircle_force,
    compute_evade_force,
    compute_flock_force,
    compute_search_force,
    compute_shelter_force,
)
from behaviors.state_machine import ModeArbitrator
from core.config import config_hash, load_config
from core.engine import SwarmEngine
from core.metrics import compute_metrics, time_to_encircle
from core.state import Mode
from viz.exporter import FrameRecorder
from viz.renderer import SwarmRenderer


def run_demo(
    config_path: Path = BUILD_DIR / "config.yaml",
    out_dir: Path = REPO_ROOT / "docs" / "figures",
    steps: int = 240,
) -> dict:
    cfg = load_config(config_path)
    cfg.viz.headless = True
    cfg.viz.width_px = 720
    cfg.viz.height_px = 520
    run_hash = config_hash(cfg)

    out_dir.mkdir(parents=True, exist_ok=True)
    gif_path = out_dir / "swarm_demo.gif"
    metrics_path = out_dir / "demo_metrics.json"

    arbitrator = ModeArbitrator()
    eng = SwarmEngine(cfg)
    eng.state.target_pos = np.array([120.0, 110.0], dtype=np.float64)
    eng.state.shelter_pos = np.array([40.0, 40.0], dtype=np.float64)
    eng.state.threat_pos = np.array([-1000.0, -1000.0], dtype=np.float64)

    def combined_force(state, neighbors, c):
        arbitrator.update_modes(state, neighbors, c)
        total = np.zeros((state.N, 2), dtype=np.float64)
        mode_fns = (
            (Mode.FLOCK, compute_flock_force),
            (Mode.SEARCH, compute_search_force),
            (Mode.ENCIRCLE, compute_encircle_force),
            (Mode.EVADE, compute_evade_force),
            (Mode.SHELTER, compute_shelter_force),
        )
        for mode_val, fn in mode_fns:
            mask = state.alive & (state.mode == int(mode_val))
            if np.any(mask):
                total += fn(state, neighbors, c, mask=mask)
        return total

    eng.set_force_callback(combined_force)

    renderer = SwarmRenderer(cfg)
    recorder = FrameRecorder(gif_path, fps=20)

    times: list[float] = []
    radii_mean: list[float] = []
    last_metrics: dict[str, float | int] = {}

    for step in range(steps):
        if step == 140:
            eng.state.threat_pos = np.array([125.0, 115.0], dtype=np.float64)
        elif step == 190:
            eng.state.threat_pos = np.array([-1000.0, -1000.0], dtype=np.float64)

        state = eng.step()
        times.append(state.sim_time)
        alive = state.alive
        if state.target_pos is not None and np.any(alive):
            r_mean = float(np.mean(np.linalg.norm(state.pos[alive] - state.target_pos, axis=1)))
        else:
            r_mean = float("nan")
        radii_mean.append(r_mean)

        if step % 3 == 0:
            m = compute_metrics(state, cfg)
            frame = renderer.render(state, m)
            recorder.add_frame(frame)
            last_metrics = m
        elif step == steps - 1:
            last_metrics = compute_metrics(state, cfg)

    recorder.save()
    t_enc = time_to_encircle(times, radii_mean, cfg.behaviors.encircle_radius, tol=8.0, hold_steps=5)

    summary = {
        "seed": cfg.seed,
        "config_hash": run_hash,
        "steps": steps,
        "n_agents": cfg.sim.n_agents,
        "time_to_encircle_s": t_enc,
        "final_metrics": last_metrics,
        "gif_path": str(gif_path.relative_to(REPO_ROOT)),
    }
    metrics_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(f"[demo] seed={cfg.seed} config_hash={run_hash} -> {gif_path}")
    print(json.dumps(summary, indent=2))
    return summary


if __name__ == "__main__":
    run_demo()
