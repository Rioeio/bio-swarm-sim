import time
from typing import Any

import numpy as np
import pytest

from bioswarm.core.config import load_config
from bioswarm.core.engine import SwarmEngine
from bioswarm.core.flocking import compute_olfati_saber_force


def _warmup_numba() -> None:
    cfg = load_config()
    cfg.sim.n_agents = 32
    engine = SwarmEngine(cfg, force_fn=compute_olfati_saber_force)
    for _ in range(5):
        engine.step()


def run_scaling_benchmark(n_agents: int, n_steps: int) -> dict[str, float]:
    cfg = load_config()
    cfg.sim.n_agents = n_agents
    engine = SwarmEngine(cfg, force_fn=compute_olfati_saber_force)

    t0 = time.perf_counter()
    for _ in range(n_steps):
        state = engine.step()
    elapsed = time.perf_counter() - t0

    assert np.all(np.isfinite(state.pos))
    assert np.all(np.isfinite(state.vel))
    speeds = np.linalg.norm(state.vel, axis=1)
    assert np.all(speeds <= cfg.sim.max_speed + 1e-9)

    ms_per_step = (elapsed / n_steps) * 1000.0
    agents_steps_per_sec = (n_agents * n_steps) / elapsed
    return {
        "n_agents": float(n_agents),
        "n_steps": float(n_steps),
        "ms_per_step": ms_per_step,
        "agents_steps_per_sec": agents_steps_per_sec,
    }


@pytest.fixture(scope="module", autouse=True)
def _ensure_numba_warmup() -> None:
    _warmup_numba()


@pytest.mark.parametrize(
    ("n_agents", "n_steps", "threshold_ms"),
    [
        (50, 50, 5.0),
        (500, 30, 25.0),
        (5000, 10, 250.0),
    ],
)
def test_scaling_benchmarks(
    benchmark: Any, n_agents: int, n_steps: int, threshold_ms: float
) -> None:
    res = benchmark(run_scaling_benchmark, n_agents, n_steps)
    assert res["ms_per_step"] < threshold_ms
