import time
import numpy as np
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


def test_scaling_benchmarks() -> None:
    _warmup_numba()

    cases = [
        (50, 50, 5.0),
        (500, 30, 25.0),
        (5000, 10, 250.0),
    ]

    print()
    for n_agents, n_steps, threshold_ms in cases:
        res = run_scaling_benchmark(n_agents, n_steps)
        print(
            f"[Benchmark N={n_agents}] "
            f"{res['ms_per_step']:.3f} ms/step (limit < {threshold_ms:.1f} ms), "
            f"{res['agents_steps_per_sec']:.1f} agents*steps/s"
        )
        assert res["ms_per_step"] < threshold_ms
