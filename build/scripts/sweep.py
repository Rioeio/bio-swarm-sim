"""Parallel parameter sweep runner exporting CSV, Parquet, and phase diagrams."""

from __future__ import annotations

from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

BUILD_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = BUILD_DIR.parent
if str(BUILD_DIR) not in sys.path:
    sys.path.insert(0, str(BUILD_DIR))

from behaviors.forces import compute_flock_force
from behaviors.sar import SearchAndRescueScenario
from core.config import config_hash, load_config
from core.engine import SwarmEngine
from core.metrics import compute_metrics


def _eval_sweep_point(args: tuple[float, float, int, int]) -> dict[str, float | int | str | None]:
    r_interact, c1_alpha, seed, steps = args
    cfg = load_config(BUILD_DIR / "config.yaml")
    cfg.seed = seed
    cfg.sim.n_agents = 24
    cfg.neighbors.r_interact = float(r_interact)
    cfg.flocking.c1_alpha = float(c1_alpha)
    chash = config_hash(cfg)

    eng = SwarmEngine(cfg, force_fn=compute_flock_force)
    rng = np.random.default_rng(seed)
    eng.state.pos[:] = np.array([100.0, 100.0]) + rng.uniform(-22.0, 22.0, size=(24, 2))
    for _ in range(steps):
        eng.step()
    m = compute_metrics(eng.state, cfg)

    sar = SearchAndRescueScenario(cfg, strategy="aco").run(steps=steps)
    return {
        "seed": seed,
        "config_hash": chash,
        "r_interact": float(r_interact),
        "c1_alpha": float(c1_alpha),
        "polarization": float(m["polarization"]),
        "algebraic_connectivity": float(m["algebraic_connectivity"]),
        "min_separation": float(m["min_separation"]),
        "collision_count": int(m["collision_count"]),
        "sar_coverage": float(sar.final_coverage),
        "sar_time_to_find_s": sar.time_to_find_s,
    }


def run_parallel_sweep(
    r_values: list[float] | None = None,
    c1_values: list[float] | None = None,
    steps: int = 200,
    max_workers: int | None = None,
) -> pd.DataFrame:
    r_vals = r_values or [12.0, 16.0, 20.0, 24.0, 28.0]
    c1_vals = c1_values or [0.4, 0.8, 1.5, 2.5, 3.5]
    tasks = [
        (r, c1, 42 + i * 10 + j, steps)
        for i, r in enumerate(r_vals)
        for j, c1 in enumerate(c1_vals)
    ]

    with ProcessPoolExecutor(max_workers=max_workers) as pool:
        rows = list(pool.map(_eval_sweep_point, tasks))

    df = pd.DataFrame(rows)
    res_dir = REPO_ROOT / "docs" / "results"
    fig_dir = REPO_ROOT / "docs" / "figures"
    res_dir.mkdir(parents=True, exist_ok=True)
    fig_dir.mkdir(parents=True, exist_ok=True)

    csv_path = res_dir / "sweep_results.csv"
    pq_path = res_dir / "sweep_results.parquet"
    df.to_csv(csv_path, index=False)
    df.to_parquet(pq_path, index=False)
    plot_phase_diagram(df, fig_dir / "sweep_phase_diagram.png")
    print(f"[sweep] Saved {len(df)} runs to {csv_path} and {pq_path}")
    return df


def plot_phase_diagram(df: pd.DataFrame, out_path: Path) -> None:
    piv_lam = df.pivot(index="r_interact", columns="c1_alpha", values="algebraic_connectivity")
    piv_cov = df.pivot(index="r_interact", columns="c1_alpha", values="sar_coverage")

    fig, axes = plt.subplots(1, 2, figsize=(10.5, 4.2), dpi=160, sharey=True)
    im0 = axes[0].imshow(piv_lam.values, origin="lower", aspect="auto", cmap="viridis")
    axes[0].set_title(r"Algebraic Connectivity $\lambda_2$")
    axes[0].set_xticks(range(len(piv_lam.columns)), [f"{v:.1f}" for v in piv_lam.columns])
    axes[0].set_yticks(range(len(piv_lam.index)), [f"{v:.0f}" for v in piv_lam.index])
    axes[0].set_xlabel(r"Flocking Gain $c_1^\alpha$")
    axes[0].set_ylabel(r"Interaction Radius $r_{\mathrm{interact}}$ (m)")
    fig.colorbar(im0, ax=axes[0], fraction=0.046, pad=0.04)

    im1 = axes[1].imshow(piv_cov.values, origin="lower", aspect="auto", cmap="plasma")
    axes[1].set_title("SAR Area Coverage Fraction")
    axes[1].set_xticks(range(len(piv_cov.columns)), [f"{v:.1f}" for v in piv_cov.columns])
    axes[1].set_xlabel(r"Flocking Gain $c_1^\alpha$")
    fig.colorbar(im1, ax=axes[1], fraction=0.046, pad=0.04)

    fig.suptitle("Parallel Parameter Sweep: Connectivity & SAR Coverage Phase Diagram", y=1.02)
    fig.tight_layout()
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


if __name__ == "__main__":
    run_parallel_sweep()
