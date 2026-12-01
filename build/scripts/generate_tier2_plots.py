"""Generate Tier 2 technical-depth plots (sensing comparison, 3D wind, stigmergy, N=10k scaling)."""

from __future__ import annotations

import math
from pathlib import Path
import sys
import time

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

BUILD_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = BUILD_DIR.parent
if str(BUILD_DIR) not in sys.path:
    sys.path.insert(0, str(BUILD_DIR))

from behaviors.baselines import LawnmowerController, RandomWalkController
from behaviors.forces import compute_search_force
from core.config import FlockingConfig, NeighborsConfig, SimConfig, SimParams, WorldConfig
from core.dynamics3d import QuadrotorConfig, QuadrotorSwarm3D, WindField
from core.engine import SwarmEngine
from core.metrics import coverage_fraction, polarization
from core.neighbors import build_neighbor_index
from core.sensing import SensingConfig, SensingModel, compute_sensed_flocking_force

FIG_DIR = REPO_ROOT / "docs" / "figures"


def plot_sensing_comparison(out_path: Path) -> None:
    """Compare ideal metric vs topological k=7 vs noisy/FOV-limited/delayed sensing."""
    configs = [
        ("Ideal Metric (r=18m, 360°)", SensingConfig(topology_mode="metric", r_sense=18.0)),
        ("Topological k=7 (360°)", SensingConfig(topology_mode="topological", k_topo=7, r_sense=40.0)),
        (
            "Impaired Metric (240° FOV, noise, 10% drop, 2-step lag)",
            SensingConfig(
                topology_mode="metric",
                r_sense=18.0,
                fov_rad=math.radians(240.0),
                pos_noise_std=0.25,
                vel_noise_std=0.2,
                dropout_prob=0.10,
                comm_delay_steps=2,
            ),
        ),
        (
            "Impaired Topological k=7 (240° FOV, noise, 10% drop, 2-step lag)",
            SensingConfig(
                topology_mode="topological",
                k_topo=7,
                r_sense=40.0,
                fov_rad=math.radians(240.0),
                pos_noise_std=0.25,
                vel_noise_std=0.2,
                dropout_prob=0.10,
                comm_delay_steps=2,
            ),
        ),
    ]

    fig, ax = plt.subplots(figsize=(8.2, 4.4), dpi=160)
    for label, scfg in configs:
        sim_cfg = SimConfig(
            seed=19,
            world=WorldConfig(width=180.0, height=180.0, boundary="toroidal"),
            sim=SimParams(dt=0.02, n_agents=35, max_speed=12.0, max_accel=25.0, damping=0.35),
            neighbors=NeighborsConfig(r_interact=18.0, r_desired=12.0),
            flocking=FlockingConfig(c1_alpha=1.5, c2_alpha=0.8),
        )
        sm = SensingModel(scfg, seed=19)
        eng = SwarmEngine(sim_cfg)
        rng = np.random.default_rng(19)
        eng.state.pos[:] = np.array([90.0, 90.0]) + rng.uniform(-22.0, 22.0, size=(35, 2))
        eng.state.vel[:] = np.array([3.0, 0.5]) + rng.normal(0.0, 1.2, size=(35, 2))

        def force_fn(state, _nb, c, _sm=sm):
            edges = _sm.observe_neighbors(state, c)
            return compute_sensed_flocking_force(state, edges, c)

        eng.set_force_callback(force_fn)
        t_arr, phi_arr = [], []
        for _ in range(320):
            s = eng.step()
            t_arr.append(s.sim_time)
            phi_arr.append(polarization(s.vel, s.alive))
        ax.plot(t_arr, phi_arr, linewidth=1.9, label=label)

    ax.set_title("Honest Sensing Comparison: Metric vs. Topological k=7 Under Impairments")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel(r"Polarization $\Phi(t)$")
    ax.set_ylim(-0.02, 1.05)
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


def plot_neighbor_scaling(out_path: Path) -> None:
    """Benchmark KD-tree vs Numba Spatial Hash at N=100, 1k, 10k."""
    rho = 0.004
    rng = np.random.default_rng(123)
    ns = [100, 500, 1000, 2500, 5000, 10000]

    # JIT warmup
    p_warm = rng.uniform(0.0, 100.0, size=(100, 2))
    a_warm = np.ones(100, dtype=bool)
    build_neighbor_index(p_warm, a_warm, 18.0, (100.0, 100.0), "toroidal", "hash").query_pairs(18.0)

    kd_ms, hash_ms = [], []
    for n in ns:
        box = math.sqrt(n / rho)
        pos = rng.uniform(0.0, box, size=(n, 2))
        alive = np.ones(n, dtype=bool)
        reps = 10 if n <= 1000 else 5

        t0 = time.perf_counter()
        for _ in range(reps):
            build_neighbor_index(pos, alive, 18.0, (box, box), "toroidal", "kdtree").query_pairs(18.0)
        kd_ms.append(((time.perf_counter() - t0) / reps) * 1000.0)

        t0 = time.perf_counter()
        for _ in range(reps):
            build_neighbor_index(pos, alive, 18.0, (box, box), "toroidal", "hash").query_pairs(18.0)
        hash_ms.append(((time.perf_counter() - t0) / reps) * 1000.0)

    fig, ax = plt.subplots(figsize=(7.4, 4.3), dpi=160)
    ax.loglog(ns, kd_ms, marker="o", linewidth=2.0, label="SciPy cKDTree (toroidal)")
    ax.loglog(ns, hash_ms, marker="s", linewidth=2.0, label="Numba Spatial Hash (toroidal)")
    ax.set_title(r"Neighbor Index + Query Scaling ($N = 100 \to 10{,}000$, fixed $\rho$)")
    ax.set_xlabel("Number of Agents (N)")
    ax.set_ylabel("Build + Query Time (ms / step)")
    ax.grid(True, which="both", alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


def plot_stigmergy_and_quadrotor(out_path: Path) -> None:
    """Compare ACO vs Random Walk vs Lawnmower coverage & 3D quadrotor tilt under gusts."""
    fig, axes = plt.subplots(1, 2, figsize=(10.5, 4.2), dpi=160)

    # Panel 1: Coverage strategies
    for name, make_fn in [
        ("ACO Pheromone Search", lambda: compute_search_force),
        ("Random Walk", lambda: RandomWalkController(16, seed=77, cruise_speed=7.0)),
        ("Lawnmower Sweep", lambda: LawnmowerController(16, 200.0, 200.0, n_passes=4, cruise_speed=7.0)),
    ]:
        cfg = SimConfig(
            seed=77,
            world=WorldConfig(width=200.0, height=200.0, boundary="walled"),
            sim=SimParams(dt=0.02, n_agents=16, max_speed=10.0, max_accel=25.0, damping=0.2),
        )
        eng = SwarmEngine(cfg, force_fn=make_fn())
        rng = np.random.default_rng(77)
        eng.state.pos[:] = np.array([100.0, 100.0]) + rng.uniform(-15.0, 15.0, size=(16, 2))
        t_arr, cov_arr = [], []
        for _ in range(450):
            s = eng.step()
            t_arr.append(s.sim_time)
            cov_arr.append(coverage_fraction(s.visited))
        axes[0].plot(t_arr, cov_arr, linewidth=2.0, label=name)

    axes[0].set_title("Coverage Fraction: ACO vs. Baselines (N=16)")
    axes[0].set_xlabel("Time (s)")
    axes[0].set_ylabel("World Coverage Fraction")
    axes[0].grid(True, alpha=0.3)
    axes[0].legend(fontsize=8)

    # Panel 2: 3D Quadrotor max tilt & mean speed under turbulent wind
    qcfg = QuadrotorConfig(seed=5, n_agents=25, wind=WindField(steady=(3.5, 1.0, 0.0), gust_amp=2.5))
    qsim = QuadrotorSwarm3D(qcfg)
    qt, mean_tilt, max_tilt = [], [], []
    for _ in range(300):
        qsim.step()
        qt.append(qsim.sim_time)
        tilts_deg = np.degrees(qsim.tilt_angles_rad())
        mean_tilt.append(float(np.mean(tilts_deg)))
        max_tilt.append(float(np.max(tilts_deg)))

    axes[1].plot(qt, mean_tilt, linewidth=2.0, label="Mean Tilt Angle")
    axes[1].plot(qt, max_tilt, linewidth=1.8, linestyle="--", label="Max Tilt Angle")
    axes[1].axhline(math.degrees(qcfg.max_tilt_rad), color="crimson", linestyle=":", linewidth=1.5, label="Tilt Saturation Limit (30°)")
    axes[1].set_title("3D Quadrotor Swarm Under Wind Gusts")
    axes[1].set_xlabel("Time (s)")
    axes[1].set_ylabel("Tilt Angle (deg)")
    axes[1].grid(True, alpha=0.3)
    axes[1].legend(fontsize=8)

    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


def main() -> None:
    FIG_DIR.mkdir(parents=True, exist_ok=True)
    print("[tier2-plots] Generating sensing comparison...")
    plot_sensing_comparison(FIG_DIR / "sensing_comparison.png")
    print("[tier2-plots] Generating neighbor scaling (N=100..10k)...")
    plot_neighbor_scaling(FIG_DIR / "neighbor_scaling.png")
    print("[tier2-plots] Generating stigmergy & 3D quadrotor plots...")
    plot_stigmergy_and_quadrotor(FIG_DIR / "stigmergy_quadrotor.png")
    print(f"[tier2-plots] Saved Tier 2 plots to {FIG_DIR}")


if __name__ == "__main__":
    main()
