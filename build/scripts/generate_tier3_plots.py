"""Generate Tier 3 differentiator plots: Search-and-Rescue benchmark & CMA-ES optimization."""

from __future__ import annotations

from pathlib import Path
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

BUILD_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = BUILD_DIR.parent
if str(BUILD_DIR) not in sys.path:
    sys.path.insert(0, str(BUILD_DIR))

from behaviors.sar import SearchAndRescueScenario, default_sar_obstacles
from core.config import load_config
from core.optimizer import CMAESConfig, CMAESOptimizer

FIG_DIR = REPO_ROOT / "docs" / "figures"


def plot_sar_benchmark(out_path: Path) -> None:
    """Compare Swarm SAR (ACO + obstacle avoidance + encirclement) vs Random Walk vs Lawnmower."""
    strategies = [
        ("aco", "ACO Swarm SAR (Multi-Flavor + Hungarian)"),
        ("lawnmower", "Lawnmower Sweep Baseline"),
        ("random_walk", "Random Walk Baseline"),
    ]
    results = {}
    for key, _ in strategies:
        cfg = load_config(BUILD_DIR / "config.yaml")
        cfg.seed = 42
        cfg.sim.n_agents = 20
        results[key] = SearchAndRescueScenario(cfg, strategy=key).run(steps=750)

    fig, axes = plt.subplots(1, 2, figsize=(10.6, 4.3), dpi=160)

    # Panel 1: Coverage over time + discovery markers
    for key, label in strategies:
        res = results[key]
        axes[0].plot(res.coverage_times, res.coverage_curve, linewidth=2.0, label=label)
        if res.time_to_find_s is not None:
            idx = int(np.argmin(np.abs(np.array(res.coverage_times) - res.time_to_find_s)))
            axes[0].scatter(
                [res.time_to_find_s],
                [res.coverage_curve[idx]],
                s=65,
                zorder=5,
                marker="*",
                label=f"{key.upper()} target found ({res.time_to_find_s:.2f}s)",
            )

    axes[0].set_title("Search-and-Rescue Coverage & Target Discovery")
    axes[0].set_xlabel("Time (s)")
    axes[0].set_ylabel("Explored Area Fraction")
    axes[0].grid(True, alpha=0.3)
    axes[0].legend(fontsize=7.5)

    # Panel 2: Final agent positions around hidden target & obstacles for ACO SAR
    cfg_aco = load_config(BUILD_DIR / "config.yaml")
    cfg_aco.seed = 42
    cfg_aco.sim.n_agents = 20
    scen = SearchAndRescueScenario(cfg_aco, strategy="aco")
    scen.run(steps=750)
    obs = default_sar_obstacles()
    for cx, cy, rad in obs:
        circ = plt.Circle((cx, cy), rad, color="dimgray", alpha=0.45)
        axes[1].add_patch(circ)
    tgt = scen.hidden_target
    axes[1].scatter([tgt[0]], [tgt[1]], marker="*", s=160, color="crimson", label="Hidden Target", zorder=6)
    ring = plt.Circle((tgt[0], tgt[1]), cfg_aco.behaviors.encircle_radius, fill=False, linestyle="--", color="crimson", alpha=0.6)
    axes[1].add_patch(ring)
    alive_pos = scen.engine.state.pos[scen.engine.state.alive]
    axes[1].scatter(alive_pos[:, 0], alive_pos[:, 1], s=32, color="royalblue", label="Swarm Agents (N=20)", zorder=5)
    axes[1].set_xlim(0, 200)
    axes[1].set_ylim(0, 200)
    axes[1].set_aspect("equal")
    axes[1].set_title("SAR Final State: Obstacles & Target Ring")
    axes[1].set_xlabel("X (m)")
    axes[1].set_ylabel("Y (m)")
    axes[1].grid(True, alpha=0.25)
    axes[1].legend(fontsize=8, loc="upper left")

    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


def plot_cmaes_optimization(out_path: Path) -> None:
    """Tune [repulsion_gain, deposit_rate, encircle_gain] via normalized CMA-ES."""
    base_cfg = load_config(BUILD_DIR / "config.yaml")
    low = np.array([5.0, 0.5, 0.8])
    high = np.array([120.0, 8.0, 6.0])
    hand_real = np.array([
        base_cfg.pheromone.repulsion_gain,
        base_cfg.pheromone.deposit_rate,
        base_cfg.behaviors.encircle_gain,
    ])
    hand_u = (hand_real - low) / (high - low)

    def decode(u: np.ndarray) -> np.ndarray:
        return low + np.clip(u, 0.0, 1.0) * (high - low)

    def evaluate(u: np.ndarray) -> float:
        rep, dep, enc = decode(u)
        cfg = load_config(BUILD_DIR / "config.yaml")
        cfg.seed = 42
        cfg.sim.n_agents = 16
        cfg.pheromone.repulsion_gain = float(rep)
        cfg.pheromone.deposit_rate = float(dep)
        cfg.behaviors.encircle_gain = float(enc)
        res = SearchAndRescueScenario(cfg, strategy="aco").run(steps=400)
        t_find = res.time_to_find_s if res.time_to_find_s is not None else 15.0
        # Minimize discovery time + negative coverage + obstacle collisions
        return -25.0 * res.final_coverage + 0.5 * t_find + 2.0 * res.obstacle_collisions

    hand_fit = evaluate(hand_u)
    opt = CMAESOptimizer(
        CMAESConfig(
            mean_init=hand_u,
            sigma0=0.25,
            bounds_low=np.zeros(3),
            bounds_high=np.ones(3),
            popsize=10,
            max_iters=14,
            seed=7,
        )
    )
    res_opt = opt.optimize(evaluate)
    best_real = decode(res_opt.best_x)

    # Compare trajectories of hand-designed vs CMA-ES tuned
    cfg_h = load_config(BUILD_DIR / "config.yaml")
    cfg_h.seed = 42
    cfg_h.sim.n_agents = 16
    sar_hand = SearchAndRescueScenario(cfg_h, strategy="aco").run(steps=450)

    cfg_l = load_config(BUILD_DIR / "config.yaml")
    cfg_l.seed = 42
    cfg_l.sim.n_agents = 16
    cfg_l.pheromone.repulsion_gain = float(best_real[0])
    cfg_l.pheromone.deposit_rate = float(best_real[1])
    cfg_l.behaviors.encircle_gain = float(best_real[2])
    sar_learned = SearchAndRescueScenario(cfg_l, strategy="aco").run(steps=450)

    fig, axes = plt.subplots(1, 2, figsize=(10.5, 4.1), dpi=160)
    gens = np.arange(1, len(res_opt.history_best) + 1)
    axes[0].plot(gens, res_opt.history_best, marker="o", linewidth=2.0, label="CMA-ES Best Loss")
    axes[0].plot(gens, res_opt.history_mean, linestyle="--", linewidth=1.6, label="CMA-ES Gen Mean")
    axes[0].axhline(hand_fit, color="crimson", linestyle=":", linewidth=1.6, label=f"Hand-Designed Baseline ({hand_fit:.2f})")
    axes[0].set_title("CMA-ES Controller Parameter Optimization")
    axes[0].set_xlabel("Generation")
    axes[0].set_ylabel("SAR Objective Loss (lower is better)")
    axes[0].grid(True, alpha=0.3)
    axes[0].legend(fontsize=8)

    axes[1].plot(sar_hand.coverage_times, sar_hand.coverage_curve, linewidth=2.0, label="Hand-Designed Controller")
    axes[1].plot(
        sar_learned.coverage_times,
        sar_learned.coverage_curve,
        linewidth=2.0,
        label=f"CMA-ES Tuned (rep={best_real[0]:.1f}, dep={best_real[1]:.1f})",
    )
    axes[1].set_title("Learned vs. Hand-Designed SAR Coverage")
    axes[1].set_xlabel("Time (s)")
    axes[1].set_ylabel("Explored Area Fraction")
    axes[1].grid(True, alpha=0.3)
    axes[1].legend(fontsize=8)

    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


def main() -> None:
    FIG_DIR.mkdir(parents=True, exist_ok=True)
    print("[tier3-plots] Generating SAR benchmark...")
    plot_sar_benchmark(FIG_DIR / "sar_benchmark.png")
    print("[tier3-plots] Generating CMA-ES optimization comparison...")
    plot_cmaes_optimization(FIG_DIR / "cmaes_optimization.png")
    print(f"[tier3-plots] Saved Tier 3 plots to {FIG_DIR}")


if __name__ == "__main__":
    main()
