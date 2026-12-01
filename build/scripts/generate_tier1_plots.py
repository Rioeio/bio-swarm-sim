"""Generate Tier 1 scientific reproduction & failure-injection plots for README."""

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

from behaviors.forces import compute_encircle_force, compute_flock_force
from core.config import FlockingConfig, NeighborsConfig, SimConfig, SimParams, WorldConfig
from core.engine import SwarmEngine
from core.metrics import (
    algebraic_connectivity,
    lattice_energy,
    minimum_separation,
    polarization,
)
from tests.test_reproduction import _run_couzin_phase, _run_vicsek

FIG_DIR = REPO_ROOT / "docs" / "figures"


def plot_vicsek_finite_size(out_path: Path) -> None:
    """Vicsek order parameter vs noise across N={50, 100, 250, 500} at fixed density."""
    rho = 0.0625  # 100 / 40^2
    sizes = [50, 100, 250, 500]
    etas = np.linspace(0.05, 0.95, 10)

    fig, ax = plt.subplots(figsize=(7.2, 4.4), dpi=160)
    for n in sizes:
        box = float(np.sqrt(n / rho))
        phis = [
            _run_vicsek(
                n_agents=n,
                world_size=box,
                r_interact=8.0,
                speed=0.8,
                noise_amp=float(eta),
                steps=160,
                seed=42 + n,
            )
            for eta in etas
        ]
        ax.plot(etas, phis, marker="o", linewidth=2.0, markersize=4.5, label=f"N = {n} (L = {box:.1f})")

    ax.set_title("Vicsek Model: Order Parameter vs. Noise (Finite-Size Study)")
    ax.set_xlabel(r"Angular Noise Amplitude $\eta$ (fraction of $2\pi$)")
    ax.set_ylabel(r"Polarization Order Parameter $\Phi$")
    ax.set_ylim(-0.02, 1.05)
    ax.grid(True, alpha=0.3)
    ax.legend(frameon=True)
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


def plot_couzin_phases(out_path: Path) -> None:
    """Couzin phase diagram sweeping r_ori and r_att widths."""
    r_oris = [1.5, 3.0, 5.0, 8.0, 12.0, 16.0]
    r_atts = [10.0, 14.0, 18.0, 22.0, 26.0]

    phi_grid = np.zeros((len(r_atts), len(r_oris)), dtype=np.float64)
    m_grid = np.zeros((len(r_atts), len(r_oris)), dtype=np.float64)

    for i, r_att in enumerate(r_atts):
        for j, r_ori in enumerate(r_oris):
            phi, m = _run_couzin_phase(
                n_agents=45,
                r_rep=1.5,
                r_ori=r_ori,
                r_att=max(r_att, r_ori + 1.0),
                speed=3.0,
                turn_rate=1.2 if r_ori <= 4.0 else 3.0,
                noise_std=0.05,
                steps=160,
                seed=200 + i * 10 + j,
                init_vortex=(r_ori <= 5.0),
            )
            phi_grid[i, j] = phi
            m_grid[i, j] = m

    fig, axes = plt.subplots(1, 2, figsize=(10.5, 4.2), dpi=160, sharey=True)
    im0 = axes[0].imshow(phi_grid, origin="lower", aspect="auto", vmin=0.0, vmax=1.0, cmap="viridis")
    axes[0].set_title(r"Polarization $\Phi$ (Parallel / Dynamic Parallel)")
    axes[0].set_xticks(range(len(r_oris)), [str(x) for x in r_oris])
    axes[0].set_yticks(range(len(r_atts)), [str(y) for y in r_atts])
    axes[0].set_xlabel(r"Orientation Zone $r_{\mathrm{ori}}$")
    axes[0].set_ylabel(r"Attraction Zone $r_{\mathrm{att}}$")
    fig.colorbar(im0, ax=axes[0], fraction=0.046, pad=0.04)

    im1 = axes[1].imshow(m_grid, origin="lower", aspect="auto", vmin=0.0, vmax=1.0, cmap="magma")
    axes[1].set_title(r"Angular Momentum $M$ (Torus / Milling)")
    axes[1].set_xticks(range(len(r_oris)), [str(x) for x in r_oris])
    axes[1].set_xlabel(r"Orientation Zone $r_{\mathrm{ori}}$")
    fig.colorbar(im1, ax=axes[1], fraction=0.046, pad=0.04)

    fig.suptitle("Couzin Zone-Width Phase Sweep (Swarm / Torus / Parallel)", y=1.02)
    fig.tight_layout()
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


def plot_olfati_saber_convergence(out_path: Path) -> None:
    """Olfati-Saber lattice convergence vs fragmentation under poor gain/cutoff."""
    def run_case(r_interact: float, c1_alpha: float, c2_alpha: float, seed: int):
        n = 30
        cfg = SimConfig(
            seed=seed,
            world=WorldConfig(width=200.0, height=200.0, boundary="walled"),
            sim=SimParams(dt=0.02, n_agents=n, max_speed=12.0, max_accel=25.0, damping=0.4, r_collision=1.5),
            neighbors=NeighborsConfig(r_interact=r_interact, r_desired=12.0, method="kdtree"),
            flocking=FlockingConfig(c1_alpha=c1_alpha, c2_alpha=c2_alpha),
        )
        eng = SwarmEngine(cfg, force_fn=compute_flock_force)
        rng = np.random.default_rng(seed)
        cols = 6
        gx, gy = np.meshgrid(np.arange(cols) * 11.0, np.arange((n + cols - 1) // cols) * 11.0)
        grid_pos = np.column_stack((gx.ravel(), gy.ravel()))[:n]
        eng.state.pos[:] = np.array([70.0, 70.0]) + grid_pos + rng.uniform(-2.0, 2.0, size=(n, 2))
        eng.state.vel[:] = rng.uniform(-2.0, 2.0, size=(n, 2))

        t_hist, e_hist, l2_hist = [], [], []
        for _ in range(400):
            s = eng.step()
            t_hist.append(s.sim_time)
            e_hist.append(lattice_energy(s.pos, s.alive, 12.0, 18.0, (200.0, 200.0), "walled"))
            l2_hist.append(algebraic_connectivity(s.pos, s.alive, 18.0, (200.0, 200.0), "walled"))
        return np.array(t_hist), np.array(e_hist), np.array(l2_hist)

    t_good, e_good, l2_good = run_case(r_interact=18.0, c1_alpha=1.5, c2_alpha=0.8, seed=7)
    t_frag, e_frag, l2_frag = run_case(r_interact=13.0, c1_alpha=0.1, c2_alpha=0.02, seed=7)

    fig, axes = plt.subplots(1, 2, figsize=(10.2, 4.0), dpi=160)
    axes[0].plot(t_good, e_good, label="Tuned (r_interact=18, c1=1.5)", linewidth=2.0)
    axes[0].plot(t_frag, e_frag, label="Fragmented (r_interact=13, c1=0.1)", linewidth=2.0, linestyle="--")
    axes[0].set_title(r"$\alpha$-Lattice Energy $E(t)$")
    axes[0].set_xlabel("Time (s)")
    axes[0].set_ylabel("Mean Squared Spacing Error")
    axes[0].grid(True, alpha=0.3)
    axes[0].legend()

    axes[1].plot(t_good, l2_good, label="Tuned (cohesive)", linewidth=2.0)
    axes[1].plot(t_frag, l2_frag, label="Fragmented (disconnected)", linewidth=2.0, linestyle="--")
    axes[1].set_title(r"Algebraic Connectivity $\lambda_2(t)$")
    axes[1].set_xlabel("Time (s)")
    axes[1].set_ylabel(r"Fiedler Value $\lambda_2$")
    axes[1].grid(True, alpha=0.3)
    axes[1].legend()

    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


def plot_failure_injection(out_path: Path) -> None:
    """Mid-run kill of 10%, 30%, 50% agents: polarization, lambda_2, min sep, encircle error."""
    kill_fracs = [0.10, 0.30, 0.50]
    fig, axes = plt.subplots(2, 2, figsize=(10.5, 7.2), dpi=160)

    for kf in kill_fracs:
        n_agents = 30
        cfg = SimConfig(
            seed=303,
            world=WorldConfig(width=200.0, height=200.0, boundary="toroidal"),
            sim=SimParams(dt=0.02, n_agents=n_agents, max_speed=12.0, max_accel=25.0, damping=0.4, r_collision=1.5),
            neighbors=NeighborsConfig(r_interact=18.0, r_desired=12.0, method="kdtree"),
            flocking=FlockingConfig(c1_alpha=1.5, c2_alpha=0.8),
        )
        eng = SwarmEngine(cfg, force_fn=compute_flock_force)
        rng = np.random.default_rng(303)
        cols = 6
        gx, gy = np.meshgrid(np.arange(cols) * 11.0, np.arange((n_agents + cols - 1) // cols) * 11.0)
        grid_pos = np.column_stack((gx.ravel(), gy.ravel()))[:n_agents]
        eng.state.pos[:] = np.array([70.0, 70.0]) + grid_pos + rng.uniform(-1.0, 1.0, size=(n_agents, 2))
        eng.state.vel[:] = np.array([3.5, 0.5]) + rng.normal(0.0, 0.3, size=(n_agents, 2))

        t_arr, phi_arr, l2_arr, sep_arr = [], [], [], []
        kill_step = 150
        for step in range(380):
            if step == kill_step:
                k = int(round(n_agents * kf))
                idx = rng.choice(n_agents, size=k, replace=False)
                eng.state.alive[idx] = False
                eng.state.vel[idx] = 0.0
            s = eng.step()
            t_arr.append(s.sim_time)
            phi_arr.append(polarization(s.vel, s.alive))
            l2_arr.append(algebraic_connectivity(s.pos, s.alive, 18.0, (200.0, 200.0), "toroidal"))
            sep_arr.append(minimum_separation(s.pos, s.alive, (200.0, 200.0), "toroidal"))

        label = f"{int(kf * 100)}% agent loss"
        axes[0, 0].plot(t_arr, phi_arr, linewidth=1.8, label=label)
        axes[0, 1].plot(t_arr, l2_arr, linewidth=1.8, label=label)
        axes[1, 0].plot(t_arr, sep_arr, linewidth=1.8, label=label)

        # Encirclement recovery run
        cfg_e = SimConfig(
            seed=404,
            world=WorldConfig(width=200.0, height=200.0, boundary="walled"),
            sim=SimParams(dt=0.02, n_agents=30, max_speed=12.0, max_accel=30.0, damping=0.25, r_collision=1.5),
            neighbors=NeighborsConfig(r_interact=20.0, r_desired=12.0, method="kdtree"),
        )
        eng_e = SwarmEngine(cfg_e, force_fn=compute_encircle_force)
        eng_e.state.target_pos = np.array([100.0, 100.0], dtype=np.float64)
        rng_e = np.random.default_rng(404)
        ang = np.linspace(0.0, 2.0 * np.pi, 30, endpoint=False)
        eng_e.state.pos[:, 0] = 100.0 + 38.0 * np.cos(ang) + rng_e.normal(0.0, 1.5, size=30)
        eng_e.state.pos[:, 1] = 100.0 + 38.0 * np.sin(ang) + rng_e.normal(0.0, 1.5, size=30)
        eng_e.state.vel[:] = 0.0

        te_arr, err_arr = [], []
        for step in range(380):
            if step == kill_step:
                k = int(round(30 * kf))
                idx = rng_e.choice(30, size=k, replace=False)
                eng_e.state.alive[idx] = False
                eng_e.state.vel[idx] = 0.0
            s = eng_e.step()
            te_arr.append(s.sim_time)
            rad = np.linalg.norm(s.pos[s.alive] - eng_e.state.target_pos, axis=1)
            err_arr.append(float(np.mean(np.abs(rad - cfg_e.behaviors.encircle_radius))))
        axes[1, 1].plot(te_arr, err_arr, linewidth=1.8, label=label)

    loss_t = 150 * 0.02
    titles = [
        (axes[0, 0], r"Flocking Polarization $\Phi(t)$", r"$\Phi$"),
        (axes[0, 1], r"Algebraic Connectivity $\lambda_2(t)$", r"$\lambda_2$"),
        (axes[1, 0], "Minimum Separation Distance (m)", "Min Separation (m)"),
        (axes[1, 1], "Encirclement Mean Radial Error (m)", "|r - R_enc| (m)"),
    ]
    for ax, title, ylabel in titles:
        ax.axvline(loss_t, color="crimson", linestyle=":", linewidth=1.4, label="Kill injected" if ax is axes[0, 0] else None)
        ax.set_title(title)
        ax.set_xlabel("Time (s)")
        ax.set_ylabel(ylabel)
        ax.grid(True, alpha=0.3)
        ax.legend(fontsize=8)

    fig.suptitle("Failure-Injection Study: 10%, 30%, and 50% Mid-Run Agent Loss", y=1.01)
    fig.tight_layout()
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


def main() -> None:
    FIG_DIR.mkdir(parents=True, exist_ok=True)
    print("[plots] Generating Vicsek finite-size study...")
    plot_vicsek_finite_size(FIG_DIR / "vicsek_finite_size.png")
    print("[plots] Generating Couzin phase sweep...")
    plot_couzin_phases(FIG_DIR / "couzin_phases.png")
    print("[plots] Generating Olfati-Saber convergence/fragmentation...")
    plot_olfati_saber_convergence(FIG_DIR / "olfati_saber_convergence.png")
    print("[plots] Generating failure-injection study...")
    plot_failure_injection(FIG_DIR / "failure_injection.png")
    print(f"[plots] Saved all Tier 1 plots to {FIG_DIR}")


if __name__ == "__main__":
    main()
