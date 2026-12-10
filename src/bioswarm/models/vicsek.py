import csv
from pathlib import Path
import numpy as np
from bioswarm.core.metrics import polarization
from bioswarm.core.neighbors import build_neighbor_index


def run_vicsek(
    n_agents: int,
    world_size: float,
    r_interact: float,
    speed: float,
    noise_amp: float,
    steps: int,
    seed: int,
    tail_steps: int = 30,
) -> float:
    rng = np.random.default_rng(seed)
    pos = rng.uniform(0.0, world_size, size=(n_agents, 2))
    theta = rng.uniform(-np.pi, np.pi, size=n_agents)
    alive = np.ones(n_agents, dtype=bool)
    dt = 1.0

    phi_tail: list[float] = []
    tail_start = max(0, steps - tail_steps)
    for step in range(steps):
        nb = build_neighbor_index(
            pos,
            alive,
            r_interact,
            (world_size, world_size),
            boundary="toroidal",
            method="kdtree",
        )
        src, dst, _, _ = nb.query_pairs(r_interact)

        cos_sum = np.cos(theta).copy()
        sin_sum = np.sin(theta).copy()
        if src.size > 0:
            np.add.at(cos_sum, src, np.cos(theta[dst]))
            np.add.at(sin_sum, src, np.sin(theta[dst]))

        avg_theta = np.arctan2(sin_sum, cos_sum)
        noise = rng.uniform(-noise_amp * np.pi, noise_amp * np.pi, size=n_agents)
        theta = avg_theta + noise

        vel = np.column_stack((np.cos(theta) * speed, np.sin(theta) * speed))
        pos = (pos + vel * dt) % world_size

        if step >= tail_start:
            phi_tail.append(polarization(vel, alive))

    return float(np.mean(phi_tail))


def estimate_critical_noise(
    n_agents: int,
    density: float = 0.0625,
    r_interact: float = 8.0,
    speed: float = 0.8,
    etas: np.ndarray | None = None,
    steps: int = 200,
    seeds: tuple[int, ...] = (42, 43, 44, 45, 46),
    phi_threshold: float = 0.5,
) -> dict[str, float]:
    eta_grid = np.linspace(0.05, 0.95, 19) if etas is None else np.asarray(etas, dtype=np.float64)
    box = float(np.sqrt(n_agents / density))

    phis: list[float] = []
    chis: list[float] = []
    for eta in eta_grid:
        vals = [
            run_vicsek(
                n_agents=n_agents,
                world_size=box,
                r_interact=r_interact,
                speed=speed,
                noise_amp=float(eta),
                steps=steps,
                seed=seed,
            )
            for seed in seeds
        ]
        phis.append(float(np.mean(vals)))
        chis.append(float(n_agents * np.var(vals)))

    eta_c_half = float("nan")
    for k in range(len(eta_grid) - 1):
        if phis[k] >= phi_threshold >= phis[k + 1]:
            denom = phis[k + 1] - phis[k]
            frac = 0.0 if abs(denom) < 1e-12 else (phi_threshold - phis[k]) / denom
            eta_c_half = float(eta_grid[k] + frac * (eta_grid[k + 1] - eta_grid[k]))
            break

    peak_idx = int(np.argmax(chis))
    return {
        "n_agents": float(n_agents),
        "box_size": box,
        "density": density,
        "eta_c_half": eta_c_half,
        "eta_c_chi_peak": float(eta_grid[peak_idx]),
        "max_chi": float(chis[peak_idx]),
        "phi_low_noise": float(phis[0]),
        "phi_high_noise": float(phis[-1]),
    }


def sweep_vicsek_critical(
    out_path: Path | None = None,
    sizes: tuple[int, ...] = (50, 100, 250, 500),
    density: float = 0.0625,
    r_interact: float = 8.0,
    speed: float = 0.8,
    steps: int = 200,
    seeds: tuple[int, ...] = (42, 43, 44, 45, 46),
) -> list[dict[str, float]]:
    rows = [
        estimate_critical_noise(
            n_agents=n,
            density=density,
            r_interact=r_interact,
            speed=speed,
            steps=steps,
            seeds=seeds,
        )
        for n in sizes
    ]
    if out_path is not None:
        out_path.parent.mkdir(parents=True, exist_ok=True)
        fieldnames = [
            "n_agents",
            "box_size",
            "density",
            "eta_c_half",
            "eta_c_chi_peak",
            "max_chi",
            "phi_low_noise",
            "phi_high_noise",
        ]
        with open(out_path, "w", encoding="utf-8", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()
            for row in rows:
                formatted = {
                    "n_agents": int(row["n_agents"]),
                    "box_size": f"{row['box_size']:.4f}",
                    "density": f"{row['density']:.6f}",
                    "eta_c_half": f"{row['eta_c_half']:.6f}",
                    "eta_c_chi_peak": f"{row['eta_c_chi_peak']:.6f}",
                    "max_chi": f"{row['max_chi']:.6f}",
                    "phi_low_noise": f"{row['phi_low_noise']:.6f}",
                    "phi_high_noise": f"{row['phi_high_noise']:.6f}",
                }
                writer.writerow(formatted)
    return rows
