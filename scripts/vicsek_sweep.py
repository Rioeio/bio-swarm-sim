from pathlib import Path

from bioswarm.models.vicsek import sweep_vicsek_critical

REPO_ROOT = Path(__file__).resolve().parents[1]


def main() -> None:
    out_path = REPO_ROOT / "docs" / "results" / "vicsek_critical.csv"
    rows = sweep_vicsek_critical(out_path=out_path)
    for row in rows:
        print(
            f"N={int(row['n_agents']):>3d} L={row['box_size']:>6.2f} "
            f"eta_c_half={row['eta_c_half']:.4f} eta_c_chi_peak={row['eta_c_chi_peak']:.4f} "
            f"max_chi={row['max_chi']:.4f}"
        )


if __name__ == "__main__":
    main()
