from pathlib import Path
import sys

BUILD_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = BUILD_DIR.parent
if str(BUILD_DIR) not in sys.path:
    sys.path.insert(0, str(BUILD_DIR))

from models.vicsek import sweep_vicsek_critical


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
