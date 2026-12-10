import argparse
import csv
import json
from pathlib import Path
import re
import subprocess
import sys

BUILD_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = BUILD_DIR.parent
if str(BUILD_DIR) not in sys.path:
    sys.path.insert(0, str(BUILD_DIR))


def collect_test_count(build_dir: Path) -> int:
    proc = subprocess.run(
        [sys.executable, "-m", "pytest", "--collect-only", "-q"],
        cwd=build_dir,
        capture_output=True,
        text=True,
        check=True,
    )
    output = proc.stdout + "\n" + proc.stderr
    match = re.search(r"(\d+)\s+tests?\s+collected", output)
    if match:
        return int(match.group(1))
    return sum(1 for line in output.splitlines() if "::" in line)


def _generate_benchmark_json(out_path: Path) -> dict[str, list[dict[str, float | int]]]:
    from tests.test_benchmarks import _warmup_numba, run_scaling_benchmark

    _warmup_numba()
    cases = [(50, 50), (500, 30), (5000, 10)]
    rows: list[dict[str, float | int]] = []
    for n_agents, n_steps in cases:
        res = run_scaling_benchmark(n_agents, n_steps)
        rows.append(
            {
                "n_agents": int(res["n_agents"]),
                "n_steps": int(res["n_steps"]),
                "ms_per_step": float(res["ms_per_step"]),
                "agents_steps_per_sec": float(res["agents_steps_per_sec"]),
            }
        )
    payload = {"cases": rows}
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    return payload


def load_benchmark_rows(
    repo_root: Path,
    run_benchmarks: bool = False,
) -> list[dict[str, float | int]]:
    bench_dir = repo_root / ".benchmarks"
    if not run_benchmarks and bench_dir.exists():
        json_files = sorted(bench_dir.rglob("*.json"), key=lambda p: p.stat().st_mtime, reverse=True)
        for path in json_files:
            data = json.loads(path.read_text(encoding="utf-8"))
            benches = data.get("benchmarks", [])
            if benches:
                rows: list[dict[str, float | int]] = []
                for entry in benches:
                    params = entry.get("params", {})
                    stats = entry.get("stats", {})
                    n_agents = int(params.get("n_agents", 0))
                    n_steps = int(params.get("n_steps", 1))
                    mean_s = float(stats.get("mean", 0.0))
                    ms_per_step = (mean_s / max(n_steps, 1)) * 1000.0
                    throughput = (n_agents * n_steps) / max(mean_s, 1e-12)
                    rows.append(
                        {
                            "n_agents": n_agents,
                            "n_steps": n_steps,
                            "ms_per_step": ms_per_step,
                            "agents_steps_per_sec": throughput,
                        }
                    )
                return rows

    stats_path = repo_root / "docs" / "results" / "benchmark_stats.json"
    if run_benchmarks or not stats_path.exists():
        payload = _generate_benchmark_json(stats_path)
    else:
        payload = json.loads(stats_path.read_text(encoding="utf-8"))
    return payload["cases"]


def render_benchmark_table(rows: list[dict[str, float | int]]) -> str:
    lines = [
        "| Agents ($N$) | Steps | Mean Step Time (ms) | Throughput (agent-steps/s) |",
        "| :---: | :---: | :---: | :---: |",
    ]
    for row in rows:
        n_agents = int(row["n_agents"])
        n_steps = int(row["n_steps"])
        ms_per_step = float(row["ms_per_step"])
        throughput = float(row["agents_steps_per_sec"])
        lines.append(
            f"| {n_agents:,} | {n_steps} | {ms_per_step:.3f} | {throughput:,.0f} |"
        )
    return "\n".join(lines)


def render_vicsek_table(csv_path: Path) -> str:
    lines = [
        "| $N$ | Box $L$ | $\\eta_c$ ($\\Phi = 0.5$) | $\\eta_{\\chi\\text{ peak}}$ | Max $\\chi$ |",
        "| :---: | :---: | :---: | :---: | :---: |",
    ]
    with open(csv_path, "r", encoding="utf-8", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            lines.append(
                f"| {int(row['n_agents'])} | {float(row['box_size']):.2f} | "
                f"{float(row['eta_c_half']):.4f} | {float(row['eta_c_chi_peak']):.3f} | "
                f"{float(row['max_chi']):.3f} |"
            )
    return "\n".join(lines)


def render_figures_table(fig_dir: Path) -> str:
    files = sorted(
        [p for p in fig_dir.iterdir() if p.is_file() and p.suffix.lower() in {".png", ".gif"}],
        key=lambda p: p.name,
    )
    lines = [
        "| Figure Artifact | Format | Size (KB) |",
        "| :--- | :---: | :---: |",
    ]
    for path in files:
        size_kb = path.stat().st_size / 1024.0
        rel = path.relative_to(fig_dir.parent.parent).as_posix()
        lines.append(f"| [`{path.name}`]({rel}) | `{path.suffix.lstrip('.').upper()}` | {size_kb:.1f} |")
    return "\n".join(lines)


def _replace_block(text: str, tag: str, content: str) -> str:
    pattern = re.compile(
        rf"(<!-- BEGIN:{re.escape(tag)} -->)(.*?)(<!-- END:{re.escape(tag)} -->)",
        re.DOTALL,
    )
    return pattern.sub(lambda m: f"{m.group(1)}\n{content}\n{m.group(3)}", text)


def _replace_inline(text: str, tag: str, value: str) -> str:
    pattern = re.compile(
        rf"(<!-- BEGIN:{re.escape(tag)} -->)(.*?)(<!-- END:{re.escape(tag)} -->)",
        re.DOTALL,
    )
    return pattern.sub(lambda m: f"{m.group(1)}{value}{m.group(3)}", text)


def update_readme(repo_root: Path, build_dir: Path, run_benchmarks: bool = False) -> None:
    readme_path = repo_root / "README.md"
    text = readme_path.read_text(encoding="utf-8")

    test_count = collect_test_count(build_dir)
    bench_rows = load_benchmark_rows(repo_root, run_benchmarks=run_benchmarks)
    bench_table = render_benchmark_table(bench_rows)
    figures_table = render_figures_table(repo_root / "docs" / "figures")

    text = _replace_inline(text, "TEST_COUNT", str(test_count))
    text = _replace_block(text, "BENCHMARK_TABLE", bench_table)
    text = _replace_block(text, "FIGURES_TABLE", figures_table)

    vicsek_csv = repo_root / "docs" / "results" / "vicsek_critical.csv"
    if vicsek_csv.exists():
        text = _replace_block(text, "VICSEK_TABLE", render_vicsek_table(vicsek_csv))

    readme_path.write_text(text, encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-benchmarks", action="store_true")
    args = parser.parse_args()
    update_readme(REPO_ROOT, BUILD_DIR, run_benchmarks=args.run_benchmarks)


if __name__ == "__main__":
    main()
