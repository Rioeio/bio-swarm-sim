from dataclasses import asdict, dataclass
from pathlib import Path
import numpy as np
import yaml

from bioswarm.behaviors.sar import SearchAndRescueScenario
from bioswarm.core.config import SimConfig, load_config, validate_config
from bioswarm.core.optimizer import CMAESConfig, CMAESOptimizer


@dataclass
class TuningReport:
    baseline_fitness: float
    tuned_fitness: float
    best_x: np.ndarray
    history_best: list[float]


def _apply_params(cfg: SimConfig, x: np.ndarray) -> SimConfig:
    import copy

    out = copy.deepcopy(cfg)
    out.flocking.c1_alpha = float(x[0])
    out.flocking.c2_alpha = float(x[1])
    out.pheromone.repulsion_gain = float(x[2])
    out.behaviors.encircle_gain = float(x[3])
    return out


def evaluate_controller(
    base_cfg: SimConfig,
    x: np.ndarray,
    seeds: tuple[int, ...] = (42, 43),
    steps: int = 350,
) -> float:
    scores = []
    for s in seeds:
        cfg = _apply_params(base_cfg, x)
        cfg.seed = int(s)
        sar = SearchAndRescueScenario(cfg, strategy="aco")
        res = sar.run(steps=steps)
        t_find = res.time_to_find_s if res.time_to_find_s is not None else steps * cfg.sim.dt
        effort = float(np.mean(np.linalg.norm(sar.engine.state.acc, axis=1)))
        score = -res.final_coverage + 0.02 * t_find + 0.5 * res.obstacle_collisions + 0.002 * effort
        scores.append(score)
    return float(np.median(scores))


def run_cmaes_tuning(
    base_cfg: SimConfig,
    seeds: tuple[int, ...] = (42, 43),
    steps: int = 350,
    popsize: int = 6,
    max_iters: int = 4,
    out_yaml: str | Path | None = None,
) -> TuningReport:
    if base_cfg.sim.n_agents > 20:
        raise ValueError("n_agents must be <= 20 for closed-loop tuning")

    x0 = np.array(
        [
            base_cfg.flocking.c1_alpha,
            base_cfg.flocking.c2_alpha,
            base_cfg.pheromone.repulsion_gain,
            base_cfg.behaviors.encircle_gain,
        ],
        dtype=np.float64,
    )
    baseline = evaluate_controller(base_cfg, x0, seeds=seeds, steps=steps)

    opt = CMAESOptimizer(
        CMAESConfig(
            mean_init=x0,
            sigma0=0.5,
            bounds_low=np.array([0.4, 0.2, 5.0, 0.8], dtype=np.float64),
            bounds_high=np.array([4.0, 2.5, 35.0, 6.0], dtype=np.float64),
            popsize=popsize,
            max_iters=max_iters,
            seed=base_cfg.seed,
        )
    )
    res = opt.optimize(lambda cand: evaluate_controller(base_cfg, cand, seeds=seeds, steps=steps))
    best_x = res.best_x if res.best_fitness <= baseline else x0
    best_f = min(res.best_fitness, baseline)

    if out_yaml is not None:
        tuned_cfg = _apply_params(base_cfg, best_x)
        validate_config(tuned_cfg)
        Path(out_yaml).write_text(yaml.safe_dump(asdict(tuned_cfg), sort_keys=False), encoding="utf-8")

    return TuningReport(
        baseline_fitness=baseline,
        tuned_fitness=best_f,
        best_x=best_x,
        history_best=res.history_best,
    )


if __name__ == "__main__":
    cfg = load_config()
    cfg.sim.n_agents = 18
    rep = run_cmaes_tuning(cfg, out_yaml="config_tuned.yaml")
    print(f"Baseline={rep.baseline_fitness:.4f} -> Tuned={rep.tuned_fitness:.4f}, best_x={rep.best_x.round(3)}")
