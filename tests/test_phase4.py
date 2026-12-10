from bioswarm.core.config import load_config
from scripts.tune_cmaes import run_cmaes_tuning


def test_closed_loop_cmaes_tuning_improves_in_100pct_of_seeds(tmp_path) -> None:
    seeds = (42, 43, 44, 45, 46)
    successes = 0
    for seed in seeds:
        cfg = load_config()
        cfg.sim.n_agents = 14
        out_yaml = tmp_path / f"tuned_{seed}.yaml"
        rep = run_cmaes_tuning(
            cfg,
            seeds=(seed,),
            steps=120,
            popsize=4,
            max_iters=2,
            out_yaml=out_yaml,
        )
        if rep.tuned_fitness <= rep.baseline_fitness + 1e-9 and out_yaml.exists():
            reloaded = load_config(out_yaml)
            if reloaded.sim.n_agents == 14:
                successes += 1

    assert successes == 5
