from core.config import load_config
from scripts.tune_cmaes import run_cmaes_tuning


def test_closed_loop_cmaes_tuning_max_20_agents(tmp_path):
    cfg = load_config("config.yaml")
    cfg.sim.n_agents = 14
    out_yaml = tmp_path / "tuned.yaml"
    rep = run_cmaes_tuning(
        cfg,
        seeds=(42,),
        steps=120,
        popsize=4,
        max_iters=2,
        out_yaml=out_yaml,
    )
    assert rep.tuned_fitness <= rep.baseline_fitness + 1e-9
    assert out_yaml.exists()
    reloaded = load_config(out_yaml)
    assert reloaded.sim.n_agents == 14
