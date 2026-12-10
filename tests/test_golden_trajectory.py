from pathlib import Path
import numpy as np

from bioswarm.core.config import config_hash, load_config
from bioswarm.core.engine import SwarmEngine
from bioswarm.core.flocking import compute_olfati_saber_force

GOLDEN_PATH = Path(__file__).resolve().parent / "fixtures" / "golden_seed42_200steps.npz"


def test_golden_trajectory_seed42_200_steps() -> None:
    assert GOLDEN_PATH.exists(), "Run scripts/generate_golden_trajectory.py to create fixture"
    expected = np.load(GOLDEN_PATH)

    cfg = load_config()
    cfg.seed = 42
    engine = SwarmEngine(cfg, force_fn=compute_olfati_saber_force)
    for _ in range(200):
        engine.step()

    assert engine.state.step_count == 200
    assert config_hash(cfg) == str(expected["config_hash"])
    np.testing.assert_allclose(engine.state.pos, expected["pos"], rtol=0.0, atol=1e-9)
