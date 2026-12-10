import numpy as np
import pygame

from bioswarm.core.config import load_config
from bioswarm.core.sensing import SensingConfig
from bioswarm.viz.app import SwarmApp
from bioswarm.viz.replay import TrajectoryReplay


def test_trajectory_record_and_replay_scrubbing_max_20(tmp_path):
    cfg = load_config()
    cfg.sim.n_agents = 12
    cfg.viz.headless = True
    replay_file = tmp_path / "traj.npz"

    app_rec = SwarmApp(cfg, max_steps=15, save_replay=replay_file, sensing_cfg=SensingConfig(dropout_prob=0.1))
    app_rec.run()
    assert replay_file.exists()

    rep = TrajectoryReplay(replay_file)
    assert rep.n_frames == 15
    pos_last = app_rec.engine.state.pos.copy()

    app_play = SwarmApp(cfg, max_steps=14, replay_path=replay_file)
    rep.apply_frame(app_play.engine.state, 14)
    assert np.allclose(app_play.engine.state.pos, pos_last)

    # Test live parameter adjustment hotkeys
    pygame.init()
    app_rec._handle_event(pygame.event.Event(pygame.KEYDOWN, key=pygame.K_RIGHTBRACKET))
    assert cfg.neighbors.r_interact == 20.0
    app_rec._handle_event(pygame.event.Event(pygame.KEYDOWN, key=pygame.K_PERIOD))
    assert np.isclose(app_rec.engine.sensing_model.cfg.dropout_prob, 0.15)
    pygame.quit()
