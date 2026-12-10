import os

os.environ.setdefault("SDL_VIDEODRIVER", "dummy")

import numpy as np
import pygame
import pytest
from PIL import Image

from bioswarm.behaviors.state_machine import ModeArbitrator, make_behavior_force_callback
from bioswarm.core.config import SimConfig, SimParams, VizConfig, WorldConfig
from bioswarm.core.engine import SwarmEngine
from bioswarm.core.metrics import compute_metrics
from bioswarm.viz.app import SwarmApp
from bioswarm.viz.exporter import FrameRecorder
from bioswarm.viz.renderer import SwarmRenderer


@pytest.fixture(autouse=True)
def _pygame_session():
    pygame.init()
    pygame.font.init()
    yield
    pygame.quit()


def _make_viz_config(
    n_agents: int = 12,
    width_px: int = 400,
    height_px: int = 280,
    fps: int = 30,
    headless: bool = True,
) -> SimConfig:
    return SimConfig(
        seed=42,
        world=WorldConfig(width=100.0, height=100.0, boundary="toroidal"),
        sim=SimParams(n_agents=n_agents, dt=0.05),
        viz=VizConfig(
            width_px=width_px,
            height_px=height_px,
            fps=fps,
            headless=headless,
        ),
    )


class TestSwarmRenderer:
    def test_render_does_not_mutate_sim_state(self):
        cfg = _make_viz_config(n_agents=10)
        arb = ModeArbitrator()
        engine = SwarmEngine(cfg, make_behavior_force_callback(arb))
        renderer = SwarmRenderer(cfg)
        renderer.show_heatmap = True
        renderer.show_trails = True
        renderer.show_vectors = True

        # Advance a couple of steps so pheromone, velocities, and trails are populated
        for _ in range(3):
            engine.step(cfg.sim.dt)
            metrics = compute_metrics(engine.state, cfg)
            renderer.render(engine.state, metrics, surface=None)

        state = engine.state
        pos_before = state.pos.copy()
        vel_before = state.vel.copy()
        acc_before = state.acc.copy()
        mode_before = state.mode.copy()
        alive_before = state.alive.copy()
        pheromone_before = state.pheromone.copy()
        step_before = state.step_count

        metrics = compute_metrics(state, cfg)
        renderer.render(state, metrics, surface=None, return_rgb=True)

        assert np.array_equal(state.pos, pos_before)
        assert np.array_equal(state.vel, vel_before)
        assert np.array_equal(state.acc, acc_before)
        assert np.array_equal(state.mode, mode_before)
        assert np.array_equal(state.alive, alive_before)
        assert np.array_equal(state.pheromone, pheromone_before)
        assert state.step_count == step_before

    def test_render_returns_rgb_frame_and_toggles_work(self):
        cfg = _make_viz_config(n_agents=10, width_px=420, height_px=300)
        arb = ModeArbitrator()
        engine = SwarmEngine(cfg, make_behavior_force_callback(arb))
        renderer = SwarmRenderer(cfg)

        # Run 2 steps so trail buffer has >= 2 points
        for _ in range(2):
            engine.step(cfg.sim.dt)
            metrics = compute_metrics(engine.state, cfg)
            frame = renderer.render(engine.state, metrics, surface=None)

        assert isinstance(frame, np.ndarray)
        assert frame.shape == (cfg.viz.height_px, cfg.viz.width_px, 3)
        assert frame.dtype == np.uint8
        assert np.any(frame > 0)

        for heatmap in (True, False):
            for trails in (True, False):
                for vectors in (True, False):
                    renderer.show_heatmap = heatmap
                    renderer.show_trails = trails
                    renderer.show_vectors = vectors
                    out = renderer.render(
                        engine.state, metrics, surface=None, return_rgb=True
                    )
                    assert out is not None
                    assert out.shape == (cfg.viz.height_px, cfg.viz.width_px, 3)
                    assert out.dtype == np.uint8
                    assert np.any(out > 0)


class TestFrameRecorder:
    def test_exports_valid_multiframe_gif(self, tmp_path):
        out_gif = tmp_path / "out.gif"
        recorder = FrameRecorder(out_gif, fps=15)

        h, w = 48, 64
        for idx in range(4):
            frame = np.zeros((h, w, 3), dtype=np.uint8)
            frame[:, :, idx % 3] = 200
            frame[idx * 4 : idx * 4 + 8, idx * 4 : idx * 4 + 8, :] = 255
            recorder.add_frame(frame)

        assert len(recorder) == 4
        saved_path = recorder.save()
        assert saved_path == out_gif
        assert out_gif.exists()

        with Image.open(out_gif) as img:
            assert img.format == "GIF"
            assert img.size == (w, h)
            assert getattr(img, "is_animated", False) is True
            assert img.n_frames == 4


class TestSwarmAppHeadless:
    def test_headless_run_max_steps_and_gif_export(self, tmp_path):
        out_gif = tmp_path / "sim.gif"
        cfg = _make_viz_config(
            n_agents=10, width_px=360, height_px=240, fps=20, headless=True
        )
        app = SwarmApp(cfg, max_steps=15, record_path=out_gif)
        app.run()

        assert app.engine.state.step_count == 15
        assert out_gif.exists()

        with Image.open(out_gif) as img:
            assert img.format == "GIF"
            assert img.size == (cfg.viz.width_px, cfg.viz.height_px)
            assert getattr(img, "is_animated", False) is True
            assert img.n_frames >= 2
