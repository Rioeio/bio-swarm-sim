import argparse
import os
from pathlib import Path
import numpy as np
import pygame
from behaviors.state_machine import ModeArbitrator, make_behavior_force_callback
from core.config import SimConfig, load_config
from core.engine import SwarmEngine
from core.metrics import compute_metrics
from core.state import Mode
from viz.exporter import FrameRecorder
from viz.renderer import SwarmRenderer

_KEY_TO_MODE = {
    pygame.K_1: Mode.FLOCK,
    pygame.K_2: Mode.SEARCH,
    pygame.K_3: Mode.ENCIRCLE,
    pygame.K_4: Mode.EVADE,
    pygame.K_5: Mode.SHELTER,
}


class SwarmApp:
    def __init__(
        self,
        cfg: SimConfig,
        max_steps: int | None = None,
        record_path: str | Path | None = None,
    ) -> None:
        self.cfg = cfg
        self.max_steps = max_steps
        self.headless = bool(cfg.viz.headless)
        rec = record_path if record_path is not None else cfg.viz.record_path
        self.record_path = str(rec) if rec else ""

        self.arbitrator = ModeArbitrator()
        self.force_fn = make_behavior_force_callback(self.arbitrator)
        self.engine = SwarmEngine(cfg, self.force_fn)
        self.renderer = SwarmRenderer(cfg)
        self.recorder = (
            FrameRecorder(self.record_path, fps=min(30, cfg.viz.fps))
            if self.record_path
            else None
        )

        self.paused = False
        self.forced_mode: Mode | None = None
        self._running = False
        self._rng = np.random.default_rng(cfg.seed + 1)

    def _reset(self) -> None:
        self.arbitrator.force_mode(self.forced_mode)
        self.engine = SwarmEngine(self.cfg, self.force_fn)
        self.renderer.reset()

    def _kill_ten_percent(self) -> None:
        alive_idx = np.flatnonzero(self.engine.state.alive)
        if alive_idx.size == 0:
            return
        n_kill = max(1, int(np.ceil(0.10 * alive_idx.size)))
        chosen = self._rng.choice(alive_idx, size=min(n_kill, alive_idx.size), replace=False)
        self.engine.state.alive[chosen] = False
        self.engine.state.vel[chosen] = 0.0
        self.engine.state.acc[chosen] = 0.0

    def _handle_event(self, event: pygame.event.Event) -> None:
        if event.type == pygame.QUIT:
            self._running = False
            return

        if event.type == pygame.KEYDOWN:
            if event.key == pygame.K_ESCAPE:
                self._running = False
            elif event.key == pygame.K_SPACE:
                self.paused = not self.paused
            elif event.key == pygame.K_r:
                self._reset()
            elif event.key == pygame.K_0:
                self.forced_mode = None
                self.arbitrator.force_mode(None)
            elif event.key in _KEY_TO_MODE:
                self.forced_mode = _KEY_TO_MODE[event.key]
                self.arbitrator.force_mode(self.forced_mode)
            elif event.key == pygame.K_h:
                self.renderer.show_heatmap = not self.renderer.show_heatmap
            elif event.key == pygame.K_t:
                self.renderer.show_trails = not self.renderer.show_trails
            elif event.key == pygame.K_v:
                self.renderer.show_vectors = not self.renderer.show_vectors
            elif event.key == pygame.K_k:
                self._kill_ten_percent()
            return

        if event.type == pygame.MOUSEBUTTONDOWN:
            world_pt = self.renderer.screen_to_world(*event.pos)
            if world_pt is None:
                return
            if event.button == 1:
                if pygame.key.get_mods() & pygame.KMOD_SHIFT:
                    self.engine.state.threat_pos = world_pt
                else:
                    self.engine.state.target_pos = world_pt
            elif event.button == 3:
                self.engine.state.shelter_pos = world_pt

    def run(self) -> None:
        if self.headless:
            os.environ.setdefault("SDL_VIDEODRIVER", "dummy")

        pygame.init()
        pygame.font.init()

        screen: pygame.Surface | None = None
        if not self.headless:
            screen = pygame.display.set_mode(
                (self.cfg.viz.width_px, self.cfg.viz.height_px)
            )
            pygame.display.set_caption("Bio-Swarm Simulator")

        clock = pygame.time.Clock()
        self._running = True
        dt = self.cfg.sim.dt
        render_dt = 1.0 / max(1, self.cfg.viz.fps)
        accumulator = 0.0
        steps_done = 0

        try:
            while self._running:
                if not self.headless:
                    for event in pygame.event.get():
                        self._handle_event(event)
                    frame_elapsed = min(clock.tick(self.cfg.viz.fps) / 1000.0, 0.1)
                else:
                    frame_elapsed = render_dt

                if not self.paused:
                    accumulator += frame_elapsed
                    while accumulator >= dt:
                        if self.max_steps is not None and steps_done >= self.max_steps:
                            self._running = False
                            break
                        self.engine.step(dt)
                        steps_done += 1
                        accumulator -= dt

                if not self._running and self.max_steps is not None and steps_done >= self.max_steps:
                    metrics = compute_metrics(self.engine.state, self.cfg)
                    frame = self.renderer.render(
                        self.engine.state,
                        metrics,
                        surface=screen,
                        paused=self.paused,
                        forced_mode=self.forced_mode,
                        return_rgb=self.recorder is not None,
                    )
                    if self.recorder is not None and frame is not None:
                        self.recorder.add_frame(frame)
                    break

                metrics = compute_metrics(self.engine.state, self.cfg)
                frame = self.renderer.render(
                    self.engine.state,
                    metrics,
                    surface=screen,
                    paused=self.paused,
                    forced_mode=self.forced_mode,
                    return_rgb=self.recorder is not None,
                )
                if self.recorder is not None and frame is not None:
                    self.recorder.add_frame(frame)

                if screen is not None:
                    pygame.display.flip()

            if self.recorder is not None and len(self.recorder) > 0:
                self.recorder.save()
        finally:
            pygame.quit()


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="Bio-Swarm Simulation Visualizer")
    parser.add_argument("--config", type=str, default="config.yaml", help="Path to YAML config")
    parser.add_argument("--headless", action="store_true", help="Run without opening a window")
    parser.add_argument("--steps", type=int, default=None, help="Maximum simulation steps")
    parser.add_argument("--record", type=str, default=None, help="Output .gif or .mp4 path")
    args = parser.parse_args(argv)

    cfg = load_config(args.config)
    if args.headless:
        cfg.viz.headless = True
    if args.record is not None:
        cfg.viz.record_path = args.record

    app = SwarmApp(cfg, max_steps=args.steps, record_path=args.record)
    app.run()


if __name__ == "__main__":
    main()
