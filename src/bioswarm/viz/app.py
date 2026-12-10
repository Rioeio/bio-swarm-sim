import argparse
import os
from pathlib import Path
import numpy as np
import pygame
from bioswarm.behaviors.state_machine import ModeArbitrator, make_behavior_force_callback
from bioswarm.core.config import DEFAULT_CONFIG_PATH, SimConfig, load_config
from bioswarm.core.engine import SwarmEngine
from bioswarm.core.metrics import compute_metrics
from bioswarm.core.sensing import SensingConfig
from bioswarm.core.state import Mode
from bioswarm.viz.exporter import FrameRecorder
from bioswarm.viz.renderer import SwarmRenderer
from bioswarm.viz.replay import TrajectoryRecorder, TrajectoryReplay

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
        sensing_cfg: SensingConfig | None = None,
        save_replay: str | Path | None = None,
        replay_path: str | Path | None = None,
    ) -> None:
        self.cfg = cfg
        self.max_steps = max_steps
        self.headless = bool(cfg.viz.headless)
        rec = record_path if record_path is not None else cfg.viz.record_path
        self.record_path = str(rec) if rec else ""
        self.save_replay_path = str(save_replay) if save_replay else ""
        self.replay = TrajectoryReplay(replay_path) if replay_path else None
        self.traj_recorder = TrajectoryRecorder() if self.save_replay_path else None

        self.arbitrator = ModeArbitrator()
        self.force_fn = make_behavior_force_callback(self.arbitrator)
        self.sensing_cfg = sensing_cfg
        self.engine = SwarmEngine(cfg, self.force_fn, sensing_cfg=sensing_cfg)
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
            elif event.key == pygame.K_f:
                self.renderer.show_fov = not self.renderer.show_fov
            elif event.key == pygame.K_e:
                self.renderer.show_edges = not self.renderer.show_edges
            elif event.key == pygame.K_w:
                self.renderer.show_wind = not self.renderer.show_wind
            elif event.key == pygame.K_z:
                self.renderer.show_altitude = not self.renderer.show_altitude
            elif event.key == pygame.K_LEFTBRACKET:
                self.cfg.neighbors.r_interact = max(self.cfg.neighbors.r_desired, self.cfg.neighbors.r_interact - 2.0)
            elif event.key == pygame.K_RIGHTBRACKET:
                self.cfg.neighbors.r_interact = min(80.0, self.cfg.neighbors.r_interact + 2.0)
            elif event.key == pygame.K_COMMA and self.engine.sensing_model is not None:
                self.engine.sensing_model.cfg.dropout_prob = max(0.0, self.engine.sensing_model.cfg.dropout_prob - 0.05)
            elif event.key == pygame.K_PERIOD and self.engine.sensing_model is not None:
                self.engine.sensing_model.cfg.dropout_prob = min(0.9, self.engine.sensing_model.cfg.dropout_prob + 0.05)
            elif event.key == pygame.K_LEFT and self.replay is not None:
                self.replay.apply_frame(self.engine.state, self.replay.cursor - 1)
            elif event.key == pygame.K_RIGHT and self.replay is not None:
                self.replay.apply_frame(self.engine.state, self.replay.cursor + 1)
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
                        if self.replay is not None:
                            if self.replay.cursor >= self.replay.n_frames - 1:
                                self._running = False
                                break
                            self.replay.apply_frame(self.engine.state, self.replay.cursor + 1)
                        else:
                            self.engine.step(dt)
                            if self.traj_recorder is not None:
                                self.traj_recorder.record(self.engine.state)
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

            if self.traj_recorder is not None and self.save_replay_path:
                self.traj_recorder.save(self.save_replay_path)
            if self.recorder is not None and len(self.recorder) > 0:
                self.recorder.save()
        finally:
            pygame.quit()


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="Bio-Swarm Simulation Visualizer")
    parser.add_argument("--config", type=str, default=str(DEFAULT_CONFIG_PATH), help="Path to YAML config")
    parser.add_argument("--headless", action="store_true", help="Run without opening a window")
    parser.add_argument("--steps", type=int, default=None, help="Maximum simulation steps")
    parser.add_argument("--record", type=str, default=None, help="Output .gif or .mp4 path")
    parser.add_argument("--save-replay", type=str, default=None, help="Output .npz trajectory path")
    parser.add_argument("--replay", type=str, default=None, help="Input .npz trajectory path")
    args = parser.parse_args(argv)

    cfg = load_config(args.config)
    if args.headless:
        cfg.viz.headless = True
    if args.record is not None:
        cfg.viz.record_path = args.record

    app = SwarmApp(
        cfg,
        max_steps=args.steps,
        record_path=args.record,
        save_replay=args.save_replay,
        replay_path=args.replay,
    )
    app.run()


if __name__ == "__main__":
    main()
