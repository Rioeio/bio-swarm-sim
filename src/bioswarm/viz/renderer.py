from collections import deque
import math
import numpy as np
import pygame
from bioswarm.core.config import SimConfig
from bioswarm.core.state import Mode, SimState

_BG_COLOR = (13, 17, 23)
_WORLD_BG = (18, 24, 34)
_BORDER_COLOR = (52, 63, 78)
_HUD_BG = (20, 26, 36)
_TEXT_COLOR = (226, 232, 240)
_MUTED_COLOR = (148, 163, 184)
_GRID_COLOR = (30, 41, 59)

_MODE_COLORS = {
    Mode.FLOCK: (56, 189, 248),
    Mode.SEARCH: (250, 204, 21),
    Mode.ENCIRCLE: (74, 222, 128),
    Mode.EVADE: (248, 113, 113),
    Mode.SHELTER: (192, 132, 252),
}

_MODE_LABELS = {
    Mode.FLOCK: "FLOCK",
    Mode.SEARCH: "SEARCH",
    Mode.ENCIRCLE: "ENCIRCLE",
    Mode.EVADE: "EVADE",
    Mode.SHELTER: "SHELTER",
}


class SwarmRenderer:
    def __init__(
        self,
        cfg: SimConfig,
        trail_length: int = 24,
        history_length: int = 160,
    ) -> None:
        self.cfg = cfg
        self.width_px = int(cfg.viz.width_px)
        self.height_px = int(cfg.viz.height_px)
        self.trail_length = max(2, int(trail_length))
        self.history_length = max(10, int(history_length))

        self.show_heatmap = True
        self.show_trails = True
        self.show_vectors = False
        self.show_fov = False
        self.show_edges = False
        self.show_wind = False
        self.show_altitude = False

        hud_w = max(240, min(320, int(self.width_px * 0.30)))
        self.world_rect = pygame.Rect(0, 0, self.width_px - hud_w, self.height_px)
        self.hud_rect = pygame.Rect(self.width_px - hud_w, 0, hud_w, self.height_px)

        pad = 16
        avail_w = max(1, self.world_rect.w - 2 * pad)
        avail_h = max(1, self.world_rect.h - 2 * pad)
        self._scale = min(avail_w / cfg.world.width, avail_h / cfg.world.height)
        view_w = cfg.world.width * self._scale
        view_h = cfg.world.height * self._scale
        self._origin_x = self.world_rect.x + 0.5 * (self.world_rect.w - view_w)
        self._origin_y = self.world_rect.y + 0.5 * (self.world_rect.h - view_h)
        self.viewport_rect = pygame.Rect(
            int(round(self._origin_x)),
            int(round(self._origin_y)),
            max(1, int(round(view_w))),
            max(1, int(round(view_h))),
        )

        self._trails: deque[np.ndarray] = deque(maxlen=self.trail_length)
        self._last_step = -1
        self._history: dict[str, deque[float]] = {
            "polarization": deque(maxlen=self.history_length),
            "algebraic_connectivity": deque(maxlen=self.history_length),
            "coverage_fraction": deque(maxlen=self.history_length),
        }

        self._offscreen: pygame.Surface | None = None
        self._font_sm: pygame.font.Font | None = None
        self._font_md: pygame.font.Font | None = None

    def reset(self) -> None:
        self._trails.clear()
        self._last_step = -1
        for buf in self._history.values():
            buf.clear()

    def _ensure_fonts(self) -> tuple[pygame.font.Font, pygame.font.Font]:
        if not pygame.font.get_init():
            pygame.font.init()
        if self._font_sm is None:
            self._font_sm = pygame.font.Font(None, 18)
        if self._font_md is None:
            self._font_md = pygame.font.Font(None, 22)
        return self._font_sm, self._font_md

    def world_to_screen(self, pos: np.ndarray) -> np.ndarray:
        sx = self._origin_x + pos[..., 0] * self._scale
        sy = self._origin_y + (self.cfg.world.height - pos[..., 1]) * self._scale
        return np.stack((sx, sy), axis=-1)

    def screen_to_world(self, px: float, py: float) -> np.ndarray | None:
        if not self.viewport_rect.collidepoint(int(px), int(py)):
            return None
        wx = (px - self._origin_x) / self._scale
        wy = self.cfg.world.height - (py - self._origin_y) / self._scale
        wx = float(np.clip(wx, 0.0, self.cfg.world.width))
        wy = float(np.clip(wy, 0.0, self.cfg.world.height))
        return np.array([wx, wy], dtype=np.float64)

    def _record_state(self, state: SimState, metrics: dict) -> None:
        if state.step_count != self._last_step:
            self._trails.append(state.pos.copy())
            self._last_step = state.step_count
            for key, buf in self._history.items():
                buf.append(float(metrics.get(key, 0.0)))

    def _draw_heatmap(self, surf: pygame.Surface, state: SimState) -> None:
        grid = state.pheromone
        if grid.size == 0:
            return
        max_val = float(np.max(grid))
        if max_val <= 1e-9:
            return

        norm = np.clip(grid / max_val, 0.0, 1.0)
        # Flip vertically so grid row 0 (y=0) maps to the bottom of the viewport
        norm = np.flipud(norm)
        rgb = np.zeros((grid.shape[0], grid.shape[1], 3), dtype=np.uint8)
        rgb[..., 0] = (norm * 20).astype(np.uint8)
        rgb[..., 1] = (norm * 145).astype(np.uint8)
        rgb[..., 2] = (norm * 220).astype(np.uint8)

        heat_surf = pygame.surfarray.make_surface(np.transpose(rgb, (1, 0, 2)))
        scaled = pygame.transform.smoothscale(
            heat_surf, (self.viewport_rect.w, self.viewport_rect.h)
        )
        scaled.set_alpha(135)
        surf.blit(scaled, self.viewport_rect.topleft)

    def _draw_markers(self, surf: pygame.Surface, state: SimState) -> None:
        for obs in state.obstacles:
            center = self.world_to_screen(obs[:2])
            r_px = max(2, int(round(obs[2] * self._scale)))
            pygame.draw.circle(
                surf,
                (71, 85, 105),
                (int(round(center[0])), int(round(center[1]))),
                r_px,
            )

        target_px = self.world_to_screen(state.target_pos)
        tx, ty = int(round(target_px[0])), int(round(target_px[1]))
        enc_r = max(4, int(round(self.cfg.behaviors.encircle_radius * self._scale)))
        det_r = max(4, int(round(self.cfg.behaviors.target_detect_radius * self._scale)))
        pygame.draw.circle(surf, (34, 90, 62), (tx, ty), det_r, 1)
        pygame.draw.circle(surf, (74, 222, 128), (tx, ty), enc_r, 1)
        pygame.draw.circle(surf, (74, 222, 128), (tx, ty), 6)
        pygame.draw.circle(surf, (220, 252, 231), (tx, ty), 2)

        threat_px = self.world_to_screen(state.threat_pos)
        hx, hy = int(round(threat_px[0])), int(round(threat_px[1]))
        evade_r = max(4, int(round(self.cfg.behaviors.evade_radius * self._scale)))
        tdet_r = max(4, int(round(self.cfg.behaviors.threat_detect_radius * self._scale)))
        pygame.draw.circle(surf, (110, 42, 42), (hx, hy), tdet_r, 1)
        pygame.draw.circle(surf, (248, 113, 113), (hx, hy), evade_r, 1)
        pygame.draw.polygon(
            surf,
            (248, 113, 113),
            [(hx, hy - 7), (hx + 7, hy), (hx, hy + 7), (hx - 7, hy)],
        )

        shelter_px = self.world_to_screen(state.shelter_pos)
        sx, sy = int(round(shelter_px[0])), int(round(shelter_px[1]))
        sh_r = max(4, int(round(self.cfg.behaviors.shelter_radius * self._scale)))
        pygame.draw.circle(surf, (192, 132, 252), (sx, sy), sh_r, 1)
        pygame.draw.rect(surf, (192, 132, 252), pygame.Rect(sx - 5, sy - 5, 10, 10), 2)

    def _draw_trails(self, surf: pygame.Surface, state: SimState) -> None:
        if len(self._trails) < 2:
            return
        pts_list = list(self._trails)
        toroidal = self.cfg.world.boundary == "toroidal"
        half_w = 0.5 * self.cfg.world.width
        half_h = 0.5 * self.cfg.world.height
        alive_idx = np.flatnonzero(state.alive)

        for t_idx in range(len(pts_list) - 1):
            p0 = pts_list[t_idx]
            p1 = pts_list[t_idx + 1]
            s0 = self.world_to_screen(p0)
            s1 = self.world_to_screen(p1)
            fade = (t_idx + 1) / len(pts_list)
            for i in alive_idx:
                if toroidal and (
                    abs(p1[i, 0] - p0[i, 0]) > half_w
                    or abs(p1[i, 1] - p0[i, 1]) > half_h
                ):
                    continue
                base = _MODE_COLORS.get(Mode(int(state.mode[i])), (180, 180, 180))
                col = tuple(int(c * (0.25 + 0.55 * fade)) for c in base)
                pygame.draw.line(
                    surf,
                    col,
                    (int(round(s0[i, 0])), int(round(s0[i, 1]))),
                    (int(round(s1[i, 0])), int(round(s1[i, 1]))),
                    1,
                )

    def _draw_edges(self, surf: pygame.Surface, state: SimState, edges: object) -> None:
        src = getattr(edges, "src", None)
        dst = getattr(edges, "dst", None)
        if src is None or dst is None or src.size == 0:
            return
        screen_pos = self.world_to_screen(state.pos)
        for s_i, d_i in zip(src, dst):
            if not (state.alive[s_i] and state.alive[d_i]):
                continue
            p0 = screen_pos[s_i]
            p1 = screen_pos[d_i]
            if abs(p0[0] - p1[0]) > 0.5 * self.viewport_rect.w or abs(p0[1] - p1[1]) > 0.5 * self.viewport_rect.h:
                continue
            pygame.draw.line(
                surf,
                (51, 65, 85),
                (int(round(p0[0])), int(round(p0[1]))),
                (int(round(p1[0])), int(round(p1[1]))),
                1,
            )

    def _draw_wind(self, surf: pygame.Surface, state: SimState) -> None:
        if state.wind_vec is None or state.wind_vec.shape[0] == 0:
            return
        mean_w = np.mean(state.wind_vec[:, :2], axis=0)
        mag = float(np.hypot(mean_w[0], mean_w[1]))
        if mag < 1e-6:
            return
        cx = self.viewport_rect.x + 36
        cy = self.viewport_rect.y + 36
        scale = 6.0
        ex = cx + mean_w[0] * scale
        ey = cy - mean_w[1] * scale
        pygame.draw.circle(surf, (56, 189, 248), (cx, cy), 18, 1)
        pygame.draw.line(surf, (125, 211, 252), (cx, cy), (int(round(ex)), int(round(ey))), 2)

    def _draw_agents(
        self,
        surf: pygame.Surface,
        state: SimState,
        fov_rad: float | None = None,
        r_sense: float | None = None,
    ) -> None:
        alive_idx = np.flatnonzero(state.alive)
        if alive_idx.size == 0:
            return
        screen_pos = self.world_to_screen(state.pos)
        alt = state.altitude

        for i in alive_idx:
            x, y = float(screen_pos[i, 0]), float(screen_pos[i, 1])
            vx, vy = float(state.vel[i, 0]), float(state.vel[i, 1])
            color = _MODE_COLORS.get(Mode(int(state.mode[i])), (200, 200, 200))
            if self.show_altitude and alt is not None:
                z_norm = float(np.clip(alt[i] / 80.0, 0.2, 1.0))
                size_mul = 0.7 + 0.7 * z_norm
                color = tuple(min(255, int(c * (0.65 + 0.35 * z_norm))) for c in color)
            else:
                size_mul = 1.0

            speed = math.hypot(vx, vy)
            if speed > 1e-6:
                ux, uy = vx / speed, -vy / speed
            else:
                ux, uy = 1.0, 0.0
            px, py = -uy, ux

            if self.show_fov and fov_rad is not None and fov_rad < 2.0 * math.pi - 1e-6:
                heading = math.atan2(-vy, vx) if speed > 1e-6 else 0.0
                r_px = int(round((r_sense or self.cfg.neighbors.r_interact) * self._scale))
                a1 = heading - 0.5 * fov_rad
                a2 = heading + 0.5 * fov_rad
                p1 = (int(round(x + r_px * math.cos(a1))), int(round(y + r_px * math.sin(a1))))
                p2 = (int(round(x + r_px * math.cos(a2))), int(round(y + r_px * math.sin(a2))))
                pygame.draw.line(surf, (71, 85, 105), (int(round(x)), int(round(y))), p1, 1)
                pygame.draw.line(surf, (71, 85, 105), (int(round(x)), int(round(y))), p2, 1)

            tip = (x + ux * 6.5 * size_mul, y + uy * 6.5 * size_mul)
            left = (x - ux * 4.5 * size_mul + px * 3.5 * size_mul, y - uy * 4.5 * size_mul + py * 3.5 * size_mul)
            right = (x - ux * 4.5 * size_mul - px * 3.5 * size_mul, y - uy * 4.5 * size_mul - py * 3.5 * size_mul)
            pygame.draw.polygon(surf, color, [tip, left, right])

            if self.show_vectors and speed > 1e-6:
                vec_scale = 0.9 * self._scale
                end = (x + vx * vec_scale * 0.25, y - vy * vec_scale * 0.25)
                pygame.draw.line(surf, (226, 232, 240), (x, y), end, 1)

    def _draw_sparkline(
        self,
        surf: pygame.Surface,
        rect: pygame.Rect,
        values: deque[float],
        color: tuple[int, int, int],
        label: str,
        fixed_max: float | None = None,
    ) -> None:
        font_sm, _ = self._ensure_fonts()
        pygame.draw.rect(surf, (15, 20, 28), rect)
        pygame.draw.rect(surf, _BORDER_COLOR, rect, 1)

        latest = values[-1] if values else 0.0
        txt = font_sm.render(f"{label}: {latest:.3f}", True, _TEXT_COLOR)
        surf.blit(txt, (rect.x + 6, rect.y + 4))

        if len(values) < 2:
            return
        vals = list(values)
        vmax = fixed_max if fixed_max is not None else max(max(vals), 1e-6)
        plot_x = rect.x + 6
        plot_y = rect.y + 22
        plot_w = max(1, rect.w - 12)
        plot_h = max(1, rect.h - 28)

        pts = []
        n = len(vals)
        for idx, v in enumerate(vals):
            frac_x = idx / max(1, n - 1)
            frac_y = max(0.0, min(1.0, v / vmax))
            px = plot_x + frac_x * plot_w
            py = plot_y + (1.0 - frac_y) * plot_h
            pts.append((px, py))
        pygame.draw.lines(surf, color, False, pts, 2)

    def _draw_hud(
        self,
        surf: pygame.Surface,
        state: SimState,
        metrics: dict,
        paused: bool,
        forced_mode: Mode | None,
    ) -> None:
        font_sm, font_md = self._ensure_fonts()
        pygame.draw.rect(surf, _HUD_BG, self.hud_rect)
        pygame.draw.line(
            surf, _BORDER_COLOR, (self.hud_rect.x, 0), (self.hud_rect.x, self.hud_rect.h), 2
        )

        x0 = self.hud_rect.x + 14
        w = self.hud_rect.w - 28
        y = 14

        status = "PAUSED" if paused else "RUNNING"
        mode_tag = "AUTO" if forced_mode is None else _MODE_LABELS[forced_mode]
        header = font_md.render(f"BIO-SWARM  [{status}]", True, _TEXT_COLOR)
        surf.blit(header, (x0, y))
        y += 22

        alive_count = int(np.count_nonzero(state.alive))
        meta = font_sm.render(
            f"Step {state.step_count}  t={state.sim_time:.2f}s  Alive {alive_count}/{state.N}",
            True,
            _MUTED_COLOR,
        )
        surf.blit(meta, (x0, y))
        y += 18

        ctrl = font_sm.render(f"Arbitration: {mode_tag}", True, (125, 211, 252))
        surf.blit(ctrl, (x0, y))
        y += 24

        spark_specs = [
            ("Order (Polarization)", "polarization", (56, 189, 248), 1.0),
            ("Alg. Connectivity", "algebraic_connectivity", (74, 222, 128), None),
            ("Coverage", "coverage_fraction", (250, 204, 21), 1.0),
        ]
        for label, key, color, fmax in spark_specs:
            rect = pygame.Rect(x0, y, w, 66)
            self._draw_sparkline(surf, rect, self._history[key], color, label, fixed_max=fmax)
            y += 74

        y += 4
        surf.blit(font_md.render("Mode Counts", True, _TEXT_COLOR), (x0, y))
        y += 22

        alive_modes = state.mode[state.alive]
        for mode in Mode:
            cnt = int(np.count_nonzero(alive_modes == int(mode)))
            col = _MODE_COLORS[mode]
            pygame.draw.rect(surf, col, pygame.Rect(x0, y + 3, 10, 10))
            line = font_sm.render(f"{_MODE_LABELS[mode]:<9} {cnt:>3}", True, _TEXT_COLOR)
            surf.blit(line, (x0 + 18, y))
            y += 18

        y += 10
        surf.blit(font_md.render("Controls", True, _TEXT_COLOR), (x0, y))
        y += 20
        hints = [
            "Space: Pause   R: Reset",
            "0: Auto   1-5: Force Mode",
            "H: Heat   T: Trails   V: Vec",
            "K: Kill 10% alive agents",
            "LMB: Target  Shift+LMB: Threat",
            "RMB: Shelter",
        ]
        for h in hints:
            if y + 16 > self.hud_rect.bottom - 8:
                break
            surf.blit(font_sm.render(h, True, _MUTED_COLOR), (x0, y))
            y += 16

    def render(
        self,
        state: SimState,
        metrics: dict,
        surface: pygame.Surface | None = None,
        paused: bool = False,
        forced_mode: Mode | None = None,
        return_rgb: bool | None = None,
        edges: object | None = None,
        fov_rad: float | None = None,
        r_sense: float | None = None,
    ) -> np.ndarray | None:
        self._record_state(state, metrics)

        if surface is None:
            if self._offscreen is None:
                self._offscreen = pygame.Surface((self.width_px, self.height_px))
            target = self._offscreen
            want_rgb = True if return_rgb is None else return_rgb
        else:
            target = surface
            want_rgb = False if return_rgb is None else return_rgb

        target.fill(_BG_COLOR)
        pygame.draw.rect(target, _WORLD_BG, self.viewport_rect)

        if self.show_heatmap:
            self._draw_heatmap(target, state)

        pygame.draw.rect(target, _BORDER_COLOR, self.viewport_rect, 1)
        if self.show_edges and edges is not None:
            self._draw_edges(target, state, edges)
        self._draw_markers(target, state)

        if self.show_trails:
            self._draw_trails(target, state)

        self._draw_agents(target, state, fov_rad=fov_rad, r_sense=r_sense)
        if self.show_wind:
            self._draw_wind(target, state)
        self._draw_hud(target, state, metrics, paused, forced_mode)

        if want_rgb:
            return np.transpose(pygame.surfarray.array3d(target), (1, 0, 2)).copy()
        return None
