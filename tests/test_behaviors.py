import math
import numpy as np
import pytest

from bioswarm.behaviors.forces import (
    compute_encircle_force,
    compute_evade_force,
    compute_flock_force,
    compute_search_force,
    compute_shelter_force,
)
from bioswarm.behaviors.state_machine import ModeArbitrator, make_behavior_force_callback
from bioswarm.core.config import BehaviorsConfig, SimConfig, SimParams, WorldConfig
from bioswarm.core.engine import SwarmEngine
from bioswarm.core.metrics import coverage_fraction
from bioswarm.core.neighbors import build_neighbor_index
from bioswarm.core.state import Mode, SimState, create_initial_state


def _make_state(
    pos: np.ndarray,
    vel: np.ndarray | None = None,
    alive: np.ndarray | None = None,
    mode: Mode = Mode.FLOCK,
    cfg: SimConfig | None = None,
) -> SimState:
    cfg = cfg or SimConfig()
    n = pos.shape[0]
    return SimState(
        N=n,
        pos=np.asarray(pos, dtype=np.float64),
        vel=np.zeros((n, 2), dtype=np.float64) if vel is None else np.asarray(vel, dtype=np.float64),
        acc=np.zeros((n, 2), dtype=np.float64),
        mode=np.full(n, int(mode), dtype=np.int32),
        alive=np.ones(n, dtype=bool) if alive is None else np.asarray(alive, dtype=bool),
        step_count=0,
        sim_time=0.0,
        pheromone=np.zeros((cfg.pheromone.grid_h, cfg.pheromone.grid_w), dtype=np.float64),
        visited=np.zeros((cfg.pheromone.grid_h, cfg.pheromone.grid_w), dtype=bool),
        target_pos=np.array([100.0, 100.0], dtype=np.float64),
        target_vel=np.zeros(2, dtype=np.float64),
        threat_pos=np.array([10.0, 10.0], dtype=np.float64),
        threat_vel=np.zeros(2, dtype=np.float64),
        shelter_pos=np.array([100.0, 100.0], dtype=np.float64),
        obstacles=np.zeros((0, 3), dtype=np.float64),
    )


def _neighbors_for(state: SimState, cfg: SimConfig):
    return build_neighbor_index(
        state.pos,
        state.alive,
        cfg.neighbors.r_interact,
        (cfg.world.width, cfg.world.height),
        cfg.world.boundary,
        method=cfg.neighbors.method,
    )


# ---------------------------------------------------------------------------
# 1. Force-function contract tests (shape, dtype, finiteness, alive/mask)
# ---------------------------------------------------------------------------


ALL_FORCE_FNS = [
    compute_flock_force,
    compute_search_force,
    compute_encircle_force,
    compute_evade_force,
    compute_shelter_force,
]


class TestForceContract:
    @pytest.mark.parametrize("force_fn", ALL_FORCE_FNS)
    def test_shape_dtype_finite_and_masks(self, force_fn):
        cfg = SimConfig(sim=SimParams(n_agents=12))
        rng = np.random.default_rng(123)
        state = create_initial_state(cfg, rng)
        state.threat_pos = state.pos[0] + np.array([5.0, 2.0])
        state.threat_vel = np.array([4.0, -1.0])
        state.target_pos = state.pos[1] + np.array([10.0, -5.0])
        state.shelter_pos = np.array([100.0, 100.0])
        state.pheromone[:] = rng.uniform(0.0, 5.0, size=state.pheromone.shape)

        # Mark some agents dead
        state.alive[2] = False
        state.alive[7] = False
        neighbors = _neighbors_for(state, cfg)

        # Full mask (None)
        f_full = force_fn(state, neighbors, cfg, mask=None)
        assert f_full.shape == (state.N, 2)
        assert f_full.dtype == np.float64
        assert np.all(np.isfinite(f_full))
        np.testing.assert_array_equal(f_full[~state.alive], 0.0)

        # Partial mask
        mask = np.zeros(state.N, dtype=bool)
        mask[::2] = True
        f_masked = force_fn(state, neighbors, cfg, mask=mask)
        assert f_masked.shape == (state.N, 2)
        assert f_masked.dtype == np.float64
        assert np.all(np.isfinite(f_masked))
        inactive = (~state.alive) | (~mask)
        np.testing.assert_array_equal(f_masked[inactive], 0.0)

        # Empty mask
        f_zero = force_fn(state, neighbors, cfg, mask=np.zeros(state.N, dtype=bool))
        np.testing.assert_array_equal(f_zero, 0.0)


# ---------------------------------------------------------------------------
# 2. SEARCH behavior tests
# ---------------------------------------------------------------------------


class TestSearchBehavior:
    def test_pheromone_repulsion_points_down_gradient(self):
        cfg = SimConfig(
            world=WorldConfig(width=100.0, height=100.0, boundary="walled"),
            sim=SimParams(n_agents=1, max_speed=10.0),
        )
        # Cruise speed is 0.5 * max_speed = 5.0; set vel to match cruise speed so
        # the cruise term vanishes and only pheromone repulsion acts.
        pos = np.array([[50.0, 50.0]], dtype=np.float64)
        vel = np.array([[5.0, 0.0]], dtype=np.float64)
        state = _make_state(pos, vel=vel, cfg=cfg)

        # Monotonic pheromone field increasing in +x and +y
        gy, gx = np.meshgrid(
            np.arange(cfg.pheromone.grid_h, dtype=np.float64),
            np.arange(cfg.pheromone.grid_w, dtype=np.float64),
            indexing="ij",
        )
        state.pheromone = 2.0 * gx + 3.0 * gy

        neighbors = _neighbors_for(state, cfg)
        force = compute_search_force(state, neighbors, cfg)

        # True gradient is positive in both x and y, so force must point negative in both
        grad = np.array([2.0 / (cfg.world.width / cfg.pheromone.grid_w),
                         3.0 / (cfg.world.height / cfg.pheromone.grid_h)])
        assert np.dot(force[0], grad) < 0.0
        assert force[0, 0] < 0.0
        assert force[0, 1] < 0.0

    def test_search_increases_coverage_in_100pct_of_seeds(self) -> None:
        seeds = range(10)
        successes = 0
        for seed in seeds:
            cfg = SimConfig(
                seed=seed,
                world=WorldConfig(width=150.0, height=150.0, boundary="toroidal"),
                sim=SimParams(dt=0.05, n_agents=20, max_speed=12.0, max_accel=25.0),
            )
            arb = ModeArbitrator(forced_mode=Mode.SEARCH)
            engine = SwarmEngine(cfg, force_fn=make_behavior_force_callback(arb))
            rng = np.random.default_rng(seed)
            engine.state.pos = 75.0 + rng.uniform(-5.0, 5.0, size=(20, 2))

            engine.step()
            cov_start = coverage_fraction(engine.state.visited)

            for _ in range(250):
                engine.step()
            cov_end = coverage_fraction(engine.state.visited)

            if cov_end > cov_start + 0.10:
                successes += 1

        assert successes == 10


# ---------------------------------------------------------------------------
# 3. ENCIRCLE behavior tests
# ---------------------------------------------------------------------------


class TestEncircleBehavior:
    def test_encircle_converges_in_90pct_of_seeds(self) -> None:
        seeds = range(10)
        successes = 0
        for seed in seeds:
            cfg = SimConfig(
                seed=seed,
                world=WorldConfig(width=200.0, height=200.0, boundary="walled"),
                sim=SimParams(dt=0.02, n_agents=16, max_speed=14.0, max_accel=30.0),
                behaviors=BehaviorsConfig(encircle_radius=25.0, encircle_gain=3.0, encircle_tangential_speed=5.0),
            )
            arb = ModeArbitrator(forced_mode=Mode.ENCIRCLE)
            engine = SwarmEngine(cfg, force_fn=make_behavior_force_callback(arb))

            rng = np.random.default_rng(seed)
            target_start = np.array([80.0, 80.0], dtype=np.float64)
            target_vel = np.array([2.5, 1.5], dtype=np.float64)
            engine.state.target_pos = target_start.copy()
            engine.state.target_vel = target_vel.copy()

            angles = np.linspace(0.0, 2.0 * math.pi, 16, endpoint=False)
            radii = rng.uniform(10.0, 45.0, size=16)
            engine.state.pos = target_start + np.column_stack((radii * np.cos(angles), radii * np.sin(angles)))
            engine.state.vel = np.zeros((16, 2), dtype=np.float64)

            for _ in range(300):
                engine.state.target_pos += target_vel * cfg.sim.dt
                engine.step()

            dists = np.linalg.norm(engine.state.pos - engine.state.target_pos[None, :], axis=1)
            if abs(float(np.mean(dists)) - cfg.behaviors.encircle_radius) <= 2.5 and float(np.std(dists)) < 2.5:
                successes += 1

        assert successes >= 9

    def test_no_id_based_slots_permutation_equivariance(self):
        cfg = SimConfig(
            world=WorldConfig(width=200.0, height=200.0, boundary="toroidal"),
            sim=SimParams(n_agents=12),
        )
        rng = np.random.default_rng(99)
        pos = np.array([100.0, 100.0]) + rng.uniform(-35.0, 35.0, size=(12, 2))
        vel = rng.uniform(-4.0, 4.0, size=(12, 2))
        state = _make_state(pos, vel=vel, mode=Mode.ENCIRCLE, cfg=cfg)
        state.target_pos = np.array([100.0, 100.0], dtype=np.float64)
        state.target_vel = np.array([1.0, -0.5], dtype=np.float64)

        f_orig = compute_encircle_force(state, _neighbors_for(state, cfg), cfg)

        perm = rng.permutation(12)
        perm_state = _make_state(pos[perm], vel=vel[perm], mode=Mode.ENCIRCLE, cfg=cfg)
        perm_state.target_pos = state.target_pos.copy()
        perm_state.target_vel = state.target_vel.copy()

        f_perm = compute_encircle_force(perm_state, _neighbors_for(perm_state, cfg), cfg)
        np.testing.assert_allclose(f_perm, f_orig[perm], rtol=1e-11, atol=1e-11)

    def test_tolerates_agent_loss_and_rebalances_ring(self):
        cfg = SimConfig(
            world=WorldConfig(width=200.0, height=200.0, boundary="walled"),
            sim=SimParams(dt=0.02, n_agents=20, max_speed=14.0, max_accel=30.0),
            behaviors=BehaviorsConfig(encircle_radius=25.0, encircle_gain=3.0, encircle_tangential_speed=5.0),
        )
        arb = ModeArbitrator(forced_mode=Mode.ENCIRCLE)
        engine = SwarmEngine(cfg, force_fn=make_behavior_force_callback(arb))

        angles = np.linspace(0.0, 2.0 * math.pi, 20, endpoint=False)
        engine.state.target_pos = np.array([100.0, 100.0], dtype=np.float64)
        engine.state.target_vel = np.zeros(2, dtype=np.float64)
        engine.state.pos = 100.0 + 25.0 * np.column_stack((np.cos(angles), np.sin(angles)))
        engine.state.vel = np.zeros((20, 2), dtype=np.float64)

        for _ in range(150):
            engine.step()

        # Kill 40% (8 of 20) contiguous agents on one side of the ring
        engine.state.alive[:8] = False

        for _ in range(250):
            engine.step()

        alive_pos = engine.state.pos[engine.state.alive]
        rel = alive_pos - engine.state.target_pos[None, :]
        radii = np.linalg.norm(rel, axis=1)
        assert np.mean(radii) == pytest.approx(25.0, abs=2.5)

        sorted_ang = np.sort(np.arctan2(rel[:, 1], rel[:, 0]))
        gaps = np.diff(np.concatenate([sorted_ang, [sorted_ang[0] + 2.0 * math.pi]]))
        expected_gap = 2.0 * math.pi / 12
        assert np.max(gaps) < 1.5 * expected_gap
        assert np.min(gaps) > 0.5 * expected_gap


# ---------------------------------------------------------------------------
# 4. EVADE behavior tests
# ---------------------------------------------------------------------------


class TestEvadeBehavior:
    def test_radial_flash_expansion_pushes_away_from_threat(self):
        cfg = SimConfig(
            world=WorldConfig(width=200.0, height=200.0, boundary="walled"),
            sim=SimParams(n_agents=4),
        )
        # Widely separated agents around threat so separation force is zero
        threat = np.array([100.0, 100.0], dtype=np.float64)
        pos = np.array(
            [[125.0, 100.0], [75.0, 100.0], [100.0, 125.0], [100.0, 75.0]],
            dtype=np.float64,
        )
        state = _make_state(pos, mode=Mode.EVADE, cfg=cfg)
        state.threat_pos = threat
        state.threat_vel = np.zeros(2, dtype=np.float64)

        force = compute_evade_force(state, _neighbors_for(state, cfg), cfg)
        rel = pos - threat[None, :]
        radial_dots = np.sum(force * rel, axis=1)
        assert np.all(radial_dots > 0.0)

    def test_potential_flow_fountain_lateral_deflection(self):
        cfg = SimConfig(
            world=WorldConfig(width=200.0, height=200.0, boundary="walled"),
            sim=SimParams(n_agents=2),
        )
        # Threat approaching along +x; two agents ahead and slightly above/below axis
        pos = np.array([[112.0, 103.0], [112.0, 97.0]], dtype=np.float64)
        state = _make_state(pos, mode=Mode.EVADE, cfg=cfg)
        state.threat_pos = np.array([100.0, 100.0], dtype=np.float64)
        state.threat_vel = np.array([10.0, 0.0], dtype=np.float64)

        force = compute_evade_force(state, _neighbors_for(state, cfg), cfg)
        # Upper agent deflected upward (+y), lower agent deflected downward (-y)
        assert force[0, 1] > 0.0
        assert force[1, 1] < 0.0


# ---------------------------------------------------------------------------
# 5. SHELTER behavior tests
# ---------------------------------------------------------------------------


class TestShelterBehavior:
    def test_shelter_converges_in_100pct_of_seeds(self) -> None:
        seeds = range(10)
        successes = 0
        for seed in seeds:
            cfg = SimConfig(
                seed=seed,
                world=WorldConfig(width=200.0, height=200.0, boundary="walled"),
                sim=SimParams(dt=0.02, n_agents=15, max_speed=14.0, max_accel=30.0),
                behaviors=BehaviorsConfig(shelter_gain=2.5, shelter_radius=15.0),
            )
            arb = ModeArbitrator(forced_mode=Mode.SHELTER)
            engine = SwarmEngine(cfg, force_fn=make_behavior_force_callback(arb))

            rng = np.random.default_rng(seed)
            shelter = np.array([100.0, 100.0], dtype=np.float64)
            engine.state.shelter_pos = shelter.copy()
            angles = rng.uniform(0.0, 2.0 * math.pi, size=15)
            radii = rng.uniform(35.0, 65.0, size=15)
            engine.state.pos = shelter + np.column_stack((radii * np.cos(angles), radii * np.sin(angles)))

            for _ in range(300):
                engine.step()

            dists = np.linalg.norm(engine.state.pos - shelter[None, :], axis=1)
            if np.all(dists <= cfg.behaviors.shelter_radius):
                successes += 1

        assert successes == 10


# ---------------------------------------------------------------------------
# 6. ModeArbitrator state machine transition tests
# ---------------------------------------------------------------------------


class TestModeArbitrator:
    def test_priority_hierarchy(self):
        cfg = SimConfig(
            world=WorldConfig(width=200.0, height=200.0, boundary="walled"),
            sim=SimParams(n_agents=1),
            behaviors=BehaviorsConfig(
                threat_detect_radius=35.0,
                threat_clear_radius=50.0,
                target_detect_radius=60.0,
            ),
        )
        state = _make_state(np.array([[100.0, 100.0]]), cfg=cfg)
        state.threat_pos = np.array([110.0, 100.0])  # dist = 10 <= 35
        state.target_pos = np.array([120.0, 100.0])  # dist = 20 <= 60
        neighbors = _neighbors_for(state, cfg)

        arb = ModeArbitrator(shelter_active=True, search_active=True)
        # EVADE overrides SHELTER, ENCIRCLE, FLOCK, SEARCH
        modes = arb.update_modes(state, neighbors, cfg)
        assert modes[0] == Mode.EVADE

        # Move threat out of range -> SHELTER overrides ENCIRCLE, FLOCK, SEARCH
        state.threat_pos = np.array([180.0, 100.0])  # dist = 80 > 50
        modes = arb.update_modes(state, neighbors, cfg)
        assert modes[0] == Mode.SHELTER

        # Clear shelter -> ENCIRCLE overrides FLOCK, SEARCH
        arb.set_shelter_active(False)
        modes = arb.update_modes(state, neighbors, cfg)
        assert modes[0] == Mode.ENCIRCLE

    def test_threat_hysteresis(self):
        cfg = SimConfig(
            world=WorldConfig(width=200.0, height=200.0, boundary="walled"),
            sim=SimParams(n_agents=1),
            behaviors=BehaviorsConfig(
                threat_detect_radius=35.0,
                threat_clear_radius=50.0,
                target_detect_radius=10.0,
            ),
        )
        state = _make_state(np.array([[100.0, 100.0]]), mode=Mode.SEARCH, cfg=cfg)
        state.target_pos = np.array([190.0, 190.0])
        arb = ModeArbitrator(search_active=True)

        # Outside detect radius (40 > 35): stays SEARCH
        state.threat_pos = np.array([140.0, 100.0])
        assert arb.update_modes(state, _neighbors_for(state, cfg), cfg)[0] == Mode.SEARCH

        # Inside detect radius (30 <= 35): enters EVADE
        state.threat_pos = np.array([130.0, 100.0])
        assert arb.update_modes(state, _neighbors_for(state, cfg), cfg)[0] == Mode.EVADE

        # Between detect and clear (42 in (35, 50)): stays in EVADE
        state.threat_pos = np.array([142.0, 100.0])
        assert arb.update_modes(state, _neighbors_for(state, cfg), cfg)[0] == Mode.EVADE

        # Beyond clear radius (55 > 50): exits EVADE
        state.threat_pos = np.array([155.0, 100.0])
        assert arb.update_modes(state, _neighbors_for(state, cfg), cfg)[0] == Mode.SEARCH

    def test_shelter_and_encircle_transitions(self):
        cfg = SimConfig(
            world=WorldConfig(width=200.0, height=200.0, boundary="walled"),
            sim=SimParams(n_agents=1),
            behaviors=BehaviorsConfig(target_detect_radius=60.0),
        )
        state = _make_state(np.array([[100.0, 100.0]]), cfg=cfg)
        state.threat_pos = np.array([0.0, 0.0])
        state.target_pos = np.array([190.0, 190.0])  # out of range
        arb = ModeArbitrator(min_flock_neighbors=0)
        neighbors = _neighbors_for(state, cfg)

        assert arb.update_modes(state, neighbors, cfg)[0] == Mode.FLOCK

        arb.set_shelter_active(True)
        assert arb.update_modes(state, neighbors, cfg)[0] == Mode.SHELTER
        arb.set_shelter_active(False)
        assert arb.update_modes(state, neighbors, cfg)[0] == Mode.FLOCK

        # Target enters range -> ENCIRCLE, then exits -> FLOCK
        state.target_pos = np.array([130.0, 100.0])
        assert arb.update_modes(state, neighbors, cfg)[0] == Mode.ENCIRCLE
        state.target_pos = np.array([180.0, 100.0])
        assert arb.update_modes(state, neighbors, cfg)[0] == Mode.FLOCK

    def test_flock_search_transitions_and_hysteresis(self):
        cfg = SimConfig(
            world=WorldConfig(width=200.0, height=200.0, boundary="walled"),
            sim=SimParams(n_agents=4),
        )
        # Agent 0 at (100, 100); agents 1, 2, 3 can be placed inside or outside r_interact=18
        pos = np.array(
            [[100.0, 100.0], [105.0, 100.0], [150.0, 100.0], [160.0, 100.0]],
            dtype=np.float64,
        )
        state = _make_state(pos, mode=Mode.FLOCK, cfg=cfg)
        state.threat_pos = np.array([0.0, 0.0])
        state.target_pos = np.array([0.0, 0.0])

        arb = ModeArbitrator(min_flock_neighbors=2)
        # Agent 0 has 1 neighbor -> transitions FLOCK -> SEARCH
        assert arb.update_modes(state, _neighbors_for(state, cfg), cfg)[0] == Mode.SEARCH

        # Give agent 0 exactly 2 neighbors (min_flock_neighbors): hysteresis holds SEARCH
        state.pos[2] = np.array([100.0, 105.0])
        assert arb.update_modes(state, _neighbors_for(state, cfg), cfg)[0] == Mode.SEARCH

        # Give agent 0 3 neighbors (min_flock_neighbors + 1): returns SEARCH -> FLOCK
        state.pos[3] = np.array([95.0, 100.0])
        assert arb.update_modes(state, _neighbors_for(state, cfg), cfg)[0] == Mode.FLOCK

        # search_active flag forces SEARCH and clears back to FLOCK
        arb.set_search_active(True)
        assert arb.update_modes(state, _neighbors_for(state, cfg), cfg)[0] == Mode.SEARCH
        arb.set_search_active(False)
        assert arb.update_modes(state, _neighbors_for(state, cfg), cfg)[0] == Mode.FLOCK

    def test_force_mode_override_and_release(self):
        cfg = SimConfig(
            world=WorldConfig(width=200.0, height=200.0, boundary="walled"),
            sim=SimParams(n_agents=2),
        )
        state = _make_state(np.array([[100.0, 100.0], [105.0, 100.0]]), cfg=cfg)
        state.threat_pos = np.array([102.0, 100.0])  # Would trigger EVADE normally
        neighbors = _neighbors_for(state, cfg)

        arb = ModeArbitrator()
        arb.force_mode(Mode.SHELTER)
        modes = arb.update_modes(state, neighbors, cfg)
        assert np.all(modes == Mode.SHELTER)

        arb.force_mode(None)
        modes = arb.update_modes(state, neighbors, cfg)
        assert np.all(modes == Mode.EVADE)

    def test_dead_agents_ignored_in_mode_updates_and_neighbor_counts(self):
        cfg = SimConfig(
            world=WorldConfig(width=200.0, height=200.0, boundary="walled"),
            sim=SimParams(n_agents=4),
        )
        pos = np.array(
            [[100.0, 100.0], [105.0, 100.0], [100.0, 105.0], [95.0, 100.0]],
            dtype=np.float64,
        )
        alive = np.array([True, True, False, False], dtype=bool)
        state = _make_state(pos, alive=alive, mode=Mode.FLOCK, cfg=cfg)
        state.mode[2] = Mode.ENCIRCLE
        state.mode[3] = Mode.SHELTER
        state.threat_pos = np.array([0.0, 0.0])
        state.target_pos = np.array([0.0, 0.0])

        arb = ModeArbitrator(min_flock_neighbors=2)
        modes = arb.update_modes(state, _neighbors_for(state, cfg), cfg)

        # Agent 0 only has 1 alive neighbor (agents 2 and 3 are dead), so it enters SEARCH
        assert modes[0] == Mode.SEARCH
        # Dead agents keep their prior mode untouched
        assert modes[2] == Mode.ENCIRCLE
        assert modes[3] == Mode.SHELTER

        # Even force_mode does not overwrite dead agents
        arb.force_mode(Mode.EVADE)
        modes = arb.update_modes(state, _neighbors_for(state, cfg), cfg)
        assert modes[0] == Mode.EVADE
        assert modes[2] == Mode.ENCIRCLE
        assert modes[3] == Mode.SHELTER
