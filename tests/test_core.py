import math
import time
import numpy as np
import pytest

from bioswarm.core.config import (
    FlockingConfig,
    NeighborsConfig,
    PheromoneConfig,
    SimConfig,
    SimParams,
    WorldConfig,
    config_hash,
)
from bioswarm.core.engine import SwarmEngine
from bioswarm.core.flocking import (
    bump_function,
    compute_gamma_force,
    compute_olfati_saber_force,
    phi_alpha,
    sigma_grad,
    sigma_norm,
)
from bioswarm.core.metrics import (
    algebraic_connectivity,
    angular_momentum,
    collision_count,
    compute_metrics,
    connected_component_count,
    coverage_fraction,
    is_connected,
    lattice_energy,
    minimum_separation,
    polarization,
    recovery_time_after_loss,
    time_to_encircle,
)
from bioswarm.core.neighbors import build_neighbor_index
from bioswarm.core.pheromone import PheromoneField
from bioswarm.core.state import Mode, SimState


def _make_two_agent_state(
    p0: tuple[float, float],
    p1: tuple[float, float],
    v0: tuple[float, float] = (0.0, 0.0),
    v1: tuple[float, float] = (0.0, 0.0),
    alive: tuple[bool, bool] = (True, True),
) -> SimState:
    return SimState(
        N=2,
        pos=np.array([p0, p1], dtype=np.float64),
        vel=np.array([v0, v1], dtype=np.float64),
        acc=np.zeros((2, 2), dtype=np.float64),
        mode=np.full(2, Mode.FLOCK, dtype=np.int32),
        alive=np.array(alive, dtype=bool),
        step_count=0,
        sim_time=0.0,
        pheromone=np.zeros((10, 10), dtype=np.float64),
        visited=np.zeros((10, 10), dtype=bool),
        target_pos=np.array([50.0, 50.0], dtype=np.float64),
        target_vel=np.zeros(2, dtype=np.float64),
        threat_pos=np.array([10.0, 10.0], dtype=np.float64),
        threat_vel=np.zeros(2, dtype=np.float64),
        shelter_pos=np.array([50.0, 50.0], dtype=np.float64),
        obstacles=np.zeros((0, 3), dtype=np.float64),
    )


# ---------------------------------------------------------------------------
# 1. core.flocking tests
# ---------------------------------------------------------------------------


class TestFlockingPrimitives:
    def test_sigma_norm_scalar_and_vector(self):
        eps = 0.1
        assert sigma_norm(0.0, eps=eps) == pytest.approx(0.0, abs=1e-15)

        z = 5.0
        expected = (math.sqrt(1.0 + eps * z * z) - 1.0) / eps
        assert sigma_norm(z, eps=eps) == pytest.approx(expected, rel=1e-12)

        vec = np.array([[3.0, 4.0], [0.0, 0.0]], dtype=np.float64)
        out = sigma_norm(vec, eps=eps)
        assert out.shape == (2,)
        assert out[0] == pytest.approx(expected, rel=1e-12)
        assert out[1] == pytest.approx(0.0, abs=1e-15)

    def test_sigma_grad_1d_and_batch(self):
        eps = 0.1
        v = np.array([3.0, 4.0], dtype=np.float64)
        expected = v / math.sqrt(1.0 + eps * 25.0)
        np.testing.assert_allclose(sigma_grad(v, eps=eps), expected, rtol=1e-12)

        batch = np.array([[3.0, 4.0], [0.0, 0.0]], dtype=np.float64)
        g_batch = sigma_grad(batch, eps=eps)
        assert g_batch.shape == (2, 2)
        np.testing.assert_allclose(g_batch[0], expected, rtol=1e-12)
        np.testing.assert_allclose(g_batch[1], [0.0, 0.0], atol=1e-15)

    def test_bump_function_reference_values(self):
        h = 0.2
        assert bump_function(-0.1, h=h) == pytest.approx(0.0, abs=1e-15)
        assert bump_function(0.0, h=h) == pytest.approx(1.0, abs=1e-15)
        assert bump_function(0.1, h=h) == pytest.approx(1.0, abs=1e-15)
        assert bump_function(h, h=h) == pytest.approx(1.0, abs=1e-15)
        assert bump_function((h + 1.0) / 2.0, h=h) == pytest.approx(0.5, abs=1e-15)
        assert bump_function(1.0, h=h) == pytest.approx(0.0, abs=1e-15)
        assert bump_function(1.2, h=h) == pytest.approx(0.0, abs=1e-15)

        arr = np.array([-0.5, 0.1, 0.6, 1.0, 2.0], dtype=np.float64)
        res = bump_function(arr, h=h)
        assert res.shape == (5,)
        np.testing.assert_allclose(res, [0.0, 1.0, 0.5, 0.0, 0.0], atol=1e-14)

    def test_phi_alpha_regimes(self):
        r_alpha = 10.0
        d_alpha = 6.0

        assert phi_alpha(d_alpha, r_alpha=r_alpha, d_alpha=d_alpha) == pytest.approx(0.0, abs=1e-14)
        assert phi_alpha(d_alpha, r_alpha=r_alpha, d_alpha=d_alpha, a=2.0, b=8.0) == pytest.approx(
            0.0, abs=1e-14
        )

        # Repulsive for 0 < z < d_alpha
        rep_vals = phi_alpha(np.array([0.5, 2.0, 5.9]), r_alpha=r_alpha, d_alpha=d_alpha)
        assert np.all(rep_vals < 0.0)

        # Attractive for d_alpha < z < r_alpha
        att_vals = phi_alpha(np.array([6.1, 7.5, 9.5]), r_alpha=r_alpha, d_alpha=d_alpha)
        assert np.all(att_vals > 0.0)

        # Zero for z >= r_alpha
        zero_vals = phi_alpha(np.array([r_alpha, 12.0, 20.0]), r_alpha=r_alpha, d_alpha=d_alpha)
        np.testing.assert_allclose(zero_vals, 0.0, atol=1e-15)

    def test_compute_olfati_saber_force_two_agent_regimes(self):
        cfg = SimConfig(
            world=WorldConfig(width=200.0, height=200.0, boundary="walled"),
            sim=SimParams(n_agents=2),
            neighbors=NeighborsConfig(r_interact=18.0, r_desired=12.0, method="kdtree"),
            flocking=FlockingConfig(eps=0.1, a=5.0, b=5.0, h=0.2, c1_alpha=1.5, c2_alpha=0.8),
        )

        # 1) Repulsion when dist < r_desired
        st_rep = _make_two_agent_state((50.0, 50.0), (56.0, 50.0))
        nb_rep = build_neighbor_index(st_rep.pos, st_rep.alive, 18.0, (200.0, 200.0), "walled")
        f_rep = compute_olfati_saber_force(st_rep, nb_rep, cfg)
        assert f_rep[0, 0] < 0.0
        assert f_rep[1, 0] > 0.0
        np.testing.assert_allclose(f_rep[0], -f_rep[1], atol=1e-12)
        np.testing.assert_allclose(f_rep[:, 1], 0.0, atol=1e-14)

        # 2) Attraction when r_desired < dist < r_interact
        st_att = _make_two_agent_state((50.0, 50.0), (65.0, 50.0))
        nb_att = build_neighbor_index(st_att.pos, st_att.alive, 18.0, (200.0, 200.0), "walled")
        f_att = compute_olfati_saber_force(st_att, nb_att, cfg)
        assert f_att[0, 0] > 0.0
        assert f_att[1, 0] < 0.0
        np.testing.assert_allclose(f_att[0], -f_att[1], atol=1e-12)

        # 3) Equilibrium at r_desired with zero relative velocity
        st_eq = _make_two_agent_state((50.0, 50.0), (62.0, 50.0))
        nb_eq = build_neighbor_index(st_eq.pos, st_eq.alive, 18.0, (200.0, 200.0), "walled")
        f_eq = compute_olfati_saber_force(st_eq, nb_eq, cfg)
        np.testing.assert_allclose(f_eq, 0.0, atol=1e-12)

        # 4) Velocity alignment at r_desired
        st_align = _make_two_agent_state(
            (50.0, 50.0), (62.0, 50.0), v0=(0.0, 0.0), v1=(0.0, 4.0)
        )
        nb_align = build_neighbor_index(st_align.pos, st_align.alive, 18.0, (200.0, 200.0), "walled")
        f_align = compute_olfati_saber_force(st_align, nb_align, cfg)
        r_alpha = sigma_norm(18.0, eps=0.1)
        d_alpha = sigma_norm(12.0, eps=0.1)
        a_01 = bump_function(d_alpha / r_alpha, h=0.2)
        expected_fy = cfg.flocking.c2_alpha * a_01 * 4.0
        assert f_align[0, 1] == pytest.approx(expected_fy, rel=1e-12)
        assert f_align[1, 1] == pytest.approx(-expected_fy, rel=1e-12)

        # 5) Mask zeroing
        mask = np.array([False, True], dtype=bool)
        f_masked = compute_olfati_saber_force(st_rep, nb_rep, cfg, mask=mask)
        np.testing.assert_allclose(f_masked[0], 0.0, atol=1e-15)
        assert f_masked[1, 0] > 0.0

        # 6) Dead agent zeroing (alive=False)
        st_dead = _make_two_agent_state((50.0, 50.0), (56.0, 50.0), alive=(True, False))
        nb_dead = build_neighbor_index(st_dead.pos, st_dead.alive, 18.0, (200.0, 200.0), "walled")
        f_dead = compute_olfati_saber_force(st_dead, nb_dead, cfg)
        np.testing.assert_allclose(f_dead, 0.0, atol=1e-15)

    def test_gamma_force_analytic_and_masks(self) -> None:
        cfg = SimConfig(
            world=WorldConfig(width=200.0, height=200.0, boundary="walled"),
            sim=SimParams(n_agents=2),
            flocking=FlockingConfig(c1_gamma=0.5, c2_gamma=0.5),
        )
        st = _make_two_agent_state((53.0, 54.0), (50.0, 50.0), v0=(2.0, -1.0), v1=(0.0, 0.0))
        assert np.all(compute_gamma_force(st, cfg) == 0.0)

        st.goal_pos = np.array([50.0, 50.0], dtype=np.float64)
        st.goal_vel = np.array([1.0, 0.0], dtype=np.float64)
        fg = compute_gamma_force(st, cfg)
        expected_0 = -0.5 * sigma_grad(np.array([3.0, 4.0]), eps=1.0) - 0.5 * np.array([1.0, -1.0])
        expected_1 = -0.5 * np.array([-1.0, 0.0])
        np.testing.assert_allclose(fg[0], expected_0, rtol=1e-12)
        np.testing.assert_allclose(fg[1], expected_1, rtol=1e-12)

        mask = np.array([False, True], dtype=bool)
        fg_masked = compute_gamma_force(st, cfg, mask=mask)
        np.testing.assert_allclose(fg_masked[0], [0.0, 0.0], atol=1e-15)
        np.testing.assert_allclose(fg_masked[1], expected_1, rtol=1e-12)

        st_far = _make_two_agent_state((53.0, 54.0), (150.0, 150.0), v0=(2.0, -1.0), v1=(0.0, 0.0))
        st_far.goal_pos = np.array([50.0, 50.0], dtype=np.float64)
        st_far.goal_vel = np.array([1.0, 0.0], dtype=np.float64)
        nb_empty = build_neighbor_index(st_far.pos, st_far.alive, cfg.neighbors.r_interact, (200.0, 200.0), "walled")
        f_total = compute_olfati_saber_force(st_far, nb_empty, cfg)
        np.testing.assert_allclose(f_total, compute_gamma_force(st_far, cfg), rtol=1e-12)

    @pytest.mark.parametrize("seed", [10, 20, 30, 40, 50])
    def test_gamma_flock_converges_to_static_goal(self, seed: int) -> None:
        cfg = SimConfig(
            seed=seed,
            world=WorldConfig(width=250.0, height=250.0, boundary="walled"),
            sim=SimParams(dt=0.04, n_agents=20, max_speed=12.0, max_accel=25.0, damping=0.1),
            neighbors=NeighborsConfig(r_interact=18.0, r_desired=12.0, method="kdtree"),
            flocking=FlockingConfig(c1_alpha=1.5, c2_alpha=0.8, c1_gamma=2.5, c2_gamma=0.8),
        )
        eng = SwarmEngine(cfg, force_fn=compute_olfati_saber_force)
        rng = np.random.default_rng(seed)
        eng.state.pos = np.array([80.0, 80.0]) + rng.uniform(-15.0, 15.0, size=(20, 2))
        eng.state.vel = rng.uniform(-1.0, 1.0, size=(20, 2))
        eng.state.goal_pos = np.array([120.0, 120.0], dtype=np.float64)
        eng.state.goal_vel = np.zeros(2, dtype=np.float64)

        for _ in range(750):
            eng.step()

        centroid = np.mean(eng.state.pos, axis=0)
        assert float(np.linalg.norm(centroid - eng.state.goal_pos)) < 8.0
        assert float(np.mean(np.linalg.norm(eng.state.vel, axis=1))) < 1.0

    @pytest.mark.parametrize("seed", [10, 20, 30, 40, 50])
    def test_gamma_flock_tracks_moving_goal(self, seed: int) -> None:
        cfg = SimConfig(
            seed=seed,
            world=WorldConfig(width=400.0, height=400.0, boundary="walled"),
            sim=SimParams(dt=0.04, n_agents=20, max_speed=12.0, max_accel=25.0, damping=0.0),
            neighbors=NeighborsConfig(r_interact=18.0, r_desired=12.0, method="kdtree"),
            flocking=FlockingConfig(c1_alpha=1.5, c2_alpha=0.8, c1_gamma=2.5, c2_gamma=0.8),
        )
        eng = SwarmEngine(cfg, force_fn=compute_olfati_saber_force)
        rng = np.random.default_rng(seed)
        eng.state.pos = np.array([70.0, 70.0]) + rng.uniform(-15.0, 15.0, size=(20, 2))
        eng.state.vel = rng.uniform(-1.0, 1.0, size=(20, 2))
        eng.state.goal_pos = np.array([85.0, 85.0], dtype=np.float64)
        eng.state.goal_vel = np.array([2.5, 1.5], dtype=np.float64)

        for _ in range(750):
            eng.state.goal_pos = eng.state.goal_pos + eng.state.goal_vel * cfg.sim.dt
            eng.step()

        centroid = np.mean(eng.state.pos, axis=0)
        vel_mean = np.mean(eng.state.vel, axis=0)
        assert float(np.linalg.norm(centroid - eng.state.goal_pos)) < 2.5
        assert float(np.linalg.norm(vel_mean - eng.state.goal_vel)) < 0.25


# ---------------------------------------------------------------------------
# 2. core.neighbors tests
# ---------------------------------------------------------------------------


def _canonical_pairs(nb, r: float):
    src, dst, dx, dy = nb.query_pairs(r)
    if src.size == 0:
        return src, dst, dx, dy
    order = np.lexsort((dst, src))
    return src[order], dst[order], dx[order], dy[order]


class TestNeighbors:
    @pytest.mark.parametrize("boundary", ["toroidal", "walled"])
    def test_kdtree_hash_parity_and_query_radius(self, boundary: str):
        rng = np.random.default_rng(123)
        w, h = 100.0, 80.0
        n = 60
        pos = rng.uniform([0.0, 0.0], [w, h], size=(n, 2))

        # Inject explicit boundary / wrap-around pairs and coincident pair
        pos[0] = [1.0, 1.0]
        pos[1] = [w - 2.0, h - 2.0]  # toroidal dist = sqrt(9 + 9) = 4.24
        pos[2] = [w - 1.0, 40.0]
        pos[3] = [2.0, 40.0]  # toroidal dist = 3.0
        pos[4] = [25.0, 25.0]
        pos[5] = [25.0, 25.0]  # coincident -> dist == 0, must be excluded

        alive = np.ones(n, dtype=bool)
        alive[7] = False
        alive[15] = False

        r_max = 15.0
        nb_kd = build_neighbor_index(pos, alive, r_max, (w, h), boundary, method="kdtree")
        nb_hs = build_neighbor_index(pos, alive, r_max, (w, h), boundary, method="hash")

        for r in (5.0, 12.0, r_max):
            s1, d1, dx1, dy1 = _canonical_pairs(nb_kd, r)
            s2, d2, dx2, dy2 = _canonical_pairs(nb_hs, r)

            np.testing.assert_array_equal(s1, s2)
            np.testing.assert_array_equal(d1, d2)
            np.testing.assert_allclose(dx1, dx2, atol=1e-12)
            np.testing.assert_allclose(dy1, dy2, atol=1e-12)

            # Dead agents and self-pairs must never appear
            assert not np.any(np.isin(s1, [7, 15]))
            assert not np.any(np.isin(d1, [7, 15]))
            assert np.all(s1 != d1)
            dists = np.hypot(dx1, dy1)
            assert np.all((dists > 0.0) & (dists <= r + 1e-12))

        if boundary == "toroidal":
            s_t, d_t, _, _ = _canonical_pairs(nb_kd, 5.0)
            pairs_set = set(zip(s_t.tolist(), d_t.tolist()))
            assert (0, 1) in pairs_set
            assert (2, 3) in pairs_set
            assert (4, 5) not in pairs_set

        # query_radius parity and dead-agent exclusion
        for i in range(n):
            r_kd = np.sort(nb_kd.query_radius(i, 12.0))
            r_hs = np.sort(nb_hs.query_radius(i, 12.0))
            np.testing.assert_array_equal(r_kd, r_hs)
            if not alive[i]:
                assert r_kd.size == 0

        assert nb_kd.query_radius(-1, 10.0).size == 0
        assert nb_kd.query_radius(n, 10.0).size == 0
        assert nb_kd.query_radius(0, 0.0).size == 0


# ---------------------------------------------------------------------------
# 3. core.pheromone tests
# ---------------------------------------------------------------------------


class TestPheromoneField:
    def test_stability_limit_and_raise(self):
        pf = PheromoneField(
            grid_w=50,
            grid_h=50,
            world_w=200.0,
            world_h=200.0,
            diffusion=2.0,
            decay=0.05,
            boundary="toroidal",
        )
        # dx = dy = 4.0 -> max_dt = 1 / (4 * 2.0 / 16.0 + 0.05) = 1 / 0.55
        expected_max_dt = 1.0 / (4.0 * 2.0 / 16.0 + 0.05)
        assert pf.max_stable_dt() == pytest.approx(expected_max_dt, rel=1e-12)

        pf.verify_stability(expected_max_dt)
        with pytest.raises(ValueError):
            pf.verify_stability(expected_max_dt * 1.01)
        with pytest.raises(ValueError):
            pf.step(expected_max_dt * 1.01)

        pf_zero = PheromoneField(10, 10, 10.0, 10.0, diffusion=0.0, decay=0.0, boundary="walled")
        assert math.isinf(pf_zero.max_stable_dt())

    @pytest.mark.parametrize("boundary", ["toroidal", "walled"])
    def test_mass_conservation_zero_decay(self, boundary: str):
        pf = PheromoneField(
            grid_w=20,
            grid_h=20,
            world_w=100.0,
            world_h=100.0,
            diffusion=2.0,
            decay=0.0,
            boundary=boundary,
        )
        # Deposit near corner and center
        pf.deposit(np.array([[2.0, 2.0], [50.0, 50.0]]), np.array([True, True]), amount=10.0, dt=1.0)
        initial_mass = float(np.sum(pf.grid))
        assert initial_mass == pytest.approx(20.0, rel=1e-12)

        dt = 0.5 * pf.max_stable_dt()
        for _ in range(50):
            pf.step(dt)
        assert float(np.sum(pf.grid)) == pytest.approx(initial_mass, rel=1e-11)

    def test_exponential_decay_zero_diffusion(self):
        decay = 0.25
        pf = PheromoneField(
            grid_w=10,
            grid_h=10,
            world_w=50.0,
            world_h=50.0,
            diffusion=0.0,
            decay=decay,
            boundary="walled",
        )
        pf.grid[:] = 4.0
        dt = 0.1
        steps = 20
        for _ in range(steps):
            pf.step(dt)
        expected = 4.0 * ((1.0 - decay * dt) ** steps)
        np.testing.assert_allclose(pf.grid, expected, rtol=1e-12)

    def test_sample_gradient_linear_and_gaussian(self):
        pf = PheromoneField(
            grid_w=20,
            grid_h=20,
            world_w=100.0,
            world_h=100.0,
            diffusion=1.0,
            decay=0.0,
            boundary="walled",
        )
        # Cell centers: x_c = (gx + 0.5)*dx, y_c = (gy + 0.5)*dy
        gx = np.arange(pf.grid_w)
        gy = np.arange(pf.grid_h)
        xc = (gx[None, :] + 0.5) * pf.dx
        yc = (gy[:, None] + 0.5) * pf.dy
        pf.grid[:] = 2.0 * xc + 3.0 * yc

        pts = np.array([[52.0, 52.0], [31.0, 73.0]], dtype=np.float64)
        grad = pf.sample_gradient(pts)
        np.testing.assert_allclose(grad, [[2.0, 3.0], [2.0, 3.0]], rtol=1e-12)

        # Gaussian peak at cell center (52.5, 52.5): gradient at (32.5, 52.5) points +x, 0 y
        pf.grid[:] = np.exp(-((xc - 52.5) ** 2 + (yc - 52.5) ** 2) / (2.0 * 15.0**2))
        g_left = pf.sample_gradient(np.array([[32.5, 52.5]], dtype=np.float64))[0]
        assert g_left[0] > 0.0
        assert abs(g_left[1]) < 1e-14


# ---------------------------------------------------------------------------
# 4. core.metrics tests
# ---------------------------------------------------------------------------


class TestMetrics:
    def test_polarization(self):
        alive = np.array([True, True, True, True])
        vel_aligned = np.array([[2.0, 0.0], [5.0, 0.0], [1.0, 0.0], [3.0, 0.0]])
        assert polarization(vel_aligned, alive) == pytest.approx(1.0, abs=1e-14)

        vel_opposing = np.array([[1.0, 0.0], [-1.0, 0.0], [0.0, 2.0], [0.0, -2.0]])
        assert polarization(vel_opposing, alive) == pytest.approx(0.0, abs=1e-14)

        assert polarization(vel_aligned, np.zeros(4, dtype=bool)) == pytest.approx(0.0, abs=1e-14)

    def test_angular_momentum(self):
        alive = np.array([True, True, True, True])
        pos = np.array([[1.0, 0.0], [0.0, 1.0], [-1.0, 0.0], [0.0, -1.0]])
        vel_rot = np.array([[0.0, 1.0], [-1.0, 0.0], [0.0, -1.0], [1.0, 0.0]])
        assert angular_momentum(pos, vel_rot, alive) == pytest.approx(1.0, abs=1e-14)

        vel_radial = pos.copy()
        assert angular_momentum(pos, vel_radial, alive) == pytest.approx(0.0, abs=1e-14)

        assert angular_momentum(pos[:1], vel_rot[:1], np.array([True])) == pytest.approx(0.0, abs=1e-14)

    def test_algebraic_connectivity(self):
        n = 5
        alive = np.ones(n, dtype=bool)
        pos_complete = np.array([[0.0, 0.0], [1.0, 0.0], [0.0, 1.0], [1.0, 1.0], [0.5, 0.5]])
        lam2 = algebraic_connectivity(pos_complete, alive, r_comm=5.0, world_size=(100.0, 100.0), boundary="walled")
        assert lam2 == pytest.approx(float(n), abs=1e-10)
        assert connected_component_count(pos_complete, alive, r_comm=5.0, world_size=(100.0, 100.0), boundary="walled") == 1
        assert is_connected(pos_complete, alive, r_comm=5.0, world_size=(100.0, 100.0), boundary="walled")

        pos_disc = np.array([[0.0, 0.0], [1.0, 0.0], [50.0, 50.0], [51.0, 50.0], [50.0, 51.0]])
        lam2_disc = algebraic_connectivity(pos_disc, alive, r_comm=5.0, world_size=(100.0, 100.0), boundary="walled")
        assert lam2_disc == 0.0
        assert connected_component_count(pos_disc, alive, r_comm=5.0, world_size=(100.0, 100.0), boundary="walled") == 2
        assert not is_connected(pos_disc, alive, r_comm=5.0, world_size=(100.0, 100.0), boundary="walled")

        none_alive = np.zeros(3, dtype=bool)
        assert connected_component_count(pos_disc[:3], none_alive, 5.0, (100.0, 100.0), "walled") == 0
        assert not is_connected(pos_disc[:3], none_alive, 5.0, (100.0, 100.0), "walled")
        assert algebraic_connectivity(pos_disc[:3], none_alive, 5.0, (100.0, 100.0), "walled") == 0.0

        one_alive = np.array([True, False, False])
        assert connected_component_count(pos_disc[:3], one_alive, 5.0, (100.0, 100.0), "walled") == 1
        assert is_connected(pos_disc[:3], one_alive, 5.0, (100.0, 100.0), "walled")
        assert algebraic_connectivity(pos_disc[:3], one_alive, 5.0, (100.0, 100.0), "walled") == 0.0

    @pytest.mark.parametrize("n", [12, 450])
    def test_algebraic_connectivity_ring_analytic(self, n: int):
        radius = 200.0
        angles = np.linspace(0.0, 2.0 * math.pi, n, endpoint=False)
        pos = np.column_stack((500.0 + radius * np.cos(angles), 500.0 + radius * np.sin(angles)))
        alive = np.ones(n, dtype=bool)
        chord_1 = 2.0 * radius * math.sin(math.pi / n)
        r_comm = 1.5 * chord_1
        lam2 = algebraic_connectivity(pos, alive, r_comm=r_comm, world_size=(1000.0, 1000.0), boundary="walled")
        expected = 2.0 - 2.0 * math.cos(2.0 * math.pi / n)
        assert is_connected(pos, alive, r_comm=r_comm, world_size=(1000.0, 1000.0), boundary="walled")
        assert lam2 == pytest.approx(expected, rel=1e-7, abs=1e-9)

    @pytest.mark.parametrize("n", [15, 450])
    def test_algebraic_connectivity_path_analytic(self, n: int):
        pos = np.column_stack((10.0 + np.arange(n, dtype=np.float64), np.full(n, 50.0, dtype=np.float64)))
        alive = np.ones(n, dtype=bool)
        world = (float(n) + 20.0, 100.0)
        lam2 = algebraic_connectivity(pos, alive, r_comm=1.5, world_size=world, boundary="walled")
        expected = 2.0 - 2.0 * math.cos(math.pi / n)
        assert is_connected(pos, alive, r_comm=1.5, world_size=world, boundary="walled")
        assert lam2 == pytest.approx(expected, rel=1e-7, abs=1e-9)

    @pytest.mark.parametrize("seed", [0, 1, 2])
    def test_algebraic_connectivity_large_geometric_graph_fast(self, seed: int):
        rng = np.random.default_rng(seed)
        n = 2000
        pos = rng.uniform(0.0, 100.0, size=(n, 2))
        alive = np.ones(n, dtype=bool)
        t0 = time.perf_counter()
        n_comp = connected_component_count(pos, alive, r_comm=8.0, world_size=(100.0, 100.0), boundary="walled")
        lam2 = algebraic_connectivity(pos, alive, r_comm=8.0, world_size=(100.0, 100.0), boundary="walled")
        elapsed = time.perf_counter() - t0
        assert n_comp == 1
        assert is_connected(pos, alive, r_comm=8.0, world_size=(100.0, 100.0), boundary="walled")
        assert lam2 >= 1e-9
        assert elapsed < 2.0

    def test_collision_count_coverage_and_lattice_energy(self):
        pos = np.array([[1.0, 10.0], [19.5, 10.0], [50.0, 50.0], [50.5, 50.0]])
        alive = np.array([True, True, True, True])
        # Toroidal: (0,1) dist=1.5 <= 2.0, (2,3) dist=0.5 <= 2.0 -> 2 collisions
        assert collision_count(pos, alive, r_collision=2.0, world_size=(20.0, 20.0), boundary="toroidal") == 2

        visited = np.array([[True, False], [True, False]], dtype=bool)
        assert coverage_fraction(visited) == pytest.approx(0.5, abs=1e-14)

        # Pair at exact r_desired -> lattice_energy == 0.0
        pos_lat = np.array([[10.0, 10.0], [22.0, 10.0]])
        assert lattice_energy(
            pos_lat, np.array([True, True]), r_desired=12.0, r_interact=18.0, world_size=(100.0, 100.0), boundary="walled"
        ) == pytest.approx(0.0, abs=1e-14)

        # Pair at r_desired + 2.0 -> lattice_energy == 4.0
        pos_lat2 = np.array([[10.0, 10.0], [24.0, 10.0]])
        assert lattice_energy(
            pos_lat2, np.array([True, True]), r_desired=12.0, r_interact=18.0, world_size=(100.0, 100.0), boundary="walled"
        ) == pytest.approx(4.0, abs=1e-12)

        cfg = SimConfig(sim=SimParams(n_agents=4))
        eng = SwarmEngine(cfg)
        m = compute_metrics(eng.state, cfg)
        assert set(m.keys()) == {
            "polarization",
            "angular_momentum",
            "algebraic_connectivity",
            "collision_count",
            "min_separation",
            "coverage_fraction",
            "lattice_energy",
        }
        assert all(math.isfinite(float(v)) for v in m.values())

    def test_minimum_separation_time_to_encircle_and_recovery(self):
        pos = np.array([[1.0, 10.0], [19.5, 10.0], [50.0, 50.0]])
        alive = np.array([True, True, False])
        # Toroidal distance between (1,10) and (19.5,10) in width=20 is 1.5
        assert minimum_separation(pos, alive, (20.0, 20.0), "toroidal") == pytest.approx(1.5, abs=1e-12)
        assert minimum_separation(pos, np.array([True, False, False]), (20.0, 20.0), "walled") == float("inf")

        times = [0.0, 0.5, 1.0, 1.5, 2.0, 2.5]
        radii = [40.0, 30.0, 25.5, 24.8, 25.1, 25.0]
        assert time_to_encircle(times, radii, target_radius=25.0, tol=1.0, hold_steps=3) == pytest.approx(1.0)

        metric = [0.95, 0.94, 0.50, 0.72, 0.88, 0.91, 0.92]
        m_times = [0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0]
        rec = recovery_time_after_loss(m_times, metric, loss_time=2.0, baseline_value=0.95, recovery_ratio=0.9, hold_steps=2)
        assert rec == pytest.approx(2.0)

    def test_config_hash_determinism_and_sensitivity(self):
        c1 = SimConfig(seed=42)
        c2 = SimConfig(seed=42)
        c3 = SimConfig(seed=43)
        assert config_hash(c1) == config_hash(c2)
        assert len(config_hash(c1)) == 12
        assert config_hash(c1) != config_hash(c3)


# ---------------------------------------------------------------------------
# 5. core.engine property & determinism tests
# ---------------------------------------------------------------------------


class TestSwarmEngine:
    def test_determinism_identical_seeds(self):
        cfg1 = SimConfig(seed=777, sim=SimParams(n_agents=25, dt=0.02))
        cfg2 = SimConfig(seed=777, sim=SimParams(n_agents=25, dt=0.02))
        eng1 = SwarmEngine(cfg1)
        eng2 = SwarmEngine(cfg2)

        for _ in range(50):
            s1 = eng1.step()
            s2 = eng2.step()
            np.testing.assert_array_equal(s1.pos, s2.pos)
            np.testing.assert_array_equal(s1.vel, s2.vel)
            np.testing.assert_array_equal(s1.acc, s2.acc)
            np.testing.assert_array_equal(s1.pheromone, s2.pheromone)
            np.testing.assert_array_equal(s1.visited, s2.visited)
            assert s1.step_count == s2.step_count
            assert s1.sim_time == s2.sim_time

    @pytest.mark.parametrize("boundary", ["toroidal", "walled"])
    def test_bounds_clamping_and_finiteness(self, boundary: str):
        w, h = 120.0, 90.0
        cfg = SimConfig(
            seed=42,
            world=WorldConfig(width=w, height=h, boundary=boundary),
            sim=SimParams(n_agents=40, dt=0.02, max_speed=12.0, max_accel=25.0),
        )
        eng = SwarmEngine(cfg)

        for _ in range(100):
            st = eng.step()
            assert np.all(np.isfinite(st.pos))
            assert np.all(np.isfinite(st.vel))
            assert np.all(np.isfinite(st.acc))
            assert np.all(np.isfinite(st.pheromone))

            vel_norms = np.linalg.norm(st.vel, axis=1)
            acc_norms = np.linalg.norm(st.acc, axis=1)
            assert np.all(vel_norms <= cfg.sim.max_speed + 1e-9)
            assert np.all(acc_norms <= cfg.sim.max_accel + 1e-9)

            if boundary == "toroidal":
                assert np.all((st.pos[:, 0] >= 0.0) & (st.pos[:, 0] < w))
                assert np.all((st.pos[:, 1] >= 0.0) & (st.pos[:, 1] < h))
            else:
                assert np.all((st.pos[:, 0] >= 0.0) & (st.pos[:, 0] <= w))
                assert np.all((st.pos[:, 1] >= 0.0) & (st.pos[:, 1] <= h))

    def test_dead_agent_stationary_and_excluded_from_neighbors(self):
        cfg = SimConfig(seed=99, sim=SimParams(n_agents=20, dt=0.02))
        eng = SwarmEngine(cfg)

        for _ in range(5):
            eng.step()

        dead_idx = 3
        eng.state.alive[dead_idx] = False
        pos_at_death = eng.state.pos[dead_idx].copy()

        for _ in range(20):
            st = eng.step()
            np.testing.assert_array_equal(st.vel[dead_idx], [0.0, 0.0])
            np.testing.assert_array_equal(st.acc[dead_idx], [0.0, 0.0])
            np.testing.assert_allclose(st.pos[dead_idx], pos_at_death, atol=1e-12)

        nb = build_neighbor_index(
            eng.state.pos,
            eng.state.alive,
            cfg.neighbors.r_interact,
            (cfg.world.width, cfg.world.height),
            cfg.world.boundary,
            cfg.neighbors.method,
        )
        assert nb.query_radius(dead_idx, cfg.neighbors.r_interact).size == 0
        src, dst, _, _ = nb.query_pairs(cfg.neighbors.r_interact)
        assert dead_idx not in src
        assert dead_idx not in dst
