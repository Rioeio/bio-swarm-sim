import numpy as np
from bioswarm.core.metrics import angular_momentum, polarization
from bioswarm.core.neighbors import build_neighbor_index


def run_couzin(
    n_agents: int,
    r_rep: float,
    r_ori: float,
    r_att: float,
    speed: float,
    turn_rate: float,
    noise_std: float,
    steps: int,
    seed: int,
    init_vortex: bool = False,
    world_size: float = 200.0,
    dt: float = 0.1,
    tail_steps: int = 40,
) -> tuple[float, float]:
    rng = np.random.default_rng(seed)
    center = np.array([world_size / 2.0, world_size / 2.0], dtype=np.float64)
    alive = np.ones(n_agents, dtype=bool)

    if init_vortex:
        angles = rng.uniform(0.0, 2.0 * np.pi, size=n_agents)
        radii = rng.uniform(10.0, 16.0, size=n_agents)
        pos = center + np.column_stack((np.cos(angles) * radii, np.sin(angles) * radii))
        theta = angles + np.pi / 2.0
    else:
        pos = center + rng.uniform(-12.0, 12.0, size=(n_agents, 2))
        theta = rng.uniform(-np.pi, np.pi, size=n_agents)

    phi_tail: list[float] = []
    mom_tail: list[float] = []
    tail_start = max(0, steps - tail_steps)
    for step in range(steps):
        nb = build_neighbor_index(
            pos,
            alive,
            r_att,
            (world_size, world_size),
            boundary="walled",
            method="kdtree",
        )
        src, dst, dx, dy = nb.query_pairs(r_att)

        desired = np.column_stack((np.cos(theta), np.sin(theta)))
        if src.size > 0:
            dist = np.hypot(dx, dy)
            rep_mask = dist <= r_rep
            ori_mask = (dist > r_rep) & (dist <= r_ori)
            att_mask = (dist > r_ori) & (dist <= r_att)

            has_rep = np.zeros(n_agents, dtype=bool)
            rep_vec = np.zeros((n_agents, 2), dtype=np.float64)
            if np.any(rep_mask):
                s_r = src[rep_mask]
                d_r = np.maximum(dist[rep_mask], 1e-9)
                np.add.at(rep_vec[:, 0], s_r, -dx[rep_mask] / d_r)
                np.add.at(rep_vec[:, 1], s_r, -dy[rep_mask] / d_r)
                has_rep[s_r] = True

            ori_vec = np.zeros((n_agents, 2), dtype=np.float64)
            att_vec = np.zeros((n_agents, 2), dtype=np.float64)
            ori_cnt = np.zeros(n_agents, dtype=np.float64)
            att_cnt = np.zeros(n_agents, dtype=np.float64)
            if np.any(ori_mask):
                s_o = src[ori_mask]
                j_o = dst[ori_mask]
                np.add.at(ori_vec[:, 0], s_o, np.cos(theta[j_o]))
                np.add.at(ori_vec[:, 1], s_o, np.sin(theta[j_o]))
                np.add.at(ori_cnt, s_o, 1.0)
            if np.any(att_mask):
                s_a = src[att_mask]
                d_a = np.maximum(dist[att_mask], 1e-9)
                np.add.at(att_vec[:, 0], s_a, dx[att_mask] / d_a)
                np.add.at(att_vec[:, 1], s_a, dy[att_mask] / d_a)
                np.add.at(att_cnt, s_a, 1.0)

            for i in range(n_agents):
                if has_rep[i] and np.linalg.norm(rep_vec[i]) > 1e-9:
                    desired[i] = rep_vec[i]
                else:
                    vec = np.zeros(2, dtype=np.float64)
                    if ori_cnt[i] > 0:
                        vec += ori_vec[i] / ori_cnt[i]
                    if att_cnt[i] > 0:
                        vec += 0.5 * (att_vec[i] / att_cnt[i])
                    if np.linalg.norm(vec) > 1e-9:
                        desired[i] = vec

        desired_theta = np.arctan2(desired[:, 1], desired[:, 0])
        diff = (desired_theta - theta + np.pi) % (2.0 * np.pi) - np.pi
        max_turn = turn_rate * dt
        theta = theta + np.clip(diff, -max_turn, max_turn) + rng.normal(0.0, noise_std, size=n_agents)

        vel = np.column_stack((np.cos(theta) * speed, np.sin(theta) * speed))
        pos = pos + vel * dt

        if step >= tail_start:
            phi_tail.append(polarization(vel, alive))
            mom_tail.append(angular_momentum(pos, vel, alive))

    return float(np.mean(phi_tail)), float(np.mean(mom_tail))
