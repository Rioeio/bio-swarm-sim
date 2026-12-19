import numpy as np

from bioswarm.behaviors.heterogeneous import compute_multitarget_encircle_force, compute_relay_force
from bioswarm.core.config import NeighborsConfig, SimConfig, SimParams, WorldConfig
from bioswarm.core.engine import SwarmEngine
from bioswarm.core.metrics import connected_component_count
from bioswarm.core.state import Role


def diagnose(seeds: range = range(20), steps: int = 600, r_comm: float = 28.0) -> None:
    connected_pre = 0
    connected_post = 0
    for seed in seeds:
        cfg = SimConfig(
            seed=seed,
            world=WorldConfig(width=200.0, height=200.0, boundary="walled"),
            sim=SimParams(n_agents=10, dt=0.02, max_speed=12.0),
            neighbors=NeighborsConfig(r_interact=24.0, r_desired=12.0),
        )
        cfg.behaviors.encircle_radius = 12.0

        def force_cb(state, neighbors, c):
            roles = state.roles
            scout_mask = state.alive & (roles == int(Role.SCOUT))
            relay_mask = state.alive & (roles == int(Role.RELAY))
            return compute_multitarget_encircle_force(
                state, neighbors, c, mask=scout_mask
            ) + compute_relay_force(state, neighbors, c, mask=relay_mask)

        eng = SwarmEngine(cfg, force_fn=force_cb)
        eng.state.targets = np.array([[70.0, 100.0], [130.0, 100.0]], dtype=np.float64)
        roles = np.zeros(10, dtype=np.int32)
        roles[6:] = int(Role.RELAY)
        eng.state.roles = roles

        for _ in range(steps):
            eng.step()

        n_comp = connected_component_count(
            eng.state.pos, eng.state.alive, r_comm, (200.0, 200.0), "walled"
        )
        if n_comp == 1:
            connected_pre += 1

        scouts = eng.state.pos[:6]
        relays = eng.state.pos[6:]
        d0 = np.linalg.norm(scouts - eng.state.targets[0], axis=1)
        d1 = np.linalg.norm(scouts - eng.state.targets[1], axis=1)
        c0 = scouts[d0 < d1]
        c1 = scouts[d1 <= d0]
        gap = (
            float(np.min(np.linalg.norm(c0[:, None, :] - c1[None, :, :], axis=2)))
            if c0.size and c1.size
            else 0.0
        )

        eng.state.alive[[0, 1, 6, 7]] = False
        for _ in range(100):
            eng.step()
        post_comp = connected_component_count(
            eng.state.pos, eng.state.alive, r_comm, (200.0, 200.0), "walled"
        )
        if post_comp == 1:
            connected_post += 1

        relay_str = ", ".join(f"({x:.1f},{y:.1f})" for x, y in relays)
        print(
            f"seed={seed:2d} pre_comps={n_comp} post_comps={post_comp} "
            f"gap={gap:5.1f} relays=[{relay_str}]"
        )

    print(f"Summary: pre={connected_pre}/{len(seeds)}, post100={connected_post}/{len(seeds)}")


if __name__ == "__main__":
    diagnose()
