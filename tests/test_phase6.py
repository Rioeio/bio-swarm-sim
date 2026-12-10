import math
import numpy as np
import pytest

from bioswarm.bridge.adapters import (
    MavsdkOffboardBridge,
    OffboardWatchdog,
    Ros2TwistPublisher,
    TwistCommand,
    rep103_to_ned,
    state_to_twist_commands,
)
from bioswarm.core.config import SimConfig, SimParams
from bioswarm.core.engine import SwarmEngine


def test_rep103_to_ned_conversion():
    ned = rep103_to_ned(vx_fwd=3.0, vy_left=1.5, vz_up=2.0, yaw_rate_rad=math.pi / 2.0)
    assert ned.north == pytest.approx(3.0)
    assert ned.east == pytest.approx(-1.5)
    assert ned.down == pytest.approx(-2.0)
    assert ned.yaw_deg == pytest.approx(90.0)


def test_state_to_twist_enforces_max_20_agents_and_clamps():
    cfg_over = SimConfig(sim=SimParams(n_agents=21))
    eng_over = SwarmEngine(cfg_over)
    with pytest.raises(ValueError, match="max 20"):
        state_to_twist_commands(eng_over.state, max_speed=12.0, max_agents=20)

    cfg = SimConfig(sim=SimParams(n_agents=10))
    eng = SwarmEngine(cfg)
    eng.state.vel[0] = np.array([30.0, 0.0])
    eng.state.alive[1] = False
    cmds = state_to_twist_commands(eng.state, max_speed=10.0, max_agents=20)
    assert len(cmds) == 10
    assert cmds["/cf_1/cmd_vel"].vx == pytest.approx(10.0)
    assert cmds["/cf_2/cmd_vel"] == TwistCommand(0.0, 0.0, 0.0, 0.0)


def test_watchdog_and_ros2_mavsdk_stream():
    wd = OffboardWatchdog(timeout_s=0.25)
    wd.heartbeat("/cf_1/cmd_vel", now_s=1.0)
    bridge = MavsdkOffboardBridge(rate_hz=20.0, watchdog=wd)
    pub = Ros2TwistPublisher()

    cmds = {
        "/cf_1/cmd_vel": TwistCommand(2.0, 1.0, 0.5, 0.0),
        "/cf_2/cmd_vel": TwistCommand(2.0, 1.0, 0.5, 0.0),  # no heartbeat -> hover fallback
    }
    assert pub.publish_all(cmds) == 2

    batch = bridge.step_stream(cmds, now_s=1.1)
    assert batch[0][1].north == pytest.approx(2.0)
    assert batch[0][1].east == pytest.approx(-1.0)
    assert batch[1][1].north == pytest.approx(0.0)

    # After timeout, /cf_1 also falls back to hover
    batch_stale = bridge.step_stream(cmds, now_s=1.4)
    assert batch_stale[0][1].north == pytest.approx(0.0)
