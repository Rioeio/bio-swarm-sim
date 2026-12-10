from collections.abc import Callable
from dataclasses import dataclass
import math
import numpy as np
from bioswarm.core.state import SimState


@dataclass(frozen=True)
class TwistCommand:
    vx: float
    vy: float
    vz: float = 0.0
    yaw_rate: float = 0.0


@dataclass(frozen=True)
class VelocityNedCommand:
    north: float
    east: float
    down: float
    yaw_deg: float = 0.0


def rep103_to_ned(
    vx_fwd: float,
    vy_left: float,
    vz_up: float = 0.0,
    yaw_rate_rad: float = 0.0,
) -> VelocityNedCommand:
    return VelocityNedCommand(
        north=float(vx_fwd),
        east=float(-vy_left),
        down=float(-vz_up),
        yaw_deg=float(math.degrees(yaw_rate_rad)),
    )


def state_to_twist_commands(
    state: SimState,
    max_speed: float,
    max_agents: int = 20,
) -> dict[str, TwistCommand]:
    if state.N > max_agents:
        raise ValueError(f"Bridge supports max {max_agents} agents, got {state.N}")
    cmds: dict[str, TwistCommand] = {}
    vz_arr = state.vel_z if state.vel_z is not None else np.zeros(state.N, dtype=np.float64)
    for i in range(state.N):
        topic = f"/cf_{i + 1}/cmd_vel"
        if not state.alive[i]:
            cmds[topic] = TwistCommand(0.0, 0.0, 0.0, 0.0)
            continue
        vx = float(state.vel[i, 0])
        vy = float(state.vel[i, 1])
        vz = float(vz_arr[i])
        spd = math.sqrt(vx * vx + vy * vy + vz * vz)
        if spd > max_speed > 0.0:
            s = max_speed / spd
            vx, vy, vz = vx * s, vy * s, vz * s
        cmds[topic] = TwistCommand(vx=vx, vy=vy, vz=vz, yaw_rate=0.0)
    return cmds


class OffboardWatchdog:
    def __init__(self, timeout_s: float = 0.25) -> None:
        self.timeout_s = float(timeout_s)
        self._last_seen: dict[str, float] = {}

    def heartbeat(self, key: str, now_s: float) -> None:
        self._last_seen[key] = float(now_s)

    def resolve(self, key: str, cmd: TwistCommand, now_s: float) -> TwistCommand:
        last = self._last_seen.get(key)
        if last is None or (float(now_s) - last) > self.timeout_s:
            return TwistCommand(0.0, 0.0, 0.0, 0.0)
        return cmd


class Ros2TwistPublisher:
    def __init__(self, emit_fn: Callable[[str, TwistCommand], None] | None = None) -> None:
        self._emit_fn = emit_fn
        self.sent: list[tuple[str, TwistCommand]] = []

    def publish_all(self, cmds: dict[str, TwistCommand]) -> int:
        for topic, cmd in cmds.items():
            if self._emit_fn is not None:
                self._emit_fn(topic, cmd)
            else:
                self.sent.append((topic, cmd))
        return len(cmds)


class MavsdkOffboardBridge:
    def __init__(
        self,
        rate_hz: float = 20.0,
        watchdog: OffboardWatchdog | None = None,
        send_fn: Callable[[str, VelocityNedCommand], None] | None = None,
    ) -> None:
        if rate_hz < 20.0:
            raise ValueError("PX4 offboard streaming requires rate_hz >= 20.0")
        self.rate_hz = float(rate_hz)
        self.watchdog = watchdog if watchdog is not None else OffboardWatchdog()
        self._send_fn = send_fn
        self.sent: list[tuple[str, VelocityNedCommand]] = []

    def step_stream(
        self,
        cmds: dict[str, TwistCommand],
        now_s: float,
    ) -> list[tuple[str, VelocityNedCommand]]:
        batch: list[tuple[str, VelocityNedCommand]] = []
        for topic, cmd in cmds.items():
            safe = self.watchdog.resolve(topic, cmd, now_s)
            ned = rep103_to_ned(safe.vx, safe.vy, safe.vz, safe.yaw_rate)
            if self._send_fn is not None:
                self._send_fn(topic, ned)
            else:
                self.sent.append((topic, ned))
            batch.append((topic, ned))
        return batch
