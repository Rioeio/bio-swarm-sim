# Phase 6 Study: Sim-to-Real Telemetry & Control Bridge (`build/bridge/`)

**Scope**: Decentralized Bio-Swarm Robotics Study (`n_agents <= 20`)  
**Target Subsystem**: `build/bridge/` (proposal & specification; `build/` unmodified)  
**Inspected Contracts**: [`INTERFACES.md`](file:///c:/bio-swarm/build/INTERFACES.md), [`core/state.py`](file:///c:/bio-swarm/build/core/state.py), [`core/engine.py`](file:///c:/bio-swarm/build/core/engine.py), [`core/dynamics3d.py`](file:///c:/bio-swarm/build/core/dynamics3d.py)

---

## 1. Research Question & Hypothesis (RQ6 / H6)

### RQ6
How can a minimal, dependency-isolated `asyncio` middleware bridge map 2D/2.5D swarm velocity commands from `SimState` (`SwarmEngine` / `QuadrotorEngineAdapter`) to heterogeneous flight stacks—specifically **ROS 2 REP-103 ENU** (`geometry_msgs/Twist`) and **PX4 MAVSDK NED** (`VelocityNedYaw`)—at $\ge 20\text{ Hz}$ for $N \le 20$ agents while guaranteeing frame consistency, actuator-safe saturation, and deterministic fail-safe hover under link dropouts?

### H6
A single-process `asyncio` bridge executing vectorized NumPy frame transforms, norm/yaw-rate saturation, and per-agent monotonic heartbeat watchdogs can dispatch non-blocking per-agent setpoints at $20\text{–}50\text{ Hz}$ ($\Delta t \in [0.02, 0.05]\text{ s}$) for $N \le 20$ agents with $< 1\text{ ms}$ compute overhead per tick, while isolating stalled transports via per-agent timeouts and enforcing zero-velocity hover fallback within one watchdog period.

### Alignment with Existing Simulation Contracts
From [`core/state.py`](file:///c:/bio-swarm/build/core/state.py#L20-L43) and [`INTERFACES.md`](file:///c:/bio-swarm/build/INTERFACES.md#L81-L108):
- `SimState` stores 2D planar state `pos` $(N, 2)$, `vel` $(N, 2)$, `acc` $(N, 2)$, `alive` $(N,)$, plus optional 2.5D/3D fields `altitude` $(N,)$ and `vel_z` $(N,)$ populated by [`QuadrotorEngineAdapter`](file:///c:/bio-swarm/build/core/dynamics3d.py#L206-L251).
- Default simulation timestep in [`INTERFACES.md`](file:///c:/bio-swarm/build/INTERFACES.md#L35) is `dt = 0.02` s ($50\text{ Hz}$), which naturally satisfies the $\ge 20\text{ Hz}$ ($\Delta t \le 0.05\text{ s}$) offboard setpoint requirement of PX4 (which disarms/exits offboard mode if setpoints drop below $\sim 2\text{ Hz}$) and ROS 2 velocity controllers.
- **2D vs. 2.5D mapping**:
  - When `state.vel_z is not None`, vertical velocity command is $v_z = \text{state.vel\_z}[i]$.
  - When `state.vel_z is None` (pure 2D `SwarmEngine`), $v_z = 0.0$ (altitude hold) or optional PD altitude hold $v_z = k_{z,p}(z_{\text{ref}} - z_i)$ if `state.altitude` is tracked.

---

## 2. Exact Mathematical Coordinate Transforms

### 2.1 Reference Frames
1. **Simulator & ROS 2 REP-103 World Frame (ENU)**:
   - Right-handed Cartesian frame: $+X = \text{East}$, $+Y = \text{North}$, $+Z = \text{Up}$.
   - In `SimState`: $x = \text{pos}[i, 0]$, $y = \text{pos}[i, 1]$, $z = \text{altitude}[i]$ (default $0$); $v_x = \text{vel}[i, 0]$, $v_y = \text{vel}[i, 1]$, $v_z = \text{vel\_z}[i]$ (default $0$).
2. **PX4 / MAVSDK Local Frame (NED)**:
   - Right-handed Cartesian frame: $+X = \text{North}$, $+Y = \text{East}$, $+Z = \text{Down}$.
   - `mavsdk.offboard.VelocityNedYaw(north_m_s, east_m_s, down_m_s, yaw_deg)`.
3. **ROS 2 Body Frame (FLU, optional)**:
   - Right-handed body-fixed frame per REP-103: $+X_b = \text{Forward}$, $+Y_b = \text{Left}$, $+Z_b = \text{Up}$.

### 2.2 ENU $\leftrightarrow$ NED Vector Transforms
Mapping ENU components $(x_E, y_N, z_U)^T$ to NED components $(x_N, y_E, z_D)^T$:
$$
\mathbf{r}_{\text{NED}} = P\,\mathbf{r}_{\text{ENU}}, \qquad
P = \begin{bmatrix} 0 & 1 & 0 \\ 1 & 0 & 0 \\ 0 & 0 & -1 \end{bmatrix}
$$

Properties of $P$:
- $P \in SO(3)$ ($\det(P) = +1$, $P^T = P = P^{-1}$), representing a $180^\circ$ rotation about $(1/\sqrt{2},\, 1/\sqrt{2},\, 0)^T$.
- Therefore, the inverse transform **NED $\to$ ENU** uses the exact same matrix: $\mathbf{r}_{\text{ENU}} = P\,\mathbf{r}_{\text{NED}}$.
- Applied to position, velocity, and linear acceleration:
  $$
  \begin{bmatrix} v_N \\ v_E \\ v_D \end{bmatrix} = \begin{bmatrix} v_y \\ v_x \\ -v_z \end{bmatrix}, \qquad
  \begin{bmatrix} v_x \\ v_y \\ v_z \end{bmatrix} = \begin{bmatrix} v_E \\ v_N \\ -v_D \end{bmatrix}
  $$

### 2.3 ROS 2 World ENU vs. Body FLU `geometry_msgs/Twist`
- **World-frame ENU Twist** (e.g., MAVROS `/mavros/setpoint_velocity/cmd_vel_unstamped` configured in `LOCAL_NED`→ENU world frame):
  $$
  \text{linear} = (v_x,\, v_y,\, v_z)^T, \qquad \text{angular} = (0,\, 0,\, \dot{\psi}_{\text{ENU}})^T
  $$
- **Body-frame FLU Twist** (if autopilot/controller expects `base_link` velocity at current yaw $\psi_{\text{ENU}}$):
  $$
  \begin{bmatrix} v_{\text{fwd}} \\ v_{\text{left}} \\ v_{\text{up}} \end{bmatrix}
  =
  \begin{bmatrix}
  \cos\psi_{\text{ENU}} & \sin\psi_{\text{ENU}} & 0 \\
  -\sin\psi_{\text{ENU}} & \cos\psi_{\text{ENU}} & 0 \\
  0 & 0 & 1
  \end{bmatrix}
  \begin{bmatrix} v_x \\ v_y \\ v_z \end{bmatrix}
  $$

### 2.4 Heading / Yaw & Yaw-Rate Sign Conventions
- **ROS 2 REP-103 ENU Yaw ($\psi_{\text{ENU}}$)**:
  - Measured in **radians** $\in (-\pi, \pi]$, **counter-clockwise (CCW)** about $+Z_{\text{Up}}$ from $+X_{\text{East}}$:
    $$
    \psi_{\text{ENU}} = \operatorname{atan2}(v_y, v_x)
    $$
  - Positive yaw rate $\dot{\psi}_{\text{ENU}} > 0$ rotates CCW viewed from above.
- **PX4 MAVSDK NED Yaw ($\psi_{\text{NED}}$)**:
  - Measured in **degrees** (`yaw_deg`), **clockwise (CW)** about $+Z_{\text{Down}}$ from $+X_{\text{North}}$:
    $$
    \psi_{\text{NED}} = \operatorname{wrap}_{(-\pi, \pi]}\!\left(\frac{\pi}{2} - \psi_{\text{ENU}}\right) = \operatorname{atan2}(v_E, v_N)
    $$
    $$
    \text{yaw\_deg} = \operatorname{wrap}_{[0, 360)}\!\left(\frac{180}{\pi}\,\psi_{\text{NED}}\right)
    $$
  - Inverse conversion:
    $$
    \psi_{\text{ENU}} = \operatorname{wrap}_{(-\pi, \pi]}\!\left(\frac{\pi}{2} - \frac{\pi}{180}\,\text{yaw\_deg}\right)
    $$
  - **Yaw-rate sign inversion**: Because $+Z_{\text{Down}} = -Z_{\text{Up}}$,
    $$
    \dot{\psi}_{\text{NED}} = -\dot{\psi}_{\text{ENU}}
    $$

| Cardinal Direction | $(v_E, v_N)$ | $\psi_{\text{ENU}}$ (rad / deg) | $\psi_{\text{NED}}$ (deg, $[0, 360)$) |
| :--- | :---: | :---: | :---: |
| North | $(0, +1)$ | $+\pi/2$ ($+90^\circ$) | $0^\circ$ |
| East | $(+1, 0)$ | $0$ ($0^\circ$) | $90^\circ$ |
| South | $(0, -1)$ | $-\pi/2$ ($-90^\circ$) | $180^\circ$ |
| West | $(-1, 0)$ | $\pi$ ($180^\circ$) | $270^\circ$ |

---

## 3. Saturation, Deadband & Safety Filtering

Before any command reaches a transport, each agent $i \in \{0, \dots, N-1\}$ passes through a deterministic safety filter:

1. **Alive & Finiteness Guard**:
   - If `not state.alive[i]` or `not np.all(np.isfinite(vel_i))`: emit zero-velocity hover $(0, 0, 0)$ with $\dot{\psi} = 0$ and held yaw $\psi_{\text{prev}, i}$.
2. **Horizontal & Vertical Velocity Saturation**:
   - Planar speed clamp preserving heading:
     $$
     \| (v_x, v_y) \|_2 > v_{\max, xy} \implies (v_x, v_y) \leftarrow \frac{v_{\max, xy}}{\|(v_x, v_y)\|_2}\,(v_x, v_y)
     $$
   - Vertical speed clamp:
     $$
     v_z \leftarrow \operatorname{clip}(v_z,\, -v_{\max, z},\, +v_{\max, z})
     $$
3. **Low-Speed Heading Deadband**:
   - When $\|(v_x, v_y)\|_2 < v_{\text{yaw\_min}}$ (e.g., $0.2\text{ m/s}$), $\operatorname{atan2}(v_y, v_x)$ is ill-conditioned; hold $\psi_{\text{des}} = \psi_{\text{prev}, i}$ and set $\dot{\psi}_{\text{ENU}} = 0$.
4. **Shortest-Arc Yaw-Rate Saturation**:
   - Compute wrapped angular error $\Delta\psi = \operatorname{atan2}(\sin(\psi_{\text{des}} - \psi_{\text{prev}}),\, \cos(\psi_{\text{des}} - \psi_{\text{prev}}))$.
   - Clamp step change: $\Delta\psi_{\text{clamped}} = \operatorname{clip}(\Delta\psi,\, -\dot{\psi}_{\max}\Delta t,\, +\dot{\psi}_{\max}\Delta t)$.
   - Update $\psi_{\text{cmd}} = \operatorname{wrap}_{(-\pi, \pi]}(\psi_{\text{prev}} + \Delta\psi_{\text{clamped}})$ and $\dot{\psi}_{\text{ENU}} = \Delta\psi_{\text{clamped}} / \Delta t$.

---

## 4. Per-Agent Heartbeat Watchdog & Hover Fallback

Each agent $i$ maintains a `WatchdogState` (`INIT`, `NOMINAL`, `HOVER_FALLBACK`, `OFFLINE`) driven by `time.monotonic()`:
- **Heartbeat Update**: Whenever valid telemetry arrives from agent $i$'s transport, `last_heartbeat[i] = now` and consecutive valid count increments.
- **Per-Agent Timeout**: If `now - last_heartbeat[i] > heartbeat_timeout_s` (default $0.30\text{ s}$, i.e., 6 ticks at $20\text{ Hz}$ or 15 ticks at $50\text{ Hz}$), agent $i$ transitions to `HOVER_FALLBACK`:
  - Output velocity is forced to $(0.0, 0.0, 0.0)$ in both ENU and NED, $\dot{\psi} = 0.0$, and `yaw_deg` holds the last valid heading.
  - Other agents $j \ne i$ remain unaffected in `NOMINAL` state.
- **Upstream Sim-Tick Watchdog**: If the bridge's `step()` loop receives no fresh `SimState` update within `cmd_timeout_s`, all $N$ agents are commanded to zero-velocity hover.
- **Recovery Hysteresis**: Agent $i$ returns from `HOVER_FALLBACK` to `NOMINAL` only after $K_{\text{recover}}$ (default $3$) consecutive valid telemetry heartbeats arrive.

---

## 5. Proposed `build/bridge/` Module Architecture

All middleware-specific packages (`rclpy`, `geometry_msgs`, `mavsdk`) are imported lazily inside concrete transport modules so that `core.*` and `build/bridge/` core logic remain 100% importable and testable without ROS 2 or PX4 installed.

```text
build/bridge/
├── __init__.py              # Public exports: BridgeConfig, SwarmBridge, transforms
├── config.py                # BridgeConfig dataclass (rate_hz >= 20, limits, timeouts)
├── types.py                 # AgentCommand, AgentTelemetry, WatchdogState
├── transforms.py            # Pure NumPy/math ENU<->NED, FLU, yaw, saturation
├── watchdog.py              # Per-agent HeartbeatWatchdog with hysteresis
├── bridge.py                # Asyncio SwarmBridge orchestrator (tick loop, gather)
└── transports/
    ├── __init__.py
    ├── base.py              # AgentTransport Protocol (connect, send_velocity, read_telemetry, close)
    ├── ros2.py              # Ros2TwistTransport (REP-103 ENU geometry_msgs/Twist)
    ├── px4.py               # Px4MavsdkTransport (MAVSDK VelocityNedYaw offboard)
    └── mock.py              # MockTransport (in-memory telemetry, latency/drop injection)
```

### Key Asyncio Design Choices (`n_agents <= 20`, $\ge 20\text{ Hz}$)
- **Bounded-Latency Dispatch**: Each tick computes all $N$ saturated commands in one vectorized NumPy pass, then dispatches via `asyncio.gather(*(asyncio.wait_for(t.send_velocity(cmd), timeout=send_timeout_s) for t, cmd in ...), return_exceptions=True)`. A single stalled socket/DDS endpoint times out independently without blocking the remaining $N-1$ agents or missing the $20\text{–}50\text{ Hz}$ deadline.
- **Lock-Free Single-Thread State**: Telemetry callbacks update per-agent slots in the `asyncio` event loop thread, avoiding OS mutex contention.
- **Rate Control**: Drift-compensated monotonic sleep (`next_tick += dt; await asyncio.sleep(max(0.0, next_tick - time.monotonic()))`).

---

## 6. Mocked-Middleware CI Test Plan (Zero Live ROS 2 / PX4 Dependency)

All tests run under standard `pytest` + `pytest-asyncio` (or `asyncio.run`) with **zero** live `ros2` daemon, DDS broker, or PX4 SITL instance:

| Test Suite | Target Module | Verification & Assertions |
| :--- | :--- | :--- |
| `test_bridge_transforms.py` | `bridge.transforms` | ENU $\leftrightarrow$ NED round-trip identity ($\|\mathbf{v} - P(P\mathbf{v})\| < 10^{-12}$); cardinal headings (N/E/S/W) match table in §2.4; yaw-rate sign inversion ($\dot{\psi}_{\text{NED}} = -\dot{\psi}_{\text{ENU}}$); body FLU rotation at $0, \pm 90^\circ, 180^\circ$. |
| `test_bridge_saturation.py` | `bridge.transforms` | Horizontal norm clamp preserves direction; vertical clamp bounds $v_z$; deadband holds previous yaw when $\|(v_x,v_y)\| < v_{\text{yaw\_min}}$; shortest-arc yaw-rate clamping across $\pm\pi$ wraparound; `alive=False` and `NaN`/`Inf` yield zero-velocity hover. |
| `test_bridge_watchdog.py` | `bridge.watchdog` | Nominal pass-through; injected clock advance $> \text{timeout}$ trips `HOVER_FALLBACK` for stalled agent only; peer agents remain `NOMINAL`; recovery requires $K_{\text{recover}}$ consecutive heartbeats. |
| `test_bridge_asyncio.py` | `bridge.bridge` + `MockTransport` | $N = 20$ agents driven from `SwarmEngine` and `QuadrotorEngineAdapter` at $50\text{ Hz}$ for $100$ ticks: verifies $\ge 20\text{ Hz}$ sustained rate, zero missed peer dispatches when 1 agent hangs (`asyncio.sleep` > `send_timeout_s`), and clean shutdown. |
| `test_bridge_adapter_stubs.py` | `transports.ros2`, `transports.px4` | Monkeypatches `sys.modules` with lightweight `rclpy`/`geometry_msgs` and `mavsdk` stubs; verifies exact field population on `Twist` (`linear.x/y/z`, `angular.z`) and `VelocityNedYaw` (`north_m_s`, `east_m_s`, `down_m_s`, `yaw_deg`). |
