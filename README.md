# pecka_tvmc

ROS 2 Humble port of `auvsociety/tvmc` + `tvmc-msg`, merged into one package.  

---

## What changed from rose_tvmc

### Package
- Two separate ROS 1 repos merged into one `ament_cmake` package
- All nodes run in a single **composable container** (intra-process comms, one process)
- Build system: `catkin` → `colcon`, C++11 → **C++20**
- ROS 1 Dynamic Reconfigure → **ROS 2 live parameters** (`ros2 param set` while running)

### PID controller
| Problem in rose_tvmc | Fix in pecka_tvmc |
|---|---|
| Integrator winds up freely | **Conditional anti-windup** — integration pauses when output is saturated in the same direction as the error |
| Derivative spikes on every setpoint change | **Derivative-on-measurement** — differentiates the sensor value, not the error |
| No derivative filtering | **First-order LP filter** on derivative, tunable via `derivative_n` parameter |
| No error deadband | `acceptable_error` per DoF — prevents thruster chatter at steady state |
| No buoyancy compensation | `ko` feed-forward per DoF — set once to cancel steady buoyancy; integrator stays near zero |
| Hard yaw wraparound bugs | `shortestAngularPath()` handles 359°→1° correctly |

### Robustness
- **Buoyancy drift**: `ko` on the HEAVE DoF offsets net buoyancy so the integrator does not wind up holding depth
- **Thruster saturation**: when any thruster would exceed `max_thrust`, the whole vector scales uniformly — heading is preserved instead of skewing
- **ESC deadband**: ±25 µs around 1500 µs snapped to neutral before every publish — stops ESC chatter and heat

### Safety
- **Dual watchdog timers**: if IMU data or setpoints stop arriving, all thrusters go to 1500 µs (neutral). Both streams must recover before control resumes
- `PwmBridgeNode` sends all-1500 µs on startup so ESCs arm at neutral
- Node destructor sends safe state before the process exits

### QoS
- Sensor topics: `BEST_EFFORT` (low latency, drop OK)
- Command topics: `RELIABLE` depth 50 (no dropped commands)

### TF2
- Static `base_link → imu_link` broadcast at startup from mounting offset params
- Dynamic transform broadcast on every IMU message

---

## Nodes

| Node | What it does |
|---|---|
| `ImuBridgeNode` | Subscribes to `sensor_msgs/Imu` from xsens driver, converts quaternion → RPY (degrees, NED), publishes `SensorData`, feeds `CurrentPoint` to PID loop, broadcasts TF2 |
| `MotionControllerNode` | 100 Hz 6-DoF PID loop, thruster allocation, watchdog timers, all gains as live parameters |
| `PwmBridgeNode` | Converts normalised thrust (−100…+100) → PWM µs via T200/T100 CSV lookup table, publishes `Int32MultiArray` to `/control/pwm` for ESP32 |

---

## Running the stack

This package depends on a running **micro-ROS agent** to talk to the ESP32. The agent lives in a separate workspace (`~/microros_ws`) — see that workspace's own README for setup. Once both workspaces are built, run these in order.

### 1 — micro-ROS agent (separate workspace)
```bash
source ~/microros_ws/install/setup.bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200
```
Wait for it to report a connection before continuing.

### 2 — pecka_tvmc stack
```bash
source ~/auv_ws/install/setup.bash
ros2 launch pecka_tvmc pecka_tvmc.launch.py
```

### 3 — verify the ESP32 link is alive
```bash
source ~/auv_ws/install/setup.bash
ros2 topic echo /sensors/depth
```

### 4 — test thrusters
```bash
source ~/auv_ws/install/setup.bash
ros2 run pecka_tvmc thruster_test.py
```

---

## Running without watchdogs

Useful for bench testing on dry land where the IMU may not be powered, or while debugging the controller without wanting the safe-state to keep interrupting you.

The watchdogs are driven by two launch arguments: `imu_timeout_sec` and `setpoint_timeout_sec`. Set them to a very large value to effectively disable them — there is no dedicated "off" switch, so a large timeout (e.g. 1 hour) is the practical equivalent.

```bash
ros2 launch pecka_tvmc pecka_tvmc.launch.py \
  imu_timeout_sec:=3600.0 \
  setpoint_timeout_sec:=3600.0
```

Or set them live on an already-running node:
```bash
ros2 param set /motion_controller imu_timeout_sec 3600.0
ros2 param set /motion_controller setpoint_timeout_sec 3600.0
```

> **Warning:** Disabling the watchdogs means if the IMU disconnects or the ground station stops sending setpoints mid-dive, thrusters will **not** automatically go to neutral. Only do this on the bench, never during an actual deployment.

To re-enable with normal safety margins:
```bash
ros2 param set /motion_controller imu_timeout_sec 0.5
ros2 param set /motion_controller setpoint_timeout_sec 2.0
```

---

## Terminal tools

All three tools use raw-mode terminal TUI (stable redraws, no screen corruption).

### `thruster_test.py`
Publishes directly to `/control/pwm`. Hold a number key to spin that thruster; release to stop.
```bash
ros2 run pecka_tvmc thruster_test.py
```
Keys: `1`–`9` hold to test · `f`/`b` forward/backward sweep · `+`/`-` adjust PWM · `r` reset · `q` quit

### `pid_tuner.py`
Arrow-key PID tuner. Every `+`/`-` sends the updated gain to the motion controller immediately.
```bash
ros2 run pecka_tvmc pid_tuner.py
```
Keys: `←→` select DoF · `↑↓` select field · `+`/`-` adjust & send · `s`/`o` closed/open loop · `t` set target · `p`/`l` save/load YAML · `q` quit

> Surge and Sway closed-loop is blocked — no position sensor exists for those DoFs underwater.

### `interface.py`
Manual ROV controller. Hold a key to thrust; release to stop. `h`/`j`/`k`/`l` toggle depth/pitch/roll/yaw PID on the fly.
```bash
ros2 run pecka_tvmc interface.py
```

| Keys | DoF |
|---|---|
| `w`/`s` | Surge |
| `a`/`d` | Yaw |
| `z`/`x` | Heave |
| `v`/`b` | Sway |
| `q`/`e` | Roll |
| `u`/`i` | Pitch |
| `h`/`j`/`k`/`l` | Toggle Heave / Pitch / Roll / Yaw PID |
| `r` | Reset all |
| `ESC` | Quit |

> **Note:** `interface.py` uses hardcoded PID presets when toggling a PID on — it does not read `pid_params.yaml`. To use the same tuned gains as the motion controller, use `pid_tuner.py` instead, which reads live parameters from `/motion_controller` at startup.

---

## Live PID tuning

```bash
ros2 param set /motion_controller pid.heave.kp 6.0
ros2 param set /motion_controller pid.yaw.ki   0.02
ros2 param dump /motion_controller   # save current state
```

---

## Config files

| File | Purpose |
|---|---|
| `config/config.json` | Thruster count, allocation vectors, deadband, T200/T100 thrust→PWM map paths |
| `config/pid_params.yaml` | Default PID gains for all 6 DoFs, watchdog timeouts, IMU topic |
| `config/imu_params.yaml` | IMU mounting offsets (x, y, z, roll, pitch, yaw) |
| `config/t200.csv` | Blue Robotics T200 thrust (kgf) → PWM (µs) at 12 V |
| `config/t100.csv` | Blue Robotics T100 thrust (kgf) → PWM (µs) |