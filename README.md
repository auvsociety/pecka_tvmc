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
- **ESP32 watchdog keepalive**: `PwmBridgeNode` suppresses redundant unchanged `/control/pwm` traffic while publishing a `0.15 s` (`pwm_keepalive_sec`) heartbeat whenever thrusters are non-zero so the ESP32 thruster timeout never fires during steady holds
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
| `ImuBridgeNode` | Subscribes to `/imu/data` (`sensor_msgs/Imu`) and `/sensors/depth` (`std_msgs/Float32`), converts quaternion → RPY (degrees, NED), publishes unified `/pecka_tvmc/sensor_data`, broadcasts TF2 |
| `MotionControllerNode` | Subscribes to `/pecka_tvmc/sensor_data`, runs 100 Hz 6-DoF PID loop + thruster allocation, publishes `/pecka_tvmc/thrust` (`ThrustVector`), exposes `/pecka_tvmc/set_control_mode` + ROS 2 PID params |
| `PwmBridgeNode` | Subscribes to `/pecka_tvmc/thrust`, converts normalised thrust (−100…+100) → PWM µs via T200/T100 CSV lookup table, publishes `Int32MultiArray` to `/control/pwm` for ESP32 |

### ROS 2 Topics, Service & Parameters
| Interface | Type | Direction |
|---|---|---|
| `/imu/data` | `sensor_msgs/Imu` | Xsens driver → `imu_bridge` |
| `/sensors/depth` | `std_msgs/Float32` | ESP32 → `imu_bridge` |
| `/pecka_tvmc/sensor_data` | `pecka_tvmc/SensorData` | `imu_bridge` → `motion_controller` & tools |
| `/pecka_tvmc/thrust_cmd` | `pecka_tvmc/Thrust` | Tools / mission → `motion_controller` |
| `/pecka_tvmc/target_point` | `pecka_tvmc/TargetPoint` | Tools / mission → `motion_controller` |
| `/pecka_tvmc/command` | `pecka_tvmc/Command` | Tools / mission → `motion_controller` |
| `/pecka_tvmc/thrust` | `pecka_tvmc/ThrustVector` | `motion_controller` → `pwm_bridge` & tools |
| `/control/pwm` | `std_msgs/Int32MultiArray` | `pwm_bridge` (or `thruster_test.py`) → ESP32 |
| `/pecka_tvmc/set_control_mode` | `pecka_tvmc/srv/SetControlMode` | Set DoF `CLOSED_LOOP` / `OPEN_LOOP` |
| `/motion_controller` params | ROS 2 parameters | Live PID gains/limits (`pid.<dof>.*`) |

---

## External Driver & Workspace Setup

All commands below assume you run them from the root of the respective ROS 2 workspace using relative paths (no hardcoded home or workspace directory names).

### Serial / USB Permissions (one-time)
```bash
sudo usermod -aG dialout "$USER"   # log out and back in for group change to take effect
```

### micro-ROS Agent (`microros_ws`, separate workspace)
```bash
mkdir -p microros_ws/src && cd microros_ws
source /opt/ros/humble/setup.bash
git clone -b humble https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup
rosdep update && rosdep install --from-paths src --ignore-src -y
colcon build && source install/local_setup.bash
ros2 run micro_ros_setup create_agent_ws.sh
ros2 run micro_ros_setup build_agent.sh
```

### Xsens MTi Driver (`xsens_ws`, separate workspace)
Clone the `auvsociety` fork (already patched for Ubuntu 22.04 / JetPack 6 `glibc ≥ 2.34` `StandardThread` scan hangs, `/dev/serial/by-id/...` symlink resolution, and FTDI `0403:6015` detection):
```bash
mkdir -p xsens_ws/src && cd xsens_ws
source /opt/ros/humble/setup.bash
git clone https://github.com/auvsociety/ros2_xsens_mti_driver.git src/ros2_xsens_mti_driver
rosdep install --from-paths src --ignore-src -y
colcon build --packages-select ros2_xsens_mti_driver --symlink-install
```

**On the Jetson Orin (when both ESP32 and Xsens are plugged in)**:
- `src/ros2_xsens_mti_driver/param/xsens_mti_node.yaml` is pre-configured with `scan_for_devices: false`, `baudrate: 115200`, and the bot's persistent `/dev/serial/by-id/...` FTDI symlink so it never collides with `/dev/ttyUSB0`/`/dev/ttyUSB1` or probes the ESP32 port.
- If you swap the IMU USB cable/adapter, check `ls -l /dev/serial/by-id/` and update `port:` in `src/ros2_xsens_mti_driver/param/xsens_mti_node.yaml` (or set `scan_for_devices: true`).
- *(If Ubuntu `brltty` is installed and claims the FTDI adapter, remove it: `sudo apt remove brltty`.)*

### Build & Test `pecka_tvmc` (from your AUV workspace root)
```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select pecka_tvmc --symlink-install
colcon test --packages-select pecka_tvmc
colcon test-result --verbose
```
Use `--symlink-install` so edits to `config/` (`config.json`, `pid_params.yaml`, `imu_params.yaml`), `launch/`, and `scripts/*.py` take effect immediately without rebuilding (restart the launched nodes to reload updated parameters/scripts). If switching an already-built workspace from a regular build to `--symlink-install`, clean the existing package build/install directories once first:
```bash
rm -rf build/pecka_tvmc install/pecka_tvmc
colcon build --packages-select pecka_tvmc --symlink-install
```

---

## Running the stack

`pecka_tvmc.launch.py` starts `imu_bridge`, `motion_controller`, and `pwm_bridge`, and expects two external hardware drivers running in separate workspaces:
- **micro-ROS agent** (`microros_ws`) — ESP32 PWM & depth bridge
- **Xsens MTi-610/MTi-630 IMU driver** (`xsens_ws`, package `ros2_xsens_mti_driver`) — publishes `/imu/data` (`pecka_tvmc.launch.py` does **not** launch it automatically)

Run these in separate terminals in order (each from its workspace root):

### 1 — micro-ROS agent (from `microros_ws`)
Use the ESP32's persistent `/dev/serial/by-id/...` symlink on the bot so it never collides with the Xsens IMU:
```bash
source install/setup.bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/serial/by-id/<ESP32_SERIAL_ID> -b 115200
# Or if only the ESP32 is on ttyUSB0:
# ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200
```
Wait for it to report a connection before continuing.

### 2 — Xsens MTi IMU driver (from `xsens_ws`)
```bash
source install/setup.bash
ros2 launch ros2_xsens_mti_driver xsens_mti_node.launch.py
```
Verify the IMU is detected and publishing `/imu/data` (`src/ros2_xsens_mti_driver/param/xsens_mti_node.yaml`):
```bash
ros2 topic hz /imu/data
ros2 topic echo --once /imu/data
# If testing locally on one machine while other ROS 2 nodes exist on the LAN, isolate with:
# ROS_LOCALHOST_ONLY=1 ros2 topic echo --once /imu/data
# Optional 3D orientation visualisation in RViz:
# ros2 launch ros2_xsens_mti_driver display.launch.py
```

### 3 — `pecka_tvmc` stack (from your AUV workspace root)
```bash
source install/setup.bash
ros2 launch pecka_tvmc pecka_tvmc.launch.py
```
*(If your Xsens node publishes under a namespace or different topic, pass `imu_topic:=/your/imu/topic`.)*

### 4 — verify sensor links are alive (from your AUV workspace root)
```bash
source install/setup.bash
ros2 topic echo /sensors/depth
ros2 topic echo --qos-reliability best_effort /pecka_tvmc/sensor_data
```

### 5 — test thrusters (standalone — stop `pecka_tvmc.launch.py` first)
```bash
source install/setup.bash
ros2 run pecka_tvmc thruster_test.py
```

For full thruster configuration and PID tuning steps, see [THRUSTER_AND_PID_GUIDE.md](THRUSTER_AND_PID_GUIDE.md).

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
Keys: `1`–`6` hold to test · `f`/`b` forward/backward sweep · `+`/`-` adjust PWM · `r` reset · `q` quit

### `pid_tuner.py`
Arrow-key PID tuner. Every `+`/`-` sends the updated gain to the motion controller immediately.
```bash
ros2 run pecka_tvmc pid_tuner.py
```
Keys: `←→` select DoF · `↑↓` select field · `+`/`-` adjust & send · `s`/`o` closed/open loop · `t` set target · `p`/`l` save/load YAML · `q` quit

> Surge and Sway closed-loop is blocked — no position sensor exists for those DoFs underwater.

### `interface.py`
Multi-DoF manual ROV controller. Supports simultaneous Surge + Yaw + active PIDs, plus `override_capture` when nudging a PID-controlled DoF (`h`/`j`/`k`/`l` reload `config/pid_params.yaml` on toggle).
```bash
ros2 run pecka_tvmc interface.py
```

| Keys | Action |
|---|---|
| `w`/`s`, `W`/`S` | Surge hold / Surge cruise step ±15% (stays latched while steering) |
| `a`/`d`, `A`/`D` | Yaw hold / Yaw cruise step ±15% |
| `z`/`x`, `q`/`e`, `u`/`i` | Heave / Roll / Pitch hold (`OVR+PID` when PID is ON; captures depth/angle on release) |
| `[`/`]`, `,`/`.` | Jog active PID target: Heave ±0.02 m / Yaw ±5° |
| `+`/`-` | Adjust hold-key thrust step (default 50%) |
| `h`/`j`/`k`/`l` | Toggle Heave / Pitch / Roll / Yaw PID |
| `SPACE` | Zero all manual & cruise thrusts (active PIDs stay ON) |
| `r` / `ESC` | Reset all thrusters & PIDs / Quit |

> **Note:** The vehicle uses a 6-thruster triangular configuration (3 Surge + 3 Heave, no Sway). Both `config/config.json` (allocation matrix, deadband, thrust maps) and `config/pid_params.yaml` (PID gains and limits) apply when using `interface.py` (`h`/`j`/`k`/`l` reload `config/pid_params.yaml` on toggle). For interactive live gain tuning and YAML export, use `pid_tuner.py`.

### `mission_sm.py`
Autonomous finite-state machine mission built on `python-statemachine` (`pip install python-statemachine` if not already installed; `WAIT_FOR_SENSORS` → `ARM_AND_STABILIZE` → `DIVE` → `SWIM_OUT` → `SETTLE_BEFORE_TURN` → `TURN_180_CW` → `SWIM_BACK` → `HOLD_POSITION_DEPTH`) with live pose/depth/PWM logging and automatic safe-stop on exit or telemetry loss:
```bash
ros2 run pecka_tvmc mission_sm.py --depth 0.50 --surge-thrust 35.0 --swim-time 6.0
```
Common options: `--depth-tol`, `--turn-rate`, `--cw-sign` (`+1` NED / `-1` ENU), `--hold-time` (`0` holds until Ctrl-C), `--no-load-pid-yaml`.

### `timed_run.py`
Simple timed run using `python-statemachine` (`HEAVE_HOLD_INIT` → `SURGE_1` (10 s) → `YAW_TURN` (2 s) → `SURGE_2` (6 s) → `HOLD_HEAVE`), keeping Heave PID active while executing open-loop Surge/Yaw legs. Timings and thrusts can be edited at the top of [scripts/timed_run.py](scripts/timed_run.py) or via CLI flags:
```bash
ros2 run pecka_tvmc timed_run.py --depth 0.22 --surge1-time 10 --yaw-time 2 --surge2-time 6
```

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
| `config/pid_params.yaml` | Default PID gains for feedback DoFs (`heave`, `roll`, `pitch`, `yaw`) and watchdog timeouts |
| `config/imu_params.yaml` | IMU mounting offsets (x, y, z, roll, pitch, yaw) |
| `config/t200.csv` | Blue Robotics T200 thrust (kgf) → PWM (µs) at 12 V |
| `config/t100.csv` | Blue Robotics T100 thrust (kgf) → PWM (µs) |