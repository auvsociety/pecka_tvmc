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

## Topic map

```
xsens_mti_driver → /imu/data
                         │
                   ImuBridgeNode ──► /pecka_tvmc/sensor_data
                         │                    │
                         │           MotionControllerNode
                         │                    │  pecka_tvmc/thrust_raw
                         │                    ▼
                         │             PwmBridgeNode ──► /control/pwm ──► ESP32
                         │
              pecka_tvmc/control/command
              pecka_tvmc/control/control_mode
              pecka_tvmc/control/target_point     ──► MotionControllerNode
              pecka_tvmc/control/thrust
              pecka_tvmc/control/pid_constants
              pecka_tvmc/control/pid_limits
```

---

## Build and run

```bash
# Build
cd ~/auv_ws
colcon build --packages-select pecka_tvmc --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

# Launch full stack (composition, single process)
ros2 launch pecka_tvmc pecka_tvmc.launch.py

# Custom IMU topic
ros2 launch pecka_tvmc pecka_tvmc.launch.py imu_topic:=/xsens/imu/data

# Separate processes (easier debugging)
ros2 launch pecka_tvmc pecka_tvmc.launch.py use_composition:=false
```

---

## Terminal tools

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
