# Thruster Config Setup & PID Tuning Guide (`pecka_tvmc`)

Step-by-step field guide for verifying thruster wiring, configuring `config/config.json`, validating sensor/frame signs, and tuning all closed-loop PIDs on the AUV.

---

## 0. Pre-Flight Safety Checklist

- **Dry bench testing**: Remove propellers or keep hands and cables completely clear of thruster shrouds. Keep `thruster_test.py` PWM steps small (`1550–1600 µs`) and brief (`< 2 s` in air to avoid dry-running bearing wear).
- **Never run `thruster_test.py` and `pecka_tvmc.launch.py` simultaneously** — both publish to `/control/pwm`.
- **Emergency stop**: Pressing `r` in `thruster_test.py` / `interface.py`, `z` in `pid_tuner.py`, or killing the micro-ROS / controller node commands `1500 µs` neutral. Keep a physical ESC power cut-off switch within reach during in-water tests.
- **Watchdog behavior**:
  - `MotionControllerNode` starts in **safe state** (`0` thrust) until both IMU (`/imu/data` or `/pecka_tvmc/sensor_data`) and a setpoint (`target_point` or `thrust`) arrive.
  - If IMU stops for `> imu_timeout_sec` (default `0.5 s`) or setpoints stop for `> setpoint_timeout_sec` (default `2.0 s`), thrusters return to `1500 µs`.
  - `PwmBridgeNode` also reverts `/control/pwm` to `1500 µs` if `pecka_tvmc/thrust_raw` goes silent for `> thrust_timeout_sec` (`0.5 s`) while non-zero.

---

## 1. Phase 1 — Individual Thruster Mapping & `config/config.json`

### 1.1 Start micro-ROS Bridge Only (from `microros_ws` root)
```bash
source install/setup.bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200
```
Wait for the ESP32 agent connection confirmation. *(See [README.md](README.md) if `microros_ws` or `xsens_ws` is not built yet.)*

### 1.2 Spin Each Thruster Individually (from AUV workspace root)
In a new terminal (without `pecka_tvmc.launch.py` running):
```bash
source install/setup.bash
ros2 run pecka_tvmc thruster_test.py
```

Key controls:
- `1`–`6` (hold): spin thruster `T1..T6` at `Test PWM` (default `1600 µs`); release → `1500 µs`.
- `+` / `-`: adjust `Test PWM` by `±10 µs`.
- `f` / `b`: forward (`+`) or reverse (`-`) sequential sweep across all thrusters (press any key to abort).
- `r`: reset all thrusters to neutral; `q` or `ESC`: quit safely.

### 1.3 Record Thruster Table & Deadband
For every index `1..6` in `/control/pwm`, verify and write down:

| Index (`0`-based) | Topic Key | Physical Location on Frame | Thrust Direction at `1600 µs` (`>1500`) | ESC Deadband Threshold |
|---|---|---|---|---|
| `0` | `1` | e.g., Surge Top-Left | Forward / Backward | e.g., `1525 µs` |
| `1` | `2` | e.g., Surge Top-Right | Forward / Backward | |
| `2` | `3` | e.g., Surge Bottom-Center | Forward / Backward | |
| `3` | `4` | e.g., Heave Front-Left | Down / Up | |
| `4` | `5` | e.g., Heave Front-Right | Down / Up | |
| `5` | `6` | e.g., Heave Rear-Center | Down / Up | |

### 1.4 Update `config/config.json`
Edit `src/pecka_tvmc/config/config.json` (relative to your AUV workspace root):

1. **`thrusterSpec`**:
   - `noOfThrusters`: total thruster count (`6`).
   - `minThrust` / `maxThrust` / `fullThrust`: normalised scale (`-100` / `100` / `100`).
   - `deadbandPwm`: µs around `pwmNeutral` snapped to `1500 µs` (`25` → `1475..1525 µs`). Adjust if your ESCs start spinning earlier/later.
   - `thrustMaps`: per-thruster curve name (`"t200"` or `"t100"`), matching array length `noOfThrusters`.
2. **Global PWM bounds**:
   - `pwmMin` (`1100`), `pwmNeutral` (`1500`), `pwmMax` (`1900`), `pwmOffset` (`0`).
   - Note: `PwmBridgeNode` caps physical thrust symmetrically at `min(|map_min|, |map_max|)` so `+100` and `-100` produce equal magnitude force.
3. **`thrustVectors` (6 × 6 allocation matrix: 3 Surge + 3 Heave, no Sway)**:
   Each row defines how a `+` DoF command (`+100` max) mixes across thrusters `0..5`:
   ```json
   "thrustVectors": {
     "surge": [ 1.0,    1.0,   1.0,   0.0,   0.0,   0.0],
     "sway":  [ 0.0,    0.0,   0.0,   0.0,   0.0,   0.0],
     "heave": [ 0.0,    0.0,   0.0,   1.0,   1.0,   1.0],
     "roll":  [ 0.0,    0.0,   0.0,   0.5,  -0.5,   0.0],
     "pitch": [-0.25,  -0.25,  0.5,   0.25,  0.25, -0.5],
     "yaw":   [ 0.707, -0.707, 0.0,   0.0,   0.0,   0.0]
   }
   ```
   - **Rule of thumb for the 6-thruster triangular frame**: `sway` is all `0.0`, and `surge`, `heave`, `roll`, `pitch`, `yaw` must remain **mutually orthogonal** (dot product = `0`).
   - If a thruster pushes opposite to your chosen positive DoF direction when given `+1`, flip its sign in that row (or swap two motor leads so all signs stay clean).

Rebuild (if not already using `--symlink-install`) and run unit tests from your AUV workspace root (which also check `thrustVectors` orthogonality):
```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select pecka_tvmc --symlink-install
colcon test --packages-select pecka_tvmc
colcon test-result --verbose
```

---

## 2. Phase 2 — Open-Loop Allocation & Sensor Sign Check

### 2.1 Verify Open-Loop DoF Mixing (`interface.py`)
For dry bench testing without an IMU connected, disable the IMU watchdog via a large timeout (`>= 3600.0`) from your AUV workspace root:
```bash
source install/setup.bash
ros2 launch pecka_tvmc pecka_tvmc.launch.py imu_timeout_sec:=3600.0
```
In a second terminal (from your AUV workspace root):
```bash
source install/setup.bash
ros2 run pecka_tvmc interface.py
```
Optional third terminal to watch exact PWM values:
```bash
ros2 topic echo /control/pwm
```
Test each DoF key (`w/s` Surge, `a/d` Yaw, `z/x` Heave, `q/e` Roll, `u/i` Pitch — `Sway` is unused) and verify:
- `+surge` (`w`): all 3 Surge thrusters push backward (vehicle moves **forward** cleanly with minimal yaw/pitch drift).
- `+yaw` (`d`): the 2 Top Surge thrusters produce pure yaw torque with **no net surge**.
- `+heave` (`z`), `+roll` (`q`), `+pitch` (`u`): the 3 Heave thrusters (and Pitch trim) push in the expected vehicle-frame directions.

### 2.2 Start & Test the Xsens MTi-610 Driver, Then Verify Sign Alignment
`pecka_tvmc.launch.py` does **not** launch the Xsens IMU driver; start `ros2_xsens_mti_driver` in its own terminal from `xsens_ws`:
```bash
source install/setup.bash
ros2 launch ros2_xsens_mti_driver xsens_mti_node.launch.py
```
Test that the IMU is detected and streaming before starting the controller:
```bash
ros2 topic hz /imu/data
ros2 topic echo --once /imu/data
# Optional 3D RViz orientation test:
# ros2 launch ros2_xsens_mti_driver display.launch.py
```
*(Config lives in `src/ros2_xsens_mti_driver/param/xsens_mti_node.yaml` inside `xsens_ws` with `scan_for_devices: true`; if the IMU is not found, check USB permissions/`dialout` group or set `port` and `baudrate` explicitly.)*

Now launch the full `pecka_tvmc` stack **with watchdogs active** from your AUV workspace root:
```bash
source install/setup.bash
ros2 launch pecka_tvmc pecka_tvmc.launch.py
```
Inspect the processed Euler angles (`BEST_EFFORT` QoS):
```bash
ros2 topic echo --qos-reliability best_effort /pecka_tvmc/sensor_data
```
1. If the IMU is mounted rotated relative to `base_link`, set `imu_roll`, `imu_pitch`, `imu_yaw` (degrees) and `imu_x/y/z` (metres) in `config/imu_params.yaml`.
2. Tilt/rotate the vehicle by hand and verify **negative-feedback polarity**:
   - Positive PID gains (`kp > 0`, `kd > 0`) compute `output = kp * (target - current) - kd * d(current)/dt`.
   - When `current < target` (e.g., `target = 0°`, vehicle tilted to `-10°`), PID outputs **`+` thrust**. Confirm that commanding `+` thrust on that DoF pushes `current` **up toward `0°`**.
   - If a DoF pushes *away* from `target`, flip the sign of that DoF's row in `config/config.json` (do **not** use negative `kp`, because `kd > 0` would oppose `kp`).

---

## 3. Phase 3 — Live PID Tuning (`pid_tuner.py`)

### 3.1 Parameter Reference (`config/pid_params.yaml`)
| Parameter | Meaning | Notes |
|---|---|---|
| `kp` | Proportional gain | Immediate restoring thrust (`normalised_thrust / unit_error`) |
| `ki` | Integral gain | Removes steady-state offset (keep small; conditional anti-windup active) |
| `kd` | Derivative gain | Damps oscillation (derivative-on-measurement; no setpoint kick) |
| `ko` | Feed-forward trim | Constant bias (`-100..+100`); used on `heave` to cancel buoyancy |
| `acceptable_error` | Error deadband | Error treated as `0` inside `±acceptable_error` (`m` or `°`) |
| `derivative_n` | Derivative LP filter coeff | Higher = less filtering (`10.0` default; tune via `ros2 param set`) |
| `output_min` / `output_max` | PID thrust saturation | Normalised thrust bounds (`-100..+100`) |
| `integral_min` / `integral_max` | Integrator clamp | Caps windup contribution |

> **Note**: `Surge` and `Sway` have no underwater position feedback (`SensorData` carries `depth`, `roll`, `pitch`, `yaw` only) and are locked to `OPEN_LOOP` in `pid_tuner.py` and `interface.py`.

### 3.2 Tuning Workflow (In Water, Tethered)
Start the stack and open `pid_tuner.py` from your AUV workspace root:
```bash
source install/setup.bash
ros2 run pecka_tvmc pid_tuner.py
```

Tune **one DoF at a time** (keep all other DoFs in `OPEN_LOOP` first):

1. **Roll & Pitch** (stabilise attitude first):
   - Zero `ki = 0`, `kd = 0`; set conservative `output_min = -40`, `output_max = 40`.
   - Press `t` → set target `0.0`, then press `s` to enable `CLOSED_LOOP`.
   - Increase `kp` (`+`/`-`, or `=`/`_` for ×10 steps) until the vehicle levels crisply with slight oscillation.
   - Increase `kd` until overshoot/oscillation damps cleanly.
   - Add a small `ki` (`0.02`–`0.1`) only if steady trim offset remains.
2. **Yaw** (heading hold):
   - Set target (`t`) near current heading, enable (`s`), and tune `kp → kd → small ki`.
   - Command a `+30°` step and a cross-180° step (`175° → -175°`) to verify shortest-path turn and smooth damping.
3. **Heave** (depth hold — requires `/sensors/depth` (`std_msgs/Float32`) feeding `ImuBridgeNode` or a depth node publishing `DoF::HEAVE` to `pecka_tvmc/control/current_point`):
   - First tune **`ko` (buoyancy trim)** with `kp = ki = kd = 0` until the vehicle hovers neutrally without drifting up or down.
   - Then set `target` (`t`) to desired depth (`m`) and tune `kp → kd → small ki`.

### 3.3 Save & Persist Tuned Gains
- In `pid_tuner.py`, press `p` to export the current gains to a YAML file, or run:
  ```bash
  ros2 param dump /motion_controller
  ```
- Copy the final gains into `src/pecka_tvmc/config/pid_params.yaml` (preserving `derivative_n`), then rebuild from your AUV workspace root (or simply relaunch if built with `--symlink-install`):
  ```bash
  source /opt/ros/humble/setup.bash
  colcon build --packages-select pecka_tvmc --symlink-install
  ```

---

## 4. Quick Troubleshooting

| Symptom | Likely Cause / Fix |
|---|---|
| `ros2 topic echo /pecka_tvmc/sensor_data` prints nothing | Topic uses `BEST_EFFORT`; pass `--qos-reliability best_effort` (and verify `ros2_xsens_mti_driver` is running on `/imu/data`) |
| No `/imu/data` messages or `[WDG] IMU stale` on startup | Start `ros2 launch ros2_xsens_mti_driver xsens_mti_node.launch.py` from `xsens_ws`, verify USB/`dialout` access, or check `imu_topic` |
| Thrusters stay at `1500` when testing `interface.py` | IMU not running and `imu_timeout_sec` not `>= 3600.0`; launch with `imu_timeout_sec:=3600.0` for dry bench tests |
| `HEAVE` depth PID keeps snapping toward `0.0` | Ensure `feed_heave_from_sensor_data` is `false` (default) when depth comes from `pecka_tvmc/control/current_point` |
| Vehicle spins away instead of holding angle | Sign mismatch between IMU angle and `thrustVectors` for that DoF — flip the row sign in `config/config.json` |

