#!/usr/bin/env python3
import argparse, logging, os, re, select, signal, sys
import termios, threading, time, tty, yaml

import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy,
                        HistoryPolicy)

from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from std_msgs.msg       import Int32MultiArray
from pecka_tvmc.msg     import (Command, ControllerState, MultiDofThrust,
                                SensorData, TargetPoint, ThrustVector)
from pecka_tvmc.srv     import SetControlMode

# ── ANSI
R   = "\033[0m"
B   = "\033[1m"
DIM = "\033[2m"
RD  = "\033[91m"
GR  = "\033[92m"
YL  = "\033[93m"
CY  = "\033[96m"
WH  = "\033[97m"
HC  = "\033[?25l"
SC  = "\033[?25h"
CLS = "\033[2J\033[H"
HOME= "\033[H"
EL  = "\033[K"

_ANSI = re.compile(r"\033\[[0-9;?]*[mJHlh]")

def vlen(text: str) -> int:
    return len(_ANSI.sub("", text))

def s(*codes: str) -> str:
    return "".join(codes)

# ── Renderer
_render_lock = threading.Lock()

def _line(content: str, width: int) -> str:
    pad = max(0, width - vlen(content))
    return content + " " * pad + EL + "\r\n"

def _render(frame: str) -> None:
    with _render_lock:
        os.write(sys.stdout.fileno(), (HOME + frame).encode())

# ── Box builder
IW = 74      # inner visible width (between │ walls)

def _top() -> str:
    return _line(s(CY) + "┌" + "─" * IW + "┐" + R, IW + 2)

def _sep() -> str:
    return _line(s(CY) + "├" + "─" * IW + "┤" + R, IW + 2)

def _bot() -> str:
    return _line(s(CY) + "└" + "─" * IW + "┘" + R, IW + 2)

def _row(content: str) -> str:
    """Wrap content in │ borders, padding to IW inner width."""
    pad = max(0, IW - 1 - vlen(content))
    return _line(s(CY) + "│" + R + " " + content + " " * pad + s(CY) + "│" + R, IW + 2)

# ── DoF definitions
SURGE, SWAY, HEAVE, ROLL, PITCH, YAW = 0, 1, 2, 3, 4, 5
DOF_KEYS     = ["surge", "sway", "heave", "roll", "pitch", "yaw"]
DOF_NAMES    = ["SURGE", "SWAY",  "HEAVE", "ROLL",  "PITCH", "YAW"]
DOF_UNITS    = ["N",     "N",     "m",     "°",     "°",     "°"]
DOF_FEEDBACK = [False,   False,   True,    True,    True,    True]
DOF_COUNT    = 6

PID_FIELD_KEYS = (
    "kp", "ki", "kd", "ko", "acceptable_error",
    "output_min", "output_max", "integral_min", "integral_max",
)

# Fallback presets (overridden by config/pid_params.yaml)
_DEFAULT_PID_PRESETS: dict[int, dict[str, float]] = {
    HEAVE: {"kp": 12.0, "ki": 1.2,  "kd": 4.0,  "ko": 18.0, "acceptable_error": 0.03,
            "output_min": -100.0, "output_max": 100.0, "integral_min": -30.0, "integral_max": 30.0},
    ROLL:  {"kp": 2.0,  "ki": 0.05, "kd": 0.3,  "ko": 0.0,  "acceptable_error": 1.5,
            "output_min": -80.0,  "output_max": 80.0,  "integral_min": -15.0, "integral_max": 15.0},
    PITCH: {"kp": 2.5,  "ki": 0.05, "kd": 0.4,  "ko": 0.0,  "acceptable_error": 1.5,
            "output_min": -80.0,  "output_max": 80.0,  "integral_min": -15.0, "integral_max": 15.0},
    YAW:   {"kp": 6.0,  "ki": 0.15, "kd": 0.8,  "ko": 0.0,  "acceptable_error": 1.0,
            "output_min": -100.0, "output_max": 100.0, "integral_min": -25.0, "integral_max": 25.0},
}
_DEFAULT_PID_TARGETS: dict[int, float] = {
    HEAVE: 0.24,
    PITCH: 0.0,
    ROLL:  0.0,
    YAW:  75.0,
}


def resolve_pid_params_path(explicit_path: "str | None" = None) -> "str | None":
    """Locate pid_params.yaml from explicit arg, env var, share dir, or repo tree."""
    candidates: list[str] = []
    if explicit_path:
        candidates.append(os.path.expanduser(explicit_path))
    env_path = os.environ.get("PECKA_PID_PARAMS")
    if env_path:
        candidates.append(os.path.expanduser(env_path))
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.append(os.path.join(
            get_package_share_directory("pecka_tvmc"), "config", "pid_params.yaml"))
    except Exception:
        pass
    candidates.append(os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
        "config", "pid_params.yaml"))

    for path in candidates:
        if path and os.path.isfile(path):
            return os.path.realpath(path)
    return candidates[0] if explicit_path else None


def load_pid_presets(
    yaml_path: "str | None" = None,
) -> "tuple[dict[int, dict[str, float]], dict[int, float], str | None]":
    """Load per-DoF PID gains/limits (and optional targets) from pid_params.yaml."""
    presets = {d: dict(vals) for d, vals in _DEFAULT_PID_PRESETS.items()}
    targets = dict(_DEFAULT_PID_TARGETS)
    resolved = resolve_pid_params_path(yaml_path)
    if not resolved or not os.path.isfile(resolved):
        return presets, targets, None

    with open(resolved, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}

    pid_block = (
        data.get("motion_controller", {})
            .get("ros__parameters", {})
            .get("pid", {})
    )
    if not isinstance(pid_block, dict):
        raise ValueError(f"Expected dict at motion_controller.ros__parameters.pid in {resolved}")

    for dof, key in enumerate(DOF_KEYS):
        sect = pid_block.get(key)
        if not isinstance(sect, dict):
            continue
        for field in PID_FIELD_KEYS:
            if field in sect:
                presets[dof][field] = float(sect[field])
        if "target" in sect and dof in targets:
            targets[dof] = float(sect["target"])

    return presets, targets, resolved


def wrap_deg_180(angle: float) -> float:
    return (angle + 180.0) % 360.0 - 180.0


# ── Manual thrust defaults & key maps
DEFAULT_MANUAL_THRUST = 50.0
CRUISE_STEP           = 15.0
THRUST_MAG_STEP       = 5.0
DEPTH_JOG_STEP        = 0.02
YAW_JOG_STEP          = 5.0

# Hold-to-thrust keys map (dof, sign) scaled by active manual_thrust magnitude
KEY_HOLD_SIGN: dict[str, tuple[int, float]] = {
    "w": (SURGE,  1.0),  "s": (SURGE, -1.0),
    "a": (YAW,   -1.0),  "d": (YAW,    1.0),
    "z": (HEAVE,  1.0),  "x": (HEAVE, -1.0),
    "q": (ROLL,   1.0),  "e": (ROLL,  -1.0),
    "u": (PITCH,  1.0),  "i": (PITCH, -1.0),
}
KEY_CRUISE_STEP: dict[str, tuple[int, float]] = {
    "W": (SURGE,  CRUISE_STEP),
    "S": (SURGE, -CRUISE_STEP),
    "A": (YAW,   -CRUISE_STEP),
    "D": (YAW,    CRUISE_STEP),
}
KEY_PID: dict[str, int] = {
    "h": HEAVE, "j": PITCH, "k": ROLL, "l": YAW,
}
KEY_TARGET_JOG: dict[str, tuple[int, float]] = {
    "[": (HEAVE, -DEPTH_JOG_STEP),
    "]": (HEAVE,  DEPTH_JOG_STEP),
    ",": (YAW,   -YAW_JOG_STEP),
    ".": (YAW,    YAW_JOG_STEP),
}


class ManualCommandState:
    """Pure-Python state tracker for simultaneous multi-DoF held + cruise commands."""

    def __init__(self, hold_grace_sec: float = 0.65, manual_thrust: float = DEFAULT_MANUAL_THRUST):
        self.hold_grace_sec = hold_grace_sec
        self.manual_thrust = max(5.0, min(100.0, float(manual_thrust)))
        self.held_keys: dict[str, float] = {}     # key -> expiry monotonic time
        self.held_cmd: list[float] = [0.0] * DOF_COUNT
        self.cruise_cmd: list[float] = [0.0] * DOF_COUNT

    def press_hold(self, ch: str, now: float) -> "tuple[int, float]":
        dof, sign = KEY_HOLD_SIGN[ch]
        val = sign * self.manual_thrust
        self.held_keys[ch] = now + self.hold_grace_sec
        self.held_cmd[dof] = val
        return dof, val

    def step_cruise(self, ch: str) -> "tuple[int, float]":
        dof, delta = KEY_CRUISE_STEP[ch]
        val = max(-100.0, min(100.0, self.cruise_cmd[dof] + delta))
        if abs(val) < 1e-4:
            val = 0.0
        self.cruise_cmd[dof] = val
        return dof, val

    def adjust_magnitude(self, delta: float) -> float:
        self.manual_thrust = max(5.0, min(100.0, self.manual_thrust + delta))
        for ch, (dof, sign) in KEY_HOLD_SIGN.items():
            if ch in self.held_keys:
                self.held_cmd[dof] = sign * self.manual_thrust
        return self.manual_thrust

    def expire_keys(self, now: float) -> "list[int]":
        expired = [k for k, until in self.held_keys.items() if now > until]
        released_dofs: list[int] = []
        for k in expired:
            del self.held_keys[k]
            dof = KEY_HOLD_SIGN[k][0]
            still_same = any(
                KEY_HOLD_SIGN[ok][0] == dof
                for ok in self.held_keys
                if ok in KEY_HOLD_SIGN
            )
            if not still_same:
                self.held_cmd[dof] = 0.0
                released_dofs.append(dof)
        return released_dofs

    def clear_manual(self) -> None:
        self.held_keys.clear()
        self.held_cmd = [0.0] * DOF_COUNT
        self.cruise_cmd = [0.0] * DOF_COUNT

    def effective_vector(self) -> "list[float]":
        out = [0.0] * DOF_COUNT
        for d in range(DOF_COUNT):
            if abs(self.held_cmd[d]) > 1e-4:
                out[d] = self.held_cmd[d]
            else:
                out[d] = self.cruise_cmd[d]
        return out

    def active_hold_dofs(self, now: float) -> "set[int]":
        return {
            KEY_HOLD_SIGN[k][0]
            for k, u in self.held_keys.items()
            if now < u and k in KEY_HOLD_SIGN
        }


# ── Keyboard
class KB:
    def __init__(self):
        self._fd  = sys.stdin.fileno()
        self._old = termios.tcgetattr(self._fd)

    def __enter__(self):
        tty.setraw(self._fd)
        return self

    def __exit__(self, *_):
        termios.tcsetattr(self._fd, termios.TCSADRAIN, self._old)

    def read(self, timeout: float) -> "str|None":
        r, _, _ = select.select([sys.stdin], [], [], timeout)
        if not r:
            return None
        ch = sys.stdin.read(1)
        if ch == "\x1b":
            r2, _, _ = select.select([sys.stdin], [], [], 0.02)
            if r2:
                try: sys.stdin.read(4)
                except Exception: pass
                return None          # arrow / function sequence — swallow
            return "ESC"             # bare ESC → quit
        return ch


# ── Controller node
class ROVController(Node):

    def __init__(self, pid_params_path: "str | None" = None):
        super().__init__("rov_controller")

        self._lock            = threading.Lock()
        self._running         = True
        self._pid_params_arg  = pid_params_path
        self._pid_yaml_path:  "str | None" = None
        self._pid_presets     = {d: dict(v) for d, v in _DEFAULT_PID_PRESETS.items()}
        self._pid_targets     = dict(_DEFAULT_PID_TARGETS)

        self._manual          = ManualCommandState()
        self._pid_on          = [False] * DOF_COUNT  # closed-loop flags
        self._override_on     = [False] * DOF_COUNT  # manual-over-PID active flags
        self._ctrl_dof_thrust = [0.0]   * DOF_COUNT  # latest ControllerState.dof_thrust
        self._has_ctrl_state  = False

        # Live sensor data
        self._depth   = 0.0
        self._roll    = 0.0
        self._pitch   = 0.0
        self._yaw     = 0.0
        self._thrust_fb: list[float] = []
        self._pwm_fb:    list[int]   = []

        ok, detail = self._reload_pid_presets()
        if ok and self._pid_yaml_path:
            self._status = (f"Ready ({os.path.basename(self._pid_yaml_path)}) — "
                            f"W/S cruise + a/d yaw | h/j/k/l PID | SPACE stop")
        else:
            self._status = f"Ready (fallback PID: {detail}) — W/S cruise | h/j/k/l PID"

        sensor_qos = QoSProfile(
            depth=10,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        cmd_qos = QoSProfile(
            depth=50,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        # ── Publishers
        self._pub_multi  = self.create_publisher(
            MultiDofThrust, "/pecka_tvmc/multi_dof_thrust", cmd_qos)
        self._pub_target = self.create_publisher(
            TargetPoint, "/pecka_tvmc/target_point", cmd_qos)
        self._pub_cmd    = self.create_publisher(
            Command, "/pecka_tvmc/command", cmd_qos)

        # ── Service / parameter clients
        self._cli_mode   = self.create_client(
            SetControlMode, "/pecka_tvmc/set_control_mode")
        self._cli_params = self.create_client(
            SetParameters, "/motion_controller/set_parameters")

        # ── Subscribers
        self.create_subscription(
            ThrustVector, "/pecka_tvmc/thrust",     self._on_thrust,  sensor_qos)
        self.create_subscription(
            Int32MultiArray, "/control/pwm",        self._on_pwm,     sensor_qos)
        self.create_subscription(
            SensorData, "/pecka_tvmc/sensor_data",
            self._on_sensor_data, sensor_qos)
        self.create_subscription(
            ControllerState, "/pecka_tvmc/controller_state",
            self._on_controller_state, sensor_qos)

        self._timer_pid_keepalive = self.create_timer(0.3, self._pid_keepalive_cb)
        self._pub_zero_thrust()

    def _pid_keepalive_cb(self):
        """Re-publish TargetPoint for non-overridden active PIDs to keep watchdog fed."""
        if not self._running:
            return
        with self._lock:
            active = [
                (d, self._pid_targets[d])
                for d in range(DOF_COUNT)
                if self._pid_on[d] and not self._override_on[d] and d in self._pid_targets
            ]
        for dof, tgt in active:
            self._pub_target.publish(TargetPoint(dof=dof, target=float(tgt)))

    # ── Subscriber callbacks
    def _on_sensor_data(self, msg: SensorData):
        with self._lock:
            self._depth = msg.depth
            self._roll  = msg.roll
            self._pitch = msg.pitch
            self._yaw   = msg.yaw

    def _on_thrust(self, msg: ThrustVector):
        with self._lock:
            self._thrust_fb = list(msg.thrust) if msg.thrust else []

    def _on_pwm(self, msg: Int32MultiArray):
        with self._lock:
            self._pwm_fb = list(msg.data)

    def _on_controller_state(self, msg: ControllerState):
        with self._lock:
            self._has_ctrl_state = True
            for d in range(DOF_COUNT):
                is_closed = (int(msg.modes[d]) == SetControlMode.Request.CLOSED_LOOP)
                self._pid_on[d] = is_closed
                self._override_on[d] = bool(msg.override_active[d])
                self._ctrl_dof_thrust[d] = float(msg.dof_thrust[d])
                if is_closed and d in self._pid_targets:
                    self._pid_targets[d] = float(msg.targets[d])

    # ── Atomic multi-DoF publishing
    def _publish_multi_vec(self, vec: "list[float]") -> None:
        msg = MultiDofThrust()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.thrust = [float(v) for v in vec]
        msg.active_mask = MultiDofThrust.ALL_MASK
        msg.clear_unmasked = True
        self._pub_multi.publish(msg)

    def _pub_zero_thrust(self):
        """Send zero MultiDofThrust message atomically across all DoFs."""
        with self._lock:
            self._manual.clear_manual()
            vec = self._manual.effective_vector()
        self._publish_multi_vec(vec)

    def _pub_thrust_now(self):
        """Publish the effective multi-DoF command vector atomically."""
        with self._lock:
            vec = self._manual.effective_vector()
        self._publish_multi_vec(vec)

    def jog_target(self, dof: int, delta: float) -> None:
        if not DOF_FEEDBACK[dof]:
            return
        with self._lock:
            if not self._pid_on[dof]:
                self._status = f"  Enable {DOF_NAMES[dof]} PID before jogging target"
                return
            cur = self._pid_targets.get(dof, 0.0)
            nxt = cur + delta
            if dof == HEAVE:
                nxt = max(0.0, nxt)
            else:
                nxt = wrap_deg_180(nxt)
            self._pid_targets[dof] = nxt
            self._status = f"✓ {DOF_NAMES[dof]} target -> {nxt:+.2f}{DOF_UNITS[dof]}"
        self._pub_target.publish(TargetPoint(dof=dof, target=float(nxt)))

    # ── PID
    def _reload_pid_presets(self) -> "tuple[bool, str]":
        try:
            presets, targets, loaded_path = load_pid_presets(self._pid_params_arg)
        except Exception as exc:
            return False, str(exc)
        if not loaded_path:
            return False, "pid_params.yaml not found"
        with self._lock:
            self._pid_presets   = presets
            self._pid_targets   = targets
            self._pid_yaml_path = loaded_path
        return True, loaded_path

    # ── Service helpers (safe with background rclpy.spin thread)
    @staticmethod
    def _call_client(client, req, timeout: float = 0.5) -> bool:
        if not client.service_is_ready():
            return False
        done = threading.Event()
        fut = client.call_async(req)
        fut.add_done_callback(lambda _f: done.set())
        return done.wait(timeout=timeout) and fut.exception() is None

    def _set_pid_params(self, dof: int, preset: dict[str, float]) -> bool:
        pfx = f"pid.{DOF_KEYS[dof]}."
        req = SetParameters.Request()
        req.parameters = [
            Parameter(
                name=pfx + field,
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE,
                    double_value=float(preset[field]),
                ),
            )
            for field in PID_FIELD_KEYS
        ]
        return self._call_client(self._cli_params, req)

    def _set_control_mode(self, dof: int, mode: int, apply_all: bool = False) -> bool:
        req = SetControlMode.Request(dof=dof, mode=mode, apply_all=apply_all)
        return self._call_client(self._cli_mode, req)

    def pid_enable(self, dof: int):
        if not DOF_FEEDBACK[dof]:
            self._status = (f"✗ {DOF_NAMES[dof]} has no position feedback — "
                            f"closed-loop blocked")
            return

        with self._lock:
            self._manual.cruise_cmd[dof] = 0.0
            self._manual.held_cmd[dof]   = 0.0
            vec = self._manual.effective_vector()
        self._publish_multi_vec(vec)

        ok, detail = self._reload_pid_presets()
        with self._lock:
            preset = dict(self._pid_presets.get(dof, {}))
            tgt    = self._pid_targets.get(dof)

        if not preset or tgt is None:
            self._status = f"✗ No PID preset for {DOF_NAMES[dof]}"
            return

        params_ok = self._set_pid_params(dof, preset)
        self._pub_target.publish(TargetPoint(dof=dof, target=float(tgt)))
        mode_ok = self._set_control_mode(dof, SetControlMode.Request.CLOSED_LOOP)

        if not mode_ok:
            self._status = "✗ /pecka_tvmc/set_control_mode unavailable"
            return

        with self._lock:
            self._pid_on[dof] = True
            self._override_on[dof] = False
        if ok and params_ok:
            self._status = (f"✓ {DOF_NAMES[dof]} PID ON "
                            f"(kp={preset['kp']:g}, ko={preset['ko']:g}, tgt={tgt:g})")
        else:
            self._status = f"✓ {DOF_NAMES[dof]} PID ON ({detail})"

    def pid_disable(self, dof: int):
        self._set_control_mode(dof, SetControlMode.Request.OPEN_LOOP)
        with self._lock:
            self._pid_on[dof] = False
            self._override_on[dof] = False
            self._manual.cruise_cmd[dof] = 0.0
            self._manual.held_cmd[dof]   = 0.0
        self._status = f"✓ {DOF_NAMES[dof]} PID disabled"

    def pid_toggle(self, dof: int):
        if self._pid_on[dof]:
            self.pid_disable(dof)
        else:
            self.pid_enable(dof)

    def zero_manual_keep_pid(self):
        self._pub_zero_thrust()
        with self._lock:
            self._status = "✓ Manual/cruise zeroed (active PIDs still holding)"

    def reset_all(self):
        c = Command()
        c.command = Command.RESET_THRUSTERS
        self._pub_cmd.publish(c)
        self._set_control_mode(0, SetControlMode.Request.OPEN_LOOP, apply_all=True)
        with self._lock:
            self._manual.clear_manual()
            self._pid_on          = [False] * DOF_COUNT
            self._override_on     = [False] * DOF_COUNT
            self._ctrl_dof_thrust = [0.0]   * DOF_COUNT
            self._status          = "✓ All thrusters reset, all PIDs off"
        self._pub_zero_thrust()

    # ── Frame builder
    def _frame(self) -> str:
        now = time.monotonic()
        with self._lock:
            manual_vec      = self._manual.effective_vector()
            cruise_vec      = list(self._manual.cruise_cmd)
            active_dofs     = self._manual.active_hold_dofs(now)
            manual_mag      = self._manual.manual_thrust
            pid_on          = list(self._pid_on)
            override_on     = list(self._override_on)
            ctrl_dof_thr    = list(self._ctrl_dof_thrust)
            has_ctrl_state  = self._has_ctrl_state
            pid_presets     = {d: dict(v) for d, v in self._pid_presets.items()}
            pid_targets     = dict(self._pid_targets)
            depth           = self._depth
            roll            = self._roll
            pitch           = self._pitch
            yaw             = self._yaw
            thrust_fb       = list(self._thrust_fb)
            pwm_fb          = list(self._pwm_fb)
            status          = self._status

        out = []

        # ── Header
        out.append(_top())
        out.append(_row(
            s(CY, B) + "  pecka_tvmc  ─  Multi-DoF ROV Controller" + R +
            s(DIM) + f"   [step={manual_mag:.0f}%]" + R
        ))
        out.append(_sep())

        # ── DoF status table
        out.append(_row(
            s(DIM) +
            f"{'DoF':<6}  {'Mode':<8}  {'Thrust':>8}  "
            f"{'Target':>8}  {'Current':>8}  {'PID':<6}" +
            R
        ))
        out.append(_row(s(DIM) + "-" * 66 + R))

        for i in range(DOF_COUNT):
            mc_val = manual_vec[i]
            cr_val = cruise_vec[i]
            is_pid = pid_on[i]
            is_ovr = is_pid and (override_on[i] or abs(mc_val) > 1e-4)
            is_act = (i in active_dofs)
            is_crs = (not is_act) and (abs(cr_val) > 1e-4)
            fb     = DOF_FEEDBACK[i]

            name_p = f"{DOF_NAMES[i]:<6}"                 # 6

            if i == SWAY:
                mode_p = "UNUSED  "                        # 8
            elif is_ovr:
                mode_p = "OVR+PID "                        # 8
            elif is_pid:
                mode_p = "CLOSED  "                        # 8
            elif is_act:
                mode_p = "MANUAL  "                        # 8
            elif is_crs:
                mode_p = "CRUISE  "                        # 8
            else:
                mode_p = "OPEN    "                        # 8

            if i == SWAY:
                thr_p = "  (n/a) "                        # 8
            elif is_ovr or is_act or is_crs:
                thr_p = f"{mc_val:>+8.1f}"                # 8
            elif is_pid and has_ctrl_state:
                thr_p = f"{ctrl_dof_thr[i]:>+7.1f}P"     # 8
            elif is_pid:
                thr_p = " (PID)  "                        # 8
            else:
                thr_p = f"{mc_val:>+8.1f}"                # 8

            if not fb:
                tgt_p = "     n/a"                        # 8
                cur_p = "     n/a"                        # 8
            else:
                cur_map = {HEAVE: depth, ROLL: roll, PITCH: pitch, YAW: yaw}
                tgt_v = pid_targets.get(i, 0.0)
                cur_v = cur_map.get(i, 0.0)
                tgt_p = f"{tgt_v:>+8.3f}"                # 8
                cur_p = f"{cur_v:>+8.3f}"                # 8

            if not fb:
                pid_p = "n/a   "                          # 6
            elif is_ovr:
                pid_p = "◎ OVR "                          # 6
            elif is_pid:
                pid_p = "◉ ON  "                          # 6
            else:
                pid_p = "○ OFF "                          # 6

            name_c = s(B, YL) if (is_act or is_crs or is_ovr or is_pid) else s(DIM)

            if is_ovr:
                mode_c = CY
            elif is_pid:
                mode_c = GR
            elif is_act or is_crs:
                mode_c = YL
            else:
                mode_c = DIM

            if is_ovr or is_act or is_crs:
                thr_c = GR if mc_val > 0 else (RD if mc_val < 0 else YL)
            elif is_pid:
                thr_c = GR
            else:
                thr_c = DIM

            tgt_c = CY
            if not fb:
                cur_c = DIM
            elif is_pid:
                dband = pid_presets.get(i, {}).get("acceptable_error", 1.0)
                err = wrap_deg_180(tgt_v - cur_v) if i in (ROLL, PITCH, YAW) else (tgt_v - cur_v)
                cur_c = GR if abs(err) <= dband else WH
            else:
                cur_c = WH

            pid_c = CY if is_ovr else (GR if is_pid else DIM)

            row = (s(name_c) + name_p + R + "  " +
                   s(mode_c) + mode_p + R + "  " +
                   s(thr_c)  + thr_p  + R + "  " +
                   s(tgt_c)  + tgt_p  + R + "  " +
                   s(cur_c)  + cur_p  + R + "  " +
                   s(pid_c)  + pid_p  + R)
            out.append(_row(row))

        out.append(_sep())

        # ── Sensor data
        out.append(_row(
            s(DIM) + "Depth"    + R + f" {depth:>+8.3f} m   " +
            s(DIM) + "Roll"     + R + f" {roll:>+7.2f}  " +
            s(DIM) + "Pitch"    + R + f" {pitch:>+7.2f}  " +
            s(DIM) + "Yaw"      + R + f" {yaw:>+8.2f}"
        ))
        if thrust_fb:
            thr_str = "  ".join(f"{t:>+6.1f}" for t in thrust_fb[:8])
            out.append(_row(s(DIM) + "Thrust" + R + "  " + thr_str))
        if pwm_fb:
            pwm_str = "  ".join(f"{p:>4d}" for p in pwm_fb[:8])
            out.append(_row(s(DIM) + "PWM   " + R + "  " + pwm_str))

        out.append(_sep())

        # ── Key legend
        def lk(k: str) -> str: return s(YL, B) + f"[{k}]" + R

        out.append(_row(
            lk("w/s") + " Surge  " + lk("W/S") + " Cruise±15  " +
            lk("a/d") + " Yaw  "   + lk("A/D") + " YawCruise  " +
            lk("z/x") + " Heave"
        ))
        out.append(_row(
            lk("q/e") + " Roll   " + lk("u/i") + " Pitch      " +
            lk("[/]") + " Depth±0.02  " + lk(",/.") + " Yaw±5°  " +
            lk("+/-") + " Mag"
        ))
        out.append(_row(
            lk("h/j/k/l") + " PID (H/P/R/Y)   " +
            lk("SPACE") + " Stop manual   " + lk("r") + " Reset   " + lk("ESC") + " Quit"
        ))
        out.append(_sep())

        # ── Status
        sc = GR if status.startswith("✓") else (RD if status.startswith("✗") else (CY if status.startswith("◎") else YL))
        out.append(_row(s(sc) + status[: IW - 2] + R))
        out.append(_bot())

        for _ in range(4):
            out.append(EL + "\r\n")

        return "".join(out)

    # ── Main loop
    def run(self) -> None:
        dt              = 1.0 / 15.0   # 15 Hz keepalive + UI refresh
        last_draw       = 0.0
        last_keepalive  = 0.0

        os.write(sys.stdout.fileno(), (CLS + HC).encode())

        with KB() as kb:
            while self._running and rclpy.ok():
                ch  = kb.read(timeout=dt)
                now = time.monotonic()

                if ch is not None:
                    if ch in ("ESC", "\x03", "\x04"):
                        break

                    elif ch in KEY_HOLD_SIGN:
                        with self._lock:
                            dof, val = self._manual.press_hold(ch, now)
                            is_pid = self._pid_on[dof]
                            vec = self._manual.effective_vector()
                            tag = "OVR+PID" if is_pid else ("FWD" if val > 0 else "REV")
                            self._status = (
                                f"{'◎' if is_pid else ' '} {DOF_NAMES[dof]} {tag} "
                                f"@ {val:+.0f} — release to {'capture' if is_pid else 'stop'}"
                            )
                        self._publish_multi_vec(vec)

                    elif ch in KEY_CRUISE_STEP:
                        with self._lock:
                            dof, val = self._manual.step_cruise(ch)
                            is_pid = self._pid_on[dof]
                            vec = self._manual.effective_vector()
                            self._status = (
                                f"✓ {DOF_NAMES[dof]} cruise -> {val:+.0f} "
                                f"({'override+PID' if is_pid else 'SPACE to stop'})"
                            )
                        self._publish_multi_vec(vec)

                    elif ch in KEY_TARGET_JOG:
                        dof, delta = KEY_TARGET_JOG[ch]
                        self.jog_target(dof, delta)

                    elif ch in ("+", "="):
                        with self._lock:
                            mag = self._manual.adjust_magnitude(THRUST_MAG_STEP)
                            vec = self._manual.effective_vector()
                            self._status = f"✓ Hold thrust magnitude -> {mag:.0f}%"
                        self._publish_multi_vec(vec)

                    elif ch in ("-", "_"):
                        with self._lock:
                            mag = self._manual.adjust_magnitude(-THRUST_MAG_STEP)
                            vec = self._manual.effective_vector()
                            self._status = f"✓ Hold thrust magnitude -> {mag:.0f}%"
                        self._publish_multi_vec(vec)

                    elif ch == " ":
                        self.zero_manual_keep_pid()

                    elif ch in ("v", "b", "V", "B"):
                        with self._lock:
                            self._status = "  SWAY is unused in the 6-thruster config"

                    elif ch in KEY_PID:
                        self.pid_toggle(KEY_PID[ch])

                    elif ch in ("r", "R"):
                        self.reset_all()

                # Release hold keys whose grace window has expired (preserve cruise)
                changed = False
                with self._lock:
                    released = self._manual.expire_keys(now)
                    if released:
                        changed = True
                        vec = self._manual.effective_vector()
                        if not self._manual.held_keys:
                            if any(abs(v) > 1e-4 for v in self._manual.cruise_cmd):
                                self._status = "Held key released — cruise still active (SPACE to stop)"
                            elif any(self._pid_on):
                                self._status = "Released — PID holding captured setpoints"
                            else:
                                self._status = "Released — all neutral"
                if changed:
                    self._publish_multi_vec(vec)

                # Re-publish active multi-DoF command periodically to feed per-DoF TTL
                if now - last_keepalive >= dt:
                    with self._lock:
                        vec = self._manual.effective_vector()
                        has_active = any(abs(v) > 1e-4 for v in vec)
                    if has_active:
                        self._publish_multi_vec(vec)
                    last_keepalive = now

                if now - last_draw >= dt:
                    _render(self._frame())
                    last_draw = now

        self._running = False
        self.reset_all()
        os.write(sys.stdout.fileno(), (SC + "\r\n").encode())

    def destroy_node(self):
        self._running = False
        try:
            self._pub_cmd.publish(Command(command=Command.RESET_THRUSTERS))
            self._pub_zero_thrust()
        except Exception:
            pass
        super().destroy_node()


# ── Entry point
def main():
    parser = argparse.ArgumentParser(description="pecka_tvmc manual ROV controller")
    parser.add_argument(
        "--pid-params",
        default=None,
        help="Optional path to pid_params.yaml (defaults to package config/pid_params.yaml)",
    )
    args, ros_args = parser.parse_known_args()

    logging.disable(logging.CRITICAL)
    os.environ["RCUTILS_LOGGING_BUFFERED_STREAM"] = "1"
    os.environ["RCUTILS_LOG_SEVERITY_THRESHOLD"]  = "FATAL"

    rclpy.init(args=[sys.argv[0], *ros_args])
    node = ROVController(pid_params_path=args.pid_params)

    def _sig(_s, _f): node._running = False
    signal.signal(signal.SIGINT,  _sig)
    signal.signal(signal.SIGTERM, _sig)

    spin_t = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_t.start()

    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()
        spin_t.join(timeout=2.0)
        print("Goodbye.")


if __name__ == "__main__":
    main()
