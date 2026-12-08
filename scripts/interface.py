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
from pecka_tvmc.msg     import Command, SensorData, TargetPoint, Thrust, ThrustVector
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
IW = 70      # inner visible width (between │ walls)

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
    SURGE: {"kp": 2.0, "ki": 0.1,  "kd": 0.05, "ko": 0.0, "acceptable_error": 0.05,
            "output_min": -100.0, "output_max": 100.0, "integral_min": -30.0, "integral_max": 30.0},
    SWAY:  {"kp": 2.0, "ki": 0.1,  "kd": 0.05, "ko": 0.0, "acceptable_error": 0.05,
            "output_min": -100.0, "output_max": 100.0, "integral_min": -30.0, "integral_max": 30.0},
    HEAVE: {"kp": 5.0, "ki": 0.5,  "kd": 0.2,  "ko": 5.0, "acceptable_error": 0.02,
            "output_min": -80.0,  "output_max": 80.0,  "integral_min": -20.0, "integral_max": 20.0},
    ROLL:  {"kp": 1.5, "ki": 0.05, "kd": 0.1,  "ko": 0.0, "acceptable_error": 1.0,
            "output_min": -60.0,  "output_max": 60.0,  "integral_min": -15.0, "integral_max": 15.0},
    PITCH: {"kp": 1.5, "ki": 0.05, "kd": 0.1,  "ko": 0.0, "acceptable_error": 1.0,
            "output_min": -60.0,  "output_max": 60.0,  "integral_min": -15.0, "integral_max": 15.0},
    YAW:   {"kp": 3.0, "ki": 0.1,  "kd": 0.15, "ko": 0.0, "acceptable_error": 0.5,
            "output_min": -80.0,  "output_max": 80.0,  "integral_min": -20.0, "integral_max": 20.0},
}
_DEFAULT_PID_TARGETS: dict[int, float] = {
    HEAVE: 0.43,
    PITCH: 0.0,
    ROLL:  0.0,
    YAW:   0.0,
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

# ── Manual thrust magnitude
MANUAL_THRUST = 50.0

# ── Key maps
KEY_THRUST: dict[str, tuple[int, float]] = {
    "w": (SURGE,  MANUAL_THRUST),  "s": (SURGE, -MANUAL_THRUST),
    "a": (YAW,   -MANUAL_THRUST),  "d": (YAW,    MANUAL_THRUST),
    "z": (HEAVE,  MANUAL_THRUST),  "x": (HEAVE, -MANUAL_THRUST),
    "q": (ROLL,   MANUAL_THRUST),  "e": (ROLL,  -MANUAL_THRUST),
    "u": (PITCH,  MANUAL_THRUST),  "i": (PITCH, -MANUAL_THRUST),
}
KEY_PID: dict[str, int] = {
    "h": HEAVE, "j": PITCH, "k": ROLL, "l": YAW,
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

        self._thrust_cmd = [0.0] * DOF_COUNT   # commanded thrust per DoF
        self._pid_on     = [False] * DOF_COUNT  # closed-loop flags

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
                            f"hold key to thrust | h/j/k/l PID")
        else:
            self._status = f"Ready (fallback PID: {detail}) — hold key | h/j/k/l PID"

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
        self._pub_thrust = self.create_publisher(
            Thrust, "/pecka_tvmc/thrust_cmd", cmd_qos)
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

        self._timer_pid_keepalive = self.create_timer(0.3, self._pid_keepalive_cb)
        self._pub_zero_thrust()

    def _pid_keepalive_cb(self):
        """Re-publish TargetPoint for active PIDs so MotionController setpoint watchdog stays fed."""
        if not self._running:
            return
        with self._lock:
            active = [
                (d, self._pid_targets[d])
                for d in range(DOF_COUNT)
                if self._pid_on[d] and d in self._pid_targets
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

    # ── Thrust
    def _pub_zero_thrust(self):
        """Send zero Thrust message for every DoF."""
        with self._lock:
            self._thrust_cmd = [0.0] * DOF_COUNT
        for dof in range(DOF_COUNT):
            msg = Thrust()
            msg.dof    = dof
            msg.thrust = 0.0
            self._pub_thrust.publish(msg)

    def _pub_thrust_now(self):
        """Publish the current _thrust_cmd for every DoF (no reset)."""
        with self._lock:
            snapshot = list(self._thrust_cmd)
        for dof, val in enumerate(snapshot):
            msg = Thrust()
            msg.dof    = dof
            msg.thrust = float(val)
            self._pub_thrust.publish(msg)

    def set_thrust(self, dof: int, value: float):
        if self._pid_on[dof]:
            return
        with self._lock:
            self._thrust_cmd[dof] = value
        msg = Thrust()
        msg.dof    = dof
        msg.thrust = float(value)
        self._pub_thrust.publish(msg)

    def release_thrust(self, dof: int):
        with self._lock:
            self._thrust_cmd[dof] = 0.0
        msg = Thrust()
        msg.dof    = dof
        msg.thrust = 0.0
        self._pub_thrust.publish(msg)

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

        # Zero manual thrust for this DoF only before handing over to PID
        self.release_thrust(dof)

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
            self._status = f"✗ /pecka_tvmc/set_control_mode unavailable"
            return

        with self._lock:
            self._pid_on[dof] = True
        if ok and params_ok:
            self._status = (f"✓ {DOF_NAMES[dof]} PID enabled "
                            f"(kp={preset['kp']:g}, ki={preset['ki']:g}, "
                            f"kd={preset['kd']:g}, tgt={tgt:g})")
        else:
            self._status = f"✓ {DOF_NAMES[dof]} PID enabled ({detail})"

    def pid_disable(self, dof: int):
        self._set_control_mode(dof, SetControlMode.Request.OPEN_LOOP)
        with self._lock:
            self._pid_on[dof] = False
        self._status = f"✓ {DOF_NAMES[dof]} PID disabled"

    def pid_toggle(self, dof: int):
        if self._pid_on[dof]:
            self.pid_disable(dof)
        else:
            self.pid_enable(dof)

    def reset_all(self):
        c = Command()
        c.command = Command.RESET_THRUSTERS
        self._pub_cmd.publish(c)
        self._set_control_mode(0, SetControlMode.Request.OPEN_LOOP, apply_all=True)
        with self._lock:
            self._thrust_cmd = [0.0] * DOF_COUNT
            self._pid_on     = [False] * DOF_COUNT
            self._status     = "✓ All thrusters reset, all PIDs off"
        self._pub_zero_thrust()

    # ── Frame builder
    def _frame(self, held_keys: "dict[str, float]") -> str:
        with self._lock:
            thrust_cmd  = list(self._thrust_cmd)
            pid_on      = list(self._pid_on)
            pid_presets = {d: dict(v) for d, v in self._pid_presets.items()}
            pid_targets = dict(self._pid_targets)
            depth       = self._depth
            roll        = self._roll
            pitch       = self._pitch
            yaw         = self._yaw
            thrust_fb   = list(self._thrust_fb)
            pwm_fb      = list(self._pwm_fb)
            status      = self._status

        now = time.monotonic()
        active_dofs = {KEY_THRUST[k][0]
                       for k, u in held_keys.items()
                       if now < u and k in KEY_THRUST}

        out = []

        # ── Header
        out.append(_top())
        out.append(_row(s(CY, B) + "  pecka_tvmc  ─  ROV Controller" + R))
        out.append(_sep())

        # ── DoF status table
        out.append(_row(
            s(DIM) +
            f"{'DoF':<6}  {'Mode':<8}  {'Thrust':>8}  "
            f"{'Target':>8}  {'Current':>8}  {'PID':<6}" +
            R
        ))
        out.append(_row(s(DIM) + "-" * 62 + R))

        for i in range(DOF_COUNT):
            tc    = thrust_cmd[i]
            is_pid = pid_on[i]
            is_act = (i in active_dofs)
            fb     = DOF_FEEDBACK[i]

            # ── Plain-text column strings (widths are exact)
            name_p = f"{DOF_NAMES[i]:<6}"                 # 6

            if i == SWAY:
                mode_p = "UNUSED  "                        # 8 (no sway thrusters)
            elif is_pid:
                mode_p = "CLOSED  "                        # 8
            elif is_act:
                mode_p = "MANUAL  "                        # 8
            else:
                mode_p = "OPEN    "                        # 8

            if i == SWAY:
                thr_p = "  (n/a) "                        # 8
            elif is_pid:
                thr_p = " (PID)  "                        # 8
            else:
                thr_p = f"{tc:>+8.1f}"                    # 8

            if not fb:
                tgt_p = "     n/a"                        # 8
                cur_p = "     n/a"                        # 8
            else:
                cur_map = {HEAVE: depth, ROLL: roll,
                           PITCH: pitch, YAW:  yaw}
                tgt_v = pid_targets.get(i, 0.0)
                cur_v = cur_map.get(i, 0.0)
                tgt_p = f"{tgt_v:>+8.3f}"                # 8
                cur_p = f"{cur_v:>+8.3f}"                # 8

            if not fb:
                pid_p = "n/a   "                          # 6
            elif is_pid:
                pid_p = "◉ ON  "                          # 6
            else:
                pid_p = "○ OFF "                          # 6

            # ── Colour each column then concatenate
            name_c = s(B, YL) if (is_act or is_pid) else s(DIM)

            if is_pid:
                mode_c = GR
            elif is_act:
                mode_c = YL
            else:
                mode_c = DIM

            if is_pid:
                thr_c = DIM
            elif is_act:
                thr_c = GR if tc > 0 else (RD if tc < 0 else YL)
            else:
                thr_c = DIM

            tgt_c = CY
            if not fb:
                cur_c = DIM
            elif is_pid:
                dband = pid_presets.get(i, {}).get("acceptable_error", 1.0)
                err = (tgt_v - cur_v + 180.0) % 360.0 - 180.0 if i in (ROLL, PITCH, YAW) else (tgt_v - cur_v)
                cur_c = GR if abs(err) <= dband else WH
            else:
                cur_c = WH

            pid_c = GR if is_pid else DIM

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
            lk("w/s") + " Surge    " + lk("a/d") + " Yaw    " +
            lk("z/x") + " Heave"))
        out.append(_row(
            lk("q/e") + " Roll     " + lk("u/i") + " Pitch"))
        out.append(_row(
            lk("h") + " Heave PID   " + lk("j") + " Pitch PID   " +
            lk("k") + " Roll PID    " + lk("l") + " Yaw PID"))
        out.append(_row(
            lk("r") + " Reset all    " + lk("ESC") + " Quit"))
        out.append(_sep())

        # ── Status
        sc = GR if status.startswith("✓") else (RD if status.startswith("✗") else YL)
        out.append(_row(s(sc) + status[: IW - 2] + R))
        out.append(_bot())

        for _ in range(4):
            out.append(EL + "\r\n")

        return "".join(out)

    # ── Main loop
    def run(self) -> None:
        held_keys:      dict[str, float] = {}
        HOLD_GRACE      = 0.65   # > typical 500 ms OS initial key-repeat delay
        dt              = 1.0 / 12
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

                    elif ch in KEY_THRUST:
                        dof, val = KEY_THRUST[ch]
                        held_keys[ch] = now + HOLD_GRACE
                        if self._pid_on[dof]:
                            self._status = (f"  {DOF_NAMES[dof]} is in PID mode — "
                                            f"manual thrust blocked")
                        else:
                            self.set_thrust(dof, val)
                            self._status = (
                                f"  {DOF_NAMES[dof]} "
                                f"{'FWD' if val > 0 else 'REV'} "
                                f"@ {MANUAL_THRUST:.0f} — release to stop")

                    elif ch in ("v", "b", "V", "B"):
                        self._status = "  SWAY is unused in the 6-thruster config"

                    elif ch in KEY_PID:
                        self.pid_toggle(KEY_PID[ch])

                    elif ch in ("r", "R"):
                        held_keys.clear()
                        self.reset_all()

                # Release keys whose grace window has expired
                expired = [k for k, until in held_keys.items() if now > until]
                for k in expired:
                    del held_keys[k]
                    if k in KEY_THRUST:
                        still_same_dof = any(
                            KEY_THRUST[ok][0] == KEY_THRUST[k][0]
                            for ok in held_keys if ok in KEY_THRUST
                        )
                        if not still_same_dof:
                            self.release_thrust(KEY_THRUST[k][0])
                if expired and not any(k in KEY_THRUST for k in held_keys):
                    self._status = "Released — all neutral"

                # Re-publish thrust for still-held keys periodically
                # so the motion_controller setpoint watchdog doesn't fire
                if now - last_keepalive >= dt:
                    for k, until in held_keys.items():
                        if now < until and k in KEY_THRUST:
                            dof, val = KEY_THRUST[k]
                            if not self._pid_on[dof]:
                                self.set_thrust(dof, val)
                    last_keepalive = now

                if now - last_draw >= dt:
                    _render(self._frame(held_keys))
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
