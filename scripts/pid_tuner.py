#!/usr/bin/env python3
# =============================================================================
# pecka_tvmc — pid_tuner.py
# Interactive terminal PID tuner that talks directly to the
# pecka_tvmc MotionControllerNode via its ROS2 topics and parameters.
#
# Features:
#   • Live display of all 6 DoF PID states (gains + limits + output)
#   • Arrow-key navigation between DoFs and fields
#   • +/– to increment/decrement the selected field
#   • s – set closed-loop mode for selected DoF (begins PID control)
#   • o – set open-loop mode  for selected DoF
#   • t – set target for selected DoF (prompts for value)
#   • z – zero / reset PID for selected DoF
#   • a – apply all current gain values via ros2 param set
#   • p – save current gains to a YAML file
#   • l – load gains from a YAML file
#   • q – quit
#
# NOTE — Surge & Sway closed-loop:
#   SensorData carries only depth/roll/pitch/yaw.  There is no position
#   sensor for surge or sway (no DVL, no USBL, GPS doesn't work underwater),
#   so their PID feedback path is permanently open.  Closed-loop is blocked
#   for those two DoFs to prevent integrator wind-up on a phantom error.
#
# Subscribes:
#   /pecka_tvmc/sensor_data (SensorData)   — live current values
#   /pecka_tvmc/thrust      (ThrustVector) — live per-thruster output
#
# Publishes:
#   /pecka_tvmc/target_point    (TargetPoint)
#   /pecka_tvmc/command         (Command)
#
# Services / Parameters:
#   /pecka_tvmc/set_control_mode      (SetControlMode)
#   /motion_controller/get_parameters (GetParameters)
#   /motion_controller/set_parameters (SetParameters)
# =============================================================================

import datetime, logging, math, os, re, select, signal, sys
import termios, threading, time, tty, yaml

import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy,
                        HistoryPolicy)

from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from pecka_tvmc.msg import Command, SensorData, TargetPoint, ThrustVector
from pecka_tvmc.srv import SetControlMode

# ── Kill ALL logging before anything else ────────────────────────────────────
logging.disable(logging.CRITICAL)
os.environ["RCUTILS_LOGGING_BUFFERED_STREAM"] = "1"
os.environ["RCUTILS_LOG_SEVERITY_THRESHOLD"]  = "FATAL"

# ── ANSI ─────────────────────────────────────────────────────────────────────
R   = "\033[0m"       # reset
B   = "\033[1m"       # bold
DIM = "\033[2m"
RD  = "\033[91m"      # red
GR  = "\033[92m"      # green
YL  = "\033[93m"      # yellow
BL  = "\033[94m"      # blue
MG  = "\033[95m"      # magenta
CY  = "\033[96m"      # cyan
WH  = "\033[97m"      # white
BG  = "\033[44m"      # bg blue (selection highlight)
HC  = "\033[?25l"     # hide cursor
SC  = "\033[?25h"     # show cursor
CLS = "\033[2J\033[H" # clear screen + home (used once at start)
HOME= "\033[H"        # home only (used every redraw)
EL  = "\033[K"        # erase to end of line (appended to EVERY line)

_ANSI = re.compile(r"\033\[[0-9;?]*[mJHlh]")

def vlen(text: str) -> int:
    """Visible length of a string (strips ANSI codes)."""
    return len(_ANSI.sub("", text))

def s(*codes: str) -> str:
    """Join ANSI codes."""
    return "".join(codes)

# ── Renderer ──────────────────────────────────────────────────────────────────
# In raw mode \n does NOT send CR.  Every line must end with \r\n.
# Every line must also end with EL (\033[K) BEFORE the \r\n so that
# any old content to the right of our box is erased.
#
# We build the entire frame as one bytes object and write it in one
# os.write() call so the spin thread can never interleave.

_render_lock = threading.Lock()

def _line(content: str) -> str:
    """Append EL and end with \\r\\n (raw-mode safe)."""
    return content + EL + "\r\n"

def _render(frame: str) -> None:
    with _render_lock:
        os.write(sys.stdout.fileno(), (HOME + frame).encode())

# ── DoF definitions ───────────────────────────────────────────────────────────
DOF_NAMES    = ["SURGE", "SWAY", "HEAVE", "ROLL", "PITCH", "YAW"]
DOF_UNITS    = ["m",     "m",    "m",     "°",    "°",     "°"]
DOF_COUNT    = 6
# Surge & Sway have no position sensor — closed-loop PID is not possible.
DOF_FEEDBACK = [False,   False,  True,    True,   True,    True]

# Fields shown per DoF (in display order)
GAIN_FIELDS  = ["kp", "ki", "kd", "ko", "acceptable_error"]
LIMIT_FIELDS = ["output_min", "output_max", "integral_min", "integral_max"]
ALL_FIELDS   = GAIN_FIELDS + LIMIT_FIELDS

# Labels — plain strings; the frame builder pads them to 20 chars via :<20
FIELD_LABELS = {
    "kp":               "Kp",
    "ki":               "Ki",
    "kd":               "Kd",
    "ko":               "Ko (offset)",
    "acceptable_error": "Deadband",
    "output_min":       "Output Min",
    "output_max":       "Output Max",
    "integral_min":     "Integral Min",
    "integral_max":     "Integral Max",
}

# Step sizes when pressing +/-
FIELD_STEP = {
    "kp":               0.1,
    "ki":               0.01,
    "kd":               0.01,
    "ko":               0.5,
    "acceptable_error": 0.01,
    "output_min":       1.0,
    "output_max":       1.0,
    "integral_min":     1.0,
    "integral_max":     1.0,
}

# Default values (will be overwritten by live param reads)
DEFAULT_GAINS: dict = {
    "kp": 1.0, "ki": 0.0, "kd": 0.0, "ko": 0.0, "acceptable_error": 0.01,
    "output_min": -100.0, "output_max": 100.0,
    "integral_min": -50.0, "integral_max": 50.0,
}


# ── Keyboard (raw, non-blocking) ──────────────────────────────────────────────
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
        raw_data = os.read(self._fd, 8).decode('utf-8', errors='ignore')

        # Map escape sequences to names
        mapping = {
            "\x1b[A": "UP",
            "\x1b[B": "DOWN",
            "\x1b[C": "RIGHT",
            "\x1b[D": "LEFT",
            "\x1b":   "ESC"
        }

        return mapping.get(raw_data, raw_data)


# ── State per DoF ─────────────────────────────────────────────────────────────
class DoFState:
    def __init__(self):
        self.gains: dict[str, float] = dict(DEFAULT_GAINS)
        self.mode: int    = SetControlMode.Request.OPEN_LOOP
        self.target: float = 0.0
        self.current: float = 0.0
        self.output: float  = 0.0
        self.modified: bool = False

    def set_field(self, field: str, value: float):
        self.gains[field] = value
        self.modified = True


# ── Main tuner node ───────────────────────────────────────────────────────────
class PidTuner(Node):

    def __init__(self):
        super().__init__("pid_tuner")

        self._dof_state: list[DoFState] = [DoFState() for _ in range(DOF_COUNT)]
        self._selected_dof   = 0
        self._selected_field = 0
        self._status         = "Ready"
        self._running        = True
        self._lock           = threading.Lock()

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

        # ── Publishers ────────────────────────────────────────────────────
        self._pub_target = self.create_publisher(
            TargetPoint, "/pecka_tvmc/target_point", cmd_qos)
        self._pub_cmd    = self.create_publisher(
            Command, "/pecka_tvmc/command", cmd_qos)

        # ── Service / parameter clients ───────────────────────────────────
        self._cli_mode       = self.create_client(
            SetControlMode, "/pecka_tvmc/set_control_mode")
        self._cli_get_params = self.create_client(
            GetParameters, "/motion_controller/get_parameters")
        self._cli_set_params = self.create_client(
            SetParameters, "/motion_controller/set_parameters")

        # ── Subscribers ───────────────────────────────────────────────────
        self._sub_sensor = self.create_subscription(
            SensorData, "/pecka_tvmc/sensor_data",
            self._on_sensor_data, sensor_qos)
        self._sub_thrust = self.create_subscription(
            ThrustVector, "/pecka_tvmc/thrust",
            self._on_thrust_vector, sensor_qos)

        self._timer_pid_keepalive = self.create_timer(0.3, self._pid_keepalive_cb)
        self._try_load_params()

    def _pid_keepalive_cb(self):
        """Re-publish TargetPoint for closed-loop DoFs so MotionController setpoint watchdog stays fed."""
        if not self._running:
            return
        with self._lock:
            active = [
                (d, self._dof_state[d].target)
                for d in range(DOF_COUNT)
                if self._dof_state[d].mode == SetControlMode.Request.CLOSED_LOOP
            ]
        for dof, tgt in active:
            self._pub_target.publish(TargetPoint(dof=dof, target=float(tgt)))

    # ── Subscriber callbacks ──────────────────────────────────────────────────
    def _on_sensor_data(self, msg: SensorData):
        with self._lock:
            self._dof_state[2].current = msg.depth
            self._dof_state[3].current = msg.roll
            self._dof_state[4].current = msg.pitch
            self._dof_state[5].current = msg.yaw
            # Surge (0) and Sway (1) have no position sensor — left at 0.0

    def _on_thrust_vector(self, msg: ThrustVector):
        if msg.thrust:
            with self._lock:
                total = sum(abs(t) for t in msg.thrust)
                per   = total / DOF_COUNT
                for d in range(DOF_COUNT):
                    self._dof_state[d].output = per

    # ── Parameter & service helpers ───────────────────────────────────────────
    @staticmethod
    def _call_threaded(client, req, timeout: float = 0.6) -> bool:
        if not client.service_is_ready():
            return False
        done = threading.Event()
        fut = client.call_async(req)
        fut.add_done_callback(lambda _f: done.set())
        return done.wait(timeout=timeout) and fut.exception() is None

    def _try_load_params(self):
        dof_keys = ["surge", "sway", "heave", "roll", "pitch", "yaw"]
        names = [f"pid.{k}.{f}" for k in dof_keys for f in ALL_FIELDS]
        if not self._cli_get_params.wait_for_service(timeout_sec=1.5):
            self._status = "Using default gains (/motion_controller not found)"
            return
        req = GetParameters.Request(names=names)
        fut = self._cli_get_params.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=1.5)
        if not fut.done() or fut.result() is None:
            self._status = "Using default gains (param read timed out)"
            return
        idx = 0
        for i in range(DOF_COUNT):
            for field in ALL_FIELDS:
                val = fut.result().values[idx]
                idx += 1
                if val.type == ParameterType.PARAMETER_DOUBLE:
                    self._dof_state[i].gains[field] = float(val.double_value)
        self._status = "Loaded live params from /motion_controller"

    # ── Publishers & service actions ──────────────────────────────────────────
    def _build_dof_params(self, dof: int) -> list[Parameter]:
        dof_keys = ["surge", "sway", "heave", "roll", "pitch", "yaw"]
        pfx = f"pid.{dof_keys[dof]}."
        g = self._dof_state[dof].gains
        return [
            Parameter(
                name=pfx + field,
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE,
                    double_value=float(g[field]),
                ),
            )
            for field in ALL_FIELDS
        ]

    def send_gains(self, dof: int):
        req = SetParameters.Request(parameters=self._build_dof_params(dof))
        ok = self._call_threaded(self._cli_set_params, req)
        g = self._dof_state[dof].gains
        if ok:
            self._dof_state[dof].modified = False
            self._status = (
                f"✓ Sent {DOF_NAMES[dof]} gains  "
                f"Kp={g['kp']:.3f} Ki={g['ki']:.3f} Kd={g['kd']:.3f}"
            )
        else:
            self._status = f"✗ Failed sending {DOF_NAMES[dof]} params"

    def send_all_gains(self):
        params = []
        for d in range(DOF_COUNT):
            params.extend(self._build_dof_params(d))
        req = SetParameters.Request(parameters=params)
        if self._call_threaded(self._cli_set_params, req):
            for d in range(DOF_COUNT):
                self._dof_state[d].modified = False
            self._status = "✓ All gains sent"
        else:
            self._status = "✗ Failed sending all gains"

    def set_mode(self, dof: int, mode: int):
        if mode == SetControlMode.Request.CLOSED_LOOP and not DOF_FEEDBACK[dof]:
            self._status = (f"✗ {DOF_NAMES[dof]} has no position feedback — "
                            f"closed-loop blocked")
            return
        req = SetControlMode.Request(dof=dof, mode=mode, apply_all=False)
        if not self._call_threaded(self._cli_mode, req):
            self._status = "✗ /pecka_tvmc/set_control_mode unavailable"
            return
        with self._lock:
            self._dof_state[dof].mode = mode
        tag = "CLOSED-LOOP" if mode == SetControlMode.Request.CLOSED_LOOP else "OPEN-LOOP"
        self._status = f"✓ {DOF_NAMES[dof]} → {tag}"

    def set_target(self, dof: int, target: float):
        t = TargetPoint()
        t.dof    = dof
        t.target = target
        self._pub_target.publish(t)
        with self._lock:
            self._dof_state[dof].target = target
        self._status = f"✓ {DOF_NAMES[dof]} target = {target:.3f} {DOF_UNITS[dof]}"

    def reset_all(self):
        c = Command()
        c.command = Command.RESET_THRUSTERS
        self._pub_cmd.publish(c)
        self._call_threaded(
            self._cli_mode,
            SetControlMode.Request(dof=0, mode=SetControlMode.Request.OPEN_LOOP, apply_all=True),
        )
        for d in range(DOF_COUNT):
            with self._lock:
                self._dof_state[d].mode = SetControlMode.Request.OPEN_LOOP
        self._status = "✓ All thrusters reset"

    # ── Field navigation ──────────────────────────────────────────────────────
    def adjust_field(self, delta: int):
        field = ALL_FIELDS[self._selected_field]
        step  = FIELD_STEP[field]
        with self._lock:
            old = self._dof_state[self._selected_dof].gains[field]
            self._dof_state[self._selected_dof].set_field(field, old + delta * step)
        self.send_gains(self._selected_dof)

    # ── YAML save / load ──────────────────────────────────────────────────────
    def save_yaml(self, path: str):
        dof_keys = ["surge", "sway", "heave", "roll", "pitch", "yaw"]
        data = {key: dict(self._dof_state[i].gains)
                for i, key in enumerate(dof_keys)}
        payload = {"motion_controller": {"ros__parameters": {"pid": data}}}
        with open(path, "w") as f:
            yaml.dump(payload, f, default_flow_style=False)
        self._status = f"✓ Saved to {path}"

    def load_yaml(self, path: str):
        with open(path) as f:
            data = yaml.safe_load(f)
        dof_keys = ["surge", "sway", "heave", "roll", "pitch", "yaw"]
        pid = (data.get("motion_controller", {})
                   .get("ros__parameters", {})
                   .get("pid", {}))
        for i, key in enumerate(dof_keys):
            dp = pid.get(key, {})
            for field in ALL_FIELDS:
                if field in dp:
                    self._dof_state[i].gains[field] = float(dp[field])
        self.send_all_gains()
        self._status = f"✓ Loaded from {path}"

    # ── Prompt (temporarily restore terminal for line input) ──────────────────
    @staticmethod
    def _prompt(kb: "KB", prompt_text: str) -> str:
        termios.tcsetattr(kb._fd, termios.TCSADRAIN, kb._old)
        os.write(sys.stdout.fileno(), SC.encode())
        try:
            val = input(prompt_text)
        except (EOFError, KeyboardInterrupt):
            val = ""
        finally:
            tty.setraw(kb._fd)
            os.write(sys.stdout.fileno(), HC.encode())
        return val.strip()

    # ── Frame builder ─────────────────────────────────────────────────────────
    #
    # Table column geometry (must match the ─── separator strings exactly):
    #   ┌────────────────────────┬──────────────┬──────────────────────────┐
    #    ^col1 inner=24          ^col2 inner=14  ^col3 inner=26
    #
    # col1: "  " + label:<20 + "  " = 2+20+2 = 24  ✓
    # col2: "  " + val:>+10.4f + "  " = 2+10+2 = 14  ✓
    # col3: "  " + "±" + step:<22 + " " = 2+1+22+1 = 26  ✓
    #
    # For non-selected rows: compute plain-text column strings first, THEN
    # wrap in color codes.  Never embed ANSI codes inside an f-string width
    # specifier — the escape bytes inflate the count and shift the borders.

    def _frame(self) -> str:
        with self._lock:
            dof_states = list(self._dof_state)
            sel_dof    = self._selected_dof
            sel_field  = self._selected_field
            status     = self._status

        out = []

        # ── Header ────────────────────────────────────────────────────────
        out.append(_line(s(CY, B) + "┌──────────────────────────────────────────────────────────────────────────┐" + R))
        out.append(_line(s(CY, B) + "│         pecka_tvmc  ─  Live PID Tuner                                    │" + R))
        out.append(_line(s(CY, B) + "└──────────────────────────────────────────────────────────────────────────┘" + R))

        # ── DoF selector tabs ─────────────────────────────────────────────
        tabs = ""
        for i, name in enumerate(DOF_NAMES):
            has_fb  = DOF_FEEDBACK[i]
            mode_ch = "C" if dof_states[i].mode == SetControlMode.Request.CLOSED_LOOP else "O"
            mod_ch  = "*" if dof_states[i].modified else " "
            fb_ch   = "" if has_fb else "!"      # "!" = no feedback warning
            label   = f" [{i+1}]{name}({mode_ch}){mod_ch}{fb_ch} "
            if i == sel_dof:
                tabs += s(BG, B, WH) + label + R
            else:
                col = DIM if has_fb else s(DIM, RD)
                tabs += col + label + R
        out.append(_line(tabs))
        out.append(_line(""))

        # ── Info line for selected DoF ─────────────────────────────────────
        ds     = dof_states[sel_dof]
        unit   = DOF_UNITS[sel_dof]
        has_fb = DOF_FEEDBACK[sel_dof]

        if has_fb:
            mode_tag = (s(GR, B) + "CLOSED ◉" + R
                        if ds.mode == SetControlMode.Request.CLOSED_LOOP
                        else s(DIM) + "OPEN ○" + R)
        else:
            mode_tag = s(RD) + "NO FEEDBACK — open-loop only" + R

        out.append(_line(
            s(YL, B) + f"  ── {DOF_NAMES[sel_dof]}" + R +
            s(DIM)   + f"  │  Target: {ds.target:+.3f} {unit}"
                       f"  │  Current: {ds.current:+.3f} {unit}"
                       f"  │  AvgOut: {ds.output:+.1f}%"
                       f"  │  Mode: " + R +
            mode_tag
        ))
        out.append(_line(""))

        # ── Gain table ────────────────────────────────────────────────────
        # Box column inner widths: 24 | 14 | 26  (see geometry note above)
        out.append(_line(s(CY) + "  ┌────────────────────────┬──────────────┬──────────────────────────┐" + R))
        out.append(_line(s(CY) + "  │  Field                 │  Value       │  Step                    │" + R))
        out.append(_line(s(CY) + "  ├────────────────────────┼──────────────┼──────────────────────────┤" + R))

        for fi, field in enumerate(ALL_FIELDS):
            val = ds.gains[field]
            # Plain-text column strings — widths are exact, no ANSI inside
            lp  = f"{FIELD_LABELS[field]:<20}"   # 20 chars → col1 inner = 24
            vs  = f"{val:>+10.4f}"               # 10 chars → col2 inner = 14
            ss  = f"±{FIELD_STEP[field]:<22}"    # 23 chars → col3 inner = 26
            vc  = CY if field in GAIN_FIELDS else MG

            if fi == sel_field:
                # BG highlight covers the whole row; f-string is safe (no mid-row ANSI)
                row = s(BG, B, WH) + f"  │  {lp}  │  {vs}  │  {ss} │" + R
            else:
                # Colour each cell independently; concatenate — never f-format over ANSI
                row = (s(CY) + "  │  " + R +
                       s(DIM) + lp     + R +
                       s(CY) + "  │  " + R +
                       s(vc)  + vs     + R +
                       s(CY) + "  │  " + R +
                       s(DIM) + ss     + R +
                       s(CY) + " │"    + R)
            out.append(_line(row))

            if fi == len(GAIN_FIELDS) - 1:
                out.append(_line(s(CY) + "  ├────────────────────────┼──────────────┼──────────────────────────┤" + R))

        out.append(_line(s(CY) + "  └────────────────────────┴──────────────┴──────────────────────────┘" + R))
        out.append(_line(""))

        # ── All DoF overview strip ─────────────────────────────────────────
        # Visible column layout (chars):
        #   "  " + mod(1) + " " + name(6) + "  " + mode(3) + "   " + nums
        #     2      1       1      6        2       3         3
        out.append(_line(s(DIM) + "  ── All DoFs ─────────────────────────────────────────────────────────" + R))
        out.append(_line(s(DIM) + f"   {'DoF':<6}  {'Mod':<3}   "
                                  f"{'Target':>10} {'Current':>10}"
                                  f" {'Kp':>8} {'Ki':>8} {'Kd':>8} {'Ko':>8}" + R))

        for i in range(DOF_COUNT):
            di = dof_states[i]
            fb = DOF_FEEDBACK[i]

            # Build each colored segment from plain text first
            mod_r  = (s(YL) + "*" + R) if di.modified else " "
            name_r = ((s(B) if i == sel_dof else s(DIM)) +
                      f"{DOF_NAMES[i]:<6}" + R)

            if not fb:
                mode_r = s(RD) + "n/f" + R
            elif di.mode == SetControlMode.Request.CLOSED_LOOP:
                mode_r = s(GR) + "CLO" + R
            else:
                mode_r = s(DIM) + "OPN" + R

            nums = (f"{di.target:>+10.3f} {di.current:>+10.3f}"
                    f" {di.gains['kp']:>8.3f} {di.gains['ki']:>8.3f}"
                    f" {di.gains['kd']:>8.3f} {di.gains['ko']:>8.3f}")

            # Plain concatenation — keeps visible widths exact
            out.append(_line("  " + mod_r + " " + name_r + "  " + mode_r + "   " + nums))

        out.append(_line(""))

        # ── Key bindings ───────────────────────────────────────────────────
        def lk(k: str) -> str: return s(YL, B) + f"[{k}]" + R

        out.append(_line(s(DIM) + "  ── Controls ─────────────────────────────────────────────────────────" + R))
        out.append(_line("  " + lk("↑↓") + " field   " +
                         lk("←→") + " DoF   " +
                         lk("+/-") + " adjust (auto-send)   " +
                         lk("=/\\_") + " ×10"))
        out.append(_line("  " + lk("s") + " closed   " +
                         lk("o") + " open   " +
                         lk("t") + " target   " +
                         lk("z") + " reset   " +
                         lk("a") + " send all"))
        out.append(_line("  " + lk("p") + " save YAML   " +
                         lk("l") + " load YAML   " +
                         lk("q") + " quit"))
        out.append(_line(""))

        # ── Status bar ─────────────────────────────────────────────────────
        sc = GR if status.startswith("✓") else (RD if status.startswith("✗") else YL)
        out.append(_line(s(sc) + f"  {status}" + R))

        # blank lines to push terminal history below the box
        for _ in range(3):
            out.append(_line(""))

        return "".join(out)

    # ── Main loop ─────────────────────────────────────────────────────────────
    def run(self) -> None:
        dt        = 1.0 / 12           # 12 fps redraw
        last_draw = 0.0

        # Full clear once, then hide cursor
        os.write(sys.stdout.fileno(), (CLS + HC).encode())

        with KB() as kb:
            while self._running and rclpy.ok():
                ch = kb.read(timeout=dt)

                if ch is None:
                    pass

                elif ch in ("q", "Q", "\x03", "\x04"):
                    break

                elif ch == "UP":
                    self._selected_field = (self._selected_field - 1) % len(ALL_FIELDS)

                elif ch == "DOWN":
                    self._selected_field = (self._selected_field + 1) % len(ALL_FIELDS)

                elif ch == "LEFT":
                    self._selected_dof = (self._selected_dof - 1) % DOF_COUNT

                elif ch == "RIGHT":
                    self._selected_dof = (self._selected_dof + 1) % DOF_COUNT

                elif ch.isdigit() and 1 <= int(ch) <= DOF_COUNT:
                    self._selected_dof = int(ch) - 1

                elif ch == "+":
                    self.adjust_field(+1)

                elif ch == "-":
                    self.adjust_field(-1)

                elif ch == "=":
                    self.adjust_field(+10)

                elif ch == "_":
                    self.adjust_field(-10)

                elif ch in ("s", "S"):
                    self.set_mode(self._selected_dof, SetControlMode.Request.CLOSED_LOOP)

                elif ch in ("o", "O"):
                    self.set_mode(self._selected_dof, SetControlMode.Request.OPEN_LOOP)

                elif ch in ("t", "T"):
                    dof = self._selected_dof
                    raw = self._prompt(kb, f"\n  Target for {DOF_NAMES[dof]} ({DOF_UNITS[dof]}): ")
                    try:
                        val = float(raw)
                        if not math.isfinite(val):
                            raise ValueError("non-finite")
                        self.set_target(dof, val)
                    except ValueError:
                        self._status = f"✗ Invalid value: '{raw}'"

                elif ch in ("z", "Z"):
                    self.reset_all()

                elif ch in ("a", "A"):
                    self.send_all_gains()

                elif ch in ("p", "P"):
                    ts   = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
                    path = self._prompt(
                        kb, f"\n  Save to (default: pid_gains_{ts}.yaml): "
                    ) or f"pid_gains_{ts}.yaml"
                    try:
                        self.save_yaml(path)
                    except Exception as e:
                        self._status = f"✗ Save failed: {e}"

                elif ch in ("l", "L"):
                    path = self._prompt(kb, "\n  Load from file: ")
                    if not path:
                        self._status = "✗ No path given"
                    elif not os.path.exists(path):
                        self._status = f"✗ File not found: {path}"
                    else:
                        try:
                            self.load_yaml(path)
                        except Exception as e:
                            self._status = f"✗ Load failed: {e}"

                now = time.monotonic()
                if now - last_draw >= dt:
                    _render(self._frame())
                    last_draw = now

        self._running = False
        self.reset_all()
        os.write(sys.stdout.fileno(), (SC + "\r\n").encode())

    def destroy_node(self):
        self.reset_all()
        super().destroy_node()


# ── Entry point ───────────────────────────────────────────────────────────────
def main():
    os.environ["RCUTILS_LOGGING_BUFFERED_STREAM"] = "1"
    os.environ["RCUTILS_LOG_SEVERITY_THRESHOLD"]  = "FATAL"

    rclpy.init(args=sys.argv)
    node = PidTuner()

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
