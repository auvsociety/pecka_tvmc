#!/usr/bin/env python3
# =============================================================================
# Controls:
#   1–6   Hold to spin that thruster at TEST PWM; release → neutral
#   f     Forward sweep (each thruster for SWEEP_DWELL seconds)
#   b     Backward sweep
#   +/-   Raise/lower test PWM by 10 µs
#   r     Reset all to neutral immediately
#   q     Quit safely
# =============================================================================

import json, logging, os, re, select, signal, sys
import termios, threading, time, tty

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import Int32MultiArray

try:
    import ament_index_python.packages as _ament
    _HAS_AMENT = True
except ImportError:
    _HAS_AMENT = False

# ── Kill ALL logging before anything else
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
CY  = "\033[96m"      # cyan
WH  = "\033[97m"      # white
HC  = "\033[?25l"     # hide cursor
SC  = "\033[?25h"     # show cursor
CLS = "\033[2J\033[H" # clear screen + home (used once at start)
HOME= "\033[H"        # home only (used every redraw)
EL  = "\033[K"        # erase to end of line (appended to EVERY line)

_ANSI = re.compile(r"\033\[[0-9;]*m")

def vlen(s: str) -> int:
    """Visible length of a string (strips ANSI codes)."""
    return len(_ANSI.sub("", s))

def s(*codes: str) -> str:
    """Join ANSI codes."""
    return "".join(codes)

# ── Constants
PWM_NEUTRAL = 1500
PWM_MIN     = 1100
PWM_MAX     = 1900
PWM_STEP    = 10
SWEEP_DWELL = 1.0
FPS         = 12          # redraws per second

def _load_cfg() -> dict:
    paths = []
    if _HAS_AMENT:
        try:
            paths.append(os.path.join(
                _ament.get_package_share_directory("pecka_tvmc"),
                "config", "config.json"))
        except Exception:
            pass
    here = os.path.dirname(os.path.abspath(__file__))
    paths += [
        os.path.normpath(os.path.join(here, "..", "config", "config.json")),
        os.path.normpath(os.path.join(here, "config", "config.json")),
    ]
    for p in paths:
        if os.path.exists(p):
            try:
                with open(p) as f:
                    return json.load(f)
            except Exception:
                pass
    return {}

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
        if ch == "\x1b":                 # swallow escape sequences
            r2, _, _ = select.select([sys.stdin], [], [], 0.02)
            if r2:
                try: sys.stdin.read(4)
                except Exception: pass
                return None
            return "ESC"
        return ch

_render_lock = threading.Lock()

def _line(content: str, width: int) -> str:
    """Pad content to `width` visible chars, append EL, end with \\r\\n."""
    pad = max(0, width - vlen(content))
    return content + " " * pad + EL + "\r\n"

def _render(frame: str) -> None:
    with _render_lock:
        os.write(sys.stdout.fileno(), (HOME + frame).encode())

IW = 56

def _top(mid: str = "─") -> str:
    return _line(s(CY) + "┌" + mid * IW + "┐" + R, IW + 2)

def _sep(l: str = "├", mid: str = "─", r: str = "┤") -> str:
    return _line(s(CY) + l + mid * IW + r + R, IW + 2)

def _bot() -> str:
    return _line(s(CY) + "└" + "─" * IW + "┘" + R, IW + 2)

def _row(content: str) -> str:
    inner = " " + content
    pad   = max(0, IW - 1 - vlen(content))
    return _line(s(CY) + "│" + R + inner + " " * pad + s(CY) + "│" + R, IW + 2)

class ThrusterTester(Node):

    def __init__(self):
        super().__init__("thruster_tester")

        self.declare_parameter("pwm_test",      PWM_NEUTRAL + 100)
        self.declare_parameter("pwm_neutral",   PWM_NEUTRAL)
        self.declare_parameter("num_thrusters", 6)

        self._pwm_test    = int(self.get_parameter("pwm_test").value)
        self._pwm_neutral = int(self.get_parameter("pwm_neutral").value)
        self._n           = int(self.get_parameter("num_thrusters").value)

        self._pwm_min     = PWM_MIN
        self._pwm_max     = PWM_MAX

        cfg = _load_cfg()
        if cfg:
            spec = cfg.get("thrusterSpec", {})
            self._n           = int(spec.get("noOfThrusters", self._n))
            self._pwm_neutral = int(cfg.get("pwmNeutral", self._pwm_neutral))
            self._pwm_min     = int(cfg.get("pwmMin", self._pwm_min))
            self._pwm_max     = int(cfg.get("pwmMax", self._pwm_max))

        self._lock   = threading.Lock()
        self._pwm    = [self._pwm_neutral] * self._n
        self._active = None           # int | None
        self._status = "Ready — hold a number key to spin a thruster"
        self._running= True

        qos = QoSProfile(depth=10,
                         reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        self._pub = self.create_publisher(Int32MultiArray, "/control/pwm", qos)
        self._pub_neutral()

    def _pub_now(self) -> None:
        msg = Int32MultiArray()
        with self._lock:
            msg.data = list(self._pwm)
        self._pub.publish(msg)

    def _pub_neutral(self) -> None:
        with self._lock:
            self._pwm    = [self._pwm_neutral] * self._n
            self._active = None
        self._pub_now()

    def _spin(self, idx: int, pwm: int) -> None:
        with self._lock:
            self._pwm        = [self._pwm_neutral] * self._n
            self._pwm[idx]   = pwm
            self._active     = idx
        self._pub_now()

    def _frame(self) -> str:
        with self._lock:
            pwms    = list(self._pwm)
            active  = self._active
            status  = self._status
            pt      = self._pwm_test
            neutral = self._pwm_neutral
            n       = self._n

        out = []

        out.append(_top())
        out.append(_row(s(CY, B) + "  pecka_tvmc  —  Thruster Tester" + R))
        out.append(_sep())

        info = (s(WH) + f"Thrusters: {n}" + R + "   " +
                s(YL, B) + f"Test: {pt} µs" + R + "   " +
                s(DIM) + f"Neutral: {neutral} µs" + R)
        out.append(_row(info))
        out.append(_sep())

        # header row
        hdr = (s(DIM) + f"{'Key':<5}  {'Thruster':<9}  {'PWM µs':<8}  {'Activity'}" + R)
        out.append(_row(hdr))
        out.append(_sep())

        # one row per thruster
        for i in range(n):
            pwm  = pwms[i]
            on   = (i == active)
            key  = str(i + 1) if i < 9 else "─"

            if on:
                d = pwm - neutral
                if d > 0:
                    col, arrow = GR, "▶ FWD"
                elif d < 0:
                    col, arrow = RD, "◀ REV"
                else:
                    col, arrow = YL, "● ZERO"
                span  = max(1, self._pwm_max - neutral)
                filled= min(16, max(1, int(abs(d) / span * 16)))
                bar   = s(col, B) + "█" * filled + s(R, DIM) + "░" * (16 - filled) + R
                ks    = s(col, B) + f"[{key}]" + R
                ts    = s(col, B) + f"T{i+1:<2}" + R
                ps    = s(col, B) + f"{pwm:<6}" + R
                ac    = bar + "  " + s(col, B) + arrow + R
            else:
                ks    = s(DIM) + f"[{key}]" + R
                ts    = s(DIM) + f"T{i+1:<2}" + R
                ps    = s(DIM) + f"{pwm:<6}" + R
                ac    = s(DIM) + "─" * 16 + "  idle" + R

            out.append(_row(f"{ks}   {ts}     {ps}  {ac}"))

        out.append(_sep())

        # legend
        def lk(k: str) -> str: return s(YL, B) + f"[{k}]" + R
        out.append(_row(lk(f"1-{min(9, n)}") + " Hold=test   " +
                         lk("f") + " Fwd sweep  " +
                         lk("b") + " Rev sweep"))
        out.append(_row(lk("+/-") + " PWM ±10 µs  " +
                         lk("r") + " Reset all  " +
                         lk("q") + " Quit"))
        out.append(_sep())

        # status
        if status.startswith("✓"):
            sc = GR
        elif status.startswith("✗"):
            sc = RD
        else:
            sc = YL
        out.append(_row(s(sc) + status[: IW - 2] + R))
        out.append(_bot())

        for _ in range(4):
            out.append(EL + "\r\n")

        return "".join(out)

    def _sweep(self, kb: KB, direction: int) -> None:
        indices = list(range(self._n))
        if direction < 0:
            indices = list(reversed(indices))
        label = "forward" if direction > 0 else "reverse"
        delta = self._pwm_test - self._pwm_neutral
        sweep_pwm = (self._pwm_test if direction > 0
                     else max(self._pwm_min, min(self._pwm_max, self._pwm_neutral - delta)))
        aborted = False
        for i in indices:
            if not self._running:
                break
            with self._lock:
                self._status = f"Sweep {label}: T{i+1} @ {sweep_pwm} µs — press any key to abort"
            self._spin(i, sweep_pwm)
            _render(self._frame())
            deadline = time.monotonic() + SWEEP_DWELL
            while time.monotonic() < deadline and self._running:
                if kb.read(timeout=0.04) is not None:
                    aborted = True
                    break
            if aborted:
                break
        self._pub_neutral()
        with self._lock:
            self._status = ("✗ Sweep aborted" if aborted
                            else f"✓ {label.capitalize()} sweep done")

    def run(self) -> None:
        held           = None
        held_until     = 0.0
        HOLD_GRACE     = 0.65   # > typical 500 ms OS initial key-repeat delay
        KEEPALIVE_SEC  = 0.15   # keeps ESP32 THRUST_TIMEOUT_MS fed while holding
        dt             = 1.0 / FPS
        last_draw      = 0.0
        last_keepalive = 0.0

        os.write(sys.stdout.fileno(), (CLS + HC).encode())

        with KB() as kb:
            while self._running and rclpy.ok():
                ch  = kb.read(timeout=dt)
                now = time.monotonic()

                if ch is not None:
                    if ch in ("ESC", "q", "Q", "\x03", "\x04"):
                        break

                    elif ch.isdigit():
                        idx = int(ch) - 1
                        if 0 <= idx < self._n:
                            held_until = now + HOLD_GRACE
                            if held != ch:
                                held = ch
                                self._spin(idx, self._pwm_test)
                                last_keepalive = now
                                with self._lock:
                                    self._status = (f"T{idx+1} spinning @ "
                                                    f"{self._pwm_test} µs — release to stop")
                        else:
                            with self._lock:
                                self._status = f"✗ No thruster {ch} (have 1–{self._n})"

                    elif ch in ("f", "F"):
                        held = None
                        self._sweep(kb, +1)

                    elif ch in ("b", "B"):
                        held = None
                        self._sweep(kb, -1)

                    elif ch == "+":
                        self._pwm_test = min(self._pwm_max, self._pwm_test + PWM_STEP)
                        if held is not None:
                            self._spin(int(held) - 1, self._pwm_test)
                            last_keepalive = now
                        with self._lock:
                            self._status = f"Test PWM → {self._pwm_test} µs"

                    elif ch == "-":
                        self._pwm_test = max(self._pwm_min, self._pwm_test - PWM_STEP)
                        if held is not None:
                            self._spin(int(held) - 1, self._pwm_test)
                            last_keepalive = now
                        with self._lock:
                            self._status = f"Test PWM → {self._pwm_test} µs"

                    elif ch in ("r", "R"):
                        held = None
                        self._pub_neutral()
                        with self._lock:
                            self._status = "✓ All thrusters reset to neutral"

                if held is not None and now > held_until:
                    held = None
                    self._pub_neutral()
                    with self._lock:
                        self._status = "Released — all neutral"
                elif held is not None and (now - last_keepalive) >= KEEPALIVE_SEC:
                    self._pub_now()
                    last_keepalive = now

                if now - last_draw >= dt:
                    _render(self._frame())
                    last_draw = now

        self._running = False
        self._pub_neutral()
        os.write(sys.stdout.fileno(), (SC + "\r\n").encode())

    def destroy_node(self):
        self._pub_neutral()
        super().destroy_node()



def main():
    os.environ["RCUTILS_LOGGING_BUFFERED_STREAM"] = "1"
    os.environ["RCUTILS_LOG_SEVERITY_THRESHOLD"]  = "FATAL"

    rclpy.init(args=sys.argv)
    node = ThrusterTester()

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
