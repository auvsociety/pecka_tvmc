#!/usr/bin/env python3
"""
pecka_tvmc — Timed Heave-PID + Surge + Yaw + Surge + Hold-Heave script.

Sequence:
  WAIT_FOR_SENSORS -> HEAVE_HOLD_INIT -> SURGE_1 (10 s) -> YAW_TURN (2 s)
  -> SURGE_2 (6 s) -> HOLD_HEAVE (until Ctrl-C or HOLD_AFTER_SEC)

Edit the timing/thrust constants right below OR pass CLI flags:
  ros2 run pecka_tvmc timed_run.py --surge1-time 10 --yaw-time 2 --surge2-time 6
"""

import argparse
from dataclasses import dataclass, field
import os
import signal
import sys
import yaml

from statemachine import State, StateMachine

import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy,
                       HistoryPolicy)

from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from std_msgs.msg import Int32MultiArray
from pecka_tvmc.msg import (Command, DoF, SensorData, TargetPoint, Thrust,
                            ThrustVector)
from pecka_tvmc.srv import SetControlMode


# =============================================================================
# EASY-TO-EDIT TIMINGS & COMMANDS (can also override via CLI flags)
# =============================================================================
DEPTH_TARGET_M   = 0.22   # Heave PID target depth in metres (pool max: 0.28 m)
HEAVE_SETTLE_SEC = 2.0    # Time to engage Heave PID before Surge 1 starts (s)
SURGE_1_SEC      = 10.0   # First forward Surge leg duration (s)
YAW_SEC          = 5.0    # Open-loop Yaw turn duration (s)
SURGE_2_SEC      = 10.0    # Second forward Surge leg duration (s)
HOLD_AFTER_SEC   = 10.0    # Final Heave-hold duration (s); 0.0 = hold until Ctrl-C

SURGE_THRUST     = 35.0   # Forward Surge thrust [-100..+100]
YAW_THRUST       = 40.0   # Open-loop Yaw thrust [-100..+100]
# =============================================================================


DOF_KEYS = ("surge", "sway", "heave", "roll", "pitch", "yaw")
ALL_DOFS = (DoF.SURGE, DoF.SWAY, DoF.HEAVE, DoF.ROLL, DoF.PITCH, DoF.YAW)
PID_KEYS = ("heave", "roll", "pitch", "yaw")
PID_DOFS = (DoF.HEAVE, DoF.ROLL, DoF.PITCH, DoF.YAW)


def resolve_pid_params_path(explicit_path: "str | None" = None) -> "str | None":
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
    return None


def load_pid_yaml(yaml_path: "str | None" = None) -> "tuple[dict[int, dict[str, float]], str | None]":
    resolved = resolve_pid_params_path(yaml_path)
    if not resolved:
        return {}, None
    with open(resolved, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    pid_block = (
        data.get("motion_controller", {})
            .get("ros__parameters", {})
            .get("pid", {})
    )
    out: dict[int, dict[str, float]] = {}
    if isinstance(pid_block, dict):
        for dof, key in zip(PID_DOFS, PID_KEYS):
            sect = pid_block.get(key)
            if isinstance(sect, dict):
                out[dof] = {k: float(v) for k, v in sect.items()
                            if isinstance(v, (int, float))}
    return out, resolved


@dataclass
class TimedRunConfig:
    depth_target_m: float = DEPTH_TARGET_M
    heave_settle_sec: float = HEAVE_SETTLE_SEC
    surge_1_sec: float = SURGE_1_SEC
    yaw_sec: float = YAW_SEC
    surge_2_sec: float = SURGE_2_SEC
    hold_after_sec: float = HOLD_AFTER_SEC
    surge_thrust: float = SURGE_THRUST
    yaw_thrust: float = YAW_THRUST
    sensor_stale_warn_sec: float = 0.5
    sensor_stale_abort_sec: float = 2.0


@dataclass
class TelemetrySnapshot:
    sample_count: int = 0
    last_stamp_sec: float = -1.0
    depth_m: float = 0.0
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    yaw_deg: float = 0.0
    thrust_fb: list[float] = field(default_factory=list)
    pwm_fb: list[int] = field(default_factory=list)


@dataclass
class TimedOutput:
    state: State
    heave_pid_on: bool
    depth_target_m: float
    surge_thrust: float = 0.0
    yaw_thrust: float = 0.0
    safe_stop: bool = False
    events: list[tuple[str, str]] = field(default_factory=list)


class TimedRunStateMachine(StateMachine):
    """python-statemachine sequence: Heave PID -> Surge 1 -> Yaw -> Surge 2 -> Hold Heave."""

    wait_for_sensors = State("WAIT_FOR_SENSORS", initial=True)
    heave_hold_init  = State("HEAVE_HOLD_INIT")
    surge_1          = State("SURGE_1")
    yaw_turn         = State("YAW_TURN")
    surge_2          = State("SURGE_2")
    hold_heave       = State("HOLD_HEAVE")
    complete         = State("COMPLETE", final=True)
    aborted          = State("ABORTED", final=True)

    tick = (
        wait_for_sensors.to(heave_hold_init, cond="sensors_ready")
        | wait_for_sensors.to.itself(unless="sensors_ready", internal=True)
        | heave_hold_init.to(surge_1, cond="heave_init_done")
        | heave_hold_init.to.itself(unless="heave_init_done", internal=True)
        | surge_1.to(yaw_turn, cond="surge_1_done")
        | surge_1.to.itself(unless="surge_1_done", internal=True)
        | yaw_turn.to(surge_2, cond="yaw_done")
        | yaw_turn.to.itself(unless="yaw_done", internal=True)
        | surge_2.to(hold_heave, cond="surge_2_done")
        | surge_2.to.itself(unless="surge_2_done", internal=True)
        | hold_heave.to(complete, cond="hold_done")
        | hold_heave.to.itself(unless="hold_done", internal=True)
    )

    abort_mission = (
        wait_for_sensors.to(aborted)
        | heave_hold_init.to(aborted)
        | surge_1.to(aborted)
        | yaw_turn.to(aborted)
        | surge_2.to(aborted)
        | hold_heave.to(aborted)
    )

    def __init__(self, cfg: TimedRunConfig):
        self.cfg = cfg
        self.mission_start_sec: "float | None" = None
        self.state_enter_sec: "float | None" = None
        self._stale_warned = False
        self.abort_reason = ""
        self._tel = TelemetrySnapshot()
        self._now_sec = 0.0
        self._events: list[tuple[str, str]] = []
        self._pending_reason = ""
        super().__init__()

    @property
    def state(self) -> State:
        return next(iter(self.configuration))

    def mission_elapsed(self, now_sec: float) -> float:
        return 0.0 if self.mission_start_sec is None else max(0.0, now_sec - self.mission_start_sec)

    def state_elapsed(self, now_sec: float) -> float:
        return 0.0 if self.state_enter_sec is None else max(0.0, now_sec - self.state_enter_sec)

    # ── Guards
    def sensors_ready(self) -> bool:
        return self._tel.sample_count >= 1 and self._tel.last_stamp_sec >= 0.0

    def heave_init_done(self) -> bool:
        return self.state_elapsed(self._now_sec) >= self.cfg.heave_settle_sec

    def surge_1_done(self) -> bool:
        return self.state_elapsed(self._now_sec) >= self.cfg.surge_1_sec

    def yaw_done(self) -> bool:
        return self.state_elapsed(self._now_sec) >= self.cfg.yaw_sec

    def surge_2_done(self) -> bool:
        return self.state_elapsed(self._now_sec) >= self.cfg.surge_2_sec

    def hold_done(self) -> bool:
        return self.cfg.hold_after_sec > 0.0 and self.state_elapsed(self._now_sec) >= self.cfg.hold_after_sec

    # ── Transition actions
    def on_enter_heave_hold_init(self) -> None:
        self._pending_reason = (
            f"Sensors live (depth={self._tel.depth_m:.2f} m, yaw={self._tel.yaw_deg:+.1f}°); "
            f"enabling HEAVE PID -> {self.cfg.depth_target_m:.2f} m for {self.cfg.heave_settle_sec:.1f} s"
        )

    def on_enter_surge_1(self) -> None:
        self._pending_reason = (
            f"Starting SURGE leg 1 @ {self.cfg.surge_thrust:+.1f} for {self.cfg.surge_1_sec:.1f} s "
            f"(HEAVE PID active @ {self.cfg.depth_target_m:.2f} m)"
        )

    def on_enter_yaw_turn(self) -> None:
        self._pending_reason = (
            f"Starting YAW leg @ {self.cfg.yaw_thrust:+.1f} for {self.cfg.yaw_sec:.1f} s "
            f"(HEAVE PID active @ {self.cfg.depth_target_m:.2f} m)"
        )

    def on_enter_surge_2(self) -> None:
        self._pending_reason = (
            f"Starting SURGE leg 2 @ {self.cfg.surge_thrust:+.1f} for {self.cfg.surge_2_sec:.1f} s "
            f"(HEAVE PID active @ {self.cfg.depth_target_m:.2f} m)"
        )

    def on_enter_hold_heave(self) -> None:
        msg = "until Ctrl-C" if self.cfg.hold_after_sec <= 0.0 else f"for {self.cfg.hold_after_sec:.1f} s"
        self._pending_reason = (
            f"Surge/Yaw zeroed; holding HEAVE PID @ {self.cfg.depth_target_m:.2f} m {msg}"
        )

    def on_enter_complete(self) -> None:
        self._pending_reason = f"Hold finished ({self.cfg.hold_after_sec:.1f} s); resetting thrusters"

    def on_enter_aborted(self) -> None:
        self._pending_reason = self.abort_reason or "Aborted"

    def after_transition(self, source: State, target: State) -> None:
        if source == target:
            return
        self.state_enter_sec = self._now_sec
        level = "ERROR" if target == self.aborted else "INFO"
        tag = "ABORT" if target == self.aborted else "STATE"
        self._events.append((
            level,
            f"[t=+{self.mission_elapsed(self._now_sec):6.1f}s] {tag} "
            f"{source.name} -> {target.name} | {self._pending_reason}",
        ))
        self._pending_reason = ""

    def _build_output(self) -> TimedOutput:
        st = self.state
        if st in (self.complete, self.aborted):
            return TimedOutput(state=st, heave_pid_on=False, depth_target_m=self.cfg.depth_target_m,
                               safe_stop=True, events=self._events)
        if st == self.wait_for_sensors:
            return TimedOutput(state=st, heave_pid_on=False, depth_target_m=self.cfg.depth_target_m,
                               events=self._events)
        if st == self.surge_1 or st == self.surge_2:
            return TimedOutput(state=st, heave_pid_on=True, depth_target_m=self.cfg.depth_target_m,
                               surge_thrust=self.cfg.surge_thrust, events=self._events)
        if st == self.yaw_turn:
            return TimedOutput(state=st, heave_pid_on=True, depth_target_m=self.cfg.depth_target_m,
                               yaw_thrust=self.cfg.yaw_thrust, events=self._events)
        # heave_hold_init or hold_heave
        return TimedOutput(state=st, heave_pid_on=True, depth_target_m=self.cfg.depth_target_m,
                           events=self._events)

    def step(self, tel: TelemetrySnapshot, now_sec: float) -> TimedOutput:
        if self.mission_start_sec is None:
            self.mission_start_sec = now_sec
        if self.state_enter_sec is None:
            self.state_enter_sec = now_sec
        self._tel = tel
        self._now_sec = now_sec
        self._events = []

        if self.state.final:
            return self._build_output()

        if not self.wait_for_sensors.is_active:
            age = max(0.0, now_sec - tel.last_stamp_sec)
            if age > self.cfg.sensor_stale_abort_sec:
                self.abort_reason = f"Sensor telemetry lost for {age:.2f} s"
                self.abort_mission()
                return self._build_output()
            if age > self.cfg.sensor_stale_warn_sec:
                if not self._stale_warned:
                    self._events.append((
                        "WARN",
                        f"[t=+{self.mission_elapsed(now_sec):6.1f}s] SensorData stale ({age:.2f} s)",
                    ))
                    self._stale_warned = True
            else:
                self._stale_warned = False

        self.tick()
        return self._build_output()


class TimedRunNode(Node):
    """ROS 2 runner executing TimedRunStateMachine."""

    def __init__(
        self,
        cfg: TimedRunConfig,
        pid_params_path: "str | None" = None,
        load_pid: bool = True,
        log_interval_sec: float = 1.0,
    ):
        super().__init__("timed_run")
        self.cfg = cfg
        self.sm = TimedRunStateMachine(cfg)
        self.log_interval_sec = max(0.1, log_interval_sec)
        self.tel = TelemetrySnapshot()

        self._pid_yaml_data: dict[int, dict[str, float]] = {}
        self._pid_yaml_path: "str | None" = None
        if load_pid:
            self._pid_yaml_data, self._pid_yaml_path = load_pid_yaml(pid_params_path)

        self._heave_configured = False
        self._last_log_sec = -1e9
        self._stopped = False
        self.done = False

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

        self._pub_thrust = self.create_publisher(Thrust, "/pecka_tvmc/thrust_cmd", cmd_qos)
        self._pub_target = self.create_publisher(TargetPoint, "/pecka_tvmc/target_point", cmd_qos)
        self._pub_cmd = self.create_publisher(Command, "/pecka_tvmc/command", cmd_qos)

        self._cli_mode = self.create_client(SetControlMode, "/pecka_tvmc/set_control_mode")
        self._cli_params = self.create_client(SetParameters, "/motion_controller/set_parameters")

        self.create_subscription(SensorData, "/pecka_tvmc/sensor_data", self._on_sensor, sensor_qos)
        self.create_subscription(ThrustVector, "/pecka_tvmc/thrust", self._on_thrust_fb, sensor_qos)
        self.create_subscription(Int32MultiArray, "/control/pwm", self._on_pwm_fb, sensor_qos)

        self._timer = self.create_timer(0.05, self._on_tick)  # 20 Hz
        self._log_banner()

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _log_banner(self) -> None:
        self.get_logger().info("=" * 72)
        self.get_logger().info("pecka_tvmc Timed Mission (Heave PID -> Surge 1 -> Yaw -> Surge 2 -> Hold)")
        self.get_logger().info(
            f"Timings: heave_init={self.cfg.heave_settle_sec:.1f}s | "
            f"surge1={self.cfg.surge_1_sec:.1f}s @ {self.cfg.surge_thrust:+.1f} | "
            f"yaw={self.cfg.yaw_sec:.1f}s @ {self.cfg.yaw_thrust:+.1f} | "
            f"surge2={self.cfg.surge_2_sec:.1f}s @ {self.cfg.surge_thrust:+.1f} | "
            f"depth={self.cfg.depth_target_m:.2f}m | "
            f"hold={'until Ctrl-C' if self.cfg.hold_after_sec <= 0.0 else f'{self.cfg.hold_after_sec:.1f}s'}"
        )
        if self._pid_yaml_path:
            self.get_logger().info(f"Heave PID seeded from: {self._pid_yaml_path}")
        self.get_logger().info("=" * 72)

    def _on_sensor(self, msg: SensorData) -> None:
        self.tel.sample_count += 1
        self.tel.last_stamp_sec = self._now_sec()
        self.tel.depth_m = float(msg.depth)
        self.tel.roll_deg = float(msg.roll)
        self.tel.pitch_deg = float(msg.pitch)
        self.tel.yaw_deg = float(msg.yaw)

    def _on_thrust_fb(self, msg: ThrustVector) -> None:
        self.tel.thrust_fb = list(msg.thrust) if msg.thrust else []

    def _on_pwm_fb(self, msg: Int32MultiArray) -> None:
        self.tel.pwm_fb = list(msg.data)

    def _enable_heave_pid(self) -> None:
        param_fields = (
            "kp", "ki", "kd", "ko", "acceptable_error",
            "output_min", "output_max", "integral_min", "integral_max",
        )
        params: list[Parameter] = []
        sect = self._pid_yaml_data.get(DoF.HEAVE)
        if sect:
            for field in param_fields:
                if field in sect:
                    params.append(Parameter(
                        name=f"pid.heave.{field}",
                        value=ParameterValue(
                            type=ParameterType.PARAMETER_DOUBLE,
                            double_value=float(sect[field]),
                        ),
                    ))

        def _set_modes() -> None:
            # Enable ONLY Heave PID; keep all other DoFs OPEN_LOOP
            for dof in ALL_DOFS:
                mode = (
                    SetControlMode.Request.CLOSED_LOOP
                    if dof == DoF.HEAVE
                    else SetControlMode.Request.OPEN_LOOP
                )
                self._cli_mode.call_async(SetControlMode.Request(dof=dof, mode=mode, apply_all=False))
                if dof != DoF.HEAVE:
                    self._pub_thrust.publish(Thrust(dof=dof, thrust=0.0))

        if params and self._cli_params.service_is_ready():
            fut = self._cli_params.call_async(SetParameters.Request(parameters=params))
            fut.add_done_callback(lambda _f: _set_modes())
        else:
            _set_modes()

    def _duration_for_state(self, st: State) -> "float | None":
        if st == TimedRunStateMachine.heave_hold_init:
            return self.cfg.heave_settle_sec
        if st == TimedRunStateMachine.surge_1:
            return self.cfg.surge_1_sec
        if st == TimedRunStateMachine.yaw_turn:
            return self.cfg.yaw_sec
        if st == TimedRunStateMachine.surge_2:
            return self.cfg.surge_2_sec
        if st == TimedRunStateMachine.hold_heave and self.cfg.hold_after_sec > 0.0:
            return self.cfg.hold_after_sec
        return None

    def _on_tick(self) -> None:
        now_sec = self._now_sec()
        out = self.sm.step(self.tel, now_sec)

        for level, msg in out.events:
            if level == "ERROR":
                self.get_logger().error(msg)
            elif level == "WARN":
                self.get_logger().warn(msg)
            else:
                self.get_logger().info(msg)

        if out.safe_stop:
            self.safe_stop()
            self._log_summary(now_sec)
            self._timer.cancel()
            self.done = True
            return

        if out.heave_pid_on:
            if not self._heave_configured:
                if not self._cli_mode.service_is_ready():
                    return
                self._enable_heave_pid()
                self._heave_configured = True
            self._pub_target.publish(TargetPoint(dof=DoF.HEAVE, target=float(out.depth_target_m)))
            self._pub_thrust.publish(Thrust(dof=DoF.SURGE, thrust=float(out.surge_thrust)))
            self._pub_thrust.publish(Thrust(dof=DoF.YAW, thrust=float(out.yaw_thrust)))

        if now_sec - self._last_log_sec >= self.log_interval_sec:
            if out.state == TimedRunStateMachine.wait_for_sensors:
                self.get_logger().info(
                    f"[t=+{self.sm.mission_elapsed(now_sec):6.1f}s] [WAIT_FOR_SENSORS ] "
                    f"samples={self.tel.sample_count} — waiting for /pecka_tvmc/sensor_data"
                )
            else:
                dur = self._duration_for_state(out.state)
                t_st = self.sm.state_elapsed(now_sec)
                leg_str = f"{t_st:4.1f}/{dur:.1f}s" if dur is not None else f"{t_st:5.1f}s"
                thr_str = "[" + ",".join(f"{v:+.0f}" for v in self.tel.thrust_fb) + "]" if self.tel.thrust_fb else "n/a"
                pwm_str = "[" + ",".join(f"{p}" for p in self.tel.pwm_fb) + "]" if self.tel.pwm_fb else "n/a"
                self.get_logger().info(
                    f"[t=+{self.sm.mission_elapsed(now_sec):6.1f}s] [{out.state.name:<16}] {leg_str} | "
                    f"depth={self.tel.depth_m:+.2f}m (tgt {out.depth_target_m:.2f}, "
                    f"err {out.depth_target_m - self.tel.depth_m:+.2f}) | "
                    f"yaw={self.tel.yaw_deg:+6.1f}° | surge={out.surge_thrust:+5.1f} yaw={out.yaw_thrust:+5.1f} | "
                    f"thr={thr_str} | pwm={pwm_str}"
                )
            self._last_log_sec = now_sec

    def _log_summary(self, now_sec: float) -> None:
        self.get_logger().info("=" * 72)
        self.get_logger().info(
            f"Timed run finished: state={self.sm.state.name} | total={self.sm.mission_elapsed(now_sec):.1f}s | "
            f"final depth={self.tel.depth_m:+.2f}m | yaw={self.tel.yaw_deg:+.1f}°"
        )
        if self.sm.abort_reason:
            self.get_logger().error(f"Abort reason: {self.sm.abort_reason}")
        self.get_logger().info("All DoFs set to OPEN_LOOP and thrusters reset to neutral.")
        self.get_logger().info("=" * 72)

    def safe_stop(self) -> None:
        if self._stopped or not rclpy.ok():
            return
        self._stopped = True
        for dof in (DoF.SURGE, DoF.SWAY, DoF.YAW):
            self._pub_thrust.publish(Thrust(dof=dof, thrust=0.0))
        self._pub_cmd.publish(Command(command=Command.RESET_THRUSTERS))


def parse_args(argv: "list[str] | None" = None) -> tuple[argparse.Namespace, list[str]]:
    parser = argparse.ArgumentParser(
        description="Timed mission: Heave PID on -> Surge 1 -> Yaw -> Surge 2 -> Hold Heave"
    )
    parser.add_argument("--depth", type=float, default=DEPTH_TARGET_M, help=f"Target depth in metres (default: {DEPTH_TARGET_M})")
    parser.add_argument("--dive-wait", type=float, default=HEAVE_SETTLE_SEC, help=f"Initial Heave PID settle time (default: {HEAVE_SETTLE_SEC}s)")
    parser.add_argument("--surge1-time", type=float, default=SURGE_1_SEC, help=f"First Surge duration (default: {SURGE_1_SEC}s)")
    parser.add_argument("--yaw-time", type=float, default=YAW_SEC, help=f"Yaw turn duration (default: {YAW_SEC}s)")
    parser.add_argument("--surge2-time", type=float, default=SURGE_2_SEC, help=f"Second Surge duration (default: {SURGE_2_SEC}s)")
    parser.add_argument("--hold-time", type=float, default=HOLD_AFTER_SEC, help=f"Final Heave hold duration; 0 holds until Ctrl-C (default: {HOLD_AFTER_SEC}s)")
    parser.add_argument("--surge-thrust", type=float, default=SURGE_THRUST, help=f"Open-loop Surge thrust (default: {SURGE_THRUST})")
    parser.add_argument("--yaw-thrust", type=float, default=YAW_THRUST, help=f"Open-loop Yaw thrust (default: {YAW_THRUST})")
    parser.add_argument("--log-interval", type=float, default=1.0, help="Telemetry print interval in seconds (default: 1.0)")
    parser.add_argument("--pid-params", default=None, help="Path to pid_params.yaml")
    parser.add_argument("--no-load-pid-yaml", action="store_true", help="Do not overwrite /motion_controller PID params from YAML")
    return parser.parse_known_args(argv)


def main(argv: "list[str] | None" = None) -> None:
    args, ros_args = parse_args(argv)
    cfg = TimedRunConfig(
        depth_target_m=args.depth,
        heave_settle_sec=args.dive_wait,
        surge_1_sec=args.surge1_time,
        yaw_sec=args.yaw_time,
        surge_2_sec=args.surge2_time,
        hold_after_sec=args.hold_time,
        surge_thrust=args.surge_thrust,
        yaw_thrust=args.yaw_thrust,
    )

    rclpy.init(args=[sys.argv[0], *ros_args])
    node = TimedRunNode(
        cfg=cfg,
        pid_params_path=args.pid_params,
        load_pid=not args.no_load_pid_yaml,
        log_interval_sec=args.log_interval,
    )

    def _on_signal(_sig, _frame):
        node.get_logger().warn("Interrupt received — halting thrusters safely...")
        node.safe_stop()
        node.done = True

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.safe_stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

