#!/usr/bin/env python3
"""
pecka_tvmc — State-machine autonomous mission runner.

Sequence:
  WAIT_FOR_SENSORS -> ARM_AND_STABILIZE -> DIVE -> SWIM_OUT
  -> SETTLE_BEFORE_TURN -> TURN_180_CW -> SWIM_BACK -> HOLD_POSITION_DEPTH
  (-> COMPLETE or ABORTED on timeout/telemetry loss)

All closed-loop attitude/depth stabilization uses pecka_tvmc PID controllers
(optionally seeded from config/pid_params.yaml). Turning 180 deg clockwise
slews the yaw TargetPoint monotonically in the clockwise direction so
MotionControllerNode's shortest-angular-path PID never flips CCW across +/-180.
"""

import argparse
from dataclasses import dataclass, field
from enum import Enum, auto
import os
import signal
import sys
import yaml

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


DOF_KEYS = ("surge", "sway", "heave", "roll", "pitch", "yaw")
CLOSED_LOOP_DOFS = (DoF.HEAVE, DoF.ROLL, DoF.PITCH, DoF.YAW)
ALL_DOFS = (DoF.SURGE, DoF.SWAY, DoF.HEAVE, DoF.ROLL, DoF.PITCH, DoF.YAW)


def wrap_deg_180(deg: float) -> float:
    """Wrap angle in degrees to (-180, 180]."""
    v = (deg + 180.0) % 360.0 - 180.0
    if v <= -180.0:
        v += 360.0
    return v


def angular_error_deg(target_deg: float, current_deg: float) -> float:
    """Shortest signed angular difference target - current in (-180, 180]."""
    return wrap_deg_180(target_deg - current_deg)


def resolve_pid_params_path(explicit_path: "str | None" = None) -> "str | None":
    """Locate pid_params.yaml from CLI arg, env var, ROS share dir, or repo tree."""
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
    """Parse per-DoF PID constants and limits from pid_params.yaml."""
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
        for dof, key in enumerate(DOF_KEYS):
            sect = pid_block.get(key)
            if isinstance(sect, dict):
                out[dof] = {k: float(v) for k, v in sect.items()
                            if isinstance(v, (int, float))}
    return out, resolved


class MissionState(Enum):
    WAIT_FOR_SENSORS = auto()
    ARM_AND_STABILIZE = auto()
    DIVE = auto()
    SWIM_OUT = auto()
    SETTLE_BEFORE_TURN = auto()
    TURN_180_CW = auto()
    SWIM_BACK = auto()
    HOLD_POSITION_DEPTH = auto()
    COMPLETE = auto()
    ABORTED = auto()


@dataclass
class MissionConfig:
    target_depth_m: float = 0.50
    depth_tolerance_m: float = 0.05
    dive_settle_sec: float = 2.0
    dive_timeout_sec: float = 25.0

    arm_settle_sec: float = 0.5
    surge_thrust: float = 35.0
    return_surge_thrust: "float | None" = None
    swim_duration_sec: float = 6.0
    return_duration_sec: "float | None" = None

    pre_turn_settle_sec: float = 1.5
    turn_rate_dps: float = 25.0
    cw_sign: float = 1.0          # +1.0 = NED (+Z down CW), -1.0 = ENU (+Z up CW)
    yaw_tolerance_deg: float = 5.0
    turn_settle_sec: float = 1.5
    turn_timeout_sec: float = 25.0

    hold_duration_sec: float = 0.0  # 0.0 => hold indefinitely until Ctrl-C
    sensor_stale_warn_sec: float = 0.5
    sensor_stale_abort_sec: float = 2.0

    def effective_return_duration(self) -> float:
        return self.swim_duration_sec if self.return_duration_sec is None else self.return_duration_sec

    def effective_return_surge(self) -> float:
        return self.surge_thrust if self.return_surge_thrust is None else self.return_surge_thrust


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
class MissionOutput:
    state: MissionState
    closed_loop_dofs: tuple[int, ...]
    surge_thrust: float = 0.0
    sway_thrust: float = 0.0
    targets: dict[int, float] = field(default_factory=dict)
    turn_progress_deg: float = 0.0
    final_turn_yaw_deg: float = 0.0
    safe_stop: bool = False
    events: list[tuple[str, str]] = field(default_factory=list)  # (level, msg)


class MissionStateMachine:
    """Deterministic finite-state machine for dive -> swim -> 180 CW -> return -> hold."""

    def __init__(self, cfg: MissionConfig):
        self.cfg = cfg
        self.state = MissionState.WAIT_FOR_SENSORS
        self.mission_start_sec: "float | None" = None
        self.state_enter_sec: "float | None" = None
        self._last_step_sec: "float | None" = None
        self._settle_since_sec: "float | None" = None
        self._stale_warned = False

        self.start_yaw_deg = 0.0
        self.return_yaw_deg = 180.0
        self.turned_deg = 0.0
        self.abort_reason = ""

    def mission_elapsed(self, now_sec: float) -> float:
        return 0.0 if self.mission_start_sec is None else max(0.0, now_sec - self.mission_start_sec)

    def state_elapsed(self, now_sec: float) -> float:
        return 0.0 if self.state_enter_sec is None else max(0.0, now_sec - self.state_enter_sec)

    def _transition(
        self,
        new_state: MissionState,
        now_sec: float,
        reason: str,
        events: list[tuple[str, str]],
    ) -> None:
        old = self.state
        self.state = new_state
        self.state_enter_sec = now_sec
        self._settle_since_sec = None
        events.append((
            "INFO",
            f"[t=+{self.mission_elapsed(now_sec):6.1f}s] STATE {old.name} -> {new_state.name} | {reason}",
        ))

    def _abort(self, now_sec: float, reason: str, events: list[tuple[str, str]]) -> None:
        self.abort_reason = reason
        old = self.state
        self.state = MissionState.ABORTED
        self.state_enter_sec = now_sec
        self._settle_since_sec = None
        events.append((
            "ERROR",
            f"[t=+{self.mission_elapsed(now_sec):6.1f}s] ABORT {old.name} -> ABORTED | {reason}",
        ))

    def _check_settled(self, condition: bool, now_sec: float, required_sec: float) -> bool:
        if not condition:
            self._settle_since_sec = None
            return False
        if self._settle_since_sec is None:
            self._settle_since_sec = now_sec
        return (now_sec - self._settle_since_sec) >= required_sec

    def _targets_for(self, heave: float, yaw: float) -> dict[int, float]:
        return {
            DoF.HEAVE: float(heave),
            DoF.ROLL:  0.0,
            DoF.PITCH: 0.0,
            DoF.YAW:   float(wrap_deg_180(yaw)),
        }

    def step(self, tel: TelemetrySnapshot, now_sec: float) -> MissionOutput:
        if self.mission_start_sec is None:
            self.mission_start_sec = now_sec
        if self.state_enter_sec is None:
            self.state_enter_sec = now_sec
        dt = 0.0 if self._last_step_sec is None else max(0.0, now_sec - self._last_step_sec)
        self._last_step_sec = now_sec

        events: list[tuple[str, str]] = []

        if self.state in (MissionState.COMPLETE, MissionState.ABORTED):
            return MissionOutput(
                state=self.state,
                closed_loop_dofs=(),
                surge_thrust=0.0,
                sway_thrust=0.0,
                safe_stop=True,
                final_turn_yaw_deg=self.return_yaw_deg,
                events=events,
            )

        # Telemetry freshness watchdog once sensors have streamed
        if self.state != MissionState.WAIT_FOR_SENSORS:
            age = max(0.0, now_sec - tel.last_stamp_sec)
            if age > self.cfg.sensor_stale_abort_sec:
                self._abort(now_sec, f"Sensor telemetry lost for {age:.2f} s", events)
                return MissionOutput(
                    state=self.state,
                    closed_loop_dofs=(),
                    safe_stop=True,
                    final_turn_yaw_deg=self.return_yaw_deg,
                    events=events,
                )
            if age > self.cfg.sensor_stale_warn_sec:
                if not self._stale_warned:
                    events.append(("WARN", f"[t=+{self.mission_elapsed(now_sec):6.1f}s] SensorData stale ({age:.2f} s)"))
                    self._stale_warned = True
            else:
                self._stale_warned = False

        if self.state == MissionState.WAIT_FOR_SENSORS:
            if tel.sample_count >= 1 and tel.last_stamp_sec >= 0.0:
                self.start_yaw_deg = wrap_deg_180(tel.yaw_deg)
                self.return_yaw_deg = wrap_deg_180(self.start_yaw_deg + self.cfg.cw_sign * 180.0)
                self._transition(
                    MissionState.ARM_AND_STABILIZE,
                    now_sec,
                    (f"Sensors live (depth={tel.depth_m:.2f} m, yaw={self.start_yaw_deg:+.1f}°, "
                     f"roll={tel.roll_deg:+.1f}°, pitch={tel.pitch_deg:+.1f}°); "
                     f"planned return yaw={self.return_yaw_deg:+.1f}°"),
                    events,
                )
            return MissionOutput(
                state=self.state,
                closed_loop_dofs=(),
                targets=self._targets_for(tel.depth_m, self.start_yaw_deg),
                final_turn_yaw_deg=self.return_yaw_deg,
                events=events,
            )

        if self.state == MissionState.ARM_AND_STABILIZE:
            if self.state_elapsed(now_sec) >= self.cfg.arm_settle_sec:
                self._transition(
                    MissionState.DIVE,
                    now_sec,
                    (f"Closed-loop stabilized (HEAVE/ROLL/PITCH/YAW); "
                     f"diving to {self.cfg.target_depth_m:.2f} m at yaw={self.start_yaw_deg:+.1f}°"),
                    events,
                )
            return MissionOutput(
                state=self.state,
                closed_loop_dofs=CLOSED_LOOP_DOFS,
                targets=self._targets_for(self.cfg.target_depth_m, self.start_yaw_deg),
                final_turn_yaw_deg=self.return_yaw_deg,
                events=events,
            )

        if self.state == MissionState.DIVE:
            depth_err = abs(self.cfg.target_depth_m - tel.depth_m)
            if self._check_settled(depth_err <= self.cfg.depth_tolerance_m, now_sec, self.cfg.dive_settle_sec):
                self._transition(
                    MissionState.SWIM_OUT,
                    now_sec,
                    (f"Depth settled at {tel.depth_m:.2f} m (err {self.cfg.target_depth_m - tel.depth_m:+.2f} m); "
                     f"swimming forward @ surge={self.cfg.surge_thrust:+.1f} for {self.cfg.swim_duration_sec:.1f} s"),
                    events,
                )
                return MissionOutput(
                    state=self.state,
                    closed_loop_dofs=CLOSED_LOOP_DOFS,
                    surge_thrust=self.cfg.surge_thrust,
                    targets=self._targets_for(self.cfg.target_depth_m, self.start_yaw_deg),
                    final_turn_yaw_deg=self.return_yaw_deg,
                    events=events,
                )
            if self.state_elapsed(now_sec) > self.cfg.dive_timeout_sec:
                self._abort(
                    now_sec,
                    (f"Dive timeout after {self.cfg.dive_timeout_sec:.1f} s "
                     f"(depth={tel.depth_m:.2f} m, target={self.cfg.target_depth_m:.2f} m)"),
                    events,
                )
                return MissionOutput(state=self.state, closed_loop_dofs=(), safe_stop=True, events=events)

            return MissionOutput(
                state=self.state,
                closed_loop_dofs=CLOSED_LOOP_DOFS,
                targets=self._targets_for(self.cfg.target_depth_m, self.start_yaw_deg),
                final_turn_yaw_deg=self.return_yaw_deg,
                events=events,
            )

        if self.state == MissionState.SWIM_OUT:
            if self.state_elapsed(now_sec) >= self.cfg.swim_duration_sec:
                self._transition(
                    MissionState.SETTLE_BEFORE_TURN,
                    now_sec,
                    f"Completed outward leg ({self.cfg.swim_duration_sec:.1f} s); braking before CW 180° turn",
                    events,
                )
                return MissionOutput(
                    state=self.state,
                    closed_loop_dofs=CLOSED_LOOP_DOFS,
                    surge_thrust=0.0,
                    targets=self._targets_for(self.cfg.target_depth_m, self.start_yaw_deg),
                    final_turn_yaw_deg=self.return_yaw_deg,
                    events=events,
                )
            return MissionOutput(
                state=self.state,
                closed_loop_dofs=CLOSED_LOOP_DOFS,
                surge_thrust=self.cfg.surge_thrust,
                targets=self._targets_for(self.cfg.target_depth_m, self.start_yaw_deg),
                final_turn_yaw_deg=self.return_yaw_deg,
                events=events,
            )

        if self.state == MissionState.SETTLE_BEFORE_TURN:
            if self.state_elapsed(now_sec) >= self.cfg.pre_turn_settle_sec:
                self.turned_deg = 0.0
                self._transition(
                    MissionState.TURN_180_CW,
                    now_sec,
                    (f"Starting clockwise 180° turn ({self.start_yaw_deg:+.1f}° -> {self.return_yaw_deg:+.1f}° "
                     f"@ {self.cfg.turn_rate_dps:.1f} °/s)"),
                    events,
                )
            return MissionOutput(
                state=self.state,
                closed_loop_dofs=CLOSED_LOOP_DOFS,
                surge_thrust=0.0,
                targets=self._targets_for(self.cfg.target_depth_m, self.start_yaw_deg),
                final_turn_yaw_deg=self.return_yaw_deg,
                events=events,
            )

        if self.state == MissionState.TURN_180_CW:
            self.turned_deg = min(180.0, self.turned_deg + abs(self.cfg.turn_rate_dps) * dt)
            slewed_yaw = wrap_deg_180(self.start_yaw_deg + self.cfg.cw_sign * self.turned_deg)
            yaw_err = abs(angular_error_deg(self.return_yaw_deg, tel.yaw_deg))
            ramp_done = self.turned_deg >= 180.0 - 1e-3

            if self._check_settled(ramp_done and yaw_err <= self.cfg.yaw_tolerance_deg, now_sec, self.cfg.turn_settle_sec):
                ret_dur = self.cfg.effective_return_duration()
                ret_thr = self.cfg.effective_return_surge()
                self._transition(
                    MissionState.SWIM_BACK,
                    now_sec,
                    (f"180° CW turn settled at yaw={tel.yaw_deg:+.1f}° (target={self.return_yaw_deg:+.1f}°); "
                     f"swimming back @ surge={ret_thr:+.1f} for {ret_dur:.1f} s"),
                    events,
                )
                return MissionOutput(
                    state=self.state,
                    closed_loop_dofs=CLOSED_LOOP_DOFS,
                    surge_thrust=ret_thr,
                    targets=self._targets_for(self.cfg.target_depth_m, self.return_yaw_deg),
                    turn_progress_deg=180.0,
                    final_turn_yaw_deg=self.return_yaw_deg,
                    events=events,
                )

            if self.state_elapsed(now_sec) > self.cfg.turn_timeout_sec:
                self._abort(
                    now_sec,
                    (f"180° CW turn timeout after {self.cfg.turn_timeout_sec:.1f} s "
                     f"(yaw={tel.yaw_deg:+.1f}°, target={self.return_yaw_deg:+.1f}°)"),
                    events,
                )
                return MissionOutput(state=self.state, closed_loop_dofs=(), safe_stop=True, events=events)

            return MissionOutput(
                state=self.state,
                closed_loop_dofs=CLOSED_LOOP_DOFS,
                surge_thrust=0.0,
                targets=self._targets_for(self.cfg.target_depth_m, slewed_yaw),
                turn_progress_deg=self.turned_deg,
                final_turn_yaw_deg=self.return_yaw_deg,
                events=events,
            )

        if self.state == MissionState.SWIM_BACK:
            ret_dur = self.cfg.effective_return_duration()
            ret_thr = self.cfg.effective_return_surge()
            if self.state_elapsed(now_sec) >= ret_dur:
                hold_msg = (
                    "indefinitely (Ctrl-C to exit)"
                    if self.cfg.hold_duration_sec <= 0.0
                    else f"for {self.cfg.hold_duration_sec:.1f} s"
                )
                self._transition(
                    MissionState.HOLD_POSITION_DEPTH,
                    now_sec,
                    (f"Completed return leg ({ret_dur:.1f} s); holding depth={self.cfg.target_depth_m:.2f} m "
                     f"& yaw={self.return_yaw_deg:+.1f}° {hold_msg}"),
                    events,
                )
                return MissionOutput(
                    state=self.state,
                    closed_loop_dofs=CLOSED_LOOP_DOFS,
                    surge_thrust=0.0,
                    targets=self._targets_for(self.cfg.target_depth_m, self.return_yaw_deg),
                    final_turn_yaw_deg=self.return_yaw_deg,
                    events=events,
                )
            return MissionOutput(
                state=self.state,
                closed_loop_dofs=CLOSED_LOOP_DOFS,
                surge_thrust=ret_thr,
                targets=self._targets_for(self.cfg.target_depth_m, self.return_yaw_deg),
                final_turn_yaw_deg=self.return_yaw_deg,
                events=events,
            )

        if self.state == MissionState.HOLD_POSITION_DEPTH:
            if self.cfg.hold_duration_sec > 0.0 and self.state_elapsed(now_sec) >= self.cfg.hold_duration_sec:
                self._transition(
                    MissionState.COMPLETE,
                    now_sec,
                    f"Hold completed ({self.cfg.hold_duration_sec:.1f} s); resetting thrusters safely",
                    events,
                )
                return MissionOutput(
                    state=self.state,
                    closed_loop_dofs=(),
                    safe_stop=True,
                    final_turn_yaw_deg=self.return_yaw_deg,
                    events=events,
                )
            return MissionOutput(
                state=self.state,
                closed_loop_dofs=CLOSED_LOOP_DOFS,
                surge_thrust=0.0,
                targets=self._targets_for(self.cfg.target_depth_m, self.return_yaw_deg),
                final_turn_yaw_deg=self.return_yaw_deg,
                events=events,
            )

        return MissionOutput(state=self.state, closed_loop_dofs=(), safe_stop=True, events=events)


class MissionSMNode(Node):
    """ROS 2 wrapper executing MissionStateMachine against pecka_tvmc."""

    def __init__(
        self,
        cfg: MissionConfig,
        pid_params_path: "str | None" = None,
        load_pid: bool = True,
        log_interval_sec: float = 1.0,
    ):
        super().__init__("mission_sm")
        self.cfg = cfg
        self.sm = MissionStateMachine(cfg)
        self.log_interval_sec = max(0.1, log_interval_sec)
        self.tel = TelemetrySnapshot()

        self._pid_yaml_data: dict[int, dict[str, float]] = {}
        self._pid_yaml_path: "str | None" = None
        if load_pid:
            self._pid_yaml_data, self._pid_yaml_path = load_pid_yaml(pid_params_path)

        self._configured_dofs = False
        self._last_log_sec = -1e9
        self._stopped = False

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
        self.get_logger().info("pecka_tvmc Autonomous State-Machine Mission")
        self.get_logger().info(
            f"Config: depth={self.cfg.target_depth_m:.2f}m (±{self.cfg.depth_tolerance_m:.2f}m) | "
            f"surge={self.cfg.surge_thrust:+.1f} for {self.cfg.swim_duration_sec:.1f}s | "
            f"turn=180° CW (cw_sign={self.cfg.cw_sign:+.0f}, rate={self.cfg.turn_rate_dps:.1f}°/s, "
            f"±{self.cfg.yaw_tolerance_deg:.1f}°) | "
            f"return={self.cfg.effective_return_surge():+.1f} for {self.cfg.effective_return_duration():.1f}s | "
            f"hold={'until Ctrl-C' if self.cfg.hold_duration_sec <= 0.0 else f'{self.cfg.hold_duration_sec:.1f}s'}"
        )
        if self._pid_yaml_path:
            self.get_logger().info(f"PID gains seeded from: {self._pid_yaml_path}")
        else:
            self.get_logger().info("PID gains: using MotionControllerNode active parameters")
        self.get_logger().info("=" * 72)
        self.get_logger().info("Waiting for /pecka_tvmc/sensor_data ...")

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

    def _seed_pid_and_modes(self) -> None:
        param_fields = (
            "kp", "ki", "kd", "ko", "acceptable_error",
            "output_min", "output_max", "integral_min", "integral_max",
        )
        params: list[Parameter] = []
        for dof in CLOSED_LOOP_DOFS:
            sect = self._pid_yaml_data.get(dof)
            if sect:
                pfx = f"pid.{DOF_KEYS[dof]}."
                for field in param_fields:
                    if field in sect:
                        params.append(Parameter(
                            name=pfx + field,
                            value=ParameterValue(
                                type=ParameterType.PARAMETER_DOUBLE,
                                double_value=float(sect[field]),
                            ),
                        ))
        def _apply_modes() -> None:
            for dof in CLOSED_LOOP_DOFS:
                self._cli_mode.call_async(SetControlMode.Request(
                    dof=dof, mode=SetControlMode.Request.CLOSED_LOOP, apply_all=False))
            for dof in (DoF.SURGE, DoF.SWAY):
                self._cli_mode.call_async(SetControlMode.Request(
                    dof=dof, mode=SetControlMode.Request.OPEN_LOOP, apply_all=False))
                self._pub_thrust.publish(Thrust(dof=dof, thrust=0.0))

        if params and self._cli_params.service_is_ready():
            fut = self._cli_params.call_async(SetParameters.Request(parameters=params))
            fut.add_done_callback(lambda _f: _apply_modes())
        else:
            _apply_modes()

    def _publish_output(self, out: MissionOutput) -> None:
        if out.safe_stop:
            self.safe_stop()
            return
        if out.closed_loop_dofs:
            if not self._configured_dofs:
                if not self._cli_mode.service_is_ready():
                    return
                self._seed_pid_and_modes()
                self._configured_dofs = True
            for dof, tgt in out.targets.items():
                self._pub_target.publish(TargetPoint(dof=dof, target=float(tgt)))
            self._pub_thrust.publish(Thrust(dof=DoF.SURGE, thrust=float(out.surge_thrust)))
            self._pub_thrust.publish(Thrust(dof=DoF.SWAY, thrust=float(out.sway_thrust)))

    def _format_telemetry(self, now_sec: float, out: MissionOutput) -> str:
        t_miss = self.sm.mission_elapsed(now_sec)
        t_st = self.sm.state_elapsed(now_sec)
        yaw_tgt = out.targets.get(DoF.YAW, self.tel.yaw_deg)
        depth_tgt = out.targets.get(DoF.HEAVE, self.tel.depth_m)
        depth_err = depth_tgt - self.tel.depth_m
        yaw_err = angular_error_deg(yaw_tgt, self.tel.yaw_deg)

        phase_info = f"t_state={t_st:5.1f}s"
        if out.state == MissionState.SWIM_OUT:
            phase_info = f"leg={t_st:4.1f}/{self.cfg.swim_duration_sec:.1f}s"
        elif out.state == MissionState.SWIM_BACK:
            phase_info = f"leg={t_st:4.1f}/{self.cfg.effective_return_duration():.1f}s"
        elif out.state == MissionState.TURN_180_CW:
            rem = angular_error_deg(out.final_turn_yaw_deg, self.tel.yaw_deg)
            phase_info = f"turn={out.turn_progress_deg:5.1f}/180° rem={rem:+.1f}°"

        thr_str = (
            "[" + ",".join(f"{v:+.0f}" for v in self.tel.thrust_fb) + "]"
            if self.tel.thrust_fb else "n/a"
        )
        pwm_str = (
            "[" + ",".join(f"{p}" for p in self.tel.pwm_fb) + "]"
            if self.tel.pwm_fb else "n/a"
        )
        return (
            f"[t=+{t_miss:6.1f}s] [{out.state.name:<19}] {phase_info} | "
            f"depth={self.tel.depth_m:+.2f}m (tgt {depth_tgt:.2f}, err {depth_err:+.2f}) | "
            f"yaw={self.tel.yaw_deg:+6.1f}° (tgt {yaw_tgt:+6.1f}°, err {yaw_err:+6.1f}°) | "
            f"r={self.tel.roll_deg:+5.1f}° p={self.tel.pitch_deg:+5.1f}° | "
            f"surge={out.surge_thrust:+5.1f} | thr={thr_str} | pwm={pwm_str}"
        )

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

        self._publish_output(out)

        if out.state in (MissionState.COMPLETE, MissionState.ABORTED):
            self._log_summary(now_sec)
            self._timer.cancel()
            rclpy.shutdown()
            return

        if now_sec - self._last_log_sec >= self.log_interval_sec:
            if out.state == MissionState.WAIT_FOR_SENSORS:
                self.get_logger().info(
                    f"[t=+{self.sm.mission_elapsed(now_sec):6.1f}s] [WAIT_FOR_SENSORS   ] "
                    f"samples={self.tel.sample_count} — waiting for /pecka_tvmc/sensor_data"
                )
            else:
                self.get_logger().info(self._format_telemetry(now_sec, out))
            self._last_log_sec = now_sec

    def _log_summary(self, now_sec: float) -> None:
        self.get_logger().info("=" * 72)
        self.get_logger().info(
            f"Mission finished: state={self.sm.state.name} | total={self.sm.mission_elapsed(now_sec):.1f} s | "
            f"final depth={self.tel.depth_m:+.2f} m | final yaw={self.tel.yaw_deg:+.1f}° | "
            f"roll={self.tel.roll_deg:+.1f}° pitch={self.tel.pitch_deg:+.1f}°"
        )
        if self.sm.abort_reason:
            self.get_logger().error(f"Abort reason: {self.sm.abort_reason}")
        self.get_logger().info("All DoFs set to OPEN_LOOP and thrusters reset to neutral.")
        self.get_logger().info("=" * 72)

    def safe_stop(self) -> None:
        if self._stopped or not rclpy.ok():
            return
        self._stopped = True
        for dof in (DoF.SURGE, DoF.SWAY):
            self._pub_thrust.publish(Thrust(dof=dof, thrust=0.0))
        self._pub_cmd.publish(Command(command=Command.RESET_THRUSTERS))


def parse_args(argv: "list[str] | None" = None) -> tuple[argparse.Namespace, list[str]]:
    parser = argparse.ArgumentParser(
        description="Autonomous state-machine mission: dive, swim straight, 180° CW turn, swim back, hold depth/heading"
    )
    parser.add_argument("--depth", type=float, default=0.50, help="Target depth in metres (default: 0.50)")
    parser.add_argument("--depth-tol", type=float, default=0.05, help="Depth settle tolerance in metres (default: 0.05)")
    parser.add_argument("--dive-settle", type=float, default=2.0, help="Seconds within depth tol before swimming (default: 2.0)")
    parser.add_argument("--dive-timeout", type=float, default=25.0, help="Max seconds to reach depth (default: 25.0)")
    parser.add_argument("--surge-thrust", type=float, default=35.0, help="Forward surge thrust [-100..100] (default: 35.0)")
    parser.add_argument("--return-surge", type=float, default=None, help="Return surge thrust (default: same as --surge-thrust)")
    parser.add_argument("--swim-time", type=float, default=6.0, help="Outward swim duration in seconds (default: 6.0)")
    parser.add_argument("--return-time", type=float, default=None, help="Return swim duration in seconds (default: same as --swim-time)")
    parser.add_argument("--pre-turn-settle", type=float, default=1.5, help="Brake pause before turning (default: 1.5)")
    parser.add_argument("--turn-rate", type=float, default=25.0, help="Clockwise yaw slew rate in deg/s (default: 25.0)")
    parser.add_argument("--cw-sign", type=float, default=1.0, choices=(1.0, -1.0), help="Yaw sign for clockwise turn: +1 NED (default), -1 ENU")
    parser.add_argument("--yaw-tol", type=float, default=5.0, help="Yaw settle tolerance in degrees (default: 5.0)")
    parser.add_argument("--turn-settle", type=float, default=1.5, help="Seconds within yaw tol after 180° turn (default: 1.5)")
    parser.add_argument("--turn-timeout", type=float, default=25.0, help="Max seconds for 180° turn (default: 25.0)")
    parser.add_argument("--hold-time", type=float, default=0.0, help="Final hold duration in seconds; 0 holds until Ctrl-C (default: 0.0)")
    parser.add_argument("--log-interval", type=float, default=1.0, help="Telemetry print interval in seconds (default: 1.0)")
    parser.add_argument("--pid-params", default=None, help="Path to pid_params.yaml (default: package config/pid_params.yaml)")
    parser.add_argument("--no-load-pid-yaml", action="store_true", help="Do not overwrite active /motion_controller PID params from YAML")
    return parser.parse_known_args(argv)


def main(argv: "list[str] | None" = None) -> None:
    args, ros_args = parse_args(argv)
    cfg = MissionConfig(
        target_depth_m=args.depth,
        depth_tolerance_m=args.depth_tol,
        dive_settle_sec=args.dive_settle,
        dive_timeout_sec=args.dive_timeout,
        surge_thrust=args.surge_thrust,
        return_surge_thrust=args.return_surge,
        swim_duration_sec=args.swim_time,
        return_duration_sec=args.return_time,
        pre_turn_settle_sec=args.pre_turn_settle,
        turn_rate_dps=args.turn_rate,
        cw_sign=args.cw_sign,
        yaw_tolerance_deg=args.yaw_tol,
        turn_settle_sec=args.turn_settle,
        turn_timeout_sec=args.turn_timeout,
        hold_duration_sec=args.hold_time,
    )

    rclpy.init(args=[sys.argv[0], *ros_args])
    node = MissionSMNode(
        cfg=cfg,
        pid_params_path=args.pid_params,
        load_pid=not args.no_load_pid_yaml,
        log_interval_sec=args.log_interval,
    )

    def _on_signal(_sig, _frame):
        node.get_logger().warn("Interrupt received — halting thrusters safely...")
        node.safe_stop()
        if rclpy.ok():
            rclpy.shutdown()

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.safe_stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

