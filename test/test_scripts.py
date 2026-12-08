#!/usr/bin/env python3
"""Unit tests for pecka_tvmc Python control scripts (interface.py, mission_sm.py)."""

import os
import sys
import tempfile
import unittest

SCRIPTS_DIR = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    "scripts",
)
CONFIG_DIR = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    "config",
)
if SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, SCRIPTS_DIR)

import interface  # noqa: E402
import mission_sm  # noqa: E402


class TestInterfacePidYaml(unittest.TestCase):
    def test_loads_repo_pid_params_yaml(self):
        yaml_path = os.path.join(CONFIG_DIR, "pid_params.yaml")
        presets, targets, resolved = interface.load_pid_presets(yaml_path)

        self.assertEqual(resolved, os.path.realpath(yaml_path))
        self.assertAlmostEqual(presets[interface.HEAVE]["kp"], 12.0)
        self.assertAlmostEqual(presets[interface.HEAVE]["ki"], 1.2)
        self.assertAlmostEqual(presets[interface.HEAVE]["kd"], 4.0)
        self.assertAlmostEqual(presets[interface.HEAVE]["ko"], 18.0)
        self.assertAlmostEqual(presets[interface.HEAVE]["output_max"], 100.0)
        self.assertAlmostEqual(presets[interface.ROLL]["output_max"], 80.0)
        self.assertAlmostEqual(presets[interface.ROLL]["integral_max"], 15.0)
        self.assertAlmostEqual(presets[interface.YAW]["kp"], 6.0)
        self.assertAlmostEqual(presets[interface.YAW]["acceptable_error"], 1.0)
        self.assertAlmostEqual(targets[interface.HEAVE], 0.43)

    def test_custom_yaml_overrides_gains_and_optional_target(self):
        custom_yaml = """
motion_controller:
  ros__parameters:
    pid:
      heave:
        kp: 9.25
        ki: 0.75
        kd: 0.4
        ko: 7.5
        acceptable_error: 0.03
        output_min: -70.0
        output_max: 70.0
        integral_min: -12.0
        integral_max: 12.0
        target: 0.85
"""
        with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as tf:
            tf.write(custom_yaml)
            tmp_path = tf.name
        try:
            presets, targets, resolved = interface.load_pid_presets(tmp_path)
            self.assertEqual(resolved, os.path.realpath(tmp_path))
            self.assertAlmostEqual(presets[interface.HEAVE]["kp"], 9.25)
            self.assertAlmostEqual(presets[interface.HEAVE]["ko"], 7.5)
            self.assertAlmostEqual(presets[interface.HEAVE]["output_max"], 70.0)
            self.assertAlmostEqual(targets[interface.HEAVE], 0.85)
        finally:
            os.unlink(tmp_path)


class TestMissionStateMachine(unittest.TestCase):
    def test_full_mission_dive_swim_turn_180_cw_swim_back_and_hold(self):
        cfg = mission_sm.MissionConfig(
            target_depth_m=0.60,
            depth_tolerance_m=0.05,
            dive_settle_sec=1.0,
            dive_timeout_sec=10.0,
            arm_settle_sec=0.2,
            surge_thrust=40.0,
            swim_duration_sec=2.0,
            pre_turn_settle_sec=0.5,
            turn_rate_dps=90.0,   # 180 deg in 2.0 s
            cw_sign=1.0,
            yaw_tolerance_deg=4.0,
            turn_settle_sec=0.5,
            turn_timeout_sec=10.0,
            hold_duration_sec=1.0,
        )
        sm = mission_sm.MissionStateMachine(cfg)
        tel = mission_sm.TelemetrySnapshot()

        t = 0.0
        dt = 0.1
        # Wait state before any samples arrive
        out = sm.step(tel, t)
        self.assertEqual(out.state, mission_sm.MissionState.WAIT_FOR_SENSORS)

        seen_states = [out.state]
        yaw_targets_during_turn = []
        depth = 0.0
        yaw = 170.0  # start near +180 boundary to test wraparound across +-180

        for _ in range(250):
            t += dt
            tel.sample_count += 1
            tel.last_stamp_sec = t
            tel.depth_m = depth
            tel.yaw_deg = mission_sm.wrap_deg_180(yaw)
            tel.roll_deg = 0.1
            tel.pitch_deg = -0.2

            out = sm.step(tel, t)
            if out.state != seen_states[-1]:
                seen_states.append(out.state)

            if out.state == mission_sm.MissionState.DIVE:
                # Plant converges toward target_depth_m
                depth += 0.25 * (cfg.target_depth_m - depth)
            elif out.state == mission_sm.MissionState.SWIM_OUT:
                self.assertAlmostEqual(out.surge_thrust, 40.0)
                self.assertAlmostEqual(out.targets[mission_sm.DoF.YAW], 170.0)
            elif out.state == mission_sm.MissionState.TURN_180_CW:
                self.assertAlmostEqual(out.surge_thrust, 0.0)
                yaw_targets_during_turn.append(out.targets[mission_sm.DoF.YAW])
                # Follow slewed yaw setpoint smoothly clockwise
                err = mission_sm.angular_error_deg(out.targets[mission_sm.DoF.YAW], yaw)
                yaw = mission_sm.wrap_deg_180(yaw + err)
            elif out.state == mission_sm.MissionState.SWIM_BACK:
                self.assertAlmostEqual(out.surge_thrust, 40.0)
                self.assertAlmostEqual(out.targets[mission_sm.DoF.YAW], -10.0)
            elif out.state == mission_sm.MissionState.HOLD_POSITION_DEPTH:
                self.assertAlmostEqual(out.surge_thrust, 0.0)
                self.assertAlmostEqual(out.targets[mission_sm.DoF.HEAVE], 0.60)
                self.assertAlmostEqual(out.targets[mission_sm.DoF.YAW], -10.0)
            elif out.state == mission_sm.MissionState.COMPLETE:
                self.assertTrue(out.safe_stop)
                break

        self.assertEqual(
            seen_states,
            [
                mission_sm.MissionState.WAIT_FOR_SENSORS,
                mission_sm.MissionState.ARM_AND_STABILIZE,
                mission_sm.MissionState.DIVE,
                mission_sm.MissionState.SWIM_OUT,
                mission_sm.MissionState.SETTLE_BEFORE_TURN,
                mission_sm.MissionState.TURN_180_CW,
                mission_sm.MissionState.SWIM_BACK,
                mission_sm.MissionState.HOLD_POSITION_DEPTH,
                mission_sm.MissionState.COMPLETE,
            ],
        )
        # Ensure turn stepped monotonically clockwise across the +/-180 boundary
        self.assertGreater(len(yaw_targets_during_turn), 5)
        self.assertAlmostEqual(yaw_targets_during_turn[0], 170.0, delta=0.1)
        self.assertAlmostEqual(yaw_targets_during_turn[1], 179.0, delta=0.1)
        for a, b in zip(yaw_targets_during_turn, yaw_targets_during_turn[1:]):
            self.assertGreaterEqual(mission_sm.angular_error_deg(b, a), -1e-6)
        self.assertAlmostEqual(yaw_targets_during_turn[-1], -10.0, delta=0.1)

    def test_stale_telemetry_aborts_safely(self):
        cfg = mission_sm.MissionConfig(arm_settle_sec=0.1, sensor_stale_abort_sec=0.5)
        sm = mission_sm.MissionStateMachine(cfg)
        tel = mission_sm.TelemetrySnapshot(sample_count=1, last_stamp_sec=1.0, depth_m=0.0, yaw_deg=0.0)
        sm.step(tel, 1.0)
        out = sm.step(tel, 1.8)
        self.assertEqual(out.state, mission_sm.MissionState.ABORTED)
        self.assertTrue(out.safe_stop)
        self.assertIn("Sensor telemetry lost", sm.abort_reason)


if __name__ == "__main__":
    unittest.main()
