#!/usr/bin/env python3
"""Unit tests for pecka_tvmc Python control scripts (interface.py, mission_sm.py)."""

import os
import sys
import tempfile
import unittest
import yaml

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
import timed_run  # noqa: E402


class TestInterfacePidYaml(unittest.TestCase):
    def test_loads_repo_pid_params_yaml(self):
        yaml_path = os.path.join(CONFIG_DIR, "pid_params.yaml")
        with open(yaml_path, "r", encoding="utf-8") as f:
            raw_pid = yaml.safe_load(f)["motion_controller"]["ros__parameters"]["pid"]
        presets, targets, resolved = interface.load_pid_presets(yaml_path)

        self.assertEqual(resolved, os.path.realpath(yaml_path))
        for dof, key in ((interface.HEAVE, "heave"), (interface.ROLL, "roll"),
                         (interface.PITCH, "pitch"), (interface.YAW, "yaw")):
            for field in ("kp", "ki", "kd", "ko", "acceptable_error",
                          "output_min", "output_max", "integral_min", "integral_max"):
                self.assertAlmostEqual(presets[dof][field], float(raw_pid[key][field]))
        self.assertAlmostEqual(targets[interface.HEAVE], 0.24)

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
        self.assertEqual(out.state, mission_sm.MissionStateMachine.wait_for_sensors)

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

            if out.state == mission_sm.MissionStateMachine.dive:
                # Plant converges toward target_depth_m
                depth += 0.25 * (cfg.target_depth_m - depth)
            elif out.state == mission_sm.MissionStateMachine.swim_out:
                self.assertAlmostEqual(out.surge_thrust, 40.0)
                self.assertAlmostEqual(out.targets[mission_sm.DoF.YAW], 170.0)
            elif out.state == mission_sm.MissionStateMachine.turn_180_cw:
                self.assertAlmostEqual(out.surge_thrust, 0.0)
                yaw_targets_during_turn.append(out.targets[mission_sm.DoF.YAW])
                # Follow slewed yaw setpoint smoothly clockwise
                err = mission_sm.angular_error_deg(out.targets[mission_sm.DoF.YAW], yaw)
                yaw = mission_sm.wrap_deg_180(yaw + err)
            elif out.state == mission_sm.MissionStateMachine.swim_back:
                self.assertAlmostEqual(out.surge_thrust, 40.0)
                self.assertAlmostEqual(out.targets[mission_sm.DoF.YAW], -10.0)
            elif out.state == mission_sm.MissionStateMachine.hold_position_depth:
                self.assertAlmostEqual(out.surge_thrust, 0.0)
                self.assertAlmostEqual(out.targets[mission_sm.DoF.HEAVE], 0.60)
                self.assertAlmostEqual(out.targets[mission_sm.DoF.YAW], -10.0)
            elif out.state == mission_sm.MissionStateMachine.complete:
                self.assertTrue(out.safe_stop)
                break

        self.assertEqual(
            seen_states,
            [
                mission_sm.MissionStateMachine.wait_for_sensors,
                mission_sm.MissionStateMachine.arm_and_stabilize,
                mission_sm.MissionStateMachine.dive,
                mission_sm.MissionStateMachine.swim_out,
                mission_sm.MissionStateMachine.settle_before_turn,
                mission_sm.MissionStateMachine.turn_180_cw,
                mission_sm.MissionStateMachine.swim_back,
                mission_sm.MissionStateMachine.hold_position_depth,
                mission_sm.MissionStateMachine.complete,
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
        self.assertEqual(out.state, mission_sm.MissionStateMachine.aborted)
        self.assertTrue(out.safe_stop)
        self.assertIn("Sensor telemetry lost", sm.abort_reason)

    def test_dive_timeout_aborts_safely(self):
        cfg = mission_sm.MissionConfig(
            target_depth_m=1.0,
            arm_settle_sec=0.1,
            dive_timeout_sec=0.5,
        )
        sm = mission_sm.MissionStateMachine(cfg)
        tel = mission_sm.TelemetrySnapshot(sample_count=1, last_stamp_sec=0.0, depth_m=0.0, yaw_deg=0.0)
        t = 0.0
        for _ in range(15):
            t += 0.1
            tel.sample_count += 1
            tel.last_stamp_sec = t
            out = sm.step(tel, t)
            if out.state == mission_sm.MissionStateMachine.aborted:
                break
        self.assertEqual(out.state, mission_sm.MissionStateMachine.aborted)
        self.assertTrue(out.safe_stop)
        self.assertIn("Dive timeout", sm.abort_reason)


class TestTimedRunStateMachine(unittest.TestCase):
    def test_heave_surge_yaw_surge_hold_sequence(self):
        cfg = timed_run.TimedRunConfig(
            depth_target_m=0.22,
            heave_settle_sec=0.5,
            surge_1_sec=1.0,
            yaw_sec=0.5,
            surge_2_sec=0.6,
            hold_after_sec=0.4,
            surge_thrust=30.0,
            yaw_thrust=25.0,
        )
        sm = timed_run.TimedRunStateMachine(cfg)
        tel = timed_run.TelemetrySnapshot()
        seen = [sm.step(tel, 0.0).state]

        t = 0.0
        for _ in range(50):
            t += 0.1
            tel.sample_count += 1
            tel.last_stamp_sec = t
            out = sm.step(tel, t)
            if out.state != seen[-1]:
                seen.append(out.state)
            if out.state == timed_run.TimedRunStateMachine.surge_1:
                self.assertTrue(out.heave_pid_on)
                self.assertAlmostEqual(out.surge_thrust, 30.0)
                self.assertAlmostEqual(out.yaw_thrust, 0.0)
            elif out.state == timed_run.TimedRunStateMachine.yaw_turn:
                self.assertTrue(out.heave_pid_on)
                self.assertAlmostEqual(out.surge_thrust, 0.0)
                self.assertAlmostEqual(out.yaw_thrust, 25.0)
            elif out.state == timed_run.TimedRunStateMachine.surge_2:
                self.assertTrue(out.heave_pid_on)
                self.assertAlmostEqual(out.surge_thrust, 30.0)
                self.assertAlmostEqual(out.yaw_thrust, 0.0)
            elif out.state == timed_run.TimedRunStateMachine.hold_heave:
                self.assertTrue(out.heave_pid_on)
                self.assertAlmostEqual(out.surge_thrust, 0.0)
                self.assertAlmostEqual(out.yaw_thrust, 0.0)
            elif out.state == timed_run.TimedRunStateMachine.complete:
                self.assertTrue(out.safe_stop)
                break

        self.assertEqual(
            seen,
            [
                timed_run.TimedRunStateMachine.wait_for_sensors,
                timed_run.TimedRunStateMachine.heave_hold_init,
                timed_run.TimedRunStateMachine.surge_1,
                timed_run.TimedRunStateMachine.yaw_turn,
                timed_run.TimedRunStateMachine.surge_2,
                timed_run.TimedRunStateMachine.hold_heave,
                timed_run.TimedRunStateMachine.complete,
            ],
        )


class TestInterfaceMultiDofState(unittest.TestCase):
    def test_cruise_surge_with_simultaneous_yaw_hold_and_release(self):
        st = interface.ManualCommandState(hold_grace_sec=0.5, manual_thrust=50.0)
        # Step Surge cruise forward twice -> +30.0
        st.step_cruise("W")
        st.step_cruise("W")
        self.assertAlmostEqual(st.effective_vector()[interface.SURGE], 30.0)

        # Hold Yaw right ('d') simultaneously -> both SURGE=30 and YAW=+50 active
        st.press_hold("d", now=1.0)
        vec = st.effective_vector()
        self.assertAlmostEqual(vec[interface.SURGE], 30.0)
        self.assertAlmostEqual(vec[interface.YAW], 50.0)

        # Adjust hold magnitude -> updates held Yaw live while keeping cruise Surge=30
        st.adjust_magnitude(-15.0)
        vec = st.effective_vector()
        self.assertAlmostEqual(vec[interface.SURGE], 30.0)
        self.assertAlmostEqual(vec[interface.YAW], 35.0)

        # Release 'd' on timeout -> YAW returns to 0 while SURGE cruise remains +30
        released = st.expire_keys(now=2.0)
        self.assertEqual(released, [interface.YAW])
        vec = st.effective_vector()
        self.assertAlmostEqual(vec[interface.SURGE], 30.0)
        self.assertAlmostEqual(vec[interface.YAW], 0.0)

        # SPACE clears both cruise and held commands
        st.clear_manual()
        self.assertEqual(st.effective_vector(), [0.0] * interface.DOF_COUNT)

    def test_wrap_deg_180_bounds(self):
        self.assertAlmostEqual(interface.wrap_deg_180(185.0), -175.0)
        self.assertAlmostEqual(interface.wrap_deg_180(-190.0), 170.0)


if __name__ == "__main__":
    unittest.main()
