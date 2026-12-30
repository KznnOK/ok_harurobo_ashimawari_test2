"""運動学・デッドゾーン・座標変換・加減速制限・HeadingController・IMU CSV パーサの単体テスト."""

import math
import unittest

from harurobo_asimawari.heading_controller import HeadingController, wrap_rad
from harurobo_asimawari.imu_serial_node import parse_imu_csv_line
from harurobo_asimawari.omni_kinematics import (
    apply_deadzone,
    field_to_robot_velocity,
    forward_kinematics_x_omni_rps,
    limit_linear_velocity,
    OmniKinematics,
)


class TestKinematicsAndHeading(unittest.TestCase):

    def test_apply_deadzone(self):
        self.assertEqual(apply_deadzone(0.0, 0.1), 0.0)
        self.assertEqual(apply_deadzone(0.09, 0.1), 0.0)
        self.assertEqual(apply_deadzone(-0.09, 0.1), 0.0)
        self.assertTrue(math.isclose(apply_deadzone(1.0, 0.1), 1.0, abs_tol=1e-6))
        self.assertTrue(math.isclose(apply_deadzone(-1.0, 0.1), -1.0, abs_tol=1e-6))
        self.assertTrue(math.isclose(apply_deadzone(0.55, 0.1), 0.5, abs_tol=1e-6))

    def test_field_to_robot_velocity(self):
        vx, vy = field_to_robot_velocity(1.0, 0.0, 0.0)
        self.assertTrue(math.isclose(vx, 1.0, abs_tol=1e-6))
        self.assertTrue(math.isclose(vy, 0.0, abs_tol=1e-6))

        vx, vy = field_to_robot_velocity(1.0, 0.0, math.radians(90.0))
        self.assertTrue(math.isclose(vx, 0.0, abs_tol=1e-6))
        self.assertTrue(math.isclose(vy, -1.0, abs_tol=1e-6))

        vx, vy = field_to_robot_velocity(0.0, 1.0, math.radians(90.0))
        self.assertTrue(math.isclose(vx, 1.0, abs_tol=1e-6))
        self.assertTrue(math.isclose(vy, 0.0, abs_tol=1e-6))

        vx, vy = field_to_robot_velocity(1.0, 0.0, math.radians(180.0))
        self.assertTrue(math.isclose(vx, -1.0, abs_tol=1e-6))
        self.assertTrue(math.isclose(vy, 0.0, abs_tol=1e-6))

    def test_parse_imu_csv_line(self):
        self.assertIsNone(parse_imu_csv_line(''))
        self.assertIsNone(parse_imu_csv_line('# BNO055 found at 0x29\r\n'))
        self.assertIsNone(
            parse_imu_csv_line('timestamp_ms,yaw_deg,yaw_unwrapped_deg,pitch_deg,roll_deg,status\n')
        )
        self.assertIsNone(parse_imu_csv_line('100,10.0,20.0'))
        self.assertIsNone(parse_imu_csv_line('100,nan,0.0,0.0,0.0,3'))

        sample = parse_imu_csv_line('12345,90.25,-269.75,1.50,-0.75,3\r\n')
        self.assertIsNotNone(sample)
        self.assertEqual(sample.timestamp_ms, 12345)
        self.assertTrue(math.isclose(sample.yaw_deg, 90.25, abs_tol=1e-6))
        self.assertTrue(math.isclose(sample.yaw_unwrapped_deg, -269.75, abs_tol=1e-6))
        self.assertTrue(math.isclose(sample.pitch_deg, 1.50, abs_tol=1e-6))
        self.assertTrue(math.isclose(sample.roll_deg, -0.75, abs_tol=1e-6))
        self.assertEqual(sample.status, 3)

    def test_omni_kinematics_directions(self):
        kin = OmniKinematics(
            wheel_angles_deg=[45.0, 135.0, 225.0, 315.0],
            wheel_radius_m=0.0625,
            robot_radius_m=0.25,
            gear_ratio=1.0,
            max_wheel_rps=10.0,
        )
        self.assertEqual(kin.compute_wheel_rps(0.0, 0.0, 0.0), [0.0, 0.0, 0.0, 0.0])

        fwd = kin.compute_wheel_rps(1.0, 0.0, 0.0)
        expected_fwd = math.sin(math.radians(45.0)) / (2.0 * math.pi * 0.0625)
        self.assertTrue(math.isclose(fwd[0], -expected_fwd, rel_tol=1e-6))
        self.assertTrue(math.isclose(fwd[1], -expected_fwd, rel_tol=1e-6))
        self.assertTrue(math.isclose(fwd[2], expected_fwd, rel_tol=1e-6))
        self.assertTrue(math.isclose(fwd[3], expected_fwd, rel_tol=1e-6))

        left = kin.compute_wheel_rps(0.0, 1.0, 0.0)
        self.assertTrue(math.isclose(left[0], expected_fwd, rel_tol=1e-6))
        self.assertTrue(math.isclose(left[1], -expected_fwd, rel_tol=1e-6))
        self.assertTrue(math.isclose(left[2], -expected_fwd, rel_tol=1e-6))
        self.assertTrue(math.isclose(left[3], expected_fwd, rel_tol=1e-6))

        rot = kin.compute_wheel_rps(0.0, 0.0, 2.0)
        expected_rot = (0.25 * 2.0) / (2.0 * math.pi * 0.0625)
        for r in rot:
            self.assertTrue(math.isclose(r, expected_rot, rel_tol=1e-6))

    def test_omni_kinematics_preserves_ratio_when_saturated(self):
        kin = OmniKinematics(
            wheel_angles_deg=[45.0, 135.0, 225.0, 315.0],
            wheel_radius_m=0.0625,
            robot_radius_m=0.25,
            gear_ratio=1.0,
            max_wheel_rps=2.0,
        )
        unclamped = OmniKinematics(
            wheel_angles_deg=[45.0, 135.0, 225.0, 315.0],
            wheel_radius_m=0.0625,
            robot_radius_m=0.25,
            gear_ratio=1.0,
            max_wheel_rps=100.0,
        ).compute_wheel_rps(1.5, 0.5, 1.0)

        clamped = kin.compute_wheel_rps(1.5, 0.5, 1.0)
        self.assertTrue(math.isclose(max(abs(v) for v in clamped), 2.0, rel_tol=1e-6))
        scale = clamped[2] / unclamped[2]
        for u, c in zip(unclamped, clamped):
            self.assertTrue(math.isclose(c, u * scale, rel_tol=1e-6))

    def test_forward_kinematics_roundtrip(self):
        kin = OmniKinematics(
            wheel_angles_deg=[45.0, 135.0, 225.0, 315.0],
            wheel_radius_m=0.0625,
            robot_radius_m=0.258,
            gear_ratio=1.0,
            max_wheel_rps=10.0,
        )
        wheel_rps = kin.compute_wheel_rps(0.6, -0.4, 1.2)
        vx, vy, omega, slip = forward_kinematics_x_omni_rps(wheel_rps, 0.0625, 0.258, 1.0)
        self.assertTrue(math.isclose(vx, 0.6, abs_tol=1e-6))
        self.assertTrue(math.isclose(vy, -0.4, abs_tol=1e-6))
        self.assertTrue(math.isclose(omega, 1.2, abs_tol=1e-6))
        self.assertTrue(math.isclose(slip, 0.0, abs_tol=1e-6))

    def test_limit_linear_velocity_accel_and_decel(self):
        vx, vy = limit_linear_velocity(0.0, 0.0, 1.0, 0.0, 0.02, 4.0, 3.5)
        self.assertTrue(math.isclose(vx, 0.08, abs_tol=1e-6))
        self.assertEqual(vy, 0.0)

        vx, vy = limit_linear_velocity(1.0, 0.0, 0.0, 0.0, 0.02, 4.0, 3.5)
        self.assertTrue(math.isclose(vx, 0.93, abs_tol=1e-6))
        self.assertEqual(vy, 0.0)

        vx, vy = limit_linear_velocity(0.05, 0.0, 0.0, 0.0, 0.02, 4.0, 3.5)
        self.assertEqual((vx, vy), (0.0, 0.0))

        vx, vy = limit_linear_velocity(1.0, 0.0, 0.0, 0.0, 0.02, 0.0, 0.0)
        self.assertEqual((vx, vy), (0.0, 0.0))

    def test_heading_controller_hold_and_turn_90(self):
        ctrl = HeadingController(
            kp_yaw=3.0,
            kd_yaw=0.0,
            max_yaw_rate_radps=1.5,
            deadband_deg=1.5,
            turn_90_tolerance_deg=2.0,
            heading_hold_enabled=True,
        )

        self.assertEqual(ctrl.compute_omega(0.0, 0.0, 0.02, is_translating=False), 0.0)
        self.assertEqual(ctrl.compute_omega(0.0, math.radians(20.0), 0.02, is_translating=False), 0.0)
        self.assertTrue(math.isclose(ctrl.target_yaw_rad, math.radians(20.0), abs_tol=1e-6))

        self.assertEqual(ctrl.compute_omega(0.0, 0.0, 0.02, is_translating=False), 0.0)
        self.assertEqual(ctrl.compute_omega(0.0, math.radians(1.0), 0.02, is_translating=True), 0.0)
        omega_corr = ctrl.compute_omega(0.0, math.radians(-10.0), 0.02, is_translating=True)
        self.assertGreater(omega_corr, 0.0)
        self.assertLessEqual(omega_corr, 1.5)

        self.assertTrue(ctrl.command_turn_90(+1, math.radians(0.0)))
        self.assertTrue(ctrl.is_turning_90)
        omega_turn = ctrl.compute_omega(0.0, math.radians(10.0), 0.02, is_translating=False)
        self.assertGreater(omega_turn, 0.0)
        self.assertEqual(ctrl.compute_omega(0.0, math.radians(89.0), 0.02, is_translating=False), 0.0)
        self.assertFalse(ctrl.is_turning_90)

        self.assertTrue(ctrl.command_turn_90(+1, math.radians(170.0)))
        self.assertTrue(math.isclose(ctrl.target_yaw_rad, math.radians(-100.0), abs_tol=1e-6))
        self.assertGreater(ctrl.compute_omega(0.0, math.radians(170.0), 0.02), 0.0)

        omega_manual = ctrl.compute_omega(-0.8, math.radians(175.0), 0.02)
        self.assertEqual(omega_manual, -0.8)
        self.assertFalse(ctrl.is_turning_90)
        self.assertTrue(math.isclose(ctrl.target_yaw_rad, math.radians(175.0), abs_tol=1e-6))

        self.assertTrue(ctrl.command_turn_90(+1, math.radians(0.0)))
        self.assertTrue(ctrl.command_turn_90(+1, math.radians(5.0)))
        self.assertTrue(math.isclose(abs(wrap_rad(ctrl.target_yaw_rad)), math.pi, abs_tol=1e-6))
        ctrl.reset_for_imu_zero()
        self.assertFalse(ctrl.is_turning_90)
        self.assertEqual(ctrl.target_yaw_rad, 0.0)


if __name__ == '__main__':
    unittest.main()
