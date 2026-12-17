import math
import struct
import unittest

import can
from geometry_msgs.msg import Twist
from harurobo_asimawari.field_teleop_node import FieldTeleopNode
from harurobo_asimawari.imu_serial_node import parse_imu_csv_line
from harurobo_asimawari.omni_drive_node import OmniDriveNode
from harurobo_asimawari.omni_kinematics import (
    apply_deadzone,
    field_to_robot_velocity,
    forward_kinematics_x_omni_rps,
    OmniKinematics,
)
from harurobo_asimawari.web_visualizer_node import VisualizerState
import rclpy
from sensor_msgs.msg import Joy
from std_msgs.msg import Float64


def _drain_frames(rx_bus: can.BusABC, timeout: float = 0.05):
    frames = []
    while True:
        msg = rx_bus.recv(timeout=timeout)
        if msg is None:
            break
        frames.append(msg)
        timeout = 0.005
    return frames


def _decode_4byte_value(data: bytes) -> float:
    raw = struct.unpack('<i', bytes(data[1:5]))[0]
    return raw / 1000.0


class TestOmniDrive(unittest.TestCase):

    def test_apply_deadzone(self):
        self.assertEqual(apply_deadzone(0.0, 0.1), 0.0)
        self.assertEqual(apply_deadzone(0.09, 0.1), 0.0)
        self.assertEqual(apply_deadzone(-0.09, 0.1), 0.0)
        self.assertTrue(math.isclose(apply_deadzone(1.0, 0.1), 1.0, abs_tol=1e-6))
        self.assertTrue(math.isclose(apply_deadzone(-1.0, 0.1), -1.0, abs_tol=1e-6))
        self.assertTrue(math.isclose(apply_deadzone(0.55, 0.1), 0.5, abs_tol=1e-6))

    def test_field_to_robot_velocity(self):
        # yaw = 0°: 変換なし
        vx, vy = field_to_robot_velocity(1.0, 0.0, 0.0)
        self.assertTrue(math.isclose(vx, 1.0, abs_tol=1e-6))
        self.assertTrue(math.isclose(vy, 0.0, abs_tol=1e-6))

        # yaw = +90° (ロボットが左向き): フィールド前(+x)はロボットの右(-y)
        vx, vy = field_to_robot_velocity(1.0, 0.0, math.radians(90.0))
        self.assertTrue(math.isclose(vx, 0.0, abs_tol=1e-6))
        self.assertTrue(math.isclose(vy, -1.0, abs_tol=1e-6))

        # yaw = +90° (ロボットが左向き): フィールド左(+y)はロボットの前(+x)
        vx, vy = field_to_robot_velocity(0.0, 1.0, math.radians(90.0))
        self.assertTrue(math.isclose(vx, 1.0, abs_tol=1e-6))
        self.assertTrue(math.isclose(vy, 0.0, abs_tol=1e-6))

        # yaw = 180° (ロボットが後ろ向き): フィールド前(+x)はロボットの後(-x)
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

    def test_forward_kinematics_roundtrip_and_visualizer_state(self):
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

        state = VisualizerState(0.0625, 0.258, 1.0, [0x050, 0x051, 0x052, 0x053], 1, 0, 2)
        state.update_imu_yaw(math.radians(90.0), 10.0)
        state.update_wheel_rps(wheel_rps, 10.0)
        state.update_wheel_rps(wheel_rps, 10.05)
        snap = state.snapshot()
        self.assertEqual(snap['wheels']['ids'], ['0x050', '0x051', '0x052', '0x053'])
        self.assertTrue(math.isclose(snap['pose']['yaw_deg'], 90.0, abs_tol=0.1))
        self.assertTrue(math.isclose(snap['vel']['vx'], 0.6, abs_tol=1e-3))

    def test_field_teleop_and_omni_drive_can_frames(self):
        channel = 'test_omni_drive_can_v2'
        tx_bus = can.Bus(interface='virtual', channel=channel)
        rx_bus = can.Bus(interface='virtual', channel=channel)

        rclpy.init()
        teleop = None
        driver = None
        try:
            teleop = FieldTeleopNode()
            driver = OmniDriveNode(bus=tx_bus)
            init_frames = _drain_frames(rx_bus, timeout=0.05)

            # 初期化で回転方向(13), PID(9,10,11), 前送り(16,17), 速度モード(0->3), 初期速度0(2->0)が送られる
            for mid in (0x050, 0x051, 0x052, 0x053):
                addrs = [f.data[0] for f in init_frames if f.arbitration_id == mid]
                for addr in (13, 9, 10, 11, 16, 17, 0, 2):
                    self.assertIn(addr, addrs)
                self.assertLess(addrs.index(16), addrs.index(0))
                self.assertLess(addrs.index(17), addrs.index(0))
                self.assertLess(addrs.index(0), addrs.index(2))
                mode_frame = next(
                    f for f in init_frames if f.arbitration_id == mid and f.data[0] == 0
                )
                self.assertEqual(mode_frame.data[1], 3)

            # /cmd_vel 出力を横取りして検証する
            published_twists = []
            teleop.cmd_vel_pub.publish = published_twists.append

            # IMU でロボットが左に 90° 向いている状態にし、スティックを前(+x)へ倒す
            yaw_msg = Float64()
            yaw_msg.data = math.radians(90.0)
            teleop.yaw_callback(yaw_msg)

            joy = Joy()
            joy.axes = [0.0, 1.0, 0.0, 0.0]
            joy.buttons = [0, 0, 0, 0]
            teleop.joy_callback(joy)

            self.assertEqual(len(published_twists), 1)
            cmd = published_twists[0]
            self.assertIsInstance(cmd, Twist)
            self.assertTrue(math.isclose(cmd.linear.x, 0.0, abs_tol=1e-6))
            self.assertTrue(math.isclose(cmd.linear.y, -1.0, abs_tol=1e-6))
            self.assertTrue(math.isclose(cmd.angular.z, 0.0, abs_tol=1e-6))

            # その /cmd_vel をドライバへ渡し、ロボット右移動 (-y) の 4 輪速度フレームを検証
            driver.cmd_vel_callback(cmd)
            vel_frames = _drain_frames(rx_bus, timeout=0.05)

            latest_vel = {}
            for f in vel_frames:
                if f.data[0] == 2:
                    latest_vel[f.arbitration_id] = _decode_4byte_value(f.data)

            self.assertEqual(set(latest_vel.keys()), {0x050, 0x051, 0x052, 0x053})
            # ロボット右移動(-y): 前2輪(0x050, 0x053)が負、後2輪(0x051, 0x052)が正
            self.assertLess(latest_vel[0x050], 0.0)
            self.assertGreater(latest_vel[0x051], 0.0)
            self.assertGreater(latest_vel[0x052], 0.0)
            self.assertLess(latest_vel[0x053], 0.0)

            # 終了処理で全モーターに停止モード (addr=0, data=0) が送られること
            driver.shutdown_can()
            stop_frames = _drain_frames(rx_bus, timeout=0.05)
            stop_modes = {
                f.arbitration_id: f.data[1]
                for f in stop_frames
                if f.data[0] == 0
            }
            for mid in (0x050, 0x051, 0x052, 0x053):
                self.assertEqual(stop_modes[mid], 0)
        finally:
            if driver is not None:
                driver.shutdown_can()
                driver.destroy_node()
            if teleop is not None:
                teleop.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            rx_bus.shutdown()
            tx_bus.shutdown()


if __name__ == '__main__':
    unittest.main()
