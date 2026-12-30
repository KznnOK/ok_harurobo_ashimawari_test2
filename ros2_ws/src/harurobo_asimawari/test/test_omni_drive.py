"""OmniDriveNode の DriveState 状態遷移・仮想 CAN 送信・YAML 整合性テスト."""

import math
import os
import time
import unittest
import yaml

import can
from geometry_msgs.msg import Twist
from harurobo_asimawari.defaults import DEFAULT_MOTOR_IDS
from harurobo_asimawari.field_teleop_node import FieldTeleopNode
from harurobo_asimawari.omni_drive_node import DriveState, OmniDriveNode
import rclpy
from sensor_msgs.msg import Joy
from std_msgs.msg import Float64

from can_test_helpers import decode_4byte_value, drain_frames


class TestOmniDriveNode(unittest.TestCase):

    def test_init_stop_mode_drive_and_shutdown_can_frames(self):
        channel = 'test_omni_drive_can_v3'
        tx_bus = can.Bus(interface='virtual', channel=channel)
        rx_bus = can.Bus(interface='virtual', channel=channel)

        rclpy.init()
        teleop = None
        driver = None
        try:
            teleop = FieldTeleopNode()
            driver = OmniDriveNode(bus=tx_bus)
            self.assertEqual(driver.motor_ids, DEFAULT_MOTOR_IDS)
            self.assertEqual(driver.state, DriveState.IDLE_STOPPED)

            init_frames = drain_frames(rx_bus, timeout=0.05)

            # 初期化で回転方向(13), PID(9,10,11), 前送り(16,17), 停止モード(0->0)が送られる
            for mid in DEFAULT_MOTOR_IDS:
                addrs = [f.data[0] for f in init_frames if f.arbitration_id == mid]
                for addr in (13, 9, 10, 11, 16, 17, 0):
                    self.assertIn(addr, addrs)
                self.assertLess(addrs.index(16), addrs.index(0))
                self.assertLess(addrs.index(17), addrs.index(0))
                mode_frame = next(
                    f for f in init_frames if f.arbitration_id == mid and f.data[0] == 0
                )
                self.assertEqual(mode_frame.data[1], 0)

            # /cmd_vel 出力を横取りして検証する
            published_twists = []
            teleop.cmd_vel_pub.publish = published_twists.append

            # IMU でロボットが左に 90° 向いている状態にし、スティックを前(+x)へ倒す -> ロボット右(-y)
            yaw_msg = Float64()
            yaw_msg.data = math.radians(90.0)
            teleop.yaw_callback(yaw_msg)

            joy = Joy()
            joy.axes = [0.0, 1.0, 0.0, 0.0]
            joy.buttons = [0, 0, 0, 0]
            teleop.joy_callback(joy)

            self.assertEqual(len(published_twists), 1)
            cmd = published_twists[0]
            self.assertTrue(math.isclose(cmd.linear.x, 0.0, abs_tol=1e-6))
            self.assertTrue(math.isclose(cmd.linear.y, -1.0, abs_tol=1e-6))
            self.assertTrue(math.isclose(cmd.angular.z, 0.0, abs_tol=1e-6))

            # 非ゼロ /cmd_vel で IDLE_STOPPED -> DRIVING (enc_vel_mode=3) へ遷移
            driver.cmd_vel_callback(cmd)
            self.assertEqual(driver.state, DriveState.DRIVING)
            vel_frames = drain_frames(rx_bus, timeout=0.05)

            latest_vel = {}
            for f in vel_frames:
                if f.data[0] == 2:
                    latest_vel[f.arbitration_id] = decode_4byte_value(f.data)

            self.assertEqual(set(latest_vel.keys()), set(DEFAULT_MOTOR_IDS))
            # [FL=0x052, RL=0x050, RR=0x051, FR=0x053]: 右移動(-y) は FL/FR が負、RL/RR が正
            self.assertLess(latest_vel[0x052], 0.0)
            self.assertGreater(latest_vel[0x050], 0.0)
            self.assertGreater(latest_vel[0x051], 0.0)
            self.assertLess(latest_vel[0x053], 0.0)

            # 終了処理で CLOSED かつ全モーターへ stop_mode (0)
            driver.shutdown_can()
            self.assertEqual(driver.state, DriveState.CLOSED)
            stop_frames = drain_frames(rx_bus, timeout=0.05)
            stop_modes = {
                f.arbitration_id: f.data[1]
                for f in stop_frames
                if f.data[0] == 0
            }
            for mid in DEFAULT_MOTOR_IDS:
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

    def test_auto_idle_stop_and_resume_state_transitions(self):
        channel = 'test_omni_idle_stop_v2'
        tx_bus = can.Bus(interface='virtual', channel=channel)
        rx_bus = can.Bus(interface='virtual', channel=channel)
        rclpy.init()
        driver = None
        try:
            driver = OmniDriveNode(bus=tx_bus)
            driver.idle_stop_delay_sec = 0.05
            drain_frames(rx_bus, timeout=0.05)

            # 起動直後は IDLE_STOPPED
            self.assertEqual(driver.state, DriveState.IDLE_STOPPED)

            # まず動かして DRIVING にする
            move_cmd = Twist()
            move_cmd.linear.x = 0.5
            driver.cmd_vel_callback(move_cmd)
            self.assertEqual(driver.state, DriveState.DRIVING)
            drain_frames(rx_bus, timeout=0.03)

            # 0.0 指令のあと待機時間を超えると自動で全輪 stop_mode (0) -> IDLE_STOPPED
            zero_cmd = Twist()
            driver.cmd_vel_callback(zero_cmd)
            self.assertEqual(driver.state, DriveState.DRIVING)
            drain_frames(rx_bus, timeout=0.03)

            time.sleep(0.07)
            driver._check_idle_stop()
            self.assertEqual(driver.state, DriveState.IDLE_STOPPED)

            stop_frames = drain_frames(rx_bus, timeout=0.05)
            stop_modes = {
                f.arbitration_id: f.data[1]
                for f in stop_frames
                if f.data[0] == 0
            }
            for mid in DEFAULT_MOTOR_IDS:
                self.assertEqual(stop_modes[mid], 0)

            # 次の非ゼロ指令で自動で enc_vel_mode (3) に戻してから目標速度を送る
            driver.cmd_vel_callback(move_cmd)
            self.assertEqual(driver.state, DriveState.DRIVING)

            resume_frames = drain_frames(rx_bus, timeout=0.05)
            for mid in DEFAULT_MOTOR_IDS:
                mframes = [f for f in resume_frames if f.arbitration_id == mid]
                vel_mode_idx = next(
                    idx for idx, f in enumerate(mframes) if f.data[0] == 0 and f.data[1] == 3
                )
                vel_cmd_idx = next(
                    idx for idx, f in enumerate(mframes) if f.data[0] == 2
                )
                self.assertLess(vel_mode_idx, vel_cmd_idx)
        finally:
            if driver is not None:
                driver.shutdown_can()
                driver.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            rx_bus.shutdown()
            tx_bus.shutdown()

    def test_omni_drive_yaml_consistency(self):
        yaml_path = os.path.join(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
            'config',
            'omni_drive.yaml',
        )
        with open(yaml_path, encoding='utf-8') as f:
            cfg = yaml.safe_load(f)

        self.assertNotIn('wheel_diag_node', cfg)
        for section in ('omni_drive_node', 'web_visualizer_node'):
            self.assertEqual(cfg[section]['ros__parameters']['motor_ids'], DEFAULT_MOTOR_IDS)
        self.assertEqual(
            cfg['omni_drive_node']['ros__parameters']['wheel_vel_signs'],
            [1.0, 1.0, 1.0, 1.0],
        )
        self.assertEqual(cfg['field_teleop_node']['ros__parameters']['max_linear_accel_mps2'], 4.0)
        self.assertEqual(cfg['field_teleop_node']['ros__parameters']['max_linear_decel_mps2'], 0.0)


if __name__ == '__main__':
    unittest.main()
