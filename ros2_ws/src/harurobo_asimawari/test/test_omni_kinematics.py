import json
import math
import os
import struct
import threading
import time
import unittest
import urllib.request
import yaml

import can
from geometry_msgs.msg import Twist
from harurobo_asimawari.field_teleop_node import FieldTeleopNode
from harurobo_asimawari.heading_controller import HeadingController, wrap_rad
from harurobo_asimawari.imu_serial_node import parse_imu_csv_line
from harurobo_asimawari.omni_drive_node import OmniDriveNode
from harurobo_asimawari.omni_kinematics import (
    apply_deadzone,
    field_to_robot_velocity,
    forward_kinematics_x_omni_rps,
    limit_linear_velocity,
    OmniKinematics,
)
from harurobo_asimawari.web_visualizer_node import VisualizerState, WebVisualizerNode
from harurobo_asimawari.wheel_diag_node import CanDiagWorker, WheelDiagNode, WheelDiagState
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

    def test_heading_controller_hold_and_turn_90(self):
        ctrl = HeadingController(
            kp_yaw=3.0,
            kd_yaw=0.0,
            max_yaw_rate_radps=1.5,
            deadband_deg=1.5,
            turn_90_tolerance_deg=2.0,
            heading_hold_enabled=True,
        )

        # 初回同期: 0° なら出力 0
        self.assertEqual(ctrl.compute_omega(0.0, 0.0, 0.02, is_translating=False), 0.0)

        # 静止中 (is_translating=False) に IMU が 20° 動いても勝手に旋回せず 0.0、目標角も追従
        self.assertEqual(ctrl.compute_omega(0.0, math.radians(20.0), 0.02, is_translating=False), 0.0)
        self.assertTrue(math.isclose(ctrl.target_yaw_rad, math.radians(20.0), abs_tol=1e-6))

        # 並進開始後は目標角をロック: 0° に戻してからテスト
        self.assertEqual(ctrl.compute_omega(0.0, 0.0, 0.02, is_translating=False), 0.0)

        # 不感帯以内 (1.0°) なら 0、外乱で -10° ズレたら正の補正角速度 (並進中のみ)
        self.assertEqual(ctrl.compute_omega(0.0, math.radians(1.0), 0.02, is_translating=True), 0.0)
        omega_corr = ctrl.compute_omega(0.0, math.radians(-10.0), 0.02, is_translating=True)
        self.assertGreater(omega_corr, 0.0)
        self.assertLessEqual(omega_corr, 1.5)

        # 十字キー左 (+90°): 静止中でも反時計回り (+omega) に回り、90° 到達で完了
        self.assertTrue(ctrl.command_turn_90(+1, math.radians(0.0)))
        self.assertTrue(ctrl.is_turning_90)
        omega_turn = ctrl.compute_omega(0.0, math.radians(10.0), 0.02, is_translating=False)
        self.assertGreater(omega_turn, 0.0)
        self.assertEqual(ctrl.compute_omega(0.0, math.radians(89.0), 0.02, is_translating=False), 0.0)
        self.assertFalse(ctrl.is_turning_90)

        # 360° 境界またぎ (+170° から +90° -> -100° へ最短経路で +omega)
        self.assertTrue(ctrl.command_turn_90(+1, math.radians(170.0)))
        self.assertTrue(math.isclose(ctrl.target_yaw_rad, math.radians(-100.0), abs_tol=1e-6))
        self.assertGreater(ctrl.compute_omega(0.0, math.radians(170.0), 0.02), 0.0)

        # 手動旋回入力で 90° 旋回が即キャンセルされる
        omega_manual = ctrl.compute_omega(-0.8, math.radians(175.0), 0.02)
        self.assertEqual(omega_manual, -0.8)
        self.assertFalse(ctrl.is_turning_90)
        self.assertTrue(math.isclose(ctrl.target_yaw_rad, math.radians(175.0), abs_tol=1e-6))

        # 連打 (+90° × 2 = 180°) と IMU ゼロリセット同期
        self.assertTrue(ctrl.command_turn_90(+1, math.radians(0.0)))
        self.assertTrue(ctrl.command_turn_90(+1, math.radians(5.0)))
        self.assertTrue(math.isclose(abs(wrap_rad(ctrl.target_yaw_rad)), math.pi, abs_tol=1e-6))
        ctrl.reset_for_imu_zero()
        self.assertFalse(ctrl.is_turning_90)
        self.assertEqual(ctrl.target_yaw_rad, 0.0)

    def test_field_teleop_slow_mode_and_dpad_turn90(self):
        rclpy.init()
        teleop = None
        try:
            teleop = FieldTeleopNode()
            published = []
            teleop.cmd_vel_pub.publish = published.append

            yaw_msg = Float64()
            yaw_msg.data = 0.0
            teleop.yaw_callback(yaw_msg)

            # 通常前進: vx = 1.0
            joy_normal = Joy()
            joy_normal.axes = [0.0, 1.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0]
            joy_normal.buttons = [0] * 14
            teleop.joy_callback(joy_normal)
            self.assertTrue(math.isclose(published[-1].linear.x, 1.0, abs_tol=1e-6))
            self.assertFalse(teleop.slow_mode_active)

            # R1 (buttons[5]=1) 押下中: 低速 0.3 倍
            joy_slow = Joy()
            joy_slow.axes = [0.0, 1.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0]
            joy_slow.buttons = [0] * 14
            joy_slow.buttons[5] = 1
            teleop.joy_callback(joy_slow)
            self.assertTrue(teleop.slow_mode_active)
            self.assertTrue(math.isclose(published[-1].linear.x, 0.3, abs_tol=1e-6))

            # 十字キー左 (axes[6]=+1.0) で反時計 +90° 旋回開始 -> 正の angular.z
            joy_dpad_left = Joy()
            joy_dpad_left.axes = [0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 1.0, 0.0]
            joy_dpad_left.buttons = [0] * 14
            teleop.joy_callback(joy_dpad_left)
            self.assertTrue(teleop.heading_ctrl.is_turning_90)
            self.assertTrue(
                math.isclose(teleop.heading_ctrl.target_yaw_rad, math.radians(90.0), abs_tol=1e-6)
            )
            self.assertGreater(published[-1].angular.z, 0.0)

            # 押しっぱなしでは再発火しない (目標角が 90° のまま)
            teleop.joy_callback(joy_dpad_left)
            self.assertTrue(
                math.isclose(teleop.heading_ctrl.target_yaw_rad, math.radians(90.0), abs_tol=1e-6)
            )

            # 離してから十字キー右 (axes[6]=-1.0) で時計 -90° (90° -> 0°)
            joy_neutral = Joy()
            joy_neutral.axes = [0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0]
            joy_neutral.buttons = [0] * 14
            teleop.joy_callback(joy_neutral)

            joy_dpad_right = Joy()
            joy_dpad_right.axes = [0.0, 0.0, 0.0, 1.0, 1.0, 0.0, -1.0, 0.0]
            joy_dpad_right.buttons = [0] * 14
            teleop.joy_callback(joy_dpad_right)
            self.assertTrue(
                math.isclose(teleop.heading_ctrl.target_yaw_rad, 0.0, abs_tol=1e-6)
            )

            # cardinal_only=True のときは斜め入力が大きい方の1軸(前後または左右)のみになる
            teleop.cardinal_only = True
            joy_diag_x = Joy()
            joy_diag_x.axes = [0.4, 0.8, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0]
            joy_diag_x.buttons = [0] * 14
            teleop.joy_callback(joy_diag_x)
            self.assertGreater(published[-1].linear.x, 0.5)
            self.assertEqual(published[-1].linear.y, 0.0)

            joy_diag_y = Joy()
            joy_diag_y.axes = [-0.9, 0.3, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0]
            joy_diag_y.buttons = [0] * 14
            teleop.joy_callback(joy_diag_y)
            self.assertEqual(published[-1].linear.x, 0.0)
            self.assertLess(published[-1].linear.y, -0.5)
        finally:
            if teleop is not None:
                teleop.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()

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

    def test_wheel_diag_state_and_worker_4wheel_pwm_and_vel(self):
        motor_ids = [0x050, 0x051, 0x052, 0x053]
        state = WheelDiagState(
            motor_ids=motor_ids,
            motor_rot_dirs=[0, 0, 0, 0],
            vel_pid_p=[40.711] * 4,
            vel_pid_i=[4138.3] * 4,
            vel_pid_d=[0.0] * 4,
            ff_vel_gain=[0.0] * 4,
            ff_acc_gain=[0.0] * 4,
        )

        channel = 'test_wheel_diag_4wheel_v1'
        worker_bus = can.Bus(interface='virtual', channel=channel)
        sim_bus = can.Bus(interface='virtual', channel=channel)

        sim_pos = {0x050: 10.0, 0x051: 20.0, 0x052: 30.0, 0x053: 40.0}
        sim_vel = {0x050: 1.00, 0x051: 0.95, 0x052: 0.80, 0x053: 1.02}
        captured = []
        stop_event = threading.Event()

        def sim_loop():
            while not stop_event.is_set():
                msg = sim_bus.recv(timeout=0.01)
                if msg is None:
                    continue
                captured.append(msg)
                if msg.arbitration_id in sim_pos and len(msg.data) == 1:
                    addr = msg.data[0]
                    if addr == 4:
                        raw = int(round(sim_pos[msg.arbitration_id] * 1000))
                        payload = struct.pack('<i', raw)
                        sim_bus.send(
                            can.Message(
                                arbitration_id=msg.arbitration_id + 4,
                                data=payload,
                                is_extended_id=False,
                            )
                        )
                    elif addr == 5:
                        raw = int(round(sim_vel[msg.arbitration_id] * 1000))
                        payload = struct.pack('<i', raw)
                        sim_bus.send(
                            can.Message(
                                arbitration_id=msg.arbitration_id + 4,
                                data=payload,
                                is_extended_id=False,
                            )
                        )

        sim_thread = threading.Thread(target=sim_loop, daemon=True)
        sim_thread.start()

        try:
            worker = CanDiagWorker(worker_bus, state)

            # 1. PWM 直出し: 0.0 を送ってから PWM モード (addr=0, data=4) に入り、その後 300.0 を送ること
            worker._apply_pwm_mode(300.0)
            time.sleep(0.05)

            for mid in motor_ids:
                mframes = [f for f in captured if f.arbitration_id == mid]
                pwm_mode_idx = next(
                    idx for idx, f in enumerate(mframes) if f.data[0] == 0 and f.data[1] == 4
                )
                zero_pwm_idx = next(
                    idx
                    for idx, f in enumerate(mframes)
                    if f.data[0] == 3 and math.isclose(_decode_4byte_value(f.data), 0.0, abs_tol=1e-3)
                )
                target_pwm_idx = next(
                    idx
                    for idx, f in enumerate(mframes)
                    if f.data[0] == 3 and math.isclose(_decode_4byte_value(f.data), 300.0, abs_tol=1e-3)
                )
                self.assertLess(zero_pwm_idx, pwm_mode_idx)
                self.assertLess(pwm_mode_idx, target_pwm_idx)

            # 2. 4 輪同時エンコーダー読み出しと 4 輪差 (spread_rps) の集計
            worker.poll_once()
            snap = state.snapshot()
            self.assertEqual(snap['mode'], 'pwm')
            self.assertEqual(snap['pos_deg'], [10.0, 20.0, 30.0, 40.0])
            self.assertEqual(snap['vel_rps'], [1.0, 0.95, 0.8, 1.02])
            self.assertEqual(snap['rx_ok'], [1, 1, 1, 1])
            self.assertEqual(snap['rx_miss'], [0, 0, 0, 0])
            self.assertTrue(math.isclose(snap['spread_rps'], 0.22, abs_tol=1e-3))

            # 3. 3輪のみ有効にして速度制御へ切替 (無効輪 0x052 は 0.0 rps)
            captured.clear()
            with state.lock:
                state.enabled = [True, True, False, True]
            worker._apply_vel_mode(1.5)
            time.sleep(0.05)

            latest_vel_cmd = {}
            vel_modes = {}
            for f in captured:
                if f.data[0] == 0:
                    vel_modes[f.arbitration_id] = f.data[1]
                elif f.data[0] == 2:
                    latest_vel_cmd[f.arbitration_id] = _decode_4byte_value(f.data)

            for mid in motor_ids:
                self.assertEqual(vel_modes[mid], 3)
            self.assertTrue(math.isclose(latest_vel_cmd[0x050], 1.5, abs_tol=1e-3))
            self.assertTrue(math.isclose(latest_vel_cmd[0x051], 1.5, abs_tol=1e-3))
            self.assertTrue(math.isclose(latest_vel_cmd[0x052], 0.0, abs_tol=1e-3))
            self.assertTrue(math.isclose(latest_vel_cmd[0x053], 1.5, abs_tol=1e-3))

            # 4. 履歴クリアと全輪停止
            state.clear_history()
            self.assertEqual(len(state.snapshot()['history']), 0)
            captured.clear()
            worker._apply_stop()
            time.sleep(0.05)
            stop_modes = {
                f.arbitration_id: f.data[1]
                for f in captured
                if f.data[0] == 0
            }
            for mid in motor_ids:
                self.assertEqual(stop_modes[mid], 0)
        finally:
            stop_event.set()
            sim_thread.join(timeout=1.0)
            worker_bus.shutdown()
            sim_bus.shutdown()

    def test_wheel_diag_node_http_endpoints(self):
        bus = can.Bus(interface='virtual', channel='test_wheel_diag_http_v1')
        rclpy.init()
        node = None
        try:
            node = WheelDiagNode(
                bus=bus,
                start_http_server=True,
                start_worker=False,
                http_port=0,
            )
            port = node._server.server_port
            html = urllib.request.urlopen(f'http://127.0.0.1:{port}/', timeout=2.0).read().decode('utf-8')
            self.assertIn('4輪同時比較 診断ツール', html)

            api_body = urllib.request.urlopen(f'http://127.0.0.1:{port}/api/diag', timeout=2.0).read().decode('utf-8')
            data = json.loads(api_body)
            self.assertEqual(data['mode'], 'stop')
            self.assertEqual(data['motor_ids'], ['0x050', '0x051', '0x052', '0x053'])

            req = urllib.request.Request(
                f'http://127.0.0.1:{port}/api/pwm',
                data=json.dumps({'value': 250}).encode('utf-8'),
                headers={'Content-Type': 'application/json'},
                method='POST',
            )
            post_res = json.loads(urllib.request.urlopen(req, timeout=2.0).read().decode('utf-8'))
            self.assertTrue(post_res['ok'])
            action, payload = node.worker.cmd_queue.get_nowait()
            self.assertEqual(action, 'pwm')
            self.assertEqual(payload['value'], 250)
        finally:
            if node is not None:
                node.shutdown_all()
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            bus.shutdown()

    def test_unified_web_visualizer_and_omni_drive_diag_switch(self):
        channel = 'test_unified_diag_switch_v1'
        tx_bus = can.Bus(interface='virtual', channel=channel)
        rx_bus = can.Bus(interface='virtual', channel=channel)
        rclpy.init()
        driver = None
        web = None
        try:
            driver = OmniDriveNode(bus=tx_bus)
            _drain_frames(rx_bus, timeout=0.05)

            web = WebVisualizerNode(start_http_server=True, http_port=0)
            published_cmds = []
            web.diag_cmd_pub.publish = published_cmds.append
            port = web._server.server_port

            # 1. "/" は 2D ビジュアライザで /diag リンクを含み、"/diag" は 4輪診断ツールを返す
            html_main = urllib.request.urlopen(f'http://127.0.0.1:{port}/', timeout=2.0).read().decode('utf-8')
            self.assertIn('href="/diag"', html_main)
            html_diag = urllib.request.urlopen(f'http://127.0.0.1:{port}/diag', timeout=2.0).read().decode('utf-8')
            self.assertIn('4輪同時比較 診断ツール', html_diag)
            self.assertIn('href="/"', html_diag)

            # 2. POST /api/pwm -> /diag/cmd が発行され、driver に渡すと自動で診断モードへ入る
            req = urllib.request.Request(
                f'http://127.0.0.1:{port}/api/pwm',
                data=json.dumps({'value': 200}).encode('utf-8'),
                headers={'Content-Type': 'application/json'},
                method='POST',
            )
            res = json.loads(urllib.request.urlopen(req, timeout=2.0).read().decode('utf-8'))
            self.assertTrue(res['ok'])
            self.assertEqual(len(published_cmds), 1)

            driver.diag_cmd_callback(published_cmds[-1])
            self.assertTrue(driver._diag_active)
            time.sleep(0.08)

            # 診断モード中は /cmd_vel を無視する
            _drain_frames(rx_bus, timeout=0.03)
            cmd = Twist()
            cmd.linear.x = 1.0
            driver.cmd_vel_callback(cmd)
            self.assertEqual(driver._last_wheel_rps, [0.0, 0.0, 0.0, 0.0])

            # 3. POST /api/diag/exit -> 診断終了し、速度制御モードへ復帰して /cmd_vel が再び効く
            req_exit = urllib.request.Request(
                f'http://127.0.0.1:{port}/api/diag/exit',
                data=b'{}',
                headers={'Content-Type': 'application/json'},
                method='POST',
            )
            res_exit = json.loads(urllib.request.urlopen(req_exit, timeout=2.0).read().decode('utf-8'))
            self.assertTrue(res_exit['ok'])

            driver.diag_cmd_callback(published_cmds[-1])
            self.assertFalse(driver._diag_active)
            _drain_frames(rx_bus, timeout=0.05)

            driver.cmd_vel_callback(cmd)
            self.assertGreater(max(abs(v) for v in driver._last_wheel_rps), 0.5)
        finally:
            if web is not None:
                web.shutdown_http()
                web.destroy_node()
            if driver is not None:
                driver.shutdown_can()
                driver.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            rx_bus.shutdown()
            tx_bus.shutdown()

    def test_omni_drive_yaml_motor_ids_consistency(self):
        yaml_path = os.path.join(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
            'config',
            'omni_drive.yaml',
        )
        with open(yaml_path, encoding='utf-8') as f:
            cfg = yaml.safe_load(f)

        expected = [0x052, 0x050, 0x051, 0x053]
        for section in ('omni_drive_node', 'web_visualizer_node', 'wheel_diag_node'):
            self.assertEqual(cfg[section]['ros__parameters']['motor_ids'], expected)
        self.assertEqual(
            cfg['omni_drive_node']['ros__parameters']['wheel_vel_signs'],
            [1.0, 1.0, 1.0, 1.0],
        )
        self.assertEqual(cfg['field_teleop_node']['ros__parameters']['max_linear_accel_mps2'], 4.0)
        self.assertEqual(cfg['field_teleop_node']['ros__parameters']['max_linear_decel_mps2'], 3.5)

    def test_limit_linear_velocity_accel_and_decel(self):
        # 加速制限: 4.0 m/s^2 * 0.02s = 0.08 m/s ずつ増加
        vx, vy = limit_linear_velocity(0.0, 0.0, 1.0, 0.0, 0.02, 4.0, 3.5)
        self.assertTrue(math.isclose(vx, 0.08, abs_tol=1e-6))
        self.assertEqual(vy, 0.0)

        # 減速制限: 3.5 m/s^2 * 0.02s = 0.07 m/s ずつ減少 (急停止の衝撃緩和)
        vx, vy = limit_linear_velocity(1.0, 0.0, 0.0, 0.0, 0.02, 4.0, 3.5)
        self.assertTrue(math.isclose(vx, 0.93, abs_tol=1e-6))
        self.assertEqual(vy, 0.0)

        # 残りが 1 ステップ未満ならピッタリ目標へ到達
        vx, vy = limit_linear_velocity(0.05, 0.0, 0.0, 0.0, 0.02, 4.0, 3.5)
        self.assertEqual((vx, vy), (0.0, 0.0))

        # 0.0 指定で無効化
        vx, vy = limit_linear_velocity(1.0, 0.0, 0.0, 0.0, 0.02, 0.0, 0.0)
        self.assertEqual((vx, vy), (0.0, 0.0))

    def test_omni_drive_auto_idle_stop_and_resume(self):
        channel = 'test_omni_idle_stop_v1'
        tx_bus = can.Bus(interface='virtual', channel=channel)
        rx_bus = can.Bus(interface='virtual', channel=channel)
        rclpy.init()
        driver = None
        try:
            driver = OmniDriveNode(bus=tx_bus)
            driver.idle_stop_delay_sec = 0.05
            _drain_frames(rx_bus, timeout=0.05)

            # 0.0 指令のあと待機時間を超えると自動で全輪 stop_mode (addr=0, data=0) に入る
            zero_cmd = Twist()
            driver.cmd_vel_callback(zero_cmd)
            _drain_frames(rx_bus, timeout=0.03)
            time.sleep(0.07)
            driver._publish_wheel_rps()
            self.assertTrue(driver._is_idle_stopped)

            stop_frames = _drain_frames(rx_bus, timeout=0.05)
            stop_modes = {
                f.arbitration_id: f.data[1]
                for f in stop_frames
                if f.data[0] == 0
            }
            for mid in (0x050, 0x051, 0x052, 0x053):
                self.assertEqual(stop_modes[mid], 0)

            # 次の非ゼロ指令で自動で enc_vel_mode (addr=0, data=3) に戻してから目標速度を送る
            move_cmd = Twist()
            move_cmd.linear.x = 0.5
            driver.cmd_vel_callback(move_cmd)
            self.assertFalse(driver._is_idle_stopped)

            resume_frames = _drain_frames(rx_bus, timeout=0.05)
            for mid in (0x050, 0x051, 0x052, 0x053):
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


if __name__ == '__main__':
    unittest.main()
