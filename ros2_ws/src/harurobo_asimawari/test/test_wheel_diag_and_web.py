"""CanDiagWorker・VisualizerState・統合 WebVisualizerNode (/diag 切替) の単体テスト."""

import json
import math
import struct
import threading
import time
import unittest
import urllib.request

import can
from geometry_msgs.msg import Twist
from harurobo_asimawari.defaults import DEFAULT_MOTOR_IDS
from harurobo_asimawari.omni_drive_node import DriveState, OmniDriveNode
from harurobo_asimawari.omni_kinematics import OmniKinematics
from harurobo_asimawari.web_visualizer_node import VisualizerState, WebVisualizerNode
from harurobo_asimawari.wheel_diag_node import CanDiagWorker, WheelDiagState
import rclpy

from can_test_helpers import decode_4byte_value, drain_frames


class TestWheelDiagAndWeb(unittest.TestCase):

    def test_visualizer_state_snapshot(self):
        kin = OmniKinematics(
            wheel_angles_deg=[45.0, 135.0, 225.0, 315.0],
            wheel_radius_m=0.0625,
            robot_radius_m=0.258,
            gear_ratio=1.0,
            max_wheel_rps=10.0,
        )
        wheel_rps = kin.compute_wheel_rps(0.6, -0.4, 1.2)
        state = VisualizerState(0.0625, 0.258, 1.0, DEFAULT_MOTOR_IDS, 1, 0, 2)
        state.update_imu_yaw(math.radians(90.0), 10.0)
        state.update_wheel_rps(wheel_rps, 10.0)
        state.update_wheel_rps(wheel_rps, 10.05)
        snap = state.snapshot()
        self.assertEqual(snap['wheels']['ids'], ['0x052', '0x050', '0x051', '0x053'])
        self.assertTrue(math.isclose(snap['pose']['yaw_deg'], 90.0, abs_tol=0.1))
        self.assertTrue(math.isclose(snap['vel']['vx'], 0.6, abs_tol=1e-3))

    def test_can_diag_worker_pwm_vel_zero_to_stop_and_poll(self):
        motor_ids = list(DEFAULT_MOTOR_IDS)
        state = WheelDiagState(
            motor_ids=motor_ids,
            motor_rot_dirs=[0, 0, 0, 0],
            vel_pid_p=[40.711] * 4,
            vel_pid_i=[4138.3] * 4,
            vel_pid_d=[0.0] * 4,
            ff_vel_gain=[0.0] * 4,
            ff_acc_gain=[0.0] * 4,
        )

        channel = 'test_wheel_diag_4wheel_v2'
        worker_bus = can.Bus(interface='virtual', channel=channel)
        sim_bus = can.Bus(interface='virtual', channel=channel)

        sim_pos = {0x052: 10.0, 0x050: 20.0, 0x051: 30.0, 0x053: 40.0}
        sim_vel = {0x052: 1.00, 0x050: 0.95, 0x051: 0.80, 0x053: 1.02}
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
                        sim_bus.send(
                            can.Message(
                                arbitration_id=msg.arbitration_id + 4,
                                data=struct.pack('<i', raw),
                                is_extended_id=False,
                            )
                        )
                    elif addr == 5:
                        raw = int(round(sim_vel[msg.arbitration_id] * 1000))
                        sim_bus.send(
                            can.Message(
                                arbitration_id=msg.arbitration_id + 4,
                                data=struct.pack('<i', raw),
                                is_extended_id=False,
                            )
                        )

        sim_thread = threading.Thread(target=sim_loop, daemon=True)
        sim_thread.start()

        try:
            worker = CanDiagWorker(worker_bus, state)

            # 1. PWM 直出し: 0.0 を送ってから PWM モード (4) に入り、その後 300.0 を送る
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
                    if f.data[0] == 3 and math.isclose(decode_4byte_value(f.data), 0.0, abs_tol=1e-3)
                )
                target_pwm_idx = next(
                    idx
                    for idx, f in enumerate(mframes)
                    if f.data[0] == 3 and math.isclose(decode_4byte_value(f.data), 300.0, abs_tol=1e-3)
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

            # 3. 3輪のみ有効にして速度制御へ切替 (無効輪 0x051 は 0.0 rps)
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
                    latest_vel_cmd[f.arbitration_id] = decode_4byte_value(f.data)

            for mid in motor_ids:
                self.assertEqual(vel_modes[mid], 3)
            self.assertTrue(math.isclose(latest_vel_cmd[0x052], 1.5, abs_tol=1e-3))
            self.assertTrue(math.isclose(latest_vel_cmd[0x050], 1.5, abs_tol=1e-3))
            self.assertTrue(math.isclose(latest_vel_cmd[0x051], 0.0, abs_tol=1e-3))
            self.assertTrue(math.isclose(latest_vel_cmd[0x053], 1.5, abs_tol=1e-3))

            # 4. 速度 0.0 指定時は velocity_mode(0.0) に居座らず stop_mode (0) へ落ちる
            captured.clear()
            worker._apply_vel_mode(0.0)
            time.sleep(0.05)
            self.assertEqual(state.mode, 'stop')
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

    def test_unified_web_visualizer_and_omni_drive_diag_switch(self):
        channel = 'test_unified_diag_switch_v2'
        tx_bus = can.Bus(interface='virtual', channel=channel)
        rx_bus = can.Bus(interface='virtual', channel=channel)
        rclpy.init()
        driver = None
        web = None
        try:
            driver = OmniDriveNode(bus=tx_bus)
            drain_frames(rx_bus, timeout=0.05)

            web = WebVisualizerNode(start_http_server=True, http_port=0)
            published_cmds = []
            web.diag_cmd_pub.publish = published_cmds.append
            port = web._server.server_port

            html_main = urllib.request.urlopen(f'http://127.0.0.1:{port}/', timeout=2.0).read().decode('utf-8')
            self.assertIn('href="/diag"', html_main)
            html_diag = urllib.request.urlopen(f'http://127.0.0.1:{port}/diag', timeout=2.0).read().decode('utf-8')
            self.assertIn('4輪同時比較 診断ツール', html_diag)
            self.assertIn('href="/"', html_diag)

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
            self.assertEqual(driver.state, DriveState.DIAG)
            time.sleep(0.08)

            # 診断モード中は /cmd_vel を無視する
            drain_frames(rx_bus, timeout=0.03)
            cmd = Twist()
            cmd.linear.x = 1.0
            driver.cmd_vel_callback(cmd)
            self.assertEqual(driver._last_wheel_rps, [0.0, 0.0, 0.0, 0.0])

            # POST /api/diag/exit -> 診断終了し、IDLE_STOPPED (stop_mode) 待機へ復帰
            req_exit = urllib.request.Request(
                f'http://127.0.0.1:{port}/api/diag/exit',
                data=b'{}',
                headers={'Content-Type': 'application/json'},
                method='POST',
            )
            res_exit = json.loads(urllib.request.urlopen(req_exit, timeout=2.0).read().decode('utf-8'))
            self.assertTrue(res_exit['ok'])

            driver.diag_cmd_callback(published_cmds[-1])
            self.assertEqual(driver.state, DriveState.IDLE_STOPPED)
            drain_frames(rx_bus, timeout=0.05)

            # 非ゼロ /cmd_vel で DRIVING へ復帰し車輪速度が計算される
            driver.cmd_vel_callback(cmd)
            self.assertEqual(driver.state, DriveState.DRIVING)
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


if __name__ == '__main__':
    unittest.main()
