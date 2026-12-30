"""ROS 2 トピック (/wheel_rps, /imu/*, /joy, /cmd_vel) をブラウザで 2D 可視化・操作するノード."""

import collections
import csv
from datetime import datetime
import http.server
import json
import math
import os
import re
import socketserver
import threading
import time
from typing import Dict, List, Optional

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from harurobo_asimawari.omni_kinematics import forward_kinematics_x_omni_rps
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, Empty, Float64, Float64MultiArray, Int32, String


def _wrap_rad(rad: float) -> float:
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


class VisualizerState:
    """ROS 2 から受信した最新状態と 2D 推定姿勢・軌跡をスレッドセーフに保持する."""

    def __init__(
        self,
        wheel_radius_m: float,
        robot_radius_m: float,
        gear_ratio: float,
        motor_ids: List[int],
        axis_x: int,
        axis_y: int,
        axis_omega: int,
    ) -> None:
        self.lock = threading.Lock()
        self.wheel_radius_m = float(wheel_radius_m)
        self.robot_radius_m = float(robot_radius_m)
        self.gear_ratio = float(gear_ratio)
        self.motor_ids = list(motor_ids)
        self.axis_x = int(axis_x)
        self.axis_y = int(axis_y)
        self.axis_omega = int(axis_omega)

        self.field_centric = True
        self.heading_hold = True
        self.cardinal_only = False
        self.slow_mode = False
        self.turning_90 = False
        self.target_yaw_deg = 0.0
        self.imu_sign = 1.0
        self.diag_active = False
        self.diag_snapshot: Optional[Dict] = None
        self.last_diag_time: Optional[float] = None

        self.log_active = False
        self.log_file_path = ''
        self.log_rows = 0
        self.log_elapsed_sec = 0.0
        self.last_log_file_path = ''

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self.slip = 0.0
        self.wheel_rps = [0.0, 0.0, 0.0, 0.0]

        self.cmd_vx = 0.0
        self.cmd_vy = 0.0
        self.cmd_wz = 0.0

        self.last_wheel_time: Optional[float] = None
        self.wheel_timestamps: collections.deque = collections.deque(maxlen=60)
        self.wheel_dt_ms = 0.0
        self.wheel_rx_count = 0

        self.imu_yaw_rad = 0.0
        self.imu_status = 0
        self.last_imu_time: Optional[float] = None
        self.imu_timestamps: collections.deque = collections.deque(maxlen=60)
        self.imu_rx_count = 0
        self.recent_imu_lines: collections.deque = collections.deque(maxlen=2)

        self.last_joy_time: Optional[float] = None
        self.joy_x = 0.0
        self.joy_y = 0.0
        self.joy_omega = 0.0

        self.trail: collections.deque = collections.deque(maxlen=500)
        self.trail.append([0.0, 0.0])

    def reset_pose(self) -> None:
        with self.lock:
            self.x = 0.0
            self.y = 0.0
            if not self._is_imu_fresh_locked(time.monotonic()):
                self.yaw = 0.0
            self.trail.clear()
            self.trail.append([0.0, 0.0])

    def _is_imu_fresh_locked(self, now: float) -> bool:
        return self.last_imu_time is not None and (now - self.last_imu_time) < 0.5

    def update_wheel_rps(self, rps: List[float], now: float) -> None:
        if len(rps) != 4:
            return
        with self.lock:
            dt = 0.0
            if self.last_wheel_time is not None:
                dt = now - self.last_wheel_time
                self.wheel_dt_ms = dt * 1000.0
            self.last_wheel_time = now
            self.wheel_timestamps.append(now)
            self.wheel_rx_count += 1
            self.wheel_rps = [float(v) for v in rps]

            vx, vy, wz, slip = forward_kinematics_x_omni_rps(
                self.wheel_rps,
                self.wheel_radius_m,
                self.robot_radius_m,
                self.gear_ratio,
            )
            self.vx, self.vy, self.wz, self.slip = vx, vy, wz, slip

            if 0.0 < dt <= 0.15:
                if not self._is_imu_fresh_locked(now):
                    self.yaw = _wrap_rad(self.yaw + wz * dt)
                cos_y = math.cos(self.yaw)
                sin_y = math.sin(self.yaw)
                self.x += (vx * cos_y - vy * sin_y) * dt
                self.y += (vx * sin_y + vy * cos_y) * dt

                if (
                    not self.trail
                    or math.hypot(self.x - self.trail[-1][0], self.y - self.trail[-1][1]) > 0.015
                ):
                    self.trail.append([round(self.x, 4), round(self.y, 4)])

    def update_imu_yaw(self, yaw_rad: float, now: float) -> None:
        with self.lock:
            wrapped = _wrap_rad(float(yaw_rad))
            self.imu_yaw_rad = wrapped
            self.yaw = wrapped
            self.last_imu_time = now
            self.imu_timestamps.append(now)
            self.imu_rx_count += 1

    def update_imu_status(self, status: int) -> None:
        with self.lock:
            self.imu_status = int(status)

    def record_imu_line(self, line: str) -> None:
        with self.lock:
            self.recent_imu_lines.append(line.strip())

    def update_cmd_vel(self, vx: float, vy: float, wz: float) -> None:
        with self.lock:
            self.cmd_vx = float(vx)
            self.cmd_vy = float(vy)
            self.cmd_wz = float(wz)

    def update_joy(self, axes: List[float], now: float) -> None:
        with self.lock:
            self.last_joy_time = now
            self.joy_x = float(axes[self.axis_x]) if 0 <= self.axis_x < len(axes) else 0.0
            self.joy_y = float(axes[self.axis_y]) if 0 <= self.axis_y < len(axes) else 0.0
            self.joy_omega = (
                float(axes[self.axis_omega]) if 0 <= self.axis_omega < len(axes) else 0.0
            )

    def set_field_centric(self, enabled: bool) -> None:
        with self.lock:
            self.field_centric = bool(enabled)

    def set_heading_hold(self, enabled: bool) -> None:
        with self.lock:
            self.heading_hold = bool(enabled)

    def set_cardinal_only(self, enabled: bool) -> None:
        with self.lock:
            self.cardinal_only = bool(enabled)

    def set_log_status(
        self,
        active: bool,
        file_path: str,
        rows: int,
        elapsed_sec: float,
    ) -> None:
        with self.lock:
            self.log_active = bool(active)
            self.log_file_path = str(file_path)
            self.log_rows = int(rows)
            self.log_elapsed_sec = float(elapsed_sec)
            if file_path:
                self.last_log_file_path = str(file_path)

    def log_row_values(self, elapsed_sec: float) -> List:
        with self.lock:
            imu_yaw_deg = math.degrees(self.imu_yaw_rad)
            yaw_err_deg = math.degrees(
                _wrap_rad(math.radians(self.target_yaw_deg) - self.imu_yaw_rad)
            )
            return [
                f'{elapsed_sec:.4f}',
                f'{self.joy_x:.4f}',
                f'{self.joy_y:.4f}',
                f'{self.joy_omega:.4f}',
                1 if self.cardinal_only else 0,
                1 if self.field_centric else 0,
                1 if self.heading_hold else 0,
                1 if self.slow_mode else 0,
                1 if self.turning_90 else 0,
                f'{imu_yaw_deg:.3f}',
                self.imu_status,
                f'{self.target_yaw_deg:.3f}',
                f'{yaw_err_deg:.3f}',
                f'{self.cmd_vx:.4f}',
                f'{self.cmd_vy:.4f}',
                f'{self.cmd_wz:.4f}',
                f'{self.wheel_rps[0]:.4f}',
                f'{self.wheel_rps[1]:.4f}',
                f'{self.wheel_rps[2]:.4f}',
                f'{self.wheel_rps[3]:.4f}',
                f'{self.vx:.4f}',
                f'{self.vy:.4f}',
                f'{self.wz:.4f}',
                f'{self.slip:.4f}',
            ]

    def set_slow_mode(self, active: bool) -> None:
        with self.lock:
            self.slow_mode = bool(active)

    def set_turning_90(self, active: bool) -> None:
        with self.lock:
            self.turning_90 = bool(active)

    def set_target_yaw_deg(self, deg: float) -> None:
        with self.lock:
            self.target_yaw_deg = float(deg)

    def set_imu_sign(self, sign: float) -> None:
        with self.lock:
            self.imu_sign = -1.0 if sign < 0.0 else 1.0

    def set_diag_active(self, active: bool) -> None:
        with self.lock:
            self.diag_active = bool(active)

    def update_diag_state(self, payload: Dict, now: float) -> None:
        with self.lock:
            self.diag_snapshot = dict(payload)
            self.last_diag_time = now
            if 'diag_active' in payload:
                self.diag_active = bool(payload['diag_active'])

    def diag_state_snapshot(self) -> Dict:
        now = time.monotonic()
        with self.lock:
            fresh = (
                self.diag_snapshot is not None
                and self.last_diag_time is not None
                and (now - self.last_diag_time) < 2.0
            )
            if fresh and self.diag_snapshot is not None:
                snap = dict(self.diag_snapshot)
                snap['diag_active'] = self.diag_active
                snap['driver_connected'] = True
                return snap

            n = len(self.motor_ids)
            return {
                'diag_active': False,
                'driver_connected': False,
                'mode': 'stop',
                'target_pwm': 0.0,
                'target_vel': 0.0,
                'enabled': [True] * n,
                'motor_ids': [f'0x{mid:03X}' for mid in self.motor_ids],
                'rot_dirs': [0] * n,
                'pid': {'p': [40.711] * n, 'i': [4138.3] * n, 'd': [0.0] * n},
                'pos_deg': [None] * n,
                'vel_rps': [None] * n,
                'avg_vel_rps': [None] * n,
                'rx_ok': [0] * n,
                'rx_miss': [0] * n,
                'spread_rps': None,
                'spread_pct': None,
                'poll_hz': 0.0,
                'status_message': 'omni_drive_node 待機中（CAN ドライバ未接続）',
                'history': [],
            }

    @staticmethod
    def _calc_hz(timestamps: collections.deque) -> float:
        if len(timestamps) < 2:
            return 0.0
        span = timestamps[-1] - timestamps[0]
        if span <= 0.0:
            return 0.0
        return (len(timestamps) - 1) / span

    def snapshot(self) -> Dict:
        now = time.monotonic()
        with self.lock:
            wheel_hz = self._calc_hz(self.wheel_timestamps)
            wheel_age_ms = (
                (now - self.last_wheel_time) * 1000.0
                if self.last_wheel_time is not None
                else -1.0
            )
            imu_hz = self._calc_hz(self.imu_timestamps)
            imu_age_ms = (
                (now - self.last_imu_time) * 1000.0
                if self.last_imu_time is not None
                else -1.0
            )
            joy_age_ms = (
                (now - self.last_joy_time) * 1000.0
                if self.last_joy_time is not None
                else -1.0
            )
            imu_fresh = self._is_imu_fresh_locked(now)
            rad_s = [r * 2.0 * math.pi for r in self.wheel_rps]
            rpms = [r * 60.0 for r in self.wheel_rps]
            return {
                'field_centric': self.field_centric,
                'heading_hold': self.heading_hold,
                'cardinal_only': self.cardinal_only,
                'slow_mode': self.slow_mode,
                'turning_90': self.turning_90,
                'target_yaw_deg': round(self.target_yaw_deg, 1),
                'imu_sign': self.imu_sign,
                'diag_active': self.diag_active,
                'imu_connected': imu_fresh,
                'logger': {
                    'active': self.log_active,
                    'file': os.path.basename(self.log_file_path) if self.log_file_path else '',
                    'last_file': (
                        os.path.basename(self.last_log_file_path)
                        if self.last_log_file_path
                        else ''
                    ),
                    'rows': self.log_rows,
                    'elapsed_sec': round(self.log_elapsed_sec, 1),
                },
                'pose': {
                    'x': round(self.x, 4),
                    'y': round(self.y, 4),
                    'yaw_rad': round(self.yaw, 4),
                    'yaw_deg': round(math.degrees(self.yaw), 1),
                },
                'vel': {
                    'vx': round(self.vx, 4),
                    'vy': round(self.vy, 4),
                    'wz': round(self.wz, 4),
                    'slip': round(self.slip, 4),
                },
                'cmd_vel': {
                    'vx': round(self.cmd_vx, 4),
                    'vy': round(self.cmd_vy, 4),
                    'wz': round(self.cmd_wz, 4),
                },
                'wheels': {
                    'ids': [f'0x{mid:03X}' for mid in self.motor_ids],
                    'rps': [round(r, 3) for r in self.wheel_rps],
                    'rad_s': [round(w, 3) for w in rad_s],
                    'rpm': [round(m, 1) for m in rpms],
                },
                'wheel_health': {
                    'hz': round(wheel_hz, 1),
                    'dt_ms': round(self.wheel_dt_ms, 1),
                    'age_ms': round(wheel_age_ms, 0),
                    'rx_count': self.wheel_rx_count,
                },
                'imu_health': {
                    'hz': round(imu_hz, 1),
                    'age_ms': round(imu_age_ms, 0),
                    'rx_count': self.imu_rx_count,
                    'status': self.imu_status,
                    'yaw_deg': round(math.degrees(self.imu_yaw_rad), 1),
                },
                'joy': {
                    'age_ms': round(joy_age_ms, 0),
                    'x': round(self.joy_x, 2),
                    'y': round(self.joy_y, 2),
                    'omega': round(self.joy_omega, 2),
                },
                'params': {
                    'wheel_radius_m': self.wheel_radius_m,
                    'robot_radius_m': self.robot_radius_m,
                    'gear_ratio': self.gear_ratio,
                },
                'recent_imu_lines': list(self.recent_imu_lines),
                'trail': list(self.trail),
            }


class _ThreadedHTTPServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


class WebVisualizerNode(Node):
    """2D ロボット姿勢・移動ビジュアライザ + 4輪同時診断 HTTP サーバー内蔵 ROS 2 ノード."""

    def __init__(
        self,
        start_http_server: bool = True,
        http_port: Optional[int] = None,
    ) -> None:
        super().__init__('web_visualizer_node')

        self.declare_parameter('http_host', '0.0.0.0')
        self.declare_parameter('http_port', 8765)
        self.declare_parameter('wheel_radius_m', 0.0625)
        self.declare_parameter('robot_radius_m', 0.258)
        self.declare_parameter('gear_ratio', 1.0)
        self.declare_parameter('motor_ids', [0x050, 0x051, 0x052, 0x053])
        self.declare_parameter('axis_x', 1)
        self.declare_parameter('axis_y', 0)
        self.declare_parameter('axis_omega', 2)
        default_log_dir = os.path.expanduser('~/robocon/harurobo2026_asimawari/logs')
        self.declare_parameter('log_dir', default_log_dir)

        self.http_host = str(self.get_parameter('http_host').value)
        self.log_dir = str(self.get_parameter('log_dir').value)
        self.http_port = (
            int(self.get_parameter('http_port').value)
            if http_port is None
            else int(http_port)
        )

        self.state = VisualizerState(
            wheel_radius_m=float(self.get_parameter('wheel_radius_m').value),
            robot_radius_m=float(self.get_parameter('robot_radius_m').value),
            gear_ratio=float(self.get_parameter('gear_ratio').value),
            motor_ids=[int(v) for v in self.get_parameter('motor_ids').value],
            axis_x=int(self.get_parameter('axis_x').value),
            axis_y=int(self.get_parameter('axis_y').value),
            axis_omega=int(self.get_parameter('axis_omega').value),
        )

        # ROS 2 購読
        self.create_subscription(Float64MultiArray, '/wheel_rps', self._on_wheel_rps, 10)
        self.create_subscription(Float64, '/imu/yaw_rad', self._on_imu_yaw, 10)
        self.create_subscription(Int32, '/imu/status', self._on_imu_status, 10)
        self.create_subscription(String, '/imu/raw_line', self._on_imu_raw, 10)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd_vel, 10)
        self.create_subscription(Joy, '/joy', self._on_joy, 10)
        self.create_subscription(Bool, '/teleop/field_centric', self._on_field_centric, 10)
        self.create_subscription(Bool, '/teleop/heading_hold', self._on_heading_hold, 10)
        self.create_subscription(Bool, '/teleop/cardinal_only', self._on_cardinal_only, 10)
        self.create_subscription(Bool, '/teleop/slow_mode', self._on_slow_mode, 10)
        self.create_subscription(Bool, '/teleop/turning_90', self._on_turning_90, 10)
        self.create_subscription(Float64, '/teleop/target_yaw_deg', self._on_target_yaw_deg, 10)
        self.create_subscription(String, '/diag/state', self._on_diag_state, 10)
        self.create_subscription(Bool, '/diag/active', self._on_diag_active, 10)

        # ROS 2 操作用配信（ブラウザのボタンから発火）
        self.reset_yaw_pub = self.create_publisher(Empty, '/imu/reset_yaw', 10)
        self.set_fc_pub = self.create_publisher(Bool, '/teleop/set_field_centric', 10)
        self.set_hh_pub = self.create_publisher(Bool, '/teleop/set_heading_hold', 10)
        self.set_cardinal_pub = self.create_publisher(Bool, '/teleop/set_cardinal_only', 10)
        self.set_yaw_sign_pub = self.create_publisher(Float64, '/imu/set_yaw_sign', 10)
        self.diag_cmd_pub = self.create_publisher(String, '/diag/cmd', 10)

        self._log_lock = threading.Lock()
        self._log_fp = None
        self._log_writer = None
        self._log_start_mono = 0.0
        self._log_rows = 0
        self._log_path = ''
        self._log_timer = self.create_timer(0.02, self._log_step)

        self._server: Optional[_ThreadedHTTPServer] = None
        self._http_thread: Optional[threading.Thread] = None

        if start_http_server:
            web_dir = self._resolve_web_dir()
            handler_cls = self._make_handler(web_dir)
            self._server = _ThreadedHTTPServer((self.http_host, self.http_port), handler_cls)
            self._http_thread = threading.Thread(
                target=self._server.serve_forever,
                daemon=True,
            )
            self._http_thread.start()
            self.get_logger().info(
                f'WebVisualizerNode started: http://localhost:{self.http_port}/ '
                f'& http://localhost:{self.http_port}/diag '
                f'(bound {self.http_host}:{self.http_port})'
            )

    @staticmethod
    def _resolve_web_dir() -> str:
        try:
            share_dir = get_package_share_directory('harurobo_asimawari')
            candidate = os.path.join(share_dir, 'web')
            if os.path.isdir(candidate):
                return candidate
        except Exception:
            pass
        return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'web')

    def _on_wheel_rps(self, msg: Float64MultiArray) -> None:
        self.state.update_wheel_rps(list(msg.data), time.monotonic())

    def _on_imu_yaw(self, msg: Float64) -> None:
        self.state.update_imu_yaw(msg.data, time.monotonic())

    def _on_imu_status(self, msg: Int32) -> None:
        self.state.update_imu_status(msg.data)

    def _on_imu_raw(self, msg: String) -> None:
        self.state.record_imu_line(msg.data)

    def _on_cmd_vel(self, msg: Twist) -> None:
        self.state.update_cmd_vel(msg.linear.x, msg.linear.y, msg.angular.z)

    def _on_joy(self, msg: Joy) -> None:
        self.state.update_joy(list(msg.axes), time.monotonic())

    def _on_field_centric(self, msg: Bool) -> None:
        self.state.set_field_centric(msg.data)

    def _on_heading_hold(self, msg: Bool) -> None:
        self.state.set_heading_hold(msg.data)

    def _on_cardinal_only(self, msg: Bool) -> None:
        self.state.set_cardinal_only(msg.data)

    def start_csv_log(self, tag: str = '') -> str:
        clean_tag = re.sub(r'[^A-Za-z0-9_-]+', '_', str(tag).strip()).strip('_')
        suffix = f'_{clean_tag}' if clean_tag else ''
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        with self._log_lock:
            self._stop_csv_log_locked()
            os.makedirs(self.log_dir, exist_ok=True)
            path = os.path.join(self.log_dir, f'run_{stamp}{suffix}.csv')
            fp = open(path, 'w', newline='', encoding='utf-8')
            writer = csv.writer(fp)
            writer.writerow([
                't_sec',
                'joy_x', 'joy_y', 'joy_omega',
                'cardinal_only', 'field_centric', 'heading_hold', 'slow_mode', 'turning_90',
                'imu_yaw_deg', 'imu_status', 'target_yaw_deg', 'yaw_error_deg',
                'cmd_vx', 'cmd_vy', 'cmd_wz',
                'wheel_fl_rps', 'wheel_rl_rps', 'wheel_rr_rps', 'wheel_fr_rps',
                'fk_vx', 'fk_vy', 'fk_wz', 'fk_slip',
            ])
            fp.flush()
            self._log_fp = fp
            self._log_writer = writer
            self._log_start_mono = time.monotonic()
            self._log_rows = 0
            self._log_path = path
            self.state.set_log_status(True, path, 0, 0.0)
        self.get_logger().info(f'Started CSV test log: {path}')
        return path

    def _stop_csv_log_locked(self) -> str:
        saved = self._log_path
        if self._log_fp is not None:
            try:
                self._log_fp.flush()
                self._log_fp.close()
            except OSError:
                pass
            self._log_fp = None
            self._log_writer = None
            elapsed = max(0.0, time.monotonic() - self._log_start_mono)
            self.state.set_log_status(False, saved, self._log_rows, elapsed)
            self.get_logger().info(f'Stopped CSV test log ({self._log_rows} rows): {saved}')
        return saved

    def stop_csv_log(self) -> str:
        with self._log_lock:
            return self._stop_csv_log_locked()

    def _log_step(self) -> None:
        with self._log_lock:
            if self._log_writer is None or self._log_fp is None:
                return
            elapsed = max(0.0, time.monotonic() - self._log_start_mono)
            row = self.state.log_row_values(elapsed)
            self._log_writer.writerow(row)
            self._log_rows += 1
            if self._log_rows % 25 == 0:
                self._log_fp.flush()
            self.state.set_log_status(True, self._log_path, self._log_rows, elapsed)

    def _on_slow_mode(self, msg: Bool) -> None:
        self.state.set_slow_mode(msg.data)

    def _on_turning_90(self, msg: Bool) -> None:
        self.state.set_turning_90(msg.data)

    def _on_target_yaw_deg(self, msg: Float64) -> None:
        self.state.set_target_yaw_deg(msg.data)

    def _on_diag_active(self, msg: Bool) -> None:
        self.state.set_diag_active(msg.data)

    def _on_diag_state(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if isinstance(payload, dict):
            self.state.update_diag_state(payload, time.monotonic())

    def _publish_diag_cmd(self, payload: Dict) -> None:
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.diag_cmd_pub.publish(msg)

    def _make_handler(self, web_dir: str):
        node = self

        class Handler(http.server.SimpleHTTPRequestHandler):
            def __init__(self, *args, **kwargs):
                super().__init__(*args, directory=web_dir, **kwargs)

            def log_message(self, format, *args):
                pass

            def do_GET(self):
                path = self.path.split('?', 1)[0]
                if path == '/api/state':
                    body = json.dumps(node.state.snapshot(), ensure_ascii=False).encode('utf-8')
                    self.send_response(200)
                    self.send_header('Content-Type', 'application/json; charset=utf-8')
                    self.send_header('Cache-Control', 'no-store')
                    self.end_headers()
                    self.wfile.write(body)
                    return
                if path == '/api/diag':
                    body = json.dumps(
                        node.state.diag_state_snapshot(), ensure_ascii=False
                    ).encode('utf-8')
                    self.send_response(200)
                    self.send_header('Content-Type', 'application/json; charset=utf-8')
                    self.send_header('Cache-Control', 'no-store')
                    self.end_headers()
                    self.wfile.write(body)
                    return
                if path == '/':
                    self.path = '/index.html'
                elif path in ('/diag', '/diag/'):
                    self.path = '/wheel_diag.html'
                return super().do_GET()

            def do_POST(self):
                path = self.path.split('?', 1)[0]
                length = int(self.headers.get('Content-Length', '0'))
                raw = self.rfile.read(length) if length > 0 else b'{}'
                try:
                    data = json.loads(raw.decode('utf-8'))
                except json.JSONDecodeError:
                    self.send_response(400)
                    self.end_headers()
                    return

                if path == '/api/reset':
                    node.state.reset_pose()
                elif path == '/api/imu_zero':
                    node.reset_yaw_pub.publish(Empty())
                elif path == '/api/mode':
                    if 'field_centric' in data:
                        enabled = bool(data['field_centric'])
                        node.state.set_field_centric(enabled)
                        msg = Bool()
                        msg.data = enabled
                        node.set_fc_pub.publish(msg)
                    if 'heading_hold' in data:
                        enabled = bool(data['heading_hold'])
                        node.state.set_heading_hold(enabled)
                        msg = Bool()
                        msg.data = enabled
                        node.set_hh_pub.publish(msg)
                    if 'cardinal_only' in data:
                        enabled = bool(data['cardinal_only'])
                        node.state.set_cardinal_only(enabled)
                        msg = Bool()
                        msg.data = enabled
                        node.set_cardinal_pub.publish(msg)
                    if 'imu_sign' in data:
                        sign = -1.0 if float(data['imu_sign']) < 0.0 else 1.0
                        node.state.set_imu_sign(sign)
                        msg = Float64()
                        msg.data = sign
                        node.set_yaw_sign_pub.publish(msg)
                elif path == '/api/log/start':
                    node.start_csv_log(str(data.get('tag', '')))
                elif path == '/api/log/stop':
                    node.stop_csv_log()
                elif path == '/api/diag/enter':
                    node._publish_diag_cmd({'action': 'enter'})
                elif path == '/api/diag/exit':
                    node._publish_diag_cmd({'action': 'exit'})
                elif path in ('/api/stop', '/api/diag/stop'):
                    node._publish_diag_cmd({'action': 'stop'})
                elif path in ('/api/pwm', '/api/diag/pwm'):
                    node._publish_diag_cmd({'action': 'pwm', 'value': data.get('value', 0.0)})
                elif path in ('/api/vel', '/api/diag/vel'):
                    node._publish_diag_cmd({'action': 'vel', 'value': data.get('value', 0.0)})
                elif path in ('/api/enabled', '/api/diag/enabled'):
                    node._publish_diag_cmd({'action': 'enabled', 'enabled': data.get('enabled', [])})
                elif path in ('/api/pid', '/api/diag/pid'):
                    node._publish_diag_cmd({
                        'action': 'pid',
                        'p': data.get('p', 40.711),
                        'i': data.get('i', 4138.3),
                        'd': data.get('d', 0.0),
                    })
                elif path in ('/api/clear', '/api/diag/clear'):
                    node._publish_diag_cmd({'action': 'clear'})
                else:
                    self.send_response(404)
                    self.end_headers()
                    return

                self.send_response(200)
                self.send_header('Content-Type', 'application/json')
                self.end_headers()
                self.wfile.write(b'{"ok":true}')

        return Handler

    def shutdown_http(self) -> None:
        self.stop_csv_log()
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._server = None
        if self._http_thread is not None:
            self._http_thread.join(timeout=1.0)
            self._http_thread = None


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WebVisualizerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_http()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
