"""/cmd_vel (ロボット座標系の目標速度) から 4 輪オムニの各モーター速度を計算し、CAN で送信する ROS 2 ノード."""

import json
import threading
import time
from typing import Dict, List, Optional

from ah_python_lib import ah_python_can as ahcan
import can
from geometry_msgs.msg import Twist
from harurobo_asimawari.omni_kinematics import OmniKinematics
from harurobo_asimawari.wheel_diag_node import CanDiagWorker, WheelDiagState
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float64MultiArray, String


class OmniDriveNode(Node):
    """4輪オムニ足回り CAN 速度制御ドライバノード (DCモーター版 dc_motor_ctrl 対応)."""

    def __init__(self, bus: Optional[can.BusABC] = None) -> None:
        super().__init__('omni_drive_node')

        self._declare_parameters()
        self._load_parameters()

        self.kinematics = OmniKinematics(
            wheel_angles_deg=self.wheel_angles_deg,
            wheel_radius_m=self.wheel_radius_m,
            robot_radius_m=self.robot_radius_m,
            gear_ratio=self.gear_ratio,
            max_wheel_rps=self.max_wheel_rps,
        )

        self._can_closed = False
        self._last_wheel_rps: List[float] = [0.0] * len(self.motor_ids)
        self._diag_lock = threading.Lock()
        self._diag_active = False
        self._is_idle_stopped = False
        self._zero_since: Optional[float] = None

        if bus is not None:
            self.bus = bus
            self._owns_bus = False
        else:
            self.bus = can.Bus(interface=self.can_interface, channel=self.can_channel)
            self._owns_bus = True

        self.diag_state = WheelDiagState(
            motor_ids=self.motor_ids,
            motor_rot_dirs=self.motor_rot_dirs,
            vel_pid_p=self.vel_pid_p,
            vel_pid_i=self.vel_pid_i,
            vel_pid_d=self.vel_pid_d,
            ff_vel_gain=self.ff_vel_gain,
            ff_acc_gain=self.ff_acc_gain,
        )
        self.diag_state.set_status('通常操縦モード中（診断待機）')
        self.diag_worker = CanDiagWorker(self.bus, self.diag_state)

        self.wheel_rps_pub = self.create_publisher(
            Float64MultiArray,
            self.wheel_rps_topic,
            10,
        )
        self.diag_state_pub = self.create_publisher(String, '/diag/state', 10)
        self.diag_active_pub = self.create_publisher(Bool, '/diag/active', 10)
        self._init_motors()

        self.cmd_vel_sub = self.create_subscription(
            Twist,
            self.cmd_vel_topic,
            self.cmd_vel_callback,
            10,
        )
        self.diag_cmd_sub = self.create_subscription(
            String,
            '/diag/cmd',
            self.diag_cmd_callback,
            10,
        )
        self.state_timer = self.create_timer(0.05, self._publish_wheel_rps)
        self.diag_timer = self.create_timer(0.06, self._publish_diag_state)

        self.get_logger().info(
            f'OmniDriveNode started (interface={self.can_interface}, '
            f'channel={self.can_channel}, cmd_vel={self.cmd_vel_topic}, '
            f'motor_ids={[hex(i) for i in self.motor_ids]})'
        )

    def _declare_parameters(self) -> None:
        self.declare_parameter('can_interface', 'socketcan')
        self.declare_parameter('can_channel', 'can0')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('wheel_rps_topic', '/wheel_rps')
        self.declare_parameter('motor_ids', [0x050, 0x051, 0x052, 0x053])
        self.declare_parameter('motor_rot_dirs', [0, 0, 0, 0])
        self.declare_parameter('wheel_vel_signs', [1.0, 1.0, 1.0, 1.0])
        self.declare_parameter('vel_pid_p', [40.711, 40.711, 40.711, 40.711])
        self.declare_parameter('vel_pid_i', [4138.3, 4138.3, 4138.3, 4138.3])
        self.declare_parameter('vel_pid_d', [0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('ff_vel_gain', [0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('ff_acc_gain', [0.0, 0.0, 0.0, 0.0])

        self.declare_parameter('wheel_angles_deg', [45.0, 135.0, 225.0, 315.0])
        self.declare_parameter('wheel_radius_m', 0.0625)
        self.declare_parameter('robot_radius_m', 0.258)
        self.declare_parameter('gear_ratio', 1.0)
        self.declare_parameter('max_wheel_rps', 3.0)
        self.declare_parameter('idle_stop_delay_sec', 0.5)

    def _load_parameters(self) -> None:
        self.can_interface = str(self.get_parameter('can_interface').value)
        self.can_channel = str(self.get_parameter('can_channel').value)
        self.cmd_vel_topic = str(self.get_parameter('cmd_vel_topic').value)
        self.wheel_rps_topic = str(self.get_parameter('wheel_rps_topic').value)
        self.motor_ids = [int(v) for v in self.get_parameter('motor_ids').value]
        self.motor_rot_dirs = [int(v) for v in self.get_parameter('motor_rot_dirs').value]
        self.wheel_vel_signs = [float(v) for v in self.get_parameter('wheel_vel_signs').value]
        self.vel_pid_p = [float(v) for v in self.get_parameter('vel_pid_p').value]
        self.vel_pid_i = [float(v) for v in self.get_parameter('vel_pid_i').value]
        self.vel_pid_d = [float(v) for v in self.get_parameter('vel_pid_d').value]
        self.ff_vel_gain = [float(v) for v in self.get_parameter('ff_vel_gain').value]
        self.ff_acc_gain = [float(v) for v in self.get_parameter('ff_acc_gain').value]
        self.wheel_angles_deg = [float(v) for v in self.get_parameter('wheel_angles_deg').value]

        n = len(self.motor_ids)
        for name, values in (
            ('motor_rot_dirs', self.motor_rot_dirs),
            ('wheel_vel_signs', self.wheel_vel_signs),
            ('vel_pid_p', self.vel_pid_p),
            ('vel_pid_i', self.vel_pid_i),
            ('vel_pid_d', self.vel_pid_d),
            ('ff_vel_gain', self.ff_vel_gain),
            ('ff_acc_gain', self.ff_acc_gain),
            ('wheel_angles_deg', self.wheel_angles_deg),
        ):
            if len(values) != n:
                raise ValueError(
                    f'Parameter "{name}" length ({len(values)}) must match motor_ids length ({n})'
                )

        self.wheel_radius_m = float(self.get_parameter('wheel_radius_m').value)
        self.robot_radius_m = float(self.get_parameter('robot_radius_m').value)
        self.gear_ratio = float(self.get_parameter('gear_ratio').value)
        self.max_wheel_rps = float(self.get_parameter('max_wheel_rps').value)
        self.idle_stop_delay_sec = float(self.get_parameter('idle_stop_delay_sec').value)

    def _call_can(self, func, *args) -> bool:
        """CAN 送信キューが一時的に満杯(ENOBUFS)でも即死しないよう短時間リトライする."""
        for attempt in range(3):
            try:
                func(*args)
                return True
            except can.CanError as exc:
                if attempt < 2:
                    time.sleep(0.01)
                else:
                    self.get_logger().warn(f'CAN send failed after retries: {exc}')
        return False

    def _init_motors(self) -> None:
        """08_python_can.md の手順どおりに再送開始 → 回転方向・PID・前送り → 停止モードで待機する."""
        ahcan.start_resend(self.bus)
        for motor_id, rot_dir, kp, ki, kd, ff_v, ff_a in zip(
            self.motor_ids,
            self.motor_rot_dirs,
            self.vel_pid_p,
            self.vel_pid_i,
            self.vel_pid_d,
            self.ff_vel_gain,
            self.ff_acc_gain,
        ):
            self._call_can(ahcan.set_motor_rot_dir, motor_id, rot_dir, self.bus)
            time.sleep(0.002)
            self._call_can(ahcan.set_vel_pid_gain, motor_id, kp, ki, kd, self.bus)
            time.sleep(0.005)
            self._call_can(ahcan.set_ff_gain, motor_id, ff_v, ff_a, self.bus)
            time.sleep(0.005)
            self._call_can(ahcan.set_stop_mode, motor_id, self.bus)
            time.sleep(0.005)
        time.sleep(0.02)
        self._is_idle_stopped = True
        self._zero_since = None
        self._last_wheel_rps = [0.0] * len(self.motor_ids)
        self._publish_wheel_rps()

    def _publish_wheel_rps(self) -> None:
        if (
            not self._diag_active
            and not self._can_closed
            and self.idle_stop_delay_sec > 0.0
            and not self._is_idle_stopped
            and self._zero_since is not None
            and (time.monotonic() - self._zero_since) >= self.idle_stop_delay_sec
        ):
            for motor_id in self.motor_ids:
                self._call_can(ahcan.set_stop_mode, motor_id, self.bus)
            self._is_idle_stopped = True
        msg = Float64MultiArray()
        msg.data = list(self._last_wheel_rps)
        self.wheel_rps_pub.publish(msg)

    def _publish_diag_state(self) -> None:
        active_msg = Bool()
        active_msg.data = self._diag_active
        self.diag_active_pub.publish(active_msg)

        snap = self.diag_state.snapshot()
        snap['diag_active'] = self._diag_active
        snap['driver_connected'] = True
        state_msg = String()
        state_msg.data = json.dumps(snap, ensure_ascii=False)
        self.diag_state_pub.publish(state_msg)

    def enter_diag_mode(self) -> None:
        """通常操縦を一時停止し、4輪同時診断モード (単一スレッド CAN 読出・PWM/速度テスト) へ切り替える."""
        with self._diag_lock:
            if self._diag_active or self._can_closed:
                return
            self._diag_active = True
            self._is_idle_stopped = False
            self._zero_since = None
            ahcan.stop_resend()
            self._last_wheel_rps = [0.0] * len(self.motor_ids)
            with self.diag_state.lock:
                self.diag_state.vel_pid_p = list(self.vel_pid_p)
                self.diag_state.vel_pid_i = list(self.vel_pid_i)
                self.diag_state.vel_pid_d = list(self.vel_pid_d)
            self.diag_state.set_status('診断モード開始（操縦一時停止・4輪読出中）')
            self.diag_worker.start()
            self.get_logger().info('Switched to 4-wheel diagnostic mode (teleop paused).')
        self._publish_diag_state()

    def exit_diag_mode(self) -> None:
        """診断モードを終了し、全輪を速度制御モードへ戻して通常操縦を再開する."""
        with self._diag_lock:
            if not self._diag_active or self._can_closed:
                return
            self.diag_worker.stop()
            with self.diag_state.lock:
                self.vel_pid_p = list(self.diag_state.vel_pid_p)
                self.vel_pid_i = list(self.diag_state.vel_pid_i)
                self.vel_pid_d = list(self.diag_state.vel_pid_d)
            self._init_motors()
            self._diag_active = False
            self.diag_state.set_status('通常操縦モード中（診断待機）')
            self.get_logger().info('Exited diagnostic mode; resumed normal teleop.')
        self._publish_diag_state()

    def handle_diag_command(self, data: Dict) -> None:
        """Web UI (/diag) からの診断コマンドを処理する."""
        action = str(data.get('action', '')).strip()
        if action == 'enter':
            self.enter_diag_mode()
            return
        if action == 'exit':
            self.exit_diag_mode()
            return
        if action in ('stop', 'pwm', 'vel'):
            if not self._diag_active:
                self.enter_diag_mode()
            self.diag_worker.enqueue(action, data)
            return
        if action == 'clear':
            if self._diag_active:
                self.diag_worker.enqueue('clear')
            else:
                self.diag_state.clear_history()
            return
        if action == 'enabled':
            if self._diag_active:
                self.diag_worker.enqueue('enabled', data)
            else:
                flags = data.get('enabled', [])
                with self.diag_state.lock:
                    if len(flags) == len(self.diag_state.enabled):
                        self.diag_state.enabled = [bool(x) for x in flags]
            return
        if action == 'pid':
            if self._diag_active:
                self.diag_worker.enqueue('pid', data)
            else:
                kp = float(data.get('p', self.vel_pid_p[0]))
                ki = float(data.get('i', self.vel_pid_i[0]))
                kd = float(data.get('d', self.vel_pid_d[0]))
                n = len(self.motor_ids)
                self.vel_pid_p = [kp] * n
                self.vel_pid_i = [ki] * n
                self.vel_pid_d = [kd] * n
                with self.diag_state.lock:
                    self.diag_state.vel_pid_p = [kp] * n
                    self.diag_state.vel_pid_i = [ki] * n
                    self.diag_state.vel_pid_d = [kd] * n
                for mid in self.motor_ids:
                    self._call_can(ahcan.set_vel_pid_gain, mid, kp, ki, kd, self.bus)
                    time.sleep(0.004)
                self.diag_state.set_status(f'全4輪 PID 更新: P={kp}, I={ki}, D={kd}')

    def diag_cmd_callback(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().warn(f'Invalid JSON on /diag/cmd: {msg.data}')
            return
        if isinstance(data, dict):
            self.handle_diag_command(data)

    def _send_wheel_velocities(self, wheel_rps: List[float]) -> None:
        all_zero = all(abs(r) <= 1e-6 for r in wheel_rps)
        if not all_zero:
            self._zero_since = None
            if self._is_idle_stopped:
                for motor_id in self.motor_ids:
                    self._call_can(ahcan.set_enc_vel_mode, motor_id, self.bus)
                self._is_idle_stopped = False
            for motor_id, rps, sign in zip(self.motor_ids, wheel_rps, self.wheel_vel_signs):
                self._call_can(ahcan.set_goal_vel, motor_id, rps * sign, self.bus)
        else:
            if self._zero_since is None:
                self._zero_since = time.monotonic()
            if not self._is_idle_stopped:
                for motor_id in self.motor_ids:
                    self._call_can(ahcan.set_goal_vel, motor_id, 0.0, self.bus)
        self._last_wheel_rps = list(wheel_rps)
        self._publish_wheel_rps()

    def cmd_vel_callback(self, msg: Twist) -> None:
        if self._diag_active:
            return
        wheel_rps = self.kinematics.compute_wheel_rps(
            msg.linear.x,
            msg.linear.y,
            msg.angular.z,
        )
        self._send_wheel_velocities(wheel_rps)

    def shutdown_can(self) -> None:
        """終了時に全モーターへ停止モードを送り、再送スレッドと CAN バスを安全に閉じる."""
        if self._can_closed:
            return
        self._can_closed = True
        try:
            if self._diag_active:
                self.diag_worker.stop()
                self._diag_active = False
            for motor_id in self.motor_ids:
                self._call_can(ahcan.set_stop_mode, motor_id, self.bus)
                time.sleep(0.002)
            time.sleep(0.1)
        finally:
            ahcan.stop_resend()
            if self._owns_bus:
                self.bus.shutdown()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OmniDriveNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_can()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
