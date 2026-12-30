"""/cmd_vel (ロボット座標系の目標速度) から 4 輪オムニの各モーター速度を計算し、CAN で送信する ROS 2 ノード."""

from enum import Enum
import json
import threading
import time
from typing import Dict, List, Optional

from ah_python_lib import ah_python_can as ahcan
import can
from geometry_msgs.msg import Twist
from harurobo_asimawari.can_helpers import (
    configure_motor_vel_params,
    send_can_with_retry,
    send_stop_all,
)
from harurobo_asimawari.defaults import (
    DEFAULT_FF_ACC_GAIN,
    DEFAULT_FF_VEL_GAIN,
    DEFAULT_GEAR_RATIO,
    DEFAULT_IDLE_STOP_DELAY_SEC,
    DEFAULT_MAX_WHEEL_RPS,
    DEFAULT_MOTOR_IDS,
    DEFAULT_MOTOR_ROT_DIRS,
    DEFAULT_ROBOT_RADIUS_M,
    DEFAULT_VEL_PID_D,
    DEFAULT_VEL_PID_I,
    DEFAULT_VEL_PID_P,
    DEFAULT_WHEEL_ANGLES_DEG,
    DEFAULT_WHEEL_RADIUS_M,
    DEFAULT_WHEEL_VEL_SIGNS,
)
from harurobo_asimawari.diag_controller import DiagCommandController
from harurobo_asimawari.omni_kinematics import OmniKinematics
from harurobo_asimawari.wheel_diag_node import CanDiagWorker, WheelDiagState
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float64MultiArray, String


class DriveState(Enum):
    """OmniDriveNode の明示的な動作状態."""

    IDLE_STOPPED = 'idle_stopped'  # 停止待機中 (ESP32 は stop_mode)
    DRIVING = 'driving'            # 走行中・停止猶予中 (ESP32 は enc_vel_mode)
    DIAG = 'diag'                  # /diag 診断モード中 (CAN は CanDiagWorker に委譲)
    CLOSED = 'closed'              # 終了処理済み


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

        self._state_lock = threading.RLock()
        self._state: DriveState = DriveState.IDLE_STOPPED
        self._zero_since: Optional[float] = None
        self._last_wheel_rps: List[float] = [0.0] * len(self.motor_ids)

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
        self.diag_controller = DiagCommandController(
            is_diag_active=lambda: self.state == DriveState.DIAG,
            enter_diag=self.enter_diag_mode,
            exit_diag=self.exit_diag_mode,
            enqueue_worker=self.diag_worker.enqueue,
            clear_history=self.diag_state.clear_history,
            set_enabled_idle=self._set_diag_enabled_idle,
            update_pid_idle=self._update_pid_idle,
            get_default_pid=lambda: (self.vel_pid_p[0], self.vel_pid_i[0], self.vel_pid_d[0]),
        )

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
        self.state_timer = self.create_timer(0.05, self._on_state_timer)
        self.diag_timer = self.create_timer(0.06, self._publish_diag_state)

        self.get_logger().info(
            f'OmniDriveNode started (interface={self.can_interface}, '
            f'channel={self.can_channel}, cmd_vel={self.cmd_vel_topic}, '
            f'motor_ids={[hex(i) for i in self.motor_ids]})'
        )

    @property
    def state(self) -> DriveState:
        with self._state_lock:
            return self._state

    def _declare_parameters(self) -> None:
        self.declare_parameter('can_interface', 'socketcan')
        self.declare_parameter('can_channel', 'can0')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('wheel_rps_topic', '/wheel_rps')
        self.declare_parameter('motor_ids', list(DEFAULT_MOTOR_IDS))
        self.declare_parameter('motor_rot_dirs', list(DEFAULT_MOTOR_ROT_DIRS))
        self.declare_parameter('wheel_vel_signs', list(DEFAULT_WHEEL_VEL_SIGNS))
        self.declare_parameter('vel_pid_p', list(DEFAULT_VEL_PID_P))
        self.declare_parameter('vel_pid_i', list(DEFAULT_VEL_PID_I))
        self.declare_parameter('vel_pid_d', list(DEFAULT_VEL_PID_D))
        self.declare_parameter('ff_vel_gain', list(DEFAULT_FF_VEL_GAIN))
        self.declare_parameter('ff_acc_gain', list(DEFAULT_FF_ACC_GAIN))

        self.declare_parameter('wheel_angles_deg', list(DEFAULT_WHEEL_ANGLES_DEG))
        self.declare_parameter('wheel_radius_m', DEFAULT_WHEEL_RADIUS_M)
        self.declare_parameter('robot_radius_m', DEFAULT_ROBOT_RADIUS_M)
        self.declare_parameter('gear_ratio', DEFAULT_GEAR_RATIO)
        self.declare_parameter('max_wheel_rps', DEFAULT_MAX_WHEEL_RPS)
        self.declare_parameter('idle_stop_delay_sec', DEFAULT_IDLE_STOP_DELAY_SEC)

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
        return send_can_with_retry(
            func,
            *args,
            on_error=lambda exc: self.get_logger().warn(f'CAN send failed after retries: {exc}'),
        )

    def _init_motors(self) -> None:
        """再送開始 → 回転方向・PID・前送り設定 → 全輪 stop_mode で待機状態へ初期化する."""
        with self._state_lock:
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
                configure_motor_vel_params(
                    self.bus, motor_id, rot_dir, kp, ki, kd, ff_v, ff_a, self._call_can
                )
                self._call_can(ahcan.set_stop_mode, motor_id, self.bus)
                time.sleep(0.005)
            time.sleep(0.02)
            self._state = DriveState.IDLE_STOPPED
            self._zero_since = None
            self._last_wheel_rps = [0.0] * len(self.motor_ids)
        self._publish_wheel_rps()

    def _check_idle_stop(self) -> None:
        """DRIVING 中に全輪 0.0 指令が idle_stop_delay_sec 以上続いたら stop_mode へ落とす."""
        with self._state_lock:
            if (
                self._state != DriveState.DRIVING
                or self.idle_stop_delay_sec <= 0.0
                or self._zero_since is None
            ):
                return
            if (time.monotonic() - self._zero_since) < self.idle_stop_delay_sec:
                return
            send_stop_all(self.bus, self.motor_ids, self._call_can, inter_frame_sleep=0.0)
            self._state = DriveState.IDLE_STOPPED
            self._zero_since = None

    def _publish_wheel_rps(self) -> None:
        """最新の 4 輪目標速度を /wheel_rps へ配信する（副作用なし）."""
        with self._state_lock:
            data = list(self._last_wheel_rps)
        msg = Float64MultiArray()
        msg.data = data
        self.wheel_rps_pub.publish(msg)

    def _on_state_timer(self) -> None:
        """20Hz 定期タイマー: アイドル停止監視と /wheel_rps 配信を分離して実行する."""
        self._check_idle_stop()
        self._publish_wheel_rps()

    def _publish_diag_state(self) -> None:
        is_diag = self.state == DriveState.DIAG
        active_msg = Bool()
        active_msg.data = is_diag
        self.diag_active_pub.publish(active_msg)

        snap = self.diag_state.snapshot()
        snap['diag_active'] = is_diag
        snap['driver_connected'] = True
        state_msg = String()
        state_msg.data = json.dumps(snap, ensure_ascii=False)
        self.diag_state_pub.publish(state_msg)

    def enter_diag_mode(self) -> None:
        """通常操縦を一時停止し、4輪同時診断モード (単一スレッド CAN 読出・PWM/速度テスト) へ切り替える."""
        with self._state_lock:
            if self._state in (DriveState.DIAG, DriveState.CLOSED):
                return
            self._state = DriveState.DIAG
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
        """診断モードを終了し、全輪を停止モード待機へ戻して通常操縦を再開する."""
        with self._state_lock:
            if self._state != DriveState.DIAG:
                return
            self.diag_worker.stop()
            with self.diag_state.lock:
                self.vel_pid_p = list(self.diag_state.vel_pid_p)
                self.vel_pid_i = list(self.diag_state.vel_pid_i)
                self.vel_pid_d = list(self.diag_state.vel_pid_d)
            self._init_motors()
            self.diag_state.set_status('通常操縦モード中（診断待機）')
            self.get_logger().info('Exited diagnostic mode; resumed normal teleop.')
        self._publish_diag_state()

    def _set_diag_enabled_idle(self, flags: List[bool]) -> None:
        with self.diag_state.lock:
            if len(flags) == len(self.diag_state.enabled):
                self.diag_state.enabled = list(flags)

    def _update_pid_idle(self, kp: float, ki: float, kd: float) -> None:
        with self._state_lock:
            if self._state in (DriveState.DIAG, DriveState.CLOSED):
                return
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

    def handle_diag_command(self, data: Dict) -> None:
        """Web UI (/diag) からの診断コマンドを DiagCommandController へ委譲する."""
        self.diag_controller.handle(data)

    def diag_cmd_callback(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().warn(f'Invalid JSON on /diag/cmd: {msg.data}')
            return
        if isinstance(data, dict):
            self.handle_diag_command(data)

    def _send_wheel_velocities(self, wheel_rps: List[float]) -> None:
        with self._state_lock:
            if self._state in (DriveState.DIAG, DriveState.CLOSED):
                return
            all_zero = all(abs(r) <= 1e-6 for r in wheel_rps)
            if not all_zero:
                self._zero_since = None
                if self._state == DriveState.IDLE_STOPPED:
                    for motor_id in self.motor_ids:
                        self._call_can(ahcan.set_enc_vel_mode, motor_id, self.bus)
                    self._state = DriveState.DRIVING
                for motor_id, rps, sign in zip(self.motor_ids, wheel_rps, self.wheel_vel_signs):
                    self._call_can(ahcan.set_goal_vel, motor_id, rps * sign, self.bus)
            elif self._state == DriveState.DRIVING:
                if self._zero_since is None:
                    self._zero_since = time.monotonic()
                for motor_id in self.motor_ids:
                    self._call_can(ahcan.set_goal_vel, motor_id, 0.0, self.bus)
            self._last_wheel_rps = list(wheel_rps)

    def cmd_vel_callback(self, msg: Twist) -> None:
        if self.state != DriveState.DIAG and self.state != DriveState.CLOSED:
            wheel_rps = self.kinematics.compute_wheel_rps(
                msg.linear.x,
                msg.linear.y,
                msg.angular.z,
            )
            self._send_wheel_velocities(wheel_rps)

    def shutdown_can(self) -> None:
        """終了時に全モーターへ停止モードを送り、再送スレッドと CAN バスを安全に閉じる."""
        with self._state_lock:
            if self._state == DriveState.CLOSED:
                return
            was_diag = self._state == DriveState.DIAG
            self._state = DriveState.CLOSED
            self._zero_since = None
            try:
                if was_diag:
                    self.diag_worker.stop()
                send_stop_all(self.bus, self.motor_ids, self._call_can, inter_frame_sleep=0.002)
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
