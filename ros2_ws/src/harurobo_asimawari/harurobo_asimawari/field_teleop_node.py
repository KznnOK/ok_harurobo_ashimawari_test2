"""/joy と IMU ヨー角から操縦者目線・ヘディングホールド・±90°旋回・低速モード付きの /cmd_vel を配信する高レイヤーノード."""

import math
import time
from typing import Optional

from geometry_msgs.msg import Twist
from harurobo_asimawari.heading_controller import HeadingController
from harurobo_asimawari.omni_kinematics import (
    apply_deadzone,
    field_to_robot_velocity,
    limit_linear_velocity,
)
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, Empty, Float64


class FieldTeleopNode(Node):
    """コントローラー入力と IMU ヨー角から /cmd_vel を生成する高レイヤー操縦ノード."""

    def __init__(self) -> None:
        super().__init__('field_teleop_node')

        self._declare_parameters()
        topics, control_rate_hz = self._load_parameters()

        self.current_yaw_rad: Optional[float] = None
        self._has_joy = False
        self._vx_input = 0.0
        self._vy_input = 0.0
        self._vx_cmd = 0.0
        self._vy_cmd = 0.0
        self._omega_manual = 0.0
        self.slow_mode_active = False

        self._prev_reset_pressed = False
        self._prev_dpad_dir = 0
        self._last_step_time = time.monotonic()

        self.cmd_vel_pub = self.create_publisher(Twist, topics['cmd_vel'], 10)
        self.reset_yaw_pub = self.create_publisher(Empty, topics['reset_yaw'], 10)
        self.fc_state_pub = self.create_publisher(Bool, topics['fc_state'], 10)
        self.hh_state_pub = self.create_publisher(Bool, topics['hh_state'], 10)
        self.slow_state_pub = self.create_publisher(Bool, topics['slow_state'], 10)
        self.target_yaw_pub = self.create_publisher(Float64, topics['target_yaw'], 10)
        self.turning_90_pub = self.create_publisher(Bool, topics['turning_90'], 10)
        self.cardinal_state_pub = self.create_publisher(Bool, topics['cardinal_state'], 10)

        self.joy_sub = self.create_subscription(Joy, topics['joy'], self.joy_callback, 10)
        self.yaw_sub = self.create_subscription(Float64, topics['yaw_rad'], self.yaw_callback, 10)
        self.reset_sub = self.create_subscription(
            Empty,
            topics['reset_yaw'],
            self.on_reset_yaw_topic,
            10,
        )
        self.set_fc_sub = self.create_subscription(
            Bool,
            topics['set_fc'],
            self.set_field_centric_callback,
            10,
        )
        self.set_hh_sub = self.create_subscription(
            Bool,
            topics['set_hh'],
            self.set_heading_hold_callback,
            10,
        )
        self.set_cardinal_sub = self.create_subscription(
            Bool,
            topics['set_cardinal'],
            self.set_cardinal_only_callback,
            10,
        )

        period = 1.0 / max(1.0, control_rate_hz)
        self.control_timer = self.create_timer(period, self.control_step)
        self._publish_status_topics()

        self.get_logger().info(
            f'FieldTeleopNode started (field_centric={self.use_field_centric}, '
            f'heading_hold={self.heading_ctrl.heading_hold_enabled}, '
            f'cardinal_only={self.cardinal_only}, '
            f'slow_button={self.slow_button}, slow_scale={self.slow_scale}, '
            f'dpad_turn_axis={self.dpad_turn_axis})'
        )

    def _declare_parameters(self) -> None:
        self.declare_parameter('use_field_centric', True)
        self.declare_parameter('max_linear_vel_mps', 1.0)
        self.declare_parameter('max_angular_vel_radps', 2.0)
        self.declare_parameter('max_linear_accel_mps2', 0.0)
        self.declare_parameter('max_linear_decel_mps2', 0.0)
        self.declare_parameter('control_rate_hz', 50.0)

        self.declare_parameter('joy_topic', '/joy')
        self.declare_parameter('yaw_rad_topic', '/imu/yaw_rad')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('reset_yaw_topic', '/imu/reset_yaw')
        self.declare_parameter('set_field_centric_topic', '/teleop/set_field_centric')
        self.declare_parameter('field_centric_state_topic', '/teleop/field_centric')
        self.declare_parameter('set_heading_hold_topic', '/teleop/set_heading_hold')
        self.declare_parameter('heading_hold_state_topic', '/teleop/heading_hold')
        self.declare_parameter('slow_mode_state_topic', '/teleop/slow_mode')
        self.declare_parameter('target_yaw_deg_topic', '/teleop/target_yaw_deg')
        self.declare_parameter('turning_90_state_topic', '/teleop/turning_90')
        self.declare_parameter('set_cardinal_only_topic', '/teleop/set_cardinal_only')
        self.declare_parameter('cardinal_only_state_topic', '/teleop/cardinal_only')

        self.declare_parameter('axis_x', 1)
        self.declare_parameter('axis_y', 0)
        self.declare_parameter('axis_omega', 2)
        self.declare_parameter('invert_x', False)
        self.declare_parameter('invert_y', False)
        self.declare_parameter('invert_omega', False)
        self.declare_parameter('deadzone', 0.1)
        # true: 斜め移動を無効化し、前後または左右の大きい方1軸のみで移動する
        self.declare_parameter('cardinal_only', False)

        # 低速モード (R1 押下中のみ slow_scale 倍)
        self.declare_parameter('slow_button', 5)
        self.declare_parameter('slow_scale', 0.3)

        # 十字キー左右による ±90° 旋回 (+1: 反時計 +90°, -1: 時計 -90°)
        self.declare_parameter('dpad_turn_axis', 6)
        self.declare_parameter('invert_dpad_turn', False)

        # IMU ヨー角リセットボタン (-1 で無効、GUI からのリセットは常に有効)
        self.declare_parameter('reset_yaw_button', -1)

        # ヘディングホールド & 90° 旋回コントローラー設定
        self.declare_parameter('heading_hold_enabled', True)
        self.declare_parameter('kp_yaw', 3.0)
        self.declare_parameter('kd_yaw', 0.1)
        self.declare_parameter('max_yaw_rate_radps', 1.5)
        self.declare_parameter('heading_deadband_deg', 1.5)
        self.declare_parameter('turn_90_tolerance_deg', 2.0)

    def _load_parameters(self):
        self.use_field_centric = bool(self.get_parameter('use_field_centric').value)
        self.max_linear_vel_mps = float(self.get_parameter('max_linear_vel_mps').value)
        self.max_angular_vel_radps = float(self.get_parameter('max_angular_vel_radps').value)
        self.max_linear_accel_mps2 = float(self.get_parameter('max_linear_accel_mps2').value)
        self.max_linear_decel_mps2 = float(self.get_parameter('max_linear_decel_mps2').value)
        control_rate_hz = float(self.get_parameter('control_rate_hz').value)

        topics = {
            'joy': str(self.get_parameter('joy_topic').value),
            'yaw_rad': str(self.get_parameter('yaw_rad_topic').value),
            'cmd_vel': str(self.get_parameter('cmd_vel_topic').value),
            'reset_yaw': str(self.get_parameter('reset_yaw_topic').value),
            'set_fc': str(self.get_parameter('set_field_centric_topic').value),
            'fc_state': str(self.get_parameter('field_centric_state_topic').value),
            'set_hh': str(self.get_parameter('set_heading_hold_topic').value),
            'hh_state': str(self.get_parameter('heading_hold_state_topic').value),
            'slow_state': str(self.get_parameter('slow_mode_state_topic').value),
            'target_yaw': str(self.get_parameter('target_yaw_deg_topic').value),
            'turning_90': str(self.get_parameter('turning_90_state_topic').value),
            'set_cardinal': str(self.get_parameter('set_cardinal_only_topic').value),
            'cardinal_state': str(self.get_parameter('cardinal_only_state_topic').value),
        }

        self.axis_x = int(self.get_parameter('axis_x').value)
        self.axis_y = int(self.get_parameter('axis_y').value)
        self.axis_omega = int(self.get_parameter('axis_omega').value)
        self.invert_x = bool(self.get_parameter('invert_x').value)
        self.invert_y = bool(self.get_parameter('invert_y').value)
        self.invert_omega = bool(self.get_parameter('invert_omega').value)
        self.deadzone = float(self.get_parameter('deadzone').value)
        self.cardinal_only = bool(self.get_parameter('cardinal_only').value)

        self.slow_button = int(self.get_parameter('slow_button').value)
        self.slow_scale = float(self.get_parameter('slow_scale').value)
        self.dpad_turn_axis = int(self.get_parameter('dpad_turn_axis').value)
        self.invert_dpad_turn = bool(self.get_parameter('invert_dpad_turn').value)
        self.reset_yaw_button = int(self.get_parameter('reset_yaw_button').value)

        self.heading_ctrl = HeadingController(
            kp_yaw=float(self.get_parameter('kp_yaw').value),
            kd_yaw=float(self.get_parameter('kd_yaw').value),
            max_yaw_rate_radps=float(self.get_parameter('max_yaw_rate_radps').value),
            deadband_deg=float(self.get_parameter('heading_deadband_deg').value),
            turn_90_tolerance_deg=float(self.get_parameter('turn_90_tolerance_deg').value),
            heading_hold_enabled=bool(self.get_parameter('heading_hold_enabled').value),
        )
        return topics, control_rate_hz

    def _publish_status_topics(self) -> None:
        msg_fc = Bool()
        msg_fc.data = self.use_field_centric
        self.fc_state_pub.publish(msg_fc)

        msg_hh = Bool()
        msg_hh.data = self.heading_ctrl.heading_hold_enabled
        self.hh_state_pub.publish(msg_hh)

        msg_slow = Bool()
        msg_slow.data = self.slow_mode_active
        self.slow_state_pub.publish(msg_slow)

        msg_turn = Bool()
        msg_turn.data = self.heading_ctrl.is_turning_90
        self.turning_90_pub.publish(msg_turn)

        msg_cardinal = Bool()
        msg_cardinal.data = self.cardinal_only
        self.cardinal_state_pub.publish(msg_cardinal)

        if self.heading_ctrl.target_yaw_rad is not None:
            msg_ty = Float64()
            msg_ty.data = math.degrees(self.heading_ctrl.target_yaw_rad)
            self.target_yaw_pub.publish(msg_ty)

    def set_field_centric_callback(self, msg: Bool) -> None:
        self.use_field_centric = bool(msg.data)
        self._publish_status_topics()
        self.get_logger().info(
            f'Switched control mode: field_centric={self.use_field_centric}'
        )

    def set_heading_hold_callback(self, msg: Bool) -> None:
        self.heading_ctrl.set_heading_hold_enabled(bool(msg.data), self.current_yaw_rad)
        self._publish_status_topics()
        self.get_logger().info(
            f'Switched heading hold: enabled={self.heading_ctrl.heading_hold_enabled}'
        )

    def set_cardinal_only_callback(self, msg: Bool) -> None:
        self.cardinal_only = bool(msg.data)
        self._publish_status_topics()
        self.get_logger().info(
            f'Switched cardinal_only mode: enabled={self.cardinal_only}'
        )

    def on_reset_yaw_topic(self, _msg: Empty) -> None:
        """GUI やボタンから IMU ゼロリセットが要求されたときに目標角も 0° に同期する."""
        self.heading_ctrl.reset_for_imu_zero()
        if self.current_yaw_rad is not None:
            self.current_yaw_rad = 0.0
        self._publish_status_topics()

    def yaw_callback(self, msg: Float64) -> None:
        first = self.current_yaw_rad is None
        self.current_yaw_rad = float(msg.data)
        if first:
            self.heading_ctrl.target_yaw_rad = self.current_yaw_rad
            self.get_logger().info('IMU yaw received; field-centric & heading hold active.')

    def _get_axis(self, msg: Joy, index: int, invert: bool) -> float:
        if index < 0 or index >= len(msg.axes):
            return 0.0
        val = apply_deadzone(msg.axes[index], self.deadzone)
        return -val if invert else val

    def _get_dpad_dir(self, msg: Joy) -> int:
        if self.dpad_turn_axis < 0 or self.dpad_turn_axis >= len(msg.axes):
            return 0
        raw = float(msg.axes[self.dpad_turn_axis])
        if self.invert_dpad_turn:
            raw = -raw
        if raw > 0.5:
            return 1
        if raw < -0.5:
            return -1
        return 0

    def _is_button_pressed(self, msg: Joy, index: int) -> bool:
        if index < 0 or index >= len(msg.buttons):
            return False
        return msg.buttons[index] != 0

    def joy_callback(self, msg: Joy) -> None:
        self._has_joy = True

        reset_pressed = self._is_button_pressed(msg, self.reset_yaw_button)
        if reset_pressed and not self._prev_reset_pressed:
            self.reset_yaw_pub.publish(Empty())
            self.get_logger().info('Requested IMU yaw zero reset.')
        self._prev_reset_pressed = reset_pressed

        # 十字キー左(+1: 反時計 +90°) / 右(-1: 時計 -90°) の立ち上がりエッジ検出
        dpad_dir = self._get_dpad_dir(msg)
        if dpad_dir != 0 and self._prev_dpad_dir == 0:
            if self.heading_ctrl.command_turn_90(dpad_dir, self.current_yaw_rad):
                target_deg = math.degrees(self.heading_ctrl.target_yaw_rad)
                label = 'CCW +90°' if dpad_dir > 0 else 'CW -90°'
                self.get_logger().info(f'Started {label} turn -> target {target_deg:.1f} deg')
            else:
                self.get_logger().warn('90-deg turn ignored: IMU yaw not received yet.')
        self._prev_dpad_dir = dpad_dir

        # R1 押下中のみ低速モード
        self.slow_mode_active = self._is_button_pressed(msg, self.slow_button)
        scale = self.slow_scale if self.slow_mode_active else 1.0

        raw_x = self._get_axis(msg, self.axis_x, self.invert_x)
        raw_y = self._get_axis(msg, self.axis_y, self.invert_y)
        if self.cardinal_only:
            if abs(raw_x) >= abs(raw_y):
                raw_y = 0.0
            else:
                raw_x = 0.0

        self._vx_input = raw_x * self.max_linear_vel_mps * scale
        self._vy_input = raw_y * self.max_linear_vel_mps * scale
        self._omega_manual = (
            self._get_axis(msg, self.axis_omega, self.invert_omega)
            * self.max_angular_vel_radps
            * scale
        )

        self.control_step()

    def control_step(self) -> None:
        """現在のスティック入力と IMU ヨー角から /cmd_vel を計算して配信する."""
        now = time.monotonic()
        dt = min(0.1, max(0.0, now - self._last_step_time))
        self._last_step_time = now

        if not self._has_joy and not self.heading_ctrl.is_turning_90:
            return

        self._vx_cmd, self._vy_cmd = limit_linear_velocity(
            self._vx_cmd,
            self._vy_cmd,
            self._vx_input,
            self._vy_input,
            dt,
            self.max_linear_accel_mps2,
            self.max_linear_decel_mps2,
        )

        yaw_for_field = self.current_yaw_rad if self.current_yaw_rad is not None else 0.0
        if self.use_field_centric:
            vx_robot, vy_robot = field_to_robot_velocity(
                self._vx_cmd,
                self._vy_cmd,
                yaw_for_field,
            )
        else:
            vx_robot, vy_robot = self._vx_cmd, self._vy_cmd

        was_turning = self.heading_ctrl.is_turning_90
        is_translating = abs(self._vx_cmd) > 1e-6 or abs(self._vy_cmd) > 1e-6
        omega = self.heading_ctrl.compute_omega(
            self._omega_manual,
            self.current_yaw_rad,
            dt,
            is_translating=is_translating,
        )
        if was_turning and not self.heading_ctrl.is_turning_90 and abs(self._omega_manual) <= 1e-6:
            self.get_logger().info('Completed 90-deg turn.')

        twist = Twist()
        twist.linear.x = vx_robot
        twist.linear.y = vy_robot
        twist.angular.z = omega
        self.cmd_vel_pub.publish(twist)
        self._publish_status_topics()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FieldTeleopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
