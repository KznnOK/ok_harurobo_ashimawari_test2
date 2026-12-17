"""/joy と IMU ヨー角から操縦者目線(フィールド座標系)の /cmd_vel を配信する高レイヤーノード."""

from geometry_msgs.msg import Twist
from harurobo_asimawari.omni_kinematics import apply_deadzone, field_to_robot_velocity
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, Empty, Float64


class FieldTeleopNode(Node):
    """コントローラー入力を IMU ヨー角で回転変換して /cmd_vel に配信するノード."""

    def __init__(self) -> None:
        super().__init__('field_teleop_node')

        self.declare_parameter('use_field_centric', True)
        self.declare_parameter('max_linear_vel_mps', 1.0)
        self.declare_parameter('max_angular_vel_radps', 2.0)
        self.declare_parameter('joy_topic', '/joy')
        self.declare_parameter('yaw_rad_topic', '/imu/yaw_rad')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('reset_yaw_topic', '/imu/reset_yaw')
        self.declare_parameter('set_field_centric_topic', '/teleop/set_field_centric')
        self.declare_parameter('field_centric_state_topic', '/teleop/field_centric')
        self.declare_parameter('axis_x', 1)
        self.declare_parameter('axis_y', 0)
        self.declare_parameter('axis_omega', 2)
        self.declare_parameter('invert_x', False)
        self.declare_parameter('invert_y', False)
        self.declare_parameter('invert_omega', False)
        self.declare_parameter('deadzone', 0.1)
        self.declare_parameter('estop_button', -1)
        self.declare_parameter('reset_yaw_button', -1)

        self.use_field_centric = bool(self.get_parameter('use_field_centric').value)
        self.max_linear_vel_mps = float(self.get_parameter('max_linear_vel_mps').value)
        self.max_angular_vel_radps = float(self.get_parameter('max_angular_vel_radps').value)
        joy_topic = str(self.get_parameter('joy_topic').value)
        yaw_rad_topic = str(self.get_parameter('yaw_rad_topic').value)
        cmd_vel_topic = str(self.get_parameter('cmd_vel_topic').value)
        reset_yaw_topic = str(self.get_parameter('reset_yaw_topic').value)
        set_fc_topic = str(self.get_parameter('set_field_centric_topic').value)
        fc_state_topic = str(self.get_parameter('field_centric_state_topic').value)
        self.axis_x = int(self.get_parameter('axis_x').value)
        self.axis_y = int(self.get_parameter('axis_y').value)
        self.axis_omega = int(self.get_parameter('axis_omega').value)
        self.invert_x = bool(self.get_parameter('invert_x').value)
        self.invert_y = bool(self.get_parameter('invert_y').value)
        self.invert_omega = bool(self.get_parameter('invert_omega').value)
        self.deadzone = float(self.get_parameter('deadzone').value)
        self.estop_button = int(self.get_parameter('estop_button').value)
        self.reset_yaw_button = int(self.get_parameter('reset_yaw_button').value)

        self.current_yaw_rad = 0.0
        self._has_imu = False
        self._prev_reset_pressed = False

        self.cmd_vel_pub = self.create_publisher(Twist, cmd_vel_topic, 10)
        self.reset_yaw_pub = self.create_publisher(Empty, reset_yaw_topic, 10)
        self.fc_state_pub = self.create_publisher(Bool, fc_state_topic, 10)
        self.joy_sub = self.create_subscription(Joy, joy_topic, self.joy_callback, 10)
        self.yaw_sub = self.create_subscription(
            Float64,
            yaw_rad_topic,
            self.yaw_callback,
            10,
        )
        self.set_fc_sub = self.create_subscription(
            Bool,
            set_fc_topic,
            self.set_field_centric_callback,
            10,
        )
        self._publish_field_centric_state()

        self.get_logger().info(
            f'FieldTeleopNode started (field_centric={self.use_field_centric}, '
            f'cmd_vel={cmd_vel_topic})'
        )

    def _publish_field_centric_state(self) -> None:
        msg = Bool()
        msg.data = self.use_field_centric
        self.fc_state_pub.publish(msg)

    def set_field_centric_callback(self, msg: Bool) -> None:
        self.use_field_centric = bool(msg.data)
        self._publish_field_centric_state()
        self.get_logger().info(
            f'Switched control mode: field_centric={self.use_field_centric}'
        )

    def yaw_callback(self, msg: Float64) -> None:
        self.current_yaw_rad = float(msg.data)
        if not self._has_imu:
            self._has_imu = True
            self.get_logger().info('IMU yaw received; field-centric control active.')

    def _get_axis(self, msg: Joy, index: int, invert: bool) -> float:
        if index < 0 or index >= len(msg.axes):
            return 0.0
        val = apply_deadzone(msg.axes[index], self.deadzone)
        return -val if invert else val

    def _is_button_pressed(self, msg: Joy, index: int) -> bool:
        if index < 0 or index >= len(msg.buttons):
            return False
        return msg.buttons[index] != 0

    def joy_callback(self, msg: Joy) -> None:
        reset_pressed = self._is_button_pressed(msg, self.reset_yaw_button)
        if reset_pressed and not self._prev_reset_pressed:
            self.reset_yaw_pub.publish(Empty())
            self.get_logger().info('Requested IMU yaw zero reset.')
        self._prev_reset_pressed = reset_pressed

        twist = Twist()
        if self._is_button_pressed(msg, self.estop_button):
            self.cmd_vel_pub.publish(twist)
            return

        vx_in = self._get_axis(msg, self.axis_x, self.invert_x) * self.max_linear_vel_mps
        vy_in = self._get_axis(msg, self.axis_y, self.invert_y) * self.max_linear_vel_mps
        omega = (
            self._get_axis(msg, self.axis_omega, self.invert_omega)
            * self.max_angular_vel_radps
        )

        if self.use_field_centric:
            vx_robot, vy_robot = field_to_robot_velocity(vx_in, vy_in, self.current_yaw_rad)
        else:
            vx_robot, vy_robot = vx_in, vy_in

        twist.linear.x = vx_robot
        twist.linear.y = vy_robot
        twist.angular.z = omega
        self.cmd_vel_pub.publish(twist)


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
