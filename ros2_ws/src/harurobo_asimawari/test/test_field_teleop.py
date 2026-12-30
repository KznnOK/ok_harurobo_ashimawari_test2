"""FieldTeleopNode の操縦モード・90°旋回・斜め禁止モードの単体テスト."""

import math
import unittest

from harurobo_asimawari.field_teleop_node import FieldTeleopNode
import rclpy
from sensor_msgs.msg import Joy
from std_msgs.msg import Float64


class TestFieldTeleop(unittest.TestCase):

    def test_field_teleop_slow_mode_dpad_turn90_and_cardinal_only(self):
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

            # 押しっぱなしでは再発火しない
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

            # cardinal_only=True のときは斜め入力が大きい方の 1 軸のみになる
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


if __name__ == '__main__':
    unittest.main()
