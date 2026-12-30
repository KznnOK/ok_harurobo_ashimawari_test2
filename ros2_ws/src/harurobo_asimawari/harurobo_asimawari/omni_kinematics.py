"""4輪オムニ足回りの逆運動学・フィールド座標変換・スティック入力補正."""

import math
from typing import List, Sequence, Tuple


def apply_deadzone(value: float, deadzone: float) -> float:
    """スティック入力の微小なズレを 0 にし、残りの範囲を [-1.0, 1.0] に滑らかに再マップする."""
    clamped = max(-1.0, min(1.0, float(value)))
    if deadzone <= 0.0:
        return clamped
    if deadzone >= 1.0 or abs(clamped) < deadzone:
        return 0.0
    sign = 1.0 if clamped > 0.0 else -1.0
    return sign * (abs(clamped) - deadzone) / (1.0 - deadzone)


def field_to_robot_velocity(
    vx_field: float,
    vy_field: float,
    yaw_rad: float,
) -> Tuple[float, float]:
    """操縦者目線(フィールド座標系)の並進速度を、ロボット座標系の並進速度へ変換する.

    座標系 (ROS 標準 REP-103):
      - +vx_field: 操縦者から見て前方 [m/s]
      - +vy_field: 操縦者から見て左方向 [m/s]
      - +yaw_rad:  フィールド前方から反時計回りに測ったロボットの現在の向き [rad]
    """
    cos_y = math.cos(yaw_rad)
    sin_y = math.sin(yaw_rad)
    vx_robot = vx_field * cos_y + vy_field * sin_y
    vy_robot = -vx_field * sin_y + vy_field * cos_y
    return vx_robot, vy_robot


def limit_linear_velocity(
    cur_vx: float,
    cur_vy: float,
    target_vx: float,
    target_vy: float,
    dt: float,
    max_accel_mps2: float,
    max_decel_mps2: float,
) -> Tuple[float, float]:
    """2D 並進速度の変化率（加速度・減速度）を制限し、急発進・急停止の揺れを抑える.

    max_accel_mps2 / max_decel_mps2 が 0 以下のときはその方向の制限を無効化する。
    """
    if dt <= 0.0:
        return cur_vx, cur_vy
    dvx = target_vx - cur_vx
    dvy = target_vy - cur_vy
    dv = math.hypot(dvx, dvy)
    if dv <= 1e-9:
        return target_vx, target_vy

    cur_speed = math.hypot(cur_vx, cur_vy)
    target_speed = math.hypot(target_vx, target_vy)
    is_decelerating = target_speed < cur_speed - 1e-6
    limit = max_decel_mps2 if is_decelerating else max_accel_mps2
    if limit <= 0.0:
        return target_vx, target_vy

    max_step = limit * dt
    if dv <= max_step:
        return target_vx, target_vy
    scale = max_step / dv
    return cur_vx + dvx * scale, cur_vy + dvy * scale


class OmniKinematics:
    """4輪オムニ（任意配置角対応）の逆運動学計算クラス.

    座標系は ROS 標準 (REP-103):
      - +x: ロボット前方 [m/s]
      - +y: ロボット左方向 [m/s]
      - +omega: 上から見て反時計回りの旋回 [rad/s]

    各車輪の取り付け角 theta_i [deg] は +x 軸から反時計回りに測る。
    車輪の正転方向はロボット中心から見て反時計回りの接線方向 (-sin(theta_i), cos(theta_i)) とする。
    """

    def __init__(
        self,
        wheel_angles_deg: Sequence[float],
        wheel_radius_m: float,
        robot_radius_m: float,
        gear_ratio: float = 1.0,
        max_wheel_rps: float = 5.0,
    ) -> None:
        if len(wheel_angles_deg) == 0:
            raise ValueError('wheel_angles_deg must not be empty')
        if wheel_radius_m <= 0.0:
            raise ValueError('wheel_radius_m must be > 0')
        if robot_radius_m <= 0.0:
            raise ValueError('robot_radius_m must be > 0')
        if gear_ratio <= 0.0:
            raise ValueError('gear_ratio must be > 0')
        if max_wheel_rps <= 0.0:
            raise ValueError('max_wheel_rps must be > 0')

        self.wheel_angles_rad = [math.radians(a) for a in wheel_angles_deg]
        self.wheel_radius_m = float(wheel_radius_m)
        self.robot_radius_m = float(robot_radius_m)
        self.gear_ratio = float(gear_ratio)
        self.max_wheel_rps = float(max_wheel_rps)
        self._wheel_circumference = 2.0 * math.pi * self.wheel_radius_m

    def compute_wheel_rps(self, vx: float, vy: float, omega: float) -> List[float]:
        """目標ボディ速度 (vx [m/s], vy [m/s], omega [rad/s]) から各モーターの目標速度 [rps] を返す."""
        wheel_rps: List[float] = []
        for theta in self.wheel_angles_rad:
            v_tangent = (
                -vx * math.sin(theta)
                + vy * math.cos(theta)
                + self.robot_radius_m * omega
            )
            rps = (v_tangent / self._wheel_circumference) * self.gear_ratio
            wheel_rps.append(rps)

        max_abs = max(abs(r) for r in wheel_rps)
        if max_abs > self.max_wheel_rps:
            scale = self.max_wheel_rps / max_abs
            wheel_rps = [r * scale for r in wheel_rps]

        return wheel_rps


def forward_kinematics_x_omni_rps(
    wheel_rps: Sequence[float],
    wheel_radius_m: float,
    robot_radius_m: float,
    gear_ratio: float = 1.0,
) -> Tuple[float, float, float, float]:
    """4輪 X配置 [FL(45°), RL(135°), RR(225°), FR(315°)] の各輪 [rps] から順運動学を計算する.

    戻り値: (vx [m/s], vy [m/s], omega [rad/s], slip_residual [m/s])
    """
    if len(wheel_rps) != 4:
        raise ValueError('wheel_rps must have 4 elements [FL, RL, RR, FR]')
    circumference = 2.0 * math.pi * wheel_radius_m
    v_fl, v_rl, v_rr, v_fr = [(r / gear_ratio) * circumference for r in wheel_rps]

    inv_2sqrt2 = 1.0 / (2.0 * math.sqrt(2.0))
    vx = inv_2sqrt2 * (-v_fl - v_rl + v_rr + v_fr)
    vy = inv_2sqrt2 * (v_fl - v_rl - v_rr + v_fr)
    omega = (v_fl + v_rl + v_rr + v_fr) / (4.0 * robot_radius_m)
    slip = 0.25 * (v_fl - v_rl + v_rr - v_fr)
    return vx, vy, omega, slip
