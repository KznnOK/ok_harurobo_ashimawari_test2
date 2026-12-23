"""IMU ヨー角を使ったヘディングホールドおよび ±90° 自動旋回コントローラー."""

import math
from typing import Optional


def wrap_rad(rad: float) -> float:
    """角度 [rad] を [-pi, +pi) の範囲に正規化する."""
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


class HeadingController:
    """ヘディングホールド（向き維持）と ±90° 旋回を統合管理する制御クラス.

    - 手動旋回入力がある間は常に手動優先（90° 旋回を即キャンセルし、目標角を現在角へ追従）。
    - 手動旋回が 0 のときは、90° 旋回中またはヘディングホールド有効時に
      IMU ヨー角への PD 制御（微分は測定角ベースで微分キックを防止）で旋回角速度 [rad/s] を出力する。
    """

    def __init__(
        self,
        kp_yaw: float = 3.0,
        kd_yaw: float = 0.1,
        max_yaw_rate_radps: float = 1.5,
        deadband_deg: float = 1.5,
        turn_90_tolerance_deg: float = 2.0,
        heading_hold_enabled: bool = True,
    ) -> None:
        if kp_yaw < 0.0 or kd_yaw < 0.0:
            raise ValueError('kp_yaw and kd_yaw must be >= 0')
        if max_yaw_rate_radps <= 0.0:
            raise ValueError('max_yaw_rate_radps must be > 0')
        if deadband_deg < 0.0 or turn_90_tolerance_deg < 0.0:
            raise ValueError('deadband_deg and turn_90_tolerance_deg must be >= 0')

        self.kp_yaw = float(kp_yaw)
        self.kd_yaw = float(kd_yaw)
        self.max_yaw_rate_radps = float(max_yaw_rate_radps)
        self.deadband_rad = math.radians(float(deadband_deg))
        self.turn_90_tolerance_rad = math.radians(float(turn_90_tolerance_deg))
        self.heading_hold_enabled = bool(heading_hold_enabled)

        self.target_yaw_rad: Optional[float] = None
        self.is_turning_90: bool = False
        self._prev_yaw_rad: Optional[float] = None

    def set_heading_hold_enabled(self, enabled: bool, current_yaw_rad: Optional[float]) -> None:
        self.heading_hold_enabled = bool(enabled)
        if self.heading_hold_enabled and current_yaw_rad is not None and not self.is_turning_90:
            self.target_yaw_rad = wrap_rad(current_yaw_rad)

    def reset_for_imu_zero(self) -> None:
        """IMU ゼロリセット ('z') 時に目標角も 0 rad に同期し、不要な旋回を防ぐ."""
        self.is_turning_90 = False
        self.target_yaw_rad = 0.0
        self._prev_yaw_rad = 0.0

    def command_turn_90(self, direction: int, current_yaw_rad: Optional[float]) -> bool:
        """±90° 旋回を指示する (direction > 0: 反時計 +90°, direction < 0: 時計 -90°).

        IMU 未受信なら False を返して何もしない。
        """
        if current_yaw_rad is None or direction == 0:
            return False
        step = (math.pi / 2.0) if direction > 0 else -(math.pi / 2.0)
        base = (
            self.target_yaw_rad
            if (self.is_turning_90 and self.target_yaw_rad is not None)
            else current_yaw_rad
        )
        self.target_yaw_rad = wrap_rad(base + step)
        self.is_turning_90 = True
        return True

    def compute_omega(
        self,
        omega_manual: float,
        current_yaw_rad: Optional[float],
        dt: float,
        is_translating: bool = True,
    ) -> float:
        """手動旋回指令・現在 IMU ヨー角・経過時間 dt [s] から最終旋回角速度 [rad/s] を計算する.

        is_translating=False（スティック無操作の静止中）は、90° 自動旋回中でない限り
        ヘディングホールドを効かせず必ず 0.0 を返し、目標角を現在角へ追従させる
        （緊急停止解除直後や IMU 手動移動時の意図しない旋回を防止するため）。
        """
        if current_yaw_rad is None:
            self.is_turning_90 = False
            self._prev_yaw_rad = None
            return float(omega_manual)

        yaw = wrap_rad(float(current_yaw_rad))
        if self.target_yaw_rad is None:
            self.target_yaw_rad = yaw
            self._prev_yaw_rad = yaw
            return float(omega_manual)

        yaw_rate = 0.0
        if self._prev_yaw_rad is not None and dt > 1e-4:
            yaw_rate = wrap_rad(yaw - self._prev_yaw_rad) / dt
        self._prev_yaw_rad = yaw

        # 手動旋回が入力されている間は常に手動優先（90° 旋回も即キャンセル）
        if abs(omega_manual) > 1e-6:
            self.is_turning_90 = False
            self.target_yaw_rad = yaw
            return float(omega_manual)

        error = wrap_rad(self.target_yaw_rad - yaw)

        if self.is_turning_90:
            if abs(error) <= self.turn_90_tolerance_rad:
                self.is_turning_90 = False
                if not is_translating or not self.heading_hold_enabled:
                    if not is_translating:
                        self.target_yaw_rad = yaw
                    return 0.0
            else:
                raw_omega = self.kp_yaw * error - self.kd_yaw * yaw_rate
                return max(-self.max_yaw_rate_radps, min(self.max_yaw_rate_radps, raw_omega))

        # 静止中（並進スティック無操作）はヘディングホールドを効かせず現在角へ追従し、必ず 0.0 を返す
        if not is_translating:
            self.target_yaw_rad = yaw
            return 0.0

        if not self.heading_hold_enabled:
            self.target_yaw_rad = yaw
            return 0.0

        if abs(error) < self.deadband_rad:
            return 0.0

        raw_omega = self.kp_yaw * error - self.kd_yaw * yaw_rate
        return max(-self.max_yaw_rate_radps, min(self.max_yaw_rate_radps, raw_omega))
