"""harurobo_asimawari パッケージ全体で共有するデフォルト設定定数."""

from typing import List

# 実測確定済み CAN ID 順: [FL(左前), RL(左後), RR(右後), FR(右前)]
DEFAULT_MOTOR_IDS: List[int] = [0x052, 0x050, 0x051, 0x053]
DEFAULT_MOTOR_ROT_DIRS: List[int] = [0, 0, 0, 0]
DEFAULT_WHEEL_VEL_SIGNS: List[float] = [1.0, 1.0, 1.0, 1.0]

# 速度 PID・前送りゲイン (0x050 の同定値を 4 輪共通ベースとして設定)
DEFAULT_VEL_PID_P_SCALAR: float = 40.711
DEFAULT_VEL_PID_I_SCALAR: float = 4138.3
DEFAULT_VEL_PID_D_SCALAR: float = 0.0

DEFAULT_VEL_PID_P: List[float] = [DEFAULT_VEL_PID_P_SCALAR] * 4
DEFAULT_VEL_PID_I: List[float] = [DEFAULT_VEL_PID_I_SCALAR] * 4
DEFAULT_VEL_PID_D: List[float] = [DEFAULT_VEL_PID_D_SCALAR] * 4
DEFAULT_FF_VEL_GAIN: List[float] = [0.0] * 4
DEFAULT_FF_ACC_GAIN: List[float] = [0.0] * 4

# 4 輪オムニ車体パラメータ (45° X配置・CAD 実測値)
DEFAULT_WHEEL_ANGLES_DEG: List[float] = [45.0, 135.0, 225.0, 315.0]
DEFAULT_WHEEL_RADIUS_M: float = 0.0625
DEFAULT_ROBOT_RADIUS_M: float = 0.258
DEFAULT_GEAR_RATIO: float = 1.0
DEFAULT_MAX_WHEEL_RPS: float = 3.0
DEFAULT_IDLE_STOP_DELAY_SEC: float = 0.5
