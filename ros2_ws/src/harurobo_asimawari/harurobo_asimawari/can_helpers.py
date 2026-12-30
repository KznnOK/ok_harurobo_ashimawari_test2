"""ah_python_can を安全に呼び出す共通 CAN 送信ヘルパー."""

import time
from typing import Callable, Optional, Sequence

from ah_python_lib import ah_python_can as ahcan
import can


def send_can_with_retry(
    func: Callable,
    *args,
    retries: int = 3,
    retry_sleep: float = 0.01,
    on_error: Optional[Callable[[can.CanError], None]] = None,
) -> bool:
    """CAN 送信キューが一時的に満杯 (ENOBUFS) でも即死しないよう短時間リトライする."""
    for attempt in range(retries):
        try:
            func(*args)
            return True
        except can.CanError as exc:
            if attempt < retries - 1:
                time.sleep(retry_sleep)
            elif on_error is not None:
                on_error(exc)
    return False


def configure_motor_vel_params(
    bus: can.BusABC,
    motor_id: int,
    rot_dir: int,
    kp: float,
    ki: float,
    kd: float,
    ff_vel: float,
    ff_acc: float,
    call_can: Callable[..., bool],
) -> None:
    """1 輪分の回転方向・速度 PID ゲイン・前送りゲインを順番に送信する."""
    call_can(ahcan.set_motor_rot_dir, motor_id, rot_dir, bus)
    time.sleep(0.002)
    call_can(ahcan.set_vel_pid_gain, motor_id, kp, ki, kd, bus)
    time.sleep(0.005)
    call_can(ahcan.set_ff_gain, motor_id, ff_vel, ff_acc, bus)
    time.sleep(0.005)


def send_stop_all(
    bus: can.BusABC,
    motor_ids: Sequence[int],
    call_can: Callable[..., bool],
    inter_frame_sleep: float = 0.002,
) -> None:
    """全モーターへ stop_mode を送信する."""
    for motor_id in motor_ids:
        call_can(ahcan.set_stop_mode, motor_id, bus)
        if inter_frame_sleep > 0.0:
            time.sleep(inter_frame_sleep)
