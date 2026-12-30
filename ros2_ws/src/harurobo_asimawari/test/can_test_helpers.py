"""仮想 CAN テスト用の共通フレーム取得・デコードヘルパー."""

import struct
from typing import List

import can


def drain_frames(rx_bus: can.BusABC, timeout: float = 0.05) -> List[can.Message]:
    """受信キューに残っている CAN フレームをすべて取り出す."""
    frames: List[can.Message] = []
    while True:
        msg = rx_bus.recv(timeout=timeout)
        if msg is None:
            break
        frames.append(msg)
        timeout = 0.005
    return frames


def decode_4byte_value(data: bytes) -> float:
    """ah_python_can の 4 バイト固定小数点 (1000 倍 int32) を float へ復元する."""
    raw = struct.unpack('<i', bytes(data[1:5]))[0]
    return raw / 1000.0
