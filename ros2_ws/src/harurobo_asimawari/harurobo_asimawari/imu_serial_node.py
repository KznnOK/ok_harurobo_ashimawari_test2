"""ESP32-S3 + BNO055 の CSV シリアル出力を受信し、ヨー角トピックを配信する ROS 2 ノード."""

from dataclasses import dataclass
import math
import threading
import time
from typing import Optional

import rclpy
from rclpy.node import Node
import serial
from std_msgs.msg import Empty, Float64, Int32, String


@dataclass(frozen=True)
class ImuSample:
    """ESP32-S3 から受信した 1 サンプルの IMU データ."""

    timestamp_ms: int
    yaw_deg: float
    yaw_unwrapped_deg: float
    pitch_deg: float
    roll_deg: float
    status: int


def parse_imu_csv_line(line: str) -> Optional[ImuSample]:
    """ESP32-S3 からの 1 行をパースする.

    期待形式:
      timestamp_ms,yaw_deg,yaw_unwrapped_deg,pitch_deg,roll_deg,status
    デバッグ行('# ...')・ヘッダー行・不正行は None を返す。
    """
    text = line.strip()
    if not text or text.startswith('#') or text.startswith('timestamp_ms'):
        return None

    parts = text.split(',')
    if len(parts) != 6:
        return None

    try:
        timestamp_ms = int(parts[0])
        yaw_deg = float(parts[1])
        yaw_unwrapped_deg = float(parts[2])
        pitch_deg = float(parts[3])
        roll_deg = float(parts[4])
        status = int(parts[5])
    except ValueError:
        return None

    if not all(
        math.isfinite(v)
        for v in (yaw_deg, yaw_unwrapped_deg, pitch_deg, roll_deg)
    ):
        return None

    return ImuSample(
        timestamp_ms=timestamp_ms,
        yaw_deg=yaw_deg,
        yaw_unwrapped_deg=yaw_unwrapped_deg,
        pitch_deg=pitch_deg,
        roll_deg=roll_deg,
        status=status,
    )


class ImuSerialNode(Node):
    """ESP32-S3 (BNO055) シリアル受信 & ヨー角リセットノード."""

    def __init__(self, start_serial_thread: bool = True) -> None:
        super().__init__('imu_serial_node')

        self.declare_parameter('serial_port', '/dev/ttyACM0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('yaw_sign', 1.0)
        self.declare_parameter('yaw_deg_topic', '/imu/yaw_deg')
        self.declare_parameter('yaw_rad_topic', '/imu/yaw_rad')
        self.declare_parameter('status_topic', '/imu/status')
        self.declare_parameter('raw_line_topic', '/imu/raw_line')
        self.declare_parameter('reset_yaw_topic', '/imu/reset_yaw')
        self.declare_parameter('set_yaw_sign_topic', '/imu/set_yaw_sign')

        self.serial_port = str(self.get_parameter('serial_port').value)
        self.baudrate = int(self.get_parameter('baudrate').value)
        self.yaw_sign = float(self.get_parameter('yaw_sign').value)
        yaw_deg_topic = str(self.get_parameter('yaw_deg_topic').value)
        yaw_rad_topic = str(self.get_parameter('yaw_rad_topic').value)
        status_topic = str(self.get_parameter('status_topic').value)
        raw_line_topic = str(self.get_parameter('raw_line_topic').value)
        reset_yaw_topic = str(self.get_parameter('reset_yaw_topic').value)
        set_yaw_sign_topic = str(self.get_parameter('set_yaw_sign_topic').value)

        self.yaw_deg_pub = self.create_publisher(Float64, yaw_deg_topic, 10)
        self.yaw_rad_pub = self.create_publisher(Float64, yaw_rad_topic, 10)
        self.status_pub = self.create_publisher(Int32, status_topic, 10)
        self.raw_line_pub = self.create_publisher(String, raw_line_topic, 10)
        self.reset_sub = self.create_subscription(
            Empty,
            reset_yaw_topic,
            self.reset_yaw_callback,
            10,
        )
        self.yaw_sign_sub = self.create_subscription(
            Float64,
            set_yaw_sign_topic,
            self.set_yaw_sign_callback,
            10,
        )

        self._serial_lock = threading.Lock()
        self._ser: Optional[serial.Serial] = None
        self._running = False
        self._thread: Optional[threading.Thread] = None

        if start_serial_thread:
            self._running = True
            self._thread = threading.Thread(target=self._read_loop, daemon=True)
            self._thread.start()

        self.get_logger().info(
            f'ImuSerialNode started (port={self.serial_port}, '
            f'baudrate={self.baudrate}, yaw_sign={self.yaw_sign})'
        )

    def publish_sample(self, sample: ImuSample) -> None:
        """パース済みサンプルに yaw_sign を適用して各トピックへ配信する."""
        yaw_deg = sample.yaw_deg * self.yaw_sign
        yaw_rad = math.radians(yaw_deg)

        msg_deg = Float64()
        msg_deg.data = yaw_deg
        self.yaw_deg_pub.publish(msg_deg)

        msg_rad = Float64()
        msg_rad.data = yaw_rad
        self.yaw_rad_pub.publish(msg_rad)

        msg_status = Int32()
        msg_status.data = sample.status
        self.status_pub.publish(msg_status)

    def set_yaw_sign_callback(self, msg: Float64) -> None:
        self.yaw_sign = -1.0 if msg.data < 0.0 else 1.0
        self.get_logger().info(f'Updated IMU yaw_sign to {self.yaw_sign:+.1f}')

    def reset_yaw_callback(self, _msg: Empty) -> None:
        """ESP32-S3 へ 'z' を送り、現在の向きを 0 度にリセットする."""
        with self._serial_lock:
            if self._ser is None or not self._ser.is_open:
                self.get_logger().warn('Cannot reset yaw: serial port is not open.')
                return
            try:
                self._ser.write(b'z')
                self._ser.flush()
                self.get_logger().info("Sent 'z' to IMU board to reset yaw zero.")
            except serial.SerialException as exc:
                self.get_logger().warn(f'Failed to send yaw reset command: {exc}')

    def _close_serial(self) -> None:
        with self._serial_lock:
            if self._ser is not None:
                try:
                    self._ser.close()
                except serial.SerialException:
                    pass
                self._ser = None

    def _read_loop(self) -> None:
        warned_disconnect = False
        while self._running:
            if self._ser is None or not self._ser.is_open:
                try:
                    ser = serial.Serial(self.serial_port, self.baudrate, timeout=0.1)
                    with self._serial_lock:
                        self._ser = ser
                    self.get_logger().info(f'Connected to IMU serial port: {self.serial_port}')
                    warned_disconnect = False
                except serial.SerialException as exc:
                    if not warned_disconnect:
                        self.get_logger().warn(
                            f'Waiting for IMU serial port {self.serial_port}: {exc}'
                        )
                        warned_disconnect = True
                    time.sleep(1.0)
                    continue

            try:
                raw = self._ser.readline()
            except serial.SerialException as exc:
                self.get_logger().warn(f'IMU serial read error: {exc}')
                self._close_serial()
                time.sleep(0.5)
                continue

            if not raw:
                continue

            line = raw.decode('utf-8', errors='ignore').strip()
            if not line:
                continue
            raw_msg = String()
            raw_msg.data = line
            self.raw_line_pub.publish(raw_msg)
            if line.startswith('#'):
                self.get_logger().debug(f'IMU: {line}')
                continue

            sample = parse_imu_csv_line(line)
            if sample is not None:
                self.publish_sample(sample)

    def shutdown_serial(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        self._close_serial()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ImuSerialNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_serial()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
