"""4輪同時に PWM / 速度制御を送り、4輪のエンコーダー速度・位置を同時比較する Web 診断ノード."""

import collections
import http.server
import json
import os
import queue
import socketserver
import threading
import time
from typing import Dict, List, Optional

from ah_python_lib import ah_python_can as ahcan
from ament_index_python.packages import get_package_share_directory
import can
import rclpy
from rclpy.node import Node

CURRENT_POS_ADDR = 4
CURRENT_VEL_ADDR = 5
READ_TIMEOUT = 0.008
LATE_REPLY_GUARD = 0.004
POLL_SLEEP = 0.005
HISTORY_MAXLEN = 300


class WheelDiagState:
    """4輪の同時計測値・履歴・制御状態をスレッドセーフに保持する."""

    def __init__(
        self,
        motor_ids: List[int],
        motor_rot_dirs: List[int],
        vel_pid_p: List[float],
        vel_pid_i: List[float],
        vel_pid_d: List[float],
        ff_vel_gain: List[float],
        ff_acc_gain: List[float],
    ) -> None:
        self.lock = threading.Lock()
        self.motor_ids = list(motor_ids)
        self.motor_rot_dirs = list(motor_rot_dirs)
        self.vel_pid_p = list(vel_pid_p)
        self.vel_pid_i = list(vel_pid_i)
        self.vel_pid_d = list(vel_pid_d)
        self.ff_vel_gain = list(ff_vel_gain)
        self.ff_acc_gain = list(ff_acc_gain)

        n = len(self.motor_ids)
        self.mode = 'stop'  # 'stop' | 'pwm' | 'vel'
        self.target_pwm = 0.0
        self.target_vel = 0.0
        self.enabled = [True] * n

        self.pos_deg: List[Optional[float]] = [None] * n
        self.vel_rps: List[Optional[float]] = [None] * n
        self.vel_windows = [collections.deque(maxlen=25) for _ in range(n)]
        self.rx_ok_count = [0] * n
        self.rx_miss_count = [0] * n
        self.history: collections.deque = collections.deque(maxlen=HISTORY_MAXLEN)
        self.start_time = time.monotonic()
        self.last_poll_hz = 0.0
        self._poll_times: collections.deque = collections.deque(maxlen=40)
        self.status_message = '待機中（停止モード）'

    def record_sample(
        self,
        now: float,
        positions: List[Optional[float]],
        velocities: List[Optional[float]],
    ) -> None:
        with self.lock:
            self._poll_times.append(now)
            if len(self._poll_times) >= 2:
                span = self._poll_times[-1] - self._poll_times[0]
                if span > 0.0:
                    self.last_poll_hz = (len(self._poll_times) - 1) / span

            for i, (p, v) in enumerate(zip(positions, velocities)):
                self.pos_deg[i] = p
                self.vel_rps[i] = v
                if v is not None:
                    self.vel_windows[i].append(v)
                    self.rx_ok_count[i] += 1
                else:
                    self.rx_miss_count[i] += 1

            t_rel = round(now - self.start_time, 3)
            self.history.append({
                't': t_rel,
                'pos': [round(p, 2) if p is not None else None for p in positions],
                'vel': [round(v, 3) if v is not None else None for v in velocities],
                'goal_vel': round(self.target_vel, 3) if self.mode == 'vel' else None,
            })

    def clear_history(self) -> None:
        with self.lock:
            self.history.clear()
            for w in self.vel_windows:
                w.clear()
            self.start_time = time.monotonic()

    def set_status(self, message: str) -> None:
        with self.lock:
            self.status_message = message

    def snapshot(self) -> Dict:
        with self.lock:
            avgs: List[Optional[float]] = []
            active_avgs: List[float] = []
            for i, w in enumerate(self.vel_windows):
                if len(w) > 0:
                    avg = sum(w) / len(w)
                    avgs.append(round(avg, 3))
                    if self.enabled[i]:
                        active_avgs.append(avg)
                else:
                    avgs.append(None)

            spread_rps = None
            spread_pct = None
            if len(active_avgs) >= 2:
                vmin = min(active_avgs)
                vmax = max(active_avgs)
                spread_rps = round(vmax - vmin, 3)
                mean_abs = sum(abs(v) for v in active_avgs) / len(active_avgs)
                if mean_abs > 0.05:
                    spread_pct = round(((vmax - vmin) / mean_abs) * 100.0, 1)

            return {
                'mode': self.mode,
                'target_pwm': self.target_pwm,
                'target_vel': self.target_vel,
                'enabled': list(self.enabled),
                'motor_ids': [f'0x{mid:03X}' for mid in self.motor_ids],
                'rot_dirs': list(self.motor_rot_dirs),
                'pid': {
                    'p': list(self.vel_pid_p),
                    'i': list(self.vel_pid_i),
                    'd': list(self.vel_pid_d),
                },
                'pos_deg': [round(p, 2) if p is not None else None for p in self.pos_deg],
                'vel_rps': [round(v, 3) if v is not None else None for v in self.vel_rps],
                'avg_vel_rps': avgs,
                'rx_ok': list(self.rx_ok_count),
                'rx_miss': list(self.rx_miss_count),
                'spread_rps': spread_rps,
                'spread_pct': spread_pct,
                'poll_hz': round(self.last_poll_hz, 1),
                'status_message': self.status_message,
                'history': list(self.history),
            }


class CanDiagWorker:
    """単一スレッドで 4 輪への指令送信とエンコーダー速度・位置のラウンドロビン読み出しを行う."""

    def __init__(self, bus: can.BusABC, state: WheelDiagState) -> None:
        self.bus = bus
        self.state = state
        self.cmd_queue: queue.Queue = queue.Queue()
        self.running = False
        self._thread: Optional[threading.Thread] = None
        self._last_goal_resend = 0.0

    def start(self) -> None:
        while True:
            try:
                self.cmd_queue.get_nowait()
            except queue.Empty:
                break
        self.running = True
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self.running = False
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    def enqueue(self, action: str, payload: Optional[Dict] = None) -> None:
        self.cmd_queue.put((action, payload or {}))

    def _flush_rx(self) -> None:
        while self.bus.recv(timeout=0.0) is not None:
            pass

    def _safe_call(self, func, *args) -> None:
        try:
            func(*args, self.bus)
        except can.CanError as exc:
            self.state.set_status(f'CAN送信エラー: {exc}')

    def _request_value(self, can_id: int, addr: int) -> Optional[float]:
        self._flush_rx()
        try:
            if addr == CURRENT_POS_ADDR:
                ahcan.send_read_pos_instruction(can_id, self.bus)
            else:
                ahcan.send_read_vel_instruction(can_id, self.bus)
        except can.CanError as exc:
            self.state.set_status(f'読み出し要求エラー ({hex(can_id)}): {exc}')
            return None

        deadline = time.monotonic() + READ_TIMEOUT
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                time.sleep(LATE_REPLY_GUARD)
                self._flush_rx()
                return None
            try:
                reply_id, raw = ahcan.receive_frame(remaining, self.bus)
            except (can.CanError, IndexError) as exc:
                self.state.set_status(f'CAN受信エラー ({hex(can_id)}): {exc}')
                return None
            if reply_id == can_id and raw is not None:
                return raw / 1000.0

    def poll_once(self) -> None:
        """4 輪すべての現在位置・現在速度を順番に 1 周読み出して状態を更新する."""
        positions: List[Optional[float]] = []
        velocities: List[Optional[float]] = []
        with self.state.lock:
            motor_ids = list(self.state.motor_ids)

        for mid in motor_ids:
            pos = self._request_value(mid, CURRENT_POS_ADDR)
            vel = self._request_value(mid, CURRENT_VEL_ADDR)
            positions.append(pos)
            velocities.append(vel)

        self.state.record_sample(time.monotonic(), positions, velocities)

    def _apply_stop(self) -> None:
        with self.state.lock:
            self.state.mode = 'stop'
            self.state.target_pwm = 0.0
            self.state.target_vel = 0.0
            motor_ids = list(self.state.motor_ids)
        for mid in motor_ids:
            self._safe_call(ahcan.set_stop_mode, mid)
            time.sleep(0.002)
        self.state.set_status('全4輪 停止モード')

    def _apply_pwm_mode(self, pwm: float) -> None:
        pwm = max(-1000.0, min(1000.0, float(pwm)))
        with self.state.lock:
            was_pwm = self.state.mode == 'pwm'
            self.state.mode = 'pwm'
            self.state.target_pwm = pwm
            motor_ids = list(self.state.motor_ids)
            rot_dirs = list(self.state.motor_rot_dirs)
            enabled = list(self.state.enabled)

        if not was_pwm:
            # 既知仕様対策: 停止モードでも前回 goal_pwm が残るため、必ず 0 を送ってから PWM モードへ
            for mid, rdir in zip(motor_ids, rot_dirs):
                self._safe_call(ahcan.set_stop_mode, mid)
                time.sleep(0.002)
                self._safe_call(ahcan.set_motor_rot_dir, mid, rdir)
                time.sleep(0.002)
                self._safe_call(ahcan.set_goal_pwm, mid, 0.0)
                time.sleep(0.002)
                self._safe_call(ahcan.set_pwm_mode, mid)
                time.sleep(0.002)
            time.sleep(0.02)

        for mid, is_on in zip(motor_ids, enabled):
            val = pwm if is_on else 0.0
            self._safe_call(ahcan.set_goal_pwm, mid, val)
            time.sleep(0.002)
        self._last_goal_resend = time.monotonic()
        self.state.set_status(f'4輪同時 PWM 直出し中: {pwm:+.0f}')

    def _apply_vel_mode(self, vel_rps: float) -> None:
        vel_rps = max(-5.0, min(5.0, float(vel_rps)))
        if abs(vel_rps) <= 1e-6:
            self._apply_stop()
            return
        with self.state.lock:
            was_vel = self.state.mode == 'vel'
            enabled = list(self.state.enabled)
            if not any(enabled):
                drop_to_stop = True
            else:
                drop_to_stop = False
                self.state.mode = 'vel'
                self.state.target_vel = vel_rps
                motor_ids = list(self.state.motor_ids)
                rot_dirs = list(self.state.motor_rot_dirs)
                ps = list(self.state.vel_pid_p)
                is_ = list(self.state.vel_pid_i)
                ds = list(self.state.vel_pid_d)
                ff_vs = list(self.state.ff_vel_gain)
                ff_as = list(self.state.ff_acc_gain)

        if drop_to_stop:
            self._apply_stop()
            return

        if not was_vel:
            for mid, rdir, kp, ki, kd, fv, fa in zip(
                motor_ids, rot_dirs, ps, is_, ds, ff_vs, ff_as
            ):
                self._safe_call(ahcan.set_motor_rot_dir, mid, rdir)
                time.sleep(0.002)
                self._safe_call(ahcan.set_vel_pid_gain, mid, kp, ki, kd)
                time.sleep(0.004)
                self._safe_call(ahcan.set_ff_gain, mid, fv, fa)
                time.sleep(0.004)
                self._safe_call(ahcan.set_enc_vel_mode, mid)
                time.sleep(0.002)
            time.sleep(0.02)

        for mid, is_on in zip(motor_ids, enabled):
            val = vel_rps if is_on else 0.0
            self._safe_call(ahcan.set_goal_vel, mid, val)
            time.sleep(0.002)
        self._last_goal_resend = time.monotonic()
        self.state.set_status(f'4輪同時 速度制御中: {vel_rps:+.2f} rps')

    def _apply_pid(self, kp: float, ki: float, kd: float) -> None:
        with self.state.lock:
            n = len(self.state.motor_ids)
            self.state.vel_pid_p = [kp] * n
            self.state.vel_pid_i = [ki] * n
            self.state.vel_pid_d = [kd] * n
            motor_ids = list(self.state.motor_ids)
        for mid in motor_ids:
            self._safe_call(ahcan.set_vel_pid_gain, mid, kp, ki, kd)
            time.sleep(0.004)
        self.state.set_status(f'全4輪 PID 更新: P={kp}, I={ki}, D={kd}')

    def _resend_current_goal(self) -> None:
        now = time.monotonic()
        if now - self._last_goal_resend < 0.1:
            return
        self._last_goal_resend = now
        with self.state.lock:
            mode = self.state.mode
            pwm = self.state.target_pwm
            vel = self.state.target_vel
            motor_ids = list(self.state.motor_ids)
            enabled = list(self.state.enabled)
        if mode == 'pwm':
            for mid, is_on in zip(motor_ids, enabled):
                self._safe_call(ahcan.set_goal_pwm, mid, pwm if is_on else 0.0)
        elif mode == 'vel':
            for mid, is_on in zip(motor_ids, enabled):
                self._safe_call(ahcan.set_goal_vel, mid, vel if is_on else 0.0)

    def _process_queue(self) -> None:
        while True:
            try:
                action, payload = self.cmd_queue.get_nowait()
            except queue.Empty:
                return
            if action == 'stop':
                self._apply_stop()
            elif action == 'pwm':
                self._apply_pwm_mode(float(payload.get('value', 0.0)))
            elif action == 'vel':
                self._apply_vel_mode(float(payload.get('value', 0.0)))
            elif action == 'enabled':
                flags = payload.get('enabled', [])
                with self.state.lock:
                    if len(flags) == len(self.state.enabled):
                        self.state.enabled = [bool(x) for x in flags]
                    mode = self.state.mode
                    pwm = self.state.target_pwm
                    vel = self.state.target_vel
                if mode == 'pwm':
                    self._apply_pwm_mode(pwm)
                elif mode == 'vel':
                    self._apply_vel_mode(vel)
            elif action == 'pid':
                self._apply_pid(
                    float(payload.get('p', 40.711)),
                    float(payload.get('i', 4138.3)),
                    float(payload.get('d', 0.0)),
                )
            elif action == 'clear':
                self.state.clear_history()

    def _run(self) -> None:
        self._apply_stop()
        while self.running:
            self._process_queue()
            self._resend_current_goal()
            self.poll_once()
            time.sleep(POLL_SLEEP)
        self._apply_stop()


class _ThreadedHTTPServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


class WheelDiagNode(Node):
    """4輪同時比較診断 Web アプリノード (http://localhost:8766)."""

    def __init__(
        self,
        bus: Optional[can.BusABC] = None,
        start_http_server: bool = True,
        start_worker: bool = True,
        http_port: Optional[int] = None,
    ) -> None:
        super().__init__('wheel_diag_node')

        self.declare_parameter('can_interface', 'socketcan')
        self.declare_parameter('can_channel', 'can0')
        self.declare_parameter('http_host', '0.0.0.0')
        self.declare_parameter('http_port', 8766)
        self.declare_parameter('motor_ids', [0x050, 0x051, 0x052, 0x053])
        self.declare_parameter('motor_rot_dirs', [0, 0, 0, 0])
        self.declare_parameter('vel_pid_p', [40.711, 40.711, 40.711, 40.711])
        self.declare_parameter('vel_pid_i', [4138.3, 4138.3, 4138.3, 4138.3])
        self.declare_parameter('vel_pid_d', [0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('ff_vel_gain', [0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('ff_acc_gain', [0.0, 0.0, 0.0, 0.0])

        can_interface = str(self.get_parameter('can_interface').value)
        can_channel = str(self.get_parameter('can_channel').value)
        self.http_host = str(self.get_parameter('http_host').value)
        self.http_port = int(self.get_parameter('http_port').value) if http_port is None else int(http_port)

        self.state = WheelDiagState(
            motor_ids=[int(v) for v in self.get_parameter('motor_ids').value],
            motor_rot_dirs=[int(v) for v in self.get_parameter('motor_rot_dirs').value],
            vel_pid_p=[float(v) for v in self.get_parameter('vel_pid_p').value],
            vel_pid_i=[float(v) for v in self.get_parameter('vel_pid_i').value],
            vel_pid_d=[float(v) for v in self.get_parameter('vel_pid_d').value],
            ff_vel_gain=[float(v) for v in self.get_parameter('ff_vel_gain').value],
            ff_acc_gain=[float(v) for v in self.get_parameter('ff_acc_gain').value],
        )

        if bus is not None:
            self.bus = bus
            self._owns_bus = False
        else:
            self.bus = can.Bus(interface=can_interface, channel=can_channel)
            self._owns_bus = True

        self.worker = CanDiagWorker(self.bus, self.state)
        if start_worker:
            self.worker.start()

        self._server: Optional[_ThreadedHTTPServer] = None
        self._http_thread: Optional[threading.Thread] = None
        if start_http_server:
            web_dir = self._resolve_web_dir()
            self._server = _ThreadedHTTPServer(
                (self.http_host, self.http_port),
                self._make_handler(web_dir),
            )
            self._http_thread = threading.Thread(
                target=self._server.serve_forever,
                daemon=True,
            )
            self._http_thread.start()
            self.get_logger().info(
                f'WheelDiagNode started: http://localhost:{self.http_port} '
                f'(CAN={can_interface}:{can_channel})'
            )

    @staticmethod
    def _resolve_web_dir() -> str:
        try:
            share_dir = get_package_share_directory('harurobo_asimawari')
            candidate = os.path.join(share_dir, 'web')
            if os.path.isdir(candidate):
                return candidate
        except Exception:
            pass
        return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'web')

    def _make_handler(self, web_dir: str):
        node = self

        class Handler(http.server.SimpleHTTPRequestHandler):
            def __init__(self, *args, **kwargs):
                super().__init__(*args, directory=web_dir, **kwargs)

            def log_message(self, format, *args):
                pass

            def do_GET(self):
                if self.path == '/api/diag':
                    body = json.dumps(node.state.snapshot(), ensure_ascii=False).encode('utf-8')
                    self.send_response(200)
                    self.send_header('Content-Type', 'application/json; charset=utf-8')
                    self.send_header('Cache-Control', 'no-store')
                    self.end_headers()
                    self.wfile.write(body)
                    return
                if self.path in ('/', '/index.html'):
                    self.path = '/wheel_diag.html'
                return super().do_GET()

            def do_POST(self):
                length = int(self.headers.get('Content-Length', '0'))
                raw = self.rfile.read(length) if length > 0 else b'{}'
                try:
                    data = json.loads(raw.decode('utf-8'))
                except json.JSONDecodeError:
                    self.send_response(400)
                    self.end_headers()
                    return

                if self.path == '/api/stop':
                    node.worker.enqueue('stop')
                elif self.path == '/api/pwm':
                    node.worker.enqueue('pwm', {'value': data.get('value', 0.0)})
                elif self.path == '/api/vel':
                    node.worker.enqueue('vel', {'value': data.get('value', 0.0)})
                elif self.path == '/api/enabled':
                    node.worker.enqueue('enabled', {'enabled': data.get('enabled', [])})
                elif self.path == '/api/pid':
                    node.worker.enqueue('pid', data)
                elif self.path == '/api/clear':
                    node.worker.enqueue('clear')
                else:
                    self.send_response(404)
                    self.end_headers()
                    return

                self.send_response(200)
                self.send_header('Content-Type', 'application/json')
                self.end_headers()
                self.wfile.write(b'{"ok":true}')

        return Handler

    def shutdown_all(self) -> None:
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._server = None
        if self._http_thread is not None:
            self._http_thread.join(timeout=1.0)
            self._http_thread = None
        self.worker.stop()
        if self._owns_bus:
            self.bus.shutdown()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WheelDiagNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_all()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
