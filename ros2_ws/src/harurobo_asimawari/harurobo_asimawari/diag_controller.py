"""OmniDriveNode から分離した /diag コマンド処理・診断モード連携コントローラー."""

from typing import Callable, Dict, List


class DiagCommandController:
    """/diag/cmd で受け取った診断コマンドを解釈し、通常操縦・診断ワーカーへ振り分ける."""

    def __init__(
        self,
        *,
        is_diag_active: Callable[[], bool],
        enter_diag: Callable[[], None],
        exit_diag: Callable[[], None],
        enqueue_worker: Callable[[str, Dict], None],
        clear_history: Callable[[], None],
        set_enabled_idle: Callable[[List[bool]], None],
        update_pid_idle: Callable[[float, float, float], None],
        get_default_pid: Callable[[], tuple],
    ) -> None:
        self._is_diag_active = is_diag_active
        self._enter_diag = enter_diag
        self._exit_diag = exit_diag
        self._enqueue_worker = enqueue_worker
        self._clear_history = clear_history
        self._set_enabled_idle = set_enabled_idle
        self._update_pid_idle = update_pid_idle
        self._get_default_pid = get_default_pid

    def handle(self, data: Dict) -> None:
        """診断コマンド辞書をアクションに応じて処理する."""
        action = str(data.get('action', '')).strip()
        if action == 'enter':
            self._enter_diag()
            return
        if action == 'exit':
            self._exit_diag()
            return
        if action in ('stop', 'pwm', 'vel'):
            if not self._is_diag_active():
                self._enter_diag()
            self._enqueue_worker(action, data)
            return
        if action == 'clear':
            if self._is_diag_active():
                self._enqueue_worker('clear', {})
            else:
                self._clear_history()
            return
        if action == 'enabled':
            if self._is_diag_active():
                self._enqueue_worker('enabled', data)
            else:
                flags = data.get('enabled', [])
                self._set_enabled_idle([bool(x) for x in flags])
            return
        if action == 'pid':
            if self._is_diag_active():
                self._enqueue_worker('pid', data)
            else:
                def_p, def_i, def_d = self._get_default_pid()
                kp = float(data.get('p', def_p))
                ki = float(data.get('i', def_i))
                kd = float(data.get('d', def_d))
                self._update_pid_idle(kp, ki, kd)
