"""Web ビジュアライザ用の共通 HTTP サーバー・静的ファイル解決ヘルパー."""

import http.server
import os
import socketserver

from ament_index_python.packages import get_package_share_directory


class ThreadedHTTPServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    """リクエストごとにデーモンスレッドで処理する HTTPServer."""

    daemon_threads = True
    allow_reuse_address = True


def resolve_web_dir(package_name: str = 'harurobo_asimawari') -> str:
    """インストール先または開発ソースツリーから web/ ディレクトリを解決する."""
    try:
        share_dir = get_package_share_directory(package_name)
        candidate = os.path.join(share_dir, 'web')
        if os.path.isdir(candidate):
            return candidate
    except Exception:
        pass
    return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'web')
