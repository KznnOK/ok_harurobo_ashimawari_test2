#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
WS_DIR="${REPO_ROOT}/ros2_ws"

# 引数に can_interface:=virtual が含まれる場合は can0 初期化をスキップ
USE_VIRTUAL=0
HAS_IMU_PORT_ARG=0
for arg in "$@"; do
    case "$arg" in
        can_interface:=virtual) USE_VIRTUAL=1 ;;
        imu_port:=*)            HAS_IMU_PORT_ARG=1 ;;
    esac
done

echo "=== 春ロボ 2026 足回り 起動スクリプト ==="

if [ "$USE_VIRTUAL" -eq 0 ]; then
    if ! ip link show can0 >/dev/null 2>&1; then
        echo "[ERROR] can0 が見つかりません。"
        echo "  WSL2 の場合は先に Windows PowerShell で scripts/attach_wsl_usb.ps1 を実行してください。"
        echo "  実機なしで画面だけ確認したい場合: $0 can_interface:=virtual use_imu:=false use_joy:=false"
        exit 1
    fi

    echo "[INFO] can0 を 1 Mbps / txqueuelen 1000 で立ち上げます..."
    sudo ip link set can0 down 2>/dev/null || true
    sudo ip link set can0 type can bitrate 1000000
    sudo ip link set can0 txqueuelen 1000
    sudo ip link set can0 up
    echo "[OK]   can0 UP"
else
    echo "[INFO] 仮想 CAN モード (can_interface:=virtual) で起動します。"
fi

# IMU シリアルポートの自動検出 (/dev/ttyACM0 -> /dev/ttyUSB0)
EXTRA_ARGS=()
if [ "$HAS_IMU_PORT_ARG" -eq 0 ]; then
    if [ -e /dev/ttyACM0 ]; then
        echo "[OK]   IMU ポート検出: /dev/ttyACM0"
        EXTRA_ARGS+=("imu_port:=/dev/ttyACM0")
    elif [ -e /dev/ttyUSB0 ]; then
        echo "[OK]   IMU ポート検出: /dev/ttyUSB0"
        EXTRA_ARGS+=("imu_port:=/dev/ttyUSB0")
    else
        echo "[WARN] IMU シリアルポート (/dev/ttyACM0, /dev/ttyUSB0) が見つかりません（接続後に自動再接続します）。"
    fi
fi

# DualShock 4 検出確認
if [ -e /dev/input/js0 ]; then
    echo "[OK]   コントローラー検出: /dev/input/js0"
else
    echo "[WARN] /dev/input/js0 が見つかりません（コントローラー未接続、または未アタッチ）。"
fi

# ROS 2 環境読み込み (setup.bash 内の未定義変数対策で set +u)
set +u
source /opt/ros/humble/setup.bash
if [ ! -f "${WS_DIR}/install/setup.bash" ]; then
    echo "[ERROR] ${WS_DIR}/install/setup.bash がありません。先に colcon build を実行してください。"
    exit 1
fi
source "${WS_DIR}/install/setup.bash"
set -u

echo ""
echo "=== Web GUI URL ==="
echo "  2D ビジュアライザ : http://localhost:8765/"
echo "  4輪同時診断ツール : http://localhost:8765/diag"
echo "  終了方法          : Ctrl + C"
echo ""

exec ros2 launch harurobo_asimawari omni_drive.launch.py "${EXTRA_ARGS[@]}" "$@"
