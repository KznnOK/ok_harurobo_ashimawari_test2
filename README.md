# harurobo2026_asimawari

春ロボ 2026 向けの **4 輪オムニ（45° X 配置・DC モーター版）足回りテスト用 ROS 2 ワークスペース** です。
`ah_robocon_libs` を低レイヤー通信・モーター制御基盤として利用し、高レイヤー側で **コントローラー操縦・IMU による操縦者視点（フィールド座標系）変換・4 輪オムニ逆運動学・2D Web ビジュアライザ** を実装しています。

---

## 1. 全体構成（アーキテクチャ）

PC（Ubuntu 22.04 / WSL2 / Khadas）上の ROS 2 ノード群と、モーター制御用 ESP32・IMU 用 ESP32-S3 の役割を以下のように分離しています。

```text
┌─────────────────────────── PC / Khadas (ROS 2 Humble) ───────────────────────────┐
│                                                                                   │
│  DualShock 4 ──→ [joy_node] ──(/joy)──────────────────────┐                       │
│                                                           ▼                       │
│  ESP32-S3    ──(USB Serial CSV)──→ [imu_serial_node] ─→ [field_teleop_node]       │
│  (BNO055)                          ▲ (/imu/yaw_rad)       │ (/cmd_vel)            │
│                                    │ (/imu/reset_yaw)     ▼                       │
│                                    │                [omni_drive_node]             │
│  Browser ◀──(HTTP :8765)── [web_visualizer_node] ◀──(/wheel_rps, /imu/*, /joy)    │
│                                                           │                       │
└───────────────────────────────────────────────────────────┼───────────────────────┘
                                                            │ USB-CAN (1 Mbps)
                                                            │ 目標速度 [rps] / PIDゲイン / モード
                                                            ▼
┌─────────────────────────── ESP32 (ah_robocon_libs) ──────────────────────────────┐
│  dc_motor_ctrl                                                                    │
│  - 10 ms 周期でエンコーダーから現在速度 [rps] を計測                                │
│  - PC から受信した速度 PID ゲインと目標速度 [rps] で速度型 PID を計算               │
│  - モータードライバへ PWM を出力して DC モーター 4 輪を駆動                         │
└───────────────────────────────────────────────────────────────────────────────────┘
```

### ROS 2 トピック一覧

| トピック名 | メッセージ型 | 配信元 | 購読先 | 内容 |
|---|---|---|---|---|
| `/joy` | `sensor_msgs/Joy` | `joy_node` | `field_teleop_node`, `web_visualizer_node` | コントローラーのスティック・ボタン入力 |
| `/imu/yaw_deg` | `std_msgs/Float64` | `imu_serial_node` | — (確認用) | 相対ヨー角 `[deg]`（`yaw_sign` 適用後） |
| `/imu/yaw_rad` | `std_msgs/Float64` | `imu_serial_node` | `field_teleop_node`, `web_visualizer_node` | 相対ヨー角 `[rad]` |
| `/imu/status` | `std_msgs/Int32` | `imu_serial_node` | `web_visualizer_node` | BNO055 キャリブレーション状態 (`0`〜`3`) |
| `/imu/raw_line` | `std_msgs/String` | `imu_serial_node` | `web_visualizer_node` | ESP32-S3 からの最新シリアル出力行 |
| `/imu/reset_yaw` | `std_msgs/Empty` | `field_teleop_node`, `web_visualizer_node` | `imu_serial_node` | ESP32-S3 へ `'z'` を送り 0° リセット |
| `/imu/set_yaw_sign` | `std_msgs/Float64` | `web_visualizer_node` | `imu_serial_node` | IMU ヨー角符号 (`+1.0` / `-1.0`) の切替 |
| `/teleop/field_centric` | `std_msgs/Bool` | `field_teleop_node` | `web_visualizer_node` | 現在の操縦モード（操縦者視点 / 機体視点） |
| `/teleop/set_field_centric` | `std_msgs/Bool` | `web_visualizer_node` | `field_teleop_node` | 操縦モードのリアルタイム切替 |
| `/cmd_vel` | `geometry_msgs/Twist` | `field_teleop_node` | `omni_drive_node`, `web_visualizer_node` | ロボット座標系の目標速度 `(vx, vy, omega)` |
| `/wheel_rps` | `std_msgs/Float64MultiArray` | `omni_drive_node` | `web_visualizer_node` | 4 輪の目標速度 `[FL, RL, RR, FR]` `[rps]` |

---

## 2. 使用しているライブラリ（`ah_robocon_libs` の利用箇所）

本プロジェクトでは `sushiAH/ah_robocon_libs` を `ros2_ws/src/ah_robocon_libs` へシンボリックリンク配置して利用しています。

| `ah_robocon_libs` 内の対象 | 役割・本プロジェクトでの使い方 |
|---|---|
| `ros2/ah_python_lib_ros_pkg`<br>(`ah_python_lib.ah_python_can`, `can_resend`) | `omni_drive_node` から CAN フレームを送信する Python API として使用。`start_resend()` による自動再送（目標値 50 ms 周期・設定値 1 秒周期）を利用 |
| `firmware/apps/dc_motor_ctrl` | モーター制御側 ESP32 のファームウェア。PC からの速度指令を受け、10 ms 周期でエンコーダー速度 PID 制御を実行（コード改変なしで利用） |
| `tools/can_gui` | 各モーターの通信確認、正 PWM に対するエンコーダー増加向き（`motor_rot_dir`）の確認、速度ステップ応答波形の確認に使用 |
| `tools/pid_tuner` | モーター `0x050` の開ループステップ応答同定・SIMC 則による速度 PID ゲイン自動決定に使用 |

### `omni_drive_node` が呼び出す `ah_python_can` 関数と順序

1. **起動時（`__init__` → `_init_motors`）**
   - `can.Bus(interface=..., channel=...)` で SocketCAN（またはテスト用 `virtual`）バスを開く
   - `ahcan.start_resend(bus)` でバックグラウンド自動再送スレッドを開始
   - 4 モーター（`0x050`〜`0x053`）それぞれに以下の順で初期設定を送信
     1. `ahcan.set_motor_rot_dir(id, rot_dir, bus)` — 回転方向設定
     2. `ahcan.set_vel_pid_gain(id, kp, ki, kd, bus)` — 速度 PID ゲイン設定
     3. `ahcan.set_ff_gain(id, ff_vel, ff_acc, bus)` — 前送りゲイン設定
     4. `ahcan.set_enc_vel_mode(id, bus)` — エンコーダー速度制御モードへ切替
   - 20 ms 待機後、初期目標速度 `0.0 rps` を全輪へ送信
2. **動作中（`/cmd_vel` 受信時）**
   - 4 輪オムニ逆運動学で計算した各輪の目標速度 `[rps]` を `ahcan.set_goal_vel(id, rps, bus)` で送信
3. **終了時（`Ctrl+C` → `shutdown_can`）**
   - 全輪へ `ahcan.set_stop_mode(id, bus)` を送信し、100 ms 待機後に `ahcan.stop_resend()` → `bus.shutdown()` で終了

※ PID ゲインの**計算**は低レイヤー（ESP32）で行い、ゲインの**保存と起動時送信**は高レイヤー（PC 側 `omni_drive.yaml` + `omni_drive_node`）が担います（ESP32 は電源断で設定を忘れるため）。

---

## 3. ディレクトリ構成とコードの内容

```text
harurobo2026_asimawari/
├── .gitignore
├── README.md
└── ros2_ws/
    └── src/
        ├── ah_robocon_libs -> ~/ah_robocon_libs/ros2   # セットアップ時に作成するシンボリックリンク
        └── harurobo_asimawari/
            ├── package.xml
            ├── setup.py
            ├── setup.cfg
            ├── resource/harurobo_asimawari
            ├── config/
            │   └── omni_drive.yaml             # 全ノード共通パラメータ
            ├── launch/
            │   └── omni_drive.launch.py        # joy + IMU + teleop + CANドライバ + Web GUI 一括起動
            ├── web/
            │   └── index.html                  # 2D 姿勢・移動ビジュアライザ UI (HTML5 Canvas)
            ├── harurobo_asimawari/
            │   ├── __init__.py
            │   ├── omni_kinematics.py          # 逆運動学・順運動学・フィールド座標変換・デッドゾーン
            │   ├── imu_serial_node.py          # ESP32-S3 (BNO055) USB シリアル CSV 受信ノード
            │   ├── field_teleop_node.py        # /joy + IMU ヨー角 → /cmd_vel 高レイヤー操縦ノード
            │   ├── omni_drive_node.py          # /cmd_vel → 4輪逆運動学 → ah_python_can 送信ノード
            │   └── web_visualizer_node.py      # 2D Web ビジュアライザ用 HTTP サーバー内蔵ノード
            └── test/
                └── test_omni_kinematics.py     # 運動学・CSVパース・仮想CANフレーム送信の単体テスト
```

### 各モジュールの仕様

#### `omni_kinematics.py`
- **`apply_deadzone(value, deadzone)`**：スティック入力の微小なブレを `0.0` とし、残り区間を `[-1.0, 1.0]` に連続再マップ。
- **`field_to_robot_velocity(vx_field, vy_field, yaw_rad)`**：操縦者目線（フィールド座標系）の速度をロボット座標系へ回転変換。
  ```text
  vx_robot =  vx_field * cos(yaw) + vy_field * sin(yaw)
  vy_robot = -vx_field * sin(yaw) + vy_field * cos(yaw)
  ```
- **`OmniKinematics.compute_wheel_rps(vx, vy, omega)`**：ROS 標準座標系（前 `+x`、左 `+y`、反時計回り `+omega`）から 4 輪の目標速度 `[rps]` を算出。
  ```text
  v_i = -vx * sin(theta_i) + vy * cos(theta_i) + R * omega
  n_i = (v_i / (2 * pi * r)) * gear_ratio
  ```
  いずれかの車輪が `max_wheel_rps` を超える場合は、進行方向が曲がらないよう全 4 輪を同じ比率でスケーリングします。
- **`forward_kinematics_x_omni_rps(wheel_rps, r, R, gear_ratio)`**：4 輪速度 `[FL, RL, RR, FR]` から順運動学で推定機体速度 `(vx, vy, omega)` と拘束残差 `slip` を算出（Web ビジュアライザ用）。

#### `imu_serial_node.py`
- ESP32-S3 + BNO055 が出力する 115200 baud・約 50 Hz の CSV 形式（`timestamp_ms,yaw_deg,yaw_unwrapped_deg,pitch_deg,roll_deg,status`）を受信し、`/imu/yaw_deg`・`/imu/yaw_rad`・`/imu/status`・`/imu/raw_line` を配信。
- `/imu/reset_yaw` を受け取るとシリアル経由で `'z'` を送信し、現在向きを新しい 0° にリセット。
- ポート未接続・切断時はバックグラウンドスレッドで 1 秒ごとに自動再接続します。

#### `field_teleop_node.py`
- `/joy` のスティック入力を最大速度（`max_linear_vel_mps`, `max_angular_vel_radps`）へスケーリングし、`use_field_centric=true` のときは `/imu/yaw_rad` でフィールド座標→ロボット座標へ変換して `/cmd_vel` へ配信。
- 非常停止ボタン（`estop_button`）および IMU 正面ゼロリセットボタン（`reset_yaw_button`）に対応。

#### `omni_drive_node.py`
- `/cmd_vel` を受けて `OmniKinematics` で 4 輪の目標速度 `[rps]` を求め、`ah_python_can` 経由で CAN 送信。
- 送信間隔と `can.CanError` 時の短時間リトライを備え、現在送信中の 4 輪速度を 20 Hz で `/wheel_rps` へ配信。
- **自動アイドル停止**（`idle_stop_delay_sec: 0.5`）：全輪 `0.0 rps` の状態が 0.5 秒続くと自動で `stop_mode` へ移行して待機時の残留 PWM・発熱を防ぎ、次の操縦入力で即座に `enc_vel_mode` へ自動復帰。

#### `web_visualizer_node.py` + `web/index.html`
- Python 標準ライブラリ（`http.server`）のみで動作する 2D ビジュアライザ（追加の外部パッケージ不要）。
- ブラウザ（既定 `http://localhost:8765`）で 2D 姿勢・移動軌跡・4 輪速度ベクトル・IMU Yaw / キャリブ状態・`/joy` 入力・順運動学の拘束残差をリアルタイム表示。
- 画面ボタンから「操縦者視点 ⇄ 機体視点」「IMU 正面ゼロリセット (`z`)」「IMU 符号反転 (`+1 / -1`)」「位置リセット」を操作可能。

---

## 4. 車輪配置・主要パラメータ（`config/omni_drive.yaml`）

### 車輪配置と CAN ID（45° X 配置）

```text
           前 (+x: ESP32側)
  0x052(/) ───── 0x053(\)
     │               │
     │   ロボット     │
     │               │
  0x050(\) ───── 0x051(/)
          後 (-x: エアシリ側)
```

| 配列順 | CAN ID | `wheel_angles_deg` | 位置 | 正転 (`+rps`) 時の機体作用 |
|---|---|---|---|---|
| 0 | `0x052` | `45.0°` | FL（左前：IMU〜ESP32） | 反時計回り（左旋回）方向 |
| 1 | `0x050` | `135.0°` | RL（左後：IMU〜エアシリ） | 反時計回り（左旋回）方向 |
| 2 | `0x051` | `225.0°` | RR（右後：エアシリ〜リポ） | 反時計回り（左旋回）方向 |
| 3 | `0x053` | `315.0°` | FR（右前：ESP32〜リポ） | 反時計回り（左旋回）方向 |

### 現在の確定・ベースパラメータ

| 項目 | 値 | 備考 |
|---|---|---|
| `wheel_radius_m` | `0.0625` m | 直径 125 mm オムニホイール |
| `robot_radius_m` | `0.258` m | CAD 実測値（対向中心距離 516.32 mm） |
| `gear_ratio` | `1.0` | エンコーダー車輪軸基準 |
| `max_wheel_rps` | `3.0` rps | 1 輪あたり速度上限 |
| `vel_pid_p` / `i` / `d` | `40.711` / `4138.3` / `0.0` | `0x050` の `pid_tuner` 自動調整結果を 4 輪共通ベースに設定 |
| `ff_vel_gain` / `ff_acc_gain` | `0.0` / `0.0` | 速度制御は前送りなしでオーバーシュート 2.5%・整定 155 ms |
| `axis_x` / `axis_y` / `axis_omega` | `1` / `0` / `2` | DualShock 4（左スティック上下・左右、右スティック左右） |

---

## 5. セットアップ・ビルド・起動方法

### 前提環境
- Ubuntu 22.04（ネイティブ / Khadas / WSL2）
- ROS 2 Humble
- `~/ah_robocon_libs` が取得済みであること

### 初回セットアップとビルド

```bash
# 依存パッケージの導入
sudo apt update
sudo apt install -y ros-humble-joy python3-can python3-serial can-utils

# シリアルポート権限の付与（初回のみ・再ログインで有効）
sudo usermod -aG dialout $USER

# ah_robocon_libs の ROS 2 パッケージをシンボリックリンク配置
ln -s ~/ah_robocon_libs/ros2 ~/robocon/harurobo2026_asimawari/ros2_ws/src/ah_robocon_libs

# ビルド
cd ~/robocon/harurobo2026_asimawari/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### 起動手順（実機接続時）

#### かんたん起動（スクリプト使用）

1. **WSL2 を使う場合のみ：Windows PowerShell で USB 機器を一括アタッチ**
   ※ 初回のみ、未共有（`Not shared`）の機器を管理者 PowerShell で `usbipd bind --busid <番号>` してください（2回目以降は不要）。Khadas に直接繋ぐ場合もこの手順は不要です。
   ```powershell
   powershell -ExecutionPolicy Bypass -File "\\wsl.localhost\Ubuntu-22.04\home\ubuntu\robocon\harurobo2026_asimawari\scripts\attach_wsl_usb.ps1"
   ```
2. **WSL2 / Khadas ターミナルで一括起動**（`can0` 立ち上げ・IMU/コントローラー検出・ROS 2 起動を自動実行）
   ```bash
   ~/robocon/harurobo2026_asimawari/scripts/start_real.sh
   ```
3. **ブラウザを開く**
   - **2D ビジュアライザ（通常操縦・ヘディングホールド ON/OFF）**：`http://localhost:8765/`
   - **4輪同時診断ツール（PWM / 速度制御・エンコーダー同時比較）**：`http://localhost:8765/diag`（2D ビジュアライザ右上のリンクからも遷移可能）
   - Khadas へ移行後は `localhost` を `<KhadasのIP>` に置き換えます。

#### 手動で 1 ステップずつ起動する場合

1. **CAN インターフェース（`can0`）の立ち上げ**
   ```bash
   sudo ip link set can0 down 2>/dev/null
   sudo ip link set can0 type can bitrate 1000000
   sudo ip link set can0 txqueuelen 1000
   sudo ip link set can0 up
   ```
2. **全ノード一括起動（IMU あり + Web GUI あり）**
   ```bash
   cd ~/robocon/harurobo2026_asimawari/ros2_ws
   source /opt/ros/humble/setup.bash
   source install/setup.bash
   ros2 launch harurobo_asimawari omni_drive.launch.py imu_port:=/dev/ttyACM0
   ```

#### Launch 引数の例（`start_real.sh` の後ろにそのまま渡せます）
- IMU なしでコントローラーのみ試す：`./scripts/start_real.sh use_imu:=false`
- Web GUI を無効にする：`./scripts/start_real.sh use_web_gui:=false`
- 実機 CAN なしで画面だけ確認する：`./scripts/start_real.sh can_interface:=virtual use_joy:=false use_imu:=false`

---

## 6. 単体テスト

逆運動学・順運動学・フィールド座標変換・IMU CSV パース・仮想 CAN バスでのフレーム送信シーケンスを PC 単体で検証できます。

```bash
cd ~/robocon/harurobo2026_asimawari/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 -m unittest discover -s src/harurobo_asimawari/test -v
```
