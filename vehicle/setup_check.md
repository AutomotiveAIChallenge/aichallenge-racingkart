# Racing Kart 走行前セットアップ確認

## 概要

このドキュメントは、racing_kart_interface実行前およびrun-full-system実行前の確認項目をまとめています。
過去の実験記録から抽出した問題点を予防的にチェックできます。

## 自動チェックスクリプト

チェックは **起動前（preflight）**・**driver / zenoh 起動後（driver）**・**Autoware 起動後（autoware）** の3フェーズに分かれています。右上の運営 TUI が preflight と driver、左上の参加者 TUI が autoware を担当します。

```bash
# 起動前チェックのみ（driver/autoware を起動する前に実行）
./setup_check.sh --phase preflight

# driver / zenoh 起動後（Autoware 停止中でも実行可能）
./setup_check.sh --phase driver

# Autoware 起動後
./setup_check.sh --phase autoware

# 互換用: driver と autoware の両方を確認
./setup_check.sh --phase runtime

# 全チェック（既定。スタック起動中に実行。設定更新・IMU 計測は含まない）
./setup_check.sh

# ログファイル出力付き実行
./setup_check.sh --log

# ヘルプ表示
./setup_check.sh --help
```

`Makefile` からの呼び出し:

| ターゲット | フェーズ |
| --- | --- |
| `make autoware-driver-zenoh-rosbag` | 起動前に `--phase preflight`（runtime は別途実行） |
| `make setup-vehicle` | `--phase all`（runtime を含むため **スタック起動中** に実行する） |

`make autoware-driver-zenoh-rosbag` は preflight が fail すると起動を中断します。
TUI では前提未達を `?` で表示し、Enter による操作は妨げません。運営 TUI の新規起動時に preflight を自動実行します。

## チェック項目

セクション番号は表示順に振られるため、実行したフェーズごとに 1 から連番になります。

### preflight: 1. ハードウェアデバイス確認

#### CANインターフェース
```bash
# 手動確認コマンド
ip link show can0
ip -details link show can0
```

**期待する結果:**
- ✅ `CAN interface can0 is UP`
- ❌ `CAN interface can0 not found` → ハードウェア接続確認
- ❌ `CAN interface can0 exists but not UP` → `sudo ip link set can0 up type can bitrate 1000000`

#### VCU（Vehicle Control Unit）
```bash
# 手動確認コマンド
ls -la /dev/vcu/
test -e /dev/vcu/usb && echo "VCU OK" || echo "VCU NG"
```

**期待する結果:**
- ✅ `VCU directory exists: /dev/vcu`
- ✅ `VCU USB device exists: /dev/vcu/usb`
- ❌ `VCU directory missing` → VCU物理接続確認

#### GNSS・RTK
```bash
# 手動確認コマンド
ls -la /dev/gnss* /dev/ttyACM1* 2>/dev/null
ls -la /dev/gnss/usb
```

**期待する結果:**
- ✅ `GNSS serial devices found`
- ✅ `GNSS symlink exists: /dev/gnss/usb` (optional)
- ⚠️ `No GNSS serial devices found`

---

### preflight: 2. ネットワーク・通信確認

#### インターネット接続
```bash
# 手動確認コマンド
ping -c 3 8.8.8.8
ip route get 8.8.8.8
getent hosts zenoh.dev.aichallenge-board.jsae.or.jp
```

#### Zenohサーバー疎通
```bash
# 手動確認コマンド
export VEHICLE_ID=A6  # ECU-RK-06 の例
timeout 5 bash -c "echo >/dev/tcp/zenoh.dev.aichallenge-board.jsae.or.jp/7450"
nc -zv zenoh.dev.aichallenge-board.jsae.or.jp 7450
```

**期待する結果:**
- ✅ `Internet connectivity (8.8.8.8)`
- ✅ `Internet route available`
- ✅ `DNS resolution works`
- ✅ `Zenoh endpoint connectivity (A6: zenoh.dev.aichallenge-board.jsae.or.jp:7450)`

---

### preflight: 3. Docker・環境確認

#### Docker基本確認
```bash
# 手動確認コマンド
docker ps
docker images
docker compose -f ../docker-compose.yml ps
```

#### Dockerイメージ確認
**期待する結果:**
- ✅ `Racing kart interface image: ghcr.io/automotiveaichallenge/racing_kart_interface:latest (2025-08-25 10:30:45 +0900 JST)`
- ✅ `Aichallenge dev image: aichallenge-2025-dev-t4tanaka:latest (2025-08-24 15:22:11 +0900 JST)`

#### 環境変数
```bash
# 手動確認コマンド
echo $XAUTHORITY
```

**期待する結果:**
- ✅ `XAUTHORITY is set: /home/user/.Xauthority`
- ⚠️ `XAUTHORITY not set` → `export XAUTHORITY=~/.Xauthority`

---

### preflight: 4. 既知問題予防チェック

#### past_log.mdからの予防項目

**バッテリー管理注意**
- ⚠️ `Remember: Check battery level manually (display values unreliable)`

**GNSS Fix推奨事項**
- ℹ️ `Recommendation: Wait outside for GNSS Fix before driving`
- ℹ️ `Recommendation: Check Fix status reaches ~80% before starting`

---

### preflight: 5. 実行準備確認

#### リポジトリ状態
```bash
# 手動確認コマンド
git rev-parse --show-toplevel
git branch --show-current
```

**期待する結果:**
- ✅ `docker-compose.yml exists at repo root: ...`（存在する場合のみ）
- ℹ️ `Current git branch: experiment`

---

### driver: 1. 起動後ハードウェア通信確認

CANが実際に通信しているかを見ます。エラーフレームが出ていれば配線・終端・ビットレート・モータ電源を疑います。

```bash
# 手動確認コマンド
ip link show can0
ip -details -statistics link show can0
candump -ta -e can0
```

**期待する結果:**
- ✅ `CAN interface can0 is UP`
- ✅ `CAN interface can0 state is ERROR-ACTIVE`
- ✅ `CAN traffic observed: 1234 frames, 12 IDs, no error frames`
- ❌ `CAN error frames observed during sample: ...` → モータ/コントローラ電源、CAN-H/CAN-L配線、終端、ビットレート確認
- ❌ `No CAN traffic observed in 3s` → VCU状態とモータ/コントローラ電源確認

環境変数 `CAN_IFACE` / `CAN_SAMPLE_SEC` / `CAN_MIN_FRAMES` で対象と閾値を変更できます。

---

### driver: 2. 起動後Dockerサービス確認

```bash
# 手動確認コマンド
docker compose -f ../docker-compose.yml ps --services --filter status=running
```

**期待する結果:**
- ✅ `Required compose services are running: driver zenoh`
- ℹ️ `rosbag` は必須サービスに含めない（記録するかどうかは運営が都度決める）
- ❌ `Required compose services not running: zenoh` → 該当サービスのログを確認

---

### driver: 3. GNSS/RTK状態確認

`driver` コンテナ内で `/sensing/gnss/navpvt` の `flags` を読み、RTKの状態を判定します。
`ros-humble-ublox-msgs` が入っていないと型解決に失敗するため `packages.txt` に含めています。

```bash
# 手動確認コマンド
docker compose -f ../docker-compose.yml exec -T driver bash -lc \
  'source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash &&
   ros2 topic echo /sensing/gnss/navpvt --once --field flags'
```

**期待する結果:**
- ✅ `GNSS RTK fixed: NavPVT flags=131`
- ⚠️ `GNSS RTK float: NavPVT flags=67` → ichimilのアカウント/状態、補正データ接続、上空視界を確認。fixedになるまで待つ
- ❌ それ以外 → **fixedを確認するまで自動走行を開始しない**

待ち時間は `GNSS_NAVPVT_TIMEOUT_SEC` で変更できます。

---

### driver: 4. ROS topic出力確認

`driver` コンテナで主要トピックにメッセージが出ているかを確認します。
`/vehicle/status/*` の発行元も driver なので、Autoware が停止中でも確認できます。
`docker compose up` 直後はまだ出ていないことがあるため、1トピックあたり `ROS_TOPIC_RETRY` 回まで再試行します。

**確認するトピック:**

| コンテナ | トピック |
| --- | --- |
| `driver` | `/racing_kart/vcu/status`, `/racing_kart/steer/status`, `/racing_kart/brake/status`, `/racing_kart/sd/joy` |
| `driver` | `/sensing/imu/imu_raw`（受信確認のみ） |
| `driver` | `/racing_kart/vcu/command`, `/racing_kart/steer/command`, `/racing_kart/brake/command` |
| `driver` | `/vehicle/status/velocity_status`, `/vehicle/status/steering_status`, `/vehicle/status/gear_status`, `/vehicle/status/actuation_status` |

**期待する結果:**
- ✅ `VCU status: /racing_kart/vcu/status`
- ❌ `Raw IMU: no message on /sensing/imu/imu_raw within 4s x 2` → driver のログ・IMU の接続を確認

`ROS_TOPIC_TIMEOUT_SEC`（1回あたりの待ち秒数）と `ROS_TOPIC_RETRY`（試行回数）で調整できます。

---

### autoware: 起動後のサービス・制御指令確認

ホスト全体の稼働コンテナを確認します。現在の Compose project の `autoware`・`driver`・`zenoh`
が各1つ起動していれば正常です。必須サービスの不足は失敗にします。
追加コンテナや同じサービスの重複起動は、コンテナ名を表示して警告にします。
監視用の `make autoware-bash`、rosbag、別 project、Compose 管理外のコンテナも警告対象です。
警告だけなら終了コードは0で、コンテナを停止・削除することはありません。停止済みコンテナは対象外です。

続けて `autoware` コンテナ内で次のトピックの受信を確認します。

- `/control/command/control_cmd`（運転モードセレクタの出力。車両に届く最終の指令）
- `/control/command/actuation_cmd`（`control_cmd` を受けたときにだけ出るので、変換ノードまで届いていることが分かる）
- `/control/manual_controller/joy`（参加者の joy。参加者 PC で joy と zenoh を起動している必要がある）
- `/control/control_mode_selector/manual/control_cmd`（手動コントローラの指令）

実車では運転モードセレクタが手動モードで起動し、参加者が joy の Y を押して自動に切り替えるまで走り出しません。
そのため、参加者の joy が車両に届いていることを走行前の必須条件として確認します。

最後に `/control/control_mode_selector/auto/control_cmd` の `longitudinal` を受信し、`acceleration > 0` を確認します。
これは自動側のコントローラ（mpc など）が運転モードセレクタに出している指令です。加速度の値を表示し、
ゼロ以下、値の欠落・不正、未受信の場合は失敗にします。
`ROS_TOPIC_TIMEOUT_SEC`（デフォルト4秒）・`ROS_TOPIC_RETRY`（デフォルト2回）を使って再試行します。
車両に届く `/control/command/control_cmd` は、セレクタが手動モードの間は手動コントローラの指令になるので、
値の確認には使いません。確認対象は自動走行の加速指令で、車両に届いている指令の値、実ペダルの踏み込み、
車両の加速を測るものではありません。合格していても、参加者が自動に切り替えるまで車両は走り出しません。

CAN・GNSS・IMU・車両 status の検査は呼び出しません。
制御指令の生成には車両側の入力が必要なため、運営側の確認を済ませてから実行します。

- ✅ `autoware: aichallenge-autoware-1`
- ⚠️ `Additional running container: team-old-autoware-1 (...)`
- ⚠️ `Multiple running containers for autoware: ...`
- ❌ `Required compose services not running: driver`
- ❌ `Control command: no message on /control/command/control_cmd within 4s x 2` → Autoware の起動状況とログを確認
- ❌ `Participant joy input: no message on /control/manual_controller/joy within 4s x 2` → 参加者 PC の joy と zenoh の起動を確認
- ✅ `Autoware accelerator command: acceleration=0.7`
- ❌ `Autoware accelerator command: acceleration=0.0 (expected acceleration > 0; 2 attempts)`

Zenoh はコンテナ稼働を driver / autoware フェーズ、接続先への TCP 疎通を preflight で確認します。
Zenoh セッションの接続成立を直接検査する項目はありません。Joy 受信には送信側の起動も必要です。

### map・IMU バイアスの適用は Autoware 起動前

Autoware 停止中の TUI `Update the accel/brake maps and IMU bias` で、共通 accel/brake map と
`vehicle/.calibration/<VEHICLE_ID>/imu_bias.yaml` の保存値を、参加者の承認後だけ適用します。
ビルド済みの設定を更新し、次の起動から反映します。当日の IMU 計測は行いません。
どのチェックフェーズにも設定の上書き・IMU バイアス計測・承認入力はありません。
詳細は [設定の適用手順](calibration.md) を参照してください。

---

## 出力例

### preflight

```bash
$ ./setup_check.sh --phase preflight

========================================
Racing Kart Setup Check
Mode: vehicle
Phase: preflight
Time: 2025年  8月 25日 月曜日 22:54:19 JST
========================================

ℹ️ 1. Hardware Device Check
----------------------------------------
❌ CAN interface can0 not found
   Fix: Check CAN hardware connection
✅ candump (can-utils) command available
❌ VCU directory missing: /dev/vcu
❌ VCU USB device missing: /dev/vcu/usb
✅ GNSS serial devices found
⚠️ GNSS symlink missing (optional): /dev/gnss/usb

ℹ️ 2. Network & Communication Check
----------------------------------------
✅ Internet connectivity (8.8.8.8)
✅ Internet route available
   Route: 8.8.8.8 via 192.168.x.x dev wlan0 src 192.168.x.x uid 1000
✅ DNS resolution works
ℹ️ Active NetworkManager connections: ...
✅ Zenoh endpoint connectivity (A6: zenoh.dev.aichallenge-board.jsae.or.jp:7450)

ℹ️ 3. Docker & Environment Check
----------------------------------------
✅ Docker command available
✅ Docker daemon is running
✅ Racing kart interface image: ghcr.io/automotiveaichallenge/racing_kart_interface:latest (2025-08-25 10:30:45 +0900 JST)
✅ Aichallenge dev image: aichallenge-2025-dev:latest (2025-08-24 15:22:11 +0900 JST)
✅ XAUTHORITY is set: /home/user/.Xauthority

ℹ️ 4. Known Issues Prevention Check
----------------------------------------
⚠️ Remember: Check battery level manually (display values unreliable)
ℹ️ Recommendation: Wait outside for GNSS Fix before driving
ℹ️ Recommendation: Check Fix status reaches ~80% before starting

ℹ️ 5. Execution Readiness Check (Vehicle Mode)
----------------------------------------
✅ docker-compose.yml exists at repo root: /path/to/aichallenge-racingkart/docker-compose.yml
ℹ️ Current git branch: experiment

📊 15 checks: 10 ok, 2 warn, 3 fail
   preflight チェックに失敗あり。上の失敗項目を直して再実行してください。
```

### driver / autoware

各フェーズでセクション番号は 1 から振られます。以下は出力の抜粋です。

```text
$ ./setup_check.sh --phase driver
ℹ️ 1. Runtime Hardware Communication Check
✅ CAN interface can0 is UP
✅ CAN interface can0 state is ERROR-ACTIVE
✅ CAN traffic observed: 4821 frames, 14 IDs, no error frames
ℹ️ 2. Runtime Docker Service Check
✅ Required compose services are running: driver zenoh
ℹ️ 3. GNSS/RTK Status Check
✅ GNSS RTK fixed: NavPVT flags=131
ℹ️ 4. Driver ROS Topic Output Check
✅ Raw IMU: /sensing/imu/imu_raw
…
✅ Actuation status: /vehicle/status/actuation_status
📊 17 checks: 17 ok, 0 warn, 0 fail
   driver / zenoh チェック完了。

$ ./setup_check.sh --phase autoware
ℹ️ 1. Vehicle Host Container Check
✅ autoware: aichallenge-autoware-1
✅ driver: aichallenge-driver-1
✅ zenoh: aichallenge-zenoh-1
ℹ️ 2. Autoware ROS Topic Output Check
ℹ️ Autoware downstream control command topics
✅ Control command: /control/command/control_cmd
✅ Actuation command: /control/command/actuation_cmd
ℹ️ Manual driving topics
✅ Participant joy input: /control/manual_controller/joy
✅ Manual control command: /control/control_mode_selector/manual/control_cmd
ℹ️ Autoware accelerator command: checking acceleration > 0 on /control/control_mode_selector/auto/control_cmd
✅ Autoware accelerator command: acceleration=0.7
📊 8 checks: 8 ok, 0 warn, 0 fail
   Autoware チェック完了。
```

`--phase runtime` は driver → autoware、`--phase all` は preflight の各項目と両方の起動後チェックを実行します。
終了コードは失敗ありなら 1、成功または警告のみなら 0 です。完了文は対象フェーズを示します。

## 手動確認が必要な項目

### GNSS/RTK詳細確認
```bash
# ROS2でのGNSS状態確認（システム起動後）
ros2 topic echo /sensing/gnss/nav_sat_fix --field status.status
ros2 topic echo /sensing/gnss/nav_sat_fix --field covariance
ros2 topic hz /sensing/gnss/nav_sat_fix

# GNSS詳細監視
ros2 topic echo /sensing/gnss/monhw
ros2 topic echo /sensing/gnss/navpvt
```

### VCU・車両制御確認
```bash
# システム起動後の確認
ros2 topic echo /racing_kart/vcu/status
ros2 run joy joy_node --ros-args -r __ns:=/racing_kart/sd
```

### ログ・記録確認
```bash
# mcap形式での記録
ros2 bag record -a --storage mcap
```

## トラブルシューティング

### よくある問題と対処法

1. **CAN interface not found**
   ```bash
   # CAN デバイス確認
   lsusb | grep -i can
   dmesg | grep -i can
   ```

2. **VCU device missing**
   ```bash
   # USB デバイス確認
   lsusb
   ls -la /dev/ttyACM*
   ```

3. **Docker permission denied**
   ```bash
   sudo usermod -aG docker $USER
   # ログアウト・ログインが必要
   ```

4. **X11 forwarding issues**
   ```bash
   export XAUTHORITY=~/.Xauthority
   xhost +local:docker
   ```

## 走行前最終チェックリスト

- [ ] setup_check.sh で全チェック通過
- [ ] バッテリー実測確認（表示値不正確）
- [ ] 直射日光下バッテリー放置回避
- [ ] GNSS Fix状態確認（外で一定時間待機）
- [ ] 車両各部の物理接続確認
- [ ] 適切なブランチにチェックアウト
- [ ] ルーター電源確認

このチェックリストと自動スクリプトにより、過去の実験で発生した問題を効果的に予防し、安定した車両システム運用が可能になります。
