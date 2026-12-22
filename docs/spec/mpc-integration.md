# multi_purpose_mpc_ros インテグレーション設計

> 仕様ドキュメント（現仕様の正）。最終確認: 2026-11-30。文書運用方針は [docs/README.md](../README.md) を参照。

作成日: 2026-02-10

MPC コントローラの内部設計（C++ 版と Python 版の構成・処理の流れ・QP の定式化・各モジュールの責務・config）は [mpc-controller.md](mpc-controller.md) を参照。

## 概要

`multi_purpose_mpc_ros` は `aichallenge_submit` に統合済み。`reference.launch.xml` の `control_method` 引数で `mpc` / `pure_pursuit` / `tiny_lidar_net` / `pilot_net` を切り替えられる。デフォルトは `mpc`。

## 現在のアーキテクチャ

### ノード構成（Planning + Control）

```
reference.launch.xml (aichallenge_submit_launch)

  [Planning]
  ┌─────────────────────────────────┐
  │ simple_trajectory_generator     │
  │   CSV → Trajectory を 1Hz で Pub│
  │   出力: /planning/scenario_     │
  │         planning/trajectory     │
  └───────────┬─────────────────────┘
              │ Trajectory
              ▼
  [Control] (control_method == "pure_pursuit" の場合)
  ┌─────────────────────────────────┐
  │ simple_pure_pursuit (100Hz)     │
  │   入力:                         │
  │     /localization/kinematic_    │
  │       state (Odometry)          │
  │     /planning/scenario_         │
  │       planning/trajectory       │
  │   出力:                         │
  │     /control/command/control_cmd│
  │     (AckermannControlCommand)   │
  └─────────────────────────────────┘
```

### simple_pure_pursuit のパラメータ

- `wheel_base`: 2.14m
- `lookahead_gain`: 0.5
- `lookahead_min_distance`: 3.5m
- `speed_proportional_gain`: 1.0
- `steering_tire_angle_gain`: 1.50（sim）/ 1.639（実機）
- `use_external_target_vel`: false

### simple_trajectory_generator の役割

- CSV ファイルからウェイポイント（x, y, z, orientation, velocity）を読み込み
- `Trajectory` メッセージとして 1Hz で Publish
- ネームスペース `planning/scenario_planning` 配下で起動

## MPC コントローラの特徴

### トピック構成

**入力:**
| トピック名 | 型 | 備考 |
|-----------|-----|------|
| `/localization/kinematic_state` | Odometry | **既存と同一** |
| `planning/scenario_planning/trajectory` | Trajectory | 相対パス。参照パスと参照速度の取得元 |
| `control/control_mode_request_topic` | Bool | 制御有効/無効 |
| `/control/mpc/stop_request` | Empty | 停止要求 |
| `/v2x/vehicle_positions` | V2XVehiclePositionArray | 他車両位置。`use_obstacle_avoidance=true` 時のみ使用 |

**出力:**
| トピック名 | 型 | 備考 |
|-----------|-----|------|
| `/control/command/control_cmd` | AckermannControlCommand | **既存と同一**（ノードの既定の出力名。`control/mpc.launch.xml` の remap で `/control/control_mode_selector/auto/control_cmd` に付け替え、運転モードセレクタ経由で車両に届く。[control-mode-selector.md](control-mode-selector.md)） |
| `/control/command/control_cmd_raw` | AckermannControlCommand | ゲイン適用前 |
| `/mpc/prediction` | MarkerArray | 予測軌跡（可視化） |
| `/mpc/ref_path` | MarkerArray | 参照パス（可視化） |

### 経路参照の方式

MPC コントローラは `simple_trajectory_generator` が出力する Trajectory トピックから参照パスを取得し、内部で参照パスを再構成する（約 100 制御周期ごとに再構築）。

- 参照速度は Trajectory の `longitudinal_velocity_mps` を使う。速度を変えたい場合は `simple_trajectory_generator` の CSV を編集する
- 走行可能幅（経路の左右の制約）は MPC が持つ occupancy grid map から計算する

## 統合方針

### アーキテクチャ: control_method による切り替え

`control_method` launch 引数で `mpc` / `pure_pursuit` / `tiny_lidar_net` / `pilot_net` を選択できる。デフォルトは `mpc`。各コントローラは `<group if="...">` 内の `<include ... control/<name>.launch.xml>` で起動する（インライン `<node>` ではない）。

MPC コントローラは `simple_trajectory_generator` の軌跡入力を参照パスとして使い、MPC が持つ occupancy grid map から経路幅制限を計算する。

```
統合後:

  [Planning]
  ┌──────────────────────────────────┐
  │ simple_trajectory_generator      │ ← mpc / pure_pursuit モードで使用
  │   出力: /planning/scenario_      │
  │         planning/trajectory      │
  └──────────────────────────────────┘

  [Control] (control_method == "mpc" の場合) ← デフォルト
  ┌──────────────────────────────────┐
  │ <include control/mpc.launch.xml> │
  │   mpc_controller (40Hz)          │
  │   参照パス + occupancy map       │
  │   入力:                          │
  │     /localization/kinematic_     │
  │       state (Odometry)           │
  │     /planning/scenario_planning/ │
  │       trajectory                 │
  │   出力:                          │
  │     /control/command/control_cmd │
  │     /mpc/prediction (可視化)     │
  │     /mpc/ref_path   (可視化)     │
  └──────────────────────────────────┘

  [Control] (control_method == "pure_pursuit" の場合)
  ┌──────────────────────────────────┐
  │ simple_pure_pursuit (100Hz)      │ ← 従来どおり残す
  │   入力:                          │
  │     /localization/kinematic_state│
  │     /planning/scenario_planning/ │
  │       trajectory                 │
  │   出力:                          │
  │     /control/command/control_cmd │
  └──────────────────────────────────┘

  [Control] (control_method == "tiny_lidar_net" / "pilot_net" の場合)
  ┌──────────────────────────────────┐
  │ tiny_lidar_net_controller /      │ ← LiDAR / カメラから直接制御
  │ pilot_net_controller             │
  └──────────────────────────────────┘
```

### control_method 一覧

手動走行は `control_method` では選ばない。常時起動の手動コントローラと運転モードセレクタが担う（[control-mode-selector.md](control-mode-selector.md)）。

| 値 | コントローラ | 経路ソース | 用途 |
|----|------------|-----------|------|
| `mpc` (デフォルト) | `mpc_controller` | `simple_trajectory_generator` | 本番走行・タイムアタック |
| `pure_pursuit` | `simple_pure_pursuit` | `simple_trajectory_generator` | デバッグ・比較検証 |
| `tiny_lidar_net` | `tiny_lidar_net_controller` | LiDAR 直接 | E2E 学習ベース走行 |
| `pilot_net` | `pilot_net_controller` | — | パイロットネット走行 |

### 各ノードの扱い

| ノード | 変更 |
|--------|------|
| `simple_pure_pursuit` | **残す**（`control_method=pure_pursuit` で使用） |
| `simple_trajectory_generator` | **残す**（`mpc` / `pure_pursuit` モードで使用） |
| `mpc_controller` | **新規追加**（`control_method=mpc` で使用、デフォルト） |

## 実装済み状態の確認

### パッケージ配置

`multi_purpose_mpc_ros` はすでに `aichallenge_submit/` 配下に存在する。手動でのクローンや移動は不要。

```
aichallenge/workspace/src/aichallenge_submit/
├── aichallenge_submit_launch/
├── simple_pure_pursuit/
├── simple_trajectory_generator/
├── tiny_lidar_net_controller/
├── multi_purpose_mpc_ros/          # ← 統合済み
└── ...（その他既存パッケージ）
```

### reference.launch.xml の現状

`aichallenge/workspace/src/aichallenge_submit/aichallenge_submit_launch/launch/reference.launch.xml`

- `control_method` arg（L20）: デフォルト `mpc`
- MPC コントローラは `<include file="$(find-pkg-share aichallenge_submit_launch)/launch/control/mpc.launch.xml">` で起動（インライン `<node>` ではなく専用 launch ファイル経由）
- `pure_pursuit` / `tiny_lidar_net` / `pilot_net` も同様に各 `control/<name>.launch.xml` を include する構造

### ビルド

```bash
# Docker コンテナ内でビルド
make autoware-build
```

ビルドで行われること（`multi_purpose_mpc_ros`）:
- Python パッケージ、スクリプトとデータの install
- C++ 版のコアライブラリとノード `mpc_controller_node` のビルド

### Python 版と C++ 版の切り替え

既定は C++ 版（`mpc_controller_node`）。Python 版は残してあり、`control/mpc.launch.xml` の `use_cpp_mpc` 引数で切り替える。どちらもノード名は `mpc_controller` で、トピック・config ファイル・ROS パラメータは同じ。

| `use_cpp_mpc` | 起動するもの | config の渡し方 |
|---|---|---|
| `true`（既定） | `mpc_controller_node`（C++） | ROS パラメータ `config_path` |
| `false` | `mpc_controller`（Python スクリプト） | `--config_path` 引数 |

`reference.launch.xml` からは渡していないので、Python 版で走らせるときは `mpc.launch.xml` の `use_cpp_mpc` の既定値を `false` にする。C++ 版の設計と Python 版との違いは [mpc-controller.md](mpc-controller.md) を参照。

### config.yaml の確認・調整

MPC の config ファイル: `multi_purpose_mpc_ros/config/config.yaml`（`track:=kashiwanoha` のときは `config_kashiwanoha.yaml`）

| 設定項目 | 現在の値 | 確認事項 |
|---------|---------|---------|
| `map.yaml_path` | `data/occupancy_grid_map.yaml` | 占有格子地図が存在するか |
| `reference_path.circular` | `true` | Trajectory が閉ループか（閉ループ→true / 開経路→false） |
| `mpc.steering_tire_angle_gain_var` | `1.639` | 実機値。sim では `1.50` が必要かも |
| `mpc.v_max` | `20.0` | 速度の上限。参照速度は Trajectory の速度を使う |

**コースが変更された場合**（例: 新しい lanelet2_map.osm が配布された場合）は、「事前準備」セクションの手順に従って OGM を再生成する。

### 動作確認

#### MPC モードでの起動（デフォルト）

```bash
make dev
```

起動後の確認:

```bash
# MPC ノードが起動しているか
ros2 node list | grep mpc

# 制御指令が出力されているか
ros2 topic echo /control/command/control_cmd --once

# 予測軌跡が可視化できるか
ros2 topic echo /mpc/prediction --once

# 参照パスが可視化できるか
ros2 topic echo /mpc/ref_path --once
```

#### Pure Pursuit モードでの起動確認

```bash
# reference.launch.xml を呼んでいる箇所で control_method を変更するか、
# 直接 launch コマンドで
ros2 launch aichallenge_submit_launch reference.launch.xml control_method:=pure_pursuit simulation:=true use_sim_time:=true
```

Pure Pursuit が従来通り動作することを確認。

#### 走行品質の確認

| チェック項目 | 確認方法 |
|------------|---------|
| 参照パスに追従しているか | RViz で `/mpc/ref_path` と実際の走行軌跡を比較 |
| 40Hz の制御レートで安定しているか | `ros2 topic hz /control/command/control_cmd` |
| 制御指令値が妥当か | `ros2 topic echo /control/command/control_cmd` でステア角・加速度を確認 |
| occupancy grid map が正しく読めているか | ノード起動ログでエラーがないか |

### 提出ファイルの確認

```bash
bash create_submit_file.bash
tar tf submit/aichallenge_submit.tar.gz | grep multi_purpose_mpc
```

以下のエントリが含まれていれば OK:
```
aichallenge_submit/multi_purpose_mpc_ros/
```

### 変更ファイルまとめ

| ファイル | 内容 |
|---------|------|
| `aichallenge_submit/multi_purpose_mpc_ros/` | 統合済み（in-tree） |
| `reference.launch.xml` | `control_method` 引数（デフォルト `mpc`）、各コントローラを `<include control/<name>.launch.xml>` で起動 |

### 将来の改善項目（今回はスコープ外）

- sim/実機での `steering_tire_angle_gain_var` 切り替え（config 分離 or launch param override）
- 速度プリセットの launch arg 化
- 障害物回避の有効化（`use_obstacle_avoidance=true`）

## 事前準備: MPC 用地図データの生成

MPC コントローラはノード起動時に occupancy grid map を読み込み、走行可能幅の計算に使う。**コースが変わった場合はこの手順で再生成が必要**。参照パスと参照速度は `simple_trajectory_generator` の CSV から与えるため、MPC 用の経路ファイルは不要。

### Occupancy Grid Map の生成

lanelet2 形式の地図（`.osm`）から占有格子地図を生成する。

**ツール**: https://github.com/Roborovsky-Racers/lanelet2_to_ogm

**参考**: https://roborovsky-racers.github.io/RoborovskyNote/AutomotiveAIChallenge/2024/lanelet2_to_ogm.html

```bash
git clone https://github.com/Roborovsky-Racers/lanelet2_to_ogm.git
cd lanelet2_to_ogm

# lanelet2_map.osm を lanelet2/map/ に配置（デフォルトで AIC2024 マップが同梱）
make
```

**出力:**
- `occupancy_grid_map.pgm` — コースの壁・境界を表現した画像ファイル
- `occupancy_grid_map.yaml` — 解像度・原点座標の定義

生成したファイルを `multi_purpose_mpc_ros/data/`（デフォルトのコース）または `multi_purpose_mpc_ros/data/<コース名>/` に配置し、config の `map.yaml_path` を更新する。

### 現在の data/ ディレクトリ構成

```
data/
├── occupancy_grid_map.pgm / .yaml  # デフォルトのコース ← config.yaml で参照中
└── kashiwanoha/                    # 柏の葉 ← config_kashiwanoha.yaml で参照中
```

## 注意事項

### トピック互換性

| 観点 | 互換性 | 備考 |
|------|--------|------|
| 入力: Odometry | **完全一致** | `/localization/kinematic_state` |
| 出力: 制御指令 | **完全一致** | `/control/command/control_cmd` |
| 出力: 制御指令（raw）| **完全一致** | `/control/command/control_cmd_raw` |
| Planning → Control | **必要** | MPC は `/planning/scenario_planning/trajectory` を参照パスに使う |

トピックインタフェースの互換性は高く、**リマップは不要**。

### 制御周期の差異

- simple_pure_pursuit: **100Hz**（`create_wall_timer(10ms)`）
- mpc_controller: **40Hz**（`config.yaml` の `control_rate: 40.0`）

MPC は計算負荷が高いため 40Hz は妥当。問題があれば `control_rate` を調整できる。

### Python 版の依存

Python 版はコンテナの Python で動かす。使うパッケージはコンテナに入っているものを使う。

- numpy、scipy、osqp、matplotlib、Pillow、PyYAML：Autoware のベースイメージに入っている
- scikit-image：ベースイメージにないので、`packages.txt` で apt の `python3-skimage` を入れる

`package.xml` には rosdep のキーがあるものを `exec_depend` で書いてある（osqp は rosdep のキーがないので書いておらず、ルートの `requirements.txt` に `osqp>=1.0` と書いてある）。`exec_depend` は依存を示すためのもので、パッケージはイメージ（ベースイメージと `packages.txt`）で入れる。評価用イメージも `rosdep install` を実行するが、apt のパッケージ一覧を消してあるので、apt で新しく入れることはできない。

### 障害物回避

MPC コントローラは V2X で受け取った他車両を避ける機能を内蔵しているが、**デフォルトで無効**（`use_obstacle_avoidance=false`）。

- `/v2x/vehicle_positions`（`V2XVehiclePositionArray`）から他車両の位置を受け取り、将来位置を予測して円形の障害物として occupancy grid map に追加する
- 障害物を追加した occupancy grid map から経路の上下限制約を再計算し、MPC の状態制約として回避する

有効にするかどうかは `control/mpc.launch.xml` の `use_obstacle_avoidance` 引数で決まり、C++ 版と Python 版のどちらのノードにも同じ値が ROS パラメータとして渡る。`reference.launch.xml` からはこの引数を渡していないので、通常の起動（`make dev` / `make eval` など）で有効にするときは `mpc.launch.xml` の既定値を `true` にする。

```xml
<arg name="use_obstacle_avoidance" default="true"/>
```

`mpc.launch.xml` を直接起動する場合は、引数で指定してもよい。

```bash
ros2 launch aichallenge_submit_launch mpc.launch.xml use_obstacle_avoidance:=true
```

### 提出ファイルへの影響

`create_submit_file.bash` で `aichallenge_submit` 以下を tar.gz にまとめるため、`multi_purpose_mpc_ros` が `aichallenge_submit/` 配下にある必要がある。

## まとめ

| 項目 | 内容 |
|------|------|
| 統合方式 | `control_method` launch 引数で切り替え |
| デフォルト | `mpc`（MPC コントローラ） |
| 切り替え | `pure_pursuit` / `tiny_lidar_net` / `pilot_net` |
| トピック互換 | 入出力ともに一致、リマップ不要 |
| 経路参照 | MPC / Pure Pursuit ともに `simple_trajectory_generator` |
| MPC 起動方式 | `<include control/mpc.launch.xml>` 経由（インライン node ではない） |
| パッケージ配置 | `aichallenge_submit/` 配下に統合済み（追加作業不要） |
| Python 版の依存 | コンテナの Python を使う。scikit-image は `packages.txt` で入れる |
