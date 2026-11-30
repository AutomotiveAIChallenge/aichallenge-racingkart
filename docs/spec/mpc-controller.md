# MPC コントローラ設計（multi_purpose_mpc_ros）

> 仕様ドキュメント（現仕様の正）。最終確認: 2026-11-30。文書運用方針は [docs/README.md](../README.md) を参照。

`multi_purpose_mpc_ros` の内部設計（処理の流れ・QP の定式化・各モジュールの責務・設定・既知の問題）を記述する。launch での組み込み方やトピック互換性などの統合仕様は [mpc-integration.md](mpc-integration.md) を参照。

元実装は [Multi-Purpose-MPC](https://github.com/matssteinweg/Multi-Purpose-MPC)（Mats Steinweg）で、これを ROS 2 ノード化・拡張したもの。

## 概要

- 経路上の距離 s を独立変数とする空間ベース（spatial）の線形時変 MPC。状態は経路からの横ずれ e_y、方位ずれ e_ψ、経過時間 t の3つ、入力は速度 v と曲率 κ の2つ。
- 参照パスと参照速度は `/planning/scenario_planning/trajectory`（`simple_trajectory_generator` が出力）から取得する。
- 走行可能幅（e_y の上下限）は、MPC が持つ occupancy grid map（OGM）から計算する。
- QP は OSQP で毎周期解く。制御周期は `control_rate`（40Hz）。
- オプションで V2X の他車両位置から将来位置を予測し、OGM に障害物として描き込んで回避する（`use_obstacle_avoidance=true`）。

## ディレクトリ構成

```txt
multi_purpose_mpc_ros/
├── CMakeLists.txt            # Python パッケージ install と venv 作成、C++ のビルド
├── package.xml
├── README.md
├── config/
│   ├── config.yaml           # デフォルトのコース用
│   └── config_kashiwanoha.yaml  # track:=kashiwanoha 用
├── data/                     # OGM（デフォルトのコースは直下、他のコースは <track>/ 配下）
│   ├── occupancy_grid_map.pgm / .yaml  # デフォルトのコース
│   └── kashiwanoha/          # 柏の葉
├── resources/
│   └── requirements.txt      # venv に入れる Python 依存
├── scripts/
│   ├── run_mpc_controller.bash  # venv を有効化して mpc_controller を起動（launch から呼ばれる）
│   └── mpc_controller           # main: 引数解析・ノード生成・制御ループ実行・終了時の停止処理
├── multi_purpose_mpc_ros/
│   ├── mpc_controller.py     # ROS 2 ノード（MPCController）
│   ├── v2x_vehicle_tracker.py   # V2X 他車両の速度推定と等速予測（rclpy 非依存）
│   ├── execution_stats.py    # 制御周期と処理時間の計測（use_stats=true で出力）
│   ├── common.py             # 引数解析、dict→namedtuple 変換
│   └── core/
│       ├── MPC.py            # QP の構築と求解（MPC）
│       ├── reference_path.py # 参照パス・走行可能幅・経路制約（ReferencePath）
│       ├── spatial_bicycle_models.py  # 空間ベースのバイシクルモデル（BicycleModel）
│       ├── map.py            # OGM の読み込みと障害物の描き込み（Map, Obstacle）
│       └── utils.py          # 単位変換
├── src/                      # C++ 版（移植中。下の「C++ 実装」を参照）
│   ├── mpc_controller_node.{hpp,cpp}  # ROS 2 ノード（MpcControllerNode）
│   ├── config_loader.{hpp,cpp}        # config.yaml と OGM の読み込み（ファイル IO）
│   ├── execution_stats.{hpp,cpp}      # 制御周期と処理時間の計測
│   ├── mpc_controller.{hpp,cpp}       # 1 周期の処理（MpcController、コア）
│   ├── mpc_solver.{hpp,cpp}           # QP の構築と求解（MpcSolver、コア）
│   ├── osqp_solver.{hpp,cpp}          # OSQP C API のラッパー（コア）
│   ├── reference_path.{hpp,cpp}       # 参照パス・走行可能幅（コア）
│   ├── path_constraints.{hpp,cpp}     # 障害物ありの経路制約（コア）
│   ├── spatial_bicycle_model.{hpp,cpp}  # 空間ベースのバイシクルモデル（コア）
│   ├── occupancy_grid_map.{hpp,cpp}   # OGM の前処理と障害物の描き込み（コア）
│   ├── v2x_vehicle_tracker.{hpp,cpp}  # V2X 他車両の速度推定と等速予測（コア）
│   └── geometry.{hpp,cpp}             # line_aa の移植、角度、numpy と同じ順の和（コア）
└── test/
    ├── test_v2x_vehicle_tracker.py
    ├── test_golden_equivalence.cpp    # Python との等価性テスト（gtest）
    ├── golden/generate_golden.py      # Python 版から golden データを作るスクリプト
    └── data/golden/                   # golden データ（JSON）
```

起動は `aichallenge_submit_launch/launch/control/mpc.launch.xml` から行う。`track` 引数で `config.yaml` / `config_<track>.yaml` を切り替え、`use_cpp_mpc` 引数（既定 `false`）で Python 版（`run_mpc_controller.bash`）と C++ 版（`mpc_controller_node`）を切り替える。

## 入出力トピック

| 方向 | トピック | 型 | 用途 |
|---|---|---|---|
| 入力 | `/localization/kinematic_state` | `nav_msgs/Odometry` | 自己位置・速度 |
| 入力 | `planning/scenario_planning/trajectory` | `autoware_auto_planning_msgs/Trajectory` | 参照パス・参照速度（QoS: BEST_EFFORT / KEEP_LAST 1） |
| 入力 | `control/control_mode_request_topic` | `std_msgs/Bool` | true で制御有効化 |
| 入力 | `/control/mpc/stop_request` | `std_msgs/Empty` | 制御無効化（減速停止） |
| 入力 | `/v2x/vehicle_positions` | `v2x_msgs/V2XVehiclePositionArray` | 他車両位置（`use_obstacle_avoidance=true` 時のみ購読） |
| 出力 | `/control/command/control_cmd` | `autoware_auto_control_msgs/AckermannControlCommand` | 制御指令（舵角に `steering_tire_angle_gain_var` を乗算） |
| 出力 | `/control/command/control_cmd_raw` | 同上 | ゲイン乗算前の制御指令 |
| 出力 | `/mpc/prediction` | `visualization_msgs/MarkerArray` | 予測軌跡（約 4Hz） |
| 出力 | `/mpc/ref_path` | `visualization_msgs/MarkerArray` | 参照パス（transient_local、起動時に1回） |

`/mpc/prediction` と `/mpc/ref_path` は、評価環境の RViz で表示するため、それぞれ Autoware のダミートピック名（`.../obstacle_stop_planner/virtual_wall`、`.../behavior_path_planner/debug/bound`）にも同じ内容を publish する。

## ROS パラメータ

| パラメータ | 既定値 | 説明 |
|---|---|---|
| `use_obstacle_avoidance` | false | V2X による他車両回避を有効化 |
| `use_stats` | false | 制御周期と `get_control()` 処理時間のログ出力（1000 周期ごと） |
| `v_max`, `Q0`〜`Q2`, `R0`, `R1`, `QN0`〜`QN2`, `ay_max`, `accel_low_pass_gain`, `steer_low_pass_gain`, `steering_tire_angle_gain_var`, `wp_id_offset` | config の値 | 実行中に `ros2 param set` で変更可能（チューニング用） |

## 処理の流れ

### 起動

`scripts/mpc_controller` の `main()` が `MPCController` を生成し、ROS コールバック用に `MultiThreadedExecutor`（2 スレッド）を別スレッドで回したうえで、メインスレッドで `run()`（制御ループ）を実行する。

1. `__init__`：config 読み込み（`save_config: true` なら `share/.../log/<日時>/` にコピー）、OGM（`Map`）の読み込み、V2X トラッカの生成、pub/sub の作成。
2. `run()`：sim time のときは clock を待ち、odometry と trajectory を受信するまで待つ（それぞれ 30 秒でタイムアウト）。
3. 受信した trajectory から `ReferencePath` を構築し、`BicycleModel` と `MPC` を生成する。
4. `/mpc/ref_path` を publish し、`control_rate` の `Rate` で `_control()` を繰り返す。

### 1 制御周期（`MPCController._control()`）

1. `Rate.sleep()` で周期を合わせる。
2. 100 周期ごと：最新の trajectory から `ReferencePath` を作り直し、車両モデルに差し替える。回避無効時は `update_simple_path_constraints()` で経路制約の表を作り直す。回避有効時は、障害物のない OGM で幅を計算するため、先に OGM をリセットする。
3. 回避有効かつ V2X 更新ありのとき：OGM をリセットし、参照パス近傍の予測障害物だけを描き込み直す。
4. odometry から (x, y, ψ) を取り出し、`BicycleModel.update_states()` で最寄り waypoint と s を更新する。
5. `MPC.get_control()` で [v, δ] を得る。
6. 後処理：
   - 制御無効時（stop_request 後）は、前回の速度指令から `a_min` で減速した値に置き換える（0.5 m/s 未満なら 0）。
   - 加速度 = `KP`（100）×（v 指令 − 実速度）を `[a_min, a_max]` にクリップする。
   - 加速度と舵角に一次ローパス（`accel_low_pass_gain`, `steer_low_pass_gain`）をかける。
7. `BicycleModel.drive()` を呼ぶ（後述の既知の問題を参照）。
8. 制御指令を publish する。`control_rate / 4` 周期ごとに予測軌跡を publish する。

### 終了（`MPCController.stop()`）

Ctrl-C などで制御ループを抜けると、制御を無効化した状態で `_control()` を最大 5 秒回して減速し、最後に速度・舵角 0 の指令を publish する。

## QP の定式化（`MPC._init_problem()`）

予測ホライズン N は waypoint 数（距離ベース）。waypoint 間隔は `reference_path.resolution`（0.6 m）なので、N=20 で約 12 m 先まで予測する。

### 変数

- 状態 x_n = [e_y, e_ψ, t]（n = 0..N）
- 入力 u_n = [v, κ]（n = 0..N−1）。舵角は δ = arctan(κL)（L = `bicycle_model.length`）で換算する。

### 等式制約（動力学）

- x_0 = 現在の空間状態（`t2s()` で計算）
- x_{n+1} = A_n x_n + B_n u_n + f_n − B_n u_ref,n（`BicycleModel.linearize(v_ref, κ_ref, Δs)` で参照点まわりに線形化）

### 不等式制約

- e_y の上下限：経路制約 lb_n ≤ e_y,n ≤ ub_n（n ≥ 1）。e_ψ, t は制約なし。
- 速度：0 ≤ v_n ≤ min(`v_max`, √(`ay_max` / |κ_pred|))。κ_pred は前回解の曲率列を1つずらしたもの。`use_max_kappa_pred: true` なら n 以降の最大 |κ_pred| を使う。
- 曲率：|κ_n| ≤ tan(`delta_max_deg`) / L
- 曲率の変化：|κ_{n+1} − κ_n| ≤ `steer_rate_max` / `steering_tire_angle_gain_var` × Ts（n = 0..N−2）

### コスト

- 状態：Σ (x_n − x_ref,n)ᵀ Q (x_n − x_ref,n) + 終端 QN。e_y の目標値は参照線（0）ではなく、**走行可能幅の中央 (lb_n + ub_n) / 2**。
- 入力：Σ (u_n − u_ref,n)ᵀ R (u_n − u_ref,n)。u_ref = [v_ref, κ_ref]（waypoint の参照速度と曲率）。

### 求解後の処理（`MPC.get_control()`）

1. 曲率列に 0 が含まれる場合、安全マージンを 4/5, 3/5, … , 0 倍に緩めて最大 5 回解き直す。
2. 曲率を舵角に換算し、先頭の舵角を前回指令から `steer_rate_max`（ゲイン換算後）× Ts の範囲にクリップする。
3. 解けなかった場合（`dec.x` が None で `TypeError`）は、前回解の次ステップの入力を使う。

## 主要なクラスと関数

### `MPCController`（`mpc_controller.py`）

ROS 2 ノード。入出力、参照パスの再構築、障害物の更新、MPC 出力の後処理を担う。

| 関数 | 役割 |
|---|---|
| `_create_reference_path_from_autoware_trajectory()` | Trajectory の点列から `ReferencePath` を作り、速度プロファイルを計算したうえで trajectory の速度で上書きする |
| `_assign_velocity_from_trajectory()` | 各 waypoint に最近傍 trajectory 点の `longitudinal_velocity_mps` を割り当てる |
| `_v2x_callback()` | V2X を `V2XVehicleTracker` に渡し、予測位置を円形障害物リストに変換する |
| `_filter_obstacles_to_corridor()` | 参照パスから `max_width/2 + vehicle_radius + 0.5` m 以内の障害物だけ残す |
| `_control()` | 1 制御周期の処理（上記） |
| `run()` / `stop()` | 起動時の初期化と制御ループ / 終了時の減速停止 |

### `MPC`（`core/MPC.py`）

| 関数 | 役割 |
|---|---|
| `_init_problem(N, safety_margin)` | 上記の QP を組み立てて OSQP をセットアップする（毎周期 `osqp.OSQP()` を新規生成） |
| `get_control()` | 状態変換 → QP 求解 → 解き直し → 舵角換算・クリップ → 予測軌跡更新 |
| `update_prediction()` | 予測した空間状態を `s2t()` で地図座標に戻す（表示用） |
| `update_v_max()` など | パラメータ変更の反映 |

### `ReferencePath`（`core/reference_path.py`）

| 関数 | 役割 |
|---|---|
| `__init__` / `_construct_path()` | 点列を `resolution` 間隔に補間し、前後 `smoothing_distance` 点の移動平均で平滑化して `Waypoint`（x, y, ψ, κ）列を作る。`circular` なら先頭点を末尾に追加して閉ループにする |
| `_compute_width()` | 各 waypoint から左右に `max_width` までレイキャストし、OGM の占有セルまでの距離を ub（左）/ lb（右、負値）とする |
| `compute_speed_profile()` | 曲率と `ay_max`、加減速度制約から速度プロファイルを QP で計算する（現在は直後に trajectory の速度で上書きされる） |
| `get_waypoint()` | waypoint 取得（`circular` なら周回インデックス、そうでなければ末尾で止める） |
| `update_simple_path_constraints()` | 回避無効時：全 waypoint × N の経路制約表（幅 − 安全マージン）を前計算する |
| `update_path_constraints()` | 回避有効時：ホライズン内の各 waypoint で、障害物を描き込んだ OGM 上の空き区間を探し、前後の区間とつながる最大の区間を選んで経路制約にする。選んだ境界は角度しきい値で平滑化する |

### `BicycleModel`（`core/spatial_bicycle_models.py`）

キネマティック・バイシクルモデルを経路基準（空間ベース）に書き直したもの。

| 関数 | 役割 |
|---|---|
| `update_states(x, y, ψ)` | 自己位置を設定し、全 waypoint を探索して最寄り waypoint と s を更新する |
| `get_current_waypoint()` | s から現在の waypoint を決める |
| `t2s()` / `s2t()` | 地図座標 (x, y, ψ) と空間状態 (e_y, e_ψ, t) の相互変換 |
| `linearize(v_ref, κ_ref, Δs)` | 動力学の線形化行列 f, A, B を返す |
| `drive([v, δ])` | 1 周期分の前進オイラー積分（後述の既知の問題を参照） |
| `safety_margin` | `width / √2`。経路制約から差し引く |

### `Map` / `Obstacle`（`core/map.py`）

| 関数 | 役割 |
|---|---|
| `Map.__init__` | OGM の yaml と pgm を読み、`occupied_thresh` で二値化（1: 空き、0: 占有）し、小さな穴を埋める |
| `w2m()` / `m2w()` | 地図座標とセル座標の変換 |
| `add_obstacles()` / `reset_map()` | 円形障害物を占有セルとして描き込む / 元の OGM に戻す |

### `V2XVehicleTracker`（`v2x_vehicle_tracker.py`）

車両 ID ごとに直近 2 サンプルを保持し、差分から速度を推定する。`position_jump_threshold` を超える位置の跳びや、`v_max_safety` を超える速度は 0 にリセットする。`predict_all()` で、N 点の時刻（0 〜 N / `control_rate` 秒）における等速予測位置を返す。`predictions_to_obstacles()` で半径 `vehicle_radius` の円形障害物に変換する。

## config のキー

| キー | 説明 |
|---|---|
| `common.save_config` | true なら起動時に config を `share/multi_purpose_mpc_ros/log/<日時>/` にコピー |
| `map.yaml_path` | OGM の yaml（パッケージ share からの相対パス） |
| `reference_path.resolution` | waypoint 間隔 [m] |
| `reference_path.smoothing_distance` | 平滑化の移動平均の片側点数 |
| `reference_path.max_width` | 左右の走行可能幅を探索する最大距離 [m] |
| `reference_path.circular` | trajectory が閉ループか（閉ループ→true / 開経路→false） |
| `bicycle_model.length` | ホイールベース L [m] |
| `bicycle_model.width` | 車幅 [m]（安全マージン込み）。`width / √2` を経路制約から差し引く |
| `mpc.N` | 予測ホライズン（waypoint 数） |
| `mpc.Q` / `mpc.QN` / `mpc.R` | 状態 [e_y, e_ψ, t] / 終端状態 / 入力 [v, κ] の重み |
| `mpc.v_max` | 速度上限 [km/h] |
| `mpc.ay_max` | 横加速度上限 [m/s²]。曲率に応じた速度上限に使う |
| `mpc.a_min` / `mpc.a_max` | 加速度指令のクリップ範囲 [m/s²]（QP には入らない） |
| `mpc.delta_max_deg` | 最大舵角 [deg] |
| `mpc.steer_rate_max` | 舵角速度上限 [rad/s]。`steering_tire_angle_gain_var` で割った値を QP とクリップに使う |
| `mpc.control_rate` | 制御周期 [Hz] |
| `mpc.steering_tire_angle_gain_var` | 出力舵角に掛けるゲイン（実機の舵角特性の補正） |
| `mpc.accel_low_pass_gain` / `mpc.steer_low_pass_gain` | 加速度 / 舵角の一次ローパスのゲイン（1.0 でフィルタなし） |
| `mpc.wp_id_offset` | 制御遅れを考慮して、QP の起点にする waypoint を先にずらす数 |
| `mpc.use_max_kappa_pred` | 速度上限の計算に、n 以降の最大曲率を使うか |
| `v2x_obstacle_avoidance.vehicle_radius` | 他車両を表す円の半径 [m] |
| `v2x_obstacle_avoidance.v_max_safety` | 推定速度の上限 [m/s]（超えたら 0 扱い） |
| `v2x_obstacle_avoidance.position_jump_threshold` | 位置の跳びとみなす距離 [m] |

## C++ 実装（移植中）

Python 版と同じ結果を出すことを優先して移植している（既知の問題も同じ挙動のまま）。コア（`rclcpp::Node`・ファイル IO・publish・ログを持たない）と、ノード層（ROS 2 とファイル IO）に分けている。

| C++ | 層 | Python |
|---|---|---|
| `MpcControllerNode` | ノード | `MPCController` の ROS 部分、`scripts/mpc_controller` |
| `config_loader` | ノード（ROS には依存しないがファイル IO） | `_load_config()`、`Map.__init__()` の読み込み |
| `MpcController` | コア | `MPCController._control()`、`run()` の初期化 |
| `MpcSolver` / `osqp_solver` | コア | `MPC` |
| `ReferencePath` / `update_path_constraints` | コア | `ReferencePath`、`_assign_velocity_from_trajectory()` |
| `spatial_bicycle_model` | コア | `BicycleModel` |
| `OccupancyGridMap` | コア | `Map` |
| `V2xVehicleTracker` | コア | `V2XVehicleTracker` |

Python 版との違い：

- config のパスは ROS パラメータ `config_path` で渡す（composable node のため）。
- 起動時は timer で odometry と trajectory を待ち、届くまで 5 秒ごとに WARN を出す。Python 版のような 30 秒のタイムアウトはない。参照パスを作れないときも ERROR を出して次の周期で作り直す。
- 終了時（Ctrl-C）の減速ループはない。停止は `/control/mpc/stop_request` で行う。
- コアはメッセージを戻り値で返し、ノードが `RCLCPP_*` で出す（Python 版の `print()` は ROS のログになる）。同じメッセージが続く場合は 5 秒に 1 回に間引く。
- コアを作る前に届いた V2X は直近 2 件を保持し、作った直後に渡す。
- 障害物を描く正方形が地図の端にかかるとき、Python 版は `IndexError` で止まるが、C++ 版は地図内の部分だけ描く。
- 例外（周回しない経路の終端で horizon が N より短くなったときなど）は Python 版と同じくノードを止める。

Python 版との等価性は `test/test_golden_equivalence.cpp` で確かめる（Python 版から作った golden データと、参照パス・QP・解・指令・メッセージを比べる）。

## 既知の問題（C++ 移植時の修正候補）

コードを読んで確認したもの。走行への影響度は未評価。

| 問題 | 該当箇所 | 内容 |
|---|---|---|
| 解き直しで `wp_id_offset` が累積する | `MPC._init_problem()` の `self.model.wp_id += self.wp_id_offset` | 解き直しのたびに `_init_problem()` が呼ばれ、オフセットが最大 6 回分加算される |
| 曲率 0 を失敗とみなす | `MPC.get_control()` の `np.all(use_control_signals)` | 直線では曲率 0 が正しい解なのに、解き直しと安全マージン緩和が走る。判定は OSQP のステータスで行うべき |
| 先頭の舵角変化が QP の外で制限される | `MPC.get_control()` の `np.clip(delta, ...)` | QP は u_0 と前回指令の差を制約しない。解いた後にクリップするため、予測軌跡と実際の指令が一致しない |
| 舵角速度の制限を曲率の差にそのまま適用 | `MPC._init_problem()` の `steering_rate_matrix` | QP の変数は曲率 κ なのに、上下限は舵角速度 × Ts。大舵角ほどずれる |
| `R[1] = 0` | `config.yaml` | 曲率にコストがなく、解が一意に定まりにくい |
| 例外処理が `ValueError` を捕まえない | `MPC.get_control()` の `except TypeError or ValueError:` | `TypeError or ValueError` は `TypeError` と評価される |
| `drive()` の結果が使われない | `MPCController._control()` | `drive()` で更新した位置と s は、次の周期の `update_states()` で上書きされる |
| 速度プロファイルの計算が無駄 | `_create_reference_path_from_autoware_trajectory()` | `compute_speed_profile()`（QP）で計算した参照速度を、直後に trajectory の速度で上書きしている |
| `v_max` パラメータ変更時の単位不整合 | `param_cb` の `mpc_cfg.v_max = param.value` | 初期値は m/s だが、変更時は km/h のまま代入される。また全 waypoint の参照速度を `v_max` で上書きする（次の参照パス再構築で trajectory の速度に戻る） |
| V2X の予測時間が短い | `MPCController._initialize()` の `_v2x_t_samples` | 予測は 0 〜 N / `control_rate`（0.5 秒）だが、MPC のホライズンは距離ベース（約 12 m）で、20 km/h では約 2 秒先まで見ている |
| 最寄り waypoint の全探索 | `BicycleModel.get_closest_waypoint()` | 毎周期、全 waypoint との距離を計算している |
| コールバックと制御ループの排他なし | `MPCController` | コールバック（別スレッド）が書き換える odometry・trajectory・障害物を、制御ループがロックなしで読む |
| QP を毎周期作り直す | `MPC._init_problem()` | `osqp.OSQP()` を毎周期生成して setup するため、warm start が効かない |
| 経路制約表がその場で書き換わる | `MPC._init_problem()` の `ub -= safety_margin_diff` | 障害物なしのとき、安全マージンを緩めて解き直すと、事前計算した経路制約表の行（numpy の view）が書き換わり、元に戻らない |
| 障害物ありの経路制約が狭まる一方 | `ReferencePath.update_path_constraints()` の `wp.ub_sm` / `wp.lb_sm` | 前回の `ub_sm` / `lb_sm` が次の周期の上限になり、V2X の更新か参照パスの再構築で `reset_dynamic_constraints()` されるまで広がらない |
| 地図の端の障害物で止まる | `Map.add_obstacles()` | 障害物を描く正方形が地図の端にかかると numpy のスライスと mask の形が合わず `IndexError` になる |
| 周回しない経路の終端で止まる | `MPC._init_problem()` の `xmin_dyn[self.nx::self.nx] = lb` | `circular: false` で残りの waypoint が N より少なくなると、経路制約表の行（長さ N）と horizon の長さが合わず `ValueError` になる |
