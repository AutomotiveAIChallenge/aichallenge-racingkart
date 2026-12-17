# MPC コントローラ設計（multi_purpose_mpc_ros）

> 仕様ドキュメント（現仕様の正）。最終確認: 2026-12-05。文書運用方針は [docs/README.md](../README.md) を参照。

`multi_purpose_mpc_ros` の内部設計（構成、処理の流れ、QP の定式化、各モジュールの責務、設定、テスト、既知の問題）を記述する。launch での組み込み方やトピック互換性などの統合仕様は [mpc-integration.md](mpc-integration.md) を参照。

元実装は [Multi-Purpose-MPC](https://github.com/matssteinweg/Multi-Purpose-MPC)（Mats Steinweg）で、これを ROS 2 ノード化・拡張したもの（Python 版）。それを C++ に移植したものが C++ 版。

## 概要

- 経路上の距離 s を独立変数とする空間ベース（spatial）の線形時変 MPC。状態は経路からの横ずれ e_y、方位ずれ e_ψ、経過時間 t の3つ、入力は速度 v と曲率 κ の2つ。
- 参照パスと参照速度は `/planning/scenario_planning/trajectory`（`simple_trajectory_generator` が出力）から取得する。
- 走行可能幅（e_y の上下限）は、MPC が持つ occupancy grid map（OGM）から計算する。
- QP は OSQP で毎周期解く。制御周期は `control_rate`（40Hz）。
- オプションで V2X の他車両位置から将来位置を予測し、OGM に障害物として描き込んで回避する（`use_obstacle_avoidance=true`）。

## 実装と切り替え

同じパッケージに C++ 版と Python 版がある。`aichallenge_submit_launch/launch/control/mpc.launch.xml` の `use_cpp_mpc` で切り替え、既定は C++ 版。`track` 引数で `config.yaml` / `config_<track>.yaml` を切り替える。

| 実装 | 起動するもの | config の渡し方 | 位置づけ |
|---|---|---|---|
| C++ 版（既定） | `mpc_controller_node`（composable node `multi_purpose_mpc_ros::MpcControllerNode`） | ROS パラメータ `config_path` | 既定の実装 |
| Python 版（`use_cpp_mpc:=false`） | `mpc_controller`（Python スクリプト） | `--config_path` 引数 | 移植元 |

C++ 版は Python 版と同じ結果を出すように移植し、その後、既知の問題の一部を C++ 版だけで直した（[既知の問題](#既知の問題)）。ノード名、トピック、config ファイル、ROS パラメータは両方で同じ。違いは [Python 版との違い](#python-版との違い) にまとめた。移植した時点の C++ 版から変えた点の一覧は、最後の [C++ 移植後のリファクタリングで変わったもの](#c-移植後のリファクタリングで変わったもの) にある。

## ディレクトリ構成

```txt
multi_purpose_mpc_ros/
├── CMakeLists.txt            # C++ のビルド、Python パッケージとスクリプトの install
├── package.xml
├── README.md
├── config/
│   ├── config.yaml           # デフォルトのコース用
│   └── config_kashiwanoha.yaml  # track:=kashiwanoha 用
├── data/                     # OGM（デフォルトのコースは直下、他のコースは <track>/ 配下）
│   ├── occupancy_grid_map.pgm / .yaml  # デフォルトのコース
│   └── kashiwanoha/          # 柏の葉
├── src/                      # C++ 版
│   ├── mpc_controller_node.{hpp,cpp}  # ROS 2 ノード（MpcControllerNode）
│   ├── config_loader.{hpp,cpp}        # config.yaml と OGM の読み込み（ファイル IO）
│   ├── tuning.{hpp,cpp}               # チューニング用の ROS パラメータの宣言・反映・検査
│   ├── execution_stats.{hpp,cpp}      # 制御周期と処理時間の計測
│   ├── mpc_controller.{hpp,cpp}       # 1 周期の処理（MpcController、コア）
│   ├── mpc_controller_config.hpp      # config.yaml の値（MpcControllerConfig、コア）
│   ├── message_conversion.{hpp,cpp}   # ROS メッセージと MPC の型の変換（コア）
│   ├── mpc.{hpp,cpp}                  # MPC の本体：求解・解き直し・前回の解の利用（Mpc、コア）
│   ├── mpc_qp.{hpp,cpp}               # QP の組み立て（build_qp、コア）
│   ├── osqp_solver.{hpp,cpp}          # OSQP C API のラッパー（コア）
│   ├── reference_path.{hpp,cpp}       # 参照パス・走行可能幅・車両の最寄り waypoint（コア）
│   ├── path_constraints.{hpp,cpp}     # 経路制約（障害物ありと、障害物なし）（コア）
│   ├── spatial_bicycle_model.{hpp,cpp}  # 空間ベースのバイシクルモデル（コア）
│   ├── occupancy_grid_map.{hpp,cpp}   # OGM の前処理と障害物の描き込み（コア）
│   ├── v2x_vehicle_tracker.{hpp,cpp}  # V2X 他車両の速度推定と等速予測（コア）
│   ├── geometry.{hpp,cpp}             # line_aa の移植、角度の正規化（コア）
│   └── log_message.hpp                # コアが返すログメッセージの種類と本文（コア）
├── multi_purpose_mpc_ros/    # Python 版
│   ├── mpc_controller.py     # ROS 2 ノード（MPCController）
│   ├── v2x_vehicle_tracker.py   # V2X 他車両の速度推定と等速予測（rclpy 非依存）
│   ├── execution_stats.py    # 制御周期と処理時間の計測（use_stats=true で出力）
│   ├── common.py             # 引数解析、dict→namedtuple 変換
│   └── core/
│       ├── MPC.py            # QP の構築と求解（MPC）
│       ├── reference_path.py # 参照パス・走行可能幅・経路制約（ReferencePath）
│       ├── spatial_bicycle_models.py  # 空間ベースのバイシクルモデル（BicycleModel）
│       ├── map.py            # OGM の読み込みと障害物の描き込み（Map, Obstacle）
│       └── utils.py          # 単位変換、OSQP の求解（`solve_osqp`。解がないときの解を None にそろえる）
├── scripts/                  # Python 版の起動
│   └── mpc_controller           # main: 引数解析・ノード生成・制御ループ実行・終了時の停止処理（launch から呼ばれる）
└── test/
    ├── test_<クラス名>.cpp            # C++ 版の単体テスト
    ├── test_closed_loop.cpp           # Mpc と簡単な車両モデルの閉ループのテスト
    ├── test_utils.hpp                 # 単体テストの共通ヘルパー（地図・参照パス・config。ROS メッセージを使わない）
    ├── test_message_utils.hpp         # ROS メッセージ（trajectory、odometry）を作るヘルパー
    ├── test_mpc_controller_node.cpp   # C++ 版ノードの結合テスト
    └── test_v2x_vehicle_tracker.py    # Python 版の pytest（CMake には登録していない）
```

## 入出力トピック

| 方向 | トピック | 型 | 用途 |
|---|---|---|---|
| 入力 | `/localization/kinematic_state` | `nav_msgs/Odometry` | 自己位置・速度 |
| 入力 | `planning/scenario_planning/trajectory` | `autoware_auto_planning_msgs/Trajectory` | 参照パス・参照速度（QoS: BEST_EFFORT / KEEP_LAST 1） |
| 入力 | `control/control_mode_request_topic` | `std_msgs/Bool` | true で制御有効化 |
| 入力 | `/control/mpc/stop_request` | `std_msgs/Empty` | 制御無効化（減速停止） |
| 入力 | `/v2x/vehicle_positions` | `v2x_msgs/V2XVehiclePositionArray` | 他車両位置（`use_obstacle_avoidance=true` 時のみ購読） |
| 出力 | `/control/command/control_cmd` | `autoware_auto_control_msgs/AckermannControlCommand` | 制御指令（舵角に `steering_tire_angle_gain_var` を乗算）。`control/mpc.launch.xml` の remap で `/control/control_mode_selector/auto/control_cmd` に付け替えて起動する |
| 出力 | `/control/command/control_cmd_raw` | 同上 | ゲイン乗算前の制御指令 |
| 出力 | `/mpc/prediction` | `visualization_msgs/MarkerArray` | 予測軌跡（約 4Hz） |
| 出力 | `/mpc/ref_path` | `visualization_msgs/MarkerArray` | 参照パス（transient_local、起動時に1回） |

`/mpc/prediction` と `/mpc/ref_path` は、評価環境の RViz で表示するため、それぞれ Autoware のダミートピック名（`.../obstacle_stop_planner/virtual_wall`、`.../behavior_path_planner/debug/bound`）にも同じ内容を publish する。

## ROS パラメータ

| パラメータ | 既定値 | 説明 |
|---|---|---|
| `config_path` | なし（必須） | config ファイルのパス（C++ 版のみ。Python 版は `--config_path` 引数） |
| `use_obstacle_avoidance` | false | V2X による他車両回避を有効化 |
| `use_stats` | false | 制御周期と処理時間のログ出力（1000 周期ごと） |
| `v_max`, `Q0`〜`Q2`, `R0`, `R1`, `QN0`〜`QN2`, `ay_max`, `accel_low_pass_gain`, `steer_low_pass_gain`, `steering_tire_angle_gain_var`, `wp_id_offset` | config の値 | 実行中に `ros2 param set` で変更可能（チューニング用）。C++ 版は、MPC を作る前の変更も作るときに使う（Python 版は捨てる）。C++ 版は、起動時に与えた値（launch の `<param>` や `--ros-args -p`）も config の値の代わりに使う（Python 版はパラメータに表示されるだけで、MPC は config の値を使う）。C++ 版は範囲外の値を拒否する（負の `v_max`・重み・`ay_max`・`wp_id_offset`、0 以下の `steering_tire_angle_gain_var`、0〜1 の外のローパスのゲイン、NaN と無限大。`ros2 param set` は失敗して理由を表示し、値は変わらない。起動時の値が範囲外なら、例外でノードの起動を止める） |

## config のキー

config は、ノードが自前でファイル（config.yaml）を読んでいる（C++ 版は yaml-cpp、Python 版は PyYAML）。リポジトリ内の他のパッケージのように `ros__parameters` 形式の `*.param.yaml` を `declare_parameter` で読む形にしていないのは、C++ 版と Python 版で同じ config ファイルを使うため（Python 版との互換性）。

**Python 版を削除したら、config を `ros__parameters` 形式に変え、`declare_parameter` だけで読むようにする。** そうすると `config_loader` の yaml の読み込みが不要になり、チューニング用のパラメータを「config の値を既定値にして宣言し直す」二重管理もなくなる。

| キー | 説明 |
|---|---|
| `common.save_config` | true なら起動時に config を `share/multi_purpose_mpc_ros/log/<日時>/` にコピー |
| `map.yaml_path` | OGM の yaml（パッケージ share からの相対パス） |
| `reference_path.resolution` | waypoint 間隔の目安 [m] |
| `reference_path.smoothing_distance` | 平滑化の移動平均の片側点数 |
| `reference_path.max_width` | 左右の走行可能幅を探索する最大距離 [m] |
| `reference_path.circular` | trajectory が閉ループか（閉ループ→true / 開経路→false）。true のとき、最後の waypoint の次は最初の waypoint になる |
| `bicycle_model.length` | ホイールベース L [m] |
| `bicycle_model.width` | 車幅 [m]（安全マージン込み）。`width / √2` を経路制約から差し引く |
| `mpc.N` | 予測ホライズン（waypoint 数） |
| `mpc.Q` / `mpc.QN` / `mpc.R` | 状態 [e_y, e_ψ, t] / 終端状態 / 入力 [v, κ] の重み。`R[1]`（曲率が参照経路の曲率からずれることへの重み）は 1e8。0 だと直線で舵が振れた（[既知の問題](#既知の問題)）。値は小数点を付けて書く（`1e8` と書くと、Python 版の PyYAML は文字列として読む） |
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
| `mpc.follow_center_of_drivable_area` | 横位置の目標。false（既定）なら参照経路（trajectory）そのもの、true なら走行可能領域の中央（経路制約の中央）。C++ 版だけが使う（Python 版はこのキーを読み飛ばし、常に中央を目標にする） |
| `v2x_obstacle_avoidance.vehicle_radius` | 他車両を表す円の半径 [m] |
| `v2x_obstacle_avoidance.v_max_safety` | 推定速度の上限 [m/s]（超えたら 0 扱い） |
| `v2x_obstacle_avoidance.position_jump_threshold` | 位置の跳びとみなす距離 [m] |

C++ 版はすべてのキーを必須として読む（Python 版は `v2x_obstacle_avoidance` を回避が有効なときだけ読む）。

## C++ 版の設計

### 設計方針

| 方針 | 内容 | 理由 |
|---|---|---|
| 移植時の正解は Python 版 | クラス分けと処理の順番を Python 版に合わせる | 移植時に golden データで 1 対 1 に比べ、ずれたときに原因を追いやすくするため（[Python 版との等価性](#python-版との等価性移植時)） |
| ロジックと ROS を分ける | コアは `rclcpp::Node`・`now()`・ファイル IO・publish・ログを持たない。入力は引数、出力は戻り値 | ROS を起動せずに単体テストできる（Autoware のクラス設計のガイドライン） |
| 外から見た仕様は Python 版と同じ | config.yaml、トピック名、ROS パラメータ、実行中のパラメータ変更、マーカー | launch の引数で切り替えて比べるため |
| 既知の問題は移植の後で直す | 移植時は `wp_id_offset` の累積なども Python 版と同じ挙動にし、その後の commit で一部を直した（Python 版は直していない） | 移植の差分と挙動の変更を混ぜないため |
| 結果に影響しない処理は移植しない | 結果が使われない `drive()`、上書きされる速度プロファイルの QP、呼ばれない関数、書き込むだけの値。最寄り waypoint を走行距離 s に直して s から引き直す処理（`update_states()` → `get_current_waypoint()`）も、同じ waypoint に戻るので持たない | どの設定でも結果が変わらないことを確認済み（s の引き直しは、2 つのコースの trajectory から作った参照パスの全 waypoint で確認） |
| 参加者が読める C++ で書く | サンプルコードなので、テンプレート、`auto` 引数のラムダ、構造化束縛、`constexpr` 関数を使わない。同じ名前を数か所に書くことになっても、1 行ずつ並べて書き、書き漏れはテストで検出する（例：チューニング用のパラメータは、`tuning.cpp` に `declare_parameter` の列、名前ごとの `if`、値の検査の 3 つを並べて書いてある）。コードのコメントは、Python 版を読んでいなくても分かるように処理の内容を書く（Python 版との対応はこの文書に書く） | 重複を減らすより、読んで追えることを優先する |
| ソルバは Python 版と同じ設定 | OSQP の C API を直接使い、既定の設定で毎周期作り直す | `osqp_interface` は既定の `eps_abs` と `polish` が Python 版と違う |

### 全体構成

```txt
ノード層（ROS 2 とファイル IO）: libmulti_purpose_mpc_ros_ros
  MpcControllerNode   受信コールバック・timer・publish・ログ・ROS パラメータ
  config_loader       config.yaml → MpcControllerConfig、PGM / yaml → 地図
  tuning              チューニング用の ROS パラメータの宣言・反映・検査
  ExecutionStats      制御周期と処理時間の計測（use_stats）

      │ odom / trajectory / V2X / 停止要求          ▲ 完成した指令・マーカー・メッセージ
      ▼                                            │

コア（rclcpp::Node 非依存）: libmulti_purpose_mpc_ros
  MpcController                 1 周期の処理
  ├─ message_conversion         ROS メッセージと MPC の型の変換（入力 → 位置・参照パス、出力 → 指令・マーカー）
  ├─ Mpc                        MPC の本体：求解・解き直し・前回の解の利用
  │   ├─ mpc_qp                    QP の組み立て（引数だけで決まる関数 build_qp）
  │   ├─ path_constraints          経路制約（障害物ありと、障害物なし）
  │   ├─ spatial_bicycle_model     to_spatial_state / spatial_state_to_pose / linearize
  │   └─ osqp_solver               OSQP C API のラッパー
  ├─ ReferencePath              waypoint・走行可能幅・車両の最寄り waypoint
  ├─ OccupancyGridMap           2 値化・穴埋め・障害物の描き込み
  └─ V2xVehicleTracker          V2X 他車両の速度推定と等速予測
  geometry                      line_aa の移植・角度の正規化（共通）
  log_message                   コアが返すログメッセージ（共通）
```

- ファイルはすべて `src/` にある。外部に公開しないので、ヘッダも `src/` に置いている。
- namespace はリポジトリ内の他のパッケージに合わせてパッケージ名の `multi_purpose_mpc_ros`（`autoware::` は付けない）。
- ノードは composable node で、実行ファイル `mpc_controller_node` も作る。
- `config_loader` は ROS には依存しない（yaml-cpp と標準ライブラリだけ）が、ファイル IO なのでコアから外してノード層に置いている。

### クラスの役割と Python 版との対応

| C++ | 層 | 役割 | Python 版 |
|---|---|---|---|
| `MpcControllerNode` | ノード | 受信したメッセージを保持し、timer で `MpcController` を呼んで結果を publish する。ログ、ROS パラメータ、save_config。チューニング用のパラメータは `tuning` の関数で宣言・反映・検査する | `MPCController` の ROS 部分、`scripts/mpc_controller` |
| `tuning` | ノード | チューニング用の ROS パラメータ（実行中に変えられる config の値）をまとめたファイル。宣言（`declare_tuning_parameters(node, config)` の `declare_parameter` の列。戻り値を config に書き戻す）、新しい値を config に書く処理（`apply_tuning_parameter()` の名前ごとの `if`）、値の検査（`find_invalid_tuning(config)` の項目ごとの `if`。範囲外・NaN・無限大なら理由を返す）。パラメータを足すときは、この 3 つの関数に足す | `param_cb`、`declare_parameter` |
| `config_loader` | ノード | config.yaml を読んで `MpcControllerConfig` にする。PGM と地図の yaml を読む | `_load_config()`、`Map.__init__()` の読み込み |
| `ExecutionStats` | ノード | 制御周期と処理時間を 1000 周期ごとにログに出す | `ExecutionStats` |
| `MpcController` | コア | 1 周期の処理（参照パスの作り直し、障害物の描き直し、状態の更新、求解、指令の整形（`shape_command`：停止時の減速、加速度の計算、ローパス、NaN や無限大の指令の停止指令への置き換え））。メッセージとの変換は `message_conversion` を使う | `MPCController._control()`、`run()` の初期化 |
| `message_conversion` | コア | ROS メッセージと MPC の型の変換（純関数）。odometry から位置と向き、trajectory から参照パス、指令とマーカーのメッセージの組み立て。コアで ROS メッセージ型を使うのは、ここと `MpcController` の入出力、`V2xVehicleTracker::update()`（V2X のメッセージを受け取る）だけで、`Mpc` より下は使わない | `yaw_from_quaternion()`、`_create_reference_path_from_autoware_trajectory()`、指令とマーカーの publish 部分 |
| `Mpc` | コア | MPC の本体（1 周期の求解）。`compute_control()` が次の順に呼ぶ：horizon の起点（`horizon_start`）、安全マージンを緩めながらの求解（`solve_with_relaxation`。1 回分は `solve_with_margin` で、経路制約を求めて `build_qp` で QP を作り OSQP で解く。MPC の状態は書き換えない）、解があれば解を覚えて先頭の指令を作り（`use_solution`）、なければ前回の解の続きを使う（`use_previous_solution`。OSQP の失敗を含む） | `MPC` |
| `mpc_qp` | コア | パラメータと 1 回分の入力（horizon、開始 waypoint、初期状態、予測曲率、経路制約）から P, q, A, l, u を組み立てる（`build_qp`、引数だけで決まる）。変数と制約の行の位置を返す `QpLayout` を持つ | `MPC._init_problem()` |
| `ReferencePath` | コア | trajectory の点列から waypoint（位置・方位・曲率）を作り（`circular` なら、最後の点から最初の点への区間も補間し、移動平均と前後の点を周回で取って、重複のない 1 周分にする）、左右の走行可能幅を地図から測り、最寄りの trajectory 点の速度を割り当てる。車両の最寄り waypoint を求める（`find_closest_waypoint`） | `ReferencePath`、`_assign_velocity_from_trajectory()`、`BicycleModel` の最寄り waypoint の計算 |
| `path_constraints` | コア | 障害物を描いた地図で、各 waypoint の空き区間を探し、つながる組み合わせを選び、境界を平滑化する（`obstacle_path_bounds`）。障害物なしの経路制約を waypoint の幅から求める（`simple_path_bounds`）。安全マージン（`safety_margin`）。障害物ありの部分は地図上の幾何の処理で、MPC の本筋ではない | `ReferencePath.update_path_constraints()`、`update_simple_path_constraints()` |
| `spatial_bicycle_model` | コア | 地図座標と経路基準の状態の変換、線形化（純関数） | `BicycleModel` |
| `OccupancyGridMap` | コア | PGM の画素の 2 値化と小さな穴埋め、座標変換、円形障害物の描き込みとリセット | `Map` |
| `V2xVehicleTracker` | コア | 車両ごとの直近 2 サンプルから速度を推定し、等速で予測する。警告は戻り値で返す | `V2XVehicleTracker` |
| `osqp_solver` | コア | scipy と同じ形の CSC 行列（0 を落とし、行番号を昇順）を作り、OSQP を既定の設定で解く | `osqp.OSQP()` |
| `geometry` | コア | `skimage.draw.line_aa` の移植、角度の正規化、正の剰余 | skimage、numpy |
| `log_message` | コア | コアがログを出す代わりに返すメッセージ（`LogMessage`）とその種類（`LogMessageKind`）。ノードが種類ごとにログレベルを決めて出す（毎周期出うるものは種類ごとに 5 秒に 1 回に間引く） | `print()`、`get_logger()` |

## 処理の流れ（C++ 版）

### 起動

```txt
launch（use_cpp_mpc の既定 true）
  └─ MpcControllerNode のコンストラクタ
       1. ROS パラメータ use_obstacle_avoidance / use_stats / config_path を読む
       2. config.yaml の内容をログに出し、load_config() で MpcControllerConfig にする
       3. load_occupancy_grid_map(share + map.yaml_path) で地図を読む（2 値化・穴埋め）
       4. save_config: true なら share/log/<日時>/config.yaml にコピーする
       5. チューニング用の ROS パラメータ（v_max、Q0〜QN2 など）を 1 つずつ declare_parameter で宣言する。
          既定値は config の値で、戻り値（起動時に与えた値があればその値）を config に書き戻す。
          範囲外の値があれば例外で止める（find_invalid_tuning()。config の値も同じ検査を通る）
       6. publisher / subscription と timer（control_rate、ROS の時計に追従）を作る

timer（40 Hz）
  ├─ odometry か trajectory がまだない → 5 秒ごとに WARN を出して戻る
  ├─ 初めて両方そろった → MpcController::create()
  │     ├─ 参照パスを作れない → 5 秒ごとに ERROR を出して戻る（次の周期で再試行）
  │     └─ 作れた → それまでに届いた V2X（直近 2 件）を渡し、/mpc/ref_path を publish
  └─ 作成済み → 1 制御周期（次節）
```

### 1 制御周期（`MpcController::run()`）

ノードの timer が、保持している最新の odometry と trajectory、現在時刻、制御の有効 / 無効を渡す。中の順番は Python 版の `_control()` と同じ。

| # | 処理 | 場所 |
|---|---|---|
| 1 | 前回からの時間 dt を計算し、周期数を 1 増やす | `MpcController::run` |
| 2 | 100 周期ごとに、最新の trajectory から参照パスを作り直す。障害物ありなら先に地図をリセットし、障害物のない地図で幅を測る | `rebuild_reference_path` → `ReferencePath::create` |
| 3 | V2X が更新されていれば、地図をリセットし、参照パスの近く（`max_width / 2 + vehicle_radius + 0.5` m 以内）の予測位置だけを円として描く | `redraw_obstacles` → `OccupancyGridMap::add_obstacles` |
| 4 | odometry から位置と向きを取り出し、最寄り waypoint を更新する | `set_vehicle_pose` → `find_closest_waypoint` |
| 5 | MPC を解いて速度と舵角を得る（次節） | `Mpc::compute_control` |
| 6 | 停止要求の後は、速度指令を前回の値から `a_min` で減らす（0.5 m/s 未満で 0） | `MpcController::shape_command` |
| 7 | 加速度 = 100 ×（速度指令 − 実速度）を `[a_min, a_max]` に切り詰め、加速度と舵角に一次ローパスをかける | `MpcController::shape_command` |
| 8 | 速度・舵角・加速度のどれかが NaN か無限大なら、停止指令（速度 0、加速度 `a_min`、舵角は前回のまま）に置き換え、WARN のメッセージを返す。置き換えた後の値を前回の指令として覚える | `MpcController::shape_command` |
| 9 | ゲインを掛ける前（control_cmd_raw）と掛けた後（control_cmd）の指令を、stamp まで埋めて組み立てる。約 0.25 秒ごとに予測軌跡のマーカーも作る | `create_command`、`create_prediction_marker` |
| 10 | ノードが publish し、返ってきたメッセージをログに出す（通知は INFO、異常は WARN、メッセージの種類ごとに 5 秒に 1 回に間引く） | `MpcControllerNode::on_timer` |

### MPC の求解（`Mpc::compute_control()`）

```txt
最寄り waypoint を現在の waypoint とし、状態を経路基準（e_y, e_ψ）に変換する
horizon は wp_id_offset だけ先の waypoint から始める（1 周期に 1 回だけ足す）
周回しない経路の終端では、残りの waypoint の数まで horizon を縮める
  │
  ▼
前回の解から各ステップの曲率を予測する（predict_kappa、1 周期に 1 回）
  │
  ▼
compute_path_bounds(安全マージン)
  ├─ 障害物あり → obstacle_path_bounds（空き区間を探して選び、平滑化）
  └─ 障害物なし → simple_path_bounds（horizon の各 waypoint の幅から安全マージンを引く。
                  幅が足りない waypoint は上下とも 0。周回しない経路の終端より先は最後の waypoint を使う）
  │
  ▼
build_qp（mpc_qp。引数だけで決まる）
  ├─ 各ステップを線形化し、予測した曲率から速度の上限を決める
  └─ P, q, A, l, u を組み立てる（次節の定式化）
  │
  ▼
OSQP で解く（毎回作り直し・既定の設定）
  │
  ├─ 解がある（infeasible でない） ──────────────────────────────┐
  └─ 解がない → マージンを 4/5, 3/5, …, 0 倍にして最大 5 回解き直す │
     （solve_with_relaxation。前の周期も解けていなければ、         │
       途中で解けても 0 倍まで緩め続ける）                          │
     （OSQP の setup や solve の失敗も、解がないものとして扱う）    │
     （収束しないまま返った解は、解があるものとして使い WARN を出す）│
                                                                  ▼
                                         最後の解はある？（infeasible でない）
                                           ├─ ある → 曲率を舵角に換算し、前回の舵角から
                                           │         舵角速度 × Ts の範囲に切り詰め、予測軌跡を作る
                                           └─ ない → 前回の解の次のステップの入力を使い、失敗回数を数える
```

#### Python 版から移植した作り（理由は推測）

次の 3 つは MPC の考え方からは少し不自然に見えるが、Python 版の挙動をそのまま移植したもの。なぜそう作られたかはコードにもコメントにもほとんど書かれていないので、「理由」の列は移植した側の推測である（元実装の README や論文は確認していない）。

| 作り | C++ 版 / Python 版 | 由来（確認した事実） | 理由（推測） |
|---|---|---|---|
| horizon を `wp_id_offset` 個先の waypoint から始めるが、初期状態（e_y, e_ψ）は今の waypoint で測ったものをそのまま使う | `Mpc::horizon_start()` / `MPC._init_problem()` の `self.model.wp_id += self.wp_id_offset` | 元実装（Multi-Purpose-MPC）にはなく、このリポジトリの Python 版で足された。コメントは「Consider control delay」だけ | 指令が効くころには車が先に進んでいるので、参照の曲率・速度・経路の幅を少し先の waypoint から取り、先の道の形に合わせて早めに舵を切らせる。遅れのあいだの車の動きをモデルで予測して初期状態にする方法に比べた、簡単な近似と思われる。ずらす量は距離（waypoint の個数）なので、補う時間は速度で変わる（2 個は 20 km/h で約 0.36 秒分、5 km/h で約 1.4 秒分） |
| 前回の解の曲率を 1 ステップずらして、各ステップの速度の上限（`sqrt(ay_max / \|κ\|)`）に使う | `Mpc::predict_kappa()`、`mpc_qp.cpp` の `velocity_limits()` / `MPC._init_problem()` の `kappa_pred`、`vmax_dyn` | 元実装からある。理由を書いたコメントはない | 横加速度の制約は速度と曲率の積になり、どちらも QP の変数なのでそのままでは QP にならない。曲率を「前回の解での予定」で固定すれば、速度だけの上限になり QP のまま解ける。1 ステップずらすのは、前回の解の 1 ステップ目が、1 ステップ進んだ今の 0 ステップ目に当たるから（前回の解を次の周期に使い回すときの一般的なやり方）。ただし実際には制御周期ごとに 1 ステップずらしており、ずらしすぎになっている（[既知の問題](#既知の問題)） |
| 予測位置のマーカーを、ステップ 0 と 1 を除いたステップ 2 〜 N − 1 から作る | `mpc.cpp` の `predicted_positions()` / `MPC.update_prediction()` の `for n in range(2, N)` | 元実装からある。関数の説明は「主に表示のため」だけで、2 から始める理由は書かれていない | 不明（推測できる材料がない）。表示用の処理なので、制御の結果には影響しない |

## QP の定式化

C++ 版の `build_qp()`（`mpc_qp.cpp`）と Python 版の `MPC._init_problem()` で、曲率の変化の上限と e_y の目標値（下の「コスト」）を除いて同じ。変数と制約の行（A, l, u）の並びは `mpc_qp.hpp` のコメントにまとめてあり、その位置は `QpLayout`（`layout.state(n, i)`、`layout.bound_row(...)`、`layout.rate_row(n)` など）で求める。`build_qp()` もテストも、位置を手で計算せず `QpLayout` を使う。予測ホライズン N は waypoint 数（距離ベース）。waypoint は、trajectory の隣り合う点の間を「区間の長さ ÷ `reference_path.resolution`（1.0 m）」個（切り捨て、最低 1 個）に等分して作る。2 つのコースの trajectory は点の間隔が約 1 m（0.90〜1.09 m）なので、waypoint は trajectory の点と同じ数になる（デフォルトのコースは、最初の点と同じ最後の 1 点を捨てるので、350 点から 349 個）。平滑化の後の間隔は、デフォルトのコースで平均 0.99 m（0.92〜1.03 m）、kashiwanoha で平均 1.00 m（0.91〜1.00 m）。N=20 では約 20 m 先まで予測する。

### 変数

- 状態 x_n = [e_y, e_ψ, t]（n = 0..N）
- 入力 u_n = [v, κ]（n = 0..N−1）。舵角は δ = arctan(κL)（L = `bicycle_model.length`）で換算する。

### 等式制約（動力学）

- x_0 = 現在の空間状態（`to_spatial_state()` で計算）
- x_{n+1} = A_n x_n + B_n u_n + f_n − B_n u_ref,n（参照点 (v_ref, κ_ref, Δs) まわりに線形化）

### 不等式制約

- e_y の上下限：経路制約 lb_n ≤ e_y,n ≤ ub_n（n ≥ 1）。e_ψ, t は制約なし。
- 速度：0 ≤ v_n ≤ min(`v_max`, √(`ay_max` / |κ_pred|))。κ_pred は前回解の曲率列を1つずらしたもの。`use_max_kappa_pred: true` なら n 以降の最大 |κ_pred| を使う。
- 曲率：|κ_n| ≤ tan(`delta_max_deg`) / L
- 曲率の変化：|κ_{n+1} − κ_n| ≤ `steer_rate_max` / `steering_tire_angle_gain_var` × Δt_n（n = 0..N−2）。Δt_n = Δs_n / v_ref,n は、ステップ n を参照速度で進むのにかかる時間。v_ref,n = 0 のステップは制限しない。Python 版は Δt_n の代わりに制御周期 Ts を使う（[Python 版との違い](#python-版との違い)）。

### コスト

- 状態：Σ (x_n − x_ref,n)ᵀ Q (x_n − x_ref,n) + 終端 QN。e_y の目標値は、C++ 版の既定（`follow_center_of_drivable_area: false`）では**参照線（0）**。この場合も e_y は経路制約の中に制限されるので、trajectory が道路の端から安全マージンより近い所では trajectory まで寄れない。障害物回避ありで、障害物が trajectory をふさぐ所も同じで、空いている幅の中央ではなく、障害物から安全マージンだけ離れた境界に沿って走る。余裕を持たせたいときは `true` にする。`true` にすると**走行可能幅の中央 (lb_n + ub_n) / 2** が目標になる（元実装と Python 版の作り。trajectory を横に動かしても走る位置はほとんど変わらない）。既定（false）での走行は、AWSIM の 2 つのコースで、障害物回避のオン・オフどちらでも確かめた（kashiwanoha は「既知の問題」を参照）。trajectory が走行可能領域の外にかかる所では、安全マージンを緩めて解き直す周期や、収束しないまま返った解を使う周期が出て、走行がぎこちなくなる（trajectory は走行可能領域の中に作る）。2 つのコースの地図と trajectory を使った閉ループ（「既知の問題」の冒頭を参照）では、解けない周期はなく、trajectory からの横ずれは最大 0.69 m（デフォルトのコース）と 0.65 m（kashiwanoha）。
- 入力：Σ (u_n − u_ref,n)ᵀ R (u_n − u_ref,n)。u_ref = [v_ref, κ_ref]（waypoint の参照速度と曲率）。

### 求解後の処理

1. 解けなかった場合（infeasible）、安全マージンを 4/5, 3/5, … , 0 倍に緩めて最大 5 回解き直す。Python 版は、解けても曲率列に 0 が含まれる場合に解き直す（[既知の問題](#既知の問題)）。
2. 曲率を舵角に換算し、先頭の舵角を前回指令から `steer_rate_max`（ゲイン換算後）× Ts の範囲にクリップする。
3. 解き直しても解けなかった場合（OSQP のステータスが infeasible。Python 版では解が None になり `TypeError` で検出する。osqp 1.x は解がないときに 2143289344.0 で埋めた解を返す（OSQP の `OSQP_NAN` が NaN になっていない。[osqp#242](https://github.com/osqp/osqp/issues/242)）ので、`solve_osqp()` が None にそろえる）は、前回解の次ステップの入力を使う。それを使い切ると速度・舵角 0 を出す。C++ 版は、OSQP の setup や solve が失敗した場合（行列の NaN、l > u など）も同じように扱い、その周期に 1 回 WARN を出す。
4. OSQP が収束しないまま返した解（ステータスが `solved` 以外で infeasible でもないもの。既定の反復回数の上限 4000 回に達した `solved inaccurate` など）は、解としてそのまま使う。C++ 版は、その周期に WARN を出す（`QpSolution::inaccurate`。[既知の問題](#既知の問題)）。
5. 車両の位置が NaN のときは、OSQP は失敗にならず（ステータスは `solved`）、解の舵角が NaN になる。C++ 版は、`Mpc` の外（`MpcController::shape_command`）で指令を検査し、NaN や無限大なら停止指令に置き換える（上の「1 制御周期」の表の 8）。

## 状態を持つ場所

C++ 版は、Python 版がオブジェクトの中で書き換えている状態をほぼ同じように持っている。経路制約（障害物ありの waypoint ごとの `ub_sm` / `lb_sm`、障害物なしの経路制約表）は、C++ 版では周期をまたいで持たず、毎回計算する。

| 状態 | 持つ場所（C++） | 書き換えるところ | 備考 |
|---|---|---|---|
| 周期数、前回の時刻、前回の加速度と指令 | `MpcController` | `run()`（周期数と時刻）、`shape_command()`（加速度と指令） | 参照パスの作り直し、マーカーの間隔、停止時の減速、ローパスに使う |
| 参照パスと、その frame_id | `MpcController` | 作るとき、`rebuild_reference_path()` | 100 周期ごとに、最新の trajectory から作り直す。作り直せなかったときは、前のものを使い続ける |
| config と MPC のパラメータ | `MpcController`、`Mpc` | `update_tuning()` | チューニング用のパラメータが変わると、config ごと置き換えて MPC のパラメータを計算し直す |
| 車両の状態（pose、最寄り waypoint の番号） | `VehicleState`（`mpc.hpp`。`MpcController` が持つ） | `set_vehicle_pose` | horizon の起点（現在の waypoint + wp_id_offset）と経路基準の状態（e_y, e_ψ）は、`compute_control()`（`horizon_start()`）の中で毎回計算し、持たない |
| 前回の解（入力列。QP と同じ速度と曲率のまま持ち、舵角には指令にするときだけ換算する）、前回の舵角、失敗回数、最後に解けた周期の horizon の起点、予測軌跡 | `Mpc` | `compute_control`、`use_solution` | 解けなくても予測軌跡は前回のものが残り、publish される |
| 障害物を描いた地図 | `OccupancyGridMap` | `add_obstacles`、`reset` | 地図の端の扱いは [既知の問題](#既知の問題) を参照 |
| V2X の直近サンプルと速度、予測した障害物 | `V2xVehicleTracker`、`MpcController` | `update_v2x` | 次の周期の最初に地図へ描かれる |

## 受信とパラメータの変更（C++ 版）

| きっかけ | ノード | コア |
|---|---|---|
| `/localization/kinematic_state` | 最新を保持 | 次の `run()` に渡す |
| `planning/scenario_planning/trajectory` | 最新を保持（BEST_EFFORT / KEEP_LAST 1） | 作成時と 100 周期ごとの作り直しに使う |
| `/v2x/vehicle_positions` | `use_obstacle_avoidance` のときだけ購読し、届くたびに渡す。コアを作る前は直近 2 件を保持 | `update_v2x()`：tracker を更新し、予測位置を障害物にして更新フラグを立てる |
| `/control/mpc/stop_request` | 制御を無効にする | `run(…, control_enabled = false)` で減速 |
| `control/control_mode_request_topic` | true で制御を有効に戻す | 同上（true） |
| `ros2 param set`（`v_max`、`Q0`〜`QN2`、`ay_max` など） | config のコピーに、要求にあるチューニング用のパラメータの値を書く（`apply_tuning_parameter()`：名前ごとの `if`。宣言した型と違う値は、ROS 2 がコールバックの前に拒否する）。そのコピーに範囲外の値があれば、その要求のパラメータをすべて拒否する（`find_invalid_tuning()`。起動時も同じ関数で検査し、範囲外なら例外で止める）。問題なければコピーをノードの config にし、コアがあればコアにも渡す。コアを作る前の変更は、作るときに使われる | `update_tuning(config)`：コアの config を置き換え、MPC のパラメータを config から計算し直す（作るときと同じ `create_mpc_params()`）。反映される値は Python 版のパラメータコールバックと同じ。ただし `v_max` は m/s に換算して速度の上限だけに使い、参照速度は上書きしない。`steering_tire_angle_gain_var` は、MPC の舵角速度の上限にも反映する |

受信は Python 版と同じ通常のコールバックで、single-threaded executor なのでロックは使わない。

毎周期、制御の前に odometry と trajectory の header の stamp を現在時刻と比べ、10 秒より古ければ、それぞれ WARN を出す（判定は `is_stale()`、ログは `MpcControllerNode::on_timer` で 5 秒に 1 回に間引く）。制御は古い入力のまま続ける。trajectory は `simple_trajectory_generator` が 1 秒ごとに stamp を更新して publish し直している。

## Python 版

### 処理の流れ

`scripts/mpc_controller` の `main()` が `MPCController` を生成し、ROS コールバック用に `MultiThreadedExecutor`（2 スレッド）を別スレッドで回したうえで、メインスレッドで `run()`（制御ループ）を実行する。

1. `__init__`：config 読み込み（`save_config: true` なら `share/.../log/<日時>/` にコピー）、OGM（`Map`）の読み込み、V2X トラッカの生成、pub/sub の作成。
2. `run()`：sim time のときは clock を待ち、odometry と trajectory を受信するまで待つ（それぞれ 30 秒でタイムアウト）。受信した trajectory から `ReferencePath` を構築し、`BicycleModel` と `MPC` を生成し、`/mpc/ref_path` を publish する。
3. `control_rate` の `Rate` で `_control()` を繰り返す。中身は C++ 版の 1 制御周期と同じ（加えて、結果が使われない `BicycleModel.drive()` を呼ぶ）。
4. Ctrl-C などで制御ループを抜けると、`stop()` が制御を無効化した状態で `_control()` を最大 5 秒回して減速し、最後に速度・舵角 0 の指令を publish する。

### 主要なクラスと関数

#### `MPCController`（`mpc_controller.py`）

ROS 2 ノード。入出力、参照パスの再構築、障害物の更新、MPC 出力の後処理を担う。

| 関数 | 役割 |
|---|---|
| `_create_reference_path_from_autoware_trajectory()` | Trajectory の点列から `ReferencePath` を作り、速度プロファイルを計算したうえで trajectory の速度で上書きする |
| `_assign_velocity_from_trajectory()` | 各 waypoint に最近傍 trajectory 点の `longitudinal_velocity_mps` を割り当てる |
| `_v2x_callback()` | V2X を `V2XVehicleTracker` に渡し、予測位置を円形障害物リストに変換する |
| `_filter_obstacles_to_corridor()` | 参照パスから `max_width/2 + vehicle_radius + 0.5` m 以内の障害物だけ残す |
| `_control()` | 1 制御周期の処理（C++ 版の 1 制御周期と同じ順。加えて `drive()` を呼ぶ） |
| `run()` / `stop()` | 起動時の初期化と制御ループ / 終了時の減速停止 |

#### `MPC`（`core/MPC.py`）

| 関数 | 役割 |
|---|---|
| `_init_problem(N, safety_margin)` | [QP の定式化](#qp-の定式化) の QP を組み立てて OSQP をセットアップする（毎周期 `osqp.OSQP()` を新規生成） |
| `get_control()` | 状態変換 → QP 求解 → 解き直し → 舵角換算・クリップ → 予測軌跡更新 |
| `update_prediction()` | 予測した空間状態を `s2t()` で地図座標に戻す（表示用） |
| `update_v_max()` など | パラメータ変更の反映 |

#### `ReferencePath`（`core/reference_path.py`）

| 関数 | 役割 |
|---|---|
| `__init__` / `_construct_path()` | 点列を `resolution` 間隔に補間し、前後 `smoothing_distance` 点の移動平均で平滑化して `Waypoint`（x, y, ψ, κ）列を作る。`circular` なら先頭点を末尾に追加して閉ループにする |
| `_compute_width()` | 各 waypoint から左右に `max_width` までレイキャストし、OGM の占有セルまでの距離を ub（左）/ lb（右、負値）とする |
| `compute_speed_profile()` | 曲率と `ay_max`、加減速度制約から速度プロファイルを QP で計算する（現在は直後に trajectory の速度で上書きされる） |
| `get_waypoint()` | waypoint 取得（`circular` なら周回インデックス、そうでなければ末尾で止める） |
| `update_simple_path_constraints()` | 回避無効時：全 waypoint × N の経路制約表（幅 − 安全マージン）を前計算する |
| `update_path_constraints()` | 回避有効時：ホライズン内の各 waypoint で、障害物を描き込んだ OGM 上の空き区間を探し、前後の区間とつながる最大の区間を選んで経路制約にする。選んだ境界は角度しきい値で平滑化する |

#### `BicycleModel`（`core/spatial_bicycle_models.py`）

キネマティック・バイシクルモデルを経路基準（空間ベース）に書き直したもの。

| 関数 | 役割 |
|---|---|
| `update_states(x, y, ψ)` | 自己位置を設定し、全 waypoint を探索して最寄り waypoint と s を更新する |
| `get_current_waypoint()` | s から現在の waypoint を決める |
| `t2s()` / `s2t()` | 地図座標 (x, y, ψ) と空間状態 (e_y, e_ψ, t) の相互変換 |
| `linearize(v_ref, κ_ref, Δs)` | 動力学の線形化行列 f, A, B を返す |
| `drive([v, δ])` | 1 周期分の前進オイラー積分（後述の既知の問題を参照） |
| `safety_margin` | `width / √2`。経路制約から差し引く |

#### `Map` / `Obstacle`（`core/map.py`）

| 関数 | 役割 |
|---|---|
| `Map.__init__` | OGM の yaml と pgm を読み、`occupied_thresh` で二値化（1: 空き、0: 占有）し、小さな穴を埋める |
| `w2m()` / `m2w()` | 地図座標とセル座標の変換 |
| `add_obstacles()` / `reset_map()` | 円形障害物を占有セルとして描き込む / 元の OGM に戻す |

#### `V2XVehicleTracker`（`v2x_vehicle_tracker.py`）

車両 ID ごとに直近 2 サンプルを保持し、差分から速度を推定する。`position_jump_threshold` を超える位置の跳びや、`v_max_safety` を超える速度は 0 にリセットする。`predict_all()` で、N 点の時刻（0 〜 N / `control_rate` 秒）における等速予測位置を返す。`predictions_to_obstacles()` で半径 `vehicle_radius` の円形障害物に変換する。

## Python 版との違い

C++ 版と Python 版で作りが違うところ（移植したときの違いと、その後 C++ 版だけに足した機能）。Python 版の不具合を C++ 版だけで直したものは、ここではなく [既知の問題](#既知の問題) の「C++ 版で直したもの（Python 版には残る）」にまとめてある。この 2 つ以外（トピック名と QoS、ROS パラメータの名前・型・初期値、`v_max` と `steering_tire_angle_gain_var` 以外の実行中のパラメータ変更の反映、`save_config` の保存先、マーカーと評価環境用のダミートピック名）は同じ。

| 項目 | C++ 版 | Python 版 |
|---|---|---|
| config ファイルのパス | ROS パラメータ `config_path`（composable node のため） | コマンドライン引数 `--config_path` |
| 起動時の待ち | timer で待ち続け、5 秒ごとに WARN | 30 秒でタイムアウトして終了 |
| 参照パスを作れないとき | ERROR を出して次の周期で作り直す | `RuntimeError` で終了 |
| 終了時（Ctrl-C） | 減速ループはない。停止は `/control/mpc/stop_request` で行う | 最大 5 秒間減速してから速度 0 を publish |
| ログ | コアが返したメッセージをノードが `RCLCPP_*` で出す（メッセージの種類ごとに 5 秒に 1 回に間引く、英語） | `print()` と `get_logger()`（日本語の WARN もある） |
| コアを作る前の V2X | 直近 2 件を保持し、作った直後に渡す | 受信のたびに tracker を更新 |
| config の `v2x_obstacle_avoidance` 節 | 常に必須 | 障害物回避が有効なときだけ読む |
| 古い入力 | odometry と trajectory の stamp が 10 秒より古ければ WARN を出す（制御は続ける） | 確かめない |
| OSQP が収束しないまま返した解 | 使い、WARN を出す | OSQP のステータスを見ない（何も出さない） |
| 横位置の目標 | 参照経路（既定）。config の `follow_center_of_drivable_area: true` で、走行可能領域の中央も選べる | 常に走行可能領域の中央 |

## Autoware のガイドラインと違う点（C++ 版）

| 項目 | C++ 版 | ガイドライン |
|---|---|---|
| パッケージ名 | `multi_purpose_mpc_ros`（Python 版と同じパッケージ） | `autoware_` で始める |
| namespace | `multi_purpose_mpc_ros`（リポジトリ内の他のパッケージと同じ） | `autoware::<name>` |
| パラメータ | config.yaml を yaml-cpp で読む（Python 版と同じファイルを使うため。Python 版を削除したら `ros__parameters` 形式にする。[config のキー](#config-のキー)） | `*.param.yaml` と schema |
| トピック名 | Python 版と同じ絶対名 | `~/input/…` と remap |
| 入力の受け取り | 通常の受信コールバック | polling subscriber（`take()`） |
| 関数の長さ | QP の組み立ては部分ごとの関数に分けた（`mpc_qp.cpp`、どれも 40 行未満）。`MpcController::run`（42 行）など 40 行を少し超える関数が残る | 40 行未満が目安 |
| copyright 行 | 書かない | cpplint が要求 |

## テスト

`colcon test` で実行されるテストは、すべて C++ 版のもの（gtest）。Python 版の `test/test_v2x_vehicle_tracker.py`（pytest）は CMake に登録していない。実行方法はパッケージの README を参照。

| テスト | 内容 |
|---|---|
| `test_<クラス名>`（`test_geometry`、`test_mpc` など） | コアの各クラスと、ノード層の `config_loader`・`execution_stats`・`tuning` の単体テスト |
| `test_closed_loop` | `Mpc` の指令でキネマティックなバイシクルモデルを動かし、その位置を次の周期の入力にする閉ループ。直線の横にいる車両が経路に近づくことと、円の経路を 2 周以上まわり続けることを確かめる。今の重みでは、方位の重みが横ずれの 30 倍あるので経路への戻りは遅く（0.5 m のずれが約 6 m で 0.33 m）、円（半径 5 m）では内側に約 0.3 m 入ったまま周回する（この入り込みは向きの重み `Q[1]` で変わり（1/10 で約 0.08 m、10 倍で約 1.0〜1.2 m）、時間の重み `Q[2]` を変えてもほとんど変わらない。なぜ内側に入るのかは分かっていない） |
| `test_mpc_controller_node` | ノードの結合テスト。odometry と trajectory（`simple_trajectory_generator` の CSV）を publish し、`/control/command/control_cmd` が出ることを、2 つのコース（config・地図・trajectory）で確かめる。チューニング用のパラメータが config の値で宣言されること（全パラメータを互いに違う値にした config でも確かめる）、範囲外の値と型の違う値が拒否されて値が変わらないこと、実行中の `v_max` の変更が指令に効くこと、コントローラを作る前の `v_max` の変更が作るときに使われること、範囲外の値を 1 つでも含む要求は全体が拒否されて何も変わらないこと、起動時に与えた `v_max` が指令に効くことと範囲外なら例外になること、起動時に与えた値が全パラメータで config に書き戻されること、停止要求で速度指令が 0 まで下がり制御モード要求で再開すること、障害物回避を有効にしてコントローラを作る前に V2X が届いても起動すること（起動するかどうかだけ）も確かめる。あわせて `is_stale()` の単体テスト。`apply_tuning_parameter()`（各パラメータが自分の項目に書かれること）と `find_invalid_tuning()`（範囲外・NaN・無限大の検出）の単体テストは `test_tuning` |

### Python 版との等価性（移植時）

移植時には、Python 版から作った golden データ（各周期の参照パス、QP、解、指令、ログ）と C++ 版の出力を比べるテスト（`test_golden_equivalence`）で、8 シナリオすべてで一致することを確かめた。許容誤差 0 での差は、指令が最大 2.4e-7（メッセージのフィールドが float32 のため）、QP の l / u が最大 4.4e-16、解が最大 1.9e-12 だった。

その後、既知の問題の修正で C++ 版の挙動が Python 版と変わるため、このテストと golden データ、生成スクリプト（`test/golden/generate_golden.py`）は削除した。必要なら #375 をマージした dev の commit（af2fc04）から取り出せる。

## 既知の問題

コードを読んで確認したもの。走行への影響度は、AWSIM で確かめたものを除き未評価。

下の表で「閉ループ」と書いた数値は、2 つのコースの地図・trajectory・config の値を使い、`Mpc` に簡単な車両モデル（キネマティックなバイシクルモデル）をつないで、40 Hz で 12000 周期（300 秒。デフォルトのコースで 4.7 周、kashiwanoha で 1.1 周）走らせた実験の値。テストには入れていない。

### C++ 版と Python 版の両方に残るもの

| 問題 | 該当箇所（C++ / Python） | 内容 |
|---|---|---|
| 解けなくなると止まったまま回復しない | `Mpc::use_previous_solution()` / `MPC.get_control()` | 解き直しても解けないときは前回の解の続きを使い、それを使い切ると速度・舵角 0 を出す。走行可能な範囲の外に出て止まると、そのまま解けず回復しない |
| kashiwanoha で初期位置・向きが AWSIM とずれていると走り出せない | `Mpc::compute_path_bounds()` / `ReferencePath.update_path_constraints()` | 経路制約は、安全マージンを 0 まで緩めても、道路の端（障害物回避では地図から測った端、障害物なしでは waypoint の幅）より外に広がらない。道路の端に寄ると解けなくなり、上の「止まったまま回復しない」になる（下に詳細）。Python 版の障害物なしは、表の行がその場で広がるため戻れる。ただし、これは意図した挙動ではなく、不具合（下の「経路制約表がその場で書き換わる」）に頼ってたまたま戻れているだけ |
| 先頭の舵角変化が QP の外で制限される | `Mpc::use_solution()` / `MPC.get_control()` の `np.clip(delta, ...)` | QP は u_0 と前回指令の差を制約しない。解いた後に舵角速度の上限 × Ts の範囲にクリップするため、予測軌跡と実際の指令が一致しない。閉ループでは、デフォルトのコースで周期の 64%、kashiwanoha で 12% がクリップされた |
| 解けなかった周期の後、先頭の舵角のクリップの基準が古い | `Mpc::use_previous_solution()` / `MPC.get_control()` の `except` 節 | 前回の解の続きを使った周期は、前回の舵角（`previous_steering_` / `previous_steering`）を更新しない。次に解けた周期の先頭の舵角のクリップ（舵角速度の上限 × Ts）は、直前に出した舵角ではなく、最後に解けた周期の舵角を基準にする。走行への影響は未確認 |
| 前回の解を制御周期ごとに 1 ステップ進める | `Mpc::predict_kappa()`、`use_previous_solution()` / `MPC.get_control()` | 解の 1 ステップは waypoint 1 個分（20 km/h で約 0.178 s）だが、速度の上限に使う曲率の予測と、解けないときに使う前回の解は、制御周期（1/40 s）ごとに 1 ステップ進める |
| 舵角速度の制限を曲率の差にそのまま適用 | `build_qp()`（`set_steering_rate_bounds`） / `MPC._init_problem()` の `steering_rate_matrix` | QP の変数は曲率 κ なのに、上下限は舵角速度 × 時間（C++ 版はステップの所要時間、Python 版は Ts）。正しくは Δδ / (L cos²δ) で、舵角がほぼ 0 のときは約 9% 緩く、最大舵角（32°）では約 22% 厳しい |
| `R[1] = 0` だと直線で舵が振れる | `config.yaml`、`config_kashiwanoha.yaml` の `mpc.R` | `R[1]` が 0 だと曲率にコストがなく、舵の振れを抑えるものがない。AWSIM のデフォルトのコースで `R1` を 0 にすると、直線でわずかに蛇行する。1e8 にすると収まるので、2 つの config の `R` を `[100000.0, 100000000.0]` にしている。閉ループでは、舵にむだ時間を仮定すると差が出る。デフォルトのコースの最大の横ずれは、むだ時間なしで 0.69 m（`R[1]` = 1e8）と 0.56 m（0）、0.1 s で 0.53 m と 0.61 m、0.15 s で 0.60 m と 0.83 m。0.2 s では、1e8 は 0.81 m で走り続けるが、0 はコースを外れて解けなくなる。kashiwanoha（5 km/h）では、0.2 s まで差が出ない（どちらも 0.54〜0.65 m で、解けない周期はない）。AWSIM の実際の舵の遅れは未確認。**Python 版は同じ config を使うが、QP の曲率の変化の上限が厳しいまま**（下の「QP の曲率の変化の上限が厳しすぎる」）なので、`R[1]` = 1e8 では舵が足りなくなる。C++ 版の上限を Python 版と同じ式に戻して 1e8 と組み合わせた閉ループでは、デフォルトのコースは半周でコースを外れて解けなくなり、kashiwanoha は最大の横ずれが 1.6 m で、解けない周期が出た（同じ式で `R[1]` = 0 なら、1.09 m と 0.68 m で、解けない周期はない）。Python 版そのものでは未確認 |
| 収束していない解を使う | `solve_qp()` の `has_solution()` / `MPC.get_control()` | OSQP が反復回数の上限（既定の 4000 回）までに収束しないと、ステータスは `solved inaccurate` などになるが、infeasible でなければその解を使う。閉ループでは、デフォルトのコースで 12000 周期のうち 3 周期が該当し、kashiwanoha では 0 だった（`R[1]` を 0 にすると、約 1% と約 4% に増える）。C++ 版は WARN を出すだけで、挙動は変えていない。Python 版は OSQP のステータスを見ておらず、このとき osqp パッケージが同じ解を返すかは未確認 |
| 速度指令が `v_max` をわずかに超えることがある | `Mpc::use_solution()` / `MPC.get_control()` | QP の解の先頭の速度をそのまま指令にする。OSQP は上下限を許容誤差（既定で 1e-3 + 1e-3 × 解の最大値）の範囲でしか守らないので、指令が上限を少し超えることがある（デフォルトのコースで `v_max` = 1 m/s のとき 1.006 m/s。ステータスは `solved`）。解いた後に `v_max` で切る処理はない。Python 版では未確認 |
| V2X の予測時間が短い | `create_v2x_prediction_times()` / `MPCController._initialize()` の `_v2x_t_samples` | 予測は 0 〜 N / `control_rate`（0.5 秒）だが、MPC のホライズンは距離ベース（約 20 m）で、20 km/h では約 3.6 秒先まで見ている |
| QP を毎周期作り直す | `solve_qp()` / `MPC._init_problem()` | OSQP を毎周期 setup するため、warm start が効かない |
| 同じ問題でも解が実行ごとにわずかに変わる | `solve_qp()` / `MPC._init_problem()` の `setup(..., verbose=False)` | OSQP を既定の設定で使っており、`adaptive_rho_interval` が 0 なので、ρ を更新する反復の間隔を、反復にかかった時間がセットアップ時間の 0.4 倍を超えたかどうかで決める（PROFILING ありでビルドした OSQP。C++ 版が使う humble の OSQP は PROFILING あり。Python 版の osqp パッケージは未確認）。そのため同じ QP でも計算機の負荷によって解が変わり、テストで解の値を完全一致で比べられない（例：速度指令が 1e-7 程度ずれた）。`adaptive_rho_interval` を固定すれば決まるが、Python 版と設定が変わる |
| 最寄り waypoint の全探索 | `find_closest_waypoint()` / `BicycleModel.get_closest_waypoint()` | 毎周期、全 waypoint との距離を計算している |

kashiwanoha の件は、AWSIM のログと、kashiwanoha の地図・config・trajectory を使った閉ループで原因を確かめた。初期位置の向きは `imu_gnss_poser` がレースラインの向き（スタート地点で −110.8°）から決めるが、AWSIM の車の向きはこれと違う（止まった時点の向きから約 −155° と推定）。EKF が実際の向きに収束するまでの間に車が道路の右端へ寄り、安全マージンを 0 まで緩めても解けなくなって止まる。kashiwanoha は道幅が狭く（最小 2.90 m）、安全マージン 1.63 m では 377 個の waypoint のうち 271 個で上下が逆になる（上下限とも 0 になる）ので、余裕がない。閉ループでは周期の 38% で安全マージンを緩めて解いている（道幅 3.0 m の所で、4/5 に緩めて残る幅は約 0.4 m）。走り出す前に、RViz の 2D Pose Estimate で AWSIM と同じ位置・向きに合わせる必要がある（合わせ方が粗いと、同じように止まる）。合わせた状態では、AWSIM の kashiwanoha を障害物回避のオン・オフどちらでも走れることを確認した。ただし、障害物回避をオンにしても、kashiwanoha に実際に障害物を置いたときの回避はできない。Python 版の障害物回避は、AWSIM の kashiwanoha で走り出せない（同じ原因かは未確認）。

### C++ 版で直したもの（Python 版には残る）

| 問題 | 該当箇所（Python） | 内容 | C++ 版の対応 |
|---|---|---|---|
| 解き直しで `wp_id_offset` が累積する | `MPC._init_problem()` の `self.model.wp_id += self.wp_id_offset` | 解き直しのたびに `_init_problem()` が呼ばれ、オフセットが最大 6 回分加算される | 1 周期に 1 回だけ足す |
| 曲率 0 を失敗とみなす | `MPC.get_control()` の `np.all(use_control_signals)` | 曲率 0 も正しい解なのに、解き直しと安全マージン緩和が走る | OSQP のステータスだけで判定する |
| `v_max` パラメータ変更時の単位不整合 | `param_cb` の `mpc_cfg.v_max = param.value` | 停止後の減速の上限に km/h のまま代入される。また全 waypoint の参照速度を `v_max` で上書きする（次の参照パス再構築で trajectory の速度に戻る） | m/s に換算し、参照速度は上書きしない |
| `steering_tire_angle_gain_var` の変更が MPC に届かない | `param_cb` の `mpc_cfg.steering_tire_angle_gain_var = param.value` | 実行中に変えると、出力の舵角に掛ける値だけが変わる。MPC の舵角速度の上限（`steer_rate_max` / gain）は `_initialize()` で作ったときの gain のままなので、MPC が想定する舵角速度と実際の出力が食い違う | 出力の舵角に掛ける値と、MPC の舵角速度の上限の両方を、新しい gain で計算し直す |
| 障害物ありの経路制約が狭まる一方 | `ReferencePath.update_path_constraints()` の `wp.ub_sm` / `wp.lb_sm` | 前回の `ub_sm` / `lb_sm` が次の周期の上限になり、V2X の更新か参照パスの再構築で `reset_dynamic_constraints()` されるまで広がらない | その周期の地図だけから決める |
| 周回しない経路の終端で止まる | `MPC._init_problem()` の `xmin_dyn[self.nx::self.nx] = lb` | `circular: false` で残りの waypoint が N より少なくなると、経路制約表の行（長さ N）と horizon の長さが合わず `ValueError` になる。また経路制約表の行の番号が表の先頭に戻る | horizon を縮め、終端より先の経路制約は最後の waypoint の幅を使う |
| 経路制約表がその場で書き換わる | `MPC._init_problem()` の `ub -= safety_margin_diff` | 障害物なしのとき、安全マージンを緩めて解き直すと、事前計算した経路制約表の行（numpy の view）が書き換わり元に戻らない。同じ行を使う間、緩めた分が積み重なって境界が広がり、道路の幅を超えることもある。表の行は waypoint 数 − 1 で折り返すので、周回のつなぎ目の後は動力学の waypoint と 1 個ずれる | 表を持たず、解くたびに waypoint の幅と緩めた安全マージンから求める（幅が足りなければ上下とも 0）。緩めても道路の端を超えない。kashiwanoha では初期位置・向きを AWSIM に合わせる必要がある（上の既知の問題） |
| 周回経路のつなぎ目で horizon が乱れる | `ReferencePath._construct_path()` の `wp_x + wp_x[:self.smoothing_distance * 3]`、`get_waypoint()` | 末尾の waypoint が先頭と重なったまま、`get_waypoint()` は waypoint 数で折り返す。2 つのコースとも末尾の 1 個が先頭と重なり、horizon がつなぎ目をまたぐと、長さ 0 のステップが入る。trajectory の点の間隔が `resolution` より粗いと、重なる個数が増え、重なった区間を逆戻りしてもう一度たどる | 重複のない 1 周分の waypoint を作る。最後の点から最初の点への区間も補間し（trajectory の最後の点が最初の点と同じなら、その 1 点は捨てる）、移動平均と曲率の前後の点は周回で取るので、先頭の waypoint にも曲率が入る（Python 版は 0）。`/mpc/ref_path` のマーカーは、最後の waypoint から最初の waypoint への線も描いて閉じる（デフォルトのコースは 351 → 349 個、kashiwanoha は 378 → 377 個）。走行は、閉ループと、AWSIM の 2 つのコースで確かめた |
| QP の曲率の変化の上限が厳しすぎる | `MPC._init_problem()` の `max_delta_change = self.max_steering_rate * self.model.Ts` | 連続するステップの曲率の差を、舵角速度の上限 × 制御周期 Ts（1/40 s）で制限する。ステップは waypoint 1 個分（約 1.0 m）で、20 km/h では 0.178 s かかるので、7.1 倍厳しい（kashiwanoha は 5 km/h で進むので 0.717 s かかり、29 倍）。horizon 全体でも曲率をほとんど変えられない。C++ 版の上限をこの式に戻した閉ループ（`R[1]` = 0）では、収束しないまま返った解を使う周期が、デフォルトのコースで約 80%、kashiwanoha で約 38% あった | ステップを参照速度で進む所要時間（Δs / v_ref）を掛ける。`R[1]` を 1e8 にすることとセットで使う（上の「`R[1] = 0` だと直線で舵が振れる」） |
| 範囲外のパラメータを検査しない | `param_cb` | `ros2 param set` の値を検査せずに反映する。C++ 版で検査をしないと、負の `v_max` は `std::clamp` の上限が下限より小さくなり（未定義動作）、`steering_tire_angle_gain_var` が 0 だと舵角速度の上限が 0 除算になり、負の `ay_max` は速度の上限が NaN に、無限大の重み（`Q0` に `.inf` など）は指令が NaN になる | 範囲外の値、NaN、無限大を拒否する（`successful = false` と理由を返す。上の [ROS パラメータ](#ros-パラメータ)）。起動時も、チューニング用のパラメータの値（config の値か、起動時に与えた値）を同じ検査に通し、範囲外なら例外で止める。それ以外の config のキー（`N`、`resolution`、`control_rate` など）は検査していない |
| コアを作る前のパラメータ変更が捨てられる | `param_cb` | コア（MPC）を作る前に `ros2 param set` された値は捨てる。WARN は出すが `successful` は true を返すので、成功と表示されるのに反映されない | config に反映し、コアを作るときに使う |
| 起動時に与えたチューニングパラメータが使われない | `_setup_parameters_callback()` の `declare_parameter(...)` | launch の `<param>` や `--ros-args -p` で与えた値は、`declare_parameter` の戻り値を使わないので、パラメータには表示されるが MPC は config の値のまま（コードを読んで確認。実行しては未確認） | 起動時に与えた値を config に書き戻して使う。範囲外なら例外で起動を止める |
| NaN の指令がローパスに残り続ける | `MPCController._control()` の `self._last_acc + (acc - self._last_acc) * ...`、`self._last_u[1] + ...` | 加速度と舵角のローパスは前回の値を入力にするので、NaN が 1 回入ると、ゲインが 1.0 でも NaN のまま戻らない。C++ 版でこの検査をしないと、odometry の x が 1 周期 NaN になるだけで、舵角と加速度の指令がその後ずっと NaN になる（OSQP のステータスは `solved` のままで、ログも出ない）。Python 版は式が同じことをコードで確認しただけで、実行しては未確認 | 指令に NaN か無限大があれば、停止指令（速度 0、加速度 `a_min`、舵角は前回のまま）に置き換えて WARN を出し、置き換えた後の値を前回の指令として覚える。odometry の値そのものは検査していない（`Mpc` は NaN の位置で 1 回解き、前回の解に NaN が残るので次の周期の速度も NaN になる。停止指令は 2 周期続き、その次の周期から戻る。障害物回避が有効なときの NaN の位置は未確認） |
| OSQP の失敗で止まる | `MPC.get_control()` の `except TypeError or ValueError:` | OSQP の setup や solve が例外を投げると止まる。最初の `_init_problem()` は `try` の外にあり、`try` の中でも `TypeError` 以外は捕まえない（下の「例外処理が `ValueError` を捕まえない」） | 例外にせず、解けないときと同じく安全マージンを緩めて解き直し、それでも失敗するなら前回の解を使う。WARN を出す |
| マーカーの frame_id が `"map"` 固定 | `_publish_mpc_pred_marker()`、`_publish_ref_path_marker()` の `frame_id = "map"` | trajectory の frame が `map` でないと、マーカーがずれる（今は trajectory が `map` なので、表示は同じ） | trajectory の frame_id を使う |
| `control_rate` が 4 Hz 未満だと止まる | `_control()` の `self._loop % (self._mpc_cfg.control_rate // 4)` | `control_rate // 4` が 0 になり、`ZeroDivisionError` で止まる | 4 Hz 未満では、予測マーカーを毎周期作る |
| 地図の端の障害物で止まる | `Map.add_obstacles()` | 障害物を描く正方形が地図の端にかかると numpy のスライスと mask の形が合わず `IndexError` になる | 移植時から、地図内の部分だけ描く |

### Python 版だけのもの

| 問題 | 該当箇所 | 内容 |
|---|---|---|
| 例外処理が `ValueError` を捕まえない | `MPC.get_control()` の `except TypeError or ValueError:` | `TypeError or ValueError` は `TypeError` と評価される |
| `drive()` の結果が使われない | `MPCController._control()` | `drive()` で更新した位置と s は、次の周期の `update_states()` で上書きされる（C++ 版には移植していない） |
| 速度プロファイルの計算が無駄 | `_create_reference_path_from_autoware_trajectory()` | `compute_speed_profile()`（QP）で計算した参照速度を、直後に trajectory の速度で上書きしている（C++ 版には移植していない） |
| コールバックと制御ループの排他なし | `MPCController` | コールバック（別スレッド）が書き換える odometry・trajectory・障害物を、制御ループがロックなしで読む（C++ 版は single-threaded executor） |

## C++ 移植後のリファクタリングで変わったもの

C++ 版を移植した後、リファクタリングの PR（[#377](https://github.com/AutomotiveAIChallenge/aichallenge-racingkart/pull/377)）で、移植した時点の C++ 版から変えた点の一覧。Python 版は変えていない。今の仕様は上の各節に書いてあり、ここには経過だけを書く。

### 構成

| 項目 | 移植した時点 | 今 |
|---|---|---|
| MPC の本体 | `MpcSolver`（`mpc_solver.{hpp,cpp}`）が QP の組み立てから求解・解き直しまでを持つ | `Mpc`（`mpc.{hpp,cpp}`）が求解・解き直し・前回の解の利用を持ち、QP の組み立ては `mpc_qp`（`build_qp()`、`QpLayout`）に分けた |
| ROS メッセージとの変換 | `MpcController` の中 | `message_conversion` |
| チューニング用のパラメータ | ノードの中 | `tuning`（宣言・反映・値の検査） |
| config の値の構造体 | `mpc_controller.hpp` の中 | `mpc_controller_config.hpp` |
| 経路制約 | 障害物なしは事前に作った表、障害物ありは waypoint に持たせた値を、周期をまたいで使う | 周期をまたいで持たず、解くたびに計算する |
| テスト | クラスごとの単体テスト、ノードの結合テストと、Python 版から作った golden データとの比較（`test_golden_equivalence`） | golden 比較を削除し（[Python 版との等価性](#python-版との等価性移植時)）、単体テストを増やして、閉ループのテスト（`test_closed_loop`）を足した |

### 挙動

「今」の列の詳しい内容は、[既知の問題](#既知の問題) の「C++ 版で直したもの（Python 版には残る）」と [Python 版との違い](#python-版との違い) にある。

| 項目 | 移植した時点 | 今 |
|---|---|---|
| `wp_id_offset` | 解き直しのたびに足され、1 周期で最大 6 回分累積する | 1 周期に 1 回だけ足す |
| 解き直しの条件 | 解がないときに加え、解の曲率に 0 が含まれるときも解き直す | 解がないときだけ解き直す |
| 障害物なしの経路制約 | 事前に作った表の行を、安全マージンを緩めるときにその場で書き換える。緩めた分が元に戻らず積み重なり、道路の幅を超えることがある | 解くたびに waypoint の幅と安全マージンから求める。緩めても道路の端を超えない。この変更で、kashiwanoha は走り出す前に姿勢合わせが要るようになった（以前は、広がり続ける経路制約のおかげで経路に戻れていた） |
| 障害物ありの経路制約 | 前の周期の上下限が次の周期の上限になり、狭まる一方 | その周期の地図だけから決める |
| 周回しない経路の終端 | 残りの waypoint が N より少なくなると、例外で止まる | horizon を残りの数まで縮めて解く |
| OSQP の失敗 | setup や solve の失敗で例外が飛び、ノードが止まる | 解がないときと同じく、解き直してから前回の解を使う |
| 実行中の `v_max` の変更 | 停止要求後の減速の上限に km/h の値のまま使い、全 waypoint の参照速度も `v_max` で上書きする | m/s に換算し、速度の上限としてだけ使う |
| 実行中の `steering_tire_angle_gain_var` の変更 | 出力の舵角に掛ける値だけが変わる | MPC の舵角速度の上限も計算し直す |
| コアを作る前のパラメータ変更 | 捨てる（WARN を出すが、`ros2 param set` は成功を返す） | config に反映し、コアを作るときに使う |
| 起動時に与えたチューニングパラメータ | パラメータには表示されるが、MPC は config の値で動く | config に書き戻して使う |
| 範囲外・NaN・無限大のパラメータ | 検査せずに反映する | 拒否する（起動時は例外で止める） |
| マーカーの frame_id | `"map"` 固定 | trajectory の frame_id |
| `control_rate` が 4 Hz 未満のときの予測マーカー | 出ない | 毎周期作る |
| 周回経路の waypoint | 末尾の waypoint が先頭と重なる | 重複のない 1 周分にし、`/mpc/ref_path` のマーカーも閉じる |
| QP の曲率の変化の上限 | 舵角速度の上限 × 制御周期 | 舵角速度の上限 × ステップの所要時間。曲率の重み `R[1]` とセットで変えた（下の「データと設定」） |
| 横位置の目標 | 常に走行可能領域の中央 | 既定は参照経路。config の `follow_center_of_drivable_area` で選べる |
| 古い入力 | 確かめない | stamp が 10 秒より古ければ WARN を出す |
| 収束しないまま返った解 | 何も出さずに使う | 使い、WARN を出す |
| NaN や無限大の指令 | そのまま出す。ローパスが前回の値を入力にするので、1 回入ると NaN のまま戻らない | 停止指令に置き換え、WARN を出す |
| 障害物回避を有効にしたときの起動時の WARN（未検証という内容） | 出す | 出さない（AWSIM で確認したため） |

### データと設定

| 項目 | 移植した時点 | 今 |
|---|---|---|
| デフォルトのコースの raceline（`simple_trajectory_generator` の `raceline_awsim_30km.csv`） | MPC 用に作られたものではなく、走行可能領域の外にかかる所があった。横位置の目標を参照経路にすると、そこで安全マージンの緩和や収束しない解が出て、走行がぎこちなくなった | 2026 年大会の実装（commit c7e6ba9）で MPC が読んでいた経路（`env/final_ver3/traj_mincurv.csv`）と同じ点列（350 点、約 1 m 間隔）。速度は 8.33 m/s の一定値。`simple_pure_pursuit` も同じ raceline を使う |
| `reference_path.resolution` | 0.6 | 1.0（waypoint の実際の間隔に合わせた。waypoint は 0.6 のときと同じ） |
| `mpc.R`（`R[1]` は曲率の重み） | `[100000.0, 0.0]` | `[100000.0, 100000000.0]`。QP の曲率の変化の上限だけを直すと AWSIM で直線を蛇行したので、セットで変えた（厳しすぎた上限が、舵の振れを抑える役割もしていた） |
