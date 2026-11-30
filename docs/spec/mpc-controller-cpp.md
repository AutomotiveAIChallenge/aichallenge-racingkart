# MPC コントローラ C++ 実装設計（multi_purpose_mpc_ros）

> 仕様ドキュメント（現仕様の正）。最終確認: 2026-11-30。文書運用方針は [docs/README.md](../README.md) を参照。

`multi_purpose_mpc_ros` の C++ 版（移植中）の設計を記述する。Python 版の処理の流れ・QP の定式化・config・既知の問題は [mpc-controller.md](mpc-controller.md)、launch への組み込み方と切り替え方は [mpc-integration.md](mpc-integration.md) を参照。

## 概要

- リファクタ後の Python 版（`multi_purpose_mpc_ros/multi_purpose_mpc_ros/`）を C++ に移植したもの。同じパッケージの `src/` にある。
- `control/mpc.launch.xml` の `use_cpp_mpc`（既定 `false`）で Python 版と切り替える。ノード名、トピック、config ファイル、ROS パラメータは Python 版と同じ。
- Python 版と同じ結果を出すことを優先しており、Python 版の既知の問題も同じ挙動のまま移植している。等価性は golden データとの比較テストで確かめている（[等価性の確認](#等価性の確認)）。

## 設計方針

| 方針 | 内容 | 理由 |
|---|---|---|
| 正解は Python 版 | クラス分けと処理の順番を Python 版に合わせる | golden データで 1 対 1 に比べられ、ずれたときに原因を追いやすい |
| ロジックと ROS を分ける | コアは `rclcpp::Node`・`now()`・ファイル IO・publish・ログを持たない。入力は引数、出力は戻り値 | ROS を起動せずに単体テストできる（Autoware のクラス設計のガイドライン） |
| 外から見た仕様は Python 版と同じ | config.yaml、トピック名、ROS パラメータ、実行中のパラメータ変更、マーカー | launch の引数で切り替えて比べるため |
| 既知の問題は直さない | `wp_id_offset` の累積なども Python 版と同じ挙動にする | 移植の差分と挙動の変更を混ぜないため。修正は移植後に行う |
| 結果に影響しない処理は移植しない | 結果が使われない `drive()`、上書きされる速度プロファイルの QP、呼ばれない関数、書き込むだけの値 | どの設定でも結果が変わらないことを確認済み |
| ソルバは Python 版と同じ設定 | OSQP の C API を直接使い、既定の設定で毎周期作り直す | `osqp_interface` は既定の `eps_abs` と `polish` が Python 版と違う |

## 全体構成

```txt
ノード層（ROS 2 とファイル IO）: libmulti_purpose_mpc_ros_ros
  MpcControllerNode   受信コールバック・timer・publish・ログ・ROS パラメータ
  config_loader       config.yaml → MpcControllerConfig、PGM / yaml → 地図
  ExecutionStats      制御周期と処理時間の計測（use_stats）

      │ odom / trajectory / V2X / 停止要求          ▲ 完成した指令・マーカー・メッセージ
      ▼                                            │

コア（rclcpp::Node 非依存）: libmulti_purpose_mpc_ros
  MpcController                 1 周期の処理
  ├─ MpcSolver                  QP の組み立て・求解・解き直し
  │   ├─ update_path_constraints   障害物ありの経路制約
  │   ├─ spatial_bicycle_model     t2s / s2t / linearize / 最寄り waypoint
  │   └─ osqp_solver               OSQP C API の RAII ラッパー
  ├─ ReferencePath              waypoint・走行可能幅・障害物なしの経路制約
  ├─ OccupancyGridMap           2 値化・穴埋め・障害物の描き込み
  └─ V2xVehicleTracker          V2X 他車両の速度推定と等速予測
  geometry                      line_aa の移植・角度の正規化・numpy と同じ順の和（共通）
```

- ファイルはすべて `multi_purpose_mpc_ros/src/` にある。外部に公開しないので、ヘッダも `src/` に置いている。
- namespace はリポジトリ内の他のパッケージに合わせてパッケージ名の `multi_purpose_mpc_ros`（`autoware::` は付けない）。
- ノードは composable node（`multi_purpose_mpc_ros::MpcControllerNode`）で、実行ファイル `mpc_controller_node` も作る。
- `config_loader` は ROS には依存しない（yaml-cpp と標準ライブラリだけ）が、ファイル IO なのでコアから外してノード層に置いている。

## クラスの役割と Python 版との対応

| C++ | 層 | 役割 | Python 版 |
|---|---|---|---|
| `MpcControllerNode` | ノード | 受信したメッセージを保持し、timer で `MpcController` を呼んで結果を publish する。ログ、ROS パラメータ、save_config | `MPCController` の ROS 部分、`scripts/mpc_controller` |
| `config_loader` | ノード | config.yaml を読んで `MpcControllerConfig` にする。PGM と地図の yaml を読む | `_load_config()`、`Map.__init__()` の読み込み |
| `ExecutionStats` | ノード | 制御周期と処理時間を 1000 周期ごとにログに出す | `ExecutionStats` |
| `MpcController` | コア | 1 周期の処理（参照パスの作り直し、障害物の描き直し、状態の更新、求解、停止時の減速、加速度の計算、ローパス）。指令とマーカーをメッセージとして組み立てる | `MPCController._control()`、`run()` の初期化 |
| `MpcSolver` | コア | QP の組み立て、OSQP での求解、安全マージンを緩めた解き直し、曲率から舵角への換算、解けないときに前回の解を使う | `MPC` |
| `ReferencePath` | コア | trajectory の点列から waypoint（位置・方位・曲率）を作り、左右の走行可能幅を地図から測り、最寄りの trajectory 点の速度を割り当てる。障害物なしの経路制約表 | `ReferencePath`、`_assign_velocity_from_trajectory()` |
| `update_path_constraints` | コア | 障害物を描いた地図で、各 waypoint の空き区間を探し、つながる組み合わせを選び、境界を平滑化する | `ReferencePath.update_path_constraints()` |
| `spatial_bicycle_model` | コア | 地図座標と経路基準の状態の変換、線形化、最寄り waypoint と走行距離の計算（純関数） | `BicycleModel` |
| `OccupancyGridMap` | コア | PGM の画素の 2 値化と小さな穴埋め、座標変換、円形障害物の描き込みとリセット | `Map` |
| `V2xVehicleTracker` | コア | 車両ごとの直近 2 サンプルから速度を推定し、等速で予測する。警告は戻り値で返す | `V2XVehicleTracker` |
| `osqp_solver` | コア | scipy と同じ形の CSC 行列（0 を落とし、行番号を昇順）を作り、OSQP を既定の設定で解く | `osqp.OSQP()` |
| `geometry` | コア | `skimage.draw.line_aa` の移植、`np.mod` と同じ角度の正規化、numpy と同じ順の和（平均の計算用） | skimage、numpy |

## 処理の流れ

### 起動

```txt
launch（use_cpp_mpc:=true）
  └─ MpcControllerNode のコンストラクタ
       1. ROS パラメータ use_obstacle_avoidance / use_stats / config_path を読む
       2. config.yaml の内容をログに出し、load_config() で MpcControllerConfig にする
       3. load_occupancy_grid_map(share + map.yaml_path) で地図を読む（2 値化・穴埋め）
       4. save_config: true なら share/log/<日時>/config.yaml にコピーする
       5. チューニング用の ROS パラメータ（v_max、Q0〜QN2 など）を config の値で宣言する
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
| 2 | 100 周期ごとに、最新の trajectory から参照パスを作り直す。障害物ありなら先に地図をリセットし、障害物のない地図で幅を測る。障害物なしなら経路制約表を作り直す | `rebuild_reference_path` → `ReferencePath::create` |
| 3 | V2X が更新されていれば、地図をリセットし、参照パスの近く（`max_width / 2 + vehicle_radius + 0.5` m 以内）の予測位置だけを円として描き、waypoint の `ub_sm` / `lb_sm` を戻す | `redraw_obstacles` → `OccupancyGridMap::add_obstacles` |
| 4 | odometry から位置と向きを取り出し、最寄り waypoint と走行距離 s を更新する | `update_vehicle_state` |
| 5 | MPC を解いて速度と舵角を得る（次節） | `MpcSolver::solve` |
| 6 | 停止要求の後は、速度指令を前回の値から `a_min` で減らす（0.5 m/s 未満で 0） | `MpcController::run` |
| 7 | 加速度 = 100 ×（速度指令 − 実速度）を `[a_min, a_max]` に切り詰め、加速度と舵角に一次ローパスをかける | `MpcController::run` |
| 8 | ゲインを掛ける前（control_cmd_raw）と掛けた後（control_cmd）の指令を、stamp まで埋めて組み立てる。約 0.25 秒ごとに予測軌跡のマーカーも作る | `create_command`、`create_prediction_marker` |
| 9 | ノードが publish し、返ってきたメッセージをログに出す（通知は INFO、異常は WARN、5 秒に 1 回に間引く） | `MpcControllerNode::on_timer` |

### MPC の求解（`MpcSolver::solve()`）

QP の変数は状態 [e_y, e_ψ, t] × (N+1) と入力 [v, κ] × N。定式化は [mpc-controller.md](mpc-controller.md) の「QP の定式化」と同じ。

```txt
走行距離 s から現在の waypoint を決め、状態を経路基準（e_y, e_ψ）に変換する
  │
  ▼
build_problem(安全マージン)
  ├─ wp_id += wp_id_offset            （呼ぶたびに加算される・既知の問題）
  ├─ 各ステップを線形化し、前回の解の曲率から速度の上限を決める
  ├─ 障害物あり → update_path_constraints（空き区間を探して選び、平滑化）
  │   障害物なし → 経路制約表の行を使う（マージンを緩めたらその行を書き換える・既知の問題）
  └─ P, q, A, l, u を組み立てる
  │
  ▼
OSQP で解く（毎回作り直し・既定の設定）
  │
  ├─ 解があり、曲率がすべて 0 でない ───────────────────────────┐
  └─ それ以外 → マージンを 4/5, 3/5, …, 0 倍にして最大 5 回解き直す │
                                                                  ▼
                                         最後の解はある？（infeasible でない）
                                           ├─ ある → 曲率を舵角に換算し、前回の舵角から
                                           │         舵角速度 × Ts の範囲に切り詰め、予測軌跡を作る
                                           └─ ない → 前回の解の次のステップの入力を使い、失敗回数を数える
```

## 状態を持つ場所

Python 版がオブジェクトの中で書き換えている状態も、同じように持っている。

| 状態 | 持つ場所 | 書き換えるところ | 備考 |
|---|---|---|---|
| 周期数、前回の時刻、前回の加速度と指令 | `MpcController` | `run()` | 参照パスの作り直し、マーカーの間隔、停止時の減速、ローパスに使う |
| 車両の状態（pose, s, wp_id, e_y, e_ψ） | `VehicleState` | `update_vehicle_state`、`MpcSolver::solve` | 解き直すたびに wp_id に offset が加算される（既知の問題） |
| 前回の解（入力列）、前回の舵角、失敗回数、予測軌跡 | `MpcSolver` | `apply_solution`、`apply_previous_control` | 解けなくても予測軌跡は前回のものが残り、publish される |
| 障害物なしの経路制約表 | `ReferencePath` | `update_simple_path_constraints`、`compute_path_bounds` | マージンを緩めて解き直すと、表の行がその場で書き換わり戻らない（既知の問題） |
| waypoint の `ub_sm` / `lb_sm` | `ReferencePath` | `update_path_constraints`、`reset_dynamic_constraints` | 次の周期の上限にもなり、リセットまで狭まる一方（既知の問題） |
| 障害物を描いた地図 | `OccupancyGridMap` | `add_obstacles`、`reset` | 次節の「Python 版との違い」を参照 |
| V2X の直近サンプルと速度、予測した障害物 | `V2xVehicleTracker`、`MpcController` | `update_v2x` | 次の周期の最初に地図へ描かれる |

## 受信とパラメータの変更

| きっかけ | ノード | コア |
|---|---|---|
| `/localization/kinematic_state` | 最新を保持 | 次の `run()` に渡す |
| `planning/scenario_planning/trajectory` | 最新を保持（BEST_EFFORT / KEEP_LAST 1） | 作成時と 100 周期ごとの作り直しに使う |
| `/v2x/vehicle_positions` | `use_obstacle_avoidance` のときだけ購読し、届くたびに渡す。コアを作る前は直近 2 件を保持 | `update_v2x()`：tracker を更新し、予測位置を障害物にして更新フラグを立てる |
| `/control/mpc/stop_request` | 制御を無効にする | `run(…, control_enabled = false)` で減速 |
| `control/control_mode_request_topic` | true で制御を有効に戻す | 同上（true） |
| `ros2 param set`（`v_max`、`Q0`〜`QN2`、`ay_max` など） | コアを作った後だけ受け付ける（Python 版と同じ） | `update_tuning()`：Python 版のパラメータコールバックと同じ反映のしかた（`v_max` の単位の問題を含む） |

受信は Python 版と同じ通常のコールバックで、single-threaded executor なのでロックは使わない。

## Python 版との違い

| 項目 | C++ 版 | Python 版 |
|---|---|---|
| config ファイルのパス | ROS パラメータ `config_path`（composable node のため） | コマンドライン引数 `--config_path` |
| 起動時の待ち | timer で待ち続け、5 秒ごとに WARN | 30 秒でタイムアウトして終了 |
| 参照パスを作れないとき | ERROR を出して次の周期で作り直す | `RuntimeError` で終了 |
| 終了時（Ctrl-C） | 減速ループはない。停止は `/control/mpc/stop_request` で行う | 最大 5 秒間減速してから速度 0 を publish |
| ログ | コアが返したメッセージをノードが `RCLCPP_*` で出す（5 秒に 1 回に間引く、英語） | `print()` と `get_logger()`（日本語の WARN もある） |
| コアを作る前の V2X | 直近 2 件を保持し、作った直後に渡す | 受信のたびに tracker を更新 |
| 障害物が地図の端にかかるとき | 地図内の部分だけ描く | `IndexError` で止まる |
| config の `v2x_obstacle_avoidance` 節 | 常に必須 | 障害物回避が有効なときだけ読む |

同じものは、トピック名と QoS、ROS パラメータの名前・型・初期値、実行中のパラメータ変更の反映、`save_config` の保存先、マーカーと評価環境用のダミートピック名、例外（周回しない経路の終端で horizon が N より短くなったときなど）でノードが止まること。

## Autoware のガイドラインと違う点

| 項目 | C++ 版 | ガイドライン |
|---|---|---|
| パッケージ名 | `multi_purpose_mpc_ros`（Python 版と同じパッケージに追加） | `autoware_` で始める |
| namespace | `multi_purpose_mpc_ros`（リポジトリ内の他のパッケージと同じ） | `autoware::<name>` |
| パラメータ | config.yaml を yaml-cpp で読む | `*.param.yaml` と schema |
| トピック名 | Python 版と同じ絶対名 | `~/input/…` と remap |
| 入力の受け取り | 通常の受信コールバック | polling subscriber（`take()`） |
| マーカーの frame_id | Python 版と同じ `"map"` | 入力から取る |
| 関数の長さ | Python 版と 1 対 1（`MpcSolver::build_problem` が 143 行） | 40 行未満が目安 |
| copyright 行 | 書かない | cpplint が要求 |

## 等価性の確認

Python 版から golden データを作り、C++ 版に同じ入力を同じ順で与えて出力を比べる。

```txt
test/golden/generate_golden.py（Python）
  ├─ MPCController を動かす（時計・Rate.sleep()・publish だけ差し替える）
  ├─ 簡単な車両モデルで次の周期の odometry を作る
  └─ 各周期の入力と出力を記録する
       入力：odometry、停止要求、パラメータ変更、V2X
       出力：参照パス、QP（P, A, q, l, u）、解、指令、print() の出力、V2X の警告
           │
           ▼
test/data/golden/*.json
           │
           ▼
test/test_golden_equivalence.cpp（gtest）
  └─ 同じ入力を MpcController に与え、上の出力を比べる（メッセージは数値を除いた文言）
```

| golden データ | 確かめること |
|---|---|
| `citycircuit_basic.json`（110 周期、約 0.29 MB） | 通常の走行（参照パス、QP、解、指令）と、100 周期目の参照パスの作り直し |
| `map.json` | 地図の前処理（穴埋め）と `line_aa` |

許容誤差は、参照パス 1e-9、QP 1e-6、解と指令 1e-3。許容誤差 0 で比べると、参照パス・QP・解は一致し、指令だけが最大 2.4e-7 ずれる（メッセージのフィールドが float32 のため）。

`generate_golden.py` には、上に加えて次の 7 シナリオがある。データは大きさを抑えるため commit していないが、`--all` で作り直してテストできる（下の手順）。移植時にはこの 8 シナリオすべてで一致を確かめており、許容誤差 0 での差は QP の l / u が最大 4.4e-16、解が最大 1.9e-12 だった。

| シナリオ | 確かめること |
|---|---|
| `citycircuit_stop_request`（200 周期） | 停止要求後の減速と、0.5 m/s 未満で 0 |
| `citycircuit_avoidance`（130 周期） | 障害物ありの経路制約、解けない周期 |
| `citycircuit_v2x_anomaly`（60 周期） | V2X の位置の跳び、速度上限超えの警告とリセット |
| `citycircuit_tuning`（90 周期） | 実行中の `v_max`・重み・ゲインなどの変更と、その後の停止要求 |
| `citycircuit_infeasible`（70 周期） | QP が infeasible のとき前回の解を使う |
| `citycircuit_open_path_end` | 周回しない経路の終端で Python 版が `ValueError` で止まる周期に、C++ 版も例外を投げる |
| `kashiwanoha_basic`（60 周期） | 毎周期の安全マージンの緩和と解き直し |

シナリオは `generate_golden.py` の `SCENARIOS` に、`avoidance`・`stop_cycle`・`tuning_cycle`・`v2x_anomaly`・`lateral_shift`・`config_overrides` のキーで追加できる。commit するのは `COMMITTED_SCENARIOS` に挙げたものだけ。`test_golden_equivalence` は golden のディレクトリにある JSON（`map.json` 以外）をすべてシナリオとして読む。

確かめていないもの：解けない状態が 20 周期以上続いてから回復したときのメッセージ（`Problem solved after … infeasible iterations`、`No control signal computed!`）。

それ以外のテスト：

| テスト | 内容 |
|---|---|
| `test_<クラス名>`（`test_geometry`、`test_mpc_solver` など） | コアの各クラスと、ノード層の `config_loader`・`execution_stats` の単体テスト。Python 版から引き継いだ既知の問題は `KnownIssue_` で始まるテストで現在の挙動を固定している |
| `test_mpc_controller_node` | ノードの結合テスト。odometry と trajectory（`simple_trajectory_generator` の CSV）を publish し、`/control/command/control_cmd` が出ることを確かめる |

golden データの作り直し（autoware コンテナ内、`make autoware-build` の後）：

```bash
source /opt/ros/humble/setup.bash
source /autoware/install/setup.bash
source /aichallenge/workspace/install/setup.bash
PKG=/aichallenge/workspace/src/aichallenge_submit/multi_purpose_mpc_ros
"$(ros2 pkg prefix multi_purpose_mpc_ros)/.venv/bin/python3" \
  "$PKG/test/golden/generate_golden.py" --output "$PKG/test/data/golden"
```

全シナリオでのテスト（commit していないシナリオを含む。データは別のディレクトリに作り、`MPC_GOLDEN_DIR` で指定する）：

```bash
"$(ros2 pkg prefix multi_purpose_mpc_ros)/.venv/bin/python3" \
  "$PKG/test/golden/generate_golden.py" --all --output /tmp/mpc_golden_all
cd /aichallenge/workspace
MPC_GOLDEN_DIR=/tmp/mpc_golden_all colcon test --packages-select multi_purpose_mpc_ros \
  --ctest-args -R test_golden_equivalence --event-handlers console_direct+
```

テストの実行（autoware コンテナ内）：

```bash
cd /aichallenge/workspace
colcon build --symlink-install --packages-select multi_purpose_mpc_ros
colcon test --packages-select multi_purpose_mpc_ros --event-handlers console_direct+
```
