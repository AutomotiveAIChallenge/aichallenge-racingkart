# multi_purpose_mpc_ros

このパッケージはリポジトリ内（`aichallenge/workspace/src/aichallenge_submit/multi_purpose_mpc_ros/`）に直接収録されています。別途 `git clone` は不要です。

## build

autoware コンテナ内で実行します（`make autoware-bash` または `make autoware-build`）：

```bash
cd /aichallenge/workspace
colcon build --symlink-install --allow-overriding gyro_odometer \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

- C++ 版のライブラリとノード `mpc_controller_node` がビルドされます。
- Python 版のために、ビルド時に仮想環境が `${ROS_WS}/install/multi_purpose_mpc_ros/.venv` に作成されます。

## run

通常は `aichallenge_submit_launch` の `control/mpc.launch.xml` から起動します。既定は C++ 版で、`use_cpp_mpc:=false` を指定すると Python 版が起動します。`track` 引数で `config.yaml` / `config_<track>.yaml` を切り替えます。

### MPC コントローラー（C++ 版、既定）

```bash
ros2 run multi_purpose_mpc_ros mpc_controller_node --ros-args \
  -p config_path:=$(ros2 pkg prefix multi_purpose_mpc_ros)/share/multi_purpose_mpc_ros/config/config.yaml
```

### MPC コントローラー（Python 版）

```bash
ros2 run multi_purpose_mpc_ros run_mpc_controller.bash \
  --config_path $(ros2 pkg prefix multi_purpose_mpc_ros)/share/multi_purpose_mpc_ros/config/config.yaml
```

### 障害物回避（V2X）を有効にする

既定では無効です。有効にすると、`/v2x/vehicle_positions` の他車両の将来位置を予測して地図に障害物として描き込み、避けるように走ります。C++ 版と Python 版のどちらも、ROS パラメータ `use_obstacle_avoidance` で切り替えます。

- 通常の起動（`reference.launch.xml` から `control/mpc.launch.xml` を include）では、`reference.launch.xml` がこの引数を渡していないため、`aichallenge_submit_launch/launch/control/mpc.launch.xml` の既定値を `true` に書き換えます。

  ```xml
  <arg name="use_obstacle_avoidance" default="true"/>
  ```

- `ros2 run` で直接起動する場合は、ROS パラメータを指定します（Python 版も同じく `--ros-args -p use_obstacle_avoidance:=true` を付けます）。

  ```bash
  ros2 run multi_purpose_mpc_ros mpc_controller_node --ros-args \
    -p config_path:=$(ros2 pkg prefix multi_purpose_mpc_ros)/share/multi_purpose_mpc_ros/config/config.yaml \
    -p use_obstacle_avoidance:=true
  ```

回避に使う値（他車両の半径など）は config の `v2x_obstacle_avoidance` 節で設定します。詳細は [docs/spec/mpc-integration.md](../../../../../docs/spec/mpc-integration.md) の「障害物回避」を参照。

## test

C++ 版のテスト（gtest）を autoware コンテナ内で実行します。ROS 2 を起動するのは `test_mpc_controller_node` だけです。

```bash
cd /aichallenge/workspace
colcon build --symlink-install --packages-select multi_purpose_mpc_ros \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test --packages-select multi_purpose_mpc_ros --event-handlers console_direct+
colcon test-result --test-result-base build/multi_purpose_mpc_ros --verbose
```

- `--event-handlers console_direct+` を付けると、テストの出力がそのまま表示されます。
- `colcon test-result` は結果の XML（`build/multi_purpose_mpc_ros/test_results/`）を集計し、失敗したテストを `--verbose` で表示します。以前の実行の XML も集計に含まれます。

テストを絞って実行する場合：

```bash
# テストの実行ファイル（CTest のテスト名）を正規表現で指定
colcon test --packages-select multi_purpose_mpc_ros --ctest-args -R test_geometry

# 実行ファイルを直接実行し、gtest のケースを指定
./build/multi_purpose_mpc_ros/test_mpc_controller --gtest_filter='MpcController.StopRequest*'
```

| テスト | 内容 |
|---|---|
| `test_<クラス名>`（`test_geometry`、`test_mpc` など） | コアの各クラスと、ノード層の `config_loader`・`execution_stats`・`tuning` の単体テスト |
| `test_closed_loop` | `Mpc` と簡単な車両モデルの閉ループ（直線の横から経路に近づくこと、円の経路をまわり続けること） |
| `test_mpc_controller_node` | ノードの結合テスト（ROS 2 を起動し、2 つのコースで `/control/command/control_cmd` が出ること、範囲外のパラメータの拒否（範囲外の値を 1 つでも含む要求は全体を拒否）、実行中のパラメータ変更、コントローラを作る前のパラメータ変更、起動時に与えたパラメータ、停止要求と再開を確かめる）と、入力の古さの判定（`is_stale()`）の単体テスト |

- `test/test_v2x_vehicle_tracker.py`（Python 版の pytest）は CMake に登録しておらず、`colcon test` では実行されません。

## コードの読み方（C++ 版）

C++ 版のソースは `src/` にあります。1 制御周期の処理は、次の順に読むと流れを追えます。

| 順 | ファイルと関数 | 内容 |
|---|---|---|
| 1 | `mpc_controller_node.cpp` の `MpcControllerNode::on_timer()` | ROS 2 ノード。odometry と trajectory を受け取り、タイマーで 1 周期分の処理を呼んで、指令を publish する |
| 2 | `mpc_controller.cpp` の `MpcController::run()` | 1 周期の処理。参照経路の更新、障害物の反映、車両の状態の更新、MPC の計算、指令への仕上げ（`shape_command()`） |
| 3 | `mpc.cpp` の `Mpc::compute_control()` | MPC の本体。QP を作って解き、解けないときは安全マージンを緩めて解き直す。それでも解けなければ前回の解を使う |
| 4 | `mpc_qp.cpp` の `build_qp()` | QP（コスト P・q と、制約 A・l・u）の組み立て。変数と制約の並びは `mpc_qp.hpp` のコメントにある |
| 5 | `spatial_bicycle_model.cpp` の `linearize()` | 車両モデル（経路に沿った状態 e_y・e_ψ・t）とその線形化。用語は `spatial_bicycle_model.hpp` の先頭にある |
| 6 | `path_constraints.cpp` の `simple_path_bounds()` | 横位置の上下限（経路制約）。障害物回避を使うときは `obstacle_path_bounds()` |
| 7 | `osqp_solver.cpp` の `solve_qp()` | OSQP で QP を解く |

そのほかのファイルは、必要になったときに読めば足ります。

- `reference_path.cpp`：trajectory から waypoint（位置・向き・曲率・道幅・速度）を作る。
- `tuning.cpp`：`ros2 param set` で変えられるパラメータの宣言・反映・値の検査。パラメータを足すときはここを直す。
- `config_loader.cpp`：config.yaml と地図の読み込み。
- `execution_stats.cpp`：制御周期と処理時間の計測（`use_stats` が true のときにログに出す）。
- `message_conversion.cpp`：ROS メッセージと MPC の型の変換。
- `occupancy_grid_map.cpp`、`geometry.cpp`、`v2x_vehicle_tracker.cpp`：地図、幾何の補助関数、V2X の他車両の追跡。

## design

C++ 版と Python 版の構成・処理の流れ・QP の定式化・各モジュールの責務・config・既知の問題は [docs/spec/mpc-controller.md](../../../../../docs/spec/mpc-controller.md) を参照。

## Attribution
This repository includes code derived from:

Multi-Purpose-MPC  
Author: Mats Steinweg  
Original repository: https://github.com/matssteinweg/Multi-Purpose-MPC

Used with permission from the author.

The Python implementation in this package was ported from [Roborovsky-Racers/multi_purpose_mpc_ros](https://github.com/Roborovsky-Racers/multi_purpose_mpc_ros), a ROS 2 package port of Multi-Purpose-MPC, and was then modified for this repository. The C++ implementation is a port of that Python implementation.
