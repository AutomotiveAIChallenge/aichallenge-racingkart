# multi_purpose_mpc_ros

このパッケージはリポジトリ内（`aichallenge/workspace/src/aichallenge_submit/multi_purpose_mpc_ros/`）に直接収録されています。別途 `git clone` は不要です。

## build

autoware コンテナ内で実行します（`make autoware-bash` または `make autoware-build`）：

```bash
cd /aichallenge/workspace
colcon build --symlink-install --allow-overriding gyro_odometer \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

- ビルド時に仮想環境が `${ROS_WS}/install/multi_purpose_mpc_ros/.venv` に作成されます。

## run

### MPC コントローラー
```bash
ros2 run multi_purpose_mpc_ros run_mpc_controller.bash
```

### MPC コントローラー（C++ 版、移植中）

```bash
ros2 run multi_purpose_mpc_ros mpc_controller_node --ros-args \
  -p config_path:=$(ros2 pkg prefix multi_purpose_mpc_ros)/share/multi_purpose_mpc_ros/config/config.yaml
```

launch から起動するときは `control/mpc.launch.xml` の `use_cpp_mpc:=true` を使う。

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
| `test_<クラス名>`（`test_geometry`、`test_mpc_solver` など） | コアの各クラスと、ノード層の `config_loader`・`execution_stats` の単体テスト |
| `test_golden_equivalence` | Python 版から作った golden データ（`test/data/golden/`）との等価性テスト |
| `test_mpc_controller_node` | ノードの結合テスト（ROS 2 を起動し、`/control/command/control_cmd` が出ることを確かめる） |

- `KnownIssue_` で始まるテストは、Python 版から引き継いだ既知の問題の現在の挙動を固定しています。問題を直すときは、テストも一緒に書き換えます。
- golden データは 1 シナリオだけ commit しています。作り直し方と、ほかのシナリオも含めた全シナリオでのテスト（`generate_golden.py --all` と環境変数 `MPC_GOLDEN_DIR`）は [docs/spec/mpc-controller-cpp.md](../../../../../docs/spec/mpc-controller-cpp.md) の「等価性の確認」を参照。
- `test/test_v2x_vehicle_tracker.py`（Python 版の pytest）は CMake に登録しておらず、`colcon test` では実行されません。

## design

処理の流れ・QP の定式化・各モジュールの責務・config の説明は [docs/spec/mpc-controller.md](../../../../../docs/spec/mpc-controller.md)、C++ 版の設計は [docs/spec/mpc-controller-cpp.md](../../../../../docs/spec/mpc-controller-cpp.md) を参照。

## Attribution
This repository includes code derived from:

Multi-Purpose-MPC  
Author: Mats Steinweg  
Original repository: https://github.com/matssteinweg/Multi-Purpose-MPC

Used with permission from the author.
