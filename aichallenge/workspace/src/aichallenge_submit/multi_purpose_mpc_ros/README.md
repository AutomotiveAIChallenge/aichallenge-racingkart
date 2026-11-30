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

## design

処理の流れ・QP の定式化・各モジュールの責務・config の説明は [docs/spec/mpc-controller.md](../../../../../docs/spec/mpc-controller.md) を参照。

## Attribution
This repository includes code derived from:

Multi-Purpose-MPC  
Author: Mats Steinweg  
Original repository: https://github.com/matssteinweg/Multi-Purpose-MPC

Used with permission from the author.
