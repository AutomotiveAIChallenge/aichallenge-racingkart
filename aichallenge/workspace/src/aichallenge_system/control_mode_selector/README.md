# control_mode_selector

参加者の運転モード（手動、操舵のみ自動、自動）に応じて、自動走行と手動走行の制御指令・ギア指令を選んで車両へ転送し、運転モードを出すノード。

自動側の入力は 1 つだけである。参加者が複数のコントローラを使い分ける場合は、参加者のスタックの中で 1 つにまとめてから、この入力に出す。

仕組み全体の説明（トピック、運転モード、実車とシミュレーションの違い、制限事項）は [docs/spec/control-mode-selector.md](../../../../../docs/spec/control-mode-selector.md) にある。

## ノード

`/control/control_mode_selector`（`control_mode_selector_node`）。`launch/control_mode_selector.launch.xml` が名前空間 `/control` で起動する。

ノードは、入力を `~/input/...`、出力を `~/output/...` という名前で持つ（`~` は `/control/control_mode_selector`）。launch がそれぞれを、ほかのノードが使う名前に付け替える。

| 向き | ノードの中の名前 | launch で付け替えたあとの名前 | 型 |
|---|---|---|---|
| 入力 | `~/input/auto/control_cmd` | `/control/control_mode_selector/auto/control_cmd` | `autoware_auto_control_msgs/AckermannControlCommand` |
| 入力 | `~/input/auto/gear_cmd` | `/control/control_mode_selector/auto/gear_cmd` | `autoware_auto_vehicle_msgs/GearCommand` |
| 入力 | `~/input/manual/control_cmd` | `/control/control_mode_selector/manual/control_cmd` | `AckermannControlCommand` |
| 入力 | `~/input/manual/gear_cmd` | `/control/control_mode_selector/manual/gear_cmd` | `GearCommand` |
| 入力 | `~/input/control_mode_request` | `/control/control_mode_selector/control_mode_request` | `autoware_auto_vehicle_msgs/ControlModeReport` |
| 入力 | `~/input/velocity_status` | `/vehicle/status/velocity_status` | `autoware_auto_vehicle_msgs/VelocityReport` |
| 出力 | `~/output/control_cmd` | `/control/command/control_cmd` | `AckermannControlCommand` |
| 出力 | `~/output/gear_cmd` | `/control/command/gear_cmd` | `GearCommand` |
| 出力 | `~/output/control_mode` | `/control/control_mode_selector/control_mode` | `ControlModeReport` |

launch を通さずに起動すると、付け替えが行われない。その場合、ノードは `/control/control_mode_selector/input/auto/control_cmd` のような名前で待つので、コントローラの出力先と合わない。

## パラメータ

`config/control_mode_selector.param.yaml`。コードには既定値を持たせていない。

| 名前 | 内容 |
|---|---|
| `initial_mode` | 起動時の運転モード。`manual` / `autonomous_steer_only` / `autonomous` |
| `control_mode_publish_rate` | `~/output/control_mode` を出す周期 [Hz] |
| `gear_change_max_speed` | ギア指令を転送しなくなる車速 [m/s]。車速の絶対値がこの値以上のあいだと、車速をまだ受けていないあいだは、ギア指令を捨てる |

## launch の引数

launch の引数は、同じ範囲で読み込まれるほかの launch ファイルと共有される。重ならないように、パッケージ名を付けている。

| 名前 | 既定値 | 内容 |
|---|---|---|
| `control_mode_selector_param_path` | `config/control_mode_selector.param.yaml` | パラメータファイル |
| `control_mode_selector_initial_mode` | `autonomous` | 起動時の運転モード |
| `control_mode_selector_output_control_cmd` | `/control/command/control_cmd` | 制御指令の出力先 |
| `control_mode_selector_output_gear_cmd` | `/control/command/gear_cmd` | ギア指令の出力先 |
| `control_mode_selector_input_velocity_status` | `/vehicle/status/velocity_status` | 車速の入力元 |
| `use_sim_time` | `false` | シミュレーションの時刻を使うか |

## 構成

| ファイル | 内容 |
|---|---|
| `src/control_mode_selector.hpp` / `.cpp` | 選択のロジック（ROS のノードに依存しない） |
| `src/control_mode_selector_node.hpp` / `.cpp` | ノード（パラメータ、購読、出力、状態のタイマー、ログ） |
| `test/test_control_mode_selector.cpp` | ロジックの単体テスト |
| `test/test_control_mode_selector_node.cpp` | ノードの結合テスト |

## テスト

開発用コンテナの中のワークスペースで、ビルドのあとに実行する。ホストでは実行できない。

```bash
make autoware-bash
cd /aichallenge/workspace
colcon build --packages-select control_mode_selector
colcon test --packages-select control_mode_selector --event-handlers console_direct+
colcon test-result --verbose
```

`control_mode_selector` と `manual_controller` を一度に実行するときは、`--executor sequential` を付ける。理由は [docs/spec/control-mode-selector.md](../../../../../docs/spec/control-mode-selector.md) の「テスト」にある。
