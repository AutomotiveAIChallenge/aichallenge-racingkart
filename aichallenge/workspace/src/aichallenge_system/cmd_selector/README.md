# cmd_selector

自動走行と手動走行の制御指令・ギア指令を選んで車両へ転送し、運転モードを出すノード。

仕組み全体の説明（トピック、運転モード、実車とシミュレーションの違い、制限事項）は [docs/spec/cmd-selector.md](../../../../../docs/spec/cmd-selector.md) にある。

## ノード

`/control/cmd_selector`（`cmd_selector_node`）。`launch/cmd_selector.launch.xml` が名前空間 `/control` で起動する。

| 向き | トピック | 型 |
|---|---|---|
| 入力 | `~/auto<N>/control_cmd`（N = 0, 1, 2） | `autoware_auto_control_msgs/AckermannControlCommand` |
| 入力 | `~/auto<N>/gear_cmd`（N = 0, 1, 2） | `autoware_auto_vehicle_msgs/GearCommand` |
| 入力 | `~/manual/control_cmd` | `AckermannControlCommand` |
| 入力 | `~/manual/gear_cmd` | `GearCommand` |
| 入力 | `~/control_mode_request` | `autoware_auto_vehicle_msgs/ControlModeReport` |
| 入力 | `~/auto_input_request` | `std_msgs/UInt8` |
| 出力 | `~/output/control_cmd`（launch で `/control/command/control_cmd` に付け替え） | `AckermannControlCommand` |
| 出力 | `~/output/gear_cmd`（launch で `/control/command/gear_cmd` に付け替え） | `GearCommand` |
| 出力 | `~/control_mode` | `ControlModeReport` |
| 出力 | `~/auto_input` | `std_msgs/UInt8` |

`~` は `/control/cmd_selector` である。

## パラメータ

`config/cmd_selector.param.yaml`。コードには既定値を持たせていない。

| 名前 | 内容 |
|---|---|
| `initial_mode` | 起動時の運転モード。`manual` / `autonomous_steer_only` / `autonomous` |
| `control_mode_publish_rate` | `~/control_mode` と `~/auto_input` を出す周期 [Hz] |

## launch の引数

launch の引数は、同じ範囲で読み込まれるほかの launch ファイルと共有される。重ならないように、パッケージ名を付けている。

| 名前 | 既定値 | 内容 |
|---|---|---|
| `cmd_selector_param_path` | `config/cmd_selector.param.yaml` | パラメータファイル |
| `cmd_selector_initial_mode` | `autonomous` | 起動時の運転モード |
| `cmd_selector_output_control_cmd` | `/control/command/control_cmd` | 制御指令の出力先 |
| `cmd_selector_output_gear_cmd` | `/control/command/gear_cmd` | ギア指令の出力先 |
| `use_sim_time` | `false` | シミュレーションの時刻を使うか |

## 構成

| ファイル | 内容 |
|---|---|
| `src/cmd_selector.hpp` / `.cpp` | 選択のロジック（ROS のノードに依存しない） |
| `src/cmd_selector_node.hpp` / `.cpp` | ノード（パラメータ、購読、出力、状態のタイマー、ログ） |
| `test/test_cmd_selector.cpp` | ロジックの単体テスト |
| `test/test_cmd_selector_node.cpp` | ノードの結合テスト |

## テスト

```bash
colcon test --packages-select cmd_selector --event-handlers console_direct+
```
