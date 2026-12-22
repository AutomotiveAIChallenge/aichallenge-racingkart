# manual_controller

joy（またはキーボード）から、手動走行の制御指令・ギア指令・運転モードの切替要求を作るノード。出力は `control_mode_selector` に入る。

仕組み全体の説明（操作、指令への換算、実車とシミュレーションの違い、制限事項）は [docs/spec/control-mode-selector.md](../../../../../docs/spec/control-mode-selector.md) にある。

## ノード

### `/control/manual_controller`（`manual_controller_node`）

| 向き | トピック | 型 |
|---|---|---|
| 入力 | `~/joy` | `sensor_msgs/Joy` |
| 出力 | `~/output/control_cmd`（launch で `/control/control_mode_selector/manual/control_cmd` に付け替え） | `autoware_auto_control_msgs/AckermannControlCommand` |
| 出力 | `~/output/gear_cmd`（launch で `/control/control_mode_selector/manual/gear_cmd` に付け替え） | `autoware_auto_vehicle_msgs/GearCommand` |
| 出力 | `~/output/control_mode_request`（launch で `/control/control_mode_selector/control_mode_request` に付け替え） | `autoware_auto_vehicle_msgs/ControlModeReport` |

`~` は `/control/manual_controller` である。制御指令は毎周期出す。ギア指令とモード要求は、要求がある周期だけ出す。

### joy の入力元（`/control/joy`）

`launch/manual_controller.launch.xml` の引数 `manual_controller_input_source` で選ぶ。既定値は引数 `simulation` で決まる。真なら `joy`（ゲームパッドがこのコンピュータに繋がっている）、偽なら `none` である。実車では、ゲームパッドは参加者 PC に繋がっていて、joy のノードはそちらで起動する（`remote/joy.bash`）。joy は zenoh ブリッジ経由でこのノードに届くので、車両側では起動しない。どれも `/control/joy` という名前で起動し、`/control/manual_controller/joy` に出す。

| 値 | 起動するノード | 用途 |
|---|---|---|
| `joy` | `joy_node`（`joy` パッケージ） | このコンピュータに繋いだゲームパッド |
| `keyboard` | `keyboard_to_joy_node` | キーボード。`/dev/input/event*` を読む（`input` グループが必要） |
| `keyboard_x11` | `keyboard_x11_to_joy_node` | キーボード。X サーバから読む（リモートデスクトップ向け） |
| `none` | なし | joy がほかから届く場合（実車では参加者 PC から届く） |

キーボードのノードは、Logitech Gamepad F310 と同じ配列の joy を出す。選択中のウィンドウに関係なくキーを読む。

- `keyboard_to_joy_node` は、`/dev/input` にあるすべてのキーボードを読む。どのキーボードで操作してもよい。1 台に絞るときは、パラメータ `device_path` に指定する。
- キーボードが読めない間（デバイスが無い、`input` グループに入っていない、X のディスプレイを開けない、抜かれた）は、joy を出さない。`manual_controller` からは joy が無い状態に見える。1 秒おきに開き直しを試み、読めるようになれば再開する。

## パラメータ

`config/manual_controller.param.yaml`（`manual_controller_node`）と `config/keyboard_to_joy.param.yaml`（キーボードのノード）。コードには既定値を持たせていない。

アクセルとブレーキの表（`accel.*`、`brake.*`）は、`aichallenge_submit_launch/data/` の `accel_map.csv` と `brake_map.csv` の点を書き写したものである。マップを変更したら、この表も手で直す。

シミュレーションでは、`config/manual_controller.awsim.param.yaml` をあとから読み込み、アクセルとブレーキの表（`accel.*`、`brake.*`）を置き換える。AWSIM は加速度をそのまま使うので、ペダルを離したときを 0.0 m/s²、アクセル全開を 0.7 m/s²、全ブレーキを -1.6 m/s² にしている。0.7 と -1.6 は、リファレンスの MPC の加速度指令の上下限（`multi_purpose_mpc_ros` の `config.yaml` の `mpc.a_max` と `mpc.a_min`）である。これらを変更したら、この値も手で直す。launch の引数 `simulation` が真のときに読み込まれる。

別の機種のゲームパッドを使うときは、`joy.*` の番号を書き換える。アクセルとブレーキの軸が、離したときに +1、全押しで -1 以外の値を出す機種では、`joy.trigger_released_value` と `joy.trigger_pressed_value` も書き換える。その間の値は、割合 0 から 1 に直線で換算する。トリガーがボタンとして出る機種には対応していない。

## launch の引数

launch の引数は、同じ範囲で読み込まれるほかの launch ファイルと共有される。重ならないように、パッケージ名を付けている。

| 名前 | 既定値 | 内容 |
|---|---|---|
| `manual_controller_param_path` | `config/manual_controller.param.yaml` | パラメータファイル |
| `manual_controller_keyboard_param_path` | `config/keyboard_to_joy.param.yaml` | キーボードのノードのパラメータファイル |
| `manual_controller_input_source` | `simulation` が真なら `joy`、偽なら `none` | joy の入力元（上の表） |
| `manual_controller_output_control_cmd` | `/control/control_mode_selector/manual/control_cmd` | 制御指令の出力先 |
| `manual_controller_output_gear_cmd` | `/control/control_mode_selector/manual/gear_cmd` | ギア指令の出力先 |
| `manual_controller_output_control_mode_request` | `/control/control_mode_selector/control_mode_request` | モード要求の出力先 |
| `simulation` | `false` | シミュレーションか。真なら、AWSIM 用のアクセルとブレーキの表を使い、joy の入力元の既定値を `joy` にする |
| `use_sim_time` | `false` | シミュレーションの時刻を使うか |

## 構成

| ファイル | 内容 |
|---|---|
| `src/manual_controller.hpp` / `.cpp` | joy の解釈（ROS のノードに依存しない） |
| `src/pedal_converter.hpp` / `.cpp` | アクセルとブレーキの割合から加速度への換算 |
| `src/manual_controller_node.hpp` / `.cpp` | ノード（パラメータ、joy の購読、指令のタイマー、出力） |
| `src/keyboard_joy.hpp` / `.cpp` | キーの割り当てと、押されているキーから joy を作る処理（ROS のノードに依存しない） |
| `src/keyboard_to_joy_node.cpp` / `src/keyboard_x11_to_joy_node.cpp` | キーボードの入力ノード。キーの読み取り（入力デバイス / X サーバ）と、joy の出力 |
| `test/` | 単体テストと、ノードの結合テスト |

## テスト

開発用コンテナの中のワークスペースで、ビルドのあとに実行する。ホストでは実行できない。

```bash
make autoware-bash
cd /aichallenge/workspace
colcon build --packages-select manual_controller
colcon test --packages-select manual_controller --event-handlers console_direct+
colcon test-result --verbose
```

`control_mode_selector` と `manual_controller` を一度に実行するときは、`--executor sequential` を付ける。理由は [docs/spec/control-mode-selector.md](../../../../../docs/spec/control-mode-selector.md) の「テスト」にある。
