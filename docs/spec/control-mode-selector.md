# 手動走行と自動走行の切り替え（control_mode_selector / manual_controller）

走行中に手動走行と自動走行を切り替え、どちらで走っているかを記録するための仕組み。シミュレーションと実車で同じ経路・同じ操作にしている。

## 目的

- 走行中に手動走行と自動走行を切り替えられるようにする。
- 手動に切り替えた回数と時間を、あとから集計できるように記録する。
- シミュレーション大会と実車大会で、仕組みと集計を共通にする。

範囲は「運転モードをトピックとログに出す」までで、集計そのものは含まない。AWSIM と実車 driver（`racing_kart_interface`）は変更していない。

## 構成

`aichallenge_system` の 2 つのノードが担う。どちらも `aichallenge_system.launch.xml` から、シミュレーションでも実車でも常時起動する。

| ノード | パッケージ | 役割 |
|---|---|---|
| `/control/control_mode_selector` | `control_mode_selector` | 運転モードを持ち、それに応じて自動と手動の制御指令・ギア指令を選んで車両へ転送する。運転モードを周期的に出す |
| `/control/manual_controller` | `manual_controller` | joy（またはキーボード）から、手動の制御指令・ギア指令・運転モードの切替要求を作る |

```text
control (mpc など)
  ├─▶ /control/control_mode_selector/auto/control_cmd ──────┐
  └─▶ /control/control_mode_selector/auto/gear_cmd ─────────┤
                                                            ├─▶ control_mode_selector
joy ─▶ manual_controller                                    │
  ├─▶ /control/control_mode_selector/manual/control_cmd ────┤
  ├─▶ /control/control_mode_selector/manual/gear_cmd ───────┤
  └─▶ /control/control_mode_selector/control_mode_request ──┘

control_mode_selector
  ├─▶ /control/command/control_cmd ─┬─▶ AWSIM                                           (sim)
  │                                 └─▶ raw_vehicle_cmd_converter ─▶ actuation_cmd ─▶ driver (実車)
  ├─▶ /control/command/gear_cmd ─────▶ AWSIM (sim) / driver (実車)
  └─▶ /control/control_mode_selector/control_mode
```

AWSIM と実車の変換ノードが受けるトピック（`/control/command/control_cmd`、`/control/command/gear_cmd`）は、この仕組みを入れる前と同じ名前である。

## トピック

| トピック | 型 | 向き |
|---|---|---|
| `/control/control_mode_selector/auto/control_cmd` | `autoware_auto_control_msgs/AckermannControlCommand` | 自動側のコントローラ → `control_mode_selector` |
| `/control/control_mode_selector/auto/gear_cmd` | `autoware_auto_vehicle_msgs/GearCommand` | 自動側のコントローラ → `control_mode_selector` |
| `/control/control_mode_selector/manual/control_cmd` | `AckermannControlCommand` | `manual_controller` → `control_mode_selector` |
| `/control/control_mode_selector/manual/gear_cmd` | `GearCommand` | `manual_controller` → `control_mode_selector` |
| `/control/control_mode_selector/control_mode_request` | `autoware_auto_vehicle_msgs/ControlModeReport` | `manual_controller`・RViz・CLI・adapter・強化学習環境 → `control_mode_selector` |
| `/control/control_mode_selector/control_mode` | `ControlModeReport` | `control_mode_selector` → 集計・rosbag・参加者 PC |
| `/control/command/control_cmd` | `AckermannControlCommand` | `control_mode_selector` → AWSIM / 変換ノード |
| `/control/command/gear_cmd` | `GearCommand` | `control_mode_selector` → AWSIM / driver |
| `/control/manual_controller/joy` | `sensor_msgs/Joy` | joy のノード → `manual_controller` |
| `/vehicle/status/velocity_status` | `autoware_auto_vehicle_msgs/VelocityReport` | AWSIM / driver → `control_mode_selector`（走行中のギア指令を止めるため） |

各コントローラ（mpc、pure_pursuit、tiny_lidar_net、pilot_net）は、`aichallenge_submit_launch/launch/control/*.launch.xml` の remap で `auto` に出力している。コントローラのソースは変えていない。

## control_mode_selector

### 運転モード

運転モードは `control_mode_selector` が持つ。`control_mode_request` を 1 回でも受ければ切り替えて保持する。

| モード | 制御指令 | ギア指令 |
|---|---|---|
| `AUTONOMOUS` | 自動の指令をそのまま転送する | 自動のものだけ転送する |
| `AUTONOMOUS_STEER_ONLY` | 自動の最新の操舵と、手動の最新の加減速を組み合わせて転送する。自動と手動のどちらの指令を受けたときにも転送する。どちらか一方をまだ受けていなければ転送しない | 手動のものだけ転送する |
| `MANUAL` | 手動の指令をそのまま転送する | 手動のものだけ転送する |

- 起動時のモードは launch の引数で決まる。`simulation` が真なら `AUTONOMOUS`、偽なら `MANUAL`。
- 対応していないモード（`AUTONOMOUS_VELOCITY_ONLY` など）の要求は無視し、警告ログを出す。
- 無効だった側のギア指令は捨てる。モードを切り替えても、後から適用しない。

### 走行中のギア指令

車両が動いているあいだは、ギア指令を転送しない。走行中にギアを切り替えると、車両の故障の原因になるためである。

- 車速（`/vehicle/status/velocity_status` の `longitudinal_velocity`）の絶対値が `gear_change_max_speed`（0.5 m/s）以上のあいだ、有効な側のギア指令を捨てる。
- 車速を一度も受けていないあいだも捨てる。止まっていると確かめられないためである。
- `DRIVE`、`REVERSE`、`NEUTRAL` のどれも、また今と同じギアの指令も、区別せずに捨てる。
- 捨てた指令は、止まったあとにも適用しない。ギアを変えるには、止まってからもう一度操作する。
- 捨てたときは、1 秒おきに警告ログを出す。
- 自動側と手動側のどちらのギア指令にも働く。シミュレーションでも同じである。

これは `control_mode_selector` を通る指令に対する予防であり、車両側の保護の代わりではない。運営の joy のギア操作（driver が直接読む）と、出力トピックに直接出されたギア指令には働かない。

### 自動側の入力

自動側の入力は `auto` の 1 つだけである。`control_mode_selector` が決めるのは「参加者の手動と自動のどちらを車両に送るか」までで、自動側のどのコントローラを使うかは決めない。スタック回避用など、通常とは別のコントローラを併用する場合は、参加者のスタックの中で 1 つにまとめてから `auto` に出す。Autoware でも、自動側の切り替え（`scenario_selector` など）は自動運転のスタックの内側にあり、運転の主体を選ぶ `vehicle_cmd_gate` が受ける自動の入力は 1 つである。

### 転送のしかた

指令は、受信したその場で転送する。タイマーでは出さず、時刻も書き換えない。そのため、周期と時刻はコントローラが出したままになる。今の運転モードで使わない入力は何も転送しない。

### 状態の出力

`/control/control_mode_selector/control_mode` を 20 Hz で周期的に出す。時刻は現在時刻。実車 driver と AWSIM が出す `/vehicle/status/control_mode` と同じ型・同じ出し方なので、手動走行の回数と時間は、どちらのトピックにも同じ処理で数えられる。

| トピック | 表すもの |
|---|---|
| `/control/control_mode_selector/control_mode` | 参加者の運転モード。集計に使う。`AUTONOMOUS_STEER_ONLY` は自動として数える |
| `/vehicle/status/control_mode` | 実車では driver のモード（運営の介入）、シミュレーションでは AWSIM 自身の入力モード |

モードが変わったときは、`Control mode: AUTONOMOUS -> MANUAL` のようにログにも出す。

RViz では、速度やギアの重ね表示（`autoware_overlay_rviz_plugin/SignalDisplay`）の下に、`/control/control_mode_selector/control_mode` のモードを色分けしたラベルで出す。1 秒以上届かないと `NO REPORT` になる。シミュレーション用と実車用の RViz 設定のどちらにもこの重ね表示が入っているので、設定は変えていない。

### 混在の検知

出力トピック（`/control/command/control_cmd`、`/control/command/gear_cmd`）に `control_mode_selector` 以外の publisher が居ると、1 秒おきに警告ログを出す。コントローラが `auto` ではなく出力トピックに直接出していると、セレクタを通らないので、手動走行に切り替えても自動の指令が混ざる。

### パラメータ（`control_mode_selector/config/control_mode_selector.param.yaml`）

| 名前 | 内容 |
|---|---|
| `initial_mode` | 起動時のモード。`manual` / `autonomous_steer_only` / `autonomous`。launch の引数 `control_mode_selector_initial_mode` で上書きされる |
| `control_mode_publish_rate` | 状態を出す周期 [Hz] |
| `gear_change_max_speed` | ギア指令を転送しなくなる車速 [m/s]（上の「走行中のギア指令」） |

## manual_controller

### 操作

実車 driver の手動走行と同じ操作にしている。ただし、緊急停止とその解除の操作は持たない（下の「緊急停止」）。既定の割り当ては Logitech Gamepad F310 である。

| 操作 | ゲームパッド | キーボード | 動作 |
|---|---|---|---|
| 手動 | A | z | `MANUAL` を要求する |
| 操舵のみ自動 | X | x | `AUTONOMOUS_STEER_ONLY` を要求する |
| 自動 | Y | c | `AUTONOMOUS` を要求する |
| 操舵 | 左スティック横 | a / d、← / → | 操舵の割合。上限は 0.9 |
| アクセル | 右トリガ | w、↑ | アクセルの割合（0〜1） |
| ブレーキ | 左トリガ | s、↓ | ブレーキの割合（0〜1） |
| ギア N | 十字キー横（軸の値が +1 の向き） | n | `NEUTRAL` |
| ギア D / R | 十字キー上 / 下 | f / b | `DRIVE` / `REVERSE` |

- モードの切替要求は、ボタンを押している間、毎回送る。1 回取りこぼしても切り替わる。
- 複数のモードボタンを同時に押したときは、手動、操舵のみ自動、自動の順で優先する。
- ギア指令は、運転モードが `AUTONOMOUS` のときは `control_mode_selector` が転送しない。
- ギアは、車両が止まっているときだけ切り替わる（「走行中のギア指令」）。
- 十字キーの横軸のどちら向きが +1 かは、実機では未確認である。実車 driver と同じ軸・同じ値で判定している。

### 緊急停止

`manual_controller` は、緊急停止の機能を持たない。実車 driver の緊急停止（LB / RB / START / BACK）と解除は、今までどおり運営の joy だけが操作できる。参加者のゲームパッドのこれらのボタンは、何もしない。参加者が車両を止めるときは、手動に切り替えてブレーキを踏む。

### joy が無いとき

joy を一度も受けていない間と、割り当てた番号に届かない joy（軸やボタンが足りない）を受けている間は、停止指令（ブレーキ全開・操舵中立）を出し、要求は出さない。

走行中に joy が届かなくなった場合（参加者 PC との通信が切れた場合など）は、最後に受けてからの時間で 2 段階に動作を変える。

| 最後の joy からの時間 | 動作 |
|---|---|
| `joy_lost_coast_timeout_sec`（2 秒）まで | 最後の joy をそのまま使う。短い瞬断では何も変わらない |
| それを超えたら | 惰行。アクセルを離す。舵角とブレーキは最後の値を保つ。ボタンと十字キーの要求は出さない |
| `joy_lost_brake_timeout_sec`（600 秒）を超えたら | 停止指令（ブレーキ全開・操舵中立）。joy を受けていないときと同じ |

- 新しい joy が届けば、すぐに通常の動作に戻る。
- ゲームパッドを抜いた場合は、通信が切れた場合と違い、すぐにアクセルと操舵が離した状態になる。joy のノードが、全部の軸を離した状態の joy を最後に 1 回出してから止まるためである。そのあとは上の表のとおりに進む。
- 惰行で舵角を保つのは、途絶の前後で操舵が急に変わらないようにするためである。
- 運転モードが `AUTONOMOUS` のときは、手動の指令を使わないので、途絶の影響は無い。
- `joy_lost_brake_timeout_sec` は暫定の値で、実車 driver の joy のしきい値（`joy_delay_threshold`）と同じにしてある。平地では惰行のうちに車両が止まるので、この段は実質的に働かない。大会に向けて調整が要る。

### 指令への換算

指令は 20 Hz のタイマーで出す。

- **舵角**: 操舵の割合 × `steer_angle_range`（0.698 rad = 40 度。実車 driver の操舵角の範囲）。
- **加速度**: アクセルとブレーキの割合を、設定ファイルの折れ線の表で加速度に直す。表の値は `aichallenge_submit_launch/data/` の `accel_map.csv` と `brake_map.csv` の点である。実車では変換ノード（`raw_vehicle_cmd_converter`）が同じマップで踏み込み率に戻すので、ペダルがトリガどおりに動く。
- ブレーキの割合が `brake_priority_threshold`（0.01）を超えていたら、アクセルを無視する。加速度は 1 つしか送れないためである。
- 両方離すと、アクセルを離したときの加速度（-0.50 m/s²）になり、惰行する。
- **シミュレーションでは、アクセルとブレーキの表を AWSIM 用に置き換える**（`config/manual_controller.awsim.param.yaml`。launch の引数 `simulation` が真のときに読み込む）。シミュレーションには変換ノードが無く、AWSIM は加速度をそのまま使うためである。ペダルを離したときは 0.0 m/s²（減速は AWSIM の転がり抵抗に任せる）、アクセル全開は 0.7 m/s²、全ブレーキは -1.6 m/s² で、間は直線でつなぐ。0.7 と -1.6 は、リファレンスの MPC の加速度指令の上下限（`multi_purpose_mpc_ros` の `config.yaml` の `mpc.a_max` と `mpc.a_min`）である。joy が無いときの停止指令（全ブレーキ）も、シミュレーションでは -1.6 m/s² になる。

表はマップの CSV から読み込んでいない。マップを変更したら、設定ファイルの表も手で直す必要がある。

### パラメータ（`manual_controller/config/manual_controller.param.yaml`）

| 名前 | 内容 |
|---|---|
| `publish_rate` | 指令を出す周期 [Hz] |
| `steer_angle_range` | 操舵の割合 1.0 のときの舵角 [rad] |
| `max_steer_ratio` | 操舵の割合の上限 |
| `joy_lost_coast_timeout_sec` | joy が届かなくなってから惰行に入るまでの時間 [s] |
| `joy_lost_brake_timeout_sec` | joy が届かなくなってから停止指令を出すまでの時間 [s]。暫定の値 |
| `joy.*` | joy の軸とボタンの番号と、トリガーを離したときの値（`joy.trigger_released_value`）と全押しの値（`joy.trigger_pressed_value`）。別の機種を使うときに書き換える |
| `accel.ratios` / `accel.accelerations` | アクセルの割合と加速度 [m/s²] の表 |
| `brake.ratios` / `brake.accelerations` | ブレーキの割合と加速度 [m/s²] の表 |
| `brake_priority_threshold` | ブレーキを優先する割合のしきい値 |

## joy の入力元

joy のノードは `/control/joy` という名前で起動し、`/control/manual_controller/joy` に出す。

| 環境 | 入力元 | 起動のしかた |
|---|---|---|
| シミュレーション | Autoware のコンテナに繋いだゲームパッド | `manual_controller.launch.xml` が `joy_node` を起動する（`manual_controller_input_source` の既定値 `joy`） |
| シミュレーション（キーボード） | Autoware のコンテナから見えるキーボード | `manual_controller_input_source` を `keyboard`（`/dev/input/event*` を読む）または `keyboard_x11`（X サーバから読む。リモートデスクトップ向け）にする |
| 実車 | 参加者 PC のゲームパッド | 参加者 PC で `remote/joy.bash` を起動する。zenoh ブリッジ経由で車両に届く。車両側では joy のノードを起動しない（`manual_controller_input_source` の既定値 `none`） |

`manual_controller_input_source` は `manual_controller.launch.xml` の引数で、既定値は `simulation` が真なら `joy`、偽なら `none` である。`aichallenge_system.launch.xml` を起動するときに `manual_controller_input_source:=keyboard` のように渡せば、そのまま届く。

キーボードの入力ノードは、選択中のウィンドウに関係なくキーを読む。`keyboard` は、コンテナから見えるすべてのキーボードを読む。キーボードが読めない間は joy を出さないので、`manual_controller` は joy が無いときの動作（上の「joy が無いとき」）になる。有効にしている間は、ターミナルで同じキーを打ってもモードやギアが変わり、手動走行として記録される。AWSIM 自身も、手元で操作するためのキー（W / A / S / D、矢印、D / P / R / N など）を読むが、ROS の指令で走っているあいだは働かない。AWSIM の画面操作のキー（1〜4、F1、F2）とは重ならないようにしている。ただし、AWSIM を `--observer-camera` 付きで起動すると、C が観戦用カメラの切替と重なる（同梱の起動スクリプトは付けていない）。

## 実車での流れ

1. 車両の Autoware を起動すると、`control_mode_selector` は `MANUAL` で起動する。参加者の joy が届くまでは、`manual_controller` の停止指令が出る。
2. 参加者 PC で zenoh ブリッジと `remote/joy.bash` を起動する。
3. 運営が driver を自動モードにする（遠隔操作の「レース開始」）。
4. 参加者が自分の joy で Y を押すと、`control_mode_selector` が `AUTONOMOUS` になり、コントローラの指令で走り出す。3 より先に押しておいてもよい。
5. 走行中に A を押すと手動走行になり、Y で自動に戻る。

参加者 PC には、`/control/control_mode_selector/control_mode` も zenoh で届く。切り替わったかどうかを確認できる。

走行前の確認（`vehicle/setup_check.sh --phase autoware`）は、参加者の joy と手動コントローラの指令が届いていること、自動側のコントローラが `auto` に正の加速度を出していることを確かめる。車両に届く指令の値は確かめない（手動モードの間は手動コントローラの指令になるため）。

## 制限事項

- **強制力は無い。** 参加者のノードが `/control/command/control_cmd` に直接出せば、セレクタを通らない。記録できるのは、セレクタを通る手動走行だけである。
- **AWSIM 本体の手動切替は別物。** AWSIM の UI で手動モードにした走行は、`control_mode_selector` の状態には現れない。
- **1 台の PC で複数台を動かすと、全車が同じゲームパッドを読む。** 車両ごとに別の PC で Autoware を動かす構成では起きない。
- **実車では、運営が driver を自動モードにしている間だけ効く。** driver が手動モード、操舵のみ自動、緊急停止のときは、参加者側の指令は一部または全部が無視される。
- **操舵の最大値は、実車 driver の手動より約 1 割小さい。** driver が自動経路の操舵を ±0.8 で制限しているためである（手動は ±0.9）。
- **joy が途絶えたあとの惰行は、舵角が固定のまま続く。** `joy_lost_brake_timeout_sec` が長いと、止まるまでの間（マップ上の減速 0.5 m/s² で、5.5 m/s から約 11 秒・約 30 m）は誰にも操縦されない。下り坂では止まらない可能性がある。
- **`control_mode_selector` は指令の古さを見ない。** 操舵のみ自動では、手動コントローラ自体が止まると最後の加減速が使われ続け、自動側が止まると最後の舵角が使われ続ける。自動側が止まっても、手動の加減速（ブレーキ）は転送され続ける。
- **操舵のみ自動では、自動側のコントローラが一度も指令を出していないと、手動の加減速も転送しない。** この場合は手動に切り替える。
- **実車の手動走行は、提出物側の `raw_vehicle_cmd_converter` を通る。** 手動の指令も `/control/command/control_cmd` に出て、提出物の launch が起動するこの変換ノードを経て driver に届く。提出物の launch が壊れていると、参加者は joy で車両を動かせない。この変換ノードが、オドメトリと操舵状態を受けるまで出力しない版であれば、自己位置が立ち上がらない状態でも動かせない（イメージ内の版の動作は未確認）。運営の joy（driver が直接読む）は、これらに関係なく効く。
- **手動走行のアクセルとブレーキの換算は、シミュレーションと実車で異なる。** 実車はアクセル全開で 0.60 m/s²、全ブレーキで -34.0 m/s²（変換ノードが踏み込み率 1.0 に戻す）、シミュレーションは 0.7 m/s² と -1.6 m/s² である。シミュレーションの値はリファレンスの MPC の `a_max` と `a_min` に合わせたもので、これらを変更したら手で直す。

## テスト

| パッケージ | テスト | 内容 |
|---|---|---|
| `control_mode_selector` | `test_control_mode_selector` | モード、指令とギアの選び方、走行中のギア指令 |
| `control_mode_selector` | `test_control_mode_selector_node` | パラメータ、トピック名、状態の周期出力、転送、混在の検知 |
| `manual_controller` | `test_manual_controller` | joy の解釈（操舵、ペダル、モード要求、ギア要求、joy の途絶） |
| `manual_controller` | `test_pedal_converter` | 割合から加速度への換算と、表の検査 |
| `manual_controller` | `test_keyboard_joy` | キーの割り当てと、キーボードから作る joy |
| `manual_controller` | `test_manual_controller_node` | 同梱の設定ファイルでの起動、トピック名、指令への換算、要求、joy の途絶 |

CI はビルドだけを行い、テストは実行しない。テストは、開発用コンテナの中で実行する。ホストには ROS 2 と Autoware の環境が無いので、ホストでは実行できない。

```bash
make autoware-bash
cd /aichallenge/workspace
colcon build --packages-select control_mode_selector manual_controller
colcon test --executor sequential --packages-select control_mode_selector manual_controller
colcon test-result --verbose
```

`colcon` は、実行したディレクトリの `build/` を使う。ワークスペース（`/aichallenge/workspace`）以外で実行すると、「Has this package been built before?」というエラーになる。テストは最後にビルドした時点のものが動くので、ソースを変えたあとは先にビルドする。

`--executor sequential` は 2 つのパッケージのテストを順番に実行するために付ける。環境変数 `ROS_DOMAIN_ID` が設定されていると（開発用コンテナでは設定されている）、テストごとの ROS ドメインの分離が働かない。この状態で 2 つのパッケージのテストを並列に実行すると、ノードのテストどうしが同じトピックで干渉して失敗する。
