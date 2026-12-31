# 車両 PC 操作 TUI（vehicle console）

> 仕様ドキュメント（現仕様の正）。文書運用方針は [docs/README.md](../README.md) を参照。

走行枠のあいだ、車両 PC（ECU）上で行う操作を 1 つの TUI に集約する設計。
既存の `make` ターゲットと `setup_check.sh` を**呼ぶだけ**に徹し、
順序の提示と状態の可視化だけを新しく担う。

## 背景と課題

走行枠ごとの車両側作業は、もともとすべて生のシェルで行われていた。実際の導線は次のとおり。

| # | 場所 | 操作 |
|---|------|------|
| 1 | 手元 | ターミナル① を開く |
| 2 | 手元 | 遠隔操作ツールを起動 |
| 3 | 手元 → 車両 | `ssh` |
| 4 | 車両 | 車両側 zenoh を起動 |
| 5 | 車両 | `cd vehicle` → `download_submission.sh` |
| 6 | 車両 | `cd ..` → `make autoware-build` |
| 7 | 車両 | `make setup-vehicle` |
| 8 | 車両 | `make autoware-driver-zenoh` |
| 9 | 手元 | ターミナル② → `cd remote` → zenoh 接続 |
| 10 | 手元 | RViz 起動 |

ここには次の問題があった。

- **チェックがビルドの後にある。** `Makefile` の `autoware-driver-zenoh-rosbag` は
  「preflight → 起動 → runtime」の順に組まれているのに、実際の導線では
  `make setup-vehicle` がビルドの後（ステップ 7）に来ていた。
  CAN や GNSS/RTK の異常を、数分〜十数分かけた `autoware-build` の**後**に知ることになる。
- **しかもその位置では runtime チェックが必ず落ちる。** `make setup-vehicle` は
  `--phase all` 相当で runtime チェックを含むが、ステップ 7 の時点ではスタックが
  まだ起動していない（起動はステップ 8）。`vehicle/README.md` 自身が
  「停止中に叩くと runtime 系が一斉に fail します」と警告している状態を、
  導線がそのまま踏んでいた。preflight と runtime を別のステップに分ける動機は
  ここにもある。
- **順序を人間が覚えている。** ステップ間の依存はドキュメントとして存在するだけで、
  実行系のどこにも表現されていない。
- **`cd` の往復がある。** `download_submission.sh` は `vehicle/` にあり、`make` はリポジトリルートにある。
- **長時間処理の進捗が見えない。** `make autoware-build` の残り時間もパッケージ数も分からない。
- **失敗が流れて消える。** 端末をそのまま眺めていると、`setup_check.sh` の失敗行は
  後続の出力に押し出されて読めなくなる。

## 対象と非対象

対象は**車両 PC 上の操作だけ**である。

遠隔操作側（joy の中継・車両選択・緊急停止・遠隔 RViz）は
[aichallenge-racingkart-remote](https://github.com/AutomotiveAIChallenge/aichallenge-racingkart-remote)
が担当し、`racing_kart_manager` として実装・仕様化されている。本 spec はそこに触れない。
遠隔SD joy（`/racing_kart/sd/joy`）は driver に直接入り、緊急停止と driver のモード切替を担う。参加者 joy は driver には入らず、Autoware 側の手動コントローラ（`/control/manual_controller/joy`）に入る（[control-mode-selector.md](control-mode-selector.md)）。

| 領域 | 担当 |
|------|------|
| 車両 PC 上のチェック・サービス起動・停止 | **本 spec（この repo）** |
| joy 中継・車両選択・緊急停止・遠隔 RViz | `aichallenge-racingkart-remote` |
| joy 優先度解決・緊急停止のラッチ | `racing_kart_interface` |
| 全車両の状態監視 | Grafana（`aic-telemetry`） |

## 設計方針

1. **既存の実行系を再実装しない。** TUI は `make` と `setup_check.sh` を
   subprocess で呼ぶだけとする。チェック項目やビルド手順を TUI 側に複製しない。
2. **順序は提示するが強制しない。** ステップは実行順に並べ、前提が未達なら印で示すが、
   実行は妨げない。CAN ハードウェアの無い開発機では preflight が正当に落ちるし、
   それでも Autoware を上げたい場面がある。進めるかどうかの判断は
   オペレータの領分であり、ツールが禁じるべきではない。
   例外は**実行中の同一ステップ**のみで、これは二重起動に実害があるため禁じる。
3. **状態は保存せず検出する。** 実測できるステップの完了はファイルに書かず毎回測る
   （`docker compose ps`）。実測できないステップ（チェックの合否は
   終了コードにしか現れない）はプロセス内でそのセッションの結果を覚える。
   いずれの場合も状態ファイルは作らない。ビルド成果物や提出物の変更状態は監視しない。
4. **失敗は流さない。** 失敗行は log とは別の領域に retain し、log が流れても残す。
5. **tmux の中で動かす。** ssh 切断で作業が消えないこと、貼り直せることを前提とする。
6. **純ロジックを分離する。** ステップの前提判定と状態遷移を curses から切り離し、
   端末もプロセスもなしにテストできるようにする。
7. **役割でステップを出し分ける。** 右上の運営 TUI は preflight、driver / zenoh の起動後確認、
   各サービスの起動・停止を行う。左上の参加者 TUI は map / IMU バイアス適用と Autoware の
   起動・確認・停止を行う。運営は 9 ステップ、参加者は 4 ステップで、番号と実行履歴は独立する。

## ステップ定義

参加者（左上、`make vehicle-tui`、`--role participant`）

| # | 表示名 | 実行するもの | 前提（助言） | 完了の判定 |
|---|--------|--------------|--------------|------------|
| 1 | `Update the accel/brake maps and IMU bias` | `python3 vehicle/apply_calibration.py` | なし | 確認完了・終了コード 0（保持を選んだ場合も含む） |
| 2 | `autoware-vehicle` | `make autoware-vehicle` | 1 | `autoware` が compose 上で running（実測） |
| 3 | `check autoware` | `./setup_check.sh --phase autoware` | 2 | 終了コード 0（セッション記憶） |
| 4 | `autoware-vehicle down` | `docker compose down autoware` | なし | `autoware` が running でない（実測） |

運営（右上、`make vehicle-tui-staff`、`--role staff`）

| # | 表示名 | 実行するもの | 前提（助言） | 完了の判定 |
|---|--------|--------------|--------------|------------|
| 1 | `check preflight` | `./setup_check.sh --phase preflight` | なし | 終了コード 0（セッション記憶）。新規起動時に自動実行 |
| 2 | `driver` | `make driver` | 1 | `driver` が running（実測） |
| 3 | `zenoh` | `make zenoh` | 1 | `zenoh` が running（実測） |
| 4 | `check driver / zenoh` | `./setup_check.sh --phase driver` | 2・3 | 終了コード 0（セッション記憶） |
| 5 | `driver down` | `docker compose down driver` | なし | `driver` が running でない（実測） |
| 6 | `zenoh down` | `docker compose down zenoh` | なし | `zenoh` が running でない（実測） |
| 7 | `rosbag` | `make rosbag` | なし | `rosbag` が running（実測） |
| 8 | `rosbag down` | `docker compose down rosbag` | なし | `rosbag` が running でない（実測） |
| 9 | `down all` | `make down_all` | なし | ホスト上の running コンテナが 0（全プロジェクト、実測） |

運営が 1〜4 で車両側の準備・確認を済ませてから、参加者が 1〜3 で Autoware を起動・確認する。
終了時は参加者の 4 で Autoware を落とす。1 日の終わりに運営が 9（`down all`）で全部を落とす。
参加者の map / IMU 更新は別画面の preflight 実行履歴に依存しない。画面間の完了確認は運用で行う。
Autoware の入れ替えは参加者の 4 → 1 → 2 → 3。driver は運営の 5 → 2 → 4、zenoh は 6 → 3 → 4 と辿る。

`driver` / `zenoh` は常時 ON で、落とすのは異常時だけである。`zenoh` を落とすと遠隔からの
監視が切れ、`driver` を落とすと車両が動かなくなる。`rosbag` / `rosbag down` は大会中は押さない。
`down all` は専用の車両 PC 上にある全コンテナを強制削除するため、1 日の終わりに使う。
`make down` の対象は固定 project 1〜4 と実行ディレクトリの project に限られ、運営用の
`~/aichallenge-racingkart` から各 `~/team-xxxx` の compose project を網羅できないため、
ここでは `make down_all` を使う。
参加者の `autoware-vehicle down` は driver / zenoh / rosbag を触らない。
`rosbag` は両方の起動後チェックの必須サービスに含めない。
記録を残す走行枠では運営の 7 で始め、8 で閉じる。記録状態はサービス行で確認する。

### チェックの分担

| フェーズ | 内容 |
|----------|------|
| `preflight` | デバイス・ネットワーク・Zenoh 接続先への TCP 疎通・Docker 環境・既知問題・実行準備 |
| `driver` | CAN 通信、driver / zenoh 稼働、GNSS / RTK、生 IMU、車両 status、Joy、最終指令、`/vehicle/status/*` |
| `autoware` | ホスト全体のコンテナ（autoware / driver / zenoh の不足は失敗、追加・重複は警告）、`/control/command/control_cmd`・`/control/command/actuation_cmd` の受信、参加者の joy（`/control/manual_controller/joy`）と手動コントローラの指令（`/control/control_mode_selector/manual/control_cmd`）の受信、最後に自動側のアクセル指令値の確認（`/control/control_mode_selector/auto/control_cmd` の `acceleration > 0`） |

`/vehicle/status/*` は driver が発行するため driver 内で受信を検査し、Autoware 起動を要求しない。
参加者側は CAN・GNSS・driver のトピック検査を重複して実行しない。
アクセル指令確認は、自動側のコントローラが運転モードセレクタに出している `/control/control_mode_selector/auto/control_cmd` の
加速度で判定し、その値を表示する。ゼロ以下・値の欠落や不正・未受信は失敗になる。車両に届く指令は、
セレクタが手動モードの間は手動コントローラのものになるので、値の判定には使わない（[control-mode-selector.md](control-mode-selector.md)）。
参加者の joy の受信は、実車ではセレクタが手動モードで起動し、joy で自動に切り替えるまで走り出さないため、必須の確認とする。
通常のトピック確認と同じ待機秒数・試行回数を使う。確認対象は Autoware の指令値で、実ペダルや車両の加速ではない。
コンテナ確認では現在の Compose project の autoware / driver / zenoh が必要で、
監視用・rosbag・別 project・Compose 管理外のコンテナや重複起動は名前を表示して警告する。
警告だけなら成功扱いとし、コンテナの停止・削除は行わない。停止済みコンテナは対象外。
Zenoh の直接確認はコンテナ稼働までで、TCP 疎通は preflight にある。Joy 受信には送信側の起動も必要である。
互換用の `--phase runtime` は driver と autoware の両方を実行し、`--phase all` は preflight の各項目も実行する。

内部 ID は参加者が `calibration` / `up` / `check_autoware` / `autoware_down`、
運営が `preflight` / `driver` / `zenoh` / `check_driver` / `driver_down` / `zenoh_down` /
`rosbag` / `rosbag_down` / `teardown`。各画面の `requires` はその画面にあるステップだけを参照する。

### サービスの停止範囲

停止まわりを 1 つのステップに畳まない。落とす範囲と担当が違うためである。

| ステップ | 役割 | 落ちるもの | 使う場面 |
|----------|------|------------|----------|
| `autoware-vehicle down` | 参加者 | `autoware` のみ（`docker compose down autoware`） | Autoware だけ落とす。`driver` / `zenoh` / `rosbag` は繋いだまま。入れ替えは続けて `autoware-vehicle` |
| `driver down` / `zenoh down` / `rosbag down` | 運営 | それぞれ 1 サービスだけ（`docker compose down driver` / `zenoh` / `rosbag`） | 土台のうち入れ替えたいサービスだけ落とすとき |
| `down all` | 運営 | ホスト上の全 Docker コンテナ（compose project を問わず強制削除） | 1 日の終わり |

### 提出物の準備と片付け

提出物の展開・ビルド・ワークスペースの片付けは TUI の対象外とする。
`extract` / `build` / `cleanup` は参加者・運営どちらの画面にも表示しない。
CLI の `make submission-extract` / `make autoware-build` / `make workspace-clean` は引き続き利用できる。
提出物の展開と設定の適用手順は [車両別校正値](../../vehicle/calibration.md) を参照する。

### 実測とセッション記憶

`Update the accel/brake maps and IMU bias` は Autoware 停止中に、共通 accel/brake map と
車両別の保存済み IMU バイアスの適用をそれぞれ確認する。
正常な適用元には `Y: 推奨設定を適用する (Recommended)` と `[Y/n]` を表示し、
参加者の承認を確認して Enter / y で適用する。n・EOF は現在値を保持する。
IMU は現在値・保存値・差分を表示する。適用先はビルド済みの package share で、
コピー・symlink install のどちらも次の起動から反映する。再ビルドは不要。
Autoware が起動中、またはビルド済みワークスペースがない場合はエラーにする。
runtime では計測・上書き・承認確認を行わず、生 IMU を含むトピック受信を検査する。
詳細は [設定の適用手順](../../vehicle/calibration.md) を参照する。

各サービスの起動・停止と `down all` は Docker の状態から実測する。
`make down_all` は `sudo docker ps -aq` で得た全コンテナを `sudo docker rm -f` する。
車両 PC は専用ホストで他用途のコンテナを動かさないため、compose project や起動元の
リポジトリを問わず全コンテナを停止対象にする。完了判定もホスト全体の `docker ps -q` を数え、
0 なら済とする。`sudo` がパスワードを要求できるよう、TUI はこのステップに実端末を明け渡す。
実測を優先するため、別のシェルで `make down_all` された場合も次の観測で反映され、
TUI 内のキャッシュと実態が食い違うことがない。

`check preflight` / `Update the accel/brake maps and IMU bias` / `check driver / zenoh` / `check autoware` は各 TUI のセッションに結果を記憶する。
合否は終了コードにしか現れず、後からファイルシステムを見て再現できないためである。
サービスの起動・停止操作を開始したら、そのサービスの古い起動後チェック結果を消す。
操作が失敗しても古い OK は復元しない。driver / zenoh 操作は `check_driver`、
Autoware 操作は `check_autoware`、down all は両方が対象。rosbag 操作はこれらを消さない。
別ペインで停止された場合も、観測で対象サービスの停止を検出したら成功結果を未確認へ戻す。
参加者の `check autoware` も driver / zenoh の停止時には未確認へ戻す。
失敗結果は再実行まで保持する。観測間に停止・再起動が完了した場合の自動検出は行わない。

`autoware` の完了は `autoware` だけで判定する。`autoware-vehicle` が上げるのは
autoware だけで、`driver` / `zenoh` / `rosbag` は運営がそれぞれのステップで個別に上げた結果である。
4 サービス全部で判定すると、参加者が正しく起動できても運営側の都合で「未完了」に見える。
土台の欠けはサービス行（`stopped: driver zenoh rosbag` など）で分かる。

### TUI が呼ぶ起動ターゲットはチェックを内包しない

TUI の起動ステップは `autoware-vehicle`（参加者）と `driver` / `zenoh` / `rosbag`（運営、各 1
サービスずつ）で、どれもチェックを含まない。チェックは `check preflight` / `check driver / zenoh` / `check autoware` が独立に担う。

以下は CLI 用に残している `autoware-driver-zenoh-rosbag` の経緯である。
このターゲットは preflight と runtime の両方を内包していた。
TUI はチェックを役割別の独立したステップとして持つため、
両方を残すと 2 つとも二重に走る。

**runtime の内包は外した。** runtime フェーズは CAN の 3 秒サンプリング、
GNSS の 8 秒待ち、14 topic ぶんの `docker compose exec` + ROS 環境の source を含み、
健全でも 15〜40 秒、異常時はそれ以上かかる。TUI の設計順（起動 → 対象サービスのチェック）を
辿るだけで、状態が変わっていないのに 2 回走ることになる。

**preflight の内包は残した。** スタックが上がる直前にもう一度走るのは安全側に転ぶ。
重複コストは 30 秒程度である。

`CHECK=0` のような抑止フラグは一度実装して外した。`CHECK` は衝突しやすい名前で、
環境変数から継承されていると実車の安全チェックが黙って飛ぶ（実測で確認した）。
防御として `ifneq ($(origin CHECK),command line)` を足す必要が出た時点で、
形が違うという合図である。ターゲットを起動専用と合成用に分けるのが筋だが、
それは本 spec より前から存在する構造の問題であり、別途とする。

## 画面設計

```text
[A2] vehicle console [participant]           ↑↓ enter q
running: driver autoware zenoh
stopped: rosbag
1 OK Update the accel/brake maps and IMU bias        (Recommended)
2 OK autoware-vehicle
3 NG check autoware
4 -  autoware-vehicle down
-- failures ----------------------------------------------
❌ Control command: no message on /control/command/control_cmd within 4s x 2
-- log ---------------------------------------------------
$ ./setup_check.sh --phase autoware
📊 3 checks: 2 ok, 0 warn, 1 fail
   Autoware チェックに失敗あり。上の失敗項目を直して再実行してください。
[check_autoware] exit 1
```

```text
[A2] vehicle console [staff]                 ↑↓ enter q
running: driver zenoh
stopped: autoware rosbag
driver image: 2025-09-04  aic commit: bd9c626
1 OK check preflight
2 OK driver  (always on)
3 OK zenoh  (always on)
4 OK check driver / zenoh
5 -  driver down  (on faults only)
6 -  zenoh down  (on faults only)
7 -  rosbag  (not during the event)
8 OK rosbag down  (not during the event)
9 -  down all  (end of the day)
-- failures ----------------------------------------------
-- log ---------------------------------------------------
```

- ヘッダは 1 行で、左端に動かしている車両を `[A2]`、続けて役割を `[participant]` /
  `[staff]` と示し、右端にキー操作を置く。車両は環境変数 `VEHICLE_ID` →
  リポジトリ直下の `.env` の順に読み、取れなければ `[-]` と出す（空欄だと見落とす）。
  hostname からの引き当ては持たない。その対応表は `vehicle_ports.sh` にあり、
  ここへ写すと表が二重になる。
  その下の 2 行がサービス行（`running:` / `stopped:`）。参加者は 4 行、運営は 9 行の独立したステップ列を持つ。
- ステップは縦 1 列。印は 2 文字固定（`OK` / `NG` / `>>` 実行中 / `-` 未実行 / `?` 前提未達）。
- `Update the accel/brake maps and IMU bias` の行は、右端に `(Recommended)` を表示する。
  操作名と 1 文字以上の間隔を取れない幅では、注記を次行の右端に表示する。
  この注記は操作の実行を推奨する表示であり、適用元の検証・承認確認は実行後に行う。
  折り返した注記も同じ操作の行として選択表示し、↑↓ の選択単位はステップのままとする。
- 押してよい場面が題名から読み取れないステップは、行末に括弧書きで一言添える。
  `driver` / `zenoh` は `always on`（走行枠の間ずっと上げたまま）、`driver down` /
  `zenoh down` は `on faults only`（異常時だけ）、`rosbag` / `rosbag down` は
  `not during the event`（大会中は触らない）、`down all` は `end of the day`。
  行の幅計算は文字数なので注釈は ASCII で書き、注釈込みでも 47 桁に収まる長さにする。
- サービス行は `running: driver autoware` と `stopped: zenoh rosbag` の 2 行で、`driver` / `autoware` /
  `zenoh` / `rosbag` を `REQUIRED_SERVICES` の順に running / stopped へ振り分けて名前のまま出す。
- 運営の画面だけ、サービス行の下に version 行を 1 行置く
  （`driver image: 2025-09-04  aic commit: bd9c626`）。`driver image` は driver サービスが使う
  `ghcr.io/automotiveaichallenge/racing_kart_interface` イメージの作成日、`aic commit` はこのリポジトリの短縮 hash。
  由来が別リポジトリなので、ラベルはどちらが何か単体で判る形にする。起動時に 1 度だけ採り、
  取れなければ `unknown` と出す（黙って省くと古いイメージのまま走っていることに気付けない）。
  空側は `-`。画面に 1 箇所しか出さないので略さない（頭文字にすると凡例が要る）。
  どのサービスの状態も画面全体で 1 つの事実なので、ステップ行ごとに繰り返さない。
- **failures は log とは別領域**で、log が流れても内容を保つ。残り高さの 2/3 までを使う。
  ステップを実行し直すとクリアされ、常に「今の実行」の失敗を映す。
- 長い行は折り返す。切り詰めると長いパスやコンパイラ出力の末尾が読めなくなる。
- 運営のステップ 1（`check preflight`）は新規起動時に自動実行する。参加者の起動時は何も自動実行しない。
  既存の tmux セッションへの再接続では、プロセスが継続しているので自動実行し直さない。
- 最低端末サイズは参加者 47x12、運営 47x18（桁数は参加者・運営共通）。行数の内訳は
  ヘッダ 1 + サービス行 2 + ステップ数（4 / 9）+ version 行（運営のみ 1）
  + failures 見出し 1 + failures 1 + log 見出し 1 + log 1、に 1 行の余裕。
  参加者の余裕行は、狭い端末で推奨ラベルを折り返す場合に使う。桁数は画面中で
  いちばん幅を食う固定行、ヘッダの最長形 `[test] vehicle console [participant]` + 区切り 1
  + キー操作 10 = 47 桁に合わせたもの（version 行は 45 桁）。version 行は運営の画面にしか
  出ないが、役割で最低幅を変えると tmux を役割ごとに張り替える羽目になるので幅は共通にしている。
  下回る場合は起動時に警告して終了する。
  `min_lines()` は役割のステップ数から導くので、ステップを増減させても手で直す箇所は無い。

### 失敗行の判定

TUI は `❌` で始まる行を失敗として retain する。これは `setup_check.sh` の `FAIL`
マーカーに依存しており、あちらを変えると retain が黙って止まる。
`make` や `docker` の出力も、同じマーカーが載っていれば拾える。

### 対話が必要なステップ

参加者の `Update the accel/brake maps and IMU bias` は map と保存済み IMU バイアスの適用をそれぞれ聞く。
TUI は端末上で動くため、この対話をそのまま通せる。

該当ステップの実行中は curses を一時的に解除し（`curses.endwin()`）、
子プロセスに端末をそのまま渡す。終了後に画面を復帰させる。

## setup_check.sh の出力

- 要約は 1 行（`📊 N checks: X ok, Y warn, Z fail`）＋判定 1 行。従来は 7 行のブロックと
  `Critical issues found! Fix failures...` / `Recommended actions:` の 4 行を出していた。
- 完了文は対象フェーズを示す（例: `driver / zenoh チェック完了。`）。個別フェーズの成功を走行準備全体の完了とは表示しない。
- 判定行の行頭に `❌` / `⚠️` を置かない。TUI は行頭のマーカーで失敗行を拾うため、
  置くと判定行まで failures 領域に混ざる。
- 失敗の本文は、チェックの進行に合わせてその場で 1 回だけ出す。末尾に再掲はしない。
  「まとめて読みたい」は TUI の failures 領域が満たす。スクリプトを直接叩く人には
  判定 1 行が結論を与える。
- 終了コードは変えない。失敗ゼロなら 0（警告のみでも 0）、失敗ありなら 1。
  TUI の 3 つのチェックの合否判定がこれに依存している。
- ログファイルは `vehicle/logs/` 配下に置く。呼び出し元の作業ディレクトリに
  散らさないためである。

## 実装

| ファイル | 役割 |
|----------|------|
| `vehicle/tui_core.py` | ステップ定義・前提のメタデータ・状態導出。curses と subprocess と filesystem に依存しない |
| `vehicle/tui.py` | 環境の観測、コマンド実行とログのストリーミング、curses の描画とキー処理 |
| `vehicle/tests/tui_core_test.py` | `tui_core` の単体テスト |
| `vehicle/tests/tui_test.py` | `tui.py` の観測関数と表示ヘルパの単体テスト |

Python 3 標準ライブラリのみを使う（`curses` / `subprocess` / `threading` / `queue` /
`textwrap` / `dataclasses`）。車両 PC には `download_submission.py` が動く Python 3 が
既に必要なため、追加依存はない。

`Makefile` の `vehicle-tui`（参加者）/ `vehicle-tui-staff`（運営、`tui.py --role staff`）で起動する
（命名は [makefile-target-naming.md](makefile-target-naming.md) の `<service>-<command>[-<variant>]` に従う）。
参加者は `aic-vehicle-<起動ディレクトリ名>`、運営は `aic-vehicle-staff` という tmux セッションで
包むので、ssh が切れても作業が残り、同じディレクトリから再接続すれば同じセッションへ
アタッチする。参加者セッションをディレクトリごとに分けるのは、別の `~/team-xxxx` から
起動したときに前チームの TUI へ接続し、その提出物や Autoware を操作することを防ぐためである。
運営セッションも分け、参加者の画面が残っていても運営のステップを確実に表示する。

参加者の接続・起動は次の 3 手順で案内する。`team-xxxx` は使用するチームのディレクトリ名に置き換える。

```bash
./remote/connect_ssh.bash
# 接続後、車両側で:
cd ~/team-xxxx    # 使用するチームのディレクトリを指定
make vehicle-tui
```

監視用も同じチームディレクトリへ移動し、最後に `make autoware-bash` を実行する。
運営は driver（racing_kart_interface）・zenoh の設定を共通で使うため、
SSH 接続後に `~/aichallenge-racingkart` へ移動して起動する。

```bash
cd ~/aichallenge-racingkart
make vehicle-tui-staff
```

`remote/workspace.bash` の各 SSH ペインにも同じ手順を表示する。
遠隔側 GUI からワンクリックで端末を開く導線は
`aichallenge-racingkart-remote` 側の追加になるため、本 spec の対象外とする。

## エラーハンドリング

- **ステップの失敗**：終了コードを表示し、そのステップを失敗状態にする。
  失敗したステップは実行可能なまま残り、Enter で再実行できる。
  `setup_check.sh` の失敗項目は failures 領域にそのまま見せる（TUI 側で解釈しない）。
- **前提の崩れ**：アイドル中も 2 秒間隔で実測を取り直すため、外部で `make down_all` された
  場合や、コンソールを触っていないあいだにサービスが落ちた場合も自動的に反映される。
  ステップの実行中は取り直さない（`observe()` は `docker compose ps` を待つので
  描画スレッドを塞ぐし、ステップ終了時にはどうせ取り直す）。
- **docker が落ちている**：`docker compose ps` の失敗は空集合として扱い、例外にしない。
  デーモンが死んでいる機械でも画面が出て preflight が打てる必要がある。
  まさにその状況こそ preflight を走らせたい場面である。
- **ssh 切断**：tmux セッションが残る。同じチームディレクトリへ戻って
  `make vehicle-tui` を実行すると、`-A` によりそのチームのセッションへアタッチする。
  実行中のステップは継続している。別チームのディレクトリからは別セッションを作成する。
- **端末が狭い**：役割ごとの最低サイズ（参加者 47x12、運営 47x18）を下回る場合は起動時に警告して終了する。

## テスト方針

`python3 vehicle/tests/<name>_test.py` で走る（`unittest.main()` 経由。
サードパーティ製ランナーを使わない）。

| 観点 |
|------|
| ステップ数と実行順 |
| 運営は preflight と driver / zenoh の確認を含む 9 ステップ、参加者は Autoware 側の 4 ステップであること |
| 参加者のステップに運営用（土台の起動・停止・down all）が混ざらないこと。preflight は運営にだけ表示されること。未知の役割は拒否 |
| `autoware` / `autoware down` が autoware コンテナだけを対象にし、土台は `driver` / `zenoh` / `rosbag` とその down ステップが 1 サービスずつ上げ下げすること |
| `autoware down` の完了判定が `autoware` だけを見ること |
| `MIN_LINES` がステップ数 + failures 1 行 + log 1 行を下回らないこと |
| `autoware` の完了が autoware だけで決まり、`driver` / `zenoh` / `rosbag` の各 up ステップがそのサービスだけの running で、各 down ステップがそのサービスだけの停止で決まること |
| 実測ステップが古いセッション記録より実測を優先すること |
| 実行中のステップだけが実行不可であること |
| 前提未達でもステップが実行可能であること |
| 未達の前提を列挙できること |
| サービス行（running / stopped の 2 行）が `REQUIRED_SERVICES` の順で名前をそのまま出し、ヘッダにもステップ行にも出ないこと |
| 失敗行の判定（インデントあり・警告と成功の除外） |
| 折り返し（短い行の素通し・長い行の分割・空行の保持） |
| 最低端末サイズの境界 |
| 推奨ラベルの右寄せ・狭い端末での折り返し、ログ領域とキー選択の維持 |
| 自動 preflight が運営にだけ走ること、サービス操作・停止観測で関連チェックの古い成功が消えること |
| driver フェーズは Autoware なしで通り、autoware フェーズは車両側の検査を呼ばないこと |
| Autoware のトピック確認で参加者の joy と手動コントローラの指令の受信を検査し、最後に自動側の指令の加速度が正であることを検査して、ゼロ以下・不正値・未受信を失敗にすること |
| runtime / all の互換動作、失敗・警告の終了コード、フェーズ別の完了表示 |
| アイドル中の再観測の判定（実行中は取り直さない・間隔の境界） |

curses の描画、実車での疎通、`make` ターゲットの実行そのものは手動確認とする。

## スコープ外

- 遠隔操作側の実装（`aichallenge-racingkart-remote` が担当）
- `racing_kart_manager` および muxer（`racing_kart_interface` が担当）
- Grafana ダッシュボードおよび telemetry / v2x 側の実装
- `prestage` 連携（[prestaged-submissions.md](prestaged-submissions.md) の
  事前ビルドを「済」として扱う分岐）。`vehicle/prestage/` は別ブランチにあり、
  この TUI はまだ参照しない
- `prestage-stage` / `prestage-unstage` を運営のステップとして出すこと。prestage 連携と同時に入れる
- この repo の `remote/` の整理（`aichallenge-racingkart-remote` と重複しているが、
  同 repo が main にマージされた後に別途扱う）

## 既知の齟齬

`aichallenge-racingkart-remote` の README は `shared/` の同期元を本 repo と定めているが、
同 README は正本を `remote/zenoh-user.json5.template` と記載しており、
本 repo にあるのは `remote/zenoh-user.json5` でテンプレート版が存在しない。
同期 CI を作る際に解消が必要である。

`/v2x/vehicle_positions/markers` の許可が `vehicle/zenoh.json5` の `allow.publishers` と
`remote/zenoh-user.json5` の `allow.subscribers` のいずれにも無い。`v2x_marker_publisher`
（`aichallenge_system.launch.xml` が `domain_id != 0` のとき起動）が車両側で `MarkerArray` を
publish するが、この 1 行が無いとブリッジが中継せず遠隔側の RViz に他車が映らない。
本 spec の対象外で、別 PR で扱う。
