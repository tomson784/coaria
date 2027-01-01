# ROS 2 アダプタ（SIM ブリッジ）

[English](ros2.md) | 日本語

ROS 2 Jazzy（Docker）、rclpy 7.1.13。計測は WSL2 の上で行いました（[manual.ja.md](manual.ja.md) §2.1 の環境）。計測の値には、それぞれの条件を書いています。
全体の中での位置は [architecture.ja.md](architecture.ja.md) §11、追従制御の式は [algorithms.ja.md](algorithms.ja.md) §11.3。

> ブリッジは SIM 用の ROS domain でだけ起動します（§9）。
> 指令とメッセージの形は**暫定**です。連携先（実機側）と合意するまで固定しません。
>
> ブリッジの Genesis backend は、既定で剛体粒プール（soil は粘着あり）と中空バケットを使います。高さ場だけ（`--grains 0`）で測った値には、節ごとにそう書いています。

## 目次

<!-- toc:start -->
- [クイックスタート：標準のトピックで機械を動かす](#クイックスタート標準のトピックで機械を動かす)
- [1. 概要](#1-概要)
- [2. Docker で動かす](#2-docker-で動かす)
- [3. トピックとサービス](#3-トピックとサービス)
- [4. メッセージ](#4-メッセージ)
- [5. 時刻・epoch・期限](#5-時刻epoch期限)
- [6. モード](#6-モード)
- [7. ルールベースの制御（M4）](#7-ルールベースの制御m4)
- [8. 遅れの計測（`scripts/bench_ros2_bridge.py`）](#8-遅れの計測scriptsbench_ros2_bridgepy)
- [9. SIM と実機の domain の分離](#9-sim-と実機の-domain-の分離)
- [10. テスト](#10-テスト)
- [11. 未確認・未実装](#11-未確認未実装)
- [12. Genesis のホイールローダーを載せる](#12-genesis-のホイールローダーを載せる)
- [13. C++ の ROS の前段（実験的）](#13-c-の-ros-の前段実験的)
- [14. 機械の入出力のプロファイル（docs/machine_io.md）](#14-機械の入出力のプロファイルdocsmachine_iomd)
- [15. カメラとリセット](#15-カメラとリセット)
- [16. 関節レベルの指令と、受けた信号からの変換](#16-関節レベルの指令と受けた信号からの変換)
- [17. LiDAR と、cad_backhoe・cad_dozer・cad_truck のセンサー](#17-lidar-とcad_backhoecad_dozercad_truck-のセンサー)
- [18. 深度画像](#18-深度画像)
- [19. 標準のメッセージで動かすサンプル](#19-標準のメッセージで動かすサンプル)
- [20. 1 つのブリッジに複数の機械を載せる（場面のブリッジ）](#20-1-つのブリッジに複数の機械を載せる場面のブリッジ)
<!-- toc:end -->

---

## クイックスタート：標準のトピックで機械を動かす

```bash
scripts/ros2_docker.sh build-genesis            # 最初の 1 回：イメージ coaria:ros2-genesis を作る
scripts/ros2_simple_teleop.sh up cad_backhoe    # 端末 1：ブリッジと中継ノード（cad_wl、cad_backhoe20、cad_dozer、cad_truck も可）
scripts/ros2_simple_teleop.sh shell             # 端末 2：同じネットワークの ROS のシェル
ros2 topic pub -r 10 /backhoe/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}, angular: {z: 0.2}}"
ros2 topic pub -r 10 /backhoe/joint_cmd sensor_msgs/msg/JointState "{name: [swing_joint], velocity: [0.3]}"
ros2 topic echo /backhoe/joint_states
scripts/ros2_simple_teleop.sh down              # 止める
```

- 使うのは標準のメッセージ（`geometry_msgs/Twist`、`sensor_msgs/JointState`）だけです。小さなサンプルの中継ノードが、ブリッジの指令に変えます（§19）。
- `ros2 topic pub` を止めると、0.5 秒後に機械も止まります（走行は 0、関節はその場で保持）。
- 機種ごとのコマンド（トピック名、関節名）は [examples/ros2_simple_teleop/commands.sh](../examples/ros2_simple_teleop/commands.sh) にあります。
- 機械パッケージ（[extending/tutorial_own_machine.ja.md](extending/tutorial_own_machine.ja.md)）も動かせます: `COARIA_MACHINE_DIR=<フォルダ> scripts/ros2_simple_teleop.sh up <パッケージ名>`。
- トルクで動かす関節を持つ機械パッケージ（種類 `custom`、[extending/tutorial_own_machine.ja.md](extending/tutorial_own_machine.ja.md) §12）は、動力学的な型（既定）が要ります。運動学的な型はトルクの関節を受け付けません。
- 最初の起動では、シーンの構築とカーネルのコンパイルに数分かかります。
- 動かしながら Genesis のビューアの窓で様子を見るには: `scripts/ros2_simple_teleop.sh up --viewer cad_backhoe`（WSL2 では `--wsl-gpu` を足すと GPU の OpenGL）。ホストに表示の環境が要り、RTF が下がることがあります（§19.5）。

## 1. 概要

- ブリッジ（`coaria.adapters.ros2.bridge`）は、機械レベルの指令（`MachineCommand`）を受け、シミュレータを進め、状態（`MachineFeedback`）を返す ROS 2 ノードです。
- 中で動くのは、`MockMachineBackend`（物理エンジンなし、M2 の駆動モデル）か、Genesis のホイールローダー（`--backend genesis`、§12）か、Genesis の関節レベルの指令で動く建機（cad_backhoe・cad_backhoe20・cad_dozer・cad_truck。§16.6）です。機種の一覧はコードの `backend.py` の `GENESIS_MODELS` と `SITE_JOINT_MODELS` です。
  - Genesis は、ROS 2 と Genesis の両方が入ったイメージ `coaria:ros2-genesis` で動かします。
  - 機械パッケージ（`COARIA_MACHINE_PATH` か `--machine-file`）も `--model` に指定できます（[extending/tutorial_own_machine.ja.md](extending/tutorial_own_machine.ja.md)）。
- このブリッジに載るのは 1 台です。1 つの地形で何台も動かすときは、場面のブリッジ（§20）を使います。
- ROS 2 側のルールベースの制御（M4）は §7 にあります。目標値の追従制御は `coaria.control`（ROS なし）にあり、ROS のノードはそれを使います。
- Core（`coaria.core` など）は ROS に依存しません。ROS の部分は `src/coaria/adapters/ros2/` だけです。モジュールの一覧は [src/coaria/adapters/README.ja.md](../src/coaria/adapters/README.ja.md)にあります。
- ROS 2 の部分は Docker の中で動かします。ROS 2 のない Python の環境では、ROS を使うテストは飛ばされます。
- 外部の ROS 2 トピックの組で動かす別のブリッジ（外部トピックブリッジ、任意の拡張）とサンプルは [ext_topics_bridge.ja.md](ext_topics_bridge.ja.md) にあります。

## 2. Docker で動かす

```bash
scripts/ros2_docker.sh build    # イメージ coaria:ros2-jazzy を作る（coaria_msgs と C++ の前段 coaria_bridge_cpp をビルド）
scripts/ros2_docker.sh test     # コンテナの中で ROS 2 のテストを実行
scripts/ros2_docker.sh bench --seconds 30   # 遅れの計測（§8）
scripts/ros2_docker.sh shell    # ROS を読み込んだシェル
```

- ベース: `ros:jazzy-ros-base`（Ubuntu 24.04、Python 3.12）。版は Dockerfile で digest を使って固定しています。
- 追加したもの: `python3-pytest`、`ros-jazzy-rmw-cyclonedds-cpp`（2.2.4）。Core が使う NumPy はベースに入っています（1.26.4）。
- ビルドのコンテキストは `ros2/`（`coaria_msgs` と `coaria_bridge_cpp`）です。リポジトリは実行時に `/workspace` へマウントします。
- `assets/` は、コンテナの中では空の tmpfs で隠しています。機械モデルはイメージにもコンテナにも入りません。
- ネットワークはありません（`network_mode: none`）。DDS はコンテナの中のループバックだけで通信します。

ブリッジを手で起動する例（shell の中）:

```bash
python3 -m coaria.adapters.ros2.bridge --mode ros2_realtime
python3 -m coaria.adapters.ros2.bridge --mode ros2_lockstep
RMW_IMPLEMENTATION=rmw_cyclonedds_cpp python3 -m coaria.adapters.ros2.bridge
```

| オプション | 既定 | 意味 |
|---|---|---|
| `--machine` | `wheel_loader` | トピックの名前空間 |
| `--mode` | `ros2_realtime` | `ros2_realtime` / `ros2_lockstep` |
| `--backend` | `mock` | `mock` / `genesis`（§12） |
| `--tick-ns` | 10000000 | 物理の刻み（100 Hz） |
| `--rtf` | 1.0 | realtime のペース（シミュレーション時間 / 壁時計） |
| `--no-clock`、`--no-joint-states` | | `/clock`、`joint_states` を出さない |
| `--status-period` | 1.0 | `bridge_status` の周期（秒、単調増加の時計 steady。システムの時計の飛びで止まらない） |
| `--tick-profile` | | 計測だけ（opt-in）: バックエンドのタイマーの 1 刻みあたりの時間を `bridge_status` に足し、止めるときに `tick_profile` の行を出す。realtime では刻みごとの締め切りからの遅れと内訳も（§16.7.2）。`--frontend cpp` では拒否 |
| `--no-lockstep-prepare` | | lockstep: 応答の後に次の刻みの地形の分を先に回すのをやめる（既定は回す。Genesis だけ効く。§12.10） |
| `--config` | | シミュレータの設定ファイル（§12.1） |
| `--model`、`--motion`、`--resistance`、`--relaxation`、`--pile-soil`、`--swell`、`--firm-cohesion`、`--firm-angle`、`--ground-grip`、`--actuators`、`--material`、`--scenario`、`--truck`、`--device`、`--seed`、`--grains`、`--field`、`--no-scenery`、`--plant`、`--cell` | | Genesis だけ（§12、§15.1）。Mock は掘削の力を計算しないが、`wedge` を拒否する機械と運動モデルは Genesis のバックエンドと同じ |

## 3. トピックとサービス

名前空間は `/<machine>`（既定 `/wheel_loader`）です。

| 名前 | 型 | 向き | QoS |
|---|---|---|---|
| `/<machine>/command` | `coaria_msgs/msg/MachineCommand` | 受信 | realtime: reliable、keep last 10。lockstep: reliable、keep all |
| `/<machine>/feedback` | `coaria_msgs/msg/MachineFeedback` | 送信 | reliable、keep last 1、transient local（後から来た購読者も最新を受け取る） |
| `/<machine>/joint_states` | `sensor_msgs/msg/JointState` | 送信 | 既定（depth 10）。ホイールローダーは `articulation`、`boom`、`bucket` の角度。cad_backhoe・cad_backhoe20・cad_dozer・cad_truck は作業の関節（§17.4） |
| `/clock` | `rosgraph_msgs/msg/Clock` | 送信 | best effort、keep last 1。シミュレーション時間 |
| `/<machine>/step` | `coaria_msgs/srv/Step` | サービス | lockstep のときだけ |
| `/<machine>/bridge_status` | `diagnostic_msgs/msg/DiagnosticStatus` | 送信 | reliable、keep last 1、transient local。ブリッジの状態（§12） |
| `/<machine>/reset` | `coaria_msgs/srv/Reset` | サービス | 両方のモード。型は `ros2/coaria_msgs` の `Reset.srv`（§15.4） |
| `/<machine>/sensors/camera/<cam>/{image_raw,camera_info,frame_info}` | `sensor_msgs/Image`、`sensor_msgs/CameraInfo`、`coaria_io_msgs/SensorFrameInfo` | 送信 | `--cameras` のときだけ。realtime: best effort、keep last 1。lockstep: reliable、keep last 40（§15） |

- Ground Truth（積んだ量、車体の位置など）は、どのトピックにも出しません。

ブリッジのトピックとサービスを図にしました。

![SIM ブリッジのトピックとサービス。client から command と step が入り、Backend から feedback、joint_states、/clock、bridge_status が出る](images/ros2/bridge_topics.png)

*模式図。左から指令が入り、右へ状態が出ます。灰色の文字は QoS（RT = realtime、LS = lockstep）。step は lockstep のときだけです。`scripts/docs_figures/ros2.py bridge_graph` で作成（graphviz）。*

コンテナの中で Mock のブリッジ（lockstep）を起動し、ROS 2 のコマンドで見た例です。

![ros2 topic list、ros2 service list、ros2 topic echo --once /wheel_loader/feedback の出力](images/ros2/topic_list_echo.png)

*起動直後の feedback は epoch 1、時刻 0、command_state 0（NO_COMMAND）で、applied_inputs の 2 番目（ブレーキ）が 1 です。`coaria:ros2-jazzy`、Mock、1回の実行。`scripts/docs_figures/ros2.py capture` で取得し、`terminal` で画像にしました。配列は 1 行に畳み、パラメータのサービスは grep で除いています。*

## 4. メッセージ

定義は `ros2/coaria_msgs/`。中身は `coaria.core.machine` の型と同じです。変換は `coaria.adapters.ros2.mapping` にあります。

**MachineCommand**

| フィールド | 意味 |
|---|---|
| `header` | `header.stamp` は `stamp_ns` の写し（ROS のツール用）。受け手は使わない |
| `stamp_ns`、`clock_domain`、`epoch` | `Stamp(ns, domain, epoch)`。整数 ns で、丸めずに運ぶ |
| `sequence` | 単調に増えること |
| `valid_until_ns` | 有効期限（この時刻を含まない） |
| `schema_id` | `wheel_loader/0.1` など |
| `names`、`values` | 入力の名前と値。`names` が空なら、`values` はスキーマの順で全部。`names` があれば任意の順で、書かなかった入力は解放値 |

- 範囲外、非有限、知らない名前、名前の重複、長さの不一致、知らない `clock_domain` は拒否します（丸めません）。
- メッセージは機種ごとの固定のフィールドではなく、`schema_id` と名前・値の配列で運びます。機種を増やしてもメッセージは変わりません。値はスキーマで確かめます。ROS のツールでは読みにくくなります。固定のフィールドの形は、連携先（実機側）との合意で決めます。

**MachineFeedback**

| フィールド | 意味 |
|---|---|
| `stamp_ns`、`clock_domain`、`epoch` | 観測の時刻（SIM 時刻） |
| `schema_id`、`names`、`values` | 出力（スキーマの順） |
| `command_state` | 0 = NO_COMMAND、1 = ACTIVE、2 = EXPIRED（fallback を使用中） |
| `last_sequence` | 最後に受け付けた指令の sequence（なしは -1） |
| `applied_inputs` | 実際に効いている入力（指令か fallback） |
| `commands_received`、`commands_rejected` | ブリッジが受けた数、拒否した数 |
| `commands_overwritten` | realtime で、使われる前に新しい指令に置き換えられた数 |
| `last_reject_reason` | 最後に拒否した理由 |

**Step.srv**（lockstep）

| フィールド | 意味 |
|---|---|
| `ticks` | 進める物理の刻みの数（1 以上） |
| `with_command`、`command` | 進める前に適用する指令（トピックとの順序の競合がない） |
| `wait`、`wait_sequence`、`wait_timeout_s` | `wait_sequence` 以上の指令がトピックで届くまで待つ。0 以下の時間は 1 秒。時間切れなら進めずに失敗 |
| 応答 `success`、`message`、`feedback` | 進めた後の状態 |

## 5. 時刻・epoch・期限

- 指令の `stamp` は、受け取った `feedback` の `stamp_ns` と `epoch` を使います。`valid_until_ns` は、たとえば `stamp_ns + 100 ms`。
- ブリッジは、物理の刻みの始めに `validate_command`で確かめます。時刻領域・epoch の不一致、期限切れ、未来の時刻、sequence が増えていない指令は拒否します。
- 期限が切れると `fallback`（ブレーキ 1、前後進中立）を使い、`command_state` が EXPIRED になります（シミュレーションの約束事）。
- `/clock` はシミュレーション時間です。リセットで epoch が変わると 0 に戻ります。ROS 側で `use_sim_time` を使うときは、時刻が戻ることに注意してください。リセットのサービスは §15.4 にあります。

期限切れと epoch の動きを、Mock で確かめた図です。

![Mock で 50 Hz の指令を 2 秒で止めたときの車速、command_state、効いている入力。最後の指令から 100 ms で EXPIRED になり、ブレーキ 1 になる](images/ros2/expiry_epoch_mock.png)

*最後の指令（1.98 s）から 100 ms 後の刻みで EXPIRED になり、fallback（ブレーキ 1、アクセル 0）で止まります。リセットの後は、古い epoch の指令が拒否されます（図の下の文）。Mock、ROS なし、1回の実行。`scripts/docs_figures/ros2.py expiry` で作成。*

## 6. モード

**ros2_realtime**（既定）

- 物理のスレッドが、壁時計の周期で 1 刻みずつ進めます。ROS を待ちません。
- 指令: executor のスレッドが変換して、最新優先の1枠（`LatestSlot`）に置きます。物理は刻みの始めに取り出します。置き換えられた指令は `commands_overwritten` で数えます。
- 状態: 物理は最新の観測を別の1枠に置き、guard condition で executor を起こすだけです。publish は executor のスレッドでします。
- 遅れて 5 周期を超えたら、追いつこうとせず、周期をやり直します（バースト防止）。

![LatestSlot の動き。ほぼ 10 ms ごとに届く指令を、物理の刻みが最新の 1 つだけ取り出す。同じ刻みの間に 2 つ届くと古い方が置き換えられる](images/ros2/latest_slot.png)

*上の段が指令の到着、下の段が物理の刻み（10 ms）。同じ刻みの間に 2 つ届くと、古い方（赤の×）は使われず `commands_overwritten` が増えます。届かなかった刻み（-）は、前の指令のままです。到着の時刻は作った値で、`LatestSlot` は本物のクラスです。`scripts/docs_figures/ros2.py latest_slot` で作成。*

**ros2_lockstep**

- 物理は `step` サービスでだけ進みます。
- トピックの指令は、上限つきの FIFO（既定 1024）に入ります。満杯のときは**拒否して数えます**。古いものを黙って捨てません。
- `step` は、FIFO の指令を届いた順にすべて適用し、次に要求の中の指令を適用し、それから進めます。
- トピックとサービスの到着順は保証されないので、`wait` で待つか、`with_command` を使ってください。
- ブリッジのコールバックは、すべて 1 つのスレッド（single-threaded の executor）で動きます。`wait` の待ちはスレッドを止めません。`step` のコールバックはコルーチンで、future を待ちます。指令のコールバックか、時間切れのタイマー（steady clock）が future を終えます。待っている間も指令を受け取ります。
- feedback・`/clock`・`joint_states` の topic を、`step` の応答を送った**後**に publish します。順番は刻みの順のままです。次の `step` を取り出す前に出します。
  - そのため、応答を受け取った直後に `/feedback`（depth 1）や `/clock` を読むと、前の刻みの値のことがあります。最新の状態は応答の feedback を使ってください。

![上: 容量 8 の CommandFifo に指令がたまり、満杯のときは拒否され、step で全部適用される。下: step の処理の順番](images/ros2/fifo_lockstep.png)

*上: FIFO の中の指令の数。満杯のときの指令は赤の×で、拒否として数えます（古いものを捨てません）。紫の線が `step` で、下の数字はそのとき適用した数です。図では容量を 8 にしています（ブリッジの既定は 1024）。指令と `step` の時刻は作った値で、`CommandFifo` は本物のクラスです。下: `step` の順番（模式図）。`scripts/docs_figures/ros2.py fifo_lockstep` で作成。*

## 7. ルールベースの制御（M4）

[機械レベルの指令](interface_contract.ja.md#機械レベルの指令)の層の分け方を、ROS 2 の上で動かします。

```
planner（ルール）─ /<machine>/target ─→ tracker（目標値追従）─ /<machine>/command ─→ ブリッジ
      ↑                                     ↑                                          │
      └──────────────── /<machine>/feedback（MachineFeedback だけ）──────────────────────┘
```

![realtime では planner、tracker、ブリッジが topic でつながる。lockstep では tracker がルールを同じプロセスで回し、step サービスでブリッジを進める](images/ros2/m4_planner_tracker.png)

*模式図。左が realtime（3 つのプロセス、緑の線が feedback）、右が lockstep（tracker が `step` の要求に指令を載せ、応答で feedback を受け取る）。`scripts/docs_figures/ros2.py m4_graph` で作成（graphviz）。*

- **追従制御**: `coaria.control.TargetTracker`（ROS なし、Core と同じく純 Python）。
  - 入力は目標値の `Action`（目標車速、目標屈曲角、ブーム / バケットの目標角速度）と `MachineFeedback` だけです。Ground Truth は使いません。
  - 出力は `wheel_loader/0.1` の入力（アクセル、ブレーキ、前後進、ステアリング、ブーム / バケットのレバー）です。
  - 車速: 符号つきの PI。正ならアクセル、負ならブレーキ。前後進は目標の符号に合わせます。逆向きに動いている間は、中立でブレーキをかけてから切り替えます。目標がほぼ 0 なら、中立でブレーキをかけて止めます。
  - 屈曲: ステアリングは角速度の指令なので、角度の誤差から角速度を決めて（比例、上限あり）、レバーに直します。
  - ブーム / バケット: 公称の弁の特性（不感帯、漸増、全流量での角速度）の逆からレバーを決め、報告された角度の差分から測った角速度で、上限つきの積分補正をします。目標 0 ならレバーを離します。
  - エンジン: 油圧の流量はエンジン回転で決まるので、要る流量に合わせてアクセルを上げます（走行の要求との大きい方）。
  - 公称のパラメータは `WheelLoaderDriveParams`（暫定値）です。制御側の機械のモデルであり、Ground Truth ではありません。ゲインも暫定です（Mock で合わせました。Genesis の cad_wl では、下の ROS なしの試験、[algorithms.ja.md](algorithms.ja.md) §11.3 の行き過ぎの計測、[ext_topics_bridge.ja.md](ext_topics_bridge.ja.md) §11 の外部トピックの E2E で確かめました。各 1 回）。
  - 目標の期限が切れた、または目標がないとき: 車速 0 でブレーキ、屈曲と作業機はその場で保持します（シミュレーションの約束事）。
- **目標値のトピック** `/<machine>/target`: 型は `coaria_msgs/msg/MachineCommand` で、`schema_id` は `wheel_loader_target/0.1`（`coaria.control.TARGET_SCHEMA`）です。
  - 指令と同じ時刻・epoch・sequence・期限で運び、同じ規則で検証します。範囲（暫定で広め）の外は拒否します。
  - 汎用のメッセージを使うのは、指令をスキーマで増やすためです（§4）。専用のメッセージにするかは、連携先（実機側）との合意で決めます。
- **ノード**:

| ノード | 起動 | 役割 |
|---|---|---|
| tracker | `python3 -m coaria.adapters.ros2.tracker --source topic` | `target` と `feedback` を受け、20 ms（シミュレーション時間）ごとに `command` を出す |
| planner | `python3 -m coaria.adapters.ros2.planner --policy dig` | `feedback` から Observation を作り、ルール（`dig` = `WheelLoaderDigPolicy`、`raise_lower` = 接近→ブームを上げる→下げる→後退、`truck_loading` = トラックへの積込み（下の「トラックへの積込み」））を回して `target` を出す |
| tracker（lockstep） | `python3 -m coaria.adapters.ros2.tracker --source dig --drive lockstep` | ルールを同じプロセスで回し、`step` サービスに指令を載せてブリッジを進める |

- planner は、目標の期限を `stamp + 200 ms` 以上に延ばします（`--target-valid-ns`）。ルールは同じプロセスで使う前提で、期限を 1 周期にしているためです。
- tracker の realtime は、feedback の時刻で周期を判断します。壁時計のタイマーは使いません。
- lockstep は、同じプロセスのルールに限ります。トピックの目標を使うと、結果がメッセージの到着の時刻に左右されるためです。
- 例（コンテナの shell の中で、3つの端末か `&` で）:

```bash
python3 -m coaria.adapters.ros2.bridge --mode ros2_realtime &
python3 -m coaria.adapters.ros2.tracker --source topic &
python3 -m coaria.adapters.ros2.planner --policy dig    # phase が done になると終わる
```

- 確かめたこと（コンテナ、Mock の Backend）:
  - lockstep: ROS 経由の掘削サイクル（`dig`）の指令が、ROS なしの直接経路と**ビット単位で同じ**。phase の時刻も同じ。
  - realtime（`--rtf 2`）: planner → tracker → ブリッジで、掘削サイクルの全 phase（approach → crowd → curl → reverse → dump_raise → dump → done）を通る。拒否は 0。
  - 目標が途切れると、tracker は止めて保持する。sequence が増えない目標は拒否する。
- 追従制御を、ROS なしで Genesis の cad_wl（`control_mode="machine"`）に直接つなぐ試験もあります（Genesis がある環境だけ。`tests/test_target_tracking.py` の最後。目標 1.5 m/s に ±0.2 m/s、ブーム 0.2 rad/s を 2 秒で ±30%）。
- Genesis を載せたブリッジでの raise_lower と、山での掘削サイクル（lockstep）は §12 にあります。

### トラックへの積込み（サンプル）

```bash
python3 -m coaria.adapters.ros2.bridge --backend genesis --mode ros2_realtime \
    --scenario truck_loading --truck cad_truck --material crushed_stone   # --model を省くと cad_wl
python3 -m coaria.adapters.ros2.tracker --source topic --period-ns 50000000 &
python3 -m coaria.adapters.ros2.planner --policy truck_loading --period-ns 50000000 \
    --model cad_wl --truck cad_truck --passes 1          # phase が done になると終わる
# lockstep: tracker --source truck_loading --drive lockstep --period-ns 50000000 --model cad_wl ...
```

- 手順は `TruckLoadingPolicy`（掘削 → 後退して旋回 → トラックへ → ダンプ → 後退 → 次の回か駐機）。調整していないサンプル。
- トラックの位置などの配置は planner の設定（事前の現場の計画、`coaria.policies.truck_loading_site`）。シミュレータからは出さない。自分の位置は推測航法だけ。トラックは静止。
- ブリッジとノードの `--model`・`--truck` は同じにする（確かめない）。ノードの `--motion` は `dynamic` だけ（ブリッジのホイールローダーはいつも動力学的な型）。
- 確かめたこと（`tests/test_ros2_truck_loading_genesis.py`、cad_wl・cad_truck、crushed_stone、1 回）: lockstep の ROS 経由は、同じ機械のモードの直接のループと指令 618 個・phase・最後の状態までビット単位で同じ。done 30.85 s。**ただし荷台に 1.08 m³、横に 3.15 m³ こぼれる**（dump の時の向きが計画から約 32° ずれ、刃先が荷台の後端の手前）。この部分は `xfail(strict=True)`。realtime の 3 プロセス（4 回）も done 31.2〜31.3 s、RTF 約 1.0、拒否 0、荷台 1.37〜1.65 m³・横 2.66〜2.91 m³。action のモードの直接の経路（`scripts/run_truck_loading.py`）は荷台に積める。

## 8. 遅れの計測（`scripts/bench_ros2_bridge.py`）

- 指令を publish してから、その sequence を `last_sequence` に含む feedback を受け取るまでの時間を、クライアントの単調時計で測ります。p50 / p90 / p99 / 最大を CSV（`docs/bench/ros2_bridge_latency.csv`）に書きます。
- 組み合わせ: RMW（Fast DDS = B08、CycloneDDS = B09）。ブリッジの executor は single-threaded です（B05）。ブリッジとクライアントは別のプロセスです。
- 遅れには、次の物理の刻みまでの待ち（100 Hz なら最大 10 ms）が入ります。DDS の転送だけの時間ではありません。
- 指令の周期と物理の周期が同じ（100 Hz）ので、両者の位相で遅れが変わります。比べるときは、`--tick-ns 1000000` の計測もしてください。

**結果**

- 環境: WSL2 の Docker。ほかに重い処理は動かしていません。
- イメージ: `coaria:ros2-jazzy`。ベースは上記の digest。Fast DDS は Jazzy の既定、CycloneDDS は 2.2.4。
- Backend は Mock（物理エンジンなし）。ブリッジは realtime、RTF 1。指令は 100 Hz、有効期限 100 ms、30 秒。各条件 3 回。
- コマンド（`--out` は回ごとに分け、1 つの CSV にまとめる）:

```bash
scripts/ros2_docker.sh bench --seconds 30 --rate 100 --tick-ns 10000000 --out docs/bench/<file>.csv --note "rep N"
scripts/ros2_docker.sh bench --seconds 30 --rate 100 --tick-ns 1000000  --out docs/bench/<file>.csv --note "rep N"
```

- CSV: `docs/bench/ros2_bridge_latency.csv`（24 行。表は `bridge_executor` が `single` の 12 行。`note` が回の番号）。
- 表の値は、3 回の値をそのまま並べたもの（ms）。「受理」は 3000 件のうち、自分の sequence が feedback に出た数です。

| 物理の刻み | RMW | p50 | p99 | 最大 | 受理 / 3000 | 物理の遅れ（overrun） |
|---|---|---|---|---|---|---|
| 10 ms | Fast DDS（B05/B08） | 3.07 / 3.89 / 2.74 | 3.77 / 4.56 / 3.47 | 4.1 / 5.4 / 4.3 | 3000 ×3 | 0 ×3 |
| 10 ms | CycloneDDS（B05/B09） | 3.15 / 3.30 / 2.40 | 3.63 / 3.94 / 3.08 | 4.3 / 4.7 / 3.8 | 3000 ×3 | 0 ×3 |
| 1 ms | Fast DDS | 1.21 / 0.54 / 0.63 | 1.30 / 0.74 / 0.83 | 1.6 / 2.7 / 1.3 | 3000 ×3 | 2 / 3 / 2 |
| 1 ms | CycloneDDS | 0.88 / 0.94 / 0.59 | 1.01 / 1.13 / 0.75 | 2.7 / 2.3 / 2.7 | 3000 ×3 | 4 / 8 / 4 |

![指令から feedback までの往復の p50 と p99。左が Mock（刻み 10 ms と 1 ms）、右が Genesis の cad_wl](images/ros2/latency.png)

*縦軸は対数です。点は 1 回ずつ（各条件 3 回）。左は `docs/bench/ros2_bridge_latency.csv`（Mock）、右は `docs/bench/ros2_bridge_genesis_cad_wl.csv`（§12.5）。`scripts/docs_figures/ros2.py latency` で作成。*

読み方:

- 刻み 10 ms の遅れの大部分は、次の物理の刻みまでの待ちです。指令の周期と刻みが同じなので、位相で値が決まります。
- 刻み 1 ms にすると、p50 0.5〜1.2 ms、p99 0.7〜1.3 ms でした。これがブリッジ（rclpy、Mock）と DDS の往復の目安です。
- 1 ms の刻みでも、物理の遅れはわずか（30 秒で 2〜8 回）でした。Mock なので、Genesis を載せたときの値ではありません。
- 計測したのは、指令 → 受理の feedback の往復だけです。Genesis を載せた遅れと RTF（cad_backhoe・cad_dozer・cad_truck）は §16.7 にあります。

## 9. SIM と実機の domain の分離

ブリッジは、次をすべて満たさないと起動しません（終了コード 2）。

1. `ROS_DOMAIN_ID` が明示されている（未設定は拒否。ROS の既定の 0 にならない）。
2. その値が `COARIA_SIM_DOMAIN_IDS`（既定 `42`、`40-49` のような範囲も可）に含まれる。
3. その値が `COARIA_DENIED_DOMAIN_IDS`（既定 `0`）に含まれない。許可より拒否が優先。
4. `ROS_AUTOMATIC_DISCOVERY_RANGE` が `LOCALHOST`（未設定なら `LOCALHOST` にする）。
5. `ROS_STATIC_PEERS` が空。

![Docker のコンテナ（network_mode none）の中で、ブリッジと client がループバックだけで通信する。ホストの ROS と実機には経路がない](images/ros2/domain_isolation.png)

*模式図。コンテナの中だけで DDS が通じ、起動時に domain などを確かめます。`scripts/docs_figures/ros2.py domain` で作成（graphviz）。*

- コンテナは `network_mode: none` です。ループバックしかないので、DDS はコンテナの外に出ません。
- ホストのシェルで別の ROS（Humble など）を読み込んでいると、`ROS_DOMAIN_ID` や `PYTHONPATH` が入っています。ホストの venv の pytest が、Humble の `launch_testing` プラグインで失敗することがあります。そのときは `env -u PYTHONPATH python -m pytest` で実行してください。

## 10. テスト

| ファイル | 場所 | 内容 |
|---|---|---|
| `tests/test_ros2_config.py` | ホストとコンテナ | domain の確認、設定、最新優先の枠、FIFO、Backend の選択 |
| `tests/test_ros2_bridge.py` | コンテナ（ホストでは飛ばす） | メッセージの変換、ROS 経由の往復、期限切れと fallback、拒否、lockstep で指令を落とさないこと、FIFO 満杯の拒否、非 SIM domain の拒否 |
| `tests/test_ros2_tracking.py` | コンテナ（ホストでは飛ばす） | M4: lockstep の掘削サイクルが直接経路と同じ指令になること、realtime の planner → tracker で掘削サイクルが終わること、目標が途切れたときの保持、目標の sequence の拒否、非 SIM domain の拒否 |
| `tests/test_ros2_genesis.py` | `coaria:ros2-genesis`（ほかでは飛ばす） | Genesis の cad_wl を載せたブリッジ（§12） |
| `tests/test_ros2_cpp_frontend.py` | コンテナ（ホストでは飛ばす） | 実験的な C++ の前段と共有メモリ（§13） |
| `tests/test_ros2_scene_config.py` | ホストとコンテナ | 場面のブリッジのコマンドラインと設定（§20） |
| `tests/test_ros2_scene_bridge.py` | コンテナ（ホストでは飛ばす） | 場面のブリッジ（§20）: 機械ごとのトピック、場面を直接進めたときと同じ結果になること、何台かの指令を待つこと、拒否、リセット、故障 |
| `tests/test_ros2_scene_sensors.py` | `coaria_io_msgs` のあるコンテナ（ほかでは飛ばす） | 場面のブリッジのセンサー（§20.3）: 画像・点群・センサーの値を、場面を直接進めたときと比べる。realtime、リセット |
| `tests/test_ros2_scene_options.py` | `coaria_io_msgs` のあるコンテナ（ほかでは飛ばす） | 場面のブリッジのオプション（§20.3、§20.4）: 深度画像、圧縮した画像、センサーセットの状態、トピックの付け替え、変換器 |
| `tests/test_ros2_convert.py` | ホストとコンテナ | ROS なしの指令の変換（`sequence` の範囲）、共有メモリの枠の NUL の印（§13） |
| `tests/test_target_tracking.py` | ホストとコンテナ | 追従制御（Mock）: 車速・前後進の切り替え・停止、屈曲角、ブーム / バケットの角速度、期限切れの保持、掘削と raise_lower のサイクル、Core に依存を足さないこと。Genesis の cad_wl の試験は Genesis があるときだけ（コンテナでは飛ばす） |

- `scripts/ros2_docker.sh test` は、テストのファイルを渡さないとき（引数なし、または `-rs` などのオプションだけ）、`test_ros2_config.py` と `test_ros2_bridge.py` を足して実行します。M4 のテストは、ファイルを指定してください。

```bash
scripts/ros2_docker.sh test tests/test_ros2_config.py tests/test_ros2_bridge.py \
    tests/test_ros2_tracking.py tests/test_target_tracking.py
```

## 11. 未確認・未実装

- 通信性能（[DEVELOPMENT_ROADMAP.ja.md](../DEVELOPMENT_ROADMAP.ja.md) の B05〜B12）: B05、B08、B09 は Mock で測りました（§8）。B07（C++ / SHM）は実験的な `--frontend cpp` です（§13）。B10（Zenoh）、B11（RViz）、B12（MCAP）は測っていません。Genesis を載せた遅れ・RTF・Bridge による低下は §16.7（cad_backhoe・cad_dozer・cad_truck）と [rtf_matrix.ja.md](rtf_matrix.ja.md) §9 にあります。ホイールローダー（cad_wl）の値は §12.5、§12.6、§12.10.1、§15.7 にあります。
- Genesis を載せたブリッジの未確認のこと（GPU、岩の材料など）は §12 にあります。
- M4 の追従制御の、坂や積んだバケットでの確認。Genesis の山では、掘削サイクルが終わることと、トラックへの積込みの手順が done まで進むこと（荷台を外す。§7）を確かめました。
- 目標値の専用のメッセージ（今は汎用の `MachineCommand` に `wheel_loader_target/0.1` を載せています）。
- LiDAR は既定では地形（高さ場）だけを見る（`--lidar-objects` で粒・トラック・自分の機械も写る。§17）。RGB カメラは §15、深度は §18、IMU・GNSS・関節エンコーダ・車輪速は機械の入出力のプロファイルを使うときに出せます（§14）。
- プロセス再起動の識別子（`interface_contract.ja.md` の将来の IPC）。リセットのサービスは §15。
- コンテナの外（ホストの ROS、別のマシン）との通信。わざと閉じています。
- ネイティブの Linux での確認。WSL2 の Docker Desktop でだけ動かしました。
- メッセージの形（名前と値の配列か、固定のフィールドか）は、連携先（実機側）と合意していません。

## 12. Genesis のホイールローダーを載せる

### 12.1 動かし方

```bash
scripts/ros2_docker.sh build-genesis   # イメージ coaria:ros2-genesis を作る（数分）
scripts/ros2_docker.sh test-genesis    # ファイルを渡さないときは test_ros2_config.py と test_ros2_genesis.py
scripts/ros2_docker.sh bench-genesis --seconds 30 --rate 100 --out docs/bench/<file>.csv
scripts/ros2_docker.sh rtf-genesis --reps 3 --out docs/bench/<file>.csv   # RTF（§12.6）
scripts/ros2_docker.sh shell-genesis   # ROS を読み込んだシェル（Genesis の venv が PATH の先頭）
```

shell の中で、ブリッジを手で起動する例:

```bash
python3 -m coaria.adapters.ros2.bridge --backend genesis --mode ros2_lockstep --scenario pile
python3 -m coaria.adapters.ros2.bridge --backend genesis --model cad_wl --scenario flat
```

- 起動すると、まず Genesis のシーンを作ります（ビルドとカーネルのコンパイル）。準備ができるまで、ROS には何も出ません。準備ができると `ready after ... s` と表示し、最初の feedback と `bridge_status`（ready）を出します。
  - 初回はコンパイルでもっとかかります。キャッシュは名前つきのボリューム `coaria-ros2-genesis-cache` に残ります。
- クライアントは、feedback か `bridge_status` が届くのを待ってから指令を送ってください。

| オプション | 既定 | 意味 |
|---|---|---|
| `--backend genesis` | | Genesis のホイールローダー（`control_mode="machine"`。カメラ（§15）とビューア（§19.5）は opt-in） |
| `--model` | `cad_wl` | `cad_wl`、または機械パッケージ（`COARIA_MACHINE_PATH` か `--machine-file`、[extending/tutorial_own_machine.ja.md](extending/tutorial_own_machine.ja.md)）。手元の機械モデル（配布しないモデル）は opt-in（`COARIA_ALLOW_PRIVATE_MODELS=1` と手元の機械モデル。Docker では `scripts/ros2_machine_io.sh --private-models`、`scripts/ros2_docker.sh --private-models <*-genesis>`、`scripts/ros2_ext_topics.sh --private-models`）のときだけ。無ければ拒否します（[machine_io.ja.md](machine_io.ja.md) §11） |
| `--material` | `soil` | `soil`、`crushed_stone`、`coarse_rock`（岩はブリッジでは未確認） |
| `--scenario` | `pile` | `pile`（前に山）、`flat`（山を地形の外に置く）、`truck_loading`（トラックへの積込み、§7） |
| `--truck` | `cad_truck` | `--scenario truck_loading` だけ。静止したトラックか、ダンプの機械パッケージ |
| `--device` | `cpu` | `cpu`。`gpu` も選べますが、このイメージに CUDA の torch はありません（未確認） |
| `--seed` | 0 | Genesis の乱数の種 |
| `--motion` | `dynamic` | 運動モデル: `kinematic` か `dynamic`（16.6節）。ホイールローダーは `dynamic` だけです。`--motion kinematic` は拒否します（運動学的な型のホイールローダーは 4 値の `Action` だけを受けます） |
| `--resistance` | `auto` | 掘削抵抗のモデル: `auto`、`simple`、`wedge`。`auto` は、`wedge` の力が機械に加わる設定なら `wedge`、それ以外なら `simple`。`wedge` の力は、運動学的な型では記録するだけ。動力学的な型では `cad_wl`、`cad_backhoe`、`cad_backhoe20`、`cad_dozer` で使え、力を機械に加える。ここのホイールローダーは常に動力学的な型なので、力が機械に加わる。力の内訳は配信しない。`shm_host`（`--frontend cpp`）にも同じオプションがある |
| `--relaxation` | `isotropic` | 安息角より急な斜面の崩れ方: `isotropic`、`axis`（[algorithms.ja.md](algorithms.ja.md) §1.8）。`shm_host` にも同じオプションがある |
| `--pile-soil`、`--swell`、`--firm-cohesion`、`--firm-angle` | `loose`、材料の値 | `--pile-soil firm`: 山を、まだ掘られていない固い土にする（[manual.ja.md](manual.ja.md) 6.6節。材料は `soil`）。ほかの 3 つはその値。`shm_host` にも同じオプションがある |
| `--ground-grip` | `fixed` | `soil`: 車輪と履帯の摩擦を、その下の土で決める（[manual.ja.md](manual.ja.md) 6.8節。動力学的な型と、材料 `soil` か `crushed_stone`）。`shm_host` にも同じオプションがある |
| `--dig-area`、`--ground-soil` | なし、`firm` | 平らな地面のうち、バックホウが掘れる範囲と、その土（§16.6） |
| `--pit-entry`、`--dig-ramp`、`--track-support` | オフ、なし、`surface` | バックホウかブルドーザーが `--dig-area` の中へ下りる（§16.6） |
| `--actuators` | なし | 関節の指令への応答: `none`、`むだ時間,時定数`（s）、`.toml` ファイルのどれか（[manual.ja.md](manual.ja.md) 4.6節）。`cad_wl` では `--joint-converter` が要る。レバーの指令には応答を含む駆動モデルが別にあるので、一緒に指定すると起動を拒否する。`shm_host` にも同じ引数がある |
| `--field`、`--no-scenery` | `pit`、背景あり | 背景のフィールド（`pit`、`river`）。背景を描かない |
| `--plant` | `field` | ホイールローダーだけ: `field`（フィールドのプラント）か `cad`（`assets/models` のコンベヤ） |
| `--cell` | 0.1 | 地形の格子（m） |
| `--tick-ns` | 10000000 | Genesis では 10 ms だけ。ほかの値は拒否します（確かめていないため） |

- 拒否されたときは、終了コード 2 で止まります（domain の拒否と同じ）。
- `cad_wl`・cad_backhoe・cad_backhoe20・cad_dozer・cad_truck（§16.6）は `assets/models` が要ります。`ros2-genesis` のコンテナは、公開の `assets/models` だけを読み取り専用でマウントします。

#### 設定ファイルから起動する（`--config`）

ブリッジは `scripts/simulate.py` と同じファイル（`configs/sim/`。キーは [manual.ja.md](manual.ja.md) 4章）を読みます。

```bash
python3 -m coaria.adapters.ros2.bridge --backend genesis --config configs/sim/wheel_loader.toml
# ホイールローダー以外の機械は、関節の指令への変換が要る（§16）
python3 -m coaria.adapters.ros2.bridge --backend genesis --config configs/sim/backhoe.toml \
    --joint-converter sample_skid_drive
```

- 用意したファイルには `cameras` があります。ブリッジでカメラを使うには `coaria:ros2-mio` が要ります（§15.1）。`coaria:ros2-genesis` では `--cameras=` を付けて、カメラなしで起動します。
- 優先の順は、ブリッジの既定値 < ファイル < 打った引数です。`--backend genesis` がなければ Mock が動きます。Mock がファイルから使うのは、名前空間とカメラだけです。
- ファイルのキーは、次のようにブリッジのオプションになります。ほかのキーは、同じ意味のオプションになります（`field` → `--field`、`cell` → `--cell` など）。

| ファイル | ブリッジ |
|---|---|
| `model` | `--model` |
| `name` | `--machine`（トピックの名前空間）。先頭に数字は使えない |
| `layout = "truck_loading"` | `--scenario truck_loading`。指令を受けるのはホイールローダー。ダンプトラックは `--truck` |
| `resolution`、`quality` | `--camera-res`、`--render-quality` |
| `policy`、`seconds`、`demo`、`args` | 使わない。使わなかったものを 1 行で表示する |
| `dig_area`、`ground_soil` | `--dig-area`、`--ground-soil`。バックホウと、`pit_entry` を付けたブルドーザーだけ。ほかのモデルでは拒否する |
| `pit_entry`、`track_support`、`dig_ramp` | `--pit-entry`、`--track-support`、`--dig-ramp`。`pit_entry` には `dig_area` が、ほかの 2 つには `pit_entry` が必要 |
| `layout = "fleet"`、`particles` | 拒否する（終了コード 2） |

- 打った `--model` で変わるのはモデルだけです。名前空間は変わりません。
- ファイルの `material` と、ファイルと一緒に打った `--material` は、ホイールローダー以外の機械にも効きます。ファイルがなければ、これらの機械の材料は `crushed_stone` です。ただし、固い土（`--pile-soil firm` か、`--dig-area` の固い地面）か `--ground-grip soil` のときは `--material`（既定は `soil`）が効きます。
- ブリッジは、場面の設定を表示します。書かなかったキーのうち、スクリプトと既定値が違うものも 1 行ずつ表示します。
  - ホイールローダー以外の機械の `grains`: ブリッジでは 0、`run_site.py` では 60。
  - ホイールローダーの `plant`: ブリッジでは `field`、スクリプトでは `cad`。
  - `truck_loading` の `material`: ブリッジでは `soil`、`run_truck_loading.py` では `crushed_stone`。
- `--frontend cpp` では `--config` を使えません。
- `scripts/ros2_simple_teleop.sh up <model> --config <ファイル>`（§19）では、スクリプトが渡すモデルと名前空間がファイルより優先されます。このスクリプトは `coaria:ros2-genesis` を使うので、`cameras` のあるファイルには `--cameras=` を付けます。

### 12.2 イメージ `coaria:ros2-genesis`

- `docker/Dockerfile.ros2-genesis`。ベースは §2 と同じ `ros:jazzy-ros-base`（同じ固定）。
- apt で足したもの: `python3-venv`、`python3-dev`、`python3-pytest`（7.4.4）、`ros-jazzy-rmw-cyclonedds-cpp`（2.2.4。CycloneDDS 本体は `ros-jazzy-cyclonedds` 0.10.5）、Mesa の OpenGL のライブラリ（`docker/Dockerfile` と同じもの）。
  - 名前を書いたパッケージは、版を固定しています（イメージを作ったときの版）。リポジトリから古い版が消えると、黙って変わらずにビルドが失敗します。
  - それらの依存は固定していません（スナップショットのリポジトリは使っていません）。入ったパッケージの一覧は、イメージの `/opt/dpkg-list.txt` にあります。
- `/opt/venv`（`--system-site-packages`）: torch `2.11.0+cpu`、NumPy 2.5.5、genesis-world 1.5.0 など `pyproject.toml` の `[sim]`。推移的な依存も `docker/ros2-genesis-constraints.txt` で固定しています（pip のハッシュの確認はしていません）。
  - gs-madrona（Genesis の依存）が、pip の `nvidia-cuda-nvrtc-cu12` と `nvidia-nvjitlink-cu12`（12.8.93）を要求します。NVIDIA のライブラリはイメージに入れないので、入れた直後に消します。`libnv*`、`libcuda*` が残るとビルドが失敗します。
  - 消した後でも `gs.init(backend=gs.cpu)` と下のテストが通ることを確かめました。GPU はコンテナに渡しません。
- ビルドの最後に、ローカル専用の機械モデルのパス（`assets/local*`、`assets/` の下の `*.xacro`、`local_models.toml`）がイメージにないことを `find` で確かめます。
- `coaria_msgs` と ROS のメッセージは、apt と同じくシステムの NumPy 1.26 のヘッダーでビルドされたものを、NumPy 2.5.5 の venv から使います。生成された C のコードは NumPy の C-API の表を使わないためです。イメージのビルドの最後に、import と、メッセージを作ることを確かめます。
- ビルドのコンテキストは、`docker/Dockerfile.ros2-genesis.dockerignore` で `pyproject.toml`、制約のファイル、`ros2/coaria_msgs`、`ros2/coaria_bridge_cpp` だけにしています。
- compose（`docker/compose.ros2-genesis.yaml`）: `network_mode: none`、`ROS_DOMAIN_ID=42`、GPU なし。
  - `assets/` は空の tmpfs で隠し、公開の `assets/models` だけを読み取り専用でマウントします（`ros2-mio` と同じ）。
  - `outputs/` も空の tmpfs で隠します。ホストの `outputs/` には、手元の機械モデルから作った URDF や報告がありうるためです。Genesis が書く `outputs/urdf/` の URDF などは、コンテナの中だけに残り、終わると消えます。ベンチの CSV は `docs/bench/` に書きます。
  - `docker/compose.ros2.yaml`（Mock）も同じです。
  - `tests/test_ros2_config.py` の `test_container_hides_private_files` が、コンテナの中で `assets/` に `models` のほかが見えず、`assets/`・`outputs/` に手元の機械モデルの名前のファイルがないことを確かめます（ホストと `--private-models` のコンテナではスキップ。後者は `test_container_private_models_mount_is_read_only` が読み取り専用のマウントを確かめます）。
- イメージの中の版: Python 3.12.3、rclpy 7.1.13、NumPy 2.5.5（venv）/ 1.26.4（apt）、torch 2.11.0+cpu、genesis 1.5.0。中の版の一覧は `/opt/venv/pip-freeze.txt`（制約のファイルから NVIDIA の 2 つを除いたものと一致）と `/opt/dpkg-list.txt`。

### 12.3 ブリッジの状態と失敗

- `/<machine>/bridge_status`（`diagnostic_msgs/DiagnosticStatus`）を、起動時と `--status-period` ごと（既定 1 秒）と停止時に出します。周期のタイマーは単調増加の時計（steady）で回します。ブリッジのノードは `use_sim_time` を使わないので、ノードの既定の時計はシステムの時計で、それが後ろへ飛ぶ（WSL2 で見られる）と、その時計のタイマーはその分だけ遅れるためです。`lockstep` の待ちの時間切れのタイマーも steady、C++ のフロントエンドの状態・待ちのタイマーは `create_wall_timer`（steady）です。メッセージの stamp はシミュレーションの時刻です（steady を使うのは周期・時間切れのタイマーだけ）。
  - level: OK（ready / running）、WARN（その窓で realtime の遅れ = overrun があった）、ERROR（失敗）、STALE（stopped）。
  - values: `backend`、`mode`、`model`、`ticks`、`overruns`、`resyncs`、`window_rtf`（その窓のシミュレーション時間 / 壁時計）、`window_step_ms_mean` / `_max`、`step_ms_mean` / `_max`（`backend.step` の 1 刻みの壁時計の時間）、`connect_s`、`commands_received`、`commands_rejected`。
- 指令の適用での `ValueError` / `RuntimeError` は、拒否として数えます（`commands_rejected`、`last_reject_reason`）。
- それ以外の例外（物理のスレッド、`step` サービス、指令・feedback・状態のコールバック）と、feedback の値が有限でないこと（物理の発散）は、ブリッジの失敗です。
  - トレースバックをログに出し、`bridge_status` をすぐに ERROR にし、物理を止めます。以後の指令と `step` は拒否します。処理中の `step` の呼び出しには `success=False` を返します。
  - コールバックの例外は executor に投げません（rclpy は投げられた例外で spin を止めるため）。executor は回り続け、ERROR を出せます。executor が止まっていても、ERROR は直接 publish します。
  - `python3 -m coaria.adapters.ros2.bridge` は終了コード 1 で終わります。
- 停止では、executor を止めてから最後の状態（stopped、STALE）を出します。タイマーがその後に running を上書きすることはありません。
- 起動の途中（Backend の接続の後）で失敗したら、ROS の資源を片づけ、Backend を切断してから例外を上げます。
- `SimBridge(backend=...)` に Backend を直接渡したときも、Genesis の Backend（`cfg.model` を持つもの）には、公開のモデルと 10 ms の刻みだけを許します（`check_hosted_backend`）。
- `observe().machine` を返さない Backend（Genesis の action モードなど）は、ROS を始める前に拒否します。
- Ground Truth（積んだ量、車体の位置、地形）は出しません。デバッグ用のトピックもありません。

### 12.4 テスト（`tests/test_ros2_genesis.py`）

- Genesis のシーンは、モジュールで1回だけ作ります（cad_wl、平地）。ブリッジごとに接続し直します（epoch が変わり、地形を作り直す）。テストでは、接続の前に `cfg.pile_center` を変えて、平地と山を切り替えます。
- 内容:
  - lockstep: 往復と `bridge_status`（ready）、ブームのレバーでブームが上がり、離すと保持する、加速して 3 m/s を超え、ブレーキで止まる、期限切れで EXPIRED と fallback、拒否（sequence、epoch）を数える、要求の指令が拒否されたら進めない。
  - lockstep の raise_lower（tracker が `step` を呼ぶ）: 全 phase を通り、ブームが上がる。拒否 0。
  - lockstep の掘削（山）: ROS 経由の指令が、同じ Backend を直接回したときと**ビット単位で同じ**。phase の時刻も同じ（approach → crowd → curl → reverse → dump_raise → dump → done）。
  - realtime: 50 Hz の指令を 4 秒。feedback が届き、車が進み、ブームが上がる。物理のスレッドは生きている。`bridge_status` が OK か WARN。指令を送った区間の RTF（feedback の stamp の差 / 壁時計）が 0.9 より大きい。
  - opt-in なしで手元の機械モデルを指定した `--model` と、`--tick-ns 5000000` は終了コード 2。
- 失敗の扱いは、Mock で `tests/test_ros2_bridge.py` に入れました。
  - 物理のスレッドの例外で ERROR になり、黙って止まらない。lockstep の `step` が失敗を返す。feedback のない Backend の拒否。
  - ほかに: 指令の適用で想定外の例外（`TypeError`）が出ても `step` に答え、`stop()` の前に ERROR が出て、executor は回り続ける（要求の指令と topic の指令の 2 通り）。feedback が NaN なら失敗。`main` が失敗で終了コード 1。起動の途中の失敗で Backend を切断する。状態の最後が stopped（STALE）になる。

### 12.5 遅れの計測（Genesis、各条件 3 回）

- コマンド: `scripts/ros2_docker.sh bench-genesis --seconds 30 --rate 100 --reps 3 --out docs/bench/<file>.csv`
  - `--reps` は各条件の回数、`--append` は CSV に足す（既存の CSV と見出しの列が違うと拒否する。古い列の CSV を壊さないため）。
- 計測: `scripts/ros2_docker.sh bench-genesis --seconds 30 --rate 100 --reps 3 --out docs/bench/ros2_bridge_genesis_cad_wl.csv`。
- 条件: Genesis の cad_wl、平地、CPU、ブリッジの既定（`--grains` なし）、realtime、RTF 1、刻み 10 ms。指令は 100 Hz、有効期限 100 ms、30 秒、ブレーキをかけてその場に止める（`--inputs hold`、Genesis の既定）。ブリッジとクライアントは別のプロセス。順番は rep 1 の 4 条件 → rep 2 → rep 3（ほかの計測と重ねていない）。
- 環境: イメージ `coaria:ros2-genesis`、WSL2。表の値は 3 回をそのまま並べたもの（ms）。1 回のセッションで、目安です。

| RMW | p50 | p99 | max | 受理 / 3000 | overrun | resync | step 平均 |
|---|---|---|---|---|---|---|---|
| Fast DDS | 10.09 / 6.05 / 4.81 | 12.09 / 7.49 / 6.41 | 14.9 / 9.5 / 8.1 | 3000 ×3 | 0 ×3 | 0 ×3 | 3.14 / 2.63 / 2.65 |
| CycloneDDS | 3.66 / 5.99 / 11.62 | 5.03 / 7.49 / 13.12 | 7.0 / 12.3 / 14.8 | 3000 ×3 | 0 ×3 | 0 ×3 | 2.60 / 2.61 / 3.01 |

読み方:

- 物理が壁時計に追いついた（3090〜3123 刻みで overrun 0）。`backend.step` の平均は 2.6〜3.1 ms。
- p50 は 3.7〜11.6 ms で、回ごとに大きく変わった。指令の周期と刻みが同じ周期なので、両者の位相で決まると考えている（確かめていない）。3 回では Fast DDS と CycloneDDS の差は言えない。
- 仮の目標「指令の届くまでの P99 が 5 ms 以内」は満たさない（p99 は 5.0〜13.1 ms。次の刻みまでの最大 10 ms の待ちを含む）。
- 接続の時間（シーンの構築とコンパイル、キャッシュあり）は 8.6〜10.4 s。
- cad_backhoe・cad_dozer・cad_truck の遅れは §16.7 にあります。

### 12.6 RTF と Bridge による低下（Genesis）

`scripts/bench_ros2_genesis_rtf.py`（`scripts/ros2_docker.sh rtf-genesis [args]`）で測りました。

- 同じ Genesis の建機（`--model`、既定 cad_wl。平地、CPU、カメラなし、`control_mode="machine"`）を、同じ指令の列で動かします。
  - 指令の列（`lever_values`）: ブレーキをかけたまま、アクセル 0.5、ブームのレバー ±0.6（100 指令ごとに符号を変える）、バケットのレバー ±0.5（50 指令ごと）。
- 3 つの動かし方:
  - **direct**: ROS なし。同じコンテナの別のプロセスで `send_command` と `step` を呼びます。
  - **lockstep**: ブリッジを別のプロセスで起動（`--mode ros2_lockstep`）。クライアントが `step` サービスを、指令を要求に入れて、待たずに次々と呼びます（速度の制限なし）。
  - **realtime**: ブリッジを RTF 1 で起動（`--mode ros2_realtime`）。クライアントが同じ指令の列を topic で送ります。
- 1 回 3000 刻み（シミュレーション 30 秒）。指令 1 つあたり 2 刻み（50 Hz の指令、tracker の既定）と 1 刻み（100 Hz）。
- RTF は、進めたシミュレーション時間 / その壁時計の時間です。接続（ビルドとコンパイル）の時間は別に測り、RTF には入れていません。
  - lockstep の刻みの数は、最初と最後の feedback の stamp の差から数えます（拒否された要求は進まないため）。
  - realtime の RTF は、クライアントが受け取った feedback の stamp と受け取った時刻から求めます。overrun はブリッジの全体（起動の直後から停止まで）で数えます。
- 回ごとに新しいプロセスで Genesis を作り直します（カーネルのキャッシュは温まっています）。
- Bridge による低下は 1 − lockstep の RTF / direct の RTF。direct と lockstep は同じ時間帯の組で比べます（日によって direct の RTF が変わるため）。

**realtime（RTF 1 に合わせて進める）**（cad_wl、センサーなし、ブリッジの既定（`--grains` なし）、各条件 3 回。イメージ `coaria:ros2-genesis`。1 回のセッションで、目安）。コマンド（この順に 1 つずつ、ほかの計測と重ねていない）:

```bash
scripts/ros2_docker.sh rtf-genesis --modes realtime --reps 3 --ticks 3000 --ticks-per-command {2|1} \
    --rmw {rmw_fastrtps_cpp|rmw_cyclonedds_cpp} [--append] --out docs/bench/ros2_bridge_genesis_rtf_cad_wl.csv
```

| 指令 | RMW | RTF | overrun / ブリッジの刻み | `backend.step` 平均 / 最大（ms） |
|---|---|---|---|---|
| 50 Hz | Fast DDS | 1.000 ×3 | 0 / 0 / 0（3090 刻み） | 2.91 / 2.85 / 2.94、最大 7.1〜8.2 |
| 50 Hz | CycloneDDS | 1.000 ×3 | 0 / 0 / 0（3101〜3102 刻み） | 2.95 / 2.73 / 2.82、最大 6.7〜8.7 |
| 100 Hz | Fast DDS | 1.000 ×3 | 4 / 0 / 0（3090 刻み） | 3.09 / 2.64 / 2.94、最大 6.9〜12.6 |
| 100 Hz | CycloneDDS | 1.000 ×3 | 0 / 0 / 0（3102 刻み） | 2.83 / 2.71 / 2.66、最大 7.4〜9.8 |

- 12 回すべてで **realtime の RTF 1 を保った**（3090〜3102 刻みで overrun 0〜4、拒否 0）。`backend.step` の平均は 2.6〜3.1 ms で、10 ms の刻みに余裕がある。overrun 4 の回は最大 12.6 ms。
- 接続の時間（構築とコンパイル、キャッシュあり）は 8.7〜9.0 s。
- ホイールローダーの lockstep の低下は §12.10.1（C++ 前段と rclpy、高さ場だけ）と §15.7（センサーあり・なし）にあります。
- cad_backhoe・cad_dozer・cad_truck の値は §16.7、§16.7.2 にあります。
- ブリッジの今の値（低下、realtime、センサー、勧める設定）は [rtf_matrix.ja.md](rtf_matrix.ja.md) §9 に 1 か所にまとめています。

### 12.7 未確認

- GPU（`--device gpu`）と岩の材料（`coarse_rock`）をブリッジに載せること。
- 長時間の realtime（30 秒より長いもの）、ネイティブの Linux。
- Bridge の中の時間の内訳の、センサーを載せたとき（内訳はセンサーなしで測った）。
- 剛体粒プールありでは、同じバックエンドを `disconnect` して `connect` し直すと、最初の接続と同じ結果にならない（山の掘削で `curl` の始まりが 0.02 s 遅れる。`grain_pool=0` では一致する）。原因は調べていない。
- 固定長の配列を持つメッセージ（`sensor_msgs/Imu` など）を NumPy 2 の venv から送ること。
- apt の依存の固定（スナップショットのリポジトリ）、pip のハッシュの確認。

### 12.8 lockstep の executor

- executor は single-threaded の 1 種類だけです（realtime も同じ）。`wait` は `await` で待ち、feedback・`/clock`・`joint_states` の topic を応答の後に publish します（§6）。
- multi-threaded の executor を使わない理由: rclpy 7.1.13 では、実行中のコルーチンへ別のスレッドから予約した再開が捨てられることがあり、`step` が答えないまま止まりえます。publish が次の `step` と重なりうるので、「次の step の前に topic を出す」も保てません。

### 12.9 lockstep のクライアントの待ち方

- tracker の lockstep のクライアントは、`step` の応答を `spin_until_future_complete` で待ちます（executor のスレッドを持たない）。ベンチ（`scripts/bench_ros2_genesis_rtf.py`）の `--client-wait` の既定も `spin` です（`event` も選べる。CSV の `client` の列）。
- 未確認: tracker を通した lockstep の RTF（tracker 自身の計算が入る。RTF はベンチのクライアントで測っている）。

### 12.10 lockstep の先回り: 次の刻みの地形の分を往復の間に回す

- 仕組み:
  - `GenesisWheelLoaderBackend.prepare_next_tick()`: 次の刻みの地形の処理（バケットの位置、掘削と盛り、バケットへの外力）を先に済ませる。次の `step` は、指令を当ててから、その刻みの地形の処理を飛ばす。車輪の支えの箱と岩は、`step` の中で指令の後に動く。
  - lockstep のブリッジと C++ 前段の物理ホストは、`step` に答えた後に、これを呼ぶ。応答の送信と、クライアントが次の要求を作って送る間に、物理の側が地形の分を進める。
  - 既定で有効。`--no-lockstep-prepare`（`BridgeConfig.lockstep_prepare=False`）で止める。realtime では使わない。
  - どちらのホストも、コマンドラインから起動したとき（`freeze_gc=True`）だけ、Backend の接続の後に 1 回 GC を回してから `gc.freeze()` する（凍らせないと、3000 回の `step` の中で約 100 ms の世代 2 の GC が 1 回ある。direct にはない）。プロセス全体に効くので、ライブラリとしての利用では凍らせず、凍らせたブリッジは `stop()` で `gc.unfreeze()` する（ほかが先に凍らせていたときはそのまま）。
- 結果は同じか:
  - 指令と地形の処理は、別の状態を触る（指令: 駆動のモデル、アクチュエータの目標と力。関節の状態から読む。地形: 地形、バケットへの外力。バケットのリンクの位置から読む）。
  - 山を掘るサイクル（tracker と掘削の上位の制御、20 ms ごと）で、指令・feedback・地形の ground truth が、ビット単位で同じだった（`tests/test_genesis_machine.py::test_prepare_next_tick_gives_the_same_dig`）。ROS 経由（rclpy、C++ 前段）でも、直接経路と指令がビット単位で同じ（`tests/test_ros2_genesis.py`、`tests/test_ros2_cpp_frontend.py`、どちらも `prepares > 0` を確かめる）。
  - 車輪の支えの箱を指令の前に動かすと、同じ掘削で 210 回目の指令（4.2 s）から値が変わった。そのため、支えの箱は先に回さない。原因は調べていない（Genesis の `set_base_links_pos` の中の処理と考えている）。
  - 粒子のパッチ（granular）を使うときは確かめていないので、何もしない（`False` を返す）。
  - `prepare_next_tick` の後、次の `step` の前には、`ground_truth()` と地形がすでに次の刻みの地形の処理を含む。`observe()`（関節の状態）は変わらない。`reset()` で捨てる。
- CPU: `--spin-us 5000` では前段が step の間ずっと回る（設計の上で）ので、`--spin-us 0` を勧める。cad_wl では `--spin-us 0` に対する改善は 100 Hz で 2.0 ポイント、50 Hz で 0.4 ポイントだった（§12.10.1）。CPU の使用量は cad_wl では測っていない。
- なぜ rclpy では効かないか:
  - C++ 前段では、ROS の仕事は別のプロセスにある。物理ホストが地形の分を回している間に、前段とクライアントの往復が終わり、次の要求はもう届いている。ホストは待たない。
  - rclpy のブリッジでは、ROS の仕事（要求の取り出し、応答の送信、topic の publish、executor の Python）も同じスレッドにある。地形の分を往復に重ねると、今度はブリッジのスレッドが詰まる。
- `realtime` では prepare は使わない（テストで確かめた）。`--spin-us` の realtime への影響は測っていない（realtime では使わない設定）。

#### 12.10.1 計測（cad_wl、高さ場だけ）

- 比べ方: rep と指令の周期ごとに（周期の順も rep ごとに `shuf` で入れ替えた）、direct 2 回と 3 つのブリッジ（rclpy、C++ 前段の `--spin-us 0` と `--spin-us 5000`）を、毎回 `shuf` で決めた順に 1 つずつ流した。低下は同じ rep の direct 2 回の平均と比べる。「まとめ」は 3 回の平均（direct は 6 回）どうしで比べる。
- 条件: Genesis の cad_wl、平地、`--grains 0`（高さ場だけ）、センサーなし、Fast DDS、Python のクライアント（spin）、3000 刻み。1 回ごとに新しいコンテナ。イメージ `coaria:ros2-genesis`。1 回のセッションで、目安。
- コマンド（1 回分）: `docker compose -f docker/compose.ros2-genesis.yaml run --rm ros2-genesis python3 scripts/bench_ros2_genesis_rtf.py --reps 1 --ticks 3000 --rmw rmw_fastrtps_cpp --ticks-per-command {1|2} --modes {direct|lockstep} [--frontend cpp --spin-us {0|5000}] --grains 0 --append --out docs/bench/ros2_bridge_genesis_rtf_v5_cad_wl.csv --note v5-<種類>-tpc<1|2>-r<rep>-p<順番>`。
- CSV: [bench/ros2_bridge_genesis_rtf_v5_cad_wl.csv](bench/ros2_bridge_genesis_rtf_v5_cad_wl.csv)（30 行）。

| 指令 | ブリッジ | lockstep RTF（rep 1 / 2 / 3） | rep ごとの低下 | まとめ |
|---|---|---|---|---|
| 100 Hz | rclpy（既定） | 4.40 / 4.52 / 4.48 | 21.8 / 21.6 / 22.6% | 22.0% |
| 100 Hz | C++ 前段（`--spin-us 0`） | 5.24 / 5.19 / 5.28 | 6.9 / 10.0 / 8.8% | **8.6%** |
| 100 Hz | C++ 前段（`--spin-us 5000`） | 5.23 / 5.40 / 5.43 | 7.1 / 6.2 / 6.4% | 6.6% |
| 50 Hz | rclpy（既定） | 5.07 / 5.27 / 5.21 | 14.6 / 10.6 / 11.5% | 12.2% |
| 50 Hz | C++ 前段（`--spin-us 0`） | 5.62 / 5.67 / 5.62 | 5.2 / 3.8 / 4.5% | **4.5%** |
| 50 Hz | C++ 前段（`--spin-us 5000`） | 5.72 / 5.58 / 5.68 | 3.5 / 5.3 / 3.6% | 4.1% |

- direct: 100 Hz で 5.57〜5.80（平均 5.728）、50 Hz で 5.83〜5.97（平均 5.903）。拒否は 0。ブームとバケットの最後の角度は、すべての回で direct と同じ。
- C++ 前段（`--spin-us 0`）は、まとめで 100 Hz 8.6%、50 Hz 4.5%。100 Hz の 1 回は 10.0% で、10% の目標までの余裕は小さい。既定の rclpy は 22.0%、12.2% で満たさない。
- 前段の CPU の使用量は cad_wl では測っていない。

**確かめていないこと**: センサーあり、CycloneDDS、岩（`coarse_rock`）、粒子のパッチ、ネイティブの Linux、tracker を通した lockstep RTF、C++ 前段を既定にするか（C++ 前段では機械 I/O のプロファイルを使えない）。

## 13. C++ の ROS の前段（実験的）

- ROS の側を C++（rclcpp）の別のプロセスにし、物理の Python のプロセスと POSIX の共有メモリでつなぐ。物理のプロセスは rclpy を import しない。
- **既定は変えない**。`--frontend cpp` で選ぶ。プロセス、共有メモリとその寿命は §13.8。

### 13.1 動かし方

```bash
scripts/ros2_docker.sh build-genesis      # coaria_bridge_cpp もイメージの中でビルドする
scripts/ros2_docker.sh shell-genesis
python3 -m coaria.adapters.ros2.bridge --frontend cpp --mode ros2_lockstep \
    --backend genesis --model cad_wl --spin-us 5000
```

- トピック、サービス、メッセージ、QoS は rclpy のブリッジと同じ。tracker もベンチもそのまま使える。
- `--spin-us N`（lockstep だけ）: 2 つのプロセスが、眠る前に共有メモリを最大 N µs 見続ける。速くなるが、設計の上では lockstep の間 1〜2 コアを回し続ける（使用量は測っていない）。既定は 0（すぐ眠る）。
- 前段は、ホストが起こしたときだけ動く。単独では動かない。
- 置き場所: `ros2/coaria_bridge_cpp`（ament_cmake、`coaria_bridge_cpp` と計測用の `coaria_lockstep_client`）、`src/coaria/adapters/ros2/{shm,shm_host,convert}.py`。
- 調べるための時刻の記録: 環境変数 `COARIA_CPP_TRACE=<ファイル>` で、前段が step ごとの時刻（CLOCK_MONOTONIC）を書く。

### 13.2 テスト（`tests/test_ros2_cpp_frontend.py`）

- 共有メモリの形（C++ と Python の大きさと位置）、指令の枠の往復。
- SIM でない domain の拒否（ホストと前段の両方。前段は終了コード 2）。前段だけが拒んだときの報告。
- 止めたあと `/dev/shm` に何も残らない。名前はつないだ直後に消える。ホストがいなくなると前段も止まる。
- realtime: 往復、期限切れの代わりの入力、拒否の数と理由、枠に入らない指令の拒否、最新優先の置き換えの数（届いた数 = 取った数 + 置き換えた数）。
- lockstep（すぐ眠る / `--spin-us` の両方）: 指令を落とさない、後から来る指令を待つ、時間切れ、待ちの負荷（200 回）、列が満杯の拒否、拒否の数、期限切れ、物理の失敗（ERROR の状態、以後の `step` を断る）。
- CLI: `--frontend cpp` が rclpy のモジュールから exec し、SIGTERM で終了コード 0 で止まる。
- 壊れ方: 文字列の中の NUL と 2^63 以上の sequence の拒否（feedback は読めるまま）、lockstep で 2^63 以上の sequence はその `step` だけ失敗、最新の指令の枠が書きかけのままでも物理は進む、feedback が書きかけのままでも前段は止まれる（realtime / lockstep）、ホストを SIGKILL すると前段も止まる、前段を SIGKILL するとホストは失敗にする（realtime / lockstep）、計測用の C++ のクライアントも SIM でない domain を拒む。
- ROS なしのテスト（`tests/test_ros2_convert.py`、ホストでも動く）: `sequence` の範囲、枠の NUL の印。
- Genesis のイメージだけ: tracker と掘削の上位の制御で、指令が直接経路と**ビット単位で同じ**、段階も同じ時刻。

### 13.3 RTF と Bridge による低下

- ホイールローダー（cad_wl、高さ場だけ、Fast DDS、Python のクライアント）: `--spin-us 0` で 100 Hz 8.6%、50 Hz 4.5%。`--spin-us 5000` で 6.6%、4.1%。既定の rclpy は 22.0%、12.2%（§12.10.1）。
- C++ 前段が効きうるのは、物理ホストが次の刻みの地形の分（`prepare_next_tick`）を回している間に、別のプロセスの前段とクライアントが往復を済ませるためです（§12.10）。
- 運動学的な型の cad_backhoe・cad_dozer の値は §13.7 にあります。
- 未計測: CycloneDDS、C++ のクライアント（`--client-impl cpp`）のホイールローダー、realtime。

### 13.4 イメージ

- ビルドは、`ros2/coaria_bridge_cpp` を最後の層で colcon でビルドするだけ。ベースの ROS のパッケージ（rclcpp、`diagnostic_msgs`、`sensor_msgs`、`rosgraph_msgs`）だけを使う。NVIDIA のライブラリは入れない。手元の機械モデルはビルドの文脈に入らない（dockerignore）。

### 13.5 判断と残り

- **既定は rclpy（`--frontend python`）**。lockstep で速さが要るときは `--frontend cpp --spin-us 0` を推奨のオプションとして使う。既定を rclpy にしている理由: C++ 前段は機械の入出力のプロファイルに対応していない。realtime の遅れと取りこぼしを rclpy と比べていない。センサーのトピックや粒子のモードで試していない。100 Hz では余裕が小さい。
- 未確認: センサーを載せたとき、長時間の運転（300 s）、ネイティブの Linux、tracker を通した lockstep の RTF、realtime の Bridge による低下、x86-64 以外。

### 13.6 壊れ方への備え

- ホストの feedback の書き込み: 先にバイト列に詰めてから seqlock の番号を奇数にする（詰められない値で例外が出ても、番号が奇数のまま残らない）。
- `sequence` は 0〜2^63−1 だけ受ける（`convert.msg_to_command`。rclpy のブリッジも同じ）。
- seqlock を読む側を有限にした。ホスト（realtime の最新の指令）は 64 回でその刻みをあきらめる（`latest_busy`）。前段（feedback）は 50 ms であきらめる。物理は前段を待たない。どちらかが落ちても、もう一方は EOF に気づいて止まる。
- 前段は `PR_SET_PDEATHSIG` で、ホストが SIGKILL されても止まる（`--host-pid` で起動直後の親を確かめる）。
- 文字列の中の NUL: 前段が印をつけ、ホストが拒否する。
- 計測用の C++ のクライアントも、前段と同じ SIM の domain の確かめ（`sim_domain.hpp`）。
- tracker（lockstep）: 歩みのループが終わった後も、止めるまで executor を回す（feedback の購読が古くならない）。外から context が止められたときは静かに終わる。
- `bridge.main([...])` を関数で呼んだときは `exec` しない。
- Dockerfile: 手元の機械モデルと NVIDIA のライブラリがないことを、C++ の層の後（最後）に確かめる。`Dockerfile.ros2` も手元の機械モデルがないことを確かめる。

### 13.7 cad_backhoe・cad_dozer・cad_truck（関節の指令のスキーマ）

- `--frontend cpp` は `cad_backhoe`・`cad_backhoe20`・`cad_dozer`・`cad_truck`（`--motion kinematic|dynamic`）と、ホイールローダー以外の機械パッケージ（`--machine-file`）の `--joint-converter` を受ける。ホストは rclpy のブリッジと同じ `ConvertingBackend` を作る。ホイールローダーの `--joint-converter`（`identity`・`sample_wl_drive`）は、C++ 前段で rclpy と比べていないので拒否する（終了コード 2。`ShmHost` はバックエンドを作る前に拒否する）。
- 指令と feedback の長さはスキーマから取る（最大 16 チャンネル、名前は頭に書く）。これらの建機のスキーマは 6〜10 チャンネルで、枠の形は変えていない。
- `joint_states`: rclpy のブリッジと同じ規則。これらの建機は作業の関節（URDF の名前）の位置と速度。ホストがバックエンドの `joint_state_indices()`（`SiteJointBackend` が持つ。`joint_state(obs)` が読む feedback の値の位置）を共有メモリの頭に一度だけ書き、前段は毎回 feedback の値からそのまま詰める（Python を呼ばない）。`joint_state()` はあるが `joint_state_indices()` がないバックエンドは、始める前に拒否する。`joint_state` のない建機は出さない（rclpy と同じ）。
- 共有メモリの頭の版は 2。版 1 の頭の項目はそのままの位置にあり、その後ろに `joint_states` の表（数、名前、位置と速度の添え字）がある。feedback・指令・要求・返事の区画の位置と大きさは版 1 と同じ。ホストは、表が空でないとき（cad_backhoe・cad_dozer・cad_truck）は版 2、表が空のとき（ホイールローダー）は版 1 を書く（`shm.header_version`）。前段は、版 1 を表が 0 個のときだけ受ける。それ以外の版の違い（版 1 の前段に版 2 の頭、版 1 で表が空でない、未知の版）は、つながずに止まる（前段の終了コード 3、ホストは終了コード 1）。ホイールローダーは表が空（0 個）で、`Feedback.joints` から articulation・boom・bucket を出す。
- 拒否: カメラ・LiDAR・`--machine-io-profile`・`--tick-profile`、それに `--sensor-suite`は C++ 前段では終了コード 2。ホスト（`ShmHost`）もこれらを設定に持つときは拒否する。
- 計測用の C++ のクライアント: `--ns <名前空間> --site <w0>:<上限>,<w1>:<上限>` で `scripts/bench_site_signals.py` と同じ試験の信号を送る（名前は 4 つ）。1 回の step の wall 時間（`step_wall_ms_mean/p50/p99`、Python のクライアントと同じ定義）も出す。ベンチはこれらの建機で `--client-impl cpp` を受け付ける。C++ のクライアントには準備運転がないので、ベンチは `--client-impl cpp` と `--warmup-commands` 1 以上の組を拒否する（直接だけ準備運転をした `bridge_cost_ms_*` になり、現場の信号の位相もずれるため）。
- テスト（`tests/test_ros2_cpp_frontend.py`）: Genesis のない偽の cad_backhoe（関節のスキーマ、`sample_skid_drive` の変換器の後ろ）で、rclpy のブリッジと C++ 前段に同じ lockstep の要求（要求の中の指令、topic の指令と `wait_sequence`、古い sequence の拒否、期限切れ）を送り、応答の feedback（stamp・値・名前・状態・数）と `joint_states`（名前・位置・速度・stamp）が**すべて同じ**こと。realtime の `joint_states`、`--no-joint-states`、ホイールローダーの表が空のこと、拒否（添え字なし、カメラ、表が空でない版 1 と未知の版 3 の頭、前段の表の確かめ: 名前の終わりの NUL なし・範囲外の位置・負の速度の添え字・17 個）、ホイールローダーの頭が版 1 のこと、ホイールローダーの `--joint-converter` の拒否、CLI の `--sensor-suite` の拒否。Genesis のイメージでは、設定から作った Genesis の cad_backhoe（運動学的な型）で同じ比べ方（60 指令）。ROS なし（`tests/test_ros2_convert.py`）: 頭の形と表の詰め方、`joint_state_map` の規則。

**ブリッジの費用**（各 3 回、センサーなし、3000 刻み、2 刻み / 指令、準備運転なし）

- 環境: `coaria:ros2-mio` と WSL の GPU のオーバーレイ、物理は CPU、Fast DDS、平地、WSL2。`--spin-us 0`。rep ごとに機械と組を順に回し、各組は direct と lockstep を 1 回ずつ（1 回ごとに新しいコンテナ）。
- CSV: [bench/ros2_bridge_genesis_rtf_site_cpp.csv](bench/ros2_bridge_genesis_rtf_site_cpp.csv)（36 行、`note` は `laneC1-<機械>-<前段>-<クライアント>-r<rep>`）。
- コマンド（1 回分）: `docker compose -f docker/compose.ros2-mio.yaml -f docker/compose.ros2-mio.wsl.yaml run --rm -T -v <scratch>:/scr mio python3 scripts/bench_ros2_genesis_rtf.py --reps 1 --ticks 3000 --rmw rmw_fastrtps_cpp --model cad_backhoe|cad_dozer --motion kinematic --modes direct,lockstep --ticks-per-command 2 --append --out /scr/rtf_cpp_site.csv --note ... [--frontend cpp --spin-us 0 [--client-impl cpp]]`

| 機械（運動学的な型） | 前段 / クライアント | 直接 RTF | lockstep RTF | 低下（rep ごと） | ブリッジの費用 平均 / p99 の差（ms / step） |
|---|---|---|---|---|---|
| cad_backhoe | rclpy / Python | 18.8〜21.1 | 12.5〜13.8 | 34〜37% | 0.51〜0.59 / 0.64〜0.88 |
| cad_backhoe | C++ / Python | 19.2〜20.7 | 12.7〜13.5 | 33〜35% | 0.50〜0.53 / 0.63〜0.64 |
| cad_backhoe | C++ / C++ | 19.7〜20.4 | 14.9〜15.9 | **22〜24%** | **0.27〜0.33** / 0.28〜0.35 |
| cad_dozer | rclpy / Python | 30.1〜31.2 | 17.6〜18.0 | 41〜42% | 0.46〜0.48 / 0.59〜0.69 |
| cad_dozer | C++ / Python | 27.4〜30.1 | 14.6〜17.8 | 40〜47% | 0.46〜0.64 / 0.53〜1.47 |
| cad_dozer | C++ / C++ | 28.8〜30.6 | 19.8〜20.9 | **31〜33%** | **0.30〜0.34** / 0.31〜0.42 |

- **Python のクライアントでは、C++ 前段にしても費用はほとんど変わらなかった**（cad_backhoe 平均 0.54 → 0.51 ms、cad_dozer 0.47 → 0.52 ms。cad_dozer の C++ / Python の 2 回目は、直接も 27.4 と低く、lockstep の p99 も 1.47 ms と大きい。ほかの負荷と推定したが確かめていない。除くと 0.46〜0.47 ms）。ホイールローダーでは、物理ホストが次の刻みの地形の分（`prepare_next_tick`）を回している間に、別のプロセスの前段とクライアントが往復を済ませられる（§12.10）。これらの建機のバックエンド（`SiteJointBackend`）には `prepare_next_tick` がなく、往復に重ねる仕事がない。これが理由と推定したが、分けて測ってはいない。
- C++ の前段とクライアントの組では、費用は 0.27〜0.34 ms / step（Python の組の約 6 割）、低下は cad_backhoe 22〜24%、cad_dozer 31〜33%。**運動学的な型の cad_backhoe・cad_dozer では、どの組も目標の 10% 以下に届かない**（直接の 1 step が約 0.65〜1.0 ms と軽いため）。C++ のクライアントは別の条件（指令の名前が 4 つだけ、Python のクライアントの手間がない）。
- 拒否は 0。最後の関節の位置（cad_backhoe の swing / boom、cad_dozer の blade lift / tilt）は、全回で直接と同じ（小数 4 桁）。
- 未計測: 動力学的な型、cad_truck、`--spin-us 5000`、CycloneDDS、realtime（遅れ）、tracker を通した lockstep。

### 13.8 プロセス・共有メモリ・寿命

- 物理のホスト（`shm_host.py`。Python で、rclpy を import しない）が Backend を持ち、ROS の前段（`coaria_bridge_cpp`、rclcpp）を子プロセスとして起こす。`--frontend cpp` はブリッジのモジュールからホストへ exec する。
- 共有メモリは 1 つで、名前は `/dev/shm/coaria_bridge_<pid>_<乱数>`（権限 0600、`O_EXCL`）。中身は、頭（版・大きさ・位置・スキーマの名前）、feedback（ホストが書く。seqlock）、最新の指令（realtime。前段が書く。seqlock と書いた数）、要求と返事の 1 組（lockstep）。呼び鈴は AF_UNIX の `SOCK_SEQPACKET` の組を 2 つ使う。EOF は相手がいなくなったこと。
- 共有メモリはホストが作り、前段がつないだらすぐに名前を消す。その後は `/dev/shm` に何も残らない。前段がつなぐ前（最大 10 s）にホストが SIGKILL されたときは、`coaria_bridge_*` を手で消す（`ipc: private` のコンテナではコンテナが消す）。
- 前段は SIGINT を無視し、ホストの終わりの知らせ・EOF・`PR_SET_PDEATHSIG` で止まる。`ShmHost.start()` は、ホストが続く間生きているスレッドから呼ぶ。
- 指令の確かめは Python のまま（`convert.msg_to_command` と Backend の `send_command`）。前段は数えるだけで、自分で拒否するのは lockstep の列が満杯のときとブリッジが失敗した後だけ。`commands_received` は前段が数え、`commands_rejected` は両側の拒否の和、`last_reject_reason` は最後に数えた側の理由。`bridge_status` には `frontend=cpp` が入り、`window_step_ms_max` はない。
- 限界: seqlock は x86-64 の記憶の順序（TSO）を前提にする。前段の executor のスレッドは 1 つで、`step` の間は返事を待つ。その間に来た指令は DDS に溜まる（KEEP_ALL）。

## 14. 機械の入出力のプロファイル（docs/machine_io.md）

利用者向けの説明: [machine_io.ja.md](machine_io.ja.md)

ブリッジに `--machine-io-profile <id|yaml>` を付けると、`command` / `feedback` がプロファイルの RAW スキーマ（例: `wl_ecu_example/0.2` の弁のデューティ % とペダル %）になり、真の関節角の `joint_states` の代わりに、センサーセットのトピック（`<ns>/sensors/{gnss,imu,joint,wheel_speed}/<name>`）と `machine_io/info`・`machine_io/status`（lockstep では `machine_io/sensor_sync`）を出す。付けなければ §3 のとおり。

| 追加のオプション | 意味 |
|---|---|
| `--machine-io-profile` | プロファイルの ID（`configs/machine_io/profiles/`）か YAML のパス |
| `--sensor-suite` | センサーセット `<id>/<version>`（既定はプロファイルが指すもの）。プロファイルなしでは、cad_backhoe・cad_backhoe20・cad_dozer・cad_truck と `--joint-converter` の組でその機械のセット（例 `cad_backhoe_basic/0.1`） |
| `--publish-tf-static` | センサーの取付を `/tf_static` に出す |
| `--publish-eval-gt` | 評価用の真値を `/coaria_eval/<machine>/ground_truth/odom` に出す。環境変数 `COARIA_EVAL_GT=1` も要る（片方だけなら終了コード 2） |

- 物理のスレッドは、センサー値を有界の待ち行列（少なくとも 2000 件。センサーセットから、100 tick の step の 4 倍の件数）に入れるだけで、ROS を待たない。あふれたら古いものから捨てて数える（`machine_io/status` の `sensor_queue_overflow`。lockstep では ERROR）。lockstep では、その step のセンサー値を応答の後にフィードバックと同じ順の規則で出し、最後に `sensor_sync`（latched、深さ 1）を出す。
- プロファイルを使う lockstep では、1 回の step は 100 tick（1 秒）まで。超えると拒否する（`success=false`。分けて呼ぶ）。センサーのトピックの深さは 200。
- `--frontend cpp` とは同時に使えない（終了コード 2）。
- 新しいメッセージは `ros2/coaria_io_msgs`（`MachineIoInfo`、`SensorSync`）。イメージは `coaria:ros2-mio`（`docker/Dockerfile.ros2-mio`、`coaria:ros2-genesis` の上にこのパッケージだけを足す）。`coaria:ros2-jazzy` / `coaria:ros2-genesis` にはこのパッケージが無いので、プロファイルを使うブリッジはそこでは起動しない（プロファイルなしは動く）。
- 低レベル制御器（controller。意図 → RAW）のノード、サンプルノード、Docker のコマンド、手元の機械モデルの opt-in は docs/machine_io.md §7、§11。テストは `tests/test_ros2_machine_io_{bridge,nodes,genesis}.py`。

## 15. カメラとリセット

カメラは opt-in で、付けなければカメラのトピックも処理もありません（リセットのサービスだけは、`Reset` のあるイメージでは常に出ます）。

### 15.1 動かし方

```bash
scripts/ros2_machine_io.sh build                       # coaria:ros2-mio（Reset と SensorFrameInfo を含む overlay）
scripts/ros2_machine_io.sh --wsl-gpu shell             # WSL2: GPU（Mesa D3D12）で描く
python3 -m coaria.adapters.ros2.bridge --backend genesis --mode ros2_lockstep \
    --cameras ego --camera-res 640x360 --machine-io-profile cad_wl_canonical
```

| オプション | 既定 | 意味 |
|---|---|---|
| `--cameras` | なし | カンマ区切り。Genesis はプリセット名（`ego`、`side` など）、Mock は合成の画像（画素に tick と epoch を書く） |
| `--camera-res` | `640x360` | 幅x高さ |
| `--camera-hz` | 20 | 物理の周期（100 Hz）を割り切る値 |
| `--render-mode` | `auto` | `auto`（`async` は非推奨の別名。警告を出す）: 機械に合わせて選ぶ。ホイールローダーは描画のワーカー（別プロセス）で描く。cad_backhoe・cad_dozer・cad_truck は **realtime なら `split`、lockstep なら `deferred`**（画像・stamp は同じ）。`sync`: `step` の中で描く（lockstep だけ。realtime では拒否）。`deferred` / `split`: これらの建機だけ、そのモードに固定する（§16.7.3）。`deferred` は読み戻しを遅らせること（描いた画像を次のカメラの刻みで読み戻す）で、deferred shading（遅延シェーディング）ではない |
| `--renderer` | `rasterizer` | Genesis の描画方式。`rasterizer` か `raytracer`（オフライン用、見た目は `camera` だけ）。カメラでは `rasterizer` だけ |
| `--render-quality` | `fast` | Genesis の見た目。`fast`・`balanced`・`camera`。カメラでは `fast` か `balanced`。`camera`（どちらのレンダラーでも）はレンズの歪みと色収差をかけ、CameraInfo（歪みなしのピンホール）で表せないので拒否する（終了コード 2）。古い値 `photo` / `raytrace` は `camera` / `--renderer raytracer --render-quality camera` の非推奨の別名で、同じく拒否する |
| `--publish-tf-static` | なし | 機械に固定したカメラ（`ego`）の取付を `/tf_static` に出す（プロファイルがあれば、センサーの取付と 1 通にまとめる） |
| `--grains` | 材料の既定 | 剛体粒プールの粒数（soil は 60）。`0` = 高さ場だけ。`shm_host`（`--frontend cpp`）とベンチ（`scripts/bench_ros2_genesis_rtf.py --grains`）も同じ |

- IMU などの小さなセンサーは`--machine-io-profile cad_wl_canonical`（§14）。
- `--frontend cpp` と `--cameras` は同時に使えない（終了コード 2）。
- `coaria:ros2-mio` でだけ動く（`coaria_io_msgs` が要る）。WSL2 では `--wsl-gpu`（`docker/compose.ros2-mio.wsl.yaml`）を付けないと、コンテナの中の描画は llvmpipe（CPU）になる。

### 15.2 トピック

| 名前 | 型 | QoS |
|---|---|---|
| `/<m>/sensors/camera/<cam>/image_raw` | `sensor_msgs/Image`（rgb8、step = 3 × 幅） | realtime: best effort、keep last 1、volatile。lockstep: reliable、keep last 40（20 Hz で、100 tick の step の 2 倍） |
| `/<m>/sensors/camera/<cam>/image_raw/compressed`、`.../image_raw/zstd`、`.../image_raw/ffmpeg` | `CompressedImage` / `FFMPEGPacket`（`--camera-transport` を付けたときだけ、`image_raw` の代わりに 1 本。§15.8） | 同上 |
| `/<m>/sensors/camera/<cam>/camera_info` | `sensor_msgs/CameraInfo`（ピンホールの K、`plumb_bob` の 0、R = 単位、P = [K \| 0]） | 同上 |
| `/<m>/sensors/camera/<cam>/frame_info` | `coaria_io_msgs/SensorFrameInfo`（sensor、epoch、sequence、stamp_ns） | 同上 |
| `/<m>/sensors/sync` | `coaria_io_msgs/SensorSync` | lockstep でプロファイルなしのとき。プロファイルありは `machine_io/sensor_sync` にカメラの枚数も入る |
| `/<m>/sensors/lidar/<name>` | `sensor_msgs/PointCloud2`（x y z intensity、float32） | `--lidars` のとき（§17） |

- 3 つのカメラのトピックは同じ header: stamp = **取得時刻**（描いた状態の模擬時刻。publish の時刻ではない）、frame_id = `camera_<cam>_optical`（REP-103 の光学フレーム）。
- `frame_info.sequence` は epoch ごとに 0 から、ブリッジが受け取った順に数える。realtime で上書きされたフレームや通信で失ったフレームは番号が飛ぶ。飛ばないもの: 描画器が忙しくて飛ばしたカメラの刻み（フレームができない。`render_skipped`）と、バックエンドの有界の受け渡しであふれたフレーム（番号を付ける前。`camera_drain_dropped`、lockstep では ERROR）。
- K は `coaria.rendering.ego_camera.pinhole_K`（ego は取付の `vfov_deg`、ほかのプリセットは 55°）。歪みのない画像にだけ出す（fail closed、`coaria.rendering.quality.pinhole_refusal`）: `render_randomize` と、画素を動かすカメラモデル（`--render-quality camera` の k1・k2・倍率色収差）は拒否する。後者は plumb_bob とは向きが逆の写像で、拡大と色ごとのずれも入るので、厳密な plumb_bob の係数がない。`balanced` は周辺減光・ぼけ・雑音・露出だけで、画素は動かないので通る。
- Ground Truth は出さない。カメラの世界での姿勢も出さない。
- `--publish-tf-static`: `ego` の取付を `rear_body` → `camera_ego_optical` として出す（実機でも校正で得られる静的な外部パラメータ。cad_wl では x 1.78 m、z 約 3.4 m（後軸の下の地面から。後軸の中心からは 2.60 m）、12° 下向き）。`/tf_static` は transient local・深さ 1 なので、センサー一式の取付と 1 通にまとめる（2 通に分けると、後から来た購読者には最後の 1 通しか届かない）。`side`・`chase` などの世界に固定・追従するプリセットには出さない（その姿勢は Ground Truth になる）。その frame_id は解決できない。`rear_body` の地図での姿勢はシミュレータは出さない（自己位置推定が出す）。

### 15.3 物理のスレッドから出すまで

- バックエンドの `drain_frames()` が、受け入れたフレームを取得の順にすべて渡す（`observe()` は最新の 1 枚だけで、5 tick を超える step では途中を失う）。物理のスレッドは、そのフレームの参照を `CameraOut` に移すだけ。変換と publish は executor のスレッド。
- realtime: カメラごとの最新優先の枠。描画は非同期で `render_wait=False`（忙しければそのカメラの刻みを飛ばす）。
- lockstep: 有界の FIFO。step の応答の後に、その step の間に戻った画像、同期の印の順に出す。非同期の描画は `render_wait=True` で、カメラの刻みで前の画像を待つ。画像は 1 回の描画の分遅れて届くので、step の終わりの時刻の画像は、次のカメラの刻みまでに出る。カメラありの lockstep の step は 100 tick まで。
- エピソードの最後には次のカメラの刻みがないので、lockstep のリセットと停止では、描画中の画像をバックエンドの `flush_render()` で待ち、その epoch のまま出して、同じ時刻の同期の印をもう一度出す（`camera_tail_published` に数える）。realtime のリセットで捨てる描画中の画像は `camera_reset_dropped` に数える。
- 接続のとき（t = 0）の画像は、最初の step（realtime は最初の tick）と一緒に出す（起動の時点では、まだ購読者がいないため）。
- コピー（ゼロコピーではない）: 描画器の出力 → 共有メモリ（ワーカー）→ 新しい配列（物理のプロセス、`poll()`）→ `Image.data`（executor、1 回）→ rclpy のシリアライズ。同期の描画では、渡すフレームを 1 回コピーする（描画器が出力を使い回すかを確かめた範囲では使い回していなかった: `tests/test_genesis_camera_drain.py` の出力 `aliases ... False`）。

### 15.4 リセット

`/<m>/reset`（`coaria_msgs/srv/Reset`、`seed` → `success`、`message`、`epoch`、`feedback`）。

- realtime: コールバックが物理のスレッドに頼み、tick の境目で行うのを待つ（`await` なので、その間も executor は動く）。終わるまで待ってから答える。物理が失敗したときと、停止するときは、失敗と答える。指令の枠を捨てて（`commands_flushed`）、`backend.reset(seed)`、カメラの枠を空にし、締め切りを今にする。`stop()` は、step かリセットの途中のスレッド（realtime は物理、lockstep は executor）を最大 125 s 待ち、まだ動いていればバックエンドを切断しない。
- lockstep: `step` と同じ排他のコールバックグループ。前の step のトピックと描画中の画像（上）を出してから、物理のロックの中で、指令の FIFO（と見た sequence）を捨て、リセットし、新しい feedback、`/clock`（0）、リセットの画像（t = 0、sequence 0）、同期の印を出す。
- lockstep の指令のトピックは、今の epoch に結び付ける（リセットの間はどの epoch も受け付けない）。ほかの epoch の指令は届いたときに拒否し、その sequence は「見た」に入れない。リセットの後に executor が取った古い epoch の指令（sequence が大きい）が、新しい epoch の `wait_sequence = 0` の待ちを満たし、新しい指令なしで tick が進む、を防ぐ。
- その後、古い epoch の指令は拒否される。`/clock` は 0 に戻る（`use_sim_time` のノードには時刻が戻って見える）。
- `bridge_status` に `resets`、`commands_flushed`、`reset_service`（`Reset` のないイメージでは `False`）を出す。

### 15.5 テスト

| ファイル | 場所 | 内容 |
|---|---|---|
| `tests/test_ros2_sensor_buffers.py` | ホストとコンテナ | `CameraOut`（最新優先と上書きの数、lockstep の FIFO とあふれ、epoch ごとの sequence、リセット）、CameraInfo と PointCloud2 の形、オプションの拒否、Mock の合成カメラと `drain_frames`、`MachineIoBackend` を通すこと |
| `tests/test_ros2_sensors.py` | `coaria:ros2-mio`（Mock） | トピックの型と QoS、frame_id、K、stamp = 取得時刻、20 Hz、lockstep で 1・10・100 tick の step で失わないこと、100 tick を超える step の拒否、同期の印の枚数、プロファイルと一緒のとき、realtime、リセット（両方のモード: epoch + 1、FIFO と枠を捨てる、古い epoch の指令の拒否、`/clock` 0）、`cpp` の拒否、Ground Truth のトピックがないこと、Image と PointCloud2 の往復 |
| `tests/test_ros2_sensors_genesis.py` | `coaria:ros2-mio`（Genesis、`--wsl-gpu`） | lockstep の画像が、同じ時刻の直接経路の画像と画素まで同じ（160×96、10 枚中 10 枚）。描画のワーカーが動いたままのリセット（リセットの画像が最初の t = 0 の画像と同じ）。realtime の RTF > 0.9 とカメラの受信の周期 |
| `tests/test_genesis_camera_drain.py` | ホスト（Genesis） | 複数 tick の step でもすべてのフレームを順に渡すこと、所有権（同期でも別の配列）、同期と非同期で同じ画素、内部パラメータ |

### 15.6 計測の条件（cad_wl、各 3 回、剛体粒プールが既定）

- 何を比べたか（すべて同じイメージ `coaria:ros2-mio` + `docker/compose.ros2-mio.wsl.yaml`（描画は D3D12 の GPU、物理は CPU））:
  - **S3**: ego カメラ（640×360、20 Hz、`fast`、非同期のワーカー）+ `--machine-io-profile cad_wl_canonical`（IMU 100 Hz、屈折のエンコーダ 100 Hz、車輪速 50 Hz、GNSS 2 個 10 Hz）。剛体粒プールは既定（soil で 60 粒）。
  - **S0**: センサーなし。プールは既定（60 粒）。
  - **R0**: センサーなし、`--grains 0`（高さ場だけ。§12.10.1 と同じ地形の条件）。
  - プールの粒数は CSV の `rock_pool` の列。`--scenario flat`（土山を外へ動かしたもの）なので、掘削はなく、粒は駐車したまま。
- 条件: cad_wl、3000 tick、Fast DDS、rclpy の既定のブリッジ（`lockstep_prepare` あり）、Python のクライアント（spin）、指令 100 Hz（`--ticks-per-command 1`）と 50 Hz（2）、準備運転 20 指令（計時の外）。各 3 回。rep ごと・周期ごとのブロックの中で 7 つの実行（S3 の direct / lockstep / realtime、S0 と R0 の direct / lockstep）の順を `shuf` で決め、周期の順も rep ごとに `shuf` した。1 回ごとに新しいコンテナとプロセスで、ほかの計測と重ねていない。WSL2。1 回のセッションで、目安。
- direct: 同じバックエンドの設定（カメラありは `render_wait=True`）を同じプロセスで動かし、`drain_frames()` ですべての画像を受け取るだけ（ROS も変換もない）。lockstep / realtime のクライアントは、すべてのセンサーのトピックを購読して数える。
- CSV: [bench/ros2_bridge_genesis_rtf_sensors_cad_wl.csv](bench/ros2_bridge_genesis_rtf_sensors_cad_wl.csv)（42 行。`note` は `<条件>-<モード>-tpc<1|2>-r<rep>-p<ブロックの中の順番>`）。
- コマンド（1 回分）:

  ```
  docker compose -f docker/compose.ros2-mio.yaml -f docker/compose.ros2-mio.wsl.yaml run --rm \
    mio python3 scripts/bench_ros2_genesis_rtf.py --reps 1 --ticks 3000 \
    --rmw rmw_fastrtps_cpp --sensor-columns --append \
    --out docs/bench/ros2_bridge_genesis_rtf_sensors_cad_wl.csv --warmup-commands 20 \
    --ticks-per-command {1|2} --modes {direct|lockstep|realtime} --note <note> \
    [S3: --cameras ego --camera-res 640x360 --machine-io-profile cad_wl_canonical] [R0: --grains 0]
  ```

### 15.7 計測の結果（cad_wl、各 3 回）

rep ごと（低下 = 1 − lockstep / direct、同じ rep・同じ周期どうし。1 tick あたりの増え = (lockstep の壁時計 − direct の壁時計) / 3000）:

| 指令 | 条件 | rep | direct の RTF | lockstep の RTF | 低下 | 1 tick あたりの増え |
|---|---|---|---|---|---|---|
| 100 Hz | S3 カメラ + IMU など | 1 | 3.316 | 2.339 | 29.5% | 1.26 ms |
| 100 Hz | S3 カメラ + IMU など | 2 | 2.964 | 2.215 | 25.3% | 1.14 ms |
| 100 Hz | S3 カメラ + IMU など | 3 | 3.090 | 2.230 | 27.8% | 1.25 ms |
| 100 Hz | S0 センサーなし | 1 | 4.346 | 3.523 | 18.9% | 0.54 ms |
| 100 Hz | S0 センサーなし | 2 | 4.278 | 3.432 | 19.8% | 0.58 ms |
| 100 Hz | S0 センサーなし | 3 | 4.237 | 3.378 | 20.3% | 0.60 ms |
| 100 Hz | R0 センサーなし、`--grains 0` | 1 | 5.760 | 4.533 | 21.3% | 0.47 ms |
| 100 Hz | R0 センサーなし、`--grains 0` | 2 | 5.755 | 4.445 | 22.8% | 0.51 ms |
| 100 Hz | R0 センサーなし、`--grains 0` | 3 | 5.642 | 4.133 | 26.7% | 0.65 ms |
| 50 Hz | S3 カメラ + IMU など | 1 | 3.293 | 2.479 | 24.7% | 1.00 ms |
| 50 Hz | S3 カメラ + IMU など | 2 | 3.273 | 2.549 | 22.1% | 0.87 ms |
| 50 Hz | S3 カメラ + IMU など | 3 | 3.267 | 2.532 | 22.5% | 0.89 ms |
| 50 Hz | S0 センサーなし | 1 | 4.363 | 4.032 | 7.6% | 0.19 ms |
| 50 Hz | S0 センサーなし | 2 | 4.401 | 3.880 | 11.8% | 0.31 ms |
| 50 Hz | S0 センサーなし | 3 | 4.334 | 3.764 | 13.2% | 0.35 ms |
| 50 Hz | R0 センサーなし、`--grains 0` | 1 | 6.071 | 5.201 | 14.3% | 0.28 ms |
| 50 Hz | R0 センサーなし、`--grains 0` | 2 | 5.893 | 5.217 | 11.5% | 0.22 ms |
| 50 Hz | R0 センサーなし、`--grains 0` | 3 | 5.874 | 5.015 | 14.6% | 0.29 ms |

まとめ:

| 指令 | 条件 | direct の RTF 平均（最小〜最大） | lockstep の RTF 平均（最小〜最大） | 平均どうしの低下 | rep ごとの低下（最小〜最大） |
|---|---|---|---|---|---|
| 100 Hz | S3 カメラ + IMU など | 3.12（2.96〜3.32） | 2.26（2.21〜2.34） | **27.6%** | 25.3〜29.5% |
| 100 Hz | S0 センサーなし | 4.29（4.24〜4.35） | 3.44（3.38〜3.52） | **19.7%** | 18.9〜20.3% |
| 100 Hz | R0 センサーなし、`--grains 0` | 5.72（5.64〜5.76） | 4.37（4.13〜4.53） | **23.6%** | 21.3〜26.7% |
| 50 Hz | S3 カメラ + IMU など | 3.28（3.27〜3.29） | 2.52（2.48〜2.55） | **23.1%** | 22.1〜24.7% |
| 50 Hz | S0 センサーなし | 4.37（4.33〜4.40） | 3.89（3.76〜4.03） | **10.9%** | 7.6〜13.2% |
| 50 Hz | R0 センサーなし、`--grains 0` | 5.95（5.87〜6.07） | 5.14（5.01〜5.22） | **13.5%** | 11.5〜14.6% |

- **RTF ≥ 1（センサーと ROS を含む）は、この環境・この場面では満たした**: realtime（RTF 1 の歩調）は 6 回とも RTF 1.000 で、overrun は 5 回で 0、1 回（100 Hz）で 2（約 3390 tick 中）。歩調なしの lockstep は 2.21〜2.55。
- **Bridge による低下 ≤ 10% は満たしていない**: センサーあり（S3）で 27.6%（100 Hz）/ 23.1%（50 Hz）。センサーなしでは、プールありで 19.7% / 10.9%、高さ場だけ（R0）で 23.6% / 13.5%。
- 剛体粒プール（駐車した 60 粒）の分（RTF の平均から）: direct で 1 tick あたり +0.58 ms（100 Hz、R0 1.75 → S0 2.33 ms）/ +0.61 ms（50 Hz）。ブリッジの 1 tick あたりの増えは S0 と R0 でほぼ同じ（100 Hz で 0.54〜0.60 / 0.47〜0.65 ms）なので、低下の % は分母（direct）の違いで動く。
- センサー（カメラ + IMU など）の分: direct で 1 tick あたり +0.87 ms（100 Hz）/ +0.76 ms（50 Hz）（S0 → S3）。ブリッジの 1 tick あたりの増えは、100 Hz で S0 の 0.54〜0.60 ms から S3 の 1.14〜1.26 ms へ。カメラと IMU などの内訳は分けて測っていない。
- 終わりのブームとバケットの角度は、どの条件・どの rep でも direct と lockstep で同じ（小数 4 桁）。拒否は 0。lockstep の overrun は 0。

センサー（S3）の詳細（3 回の最小〜最大）:

| 項目 | lockstep 100 Hz | lockstep 50 Hz | realtime 100 Hz | realtime 50 Hz |
|---|---|---|---|---|
| 受信した画像（計時の間） | 600 / 600（3 回とも） | 600 / 600 | 662〜664 | 661〜666 |
| 画像の受信の周期（壁時計） | 44.3〜46.8 Hz（歩調なし。模擬時間では 20 Hz） | 49.5〜50.9 Hz | 19.91〜19.94 Hz | 19.87〜20.01 Hz |
| 取りこぼし | 0（IMU も 3001 / 3001） | 0（IMU 3002） | `frame_info` 665〜666 通に対して画像 2〜3 枚（best effort） | 0〜4 枚 |
| publish した画像（ブリッジの一生） | 605（接続・準備運転・最後の 1 枚を含む） | 609 | 676〜678 | 677 |
| エピソードの最後の画像（`camera_tail_published`） | 1 | 1 | 0（realtime は待たない） | 0 |
| あふれ / 上書き / 描画器の飛ばし | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0〜1 | 0 / 0 / 0 |
| 描画した / 届いた | 605 / 605 | 609 / 609 | 677〜678 / 676〜678 | 678 / 677 |
| 取得から publish まで p50 | 17.3〜17.9 ms | 16.5〜18.8 ms | 30.83〜30.87 ms | 30.86〜30.88 ms |
| 取得から publish まで p99 | 21.9〜24.7 ms | 24.1〜28.8 ms | 32.1〜40.6 ms | 32.0〜32.3 ms |
| ndarray → `Image.data` | 0.102〜0.108 ms | 0.102〜0.107 ms | 0.094〜0.100 ms | 0.097〜0.113 ms |
| `publish()` | 0.20〜0.21 ms | 0.20〜0.21 ms | 0.18〜0.19 ms | 0.19 ms |
| ワーカーの `cam.render`（GPU → CPU の読み戻しを含む）平均 / p99 | 10.2〜12.7 / 14.9〜21.1 ms | 8.8〜12.7 / 14.2〜21.0 ms | 18.5〜19.2 / 22.1〜28.6 ms | 19.0〜19.4 / 22.4〜23.9 ms |
| ワーカーの共有メモリへの書き込み | 0.038〜0.040 ms | 0.037〜0.040 ms | 0.037 ms | 0.037〜0.039 ms |
| 物理のプロセスの `poll()` のコピー | 0.052〜0.057 ms | 0.050〜0.052 ms | 0.048〜0.054 ms | 0.047〜0.052 ms |
| CPU（コア）: ブリッジ / ワーカー / クライアント | 1.04〜1.06 / 0.29 / 0.28 | 1.02〜1.06 / 0.30〜0.31 / 0.21〜0.23 | 0.46〜0.49 / 0.12〜0.13 / 0.09〜0.10 | 0.44〜0.47 / 0.12〜0.13 / 0.09〜0.10 |

- direct（S3）: 描画 605 / 609 回、届いた 604 / 608（ベンチの direct は最後に描画中の画像を待たない。ブリッジの取りこぼしではない）、`cam.render` 平均 6.0〜6.7 ms、CPU 1.03〜1.04 コア / ワーカー 0.35〜0.36 コア。
- CPU は `/proc` の utime + stime を計時の間だけ取り、壁時計で割った。GPU の使用率は取っていない。
- GPU → CPU の読み戻し（`glReadPixels`）は `cam.render` に含まれ、分けていない。その後のコピーは CPU だけ（共有メモリ → 新しい配列 → `Image.data` → rclpy のシリアライズ）。ゼロコピーではない。
- realtime の取得から publish までが約 30.9 ms なのは、画像を待たず、描き終わった後の最初の tick（10 ms 刻み）の `poll()` で受け取るため。描画のワーカーの `cam.render` は realtime で 18.5〜19.4 ms、lockstep で 8.8〜12.7 ms だった（差の原因は確かめていない）。lockstep はカメラの刻みで前の画像を待つ。
- realtime で数枚の画像を失った: 同じ時刻の小さな `frame_info` は届いたので、best effort の DDS が大きいメッセージ（691 kB）を落としたと考えている（Fast DDS の設定は既定のまま。確かめていない）。上書きは 0。

**未確認**: CycloneDDS。ネイティブの Linux。GPU の使用率。realtime の画像の取りこぼしの原因（Fast DDS の設定）。2 台のカメラ。`sync` の描画。土山のある場面（粒が動く）でのセンサーありの計測。カメラと IMU などの増えの内訳。リセットの所要時間。C++ の前段のカメラ（未実装）。

### 15.8 画像の圧縮（opt-in）

既定は `raw`（`sensor_msgs/Image` rgb8）。圧縮すると、image_transport の標準のトピック名で **1 本だけ** 出す（`image_raw` は出さない）。

#### 15.8.1 動かし方

```bash
# イメージ coaria:ros2-camcomp（= coaria:ros2-mio + image_transport の plugin と FFMPEGPacket、apt の版を固定）
docker compose -f docker/compose.ros2-mio.yaml -f docker/compose.ros2-camcomp.yaml build mio
docker compose -f docker/compose.ros2-mio.yaml -f docker/compose.ros2-camcomp.yaml \
    -f docker/compose.ros2-mio.wsl.yaml run --rm mio bash      # WSL: GPU の描画と NVENC
python3 -m coaria.adapters.ros2.bridge --backend genesis --model cad_wl --scenario pile \
    --cameras ego --camera-res 1280x720 --camera-transport jpeg --camera-quality 75
```

| オプション | 既定 | 意味 |
|---|---|---|
| `--camera-transport` | `raw` | `raw` / `jpeg` / `png` / `zstd` / `h264` / `hevc` |
| `--camera-quality` | 方式ごと | `jpeg`: 品質 1〜100（75）。`png`: 圧縮レベル 0〜9（1）。`zstd`: zlib のレベル 1〜9（1、下の注意）。`h264` / `hevc`: CRF（libx264 / libx265）または CQ（NVENC）0〜51（28 / 30、小さいほど高画質） |
| `--camera-encoder` | `auto` | `h264` / `hevc`: `auto`（NVENC が開ければ `h264_nvenc` / `hevc_nvenc`、開けなければ `libx264` / `libx265`）か、その名前 |
| `--camera-bitrate-kbps` | 0 | `h264` / `hevc`: 0 = CRF / CQ。正なら目標のビットレート |
| `--camera-preset` | `ultrafast` / `p1` | `h264` / `hevc` のエンコーダのプリセット |
| `--camera-gop-s` | 1.0 | `h264` / `hevc`: キーフレームの間隔（秒） |
| `--camera-timing-log` | なし | 計測だけ（短いベンチ用）: 1 枚ごとの取得・圧縮・publish の時刻（CLOCK_MONOTONIC）をメモリに持ち、停止のときに CSV に書く（最大 200,000 行、2 カメラ 20 Hz で約 1.4 時間分） |

- `docker/Dockerfile.ros2-camcomp` の apt の版は、ビルドした日の ROS の apt リポジトリの版（`-1noble.<日時>` まで）で固定している。ROS の apt リポジトリは最新の版しか置かないので、ROS の同期（sync）の後は版が消えてビルドできなくなる。そのときは `apt-cache policy ros-jazzy-ffmpeg-image-transport-msgs` などで今の版を調べて、版を書き直す（または snapshot のリポジトリを使う）。

#### 15.8.2 トピック

| 方式 | トピック | 型 | format / encoding |
|---|---|---|---|
| `raw` | `.../<cam>/image_raw` | `sensor_msgs/Image` | `rgb8` |
| `jpeg` | `.../<cam>/image_raw/compressed` | `sensor_msgs/CompressedImage` | `rgb8; jpeg compressed bgr8`（compressed_image_transport 4.0.7 と同じ。4:2:0、libjpeg-turbo） |
| `png` | `.../<cam>/image_raw/compressed` | `sensor_msgs/CompressedImage` | `rgb8; png compressed bgr8` |
| `zstd` | `.../<cam>/image_raw/zstd` | `sensor_msgs/CompressedImage` | `zstd`（zstd_image_transport 4.0.7 と同じ 17 バイトの頭 + encoding + **gzip**） |
| `h264` / `hevc` | `.../<cam>/image_raw/ffmpeg` | `ffmpeg_image_transport_msgs/FFMPEGPacket` | `h264;yuv420p;rgb8;rgb8`（codec;av の画素形式;cv_bridge の形式;元の encoding）、flags の bit 0 = キーフレーム、pts = 通し番号。公式の ffmpeg_image_transport 3.0.5 の publisher は rgb8 の入力で `h264;yuv420p;bgr8;rgb8` と書く（BGR に直してから符号化するため）。こちらは RGB から直接 YUV にするので 3 つ目を `rgb8` にしている。同じではない互換の形で、公式の subscriber（`republish`）で正しい色に復号できることを確かめた（`tests/test_ros2_camera_transport.py`） |

- QoS、header（stamp = 取得時刻、frame_id）、`camera_info`（1 枚ごとのまま。`serialize_message` の CDR で 1 通 373 B、`frame_info` 76 B。CompressedImage の圧縮データ以外の分は 72 B、FFMPEGPacket は 92 B。コンテナで rclpy の `serialize_message` で測った）、`frame_info`、`sync`、深度（`32FC1` のまま）は変えない。
- 標準の `image_transport republish` で読める（コンテナで確認、`tests/test_ros2_camera_transport.py`）:
  `ros2 run image_transport republish --ros-args -p in_transport:=compressed -p out_transport:=raw --remap in/compressed:=/wheel_loader/sensors/camera/ego/image_raw/compressed --remap out:=/view`
  （`zstd` は `in_transport:=zstd` と `in/zstd:=...`、H.264 / HEVC は `in_transport:=ffmpeg` と `in/ffmpeg:=...`）。
- **realtime では QoS の上書きが要る**: realtime のブリッジはカメラを best effort で出す。`republish` は既定で reliable で購読するので、QoS が合わず 1 枚も受け取らない（「incompatible QoS ... RELIABILITY」と出る）。次を足す:
  `-p qos_overrides./wheel_loader/sensors/camera/ego/image_raw/compressed.subscription.reliability:=best_effort`
  （トピック名は購読するもの。`tests/test_ros2_camera_transport.py::test_standard_republish_realtime_best_effort` で確認）。lockstep（reliable）では要らない。
- rqt_image_view と RViz では確かめていない。どちらも image_transport の plugin で読む作りなので読めるはずだが、未確認。realtime では同じく best effort の購読が要る。
- **H.264 の受け手は、ソフトウェアのデコーダを指定する**: `-p in.ffmpeg.decoders.h264:=h264`（HEVC は `in.ffmpeg.decoders.hevc:=hevc`）。指定しないと ffmpeg_image_transport 3.0.5 は NVIDIA の GPU が見えると `h264_cuvid` を最初に使う。`h264_cuvid` で見たこと（WSL の NVIDIA の GPU、Mock の画像）:
  - lockstep のブリッジ（step ごとに 2 枚ずつまとめて届く）から: 出力の stamp が画素と合わなかった。テスト（320×240、6 step）で 3 回とも 2 枚ずれた。20 step を続けて送ると 41 枚のうち 7 枚しか出ず、stamp は画素より 30 枚ほど先だった（1 回）。
  - realtime（20 Hz で一定に届く）: stamp と画素は合った（1 回）。直接の publisher と壊れにくい画素の番号で確かめても合い、4〜5 枚分（20 Hz で 200〜250 ms）出力が遅れた。
  - HEVC の `hevc_cuvid` は 64×48 で何も出さなかった（320×240 では出た）。
  - 原因（plugin の側）は調べていない。ソフトウェアのデコーダでは、どの条件でも stamp と画素は合った。
- **`zstd` の注意**: zstd_image_transport 4.0.7（Jazzy）の publisher は、名前に反して **gzip** で圧縮していた（公式の publisher の出力が `1f 8b` で始まる。本当の zstd のフレームを渡すと、その subscriber は空の画像を出した）。互換のため同じく gzip で書く。可逆だが、下のとおり速くも小さくもない。
- `--topic-map` の置き換えは `image_raw` のトピックだけを対象にしている（`image_raw/compressed` などはそのまま）。

#### 15.8.3 スレッドと取りこぼし

- 物理のスレッドでは圧縮しない。
- **realtime: 専用の `images` スレッド**で圧縮して publish する。executor は machine の feedback・`/clock`・`joint_states` を出した後、このスレッドを起こすだけで、圧縮を待たない。カメラごとの最新優先の枠で上書きされた画像は **圧縮する前に** 捨てる（数える）。H.264 の流れは壊れない。raw は executor で出す。
  - 確かめ（Mock、realtime、1280×720、ego と side、6 s、各 2 回）: 受信した feedback は raw 100.0 通/s（間隔 p99 19.7 ms、最大 20.5 ms）、JPEG 100.0〜100.2 通/s（p99 14.0〜14.6 ms、最大 15.5 ms）、PNG 100.0 通/s（p99 12.5 ms、最大 13.2 ms）、H.264 libx264 640×360 100.0 通/s（p99 11.6 ms）。圧縮は 4 方式とも `images` スレッドだけで走った。raw の変換と publish は executor にある。
- lockstep: executor のスレッドで、step の後のトピックの publish の中で圧縮する（`sync` の印は画像の後に出す必要があるため）。lockstep の応答は feedback を含むので、トピックの feedback が遅れても step は遅れない。
- OpenCV の JPEG / PNG は、RGB → BGR を `cv2.cvtColor`（GIL を放して変換する）でしてから `imencode` に渡す。
- **best effort の通信でパケットを失うと、H.264 / HEVC の受け手は次のキーフレームまで復号できない**（`--camera-gop-s`、既定 1 s。送り手は失ったことを知らない）。JPEG / PNG / zstd は 1 枚ずつ独立。
- 接続とリセット（epoch が変わった最初の画像）は必ずキーフレーム。途中から購読した受け手は次のキーフレームから復号できる。lockstep（reliable）では失わない。
- **非可逆（`jpeg`、`h264`、`hevc`）は画素を変える**。学習のデータ、画素まで比べるテストには `raw`（または可逆の `png` / `zstd`）を使う。

#### 15.8.4 計測（目安）

- 共通: `cad_wl`、`--scenario pile`、`fast`、20 Hz、非同期の描画、イメージ `coaria:ros2-camcomp` + `docker/compose.ros2-mio.wsl.yaml`（描画は D3D12 の GPU、物理は CPU）、Fast DDS、WSL2。ほかの GPU の仕事とは重ねていない。(1)(2) は各条件 1 回（1280×720 の ego の raw と JPEG は 2 回）、(3) は各 2 回なので、ばらつきはほとんど分からない。
- 走らせ方: 前進・後退を 4 s ごとに切り替え、ステアリング・ブーム・バケットも動かす固定の指令（`drive_values`）。ego は車体に付いて動く、side は固定のカメラ。
- CSV: [bench/ros2_camera_transport_offline.csv](bench/ros2_camera_transport_offline.csv)、[bench/ros2_camera_transport_live.csv](bench/ros2_camera_transport_live.csv)、[bench/ros2_camera_transport_lockstep.csv](bench/ros2_camera_transport_lockstep.csv)。

**(1) 大きさ・圧縮の時間・画質（同じ画像で比べた）**。Genesis が直接（ROS なし）描いた 100 枚（5 s、準備 2 s の後）を、同じプロセスの 1 スレッドで各方式に圧縮し、復号して raw と比べた。圧縮の時間は呼び出しの壁時計（RGB → YUV の変換を含む）。

```
docker compose -f docker/compose.ros2-mio.yaml -f docker/compose.ros2-camcomp.yaml -f docker/compose.ros2-mio.wsl.yaml \
  run --rm -v <scratch>:/s mio python3 scripts/bench_ros2_camera_transport.py offline \
  --res {640x360|1280x720} --cameras ego,side --frames 100 --out /s/offline.csv
```

1280×720（raw は 1 枚 2,764,800 B、20 Hz で 55.3 MB/s）:

| 方式 | ego: 平均 B / 1 枚（p95） | ego: raw の何分の 1 | ego: 20 Hz の MB/s | 圧縮 ms 平均（p95） | ego: PSNR 平均 dB（最小） | ego: SSIM 平均 | side（固定）: 平均 B |
|---|---|---|---|---|---|---|---|
| JPEG q50 | 36,028（41,840） | 77 | 0.72 | 1.4（1.6） | 38.3（37.2） | 0.987 | 36,232 |
| JPEG q75 | 50,202（59,956） | 55 | 1.00 | 1.4（1.6） | 40.3（39.2） | 0.992 | 51,488 |
| JPEG q90 | 82,225（100,010） | 34 | 1.64 | 1.5（1.6） | 42.8（41.7） | 0.996 | 85,052 |
| PNG レベル 1（可逆） | 565,549 | 4.9 | 11.3 | 22.2（24.2） | ∞ | 1 | 647,554 |
| zstd（gzip 1、可逆） | 674,088 | 4.1 | 13.5 | 12.7（15.2） | ∞ | 1 | 804,897 |
| H.264 libx264 CRF 23 | 21,503（61,325） | 129 | 0.43 | 5.5（6.0） | 40.3（39.2） | 0.989 | 9,368 |
| H.264 libx264 CRF 28 | 12,258（39,853） | 226 | 0.25 | 5.4（5.9） | 38.8（37.0） | 0.982 | 6,196 |
| H.264 NVENC CQ 28 | 8,838（26,742） | 313 | 0.18 | 4.6（5.0） | 40.0（38.5） | 0.991 | 3,778 |
| HEVC libx265 CRF 30 | 4,485（24,001） | 616 | 0.09 | 8.4（12.5） | 37.7（36.1） | 0.978 | 3,958 |
| HEVC NVENC CQ 30 | 6,963（19,117） | 397 | 0.14 | 4.4（4.9） | 39.7（38.2） | 0.990 | 3,057 |

640×360（raw 691,200 B、13.8 MB/s）: JPEG q75 18,830 B（1/37、0.42 ms、PSNR 37.6 dB）、H.264 libx264 CRF 28 5,006 B（1/138、2.6 ms、36.4 dB）、H.264 NVENC CQ 28 3,166 B（1/218、2.8 ms、37.4 dB）、HEVC NVENC CQ 30 2,595 B（1/266、2.6 ms）、PNG 1 189,802 B（6.7 ms）、zstd 234,788 B（4.3 ms）。

- H.264 / HEVC の p95 の大きさはキーフレーム（1 s ごと、5 枚）。平均はキーフレームを含む。固定のカメラ（side）では動画の圧縮がさらに効く（H.264 NVENC で 1/732）。
- SSIM は 8×8 の区画の輝度で計算した近似（方式どうしの比較用。絶対の値ではない）。
- NVENC の圧縮の時間（約 5 ms）の多くは CPU の RGB → YUV420 の変換（PyAV の `reformat`）と GPU への転送と考えているが、分けて測っていない。

**(2) realtime のブリッジ（RTF 1 の歩調、30 s）**。ブリッジのプロセスと、同じコンテナの購読者（best effort、keep last 10。すべて復号する）。遅れは `perf_counter`（CLOCK_MONOTONIC）どうしで、取得の開始（描画のワーカーへのスナップショットの送信）から受信のコールバックの入口まで。feedback は同じ購読者が受けた machine の feedback（100 Hz、best effort）の数と間隔。

```
... run --rm -v <scratch>:/s mio python3 scripts/bench_ros2_camera_transport.py live \
  --res {1280x720|640x360} --cameras {ego|ego,side} --transport {raw|jpeg|h264|zstd|hevc} \
  [--quality 75] [--encoder h264_nvenc|libx264|hevc_nvenc] [--tick-profile] --duration-s 30 --out /s/live.csv
```

| 解像度 | カメラ | 方式 | 届いた / publish（30 s） | 1 枚 B | 受信 MB/s | 圧縮 ms 平均 / p95 | publish → 受信 p50 / p99 ms | 取得 → 受信 p50 / p95 / p99 ms | 受け手の復号 ms | ブリッジの CPU（コア） | feedback 通/s / 間隔 p99 ms | overrun（約 3,314 tick） |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1280×720 | ego | raw | 584 / 600（**16 枚失った**）、2 回目 589 / 600（11 枚） | 2,764,800 | 53.8 | — | 2.5 / 3.0 | 33.9 / 34.9 / 35.6 | — | 0.48 | 100.0 / 15.0 | 3、2 回目 2 |
| 1280×720 | ego | JPEG q75 | 600 / 600、2 回目 600 / 600 | 48,544 | 0.97 | 1.4 / 1.6 | 0.14 / 0.26 | 32.3 / 33.3 / 34.4 | 4.4 | 0.55 | 100.0 / 11.2 | **24**、2 回目 **17** |
| 1280×720 | ego | H.264 NVENC | 599 / 599 | 8,571 | 0.17 | 5.0 / 7.3 | 0.17 / 0.28 | 36.3 / 38.7 / 45.2 | 1.6 | 0.56 | 100.0 / 11.3 | 2 |
| 1280×720 | ego | H.264 libx264 | 599 / 599 | 11,756 | 0.23 | 3.2 / 3.7 | 0.18 / 0.34 | 34.3 / 35.4 / 43.1 | 0.6 | 0.66 | 100.0 / 11.2 | 2 |
| 1280×720 | ego | HEVC NVENC | 599 / 599 | 6,637 | 0.13 | 4.6 / 7.0 | 0.17 / 0.33 | 36.0 / 38.2 / 40.3 | 2.2 | 0.57 | 100.0 / 11.3 | 2 |
| 1280×720 | ego | zstd（gzip 1） | 598 / 600（2 枚失った） | 579,476 | 11.6 | 12.4 / 16.4 | 0.45 / 0.75 | 43.4 / 46.3 / 52.6 | 5.9 | 0.75 | 100.0 / 15.5 | 10 |
| 1280×720 | ego,side | raw | 1150 / 1196（**46 枚失った**） | 2,764,800 | 106.0 | — | 2.7 / 4.2 | 36.0 / 54.8 / 56.8 | — | 0.56 | 100.0 / 17.4 | 4 |
| 1280×720 | ego,side | JPEG q75 | 1200 / 1200 | 49,805 | 1.99 | 1.4 / 1.7 | 3.0 / 4.0 | 37.1 / 57.1 / 58.2 | 4.3 | 0.68 | 100.0 / 12.3 | **29** |
| 1280×720 | ego,side | H.264 NVENC | 1184 / 1184 | 5,964 | 0.23 | 4.4 / 9.2 | 0.16 / 0.36 | 38.6 / 66.3 / 71.5 | 1.2 | 0.67 | 100.0 / 12.0 | 3 |
| 1280×720 | ego,side | H.264 libx264 | 1198 / 1198 | 8,776 | 0.35 | 3.3 / 3.8 | 0.18 / 0.31 | 37.2 / 57.0 / 59.0 | 0.6 | 0.82 | 100.0 / 11.8 | 3 |
| 640×360 | ego | raw | 600 / 600 | 691,200 | 13.8 | — | 0.70 / 0.91 | 31.1 / 32.0 / 32.5 | — | 0.47 | 100.0 / 11.7 | 2 |
| 640×360 | ego | JPEG q75 | 600 / 600 | 18,309 | 0.37 | 0.46 / 0.51 | 0.10 / 0.21 | 31.1 / 32.0 / 33.0 | 1.3 | 0.48 | 100.0 / 11.2 | **17** |
| 640×360 | ego | H.264 NVENC | 600 / 600 | 3,207 | 0.06 | 2.7 / 4.2 | 0.14 / 0.27 | 33.5 / 35.4 / 36.5 | 0.7 | 0.51 | 100.0 / 11.3 | 3 |
| 640×360 | ego | H.264 libx264 | 600 / 600 | 4,852 | 0.10 | 0.98 / 1.1 | 0.14 / 0.25 | 31.6 / 32.5 / 33.4 | 0.4 | 0.51 | 100.0 / 11.1 | 2 |
| 640×360 | ego,side | raw | 1186 / 1200（14 枚失った） | 691,200 | 27.3 | — | 0.91 / 1.4 | 31.8 / 41.9 / 51.9 | — | 0.49 | 100.0 / 12.4 | 2 |
| 640×360 | ego,side | JPEG q75 | 1200 / 1200 | 18,230 | 0.73 | 0.45 / 0.55 | 0.88 / 1.3 | 32.4 / 42.6 / 52.5 | 1.2 | 0.54 | 100.0 / 11.2 | **24** |
| 640×360 | ego,side | H.264 NVENC | 1199 / 1199 | 2,286 | 0.09 | 2.1 / 3.9 | 0.13 / 0.30 | 34.1 / 45.6 / 58.8 | 0.6 | 0.55 | 100.0 / 11.1 | 2 |
| 640×360 | ego,side | H.264 libx264 | 1200 / 1200 | 3,603 | 0.14 | 0.96 / 1.2 | 0.14 / 0.28 | 32.6 / 51.3 / 53.1 | 0.4 | 0.58 | 100.0 / 11.0 | 3 |

- 「失った」= 計時の間にブリッジが publish した画像（`--camera-timing-log`）のうち、受け手に届かなかったもの。同じ時刻の小さな `frame_info` はすべて届いた。**best effort の DDS で落ちたのは大きいメッセージ（raw、それより少なく zstd）だけ**で、JPEG / H.264 / HEVC は 0 枚だった。raw は 1280×720 の 1 台で 5 回とも 11〜24 枚（約 2〜4%。`--tick-profile` の回を含む）、2 台で 35〜46 枚。
- RTF は 20 行とも 0.9999〜1.0001。上書きは 0。描画器の飛ばしは 1280×720 の 2 台の NVENC で 8 枚、ほかは 0〜1。
- **feedback**: 20 行とも 100.0 通/s（間隔 p99 11〜17 ms）。圧縮のある行の間隔 p99（11〜12 ms、zstd 15.5 ms）は raw（15〜17 ms）より小さい。raw の変換と publish は executor にあり、圧縮は `images` スレッドに移ったため（§15.8.3）。
- **取得から受信までの遅れの絶対の値は、回によって変わる**: この表では 1280×720 の 1 台で p50 32〜36 ms。描画と tick（10 ms 刻み）の位相と考えているが、確かめていない。**比べるのは同じ組の中だけ**にする: 同じ組の中では、JPEG と x264 は raw とほぼ同じ（−1.6〜+0.4 ms）、NVENC は 2.4 ms 遅い（1280×720 の 1 台）。圧縮の時間は、raw の DDS の受け渡し（720p で publish → 受信 2.5 ms、圧縮は 0.14〜0.18 ms）とほぼ相殺する。zstd は圧縮に 12 ms かかり、約 10 ms 遅くなった。2 台では、同じスレッドで 2 枚を順に圧縮するので、後の 1 枚の publish → 受信が延びる（JPEG で p50 3.0 ms）。
- **overrun（ブリッジの一生、接続と準備を含む約 3,314 tick あたり）: JPEG だけが多い**。6 回で 17〜29、raw・H.264・HEVC は 2〜4、zstd は 10。tick の 1% 未満で、RTF と feedback の数は落ちていない。`--tick-profile` の 1 回ずつ（1280×720 の 1 台）: JPEG の 29 回は全部カメラの tick で、遅れの平均 12.8 ms（最大 33 ms）、その内訳は物理のスレッドの起き遅れ（wake）が平均 12.6 ms、step は 9.9 ms。raw（2 回、wake 3.7 ms）や NVENC（3 回、wake 4.7 ms）より起き遅れが大きい。圧縮の CPU 時間（1.4 ms）は x264 より短く、JPEG の圧縮が直接の原因とは言えない。OpenCV の並列のスレッドを 1 本にしても（`cv2.setNumThreads(1)`、2 回）、overrun の数は 19 と 17 で変わらなかった。**原因は分かっていない**。
- CPU は `/proc` の utime + stime を計時の間だけ取り、壁時計で割った。圧縮しても、ブリッジの CPU は raw より 0.0〜0.3 コア多いだけ。
- CSV の最後の 5 行は `--tick-profile` の行（列 `tp_*`）と、上の OpenCV のスレッドの試しの 2 行。

**(3) lockstep（歩調なし）の RTF**。`scripts/bench_ros2_genesis_rtf.py --camera-transport`（クライアントはそのトピックを購読して数える）。1280×720 の ego、2000 tick、指令 50 Hz、準備運転 20 指令、各 2 回（`--reps 2`）:

```
... run --rm -v <scratch>:/s mio python3 scripts/bench_ros2_genesis_rtf.py --ticks 2000 \
  --ticks-per-command 2 --model cad_wl --scenario pile --cameras ego --camera-res 1280x720 \
  --sensor-columns --warmup-commands 20 --modes {direct|lockstep} --reps 2 --out /s/lock.csv --append \
  [--camera-transport jpeg --camera-quality 75 | --camera-transport h264 --camera-encoder h264_nvenc|libx264]
# --out は必ず作業用の場所に。省くと outputs/bench/ros2_bridge_genesis_rtf.csv に書く。
# ROS のコンテナでは outputs/ が tmpfs で隠れているので、終了と同時に消える
```

| 方式 | RTF（1 回目 / 2 回目） | 1 tick の壁時計 ms | 物理の step ms / tick | 1 枚の変換（圧縮）ms | 描画 ms 平均 / p99 | 取得 → publish p50 / p99 ms | 届いた / publish |
|---|---|---|---|---|---|---|---|
| direct（ROS なし） | 3.43 / 3.37 | 2.92 / 2.97 | 2.91 / 2.96 | — | 6.8 / 12.7、6.9 / 12.8 | — | — |
| raw | 2.65 / 2.60 | 3.77 / 3.84 | 3.17 / 3.24 | 0.39（+ publish 0.79） | 11.2 / 15.6、11.1 / 15.7 | 19.4 / 25.1、19.5 / 25.5 | 401 / 409、400 / 409 |
| JPEG q75 | 2.65 / **2.36** | 3.78 / 4.23 | 3.11 / 3.52 | 1.5 | 7.8 / 13.1、**14.0 / 24.5** | 14.9 / 23.5、21.1 / 33.3 | 400 / 409 |
| H.264 NVENC | 2.46 / 2.41 | 4.07 / 4.15 | 3.21 / 3.28 | 2.5 | 7.0 / 13.1、6.9 / 13.0 | 15.7 / 24.6、15.9 / 22.2 | 400 / 409 |
| H.264 libx264 | 2.20 / 2.30 | 4.55 / 4.36 | 3.50 / 3.33 | 3.2 | 14.3 / 24.8、11.8 / 23.5 | 21.6 / 35.5、20.2 / 34.0 | 400 / 409 |

- **lockstep では圧縮で RTF が下がることがある**: raw（2 回の平均 2.63）に比べて、JPEG は 1 回目 ±0%、2 回目 −10%。NVENC −7〜−8%、libx264 −13〜−16%。lockstep の圧縮は executor のスレッドで、step の後のトピックの publish の中にある（専用スレッドは realtime だけ）。下がった回は描画のワーカーの時間も延びている（JPEG の 2 回目、x264。CPU の取り合いと考えているが、確かめていない。raw でも描画の時間は 7〜11 ms で回によって違う）。取りこぼしは 0。終わりのブーム・バケットの角度は 10 行とも同じ。
- CSV（[bench/ros2_camera_transport_lockstep.csv](bench/ros2_camera_transport_lockstep.csv)）はこの 10 行。

#### 15.8.5 どれを使うか（この計測からの目安）

- **realtime の監視・遠隔の表示: JPEG q75**。1280×720 で 1/55（1 カメラ 1 MB/s）、PSNR 約 40 dB、圧縮 1.4 ms、1 枚ずつ独立（落としても次の 1 枚は読める）、標準の `image_transport republish` で読める（realtime は best effort の購読が要る、§15.8.2。rqt / RViz は未確認）。**ただし realtime の overrun が raw・H.264 の 2〜4 に比べて 17〜29（約 3,300 tick あたり、1% 未満）と多く、原因は分かっていない**（§15.8.4 (2)）。RTF と feedback（100 通/s）は落ちていない。overrun を避けたいときは H.264 にする。
- **帯域の狭い回線、長いログ（rosbag）: H.264**（NVENC があれば `h264_nvenc`、なければ `libx264`）。1280×720 で 1/220〜1/310（0.2 MB/s）。ただし best effort で落とすと次のキーフレームまで読めない（`--camera-gop-s` を短くすると回復は早く、大きさは増える）。受け手はソフトウェアのデコーダを指定する（§15.8.2）。HEVC はさらに小さいが、復号できる受け手が少ない。
- **学習・画素まで正確に要るとき: raw**（既定）。可逆の PNG / zstd は 4〜5 分の 1 にしかならず、圧縮に 13〜22 ms（1280×720）かかるので、勧めない。
- **lockstep の RTF を落としたくないとき: raw**（圧縮で 0〜16% 下がった。JPEG は回によって 0〜10%、§15.8.4 (3)）。
- 既定は raw のまま（学習の経路と画素の一致のテストを変えないため）。

#### 15.8.6 GPU を速くすれば速くなるか（未計測）

- カメラの 1 枚は、描画（GPU、WSL では Mesa D3D12）→ GPU から CPU への読み戻し（`glReadPixels`）→ 共有メモリ → 変換（raw は executor でコピー、圧縮は realtime では `images` スレッドの CPU、NVENC は RGB → YUV の変換が CPU で符号化が GPU）→ DDS。GPU を速くして縮むのは描画と NVENC の符号化の部分だけで、読み戻し・コピー・JPEG / x264 の圧縮・DDS は CPU と回線で決まる。別の GPU では測っていないので、どれだけ速くなるかは分からない。

#### 15.8.7 テスト

| ファイル | 場所 | 内容 |
|---|---|---|
| `tests/test_camera_encode.py` | ホスト（OpenCV / PyAV がなければスキップ） | オプションの検査、zstd の頭の並び、JPEG / PNG の往復と色の順、zstd が gzip で可逆、H.264 / HEVC が 1 フレーム 1 パケット・キーフレームの間隔・強制キーフレーム・途中からの復号、NVENC が開けないときの切り替え |
| `tests/test_ros2_camera_transport.py` | `coaria:ros2-camcomp`（Mock） | 既定の raw が変わらないこと、各方式のトピック名と型・format・stamp・sequence、H.264 のキーフレーム（epoch ごとの最初）と pts、realtime の圧縮が `images` スレッドだけで走ること、`ros2 run image_transport republish` での復号（JPEG・PNG・zstd・H.264・HEVC（320×240）のソフトウェアのデコーダは画素と stamp まで、`h264_cuvid` の既定は画像が出ることだけ。realtime の JPEG を best effort の QoS の上書きで受けること） |

**未確認**: ばらつき（ほとんど 1〜2 回）。JPEG の realtime の overrun の多さの原因（物理のスレッドの起き遅れ）。lockstep の RTF の低下を、lockstep でも専用のスレッドにして減らせるか（`sync` の印の順を守る必要がある）。購読者がいないときに圧縮しないこと。`h264_cuvid` で lockstep の束で届いたときに stamp と画素が合わない原因。rqt_image_view と RViz での表示。CycloneDDS、ネイティブの Linux、実機の回線。深度の圧縮。C++ の前段。

## 16. 関節レベルの指令と、受けた信号からの変換

実機の組み込みシステムに送る最終的な信号（ECU（電子制御ユニット）への電気信号、CAN の値、デジタル値など）は、開発者ごとに違います。この節の形では、開発者の信号を ROS 2 の topic で受け、Genesis の手前で**関節ごとの指令**（車輪を含む）に変えます。変換の部分は開発者が差し替えます。

```
開発者のノード ──/wheel_loader/command（開発者の信号）──▶ SIM ブリッジ
                                                          │ 変換（差し替える部分）
                                                          ▼
                                    関節の指令: 屈折・ブーム・バケット・4つの車輪の角速度 rad/s
                                                          ▼
                                                 Genesis のホイールローダー
```

### 16.1 起動

```bash
scripts/ros2_docker.sh shell-genesis
# サンプルの変換（車速 → 車輪の角速度）
python3 -m coaria.adapters.ros2.bridge --backend genesis --model cad_wl --mode ros2_lockstep \
  --joint-converter sample_wl_drive
# 関節の指令をそのまま受ける
python3 -m coaria.adapters.ros2.bridge --backend genesis --model cad_wl --joint-converter identity
# 自分の変換（PYTHONPATH の通ったモジュール。ファクトリは MachineInfo を受ける）
python3 -m coaria.adapters.ros2.bridge --backend genesis --model cad_wl \
  --joint-converter my_package.my_converter:MyConverter
```

- Genesis のバックエンドだけ。`--machine-io-profile` とは同時に使えない。cad_backhoe・cad_backhoe20・cad_dozer・cad_truck と、ホイールローダー以外の機械パッケージでは `--frontend cpp`（実験的）でも使える（§13.7。センサー・`--sensor-suite` は C++ 前段では拒否。ホイールローダーの `--joint-converter` は C++ 前段では拒否）。
- 公開モデル（`cad_wl`）の制限は §12.1 と同じ。

### 16.2 topic

| topic | 型 | 中身 |
|---|---|---|
| `command` | `coaria_msgs/MachineCommand` | `schema_id` = 変換のスキーマ（`sample_wl_drive/0.1`、`identity` なら `<model>_joints/0.1`）。`names` と `values` で信号の名前と値。時刻・epoch・sequence・期限の約束は §5 と同じ |
| `feedback` | `coaria_msgs/MachineFeedback` | `names` / `values`: `<関節>_position`（屈折・ブーム・バケット、rad）、`<関節>_velocity`（車輪を含む、rad/s）。`applied_inputs`: 受けた信号（開発者の単位）、期限切れでは変換の fallback |
| `joint_states` | `sensor_msgs/JointState` | 屈折・ブーム・バケット |

### 16.3 関節の指令（`<model>_joints/0.1`、暫定）

| 入力 | 単位 | 範囲（cad_wl） | 正の向き |
|---|---|---|---|
| 屈折の関節 | rad/s | ±`steer_rate`（0.5） | 左 |
| ブームの関節 | rad/s | ±`boom_rate`（0.35） | 上げ |
| バケットの関節 | rad/s | ±`bucket_rate`（0.8） | 巻き込み |
| 車輪の関節 ×4 | rad/s | ±`max_speed / wheel_radius` | 前に転がる |

- 名前はモデルの URDF の関節名。範囲外は拒否（丸めない）。値はどれも暫定のシミュレーションの値。
- 中立・fallback はすべて 0。期限切れで車輪を止め、作業の関節を保持する（シミュレーションの約束）。
- Genesis の中: 車輪は速度制御（トルクの範囲つき）、作業の関節は角速度を積分した目標に力の上限つきで追従。エンジン・油圧の駆動モデルは通さない。

### 16.4 変換を書く

手順の全体（入口の選び方、インターフェース、読み込み、単体テスト）は [extending/control_io.ja.md](extending/control_io.ja.md) にあります。

`src/coaria/joint_io/samples/wheel_loader_drive.py` を写して書き換えます。

```python
class MyConverter:
    def __init__(self, info):              # info: MachineInfo（関節名、車輪の半径、関節のスキーマ）
        self.joint_schema = info.joint_schema
        self.schema = MachineSchema("my_signal", "0.1", inputs=(...), outputs=info.joint_schema.outputs)

    def convert(self, values):             # self.schema の入力の順 → joint_schema の入力の順
        ...
        return (articulation, boom, bucket, w_rl, w_rr, w_fl, w_fr)
```

- `schema` の入力（名前・単位・範囲・中立・fallback）は、自分の信号に合わせて決める。範囲外は拒否される。
- `schema` の出力は `info.joint_schema.outputs` のまま（フィードバックはそのまま返す）。
- fallback は、変換するとすべて 0 になるようにする（読み込むときに確かめ、違えばエラー）。
- 変換は受けた指令ごとに1回。遅れやフィルターなど tick ごとの動きは入れられない（それは[機械の入出力のプロファイル](machine_io.ja.md)の範囲）。
- 変換した値が関節の上限を超えると、その指令は拒否される。

### 16.5 確かめたこと

- Genesis（CPU、cad_wl、平地）: 4輪に 2.0 rad/s で車輪がそれに追従して前進、指令が切れて止まる、ブームの角速度で上がり 0 で保持、サンプルの変換で 1.5 m/s（`tests/test_genesis_joint_command.py`）。
- ROS 2（lockstep、Docker）: サンプルの変換で 3 秒走り、車輪の角速度が 1.5 m / 車輪半径に追従（`tests/test_ros2_genesis.py::test_lockstep_joint_converter_drives_forward`）。

### 16.6 cad_backhoe・cad_dozer・cad_truck

```bash
# ショベル（運動学的な型）、サンプルの変換: 車速・ヨーレート・作業の関節の角速度 → 左右の履帯
python3 -m coaria.adapters.ros2.bridge --backend genesis --model cad_backhoe --machine backhoe \
  --mode ros2_lockstep --motion kinematic --joint-converter sample_skid_drive
# ダンプ（動力学的な型）、関節の指令をそのまま（荷台 + 6輪）
python3 -m coaria.adapters.ros2.bridge --backend genesis --model cad_truck --machine truck \
  --joint-converter identity
```

| 機械 | 作業の関節 | 走行の駆動（rad/s） |
|---|---|---|
| cad_backhoe | `swing_joint`、`boom_joint`、`arm_joint`、`bucket_joint` | `track_left`、`track_right` |
| cad_dozer | `blade_lift_joint`、`blade_tilt_joint` | `track_left`、`track_right` |
| cad_truck | `bed_joint`（負で荷台が上がる） | `wheel_0_left` … `wheel_2_right`（6輪） |

- 履帯の駆動は、シミュレーションの履帯のローラーの角速度（暫定。実機のスプロケットの回転数ではない）。
- 動力学的な型は、駆動の速度をそのまま使う（ヨーレートのフィードバックなし。履帯は滑るので、指令より小さく曲がる）。
- 運動学的な型は、左右の平均から車速とヨーレートにする。
- 範囲（暫定。機械のデータではない）: 作業の関節は ±`SiteMachineSpec.joint_speed`。ダンプの車輪は ±(max_speed + max_yaw_rate × トレッド / 2) / 車輪の半径。履帯のローラーは ±(max_speed + yaw_boost × max_yaw_rate × ゲージ / 2) / ローラーの半径。範囲の外は拒否する。中立と fallback はすべて 0。走行の駆動は止まり、作業の関節は保持する（シミュレーションの約束）。
- 関節の指令だけ（`--joint-converter` が要る）。
- 制限:
  - カメラ・LiDAR・`joint_states` は §17。
  - 現場のシナリオのまま（`--scenario` は効かない。`--material` は `--config` か固い土と一緒のときだけ効く。§12.1）。粒は既定で 0。
- `--dig-area X Y LENGTH WIDTH DEPTH` を付けると、バックホウで平らな地面を掘れる（[manual.ja.md](manual.ja.md) 6.7節）。土の深さを出すトピックはない。`--frontend cpp` では拒否し、Mock では無視する。
- `--pit-entry` を付けると、機械がその地面の中へ下りる。ブルドーザーでも使える。`--dig-ramp RATIO` を付けると、両端に斜路のある穴から始まる。`--track-support firm` では、履帯がゆるい土を踏み込む。穴へ走る動作や地面を削る動作は、ブリッジにはない。始まりの位置は決まっていて、バックホウは (0, 0)、ブルドーザーは (-1, 0)、向きは +x。穴の中からは始められないので、範囲はその前に置く。この 3 つも、`--frontend cpp` では拒否し、Mock では無視する。
- 変換を書くときは `src/coaria/joint_io/samples/skid_steer_drive.py` を写す。`MachineInfo.wheel_sides` と `track` で、左右と間隔が分かる。

**未確認・未実装**:
- lockstep の先回り（`prepare_next_tick`）は、ホイールローダーの関節モードでは行わない。
- 旋回時の内外輪の差。トルク指令・位置指令の関節。
- fleet の機械。

### 16.7 cad_backhoe・cad_dozer・cad_truck の遅れと RTF（各条件 3 回、目安）

`scripts/bench_ros2_bridge.py`（遅れ）と `scripts/bench_ros2_genesis_rtf.py`（RTF）は、`--model cad_backhoe | cad_backhoe20 | cad_dozer | cad_truck`、`--motion`、`--joint-converter sample_skid_drive`、センサー（`--cameras`・`--lidars`）を受け付ける。計り方はホイールローダーと同じ（遅れ: 指令の publish から、その sequence を受け付けた feedback まで、クライアントの monotonic 時計。RTF: realtime は feedback の stamp、lockstep は pace なし）。

- 試験の信号（調整していない固定の信号。`scripts/bench_site_signals.py`）: 走行 0（その場に止まる）、1 番目の作業の関節を上限の 0.25 倍で 100 指令ごとに符号を反転、2 番目を 50 指令ごと。
- 環境: `coaria:ros2-mio` と WSL の GPU のオーバーレイ、物理は CPU、Fast DDS、1 本の executor、平地。どの実行も 1 回ずつ新しいコンテナで、各 rep の中で順番を混ぜて実行した。生データ: `docs/bench/ros2_bridge_latency_site.csv`、`docs/bench/ros2_bridge_genesis_rtf_site.csv`。

**遅れ**（realtime、30 s、3 回の p50 / p99 の範囲、ms）。受け付けなかった指令は全条件で 0。

| 機械 | 100 Hz の指令 p50 / p99 | 50 Hz の指令 p50 / p99 |
|---|---|---|
| cad_backhoe 運動学的な型 | 3.2〜7.6 / 3.9〜8.4 | 4.8〜11.1 / 5.7〜11.9 |
| cad_backhoe 動力学的な型 | 8.2〜12.9 / 9.7〜14.4 | 3.4〜13.1 / 4.8〜14.5 |
| cad_dozer 運動学的な型 | 4.1〜12.4 / 5.2〜13.6 | 2.7〜4.9 / 3.9〜5.9 |
| cad_dozer 動力学的な型 | 5.8〜13.0 / 7.0〜14.4 | 5.2〜10.3 / 6.4〜11.4 |
| cad_truck 運動学的な型 | 2.7〜6.5 / 4.0〜7.3 | 6.1〜10.6 / 7.1〜11.7 |
| cad_truck 動力学的な型 | 4.8〜13.0 / 5.9〜14.3 | 6.0〜12.6 / 7.3〜14.6 |

- p99 はすべて 15 ms 以下（物理の 1 刻み 10 ms の待ちを含む端から端まで）。同じ条件でも p50 が回ごとに 2〜3 倍ばらつくので、3 回では機械や型の違いは言えない。指令と刻みの位相によると推定したが確かめていない。
- cad_truck 運動学的な型の 100 Hz の 1 回で、3000 指令のうち 199 が同じ刻みの新しい指令に置き換わった（最新優先。overrun 0）。原因は確かめていない。

**RTF**（3000 刻み、3 回の値）

| 機械 | 直接 | lockstep（pace なし） | ブリッジによる低下 | realtime の RTF / overrun |
|---|---|---|---|---|
| cad_backhoe 運動学的な型 | 21.6〜22.6 | 14.0〜14.8 | 34% | 1.000 / 0 |
| cad_backhoe 動力学的な型 | 4.21〜4.46 | 3.91〜3.97 | 9% | 1.000 / 0 |
| cad_dozer 運動学的な型 | 33.1〜35.3 | 19.2〜19.8 | 43% | 1.000 / 0 |
| cad_dozer 動力学的な型 | 5.53〜5.64 | 4.88〜4.98 | 12% | 1.000 / 0 |
| cad_truck 運動学的な型 | 32.4〜33.9 | 19.0〜20.5 | 41% | 1.000 / 0 |
| cad_truck 動力学的な型 | 6.20〜6.31 | 5.23〜5.29 | –（§16.7.1 の計測） | 1.000 / 0 |
| cad_backhoe 運動学的な型 + LiDAR | – | 10.7〜10.9（LiDAR なしより −20〜−21%、§17.6） | – | 1.000 / 0 |
| cad_backhoe 動力学的な型 + LiDAR | – | 3.49〜3.51（−8〜−9%、§17.6） | – | 1.000 / 0〜1 |
| cad_backhoe 運動学的な型 + ego カメラ（`--render-mode deferred`） | – | – | – | 1.000 / **153〜171**（刻みの 4.5〜5.0%） |
| cad_backhoe 動力学的な型 + ego カメラ（`--render-mode deferred`） | – | – | – | 1.000 / **81〜120**（2.4〜3.5%） |

- 直接と lockstep の最後の関節の位置は、全条件で一致した（同じ信号で同じ結果）。
- 運動学的な型の機械は 1 刻みが軽い（直接の経路で約 0.3〜0.5 ms）ので、ブリッジの一定の費用の割合が大きくなり、低下は 34〜43%。動力学的な cad_backhoe・cad_dozer では 9〜12%。目標の 10% 以下は cad_backhoe 動力学的な型だけが満たした。ブリッジの費用の絶対値（1 回の step あたり約 0.44〜0.63 ms）と 1 回の step の刻みの数は §16.7.2。
- realtime の RTF 1 は全条件で保てた。センサーなしの overrun は 0（cad_truck 動力学的な型は §16.7.1）。LiDAR の行の lockstep は §17.6 の計測（スキャンを物理のスレッドで行う）、realtime はこの計測。
- cad_truck 動力学的な型の行は §16.7.1 の計測（`--warmup-commands 20`）。
- `--render-mode deferred` のカメラありの overrun は、運動学的な型（153〜171）のほうが動力学的な型（81〜120）より多い。動力学的な型のほうが 1 刻みは重いので、逆に見える。§17.6 の計測（132〜239）と同じ程度。内訳は §16.7.2: overrun はすべて（動力学的な型は各回 0〜2 回を除く）カメラを描いた刻みで、その刻みの step が約 10.7 ms（vis・描画・読み出しで運動学的な型は約 9.3〜9.5 ms、動力学的な型は約 7.4〜7.9 ms）。realtime の既定の `split` では、overrun はほぼなくなる（§16.7.3）。
- 未計測: CycloneDDS、ネイティブの Linux、センサーありの遅れ、cad_wl の同じ条件の基準。`--frontend cpp` と `--client-impl cpp` の運動学的な型の cad_backhoe・cad_dozer は §13.7。

#### 16.7.1 cad_truck 動力学的な型の最初の刻み（荷のリンクのカーネル）

接続の後の最初の刻みで荷台の荷を `payload` のリンクに初めて書くと（`PhysicalSiteTruck.update_payload`。空でも 1 kg）、Genesis の `set_links_mass`・`set_links_COM`・`set_links_inertia` がそれぞれのカーネルを読み込み・コンパイルする（カーネルのキャッシュが温まっていても、合わせて約 0.65〜0.77 s）。そこで、シーンを作るとき（`PhysicalSiteTruck.post_build`。`connect()` の `ensure_built` の中）に空の荷を一度書く（`src/coaria/backends/site_physical.py`）。カーネルのコンパイルは接続の間に済み、最初の刻みは止まらない。計測では、準備運転（`--warmup-commands`）の後から時間を測る。

**計測**（3 回、各回を新しいコンテナで。`coaria:ros2-mio` と WSL の GPU のオーバーレイ、物理は CPU、Fast DDS、1 本の executor、平地、`--warmup-commands 20`。生データ: `docs/bench/ros2_bridge_genesis_rtf_truck_stall.csv`、`docs/bench/ros2_bridge_latency_truck_stall.csv`。表は `note` が `stall-fix-*` の行）

| 項目 | 値 |
|---|---|
| 直接: 接続 | 9.46〜9.59 s |
| 直接: RTF（測る区間） | 6.20〜6.31 |
| lockstep: step の最大（ブリッジの一生、1 刻みあたり） | 4.4〜6.0 ms |
| lockstep: step の平均 | 1.66〜1.69 ms |
| lockstep: RTF（pace なし） | 5.23〜5.29 |
| lockstep: 接続 | 8.8 s |
| realtime（50 Hz、RTF 1）: step の最大 | 4.8〜8.8 ms |
| realtime: overrun / resync | 0 / 0（3 回とも） |
| realtime: 接続 | 8.8〜9.3 s |
| 遅れ 100 Hz: p50 / p99 | 6.4〜10.5 / 7.6〜12.1 ms |
| 遅れ 100 Hz: 置き換わった指令 / overrun | 0 / 0 |
| 遅れ 50 Hz: p50 / p99 | 4.7〜11.5 / 5.9〜12.7 ms |
| 遅れ 50 Hz: 置き換わった指令 / overrun | 0 / 0 |
| 遅れ: ブリッジの step の最大 | 4.8〜9.7 ms |
| 遅れ: 接続 | 9.4〜9.8 s |

- 直接と lockstep の最後の荷台の角度は同じ（−0.1019）。拒否は 0。
- 未確認: カーネルのキャッシュが冷えたとき（新しいボリューム）の接続の長さと最初の刻み。

#### 16.7.2 overrun の内訳とブリッジの一定の費用

**計測の仕組み（計測だけ、既定の動き・出力は変えない）**

- `SiteSimulator.timing_snapshot()`（`SiteJointBackend.timing_snapshot()` が転送）: `timing`（machine・terrain・physics・granular・grains・vis・render。累積の wall 秒）に `readback` を足したもの。`readback` は render のうち deferred の画像の読み出し（`CameraFrames.flush`: GPU の終わりを待つ + `glReadPixels` + 後処理）。render に含まれる（`render_draw = render − readback`）。sync のときは 0（読み出しは描画の中）。
- ブリッジ（`coaria.adapters.ros2.tick_profile`、ROS なし。**opt-in**: `--tick-profile` / `BridgeConfig.tick_profile`、既定は off）: realtime の物理のループで、刻みごとに「締め切りからの遅れ」（刻みの終わり − 締め切り。間に合った刻みは 0）と内訳を取る。内訳は wake（予定の開始より遅れて始まった分）、step（backend.step）、バックエンドの各タイマーの分、step_other（step のうちタイマーの外: ラッパー・画像のコピー・変換器）、bridge（step の外のループ: 指令の適用・画像と点群の受け渡し・feedback のスロット）。全刻みと overrun の刻みに分けて平均を持つ。`bridge_status` に `late_ms_p50/p99/max`、`late_ticks`（= overruns）、`late_own`（自分の刻みが周期より長かった overrun）、`late_render`（描いた刻みの overrun）、`tick_ms_<部分>`、`overrun_ms_<部分>`、`backend_<タイマー>_ms_per_tick`（lockstep でも）を出す。止めるときに `tick_profile` の 1 行の JSON を出す。物理のスレッドの追加は刻みごとにタイマーの辞書のコピー 2 回と足し算（別には計っていない）。
  - off（既定）のときは `bridge_status` のキーも `tick_profile` の行も増えず、物理のスレッドで刻みごとの計測もしない（`TickProfile` を作らない。overrun は数える）。`--frontend cpp` とは組み合わせられない（exit 2）。
  - 遅れの値は有界の一様な標本（リザーバー、4096 個。overrun がそれ以下なら全部で厳密）に持つ。標本から外れた overrun も遅れた刻みとして数え、百分位は遅れた刻みの中の順位を標本に縮めて取る（落とした刻みを間に合った刻みとして数えない）。最大と overrun の平均は全部から（累積）。
  - `bridge_status` / 止めるときの集計は、物理のスレッドが毎刻み取る統計のロックの中では生の値のコピー（標本と部分ごとの和）だけを取り、並べ替えと平均はロックの外で行う。
- `scripts/bench_ros2_genesis_rtf.py`: ブリッジに `--tick-profile` を渡す（python の前段のとき。`--no-tick-profile` で渡さない）。列 `TIMING_FIELDS` を最後に出す（`step_wall_ms_mean/p50/p99`、`bridge_cost_ms_mean/p99`、`late_ms_p99/max`、`late_own`、`late_render`、`be_vis_ms_tick`・`be_render_ms_tick`・`be_readback_ms_tick`・`be_ms_tick`、`overrun_ms`・`tick_ms`）。`step_wall_ms` は 1 指令の step の wall 時間（直接: 指令 + step + 画像の取り出し。lockstep: クライアントの要求から応答まで）。`bridge_cost_ms` は同じ rep の lockstep − 直接（mean は平均の差、p99 は p99 の差で、差の p99 ではない）。`TIMING_FIELDS` のない古い見出しの CSV に `--append` するときは、その見出しのまま書く（新しい列は書かない）。どちらの CSV も DictReader で読める（テスト）。
- テスト: `tests/test_tick_profile.py`（ホスト: 遅れの百分位、標本から落ちた後の百分位、スナップショットが有界の生のコピーであること、内訳の割り振り、タイマーの取り方、`CameraFrames.readback_s`、ベンチの列と `--append` の見出し）、`tests/test_ros2_config.py`（既定 off）、`tests/test_ros2_bridge.py`（Docker の Mock: off で `bridge_status` のキーと `tick_profile` の行がないこと、on で遅れの刻み = overrun、集計がロックの外であること、lockstep の Mock は `{}`、`--frontend cpp` との組み合わせの拒否）。

**計測の条件**: `coaria:ros2-mio` と WSL の GPU のオーバーレイ、物理は CPU、Fast DDS、1 本の executor、WSL2、平地、3000 刻み、`--warmup-commands 20`。§16.7 と違い、**1 つの条件の 3 回を 1 つのコンテナで続けて回した**（各モードは別のプロセス）。ほかの負荷がホストの CPU を使っていた可能性がある（下の cad_truck 動力学的な型）。生データ: [bench/ros2_bridge_genesis_rtf_site_overrun.csv](bench/ros2_bridge_genesis_rtf_site_overrun.csv)（カメラあり）、[bench/ros2_bridge_genesis_rtf_bridge_cost.csv](bench/ros2_bridge_genesis_rtf_bridge_cost.csv)（センサーなし）。`note` は `laneE-<条件>-rall-p<順番>`（乱れた cad_truck 動力学的な型の 2 行は末尾に `-disturbed`、下の B）。

```
docker compose -f docker/compose.ros2-mio.yaml -f docker/compose.ros2-mio.wsl.yaml run --rm -T \
  -v <scratch>:/scr mio \
  python3 scripts/bench_ros2_genesis_rtf.py --reps 3 --ticks 3000 --rmw rmw_fastrtps_cpp \
  --sensor-columns --append --out /scr/rtf.csv --warmup-commands 20 --note <note> \
  --model cad_backhoe --motion kinematic|dynamic --cameras ego --render-mode deferred \
  --modes direct,lockstep,realtime --ticks-per-command 2      # cad_wl: --model cad_wl --cameras ego
```

**A. カメラありの realtime の overrun の内訳**（50 Hz の指令、ego 640×360 20 Hz。cad_backhoe は deferred、cad_wl は別プロセスの描画ワーカー（`auto`）。値は 3 回の範囲。overrun と遅れはブリッジの一生（約 3390 刻み）で数える）

| | cad_backhoe 運動学的な型 | cad_backhoe 動力学的な型 | cad_wl |
|---|---|---|---|
| RTF / overrun（刻みの %） | 1.000 / 199〜254（5.9〜7.5%） | 1.000 / 210〜325（6.2〜9.6%） | 1.000 / 0〜1 |
| 描いた刻みの overrun / 自分の刻みが 10 ms を超えた overrun | 199〜254 / 172〜225（全部が描いた刻み） | 208〜324 / 185〜307 | 0〜1 / 0 |
| 遅れ p99 / 最大 | 1.4〜2.2 / 4.2〜5.2 ms | 2.1〜2.4 / 4.9〜5.8 ms | 0 / 0〜1.3 ms |
| resync（5 周期以上の遅れ） | 0 | 0 | 0 |
| overrun の刻みの step（平均） | 10.6〜10.9 ms | 10.8〜10.9 ms | （1 回だけ） |
| 　うち vis（姿勢と地形の描き直し） | 3.4〜3.7 | 1.7〜1.9 | – |
| 　うち描画（render_draw） | 3.1〜3.3 | 3.0〜3.3 | – |
| 　うち読み出し（readback） | 2.6〜2.7 | 2.5〜2.7 | – |
| 　うち物理・地形・機械（physics + terrain + machine） | 1.1〜1.2 | 2.4〜2.8 | – |
| 　うち step_other | 0.15〜0.16 | 0.6〜0.7 | – |
| overrun の刻みの bridge / wake | 0.06〜0.07 / 0.10〜0.12 ms | 0.06 / 0.07〜0.13 ms | – |
| 全刻みの step の平均 | 2.6〜2.7 ms | 4.2〜4.4 ms | 3.1〜3.3 ms |
| 画像の取得から publish まで p50 | 60 ms | 60 ms | 30 ms |

- **overrun の刻みは、運動学的な型ではすべて、動力学的な型でもほぼすべて（各回 0〜2 回を除く）がカメラを描いた刻み**（20 Hz なので 5 刻みに 1 回）。その刻みの step が約 10.7 ms で、周期 10 ms を少し超える。運動学的な型では時間の大半がカメラの 3 つ（vis + 描画 + 読み出しで約 9.3〜9.5 ms）。動力学的な型ではカメラの 3 つが約 7.4〜7.9 ms で、残りの多くは物理・地形・機械（2.4〜2.8 ms）。ブリッジ（step の外）は 0.06 ms、wake は 0.1 ms で、ROS 側と GIL の取り合いは主因ではない。
- 遅れは小さい（p99 約 2 ms、最大 6 ms 以下、resync 0）。次の描かない刻み（1〜4 ms）で取り戻すので、RTF 1 は保たれる。
- **同じ処理が realtime では lockstep・直接より遅い**（バックエンドのタイマーの 1 刻みあたりの直接比）。運動学的な型では約 1.6〜3.6 倍（vis 1.6〜1.7、地形 1.7〜1.8、machine 1.9〜2.0、読み出し 3.3〜3.6 倍）、動力学的な型では読み出しが 1.4〜1.5 倍、vis・地形・物理は 1.0〜1.3 倍。運動学的な型の描いた刻みあたり（1 刻みあたりの 5 倍）の読み出し: 直接 0.64〜0.66 ms・lockstep 0.77〜0.78 ms → realtime 2.1〜2.3 ms（動力学的な型: 1.4〜1.5・1.5〜1.6 → 2.2 ms）、vis: 直接 1.9 → realtime 3.1〜3.3 ms。運動学的な型の machine（1 刻み）: 直接 0.18・lockstep 0.21 → realtime 0.35 ms。cad_wl のワーカーの描画も直接 6 ms・lockstep 9.5〜9.9 ms → realtime 19 ms（`render_ms_mean`）。**比べる範囲が違う**: realtime・lockstep の `be_*`（ブリッジの `backend_*_ms_per_tick`）はブリッジの一生（接続の後の準備運転・リセット・止めるときの `flush_render` のタイマーの時間を含む）をそのあいだの刻みの数で割ったもの、直接は時間を測る区間だけ。運動学的な型の差（1.6 倍以上）はこの違いでは説明しにくいと見ているが、分けて確かめてはいない。realtime は 1 周期の多くを眠っているので、CPU・GPU のクロックやキャッシュが下がる、と推定した（確かめていない。WSL2 で CPU の周波数は見ていない）。lockstep で計った描画の時間から realtime の overrun は予想できない。
- 1 刻みが 10 ms の境目にあるため、少しの違い（同じホストのほかの負荷など）で overrun の数が大きく変わる。
- cad_wl は描画が別のプロセスなので、物理のスレッドの描画は 0.1 ms（投げると受けるだけ）。overrun は 0〜1。

**描画の分け方**

- cad_backhoe・cad_dozer・cad_truck の realtime の既定は render_mode `split`（vis・描画・読み出しを別の刻みに分ける。§16.7.3）。
- これらの建機には、cad_wl のような描画のワーカーのプロセスはない。cad_wl では overrun 0（取得から publish まで 30 ms で、cad_backhoe の deferred の 60 ms より短い）。ワーカーにするには、現場の地形と機械の姿勢をワーカーに渡す仕組み（共有メモリ・メッシュの更新）が要る。
- realtime で処理が遅くなる現象（上）は `split` でも残る。

**B. ブリッジの一定の費用（lockstep − 直接、1 指令の step あたり、ms）と 1 回の step の刻みの数**（センサーなし、3 回の範囲）

| 機械 | 刻み / 指令 | 直接の step（平均 / p99） | lockstep の step（平均 / p99） | ブリッジの費用（平均 / p99 の差） | 直接 RTF → lockstep RTF（低下） |
|---|---|---|---|---|---|
| cad_backhoe 運動学的な型 | 1 | 0.47〜0.49 / 0.62〜0.67 | 0.92〜1.01 / 1.18〜1.33 | **0.45〜0.52** / 0.55〜0.68 | 20.4〜21.1 → 9.95〜10.8（48〜51%） |
| cad_backhoe 運動学的な型 | 2（既定） | 0.91〜0.98 / 1.13〜1.23 | 1.44〜1.49 / 1.81〜1.89 | **0.48〜0.53** / 0.65〜0.73 | 20.4〜21.9 → 13.4〜13.9（33〜37%） |
| cad_backhoe 運動学的な型 | 5 | 2.24〜2.36 / 2.77〜3.17 | 2.82〜2.87 / 3.54〜3.68 | **0.50〜0.63** / 0.37〜0.91 | 21.1〜22.3 → 17.4〜17.7（18〜22%） |
| cad_backhoe 動力学的な型 | 2 | 4.74〜4.78 / 5.68〜6.05 | 5.23〜5.26 / 6.73〜6.79 | **0.45〜0.50** / 0.68〜1.11 | 4.18〜4.22 → 3.80〜3.83（9%） |
| cad_dozer 運動学的な型 | 2 | 0.61〜0.64 / 0.84〜0.95 | 1.07〜1.19 / 1.31〜1.54 | **0.44〜0.55** / 0.44〜0.67 | 31.0〜32.9 → 16.8〜18.6（40〜46%） |
| cad_dozer 動力学的な型 | 2 | 3.68〜3.75 / 4.36〜4.73 | 4.21〜4.26 / 5.43〜5.56 | **0.46〜0.58** / 0.83〜1.17 | 5.33〜5.44 → 4.70〜4.75（11〜14%） |
| cad_truck 運動学的な型 | 2 | 0.61〜0.63 / 0.79〜0.83 | 1.08〜1.14 / 1.41〜1.48 | **0.45〜0.53** / 0.58〜0.69 | 31.9〜32.9 → 17.5〜18.5（42〜47%） |
| cad_truck 動力学的な型 | 2 | 3.27（3 回目） / 3.87 | 3.76 / 4.56 | **0.49**（3 回目だけ） / 0.69 | 6.12 → 5.32（13%、3 回目） |

- **ブリッジの費用は機械・運動学的な型か動力学的な型か・1 回の刻みの数によらず、1 回の step あたり約 0.44〜0.63 ms**（平均の差、乱れた cad_truck 動力学的な型を除く全回）。運動学的な型の低下（33〜51%）が大きいのは、直接の 1 刻みが約 0.3〜0.5 ms と軽く、同じ 0.5 ms の割合が大きいため。動力学的な型（1 刻み約 1.6〜2.4 ms）では 9〜14%。§16.7 の割合（運動学的な型 34〜43%、動力学的な cad_backhoe・cad_dozer 9〜12%）と合う。
- カメラありの lockstep では費用が増える: cad_backhoe 運動学的な型 0.90〜0.95 ms、動力学的な型 1.0〜2.8 ms、cad_wl 0.85〜1.04 ms（画像の変換と publish を含む。A の CSV）。
- cad_truck 動力学的な型は、直接の 2 回目で全部の部分（タイマーの全項目）が約 1.6〜1.8 倍遅く、接続も 14 s と長かった。lockstep の 1 回目も全部の部分が約 1.2 倍遅かった（RTF 4.42、ほかの 2 回は 5.19〜5.32）。ほかの負荷と推定（確かめていない）。この 2 行は CSV の `note` の末尾を `-disturbed` にして、**表と範囲から除いた**。lockstep の 2 回目は乱れていないが、そのブリッジの費用の列（−2.0 ms）は乱れた直接の 2 回目を引いたものなので使わない（lockstep の 1 回目の費用 +1.3 ms も同じく使わない）。表の cad_truck 動力学的な型は両方とも乱れのない 3 回目だけ。

**学習の速さのつまみ: 1 回の step の刻みの数**

- lockstep の `step` サービスの `Step.Request.ticks`（ベンチの `--ticks-per-command`、既定 2 = 50 Hz の指令）が、1 回の往復で進める物理の刻みの数。ブリッジの費用は 1 回の往復ごとにかかるので、刻みを増やすと 1 刻みあたりの費用が下がる: cad_backhoe 運動学的な型で 1 刻みあたり 0.47 ms（1 刻み）→ 0.25 ms（2 刻み）→ 0.11 ms（5 刻み）、lockstep の RTF は 10.5 → 13.7 → 17.5（どちらも 3 回の平均）。
- 刻みを増やすと指令の周期が下がる（5 刻み = 20 Hz）。指令の周期は連携先（実機側）と決める操作の周期で、学習の速さのためだけに変えるものではない。既定は変えていない。センサー（カメラ・LiDAR・機械の入出力）があるときは 1 回の step は最大 `MAX_IO_STEP_TICKS`（100）刻み。
- 未計測: センサーありで刻みを変えたとき、動力学的な機械で刻みを変えたとき。
- C++ の前段（`--frontend cpp`、§13.7）では、運動学的な型の cad_backhoe・cad_dozer（2 刻み / 指令）で、ブリッジの費用は C++ 前段 + Python のクライアントで 0.46〜0.64 ms（rclpy 0.46〜0.59 ms とほぼ同じ）、C++ 前段 + C++ のクライアントで 0.27〜0.34 ms。低下は、C++ 前段 + Python のクライアントで cad_backhoe 33〜35%・cad_dozer 40〜47%、C++ 前段 + C++ のクライアントで 22〜33%（cad_backhoe 22〜24%、cad_dozer 31〜33%）で、どれも 10% 以下には届かない。

#### 16.7.3 描画を刻みに分ける: render_mode `split`（realtime の既定）

cad_backhoe・cad_dozer・cad_truck の `SiteConfig.render_mode` には、`deferred` のほかに `split` がある。**ブリッジの `--render-mode auto`（既定）は、これらの建機では realtime なら `split`、lockstep（とベンチの直接）なら `deferred`**（`SITE_RENDER_MODES`、`make_backend` の `render_wait` で分ける）。`--render-mode deferred` / `split` でどちらかに固定できる（これらの建機だけ。ホイールローダーでは `BridgeConfig` と `make_backend` が拒否）。下の計測は、`--render-mode deferred` と `split` を比べたもの。

**刻みの割り振り**（`coaria.backends.split_render`、`camera_ticks.CameraTicks.split_step`。物理 100 Hz・カメラ 20 Hz の例）

| 刻み | deferred | split |
|---|---|---|
| k（カメラの刻み、取得） | vis + 描画 + 前の刻み k−5 の画像の読み出し | vis（姿勢・地形のメッシュ・粒の表示）、カメラの姿勢、描画の節点の同期 |
| k+1 | – | 描画（全カメラ） |
| k+4（次のカメラの刻みの前の刻み） | – | 読み出し（色、深度があれば深度も）。stamp は k |
| k+5 | 刻み k の画像を読み出す | 次の vis |

- 同期と凍結: Genesis 1.5.0 は、ソルバーの状態を描画の節点に写すのを `RasterizerContext.update` だけで行う（`Camera.render` が描く前に呼ぶ。強制されたとき、またはシミュレーションの刻みの数が進んだとき）。split は刻み k に `update(force_render=True)` を呼んで写し、刻み k+1 の描画の間は `update` を何もしないようにする（`split_render.frozen()`）。地形のタイル・荷のメッシュ（`marker_inplace`）、粒の表示（`EntityVisibility`）、カメラの節点（`Camera.set_pose`）は vis が節点に直接書く。だから刻み k+1 の物理（動力学的な機械の `scene.step()`、粒、粒子）は描画に写らない。
- 読み出しは、次のカメラの刻みの前の刻み（周期が 3 刻み以下なら描画の次の刻み）に行う。もう一度描く前には必ず読む（`step` も `flush_render` も、読み出し → 描画の順）。
- stamp・epoch・sequence・フレームの数は deferred と同じ（取得の刻みの時刻）。画像の渡しが 5 刻み後から 4 刻み後になる（20 Hz）。lockstep の要求の応答の中で見える画像の刻みも 1 つ早くなる。
- リセット: 同期だけして描いていない画像は、deferred の読み出していない画像と同じく捨てて `render_discarded` / `reset_dropped` に数える。`flush_render` は、描いたものを先に読み、それから同期だけしたものを描いて読む。カメラの周期が 1 刻み（`camera_hz` = 物理の周期）だと両方がある（最後の刻みに描いたものと、同期したもの）: `SiteJointBackend.flush_render` は 1 回目の読み出しの画像を、2 回目で `frames` が上書きされる前に渡す（`take`）。`SiteSimulator.flush_render` を直接呼んで `take` を渡さないときは、1 回目の画像を `render_discarded` に数える。シーンを作るときの最初の描画と `render_now`（リセットの画像）は、3 つをその場で行う（リセットの後とシーンを作るときは残りがない。途中で呼ぶと、残りを読んでから今の画像で上書きするので `render_discarded` に数える）。
- 周期 1・2 刻みでの flush とリセット（cad_backhoe・cad_dozer・cad_truck、本物の描画と読み出し）は `tests/test_site_split_render.py` で確かめる（`--camera-hz 100` の lockstep のリセットは Docker の `test_backhoe_split_camera_every_tick_lockstep_reset`）。`flush_render` は、描いたものを先に読んでから、同期だけしたものを描いて読む。下の計測（周期 5 刻み、20 Hz）では `flush_render` で 2 回読むことはない。
- 制限: 画面の viewer なし（deferred と同じ）、ラスタライザーだけ（レイトレーサーは拒否）。1 回の `SiteSimulator.step(ticks)` を 1 つの「刻み」として数える（ブリッジ・`SiteJointBackend` は 1 刻みずつ呼ぶ）。
- タイマーの意味: split では、vis に節点の同期（deferred では描画に入っていた）が入る。`render_draw` はその分小さい。合計で比べること。

**画像の一致**（Docker なし、Genesis 1.5.0、WSL の GPU）: cad_backhoe、ego 640×360、500 刻み（走行と旋回・ブームを 100 刻みごとに反転、粒のプールは素材の既定）で、deferred と split の全フレームの sha256 を比べた。

| 条件 | フレーム（stamp） | 一致 | 集約の sha256（先頭 16 桁、両モード同じ） |
|---|---|---|---|
| 運動学的な型 | 101 | 101 / 101（違う画像 101） | `0eaf924586841892` |
| 運動学的な型 + 深度 | 202（色 101 + 深度 101） | 202 / 202 | `6f2a24ccdd074282` |
| 動力学的な型 | 101 | 101 / 101 | `d922f531d5fbf4b3` |
| 動力学的な型 + 深度 | 202 | 202 / 202 | `bb7c2ac8884e2347` |

- 最後の関節の位置も一致（描画は物理を変えない）。
- 凍結の確かめ（`tests/test_site_split_render.py`）: vis の後に機械の姿勢を変えて `scene.step()` しても、描いた画像は deferred の同じ刻みと一致する。凍結を外すと違う画像になる（試験が古い描画を見分けられること）。

**計測**: `coaria:ros2-mio` と WSL の GPU のオーバーレイ、物理は CPU、Fast DDS、WSL2、平地、3000 刻み、`--warmup-commands 20`、`--ticks-per-command 2`、ego 640×360 20 Hz、cad_backhoe。各条件 3 回。**1 回ずつ新しいコンテナで、3 回の中で deferred と split を交互に**回した（深度なしと深度ありは見出しが違うので別のセッション。どちらもほかの計測と重ねずに続けて実行）。生データ: [bench/ros2_bridge_genesis_rtf_site_split.csv](bench/ros2_bridge_genesis_rtf_site_split.csv)（深度なし）、[bench/ros2_bridge_genesis_rtf_site_split_depth.csv](bench/ros2_bridge_genesis_rtf_site_split_depth.csv)（`--depth-cameras ego`）。表は `note` が `laneA2b-<運動モデル>-<async|split>-depth<no|yes>-r<回>` の行。`note` の `async` は deferred の行（`--render-mode deferred` と同じ）。`laneA2-…` は別のセッションの行（`splitk2` は読み出しを k+2 にした試し）。

```
docker compose -f docker/compose.ros2-mio.yaml -f docker/compose.ros2-mio.wsl.yaml run --rm -T \
  -v <scratch>:/scr mio \
  python3 scripts/bench_ros2_genesis_rtf.py --reps 1 --ticks 3000 --rmw rmw_fastrtps_cpp \
  --sensor-columns --append --out /scr/<csv> --warmup-commands 20 --note <note> \
  --model cad_backhoe --motion kinematic|dynamic --cameras ego --camera-res 640x360 \
  [--depth-cameras ego] --render-mode deferred|split --modes lockstep,realtime --ticks-per-command 2
```

**A. realtime**（3 回の範囲。overrun と遅れはブリッジの一生、約 3390 刻み）

| 条件 | overrun（刻みの %） deferred → split | 遅れ p99 / 最大 [ms] deferred → split | 取得から publish まで p50 [ms] deferred → split |
|---|---|---|---|
| 運動学的な型 | 185〜280（5.5〜8.3%）→ **0〜1**（0〜0.03%） | 1.6〜1.9 / 4.5〜11.0 → 0 / 0〜1.7 | 60 → 44 |
| 動力学的な型 | 165〜194（4.9〜5.7%）→ **0〜1** | 1.6〜1.8 / 3.8〜5.7 → 0 / 0〜0.2 | 60 → 45 |
| 運動学的な型 + 深度 | 650〜655（19.2〜19.3%）→ **10〜19**（0.3〜0.6%） | 4.7〜5.2 / 8.4〜9.7 → 0 / 1.2〜4.2 | 63 → 47 |
| 動力学的な型 + 深度 | 686〜696（20.2〜20.5%）→ **40〜52**（1.2〜1.5%） | 4.8〜5.6 / 9.1〜12.6 → 0.1〜0.4 / 3.4〜6.7 | 64 → 48 |

- 全条件で RTF 1.000、resync 0、画像の上書き・キューのあふれ 0、深度の欠け 0。publish の数はブリッジの一生の刻みの数で決まる（ほぼ全部 678。運動学的な型 + 深度の split の 2 回目だけ 3423 刻みで 684）。
- 深度ありで残る overrun は、ほぼ読み出しの刻み（overrun の刻みの内訳で読み出しが 6.2〜9.7 ms）。深度の blit と `glReadPixels` が 1 刻みに収まりきらない。この表の深度ありの split は、深度の読み出しを 1 刻み前に分けない形で測った値。深度を分ける形の値は §16.7.4。

**B. lockstep（pace なし）の RTF**（3 回の範囲）

| 条件 | deferred | split | 差（中央どうし） |
|---|---|---|---|
| 運動学的な型 | 4.35〜5.10 | 4.88〜5.00 | 範囲が重なる |
| 動力学的な型 | 2.54〜2.55 | 2.41〜2.46 | 約 −4% |
| 運動学的な型 + 深度 | 4.00〜4.23 | 3.61〜3.75 | 約 −12% |
| 動力学的な型 + 深度 | 2.16〜2.23 | 2.12〜2.13 | 約 −3% |

- split の lockstep は少し遅い（深度ありの運動学的な型で約 −12%、中央どうし）。カメラのタイマーの和（vis + render_draw + readback の 1 刻みあたり）は、運動学的な型で deferred 1.04〜1.10 → split 1.07〜1.10 ms、動力学的な型で 1.13〜1.14 → 1.20〜1.25 ms、運動学的な型 + 深度で 1.38〜1.45 → 1.65〜1.72 ms、動力学的な型 + 深度で 1.56〜1.60 → 1.68 ms。lockstep の刻みは 1〜2 ms と短いので、k+4 でも描いてから数 ms しか経たず、読み出しが待つと推定した（確かめていない）。GL のコンテキストを 1 つのカメラの周期に 1 回でなく 2 回（描画と読み出し）掴むことも差の候補（分けて計っていない）。
- lockstep で画像が失われないこと、stamp・sequence が同じことは `tests/test_ros2_site_sensors_genesis.py`（split の 2 件と、周期 1 刻みの lockstep のリセットの 1 件）で確かめた。

**判断**

- realtime では split が全条件で良い（overrun は深度なしで 0〜1、深度ありで 19〜21% → 0.3〜1.5%、publish まで 15 ms 短い）。画像は deferred と同じ（ビット単位）。
- lockstep では split が同じか少し遅い（中央どうしで −0〜−12%）。したがって「どの場合も良い」とは言えない。
- 既定: ブリッジの `auto` は、cad_backhoe・cad_dozer・cad_truck では **realtime なら split、lockstep なら deferred**（`SITE_RENDER_MODES` をモードで分ける）。画像・stamp は同じなので、学習の記録（lockstep）は変わらない。Genesis 1.5.0 の内部（`RasterizerContext.update`）への依存は realtime の既定の経路に入る（Genesis の版を上げるときは `tests/test_site_split_render.py` の凍結の試験で確かめる）。
- 未計測: cad_dozer・cad_truck、カメラ 2 台以上、640×360 以外の解像度、ネイティブの Linux、CycloneDDS、周期 2〜3 刻み（50・33.3 Hz）の realtime（読み出しは描画の次の刻み。周期 1・2 刻みはホストの試験で順番と flush・リセットだけ確かめた）。ブリッジの `camera_hz` は物理の周期を割り切る値だけ（30 Hz は拒否）。`SiteConfig` を直接使うときは周期を `physics_hz // camera_hz` 刻みに切り捨てる（30 Hz は 3 刻み = 33.3 Hz）。

#### 16.7.4 深度の読み出しを 1 刻み前に分ける

§16.7.3 で残る深度ありの realtime の overrun（読み出しの刻み）を減らすため、split は深度カメラがあるとき読み出しを 2 つに分ける。読み出しの前の刻み（20 Hz で k + 3）に色と深度の blit と深度の読み出し（`deferred_readback.prefetch_depth`）を行い、k + 4 は色だけを読む。画像・stamp・枚数は変わらない（`tests/test_site_split_render.py`、deferred とビット単位で同じ。深度を読んだ直後の flush とリセットも確かめた）。深度なしと `deferred` は変わらない。

**どこに時間がかかるか**（ホスト、Genesis 1.5.0、WSL の GPU、cad_backhoe 運動学的な型、ego 640×360 20 Hz、1000 刻み、各 1 回。生データは残していない）

| 条件 | GPU を待つ（`glFinish`）[ms/フレーム] | 転送（`glReadPixels`）[ms/フレーム] |
|---|---|---|
| 深度なし、歩調なし（lockstep 相当） | 0.2〜0.5 | 0.7〜1.0 |
| 深度なし、10 ms の歩調（sleep / busy-wait） | 0.3 | 1.8〜2.3 |
| 深度あり、歩調なし | 0.2〜0.7 | 2.1〜3.1 |
| 深度あり、10 ms の歩調 | 0.3 | 5.1〜6.3 |

- 待つ時間は小さく、ほとんどが転送。転送は歩調を合わせると 2〜3 倍に延びた。busy-wait にしても延びたので、CPU のアイドルが原因ではない（GPU のクロックか WSL の経路と推定、確かめていない）。
- ホストの同じ歩調で深度を k + 3 に分けたときの 1 フレームあたりの時間は、深度の半分（blit と深度の読み出し）が 3.7〜4.2 ms、色の読み出しが 1.7〜1.9 ms（歩調あり）。

**計測**（ブリッジ）: `coaria:ros2-mio`、WSL の GPU、Fast DDS、平地、3000 刻み、`--warmup-commands 20`、`--ticks-per-command 2`、cad_backhoe、ego 640×360 20 Hz + `--depth-cameras ego`、`--render-mode split`、`--modes lockstep,realtime`。各条件 3 回、1 回ずつ新しいコンテナ。生データ: [bench/ros2_bridge_genesis_rtf_site_split_prefetch.csv](bench/ros2_bridge_genesis_rtf_site_split_prefetch.csv)（表は `note` が `dpre-<運動モデル>-branch-r<回>` の行）。

| 条件 | realtime の overrun | 取得から publish まで p50 [ms] | lockstep の RTF |
|---|---|---|---|
| 運動学的な型 + 深度 | 1〜8（0.03〜0.24%） | 43 | 3.28〜3.55 |
| 動力学的な型 + 深度 | 40〜97（1.2〜2.9%） | 45〜46 | 1.83〜2.01 |

- 深度の欠け 0、画像の上書き・キューのあふれ 0。動力学的な型の 2 回目は、1 回だけ 131 ms の遅れがあり、resync 2、publish 673 だった（ほかの負荷か分からない。ほかの回は 678）。
- 動力学的な型で残る overrun は読み出しの刻みで起きる（overrun の刻みの内訳の平均: 読み出し 3.7〜5.8 ms、地形 2.5〜2.9 ms、物理 1.3 ms）。深度の刻み（k + 3）と色の刻み（k + 4）は同じ「読み出し」のタイマーに入るので、この CSV ではどちらか分けられない。ホストでは深度の半分のほうが長かった（上）ので、深度の刻みの可能性が高いと推定している（確かめていない）。

**lockstep で split が少し遅い理由**（§16.7.3 B の残り）

- 待つ時間ではなかった。ホストで読み出しを描画の 3・4・5 刻み後に動かしても、合計（1 刻みの壁時計時間）は一定の向きに変わらなかった（深度なし 1.81〜1.95 ms、深度あり 2.19〜2.47 ms。3 つのセッションの各 1 回を合わせた範囲）。
- 差はフレームあたりの GL のコンテキストの持ち替えの回数にある。deferred は 1 回、split は 2 回（描画と読み出し）。コンテキストを放す処理は WSL2 で約 0.7 ms かかる（`gl_context`）。放さない実験では split の描画がフレームあたり約 0.3 ms 短くなり、lockstep の差は 1 刻みあたり約 +5〜12% から約 +5% になった（深度なし 1.66 → 1.75 ms、深度あり 2.00 → 2.10 ms）。残りの差（1 刻みあたり約 0.1 ms、フレームあたり約 0.5 ms）の原因は分からない。
- コンテキストを放さない方式は採らない。GL を使うスレッドが 1 つでない（接続は main、realtime は物理のスレッド、lockstep は executor のスレッド）ので、ほかのスレッドがコンテキストを持てなくなる。lockstep の既定は deferred のまま。
- 深度ありの split では、深度を読む刻みでもう 1 回持ち替える（フレームあたり 3 回）。realtime ではその刻みに余裕がある。
- 未計測: カメラ 2 台以上、cad_dozer・cad_truck、深度なしの計測（深度なしの経路は §16.7.3 と同じ）、ネイティブの Linux。

## 17. LiDAR と、cad_backhoe・cad_dozer・cad_truck のセンサー

点群の形、時刻の約束、frame の名前は連携先（実機側）と合意するまで暫定です。

### 17.1 動かし方

```bash
# ホイールローダー、lockstep、屋根の LiDAR（coaria_io_msgs が要るので ros2-mio）
scripts/ros2_machine_io.sh shell                       # この中で:
python3 -m coaria.adapters.ros2.bridge --backend genesis --model cad_wl --mode ros2_lockstep \
    --lidars roof --lidar-hz 10 --lidar-pattern generic16 --publish-tf-static
# cad_backhoe: カメラと LiDAR（render_mode auto は realtime なら split、lockstep なら deferred）
... --model cad_backhoe --joint-converter sample_skid_drive --cameras ego --lidars roof
```

- `--lidars`: `LIDAR_MOUNTS` の名前（`roof`。cad_wl だけ 2 台目の `rear` もあり、`--lidars roof,rear`）。対象は cad_wl・cad_backhoe・cad_backhoe20・cad_dozer・cad_truck（手元の機械モデルは対象外）。
- `--lidar-hz`: 物理の周期を割り切り、10 以下（3D LiDAR のスキャン周期は最大 10 Hz。既定 10）。`--lidar-pattern`: `generic16`（16 ch、−15〜15°、水平 1024、0.5〜100 m、既定）か `generic32`（32 ch、−22.5〜22.5°）。
- `--frontend cpp` は LiDAR を拒否する（exit 2）。複数台（fleet）は対象外。

### 17.2 トピック

| 名前 | 型 | QoS |
|---|---|---|
| `/<m>/sensors/lidar/<name>` | `sensor_msgs/PointCloud2`（x y z intensity の float32、16 バイト/点、height 1、並びなし、`frame_id = lidar_<name>`。`--lidar-fields xyzirt` で ring・time を足して 22 バイト/点） | realtime: best effort、keep last 1。lockstep: reliable、depth = 2 × 最大の step の点群の数 |
| `/<m>/sensors/lidar/<name>/frame_info` | `coaria_io_msgs/SensorFrameInfo`（epoch ごとの sequence） | 同上 |
| `/<m>/sensors/sync` | `coaria_io_msgs/SensorSync` | lockstep。累計に `lidar_<name>` が入る（カメラがなくても出す） |

- stamp は**スキャンを撃った刻みのシミュレーション時刻**（取得時刻）。点は LiDAR の座標系（REP-103）。intensity は入射角と距離だけのモデル（0〜1、材料のラベルは使わない）。
- 取付（`coaria.robots.lidar_mounts`、どれも公開のモデルの寸法から決めた仮の値で、実機の取付ではない）: 各機種の `roof` はキャブの屋根の 0.15 m 上で水平。cad_wl の `rear` は後フレームの後端、base link（後車軸の中心）から (-1.9, 0, 1.25)、水平。フードの後端（x -1.7、高さ 1.16）の後ろ、カウンターウェイトの上面（0.6）から 0.65 m の仮想の台の上（地面から 2.05 m）。公開のメッシュに縦のレイを当てて決めた。2 台の LiDAR の例として、例のリマップ表 `wl_example_names` では `roof` を `/wl/top_lidar/cloud`、`rear` を `/wl/back_lidar/cloud` に付け替える（opt-in、名前は一般的な例で暫定。docs/machine_io.md §7.3）。frame は `lidar_roof`・`lidar_rear` のまま。2 台はそれぞれの worker（lockstep は物理のスレッドで続けて）でスキャンし、同期の印には `lidar_roof`・`lidar_rear` が別々に入る。
- `--publish-tf-static`: ホイールローダーは `rear_body` → `lidar_roof`（cad_wl は約（1.05, 0, 3.57）。cad_wl の `rear` は `rear_body` → `lidar_rear`（-1.9, 0, 2.05））、cad_backhoe は `swing_link` → `lidar_roof`（0.35, 0.40, 1.94）、cad_dozer・cad_truck は `base_link` → `lidar_roof`。カメラと同じ 1 通のメッセージに入る。cad_backhoe の `swing_link` を `base_link` につなぐには `joint_states` と URDF が要る。
- `bridge_status` に LiDAR の数（published、skipped、drain/reset の dropped、stale）と `lidar_fields`。
- **`--lidar-fields xyzi|xyzirt`**（暫定。既定 `xyzi` は 16 バイト/点）: `xyzirt` は Velodyne 風に x y z intensity（float32、オフセット 0 / 4 / 8 / 12 はそのまま）の後ろに `ring`（UINT16、オフセット 16、パターンのチャンネル番号 0〜channels−1、仰角の低い順）と `time`（FLOAT32、オフセット 18、`header.stamp` = スキャンの始まりからの秒）を足し、詰めて `point_step` 22。`time` = 方位の番号 k（+x から反時計回り）/ n_azimuth × (1 / lidar_hz)。**スキャン全体は 1 つの姿勢で撃つ**ので、`time` は名目の値で、回転中の機械の動き（モーションスキュー）は点に入っていない（デスキューしても何も変わらない）。読み手は `sc.pointcloud2_points` / `sc.pointcloud2_ring_time`（どちらの形も検査する）。連携先（実機側）と合意するまで暫定（方位の向き・時刻の起点・詰め方を含む）。
- **`--lidar-objects off|scene|all`**（opt-in、Genesis だけ。既定 `off` は地形だけ）: `scene` は剛体の粒（体積の等しい球）と、ホイールローダーの `--scenario truck_loading` ではトラック（車台・キャブ・荷台と、荷台の積荷の高さ場）、`all` はそれに自分の機械のリンクを足す。機械とトラックは、描画と同じ表示用（visual）の三角形メッシュで当てる（下）。LiDAR の刻みに物理のスレッドで姿勢のスナップショットを取り、地形と物体の近いほうを返す。実機と同じく自分の機械が写って地面の一部を隠し、rmin（0.5 m）より近い物体はビームをふさぐ。姿勢は描くためだけで Observation には入らない。`bridge_status` に `lidar_objects` と `lidar_objects_ms_mean`。Mock は拒否する。
- **機械とトラックのメッシュ**（`--lidar-objects scene|all` のとき）: 自分の機械のリンクとトラックを、描画と同じ表示用（visual）の三角形メッシュで当てる（collision のないシリンダー・ロッドも写る、バケットの中が空く、車輪が丸い）。光線の計算は numba（`[sim]` に `numba==0.68.1` として書いてある。`coaria:ros2-genesis` などのイメージは `[sim]` を入れる）。numba が import できないときは NumPy で計算し、警告を 1 回出す。NumPy では 1 スキャン 85〜485 ms かかり、10 Hz に収まらない（[lidar_viz.ja.md](lidar_viz.ja.md) §5.3）。`COARIA_LIDAR_MESH_KERNEL=numpy` で NumPy を強制できる。`bridge_status` に `lidar_mesh_kernel`（`--lidar-objects` が `off` 以外のとき）。

### 17.3 いつ・どこで撃つか

- `tick % (physics_hz / lidar_hz) == 0` の刻みで撃つ。レイの行進は numba のカーネルで計算する。numba がないときに使う NumPy の実装と、距離は同じになる（`terrain/raycast.py`）。
- lockstep: スキャンは**物理のスレッドでその刻みのうちに**行う（`LidarWorker(inline=True)`、別スレッドなし）。1 枚も落とさない。点群はその刻みの `step` で渡るので、step の最後の刻みのスキャンもその step の同期の印に入る。リセット・停止の tail に LiDAR の点群は残らない（`lidar_tail_published` は 0）。
- realtime: 別スレッド。物理のスレッドは高さのコピーと姿勢を渡すだけ（1 回 0.07〜0.15 ms）。ワーカーが忙しければその刻みを飛ばして数える（`lidar_skipped`）。物理は待たない。
- リセット・停止: 実行中のスキャン（realtime）を待って、その epoch のまま出してから同期の印を出す。リセットの直後の t = 0 のスキャンは撃たない。
- `bridge_status` / `lidar_stats` の `lidar_capture_ms_mean`（物理のスレッドの LiDAR の刻み 1 回。lockstep はスキャンを含む）と `lidar_scan_ms_mean`（スキャン 1 回の wall 時間）。
- モデル: 地形の面は、セル中心の高さの双線形補間（表示のメッシュと同じ面）。グリッドの側面は中身の詰まった壁として当たる。当たらずにグリッドを出たレイは、外の平らな地面（`ground_level`）で返る（幻の壁はできない）。`rmin` より近くで遮られたビームは点を返さない。intensity = clip(cos(入射角), 0, 1) × min(1, (10 m / r)²)。距離の雑音は既定で 0（決定的）。`noise_std` と `rng` を渡すと正規雑音を足す。取り付けの `rpy_deg` は R = Rz·Ry·Rx（URDF・カメラと同じ）。

**見えないもの**（既知の制約）: 既定（`--lidar-objects off`）では機械自身とほかの機械、トラックの荷台と積荷、剛体の粒、オーバーハング。地形のグリッドの外は平らな地面（`ground_level`）だけ。`scene` / `all` ではトラック・積荷・粒・自分の機械が写る。機械とトラックは描画と同じ三角形、粒は球、積荷は高さ場。ほかの機械・オーバーハング・粒子は見えない。Genesis の `Raycaster` は T0 の地形に当たらないので使っていない。

### 17.4 cad_backhoe・cad_dozer・cad_truck のカメラ・`joint_states`・リセット

- カメラ: `--cameras ego` など（`SiteSimulator` のプリセット）。これらの建機には別プロセスの描画ワーカーがないので、描画は物理のスレッド。ブリッジの `auto`（既定）はこれらの建機では realtime なら `split`（vis・描画・読み出しを別の刻みに分ける、§16.7.3）、lockstep なら `deferred`（読み出しを次のカメラの刻みに回す）。画像・stamp は同じ。`--render-mode deferred` / `split` で固定できる。`sync` は lockstep だけ。`/tf_static` は ego だけ（`swing_link` または `base_link` → `camera_ego_optical`）。
- `joint_states`: 作業の関節だけ（cad_backhoe は `swing_joint`・`boom_joint`・`arm_joint`・`bucket_joint`）。走行は `feedback` の `<drive>_velocity`。シミュレーションの真の関節角で、実機のセンサーの代わりではない。`--no-joint-states` で止める。
- リセット: `/<m>/reset` が届く。epoch + 1、`/clock` 0、前の epoch の画像・点群は出ない。リセットは t = 0 の画像を 1 枚描く。
- 運動学的な型の機械に LiDAR だけを載せても Genesis のシーンは作らない（接続 0.0 s。カメラがあると 6.9 s）。

### 17.5 テスト

| ファイル | 場所 | 内容 |
|---|---|---|
| `tests/test_lidar_raycast.py`・`test_lidar_model.py`・`test_lidar_worker.py` | ホスト | 総当たりとの比較、側面・rmin・グリッドの外の平面（幻の壁がないこと）、パターン、取り付け、ワーカーの待ち・飛ばし・リセット、inline（lockstep）のスキャン |
| `tests/test_lidar_backends.py`・`test_site_camera_drain.py` | ホスト（Genesis） | ホイールローダー・cad_backhoe・cad_dozer・cad_truck の LiDAR の口、これらの建機のカメラの受け渡し、リセット、inline とスレッドの lockstep の点群がビット単位で同じこと。物体: cad_backhoe が自分のブーム・バケットを、cad_wl が上げたバケットとトラックを見ること（メッシュ）、メッシュの姿勢が描画する Genesis のリンクと一致すること |
| `tests/test_ros2_lidar.py`・`test_ros2_lidar_buffers.py` | `coaria:ros2-mio`（Mock） | トピック・QoS・同期の印・tail・リセット・`cpp` の拒否・PointCloud2 の形（既定 16 バイト、`xyzirt` の 22 バイトと ring・time） |
| `tests/test_lidar_objects.py` | ホスト | 物体（`--lidar-objects`）: レイと箱・球・枠付きの高さ場、粗い選別と総当たりの一致、地形との近いほう、物体なしでビット単位で同じ、rmin、URDF の関節からのリンクの姿勢 |
| `tests/test_ros2_lidar_genesis.py` | `coaria:ros2-mio`（Genesis） | cad_wl の lockstep で全スキャン（stamp の間隔、sequence、同期の数）、平面の当てはめ、`/tf_static`、リセット。realtime の最新優先。`xyzirt` の ring・time が点の向きと合うこと。`--lidar-objects all` の積込みの配置でトラックが写ること（`off` では写らない） |
| `tests/test_ros2_topic_map_genesis.py` | `coaria:ros2-mio`（Genesis） | cad_wl の LiDAR 2 台（`roof`・`rear`）と `cad_wl_multi_sensor` をリマップ表 `wl_example_names` の下で。両方の点群が例の表の先の名前で届き、stamp は取得時刻、frame_id が別々、平地の高さが取付と合うこと、`/tf_static` の `lidar_rear` |
| `tests/test_ros2_site_sensors_genesis.py` | `coaria:ros2-mio`（Genesis） | cad_backhoe（動力学的な型・運動学的な型）のカメラ・LiDAR・`joint_states`・`/tf_static`・リセット。cad_dozer・cad_truck の LiDAR だけでシーンを作らないこと。これらの建機のセンサーセット: 全センサーの数・GNSS とエンコーダーの誤差・/tf_static に自己変換がないこと・reset で epoch ごとに数え直すこと |

e2e のテストのカメラは llvmpipe（`--wsl-gpu` なし）で動かした。

### 17.6 計測（各 3 回、目安）

`coaria:ros2-mio` と WSL の GPU のオーバーレイ、物理は CPU、Fast DDS。realtime は 50 Hz の指令で 30 s。

| 条件 | RTF | overrun（30 s） | 備考 |
|---|---|---|---|
| cad_backhoe realtime、なし / LiDAR | 1.000 | 0〜1 | 運動学的な型・動力学的な型とも |
| cad_backhoe realtime、ego カメラ（`--render-mode deferred`） | 1.000 | **132〜239** | 刻みの 4〜8 %。画像 19.9 Hz、取得から publish まで p50 約 60 ms |

- 1 スキャン（ホスト CPU）: cad_backhoe で generic16 1.6 ms、generic32 6.1 ms。
- lockstep のスキャンは物理のスレッドで行う（§17.3）。LiDAR なしとの比（3 回、50 Hz の指令、平地、generic16）: cad_backhoe 運動学的な型 **10.7〜10.9**（なし 13.4〜13.8。−20〜−21%）、cad_backhoe 動力学的な型 **3.49〜3.51**（なし 3.81〜3.86。−8〜−9%）。スキャン 1 回は物理のスレッドで 1.5〜2.0 ms。点群は全回 304 枚、落ち 0、tail 0。生データ [bench/ros2_bridge_genesis_rtf_lidar_inline.csv](bench/ros2_bridge_genesis_rtf_lidar_inline.csv)（表は `note` が `branch-` で始まる行）。
- **物体（`--lidar-objects all`）**: メッシュでの RTF は、ROS なしの直接経路で [lidar_viz.ja.md](lidar_viz.ja.md) §5.3 に載せた（どれも 1 以上）。ブリッジを通した計測はしていない。
- 未計測: ブリッジを通した `--lidar-objects all` の RTF、cad_wl の LiDAR ありの RTF、100 Hz の指令、カメラと LiDAR の同時、CycloneDDS、ネイティブの Linux。cad_backhoe・cad_dozer・cad_truck の遅れと lockstep は §16.7。

## 18. 深度画像

カメラごとに任意で、既定ではなにも変わらない（トピックも、描画の呼び方も）。

### 18.1 動かし方

```bash
python3 -m coaria.adapters.ros2.bridge --backend genesis --mode ros2_lockstep \
    --cameras ego --depth-cameras ego --camera-res 640x360
```

| オプション | 既定 | 意味 |
|---|---|---|
| `--depth-cameras` | なし | カンマ区切り。`--cameras` の部分集合（そうでなければ終了コード 2）。Mock は合成（1 m + tick × 0.01 m、上の 4 分の 1 の行は +inf） |

- ホイールローダー（`--render-mode auto` = 描画のワーカー、`sync`）と cad_backhoe・cad_dozer・cad_truck（`auto` = realtime は split、lockstep は deferred の読み戻し、`sync`）の両方。
- ラスタライザーで supersample 1 のときだけ（`fast`、`balanced`）。レイトレーサーと supersample の上書きは拒否する（fail closed）。

### 18.2 トピックと値

| 名前 | 型 | QoS |
|---|---|---|
| `/<m>/sensors/camera/<cam>/depth` | `sensor_msgs/Image`（32FC1、step = 4 × 幅、little endian） | 同じカメラの `image_raw` と同じ |

- header は同じカメラの `image_raw` と同じ（stamp = **取得時刻**、frame_id = `camera_<cam>_optical`）。`camera_info`・`frame_info`（epoch、sequence）は 1 枚に 1 回で、深度と色で共通。`sensors/sync` の数も色の枚数のまま（深度の枚数は同じ）。
- 値: m、**光軸方向の距離（z、REP-118）**。光線の長さではない（光線の長さ = z × |K⁻¹[u+0.5, v+0.5, 1]|）。何も描かれていない画素（遠方の面 600 m まで何もない）は **+inf**。NaN は使わない。近い面は 0.1 m。景色（`scenery`）があるときは遠くの景色の面に当たるので、+inf がほとんど出ないこともある。
- 高さ場の LiDAR と違い、描いたものはすべて写る（機械自身・バケット・トラック・岩・景色）。
- カメラモデル（雑音・ぼけ・周辺減光・JPEG）は通さない。深度センサーの雑音・欠けも模していない（下流で足す）。

### 18.3 受け渡し

- 色と同じ描画の、同じ読み戻しで読む（Genesis 1.5.0 では描き足しはなく、深度バッファの blit と `glReadPixels` と線形化が増える）。deferred では深度も次のカメラの刻みで読む。
- Backend の `drain_frames()` に、色の `SensorFrame` の直後に同じ名前・stamp・frame_id の深度（encoding `32FC1`）を入れる。`observe().sensors` には入れない。ブリッジの `CameraOut` が色の項目に付け、色の直後に `depth` を publish する。数: `bridge_status` の `depth_published`、`depth_missing`（色に深度が付かない）、`depth_orphaned`（色が落ちて深度だけ来た）、`depth_convert_ms_mean`、`depth_publish_ms_mean`。lockstep で `depth_missing` か `depth_orphaned` が出たら ERROR。
- コピー（ゼロコピーではない）: Genesis の深度 → 新しい float32 の配列（`depth_from_render`、必ずコピー）→（ホイールローダーの描画のワーカー: 共有メモリ → `poll()` の新しい配列）→ `Image.data`（1 回）→ rclpy のシリアライズ。

### 18.4 テスト

| ファイル | 場所 | 内容 |
|---|---|---|
| `tests/test_depth_camera.py` | ホストとコンテナ | 変換（float32 のコピー、+inf、NaN なし、バッファを使い回されても変わらない）、拒否、`BridgeConfig` の検査、`CameraOut` の組み合わせ（落ち・欠けの数）、Mock の受け渡し、`CameraPipeline` / `CameraFrames`（偽のカメラ）、32FC1 のメッセージの往復 |
| `tests/test_ros2_sensors.py`（深度の 7 件） | `coaria:ros2-mio`（Mock） | lockstep の 1 tick × 100 と 100 tick × 1 で 21 枚を失わない、header が `image_raw`・`camera_info` と同じ、値、realtime。drain から深度か色を落とす Mock で、lockstep は `bridge_status` が ERROR（`depth_missing` / `depth_orphaned` > 0）、realtime は数えるだけで ERROR にしない |
| `tests/test_genesis_depth_camera.py` | ホスト（Genesis） | cad_wl の sync / deferred / async で同じ深度（ビット単位、10 枚中 10 枚）、色の直後、別の配列。T0 の高さ場への光線の計算（`tests/depth_geometry.py`）との一致。cad_backhoe の sync と deferred（5 枚中 5 枚）と幾何 |
| `tests/test_ros2_sensors_genesis.py`（深度の 1 件） | `coaria:ros2-mio`（Genesis、`--wsl-gpu`） | cad_wl 平地、lockstep、async のワーカー: header・`camera_info`・`frame_info` が同じ、高さ場との一致、直接経路と同じ深度（10 枚中 10 枚） |
| `tests/test_ros2_site_sensors_genesis.py`（深度の 1 件） | 同上 | cad_backhoe 運動学的な型、deferred: header が同じ、高さ場との一致 |

幾何の検査: カメラの姿勢と地形はテストの側でシミュレータから読む（出してはいない）。地形に当たる画素のうち、|深度 − 光線の計算| ≤ 0.15 m + 3% の割合（`match`）と、それより遠い割合（`behind`、地形の向こうが見えている）を数える。機械・岩は手前に写るので `nearer` になる。

幾何の検査の結果（Docker なしとコンテナで各 1 回）: cad_backhoe の ego で `match` 0.92・`behind` 0。

### 18.5 計測（各 3 回、同じセッション、目安）

`coaria:ros2-mio` と WSL の GPU のオーバーレイ（Mesa D3D12）、物理は CPU、Fast DDS。ego カメラ 640×360、20 Hz、`fast`、`--scenario flat`、50 Hz の指令（`--ticks-per-command 2`）、3000 tick（realtime は 30 s）。各 rep で、機械ごとに「深度なし → あり」を回した（ほかの仕事と重ねていない）。クライアントは深度のトピックも購読して数える。生データ [bench/ros2_bridge_genesis_rtf_depth.csv](bench/ros2_bridge_genesis_rtf_depth.csv)（18 行、`note` = `S4-<機械>-<depth|nodepth>-r<回>`）。

コマンド（1 回分）:

```bash
docker compose -f docker/compose.ros2-mio.yaml -f docker/compose.ros2-mio.wsl.yaml run --rm \
  -v <scratch>:/scr mio python3 scripts/bench_ros2_genesis_rtf.py \
  --reps 1 --ticks 3000 --rmw rmw_fastrtps_cpp --modes direct,lockstep,realtime --cameras ego \
  --camera-res 640x360 --sensor-columns --append --scenario flat [--depth-cameras ego] \
  [--model cad_backhoe --motion kinematic --joint-converter sample_skid_drive --render-mode deferred] \
  --out /scr/<機械>_<depth|nodepth>.csv --note S4-...
```

| 機械（描画） | 指標 | 深度なし（3 回） | 深度あり（3 回） | 差（平均） |
|---|---|---|---|---|
| cad_backhoe 運動学的な型（deferred、物理のスレッドで描く） | direct の RTF | 5.95 / 6.57 / 6.60 | 5.30 / 4.29 / 5.41 | −21% |
| | lockstep の RTF | 4.94 / 4.98 / 5.05 | 3.98 / 3.28 / 4.06 | **−24%**（r2 を除くと −19%） |
| | realtime の overrun（約 3390 tick） | 196 / 145 / 213（4.3〜6.3%） | 660 / 636 / 642（**18.8〜19.5%**） | |
| | realtime の 1 tick の step の平均 | 2.51〜2.60 ms | 3.30〜3.38 ms | +0.77 ms（1 枚あたり約 3.9 ms） |
| | 取得から publish まで p50（realtime） | 59.3〜59.8 ms | 63.4〜63.6 ms | +4 ms |

- 深度の 32FC1 への変換は 1 枚 0.12〜0.16 ms、`publish()` は 0.19〜0.26 ms（executor のスレッド。CSV の `depth_convert_ms_mean` / `depth_publish_ms_mean`、cad_backhoe の lockstep と realtime の 6 行）。同じ CSV の色（`camera_convert_ms_mean` / `camera_publish_ms_mean`）は、深度なしの 6 行で 0.084〜0.095 / 0.184〜0.201 ms、深度ありの 6 行で 0.080〜0.098 / 0.194〜0.239 ms（深度で色の分は変わらない）。lockstep では深度の欠けはなかった（`depth_missing` 0）。realtime の受信は best effort（色の画像と同じ程度の落ち）。
- **cad_backhoe**: これらの建機はワーカーがなく、deferred の読み戻し（`collect`）も物理のスレッドなので、深度の blit・`glReadPixels`（WSL の D3D12）・線形化がそのまま物理のスレッドに乗る。realtime の overrun は深度なしでもこの CSV の 3 回で 4.3〜6.3%（145〜213 / 約 3390 tick。§17.6 の別の回では 4〜8%）あり、深度で 18.8〜19.5% になる。**これらの建機の realtime で深度を使うのは、`--render-mode deferred` では勧めない**（realtime の既定の `split` では深度ありの overrun は、運動学的な型で 0.03〜0.24%、動力学的な型で 1.2〜2.9%、§16.7.4）（lockstep は失わない）。
- Docker なし（同じ GPU、1 回、200 枚）の cad_backhoe 運動学的な型の ego 640×360: deferred の `collect` 0.71 → 2.08 ms（+1.37 ms。うち `depth_from_render` 0.13 ms。`bridge_status` の `depth_convert_ms_mean` はブリッジの側の `Image` への変換で、別のもの）、1 枚の間の wall 7.50 → 9.05 ms。sync の `render` 3.36 → 4.60 ms。コンテナ（上の +3.9 ms）より小さい。残りの内訳（深度の blit・`glReadPixels`・numba の線形化）は分けていない。

### 18.6 未確認

- 深度の読み戻しの内訳（GPU の待ち、D3D12 の変換、numba の線形化、コピー）。ネイティブの Linux。100 Hz の指令。2 台のカメラ。CycloneDDS。
- 深度センサーの模型（雑音・欠け・最小距離）、supersample・レイトレーサー、`observe().sensors`・`genesis_fleet`・C++ の前段での深度、`compressedDepth`。

## 19. 標準のメッセージで動かすサンプル

ブリッジの指令（`MachineCommand`）には、時刻、epoch、sequence、有効期限があります（§5）。`ros2 topic pub` で手で打つのは大変です。サンプルの中継ノード `coaria.adapters.ros2.samples.simple_teleop` は、標準のメッセージを受けて指令を作ります。写して使うサンプルです。自分の入力機器、制御、信号に置き換えてください。

```
ros2 topic pub ─/<ns>/cmd_vel (Twist)──────────┐
               ─/<ns>/joint_cmd (JointState)───┤ 中継 ─/<ns>/command (MachineCommand, 20 Hz)─▶ SIM ブリッジ
                                               └◀─/<ns>/feedback (epoch, sim 時刻, schema)──── (--joint-converter)
```

### 19.1 動かし方

| コマンド | すること |
|---|---|
| `scripts/ros2_simple_teleop.sh up <model> [ブリッジの引数]` | Genesis のブリッジ（`ros2_realtime`、RTF 1、CPU、機種のサンプルの変換）と中継ノードを裏で起動し、ブリッジの準備ができるまで待ちます。`<model>` は `cad_wl`、`cad_backhoe`、`cad_backhoe20`、`cad_dozer`、`cad_truck`、または `COARIA_MACHINE_DIR=<フォルダ>` を付けて機械パッケージの名前（[extending/tutorial_own_machine.ja.md](extending/tutorial_own_machine.ja.md)）。残りの引数はブリッジに渡します（例: `--motion dynamic`、`--scenario flat`、`--grains 0`） |
| `scripts/ros2_simple_teleop.sh up --viewer [--wsl-gpu] <model> [ブリッジの引数]` | 同じものを、Genesis のビューアの窓つきで（§19.5） |
| `scripts/ros2_simple_teleop.sh shell` | ROS を読み込んだ bash。ブリッジと同じネットワークと IPC の名前空間です（`ros2 topic pub`・`echo` 用） |
| `scripts/ros2_simple_teleop.sh pub <引数>` | そのネットワークで `ros2 topic pub <引数>` を 1 つ実行 |
| `scripts/ros2_simple_teleop.sh logs [bridge\|relay]` | ログ（追いかけ表示） |
| `scripts/ros2_simple_teleop.sh down` | コンテナを止める |
| `scripts/ros2_simple_teleop.sh test [pytest の引数]` | コンテナの中でテスト（§19.4） |

- イメージは `coaria:ros2-genesis`（§12.2）。compose のファイルは `docker/compose.ros2-simple-teleop.yaml`（プロジェクト `coaria-simple-teleop`）。§2 と同じく、ネットワークなし（`network_mode: none`）、SIM domain 42、`assets/` は公開の `assets/models` 以外を隠します。
- 手で起動するとき（`scripts/ros2_docker.sh shell-genesis` の中）:

```bash
python3 -m coaria.adapters.ros2.bridge --backend genesis --model cad_dozer --machine dozer \
  --mode ros2_realtime --joint-converter sample_skid_drive &
python3 -m coaria.adapters.ros2.samples.simple_teleop --model cad_dozer
```

### 19.2 トピックと対応

| topic | 型 | 内容 |
|---|---|---|
| `/<ns>/cmd_vel`（受信） | `geometry_msgs/Twist` | `linear.x`: 走行の速さ（m/s、前進が正）。`angular.z`（rad/s、左が正）: 下の表 |
| `/<ns>/joint_cmd`（受信） | `sensor_msgs/JointState` | `name` と `velocity`（rad/s）。URDF の関節名か、変換のチャンネル名。`position` と `effort` は使いません。名前ごとに速度が 1 つ要ります |
| `/<ns>/feedback`（受信） | `coaria_msgs/MachineFeedback` | epoch、時刻の領域、シミュレーションの時刻、スキーマの id、最後に受け付けた sequence |
| `/<ns>/command`（送信） | `coaria_msgs/MachineCommand` | 変換のスキーマ（`sample_wl_drive/0.1` か `sample_skid_drive/0.1`）。全チャンネルをスキーマの順に入れます |

| 機種 | `<ns>` | ブリッジの変換 | `angular.z` | `joint_cmd` の関節 |
|---|---|---|---|---|
| cad_wl | `wheel_loader` | `sample_wl_drive` | アーティキュレーションの角速度（操舵の関節） | `articulation_joint`、`boom_joint`、`bucket_joint` |
| cad_backhoe、cad_backhoe20 | `backhoe` | `sample_skid_drive` | ヨーレート（左右の履帯） | `swing_joint`、`boom_joint`、`arm_joint`、`bucket_joint` |
| cad_dozer | `dozer` | `sample_skid_drive` | ヨーレート（左右の履帯） | `blade_lift_joint`、`blade_tilt_joint` |
| cad_truck | `truck` | `sample_skid_drive` | ヨーレート（左右の車輪） | `bed_joint`（負で荷台が上がる） |

- 中継ノードは、チャンネルの名前と範囲を変換そのものから読みます（`teleop_mapping.teleop_converter`。ブリッジと同じ `load_converter` と `MachineInfo` を、シミュレータなしで機械の記述から作ります）。上限の値を書き込んではいません。
- cad_wl にはヨーレートを直接入れる入力がありません。そこで `angular.z` はアーティキュレーションの角速度にします。その外側にヨーレートのループを作るのは、開発者の制御です。
- cad_truck: 関節の指令に操舵の入力がありません。そこでサンプルは 6 つの車輪を左右で違う速さで回します（スキッドステア、`sample_skid_drive`）。曲がるときは車輪が滑ります。
- `--converter identity`（とブリッジの `--joint-converter identity`）では、`joint_cmd` で車輪と履帯も含めたすべての関節を受けます（rad/s）。そのとき `cmd_vel` は警告を出して使いません。

### 19.3 周期、タイムアウト、範囲

- 中継ノードは 20 Hz（`--rate`）で送ります。タイマーは steady clock です。時刻は最新の feedback の時刻（シミュレーションの時刻）です。有効期限はシミュレーションの時間で 0.3 秒（`--ttl`）。sequence は、自分の前の値と feedback の `last_sequence` の両方より大きくします（中継ノードを起動し直しても拒否されません）。
- チャンネルごとに、最後のメッセージから 0.5 秒（`--timeout`、中継ノードの monotonic clock）で 0 に戻します。なので `ros2 topic pub` を止めると、走行が止まり、関節はその場で保持します。入力がないときも 0 を送り続けます。
- 範囲の外の値: ブリッジは拒否します（§16.3。切り詰めません）。中継ノードは、代わりに変換の範囲に切り詰め、警告をログに出します（多くて 2 秒に 1 回）。大きすぎる値の `ros2 topic pub` でも、上限の速さで動きます。
- 中継ノードは、時刻の領域が `sim` で、スキーマの id が合う feedback が来て、さらにそれより新しい feedback が来るまで、何も送りません（最初の 1 つは、ブリッジの起動時に残された古い時刻の feedback のことがあるためです）。feedback が 1 秒来ないときも送りません。
- realtime だけです。lockstep では、クライアントが `step` サービスで進めます（§6）。
- ブリッジが返す拒否（`commands_rejected`、`last_reject_reason`）は、中継ノードがログに出します。
- `ros2 topic echo /<ns>/feedback` は、メッセージの間に「A message was lost!!!」と出すことがあります。feedback は tick ごと（100 Hz）に keep last 1 で出すため（§3）、CLI が読み飛ばします。中継ノードは最新の 1 つだけを使うので、影響はありません。

### 19.4 テストと確かめたこと

- ホスト: `tests/test_simple_teleop_mapping.py`（ROS も Genesis も使わない）。中継ノードが backend と同じ関節のスキーマを作ること、機種ごとの対応、チャンネルごとのタイムアウト、切り詰め（切り詰めた値はブリッジの範囲の確認を通る）、使えない入力、sequence、compose のファイルの分離を確かめます。
- Docker（`coaria:ros2-genesis`、CPU、Fast DDS）: `scripts/ros2_simple_teleop.sh test` で、ホストのテストと `tests/test_ros2_simple_teleop.py` を実行します。cad_wl、cad_backhoe、cad_backhoe20、cad_dozer、cad_truck のそれぞれで（ブリッジは同じプロセス、`ros2_realtime`、運動モデルはブリッジの既定の dynamic）、テストのノードが `Twist` と `JointState` だけを 10 Hz で出します。

| 機種 | `cmd_vel` 0.8 m/s を 3 秒 → 走行の速さ | 最後のメッセージから 1.5 秒後 | `joint_cmd` を 2 秒 | タイムアウトのあと（1 秒あけて） |
|---|---|---|---|---|
| cad_wl | 0.800 m/s | −0.002 m/s | `boom_joint` 0.2 rad/s: 0.000 → 0.399 rad | 0.480 → 0.480 rad |
| cad_backhoe | 0.800 m/s | 0.000 m/s | `swing_joint` 0.3: 0.000 → 0.594 | 0.720 → 0.720 |
| cad_backhoe20 | 0.800 m/s | 0.000 m/s | `swing_joint` 0.3: 0.000 → 0.591 | 0.720 → 0.720 |
| cad_dozer | 0.800 m/s | 0.000 m/s | `blade_lift_joint` 0.1: −0.300 → −0.103 | −0.060 → −0.060 |
| cad_truck | 0.800 m/s | 0.000 m/s | `bed_joint` −0.15: 0.000 → −0.297 | −0.360 → −0.360 |

- 走行の速さは、車輪か履帯のエンコーダの速さの平均 × 半径です。拒否された指令は、どの実行でも 0 でした。cad_backhoe に 100 m/s の `Twist` を出すと、拒否されずに範囲の上限で使われました（`test_teleop_clamps_instead_of_being_rejected`）。
- 関節は、最後のメッセージのあとも少し動きます（ここでは 0.04〜0.13 rad）。タイムアウトの最大 0.5 秒と、メッセージと指令が届くまでの時間の分です。
- 起動用のスクリプトを通しても確かめました（`up` のあと、`shell` のサービスから本物の `ros2 topic pub -t 40 -r 10` を出し、同じネットワークのノードで feedback を読む）。どの機種も `linear.x 0.8, angular.z 0.1` で走り（左の履帯・車輪が右より遅い）、出すのを止めて 1.5 秒後に止まり、`joint_cmd` で関節が動きました。この実行の cad_wl のブリッジは、4787 tick で overrun 10、resync 1（step の最大 183 ms）。ほかの機種は 0 でした。いくつかの実行（cad_backhoe、cad_backhoe20、cad_truck）では、ブリッジが最初のころの指令を 1 つだけ期限切れとして拒否しました（`seq 2`）。中継ノードはそれをログに出し、その後の指令はすべて受け付けられました。この 3 機種で中継ノードの起動を 83 回繰り返した確認では、拒否は 0 件でした。原因は分かっていません。

### 19.5 Genesis のビューアでシミュレーションを見る（`--viewer`）

```bash
scripts/ros2_simple_teleop.sh up --viewer cad_backhoe             # ソフトウェアの OpenGL（Mesa llvmpipe）
scripts/ros2_simple_teleop.sh up --viewer --wsl-gpu cad_backhoe   # WSL2: GPU の OpenGL（Mesa D3D12）
```

- ブリッジのオプション `--viewer`（`BridgeConfig.viewer`、既定は off）は、載せた機械の Genesis のビューア（対話的な表示の窓）を開きます。対象は cad_wl とほかの機械（cad_backhoe、cad_backhoe20、cad_dozer、cad_truck、機械パッケージ）です。あとはいつもどおり `shell` から `ros2 topic pub` で動かします。窓を閉じるとブリッジが止まります（そのあと `down`）。
- ビューアは物理のスレッドで描きます（`scripts/run_site.py --viewer` と同じ）。そのため RTF が下がることがあります。ブリッジでは、Genesis のビューア自身の実時間合わせを切っています（物理の速さはブリッジが合わせます）。
- 受け付けないもの: Mock の backend、`--cameras`（ブリッジのカメラの描画の方式は画面に出さずに描くため）、`--frontend cpp`。lockstep は受け付けますが、確かめていません。
- `up --viewer` は、ホストに `DISPLAY` がないと起動しません。表示はブリッジのコンテナにだけつなぎます。ネットワークは `none`、ROS の domain は SIM 42 のままです:

| 上書きのファイル（スクリプトが足す） | いつ | 何を |
|---|---|---|
| `docker/compose.ros2-simple-teleop.viewer.yaml` | `--viewer` のときいつも | `/tmp/.X11-unix`（読み取りだけ）、`DISPLAY` |
| `docker/compose.ros2-simple-teleop.viewer.xauth.yaml` | `$XAUTHORITY` か `~/.Xauthority` があるとき | Xauthority のファイル（読み取りだけ）、`XAUTHORITY` |
| `docker/compose.ros2-simple-teleop.viewer.wslg.yaml` | WSL2（`/mnt/wslg` があるとき） | `/mnt/wslg`（読み取りだけ）、`WAYLAND_DISPLAY`、`XDG_RUNTIME_DIR` |
| `docker/compose.ros2-simple-teleop.viewer.wsl-gpu.yaml` | `--wsl-gpu`（WSL2 だけ） | `/usr/lib/wsl`（読み取りだけ）、`/dev/dxg`、`GALLIUM_DRIVER=d3d12`（`docker/compose.wsl.yaml` と同じ） |

- OpenGL: イメージにはもともと Mesa（GLX、llvmpipe、D3D12）が入っています。イメージは変えていません。`--wsl-gpu` なしでは、窓は CPU の llvmpipe で描きます。
- 確かめたのは WSL2（WSLg）だけです。X11 のふつうの Linux では、共通の部分で動くはずです（X サーバーに `xhost +local:` か Xauthority のファイルが要ることがあります）が、試していません。ふつうの Linux での GPU の OpenGL（NVIDIA container toolkit）は用意していません。そこではソフトウェアの OpenGL です。

確かめたこと（WSL2、イメージ `coaria:ros2-genesis`、物理は CPU、Fast DDS。それぞれ 1 回の実行）: 窓 `Genesis 1.5.0` が WSLg の画面に GL のエラーなしで開き（GLX と Mesa。llvmpipe か、`--wsl-gpu` で D3D12）、機械、山、地形が映りました。`cmd_vel` と `joint_cmd` への `ros2 topic pub` で機械が動きました（`joint_states` も追従）。RTF は `bridge_status` の `window_rtf` から（2 秒の窓、1 回の実行で 8 窓、動かしている間）:

| 機種（運動モデル） | ビューア | `window_rtf` | 窓ごとの step の平均 | overrun / tick |
|---|---|---|---|---|
| cad_backhoe（kinematic） | なし | 1.000（すべて） | 0.7〜1.0 ms | 0 / 4200 |
| cad_backhoe（kinematic） | llvmpipe | 0.81〜1.00（平均 0.95） | 6.7〜11.9 ms | 9280 / 11779 |
| cad_backhoe（kinematic） | `--wsl-gpu` | 1.00〜1.005 | 4.4〜6.1 ms | 381 / 4000 |
| cad_wl（dynamic） | なし | 1.000（すべて） | 2.5〜3.7 ms | 2 / 3783 |
| cad_wl（dynamic） | `--wsl-gpu` | 1.000、1 窓だけ 0.06 | 5.0〜7.3 ms | 429 / 3749 |

- ビューアなしの kinematic の cad_backhoe は、Genesis のシーンをまったく作りません。ビューアありではシーンを作り、tick ごとに同期するので、step が長くなります。
- ビューアありの cad_wl: 最初の指令で 1 つの step が 2.5 秒かかりました（RTF 0.06 の窓）。ビューアなしでは、その最初の step は 183 ms でした。llvmpipe での cad_wl は測っていません。
- llvmpipe は CPU のスレッドをたくさん使い、物理と取り合います。この計測では、ほとんどの窓で RTF が 1 を下回りました。WSL2 では `--wsl-gpu` を使ってください。

### 19.6 確かめていないこと

- lockstep（中継ノードは対応しません）、`--frontend cpp`、ROS を通した `--converter identity`（単体テストだけ）、中継ノードを使った cad_backhoe・cad_dozer・cad_truck の dynamic の運動モデル。
- 動かしながらカメラの画像を見ること（ブリッジに `--cameras` は渡せますが、`--viewer` とは一緒に使えません）。
- ふつうの Linux の X11、lockstep、LiDAR つき、機械パッケージでの `--viewer`。
- ジョイスティックなどの入力機器（`joy` → `Twist` は利用者のノードです）。

## 20. 1 つのブリッジに複数の機械を載せる（場面のブリッジ）

1 つのブリッジに、場面をまるごと載せます。1 つの地形と 1 つの時計の上で何台でも動き、トピックは機械の名前ごとに分かれます。機械は `layout = "free"` の設定ファイルから読みます（[manual.ja.md](manual.ja.md) 4.5節）。

### 20.1 動かし方

```bash
scripts/ros2_docker.sh build-genesis    # サービス SceneStep と SceneReset の入ったイメージが要る
scripts/ros2_docker.sh shell-genesis
# コンテナの中で
python3 -m coaria.adapters.ros2.scene_bridge --config configs/sim/free_scene.toml
python3 -m coaria.adapters.ros2.scene_bridge --config configs/sim/free_scene.toml --mode ros2_lockstep
```

- `--motion`、`--resistance`、`--relaxation`、`--pile-soil`、`--swell`、`--firm-cohesion`、`--firm-angle`、`--dig-area`、`--ground-soil`、`--pit-entry`、`--dig-ramp`、`--track-support`、`--ground-grip`、`--actuators`、`--material`、`--grains`、`--cell`、`--machine-file` は、ファイルの値より優先します。既定は動力学的な型です。
- `--backend mock` では、機械の名前はそのままで、物理は計算しません。どの機械も関節 2 つと駆動 2 つになります。
- ファイルの `[run]` と `args` は、1 行表示して読み飛ばします。カメラもビューアもなければ、`world.field`、`world.scenery`、`[render]` も同じです。
- `configs/sim/trench_loading.toml` では、掘れる地面の前にバックホウとダンプトラックが並びます。ブリッジが自分で掘ることはありません。`--policy trench` の動作は `run_scene.py` のものです。溝の深さや荷台の土の量を出すトピックはありません。
- `configs/sim/pit_entry.toml` では、斜路のある穴の前にブルドーザーとホイールローダーが並びます。どの機械でも穴に下りられます。`--policy pit` の動作は `run_scene.py` のものです。
- `--rtf`、`--no-clock`、`--no-joint-states`、`--status-period` は、1 台用のブリッジと同じです。
- 機械の名前に `sim` は使えません。`__` を含む名前と、`_` で終わる名前も使えません。

### 20.2 トピックとサービス

| 名前 | 型 | 向き | 内容 |
|---|---|---|---|
| `/<名前>/command` | `coaria_msgs/msg/MachineCommand` | 受信 | 関節ごとの指令。スキーマは `<model>_joints/0.1`（§16.3）。ホイールローダーも同じ |
| `/<名前>/feedback` | `coaria_msgs/msg/MachineFeedback` | 送信 | 関節と車輪・履帯のエンコーダの値、指令の状態、この機械の指令の数 |
| `/<名前>/joint_states` | `sensor_msgs/msg/JointState` | 送信 | 作業機の関節 |
| `/clock` | `rosgraph_msgs/msg/Clock` | 送信 | 全機械に共通の模擬時刻 |
| `/sim/step` | `coaria_msgs/srv/SceneStep` | サービス | lockstep だけ。全機械を進める |
| `/sim/reset` | `coaria_msgs/srv/SceneReset` | サービス | 両方のモード。場面全体をリセットする |
| `/sim/bridge_status` | `diagnostic_msgs/msg/DiagnosticStatus` | 送信 | ブリッジの状態、RTF、overrun の数 |

QoS は §3 と同じです。時刻・epoch・期限の規則（§5）は、機械ごとに当てはめます。指令の拒否や期限切れは、その機械だけに効きます。

### 20.3 センサー

カメラ、LiDAR、センサーセットは機械ごとに付けます。LiDAR（`lidars`）とセンサーセット（`sensor_suite`）はファイルに書きます（[manual.ja.md](manual.ja.md) 4.5節）。カメラは `render.cameras` か `--cameras` で選びます。

```bash
scripts/ros2_machine_io.sh build         # イメージ coaria:ros2-mio（coaria:ros2-genesis の上に重ねる）
scripts/ros2_machine_io.sh shell
# コンテナの中で
python3 -m coaria.adapters.ros2.scene_bridge --config my_scene.toml --cameras ego_loader_1,ego_digger_1
```

| 名前 | 型 | 内容 |
|---|---|---|
| `/<名前>/sensors/camera/ego/image_raw`、`camera_info`、`frame_info` | §15 と同じ | 機械のカメラ |
| `/<名前>/sensors/lidar/<取付位置>`、`/<名前>/sensors/lidar/<取付位置>/frame_info` | §17 と同じ | LiDAR |
| `/<名前>/sensors/<種類>/<センサー>` | [machine_io.ja.md](machine_io.ja.md) §7 と同じ | センサーセットの GNSS、IMU、エンコーダ、速度 |
| `/<名前>/machine_io/info` | `coaria_io_msgs/msg/MachineIoInfo` | どのセンサーセットを付けたか |
| `/<名前>/machine_io/status` | `diagnostic_msgs/msg/DiagnosticStatus` | センサーセットの状態。センサーごとの、とった数と落とした数。送った数は合計だけ |
| `/<名前>/machine_io/sensor_sync`、センサーセットなしでは `/<名前>/sensors/sync` | `coaria_io_msgs/msg/SensorSync` | lockstep だけ。センサーごとの、これまでの出力の数 |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | `--publish-tf-static` を付けたとき。取付位置 |

- メッセージは `coaria_io_msgs` にあります。イメージ `coaria:ros2-genesis` には入っていないので、そこではセンサーなしでだけ動きます。
- `frame_id` は機械の名前で始まります（例: `loader_1/lidar_roof`）。同じモデルが 2 台あっても区別できます。
- 送るのは機械のカメラ（`ego_<名前>`）だけです。ファイルにあるほかのカメラ（`overview`、`top`、`follow_<名前>`）は、1 行表示して読み飛ばします。
- `--camera-res`、`--camera-hz`、`--render-quality`、`--field`、`--no-scenery`、`--lidar-*` は、ファイルの値より優先します。背景は、カメラかビューアがあるときだけ描きます。
- realtime: 物理は画像もスキャンも待ちません。いちばん新しい画像とスキャンを送り、置き換えた数と飛ばした数を `bridge_status` に出します。
- lockstep: 抜けはありません。センサーのある場面では、1 回に進められるのは 100 tick までです。

**画像のオプション**

- `--depth-cameras ego_digger_1`: `--cameras` のうち選んだものは、深度画像 `/<名前>/sensors/camera/ego/depth` も送ります（32FC1、§18）。ヘッダーは元の画像と同じです。
- `--camera-transport jpeg | png | zstd | h264 | hevc`: `image_raw` の代わりに、圧縮した画像を送ります。全部のカメラに効きます。トピックと `--camera-*` のオプションは §15.8 と同じです。realtime では、全機械の画像を専用のスレッドで圧縮します。圧縮がフィードバックを待たせることはありません。そのため、リセット前の最後の画像が `/sim/reset` の答えのあとに届くことがあります。どちらの画像かは `frame_info` の `epoch` で分かります。

### 20.4 変換器、トピック名、ビューア

```bash
python3 -m coaria.adapters.ros2.scene_bridge --config configs/sim/free_scene.toml \
  --joint-converter digger_1=sample_skid_drive --joint-converter loader_1=sample_wl_drive
```

- `--joint-converter 機械=変換器`（1 台に 1 回ずつ）か、ファイルの機械の `joint_converter`: その機械の `/<名前>/command` は、変換器の信号を受けます（§16.4）。ほかの機械は、関節の指令のままです。コマンドラインの値はファイルより優先します。Genesis のバックエンドだけで使えます。
- `--topic-map 表`（1 台に 1 回ずつ）: 付け替えの表（[machine_io.ja.md](machine_io.ja.md) §7.3）で、`namespace` と同じ名前の機械のトピックを付け替えます。その機械がない表を渡すと、ブリッジは起動しません。
- `--viewer`: Genesis のビューアを開きます（§19.5）。カメラとは一緒に使えません。
- `--device cpu | gpu`: Genesis の計算に使うもの（既定は `cpu`）。`--seed` は画像の乱数の種です。

### 20.5 モード

- realtime: 機械ごとに、いちばん新しい指令を使います。物理は ROS を待ちません。
- lockstep: `/sim/step` に `ticks` を渡します。1 台に 1 つずつ、指令も一緒に渡せます（`machines[i]` と `commands[i]`）。答えには全機械のフィードバックが入ります。`wait_machines` と `wait_sequences` を渡すと、何台かのトピックの指令が届くのを待ってから進みます。渡した指令が拒否されたときと、待ち時間が切れたときは、場面は進みません。待っている間にブリッジが止まるか失敗すると、`success=false` と理由を返します。
- `/sim/reset` は、地形、山、全機械を初めの状態に戻します。時刻は 0 に戻り、epoch は 1 増えます。
- シミュレーションのエラーは場面全体を止めます。`bridge_status` が ERROR になり、プロセスは 1 で終わります。

### 20.6 RTF

`free_scene.toml`（4 台）で、全機械に 20 Hz で `SceneSample` の指令を送ったときの値です。粒なし、10 s、3 回の平均です（2026-12-27、イメージ `coaria:ros2-genesis`、CPU。RTF は、指令を送る側のループで測りました）。

| 運動モデル | ROS なし | lockstep | 差 |
|---|---|---|---|
| 動力学的な型 | 1.66 | 1.61 | -3% |
| 運動学的な型 | 6.4 | 6.4 | 実行ごとのばらつき（5.8〜7.2）の中 |

終わりの関節の値は、ROS があってもなくても同じでした。realtime の RTF は、どちらの型でも 1.00 でした。動力学的な型（3 回）では、約 1090 tick のうち 5〜7 回が間に合わず、いちばん長い tick は約 0.2 s でした。運動学的な型（1 回）では、遅れはありませんでした。

センサーを付けたとき（同じ場面、同じ日、動力学的な型、6 s、3 回の平均。GPU で描画しないイメージなので、カメラなし。センサーのトピックを受ける相手もなし）。「センサー」は、LiDAR `roof` 1 台（10 Hz、`lidar_objects` は `off`）と、センサーセット `<model>_basic` です。

| センサーのある機械 | ROS なし | lockstep | realtime |
|---|---|---|---|
| なし | 1.86 | 1.72 | 1.00 |
| 4 台のうち 1 台（`loader_1`） | 1.65 | 1.61 | 1.00 |
| 4 台すべて | 1.40 | 1.25 | 0.96 |

- 1 台だけに付けたとき、realtime では約 680 tick のうち 15〜20 tick が遅れました（センサーなしでは 4〜10 tick）。
- 4 台すべてに付けると、realtime は実時間にわずかに届かず、ほとんどの tick が遅れます。物理と並んで、毎秒およそ 2000 のメッセージを送るためです。
- `lidar_hz` を 5 にするか、LiDAR の数を減らすと軽くなります。

### 20.7 使えないもの

- 機械の入出力のプロファイル（生の指令）と `--frontend cpp`。これらは 1 台用のブリッジにあります。
- `fleet` の配置。
