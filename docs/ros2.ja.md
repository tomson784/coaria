# ROS 2 アダプタ（SIM ブリッジ）

[English](ros2.md) | 日本語

ROS 2 Jazzy（Docker）、rclpy 7.1.13。計測は WSL2 の上で行いました（[manual.ja.md](manual.ja.md) §2.1 の環境）。このページには主な結果だけを書きます。計測の条件・表・コマンドは [ros2_measurements.ja.md](ros2_measurements.ja.md) にあります。

| 文書 | 内容 |
|---|---|
| このページ | ブリッジの使い方 |
| [ros2_sensors.ja.md](ros2_sensors.ja.md) | カメラ、深度、LiDAR |
| [ros2_internals.ja.md](ros2_internals.ja.md) | 内部の仕組み、C++ の前段、テスト |
| [ros2_measurements.ja.md](ros2_measurements.ja.md) | 遅れと RTF の計測の記録 |

節の番号は 4 つの文書で共通です。このページにない番号は、ほかの文書にあります。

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
| `--no-lockstep-prepare` | | lockstep: 応答の後に次の刻みの地形の分を先に回すのをやめる（既定は回す。Genesis だけ効く。ros2_internals.ja.md §12.10） |
| `--config` | | シミュレータの設定ファイル（§12.1） |
| `--model`、`--motion`、`--resistance`、`--relaxation`、`--pile-soil`、`--swell`、`--firm-cohesion`、`--firm-angle`、`--ground-grip`、`--actuators`、`--material`、`--scenario`、`--truck`、`--device`、`--seed`、`--grains`、`--field`、`--no-scenery`、`--plant`、`--cell` | | Genesis だけ（§12.1）。Mock は掘削の力を計算しないが、`wedge` を拒否する機械と運動モデルは Genesis のバックエンドと同じ |

## 3. トピックとサービス

名前空間は `/<machine>`（既定 `/wheel_loader`）です。

| 名前 | 型 | 向き | QoS |
|---|---|---|---|
| `/<machine>/command` | `coaria_msgs/msg/MachineCommand` | 受信 | realtime: reliable、keep last 10。lockstep: reliable、keep all |
| `/<machine>/feedback` | `coaria_msgs/msg/MachineFeedback` | 送信 | reliable、keep last 1、transient local（後から来た購読者も最新を受け取る） |
| `/<machine>/joint_states` | `sensor_msgs/msg/JointState` | 送信 | 既定（depth 10）。ホイールローダーは `articulation`、`boom`、`bucket` の角度。cad_backhoe・cad_backhoe20・cad_dozer・cad_truck は作業の関節（§17） |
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
| `ticks` | 進める物理の刻みの数（1 以上。センサーを出すときは 100 まで） |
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
- Fast DDS（ROS 2 の既定の通信）では、ブリッジがクライアントを見つける前に送った要求は消えて、応答は来ません。`wait_for_service` で待っても、これは防げません。
  - 自作のクライアントでは、先に `ticks=0` の要求を送り、応答が来るまで繰り返してください。ブリッジはこの要求を断り（`success=false`）、物理は進みません。`src/coaria/adapters/ros2/first_call.py` の `wait_step_answers` が、`step` と `/sim/step` についてこれをします。tracker と controller のノードも使っています。
  - 物理を進める要求は、繰り返さないでください。応答が遅れただけのときは、2 回進んでしまいます。
  - `reset` と `/sim/reset` の最初の要求も、同じように消えることがあります。`step` の応答が来た後でも同じです。時間の上限をつけて応答を待ち、来なければ送り直してください。応答が遅れただけのときは 2 回リセットされ、epoch は 2 増えます。

```python
from coaria_msgs.srv import Step

from coaria.adapters.ros2.first_call import wait_step_answers

# node は自作のノード。executor に追加しておく
cli = node.create_client(Step, "/wheel_loader/step")
# executor をこのスレッドで回す場合。別のスレッドで回しているときは lambda fut, s: time.sleep(0.001) を渡す
if not wait_step_answers(cli, lambda fut, s: executor.spin_until_future_complete(fut, timeout_sec=s), 30.0):
    raise RuntimeError("step サービスの応答がない")
```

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
- Genesis を載せたブリッジでの raise_lower と、山での掘削サイクル（lockstep）の確認は [ros2_internals.ja.md](ros2_internals.ja.md) §12.4 にあります。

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

結果（Mock、3 回ずつ。Genesis を載せた値ではない）:

- 刻み 1 ms で p50 0.5〜1.2 ms、p99 0.7〜1.3 ms。ブリッジ（rclpy）と DDS の往復の目安です。
- 刻み 10 ms で p50 2.4〜3.9 ms、p99 3.1〜4.6 ms。大部分は次の刻みまでの待ちです。
- 条件・表・コマンドは [ros2_measurements.ja.md](ros2_measurements.ja.md) §8 にあります。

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

ROS 2 のテストは Docker の中で動かします。コマンドは [testing.ja.md](testing.ja.md) §2、ファイルごとの内容は [ros2_internals.ja.md](ros2_internals.ja.md) §10 にあります。

## 11. 未確認・未実装

- 通信性能（[DEVELOPMENT_ROADMAP.ja.md](../DEVELOPMENT_ROADMAP.ja.md) の B05〜B12）: B05、B08、B09 は Mock で測りました（§8）。B07（C++ / SHM）は実験的な `--frontend cpp` です（§13）。B10（Zenoh）、B11（RViz）、B12（MCAP）は測っていません。Genesis を載せた遅れ・RTF・Bridge による低下は §16.7（cad_backhoe・cad_dozer・cad_truck）と [rtf_matrix.ja.md](rtf_matrix.ja.md) §9 にあります。ホイールローダー（cad_wl）の値は §12.5、§12.6、ros2_measurements.ja.md §12.10.1、ros2_measurements.ja.md §15.7 にあります。
- Genesis を載せたブリッジの未確認のこと（GPU、岩の材料など）は §12 にあります。
- M4 の追従制御の、坂や積んだバケットでの確認。Genesis の山では、掘削サイクルが終わることと、トラックへの積込みの手順が done まで進むこと（荷台を外す。§7）を確かめました。
- 目標値の専用のメッセージ（今は汎用の `MachineCommand` に `wheel_loader_target/0.1` を載せています）。
- LiDAR は既定では地形（高さ場）だけを見る（`--lidar-objects` で粒・トラック・自分の機械も写る。§17）。RGB カメラは §15、深度は §18、IMU・GNSS・関節エンコーダ・車輪速は機械の入出力のプロファイルを使うときに出せます（§14）。
- プロセス再起動の識別子（`interface_contract.ja.md` の将来の IPC）。リセットのサービスは §15。
- コンテナの外（ホストの ROS、別のマシン）との通信。わざと閉じています。
- ネイティブの Linux での確認。WSL2 の Docker Desktop でだけ動かしました。
- メッセージの形（名前と値の配列か、固定のフィールドか）は、連携先（実機側）と合意していません。

## 12. Genesis のホイールローダーを載せる

lockstep の内部の仕組み（executor、クライアントの待ち方、次の刻みの先回り）は [ros2_internals.ja.md](ros2_internals.ja.md) §12.8〜§12.10 にあります。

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
| `--grains` | 材料の既定 | 剛体粒プールの粒数（soil は 60）。`0` = 高さ場だけ。`shm_host`（`--frontend cpp`）とベンチ（`scripts/bench_ros2_genesis_rtf.py --grains`）も同じ |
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

- 用意したファイルには `cameras` があります。ブリッジでカメラを使うには `coaria:ros2-mio` が要ります（ros2_sensors.ja.md §15.1）。`coaria:ros2-genesis` では `--cameras=` を付けて、カメラなしで起動します。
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

- ROS 2 と Genesis（CPU）の両方が入っています。GPU はコンテナに渡しません。
- コンテナの中の `outputs/` は空の一時領域です。書いたファイルは、コンテナが終わると消えます。
- 見える機械モデルは、既定では公開の `assets/models` だけです。機械パッケージは `COARIA_MACHINE_DIR` で足します（§12.1）。
- 作り方と版の固定は [ros2_internals.ja.md](ros2_internals.ja.md) §12.2 にあります。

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

### 12.5 遅れの計測（Genesis、各条件 3 回）

- cad_wl、realtime、指令 100 Hz: p50 3.7〜11.6 ms、p99 5.0〜13.1 ms（次の刻みまでの最大 10 ms の待ちを含む）。overrun は 0。
- 仮の目標「指令の届くまでの P99 が 5 ms 以内」は満たしません。
- cad_backhoe・cad_dozer・cad_truck の遅れは §16.7 にあります。
- 条件・表・コマンドは [ros2_measurements.ja.md](ros2_measurements.ja.md) §12.5 にあります。

### 12.6 RTF と Bridge による低下（Genesis）

- cad_wl、センサーなしの realtime は、12 回すべてで RTF 1.000（overrun 0〜4）。
- lockstep の低下は、剛体粒プールありの既定のブリッジで 19.7%（指令 100 Hz）と 10.9%（50 Hz）です（ros2_measurements.ja.md §15.7 のセンサーなし）。目標の 10% 以下は満たしません。
- 測る道具は `scripts/bench_ros2_genesis_rtf.py`（`scripts/ros2_docker.sh rtf-genesis [args]`）です。
- 今の値のまとめと勧める設定は [rtf_matrix.ja.md](rtf_matrix.ja.md) §9 にあります。
- 条件・表・コマンドは [ros2_measurements.ja.md](ros2_measurements.ja.md) §12.6 にあります。

### 12.7 未確認

- GPU（`--device gpu`）と岩の材料（`coarse_rock`）をブリッジに載せること。
- 長時間の realtime（30 秒より長いもの）、ネイティブの Linux。
- Bridge の中の時間の内訳の、センサーを載せたとき（内訳はセンサーなしで測った）。
- 剛体粒プールありでは、同じバックエンドを `disconnect` して `connect` し直すと、最初の接続と同じ結果にならない（山の掘削で `curl` の始まりが 0.02 s 遅れる。`grain_pool=0` では一致する）。原因は調べていない。
- 固定長の配列を持つメッセージ（`sensor_msgs/Imu` など）を NumPy 2 の venv から送ること。
- Ubuntu の apt の依存の固定、pip のハッシュの確認。

## 13. C++ の ROS の前段（実験的）

ROS の側を C++（rclcpp）の別のプロセスにするオプションです。`--frontend cpp` で選びます。既定は rclpy です。

```bash
scripts/ros2_docker.sh shell-genesis      # イメージ coaria:ros2-genesis。次のコマンドはこの中で実行
python3 -m coaria.adapters.ros2.bridge --frontend cpp --mode ros2_lockstep \
    --backend genesis --model cad_wl --spin-us 0
```

- トピック、`step` サービス、メッセージ、QoS は rclpy のブリッジと同じです。リセットのサービス（`/<machine>/reset`）はありません。
- 使いどころ: ホイールローダーの lockstep を速くしたいとき。低下は指令 100 Hz で 22.0% から 8.6% に、50 Hz で 12.2% から 4.5% になります（高さ場だけ、センサーなし）。cad_backhoe と cad_dozer では、Python のクライアントを使う限り、ほとんど変わりません。
- 使えないもの（終了コード 2）: カメラ、LiDAR、`--machine-io-profile`、`--sensor-suite`、`--topic-map`、`--viewer`、`--tick-profile`、`--config`、`--field`、`--no-scenery`、`--plant`、`--cell`、`--dig-area` と `--pit-entry`、ホイールローダーの `--joint-converter`。
- 動かし方、壊れ方への備え、共有メモリ、テストは [ros2_internals.ja.md](ros2_internals.ja.md) §13 に、計測は [ros2_measurements.ja.md](ros2_measurements.ja.md) §12.10.1 と §13.7 にあります。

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

```bash
scripts/ros2_docker.sh build-genesis            # 最初の 1 回：土台のイメージ coaria:ros2-genesis
scripts/ros2_machine_io.sh build                # coaria:ros2-mio
scripts/ros2_machine_io.sh --wsl-gpu shell      # WSL2: GPU で描く
python3 -m coaria.adapters.ros2.bridge --backend genesis --mode ros2_lockstep --cameras ego
```

- 画像は `/<m>/sensors/camera/<cam>/image_raw`、内部パラメータは `camera_info` に出ます。
- lockstep では画像を失いません。1 回の `step` は 100 刻みまでです。画像は次のカメラの刻みまでに届きます。
- realtime では最新の画像を優先します。届かない画像もあります（best effort）。
- オプション、トピック、画像の圧縮、どれを使うかは [ros2_sensors.ja.md](ros2_sensors.ja.md) §15 にあります。

### 15.4 リセット

`/<m>/reset`（`coaria_msgs/srv/Reset`、`seed` → `success`、`message`、`epoch`、`feedback`）。

- realtime: コールバックが物理のスレッドに頼み、tick の境目で行うのを待つ（`await` なので、その間も executor は動く）。終わるまで待ってから答える。物理が失敗したときと、停止するときは、失敗と答える。指令の枠を捨てて（`commands_flushed`）、`backend.reset(seed)`、カメラの枠を空にし、締め切りを今にする。`stop()` は、step かリセットの途中のスレッド（realtime は物理、lockstep は executor）を最大 125 s 待ち、まだ動いていればバックエンドを切断しない。
- lockstep: `step` と同じ排他のコールバックグループ。前の step のトピックと描画中の画像（ros2_sensors.ja.md §15.3）を出してから、物理のロックの中で、指令の FIFO（と見た sequence）を捨て、リセットし、新しい feedback、`/clock`（0）、リセットの画像（t = 0、sequence 0）、同期の印を出す。
- lockstep の指令のトピックは、今の epoch に結び付ける（リセットの間はどの epoch も受け付けない）。ほかの epoch の指令は届いたときに拒否し、その sequence は「見た」に入れない。リセットの後に executor が取った古い epoch の指令（sequence が大きい）が、新しい epoch の `wait_sequence = 0` の待ちを満たし、新しい指令なしで tick が進む、を防ぐ。
- その後、古い epoch の指令は拒否される。`/clock` は 0 に戻る（`use_sim_time` のノードには時刻が戻って見える）。
- `bridge_status` に `resets`、`commands_flushed`、`reset_service`（`Reset` のないイメージでは `False`）を出す。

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

- Genesis のバックエンドだけ。`--machine-io-profile` とは同時に使えない。cad_backhoe・cad_backhoe20・cad_dozer・cad_truck と、ホイールローダー以外の機械パッケージでは `--frontend cpp`（実験的）でも使える（ros2_internals.ja.md §13.7。センサー・`--sensor-suite` は C++ 前段では拒否。ホイールローダーの `--joint-converter` は C++ 前段では拒否）。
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
  - LiDAR・`joint_states` は §17、カメラは ros2_sensors.ja.md §17.4。
  - 現場のシナリオのまま（`--scenario` は効かない。`--material` は `--config` か固い土と一緒のときだけ効く。§12.1）。粒は既定で 0。
- `--dig-area X Y LENGTH WIDTH DEPTH` を付けると、バックホウで平らな地面を掘れる（[manual.ja.md](manual.ja.md) 6.7節）。土の深さを出すトピックはない。`--frontend cpp` では拒否し、Mock では無視する。
- `--pit-entry` を付けると、機械がその地面の中へ下りる。ブルドーザーでも使える。`--dig-ramp RATIO` を付けると、両端に斜路のある穴から始まる。`--track-support firm` では、履帯がゆるい土を踏み込む。穴へ走る動作や地面を削る動作は、ブリッジにはない。始まりの位置は決まっていて、バックホウは (0, 0)、ブルドーザーは (-1, 0)、向きは +x。穴の中からは始められないので、範囲はその前に置く。この 3 つも、`--frontend cpp` では拒否し、Mock では無視する。
- 変換を書くときは `src/coaria/joint_io/samples/skid_steer_drive.py` を写す。`MachineInfo.wheel_sides` と `track` で、左右と間隔が分かる。

**未確認・未実装**:
- lockstep の先回り（`prepare_next_tick`）は、ホイールローダーの関節モードでは行わない。
- 旋回時の内外輪の差。トルク指令・位置指令の関節。
- fleet の機械。

### 16.7 cad_backhoe・cad_dozer・cad_truck の遅れと RTF（各条件 3 回、目安）

- 受け付けるモデル: `cad_backhoe`・`cad_backhoe20`・`cad_dozer`・`cad_truck`（`scripts/bench_ros2_bridge.py` と `scripts/bench_ros2_genesis_rtf.py`）。
- 遅れ: p99 はすべて 15 ms 以下（物理の 1 刻み 10 ms の待ちを含む）。
- realtime: センサーなしは全条件で RTF 1.000、overrun 0。
- lockstep の低下: 運動学的な型 34〜43%、動力学的な型は cad_backhoe 9%、cad_dozer 12%。
- 条件・表・コマンドは [ros2_measurements.ja.md](ros2_measurements.ja.md) §16.7 にあります。

#### 16.7.1 cad_truck 動力学的な型の最初の刻み（荷のリンクのカーネル）

接続の後の最初の刻みで荷台の荷を `payload` のリンクに初めて書くと（`PhysicalSiteTruck.update_payload`。空でも 1 kg）、Genesis の `set_links_mass`・`set_links_COM`・`set_links_inertia` がそれぞれのカーネルを読み込み・コンパイルする（カーネルのキャッシュが温まっていても、合わせて約 0.65〜0.77 s）。そこで、シーンを作るとき（`PhysicalSiteTruck.post_build`。`connect()` の `ensure_built` の中）に空の荷を一度書く（`src/coaria/backends/site_physical.py`）。カーネルのコンパイルは接続の間に済み、最初の刻みは止まらない。計測では、準備運転（`--warmup-commands`）の後から時間を測る。

最初の刻みも含めて、ブリッジの step の最大は 4.4〜9.7 ms で、realtime の overrun は 0 でした。接続は 9〜10 s です。カーネルのキャッシュが冷えたときは測っていません。

条件・表・コマンドは [ros2_measurements.ja.md](ros2_measurements.ja.md) §16.7.1 にあります。

#### 16.7.2 overrun の内訳とブリッジの一定の費用

- `--tick-profile`（既定は off）を付けると、`bridge_status` に刻みごとの遅れと時間の内訳が出ます。計測だけのもので、ブリッジの動きは変わりません。`--frontend cpp` とは一緒に使えません。
- 内訳の項目と取り方は [ros2_internals.ja.md](ros2_internals.ja.md) §16.7.2 にあります。

**結果**

- ブリッジの費用は、機械によらず 1 回の step あたり約 0.44〜0.63 ms です。1 刻みが軽い運動学的な型ほど、低下の割合が大きくなります。
- `deferred` でカメラを描く realtime では、刻みの 5.9〜9.6% が overrun です。ほぼすべてがカメラを描いた刻みで、vis・描画・読み出しが時間の大半か大きな部分を占めます。realtime の既定の `split`（§16.7.3）でこれを減らします。
- 条件・表・コマンドは [ros2_measurements.ja.md](ros2_measurements.ja.md) §16.7.2 にあります。

**学習の速さのつまみ: 1 回の step の刻みの数**

- lockstep の `step` サービスの `Step.Request.ticks`（ベンチの `--ticks-per-command`、既定 2 = 50 Hz の指令）が、1 回の往復で進める物理の刻みの数。ブリッジの費用は 1 回の往復ごとにかかるので、刻みを増やすと 1 刻みあたりの費用が下がる: cad_backhoe 運動学的な型で 1 刻みあたり 0.47 ms（1 刻み）→ 0.25 ms（2 刻み）→ 0.11 ms（5 刻み）、lockstep の RTF は 10.5 → 13.7 → 17.5（どちらも 3 回の平均）。
- 刻みを増やすと指令の周期が下がる（5 刻み = 20 Hz）。指令の周期は連携先（実機側）と決める操作の周期で、学習の速さのためだけに変えるものではない。既定は変えていない。センサー（カメラ・LiDAR・機械の入出力）があるときは 1 回の step は最大 `MAX_IO_STEP_TICKS`（100）刻み。

#### 16.7.3 描画を刻みに分ける: render_mode `split`（realtime の既定）

cad_backhoe・cad_dozer・cad_truck のカメラの描き方です。既定（`--render-mode auto`）は **realtime なら `split`、lockstep なら `deferred`** です。画像と stamp はどちらも同じです。

- `split` は、描画の仕事を別々の刻みに分けます。realtime で刻みが間に合わなくなるのを防ぎます。
- realtime で深度を使うときは、`--render-mode deferred` を避けてください。
- 刻みの割り振り、制限、深度の読み出しは [ros2_sensors.ja.md](ros2_sensors.ja.md) §16.7.3 と §16.7.4 にあります。

## 17. LiDAR と、cad_backhoe・cad_dozer・cad_truck のセンサー

`--lidars roof` で、点群を `/<m>/sensors/lidar/roof`（`sensor_msgs/PointCloud2`）に出します。対象は cad_wl、cad_backhoe、cad_backhoe20、cad_dozer、cad_truck です。イメージは `coaria:ros2-mio` を使います。

- 点群の形、時刻の約束、frame の名前は連携先（実機側）と合意するまで暫定です。
- 既定では地形だけが写ります。`--lidar-objects scene` で粒と積込みのトラックが、`--lidar-objects all` でさらに自分の機械が写ります。
- オプション、トピック、取付、スキャンの時刻は [ros2_sensors.ja.md](ros2_sensors.ja.md) §17 にあります。
- cad_backhoe・cad_backhoe20・cad_dozer・cad_truck の `joint_states` は、LiDAR に関係なく出ます: 作業の関節だけ（cad_backhoe は `swing_joint`・`boom_joint`・`arm_joint`・`bucket_joint`）。走行は `feedback` の `<drive>_velocity`。シミュレーションの真の関節角で、実機のセンサーの代わりではない。`--no-joint-states` で止める。

## 18. 深度画像

`--depth-cameras ego` で、カメラの深度画像（`32FC1`、m、光軸方向の距離）を `/<m>/sensors/camera/<cam>/depth` に出します。`--cameras` にある名前だけを選べます。何も写らない画素は +inf です。

- 値の約束、受け渡し、使えない組み合わせは [ros2_sensors.ja.md](ros2_sensors.ja.md) §18 にあります。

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
- 中継ノードは、時刻の領域が `sim` で、スキーマの id が合う feedback が来て、さらにそれより新しい feedback が来るまで、何も送りません（最初の 1 つは、ブリッジの起動時に残された古い時刻の feedback のことがあるためです）。最新の feedback を受け取ってから有効期限の半分（既定で 0.15 秒）を過ぎた間も、指令が届いたときに期限切れになりうるので送りません。次の feedback が来ると、また送ります。1 秒来ないときは、警告をログに出します。
- realtime だけです。lockstep では、クライアントが `step` サービスで進めます（§6）。
- ブリッジが返す拒否（`commands_rejected`、`last_reject_reason`）は、中継ノードがログに出します。
- `ros2 topic echo /<ns>/feedback` は、メッセージの間に「A message was lost!!!」と出すことがあります。feedback は tick ごと（100 Hz）に keep last 1 で出すため（§3）、CLI が読み飛ばします。中継ノードは最新の 1 つだけを使うので、影響はありません。

### 19.4 テストと確かめたこと

5 機種（cad_wl、cad_backhoe、cad_backhoe20、cad_dozer、cad_truck）で、`Twist` と `JointState` だけで動き、止めると止まることを確かめました。テストは `scripts/ros2_simple_teleop.sh test` で動かします。結果の表は [ros2_internals.ja.md](ros2_internals.ja.md) §19.4 にあります。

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

確かめたこと（WSL2、それぞれ 1 回の実行）: 窓が GL のエラーなしで開き、`ros2 topic pub` で機械が動きました。

- llvmpipe（`--wsl-gpu` なし）では、ほとんどの窓で RTF が 1 を下回りました。WSL2 では `--wsl-gpu` を使ってください（RTF はほぼ 1.00）。
- ビューアありの cad_wl では、最初の指令で 1 つの step が 2.5 秒かかりました。
- 条件・表・コマンドは [ros2_measurements.ja.md](ros2_measurements.ja.md) §19.5 にあります。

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
| `/<名前>/sensors/camera/ego/image_raw`、`camera_info`、`frame_info` | ros2_sensors.ja.md §15.2 と同じ | 機械のカメラ |
| `/<名前>/sensors/lidar/<取付位置>`、`/<名前>/sensors/lidar/<取付位置>/frame_info` | ros2_sensors.ja.md §17.2 と同じ | LiDAR |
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
- `--camera-transport jpeg | png | zstd | h264 | hevc`: `image_raw` の代わりに、圧縮した画像を送ります。全部のカメラに効きます。トピックと `--camera-*` のオプションは ros2_sensors.ja.md §15.8 と同じです。realtime では、全機械の画像を専用のスレッドで圧縮します。圧縮がフィードバックを待たせることはありません。そのため、リセット前の最後の画像が `/sim/reset` の答えのあとに届くことがあります。どちらの画像かは `frame_info` の `epoch` で分かります。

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
- lockstep: `/sim/step` に `ticks` を渡します。1 台に 1 つずつ、指令も一緒に渡せます（`machines[i]` と `commands[i]`）。答えには全機械のフィードバックが入ります。`wait_machines` と `wait_sequences` を渡すと、何台かのトピックの指令が届くのを待ってから進みます。渡した指令が拒否されたときと、待ち時間が切れたときは、場面は進みません。待っている間にブリッジが止まるか失敗すると、`success=false` と理由を返します。自作のクライアントの最初の要求については、§6 を見てください。
- `/sim/reset` は、地形、山、全機械を初めの状態に戻します。時刻は 0 に戻り、epoch は 1 増えます。
- シミュレーションのエラーは場面全体を止めます。`bridge_status` が ERROR になり、プロセスは 1 で終わります。

### 20.6 RTF

- `free_scene.toml`（4 台、粒なし、動力学的な型）: ROS なし 1.66、lockstep 1.61。realtime は 1.00。
- LiDAR とセンサーセットを 4 台すべてに付けると、realtime は 0.96 で、実時間にわずかに届きません。1 台だけなら 1.00 です。
- `lidar_hz` を 5 にするか、LiDAR の数を減らすと軽くなります。
- 条件・表・コマンドは [ros2_measurements.ja.md](ros2_measurements.ja.md) §20.6 にあります。

### 20.7 使えないもの

- 機械の入出力のプロファイル（生の指令）と `--frontend cpp`。これらは 1 台用のブリッジにあります。
- `fleet` の配置。
