# 任意のアダプタ

[English](README.md) | 日本語

アダプタは、COARIA を第三者のフレームワークにつなぎます。Core（`coaria.core`、`machines`、`terrain`、`policies`）は、これらを import しません。

## ROS 2（`ros2/`、docs/ros2.ja.md）

- `config.py`、`buffers.py`、`backend.py`: ROS を使いません（SIM domain の確認、最新優先のスロットと lockstep の FIFO、`coaria.core.interfaces.CommandSimBackend` を作る `make_backend`）。ROS なしでホストでテストします。
- `mapping.py`: `coaria.core.machine` <-> `coaria_msgs`（ビルドしたメッセージが要ります）。
- `bridge.py`: SIM ブリッジのノード。`python3 -m coaria.adapters.ros2.bridge`。`MockMachineBackend` か Genesis（`--backend genesis`。ビューアーなし、既定は CPU（`--device gpu` も可）、10 ms の tick だけ）を動かします。Genesis のモデル: 公開のホイールローダー cad_wl（機械レベルの指令）、または cad_backhoe / cad_backhoe20 / cad_dozer / cad_truck（関節レベルの指令）。`backend.py` の `GENESIS_MODELS` と `SITE_JOINT_MODELS` を参照してください。カメラ、深度画像、LiDAR は opt-in です。モードは `ros2_realtime` と `ros2_lockstep` です。`bridge_status`（診断）を publish します。バックエンドの失敗はログに書いて報告し、黙って捨てません。どのトピックにも真値（Ground Truth）を出しません。
- `scene_bridge.py`、`scene_config.py`（ROS を使わない）: 複数の機械の場面を載せる SIM ブリッジ。`python3 -m coaria.adapters.ros2.scene_bridge --config FILE`。トピックは機械の名前ごと。場面全体は `/sim/step` と `/sim/reset`（docs/ros2.ja.md §20）。`scene_sensors.py`: 機械ごとのカメラ、LiDAR、センサーセット。
- `tracker.py`: `TrackerNode`。`python3 -m coaria.adapters.ros2.tracker`。目標（`/<machine>/target`、スキーマ `wheel_loader_target/0.1`）-> `coaria.control.TargetTracker` -> `/<machine>/command`。Realtime（トピックか、同じプロセスの上位の制御）か lockstep（ブリッジの `step` サービスを動かす）。
- `planner.py`: `PlannerNode`。フィードバックから作った Observation で `dig` か `raise_lower` を動かし、目標を publish します。
- メッセージ: `ros2/coaria_msgs`（MachineCommand、MachineFeedback、Step.srv、Reset.srv、SceneStep.srv、SceneReset.srv）と `ros2/coaria_io_msgs`（MachineIoInfo。機械の入出力のプロファイル用）。
- Docker の中で動きます: `scripts/ros2_docker.sh {build,test,bench,shell}`（ROS 2 Jazzy、`docker/Dockerfile.ros2`、ネットワークなし、SIM domain 42）と、`scripts/ros2_docker.sh {build,test,bench,shell}-genesis`（ROS 2 + Genesis、`docker/Dockerfile.ros2-genesis`、docs/ros2.ja.md §12）。
- ブリッジとノードは SIM 以外の ROS domain を拒否します。
- `scripts/ros2_docker.sh test` を引数なしで実行すると、設定とブリッジのテストだけを流します。M4 には `tests/test_ros2_tracking.py tests/test_target_tracking.py` を明示して渡してください。
- POSIX 共有メモリを使う C++ の ROS の前段（実験的、opt-in の `--frontend cpp`。既定は `--frontend python` のまま）: `shm.py`（セグメントの配置）、`shm_host.py`（ROS を使わない物理のホスト）、`ros2/coaria_bridge_cpp`。docs/ros2.ja.md §13。
- `machine_io/`（+ `machine_io_demo.py`、`machine_io_eval.py`）: 機械の入出力のプロファイル、アルゴリズム側のノード、サンプルのアルゴリズム（docs/machine_io.ja.md、`scripts/ros2_machine_io.sh`）。
- `samples/`: SIM ブリッジにつなぐサンプルのノード。`simple_teleop.py` は、標準のメッセージ（`cmd_vel` の Twist、`joint_cmd` の JointState）を、サンプルの関節の変換向けの `MachineCommand` に中継します。`teleop_mapping.py` はその ROS を使わない部分です（docs/ros2.ja.md §19、`scripts/ros2_simple_teleop.sh`）。
- `ext_topics/`: 任意の拡張。シミュレーターの上で、1 つの外部の ROS 2 のトピックの組を使うためのブリッジ（docs/ext_topics_bridge.ja.md、`scripts/ros2_ext_topics.sh`）。

## 未実装

- LeRobot: 連携先（実機側）と互換の Robot のアダプタと Gymnasium の環境。バージョンを固定します。
- Eden、OpenPI、GR00T、Gymnasium: 任意。Core の依存にはしません。
