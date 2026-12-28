# COARIA のアーキテクチャ

[English](architecture.md) | 日本語

COARIA（Construction Operations Architecture for Robotics Integration and Autonomy）は、建機の自動化をロボティクスの方法で進めるための土台です。この文書は、これから読む人・手を入れる人のために、コードの構成と動き方をまとめます。アルゴリズムの式は [algorithms.ja.md](algorithms.ja.md) にあります。

- 対象の版: `coaria` 0.1.0、契約 `INTERFACE_VERSION = "0.4.0"`（暫定）。
- 確認の方法: ソース（`src/coaria/**`、`scripts/run_*.py`、`configs/`、`docker/`）を読んで書きました。数値の多くは実測値（各1回が多い）です。
- 用語: 「暫定」は、連携先（実機側）と合意していない、または実機と照合していない値や約束です。
- Genesis の標準の機能と COARIA のオリジナルの区分けは [genesis_vs_original.ja.md](genesis_vs_original.ja.md) にあります。
- 土砂・砕石・岩の表し方（高さ場、剛体粒、コンベヤ、荷台、表示だけの部分）は [terrain_materials.ja.md](terrain_materials.ja.md) にあります（スクリーンショット付き）。

## 目次

<!-- toc:start -->
- [1. 目的と方針](#1-目的と方針)
- [2. 層と依存の規則](#2-層と依存の規則)
  - [2.1 パッケージの一覧](#21-パッケージの一覧)
  - [2.2 依存の向き](#22-依存の向き)
- [3. 契約](#3-契約)
  - [3.1 型の一覧](#31-型の一覧)
  - [3.2 2つの層の指令](#32-2つの層の指令)
  - [3.3 時刻・期限・sequence](#33-時刻期限sequence)
  - [3.4 Ground Truth の分離](#34-ground-truth-の分離)
- [4. Backend](#4-backend)
- [5. メインループ](#5-メインループ)
  - [5.1 周期](#51-周期)
  - [5.2 `genesis_wl` の 1 制御ステップ](#52-genesis_wl-の-1-制御ステップ)
  - [5.3 `genesis_site` と `genesis_fleet`](#53-genesis_site-と-genesis_fleet)
- [6. プロセスとスレッド](#6-プロセスとスレッド)
- [7. データの流れ](#7-データの流れ)
  - [7.1 掘削（`genesis_wl`、同期描画）](#71-掘削genesis_wl同期描画)
  - [7.2 体積の台帳](#72-体積の台帳)
- [8. 描画ソフト](#8-描画ソフト)
  - [8.1 版](#81-版)
  - [8.2 ラスタライザ（既定）](#82-ラスタライザ既定)
  - [8.3 描画の設定（`rendering/quality.py`）](#83-描画の設定renderingqualitypy)
  - [8.4 レイトレーサ（LuisaRender、`--renderer raytracer`）](#84-レイトレーサluisarender--renderer-raytracer)
  - [8.5 Nyx（実験的）](#85-nyx実験的)
  - [8.6 その他](#86-その他)
- [9. 設定と入口](#9-設定と入口)
  - [9.1 設定](#91-設定)
  - [9.2 入口](#92-入口)
  - [9.3 Docker](#93-docker)
- [10. 出力の置き場所](#10-出力の置き場所)
- [11. 機械レベルの駆動と ROS 2](#11-機械レベルの駆動と-ros-2)
  - [11.1 Genesis のホイールローダーを MachineCommand で動かす](#111-genesis-のホイールローダーを-machinecommand-で動かす)
  - [11.2 ROS 2 アダプタ（`src/coaria/adapters/ros2`）](#112-ros-2-アダプタsrccoariaadaptersros2)
  - [11.3 目標値の追従（`coaria.control`）](#113-目標値の追従coariacontrol)
- [12. 未確認・制約](#12-未確認制約)
<!-- toc:end -->

## 1. 目的と方針

- シミュレーションは、実機と同じ形の契約（指令・観測・時刻の規則）を使います。同じ契約なので、実機とつなぐことも可能です。
- 計画とルールベースのアルゴリズム、目標値への追従制御は、ROS 2 側に置く想定です（DEVELOPMENT_ROADMAP.ja.md）。
- Core は Genesis・ROS 2・LeRobot・torch・numba に依存しません。Backend と Policy は、それぞれ取り替えられます。
- 土の物理の厳密さより、作業が成り立つこと、実時間で動くこと、カメラ画像の写実性と多様性を優先します。

```mermaid
flowchart LR
  subgraph ROS2["ROS 2 側（計画・ルールベース・追従制御）"]
    plan[計画 / 作業手順] --> track[目標値への追従制御]
  end
  subgraph SIM["COARIA（シミュレータ）"]
    drive[駆動モデル<br/>エンジン・油圧・走行] --> phys[物理<br/>Genesis + T0 地形]
    phys --> fb[MachineFeedback]
  end
  REAL["実機の ECU（電子制御ユニット）<br/>（連携先の側。COARIA に含まない）"]
  track -- MachineCommand --> drive
  fb -- 実機で得られる量 --> track
  track -. 同じ MachineCommand .-> REAL
```

## 2. 層と依存の規則

### 2.1 パッケージの一覧

| パッケージ | 役割 | 外部ライブラリ |
|---|---|---|
| `coaria.core` | 契約の型（`Stamp`、`Observation`、`Action`、`MachineSchema` / `MachineCommand` / `MachineFeedback`、関節の指令の `JointDrive` / `JOINT_MODES`）、機械 I/O のプロファイル（`machine_io.py`: `ActuationProfile`）、センサーセット（`sensors.py`）、改名した名前と非推奨の別名（`naming.py`）、プロトコル（`RobotBackend`、`SimulationBackend`、`CommandSimBackend`、`Policy`）、設定、直接実行のループ | 標準ライブラリのみ（NumPy もなし） |
| `coaria.machines` | 機械レベルの駆動モデル（`wheel_loader.py`: エンジン・油圧・走行）、機械 I/O の名前（`wheel_loader_io.py`、`site_machine_io.py`）、機械パッケージ（`package.py`: `$COARIA_MACHINE_PATH`、種類 `custom` も）、機械パッケージの確認のツール（`check.py`、`check_custom.py`） | 標準ライブラリのみ。確認のツール（`python -m coaria.machines.check`）だけ NumPy |
| `coaria.joint_io` | 関節レベルの指令への変換（`ConvertingBackend`。ROS 2 の `--joint-converter`） | 標準ライブラリのみ |
| `coaria.machine_io` | 機械 I/O: RAW のプロファイル、センサーセットのシミュレーション、`MachineIoBackend`（[machine_io.ja.md](machine_io.ja.md)） | 標準ライブラリのみ（ファイルの読み込みだけ PyYAML を遅延 import） |
| `coaria.terrain` | T0 高さ場の地形と台帳（`heightfield.py`）、荷台の積荷（`vessel.py`） | NumPy（numba は遅延 import。なければ NumPy） |
| `coaria.robots` | 機械モデル（URDF の生成・正規化、寸法、運動学、サスペンション） | NumPy（numba は遅延 import。trimesh / fast_simplification は CAD モデルの生成時だけ遅延 import） |
| `coaria.policies` | スクリプトの上位の制御（掘削、トラック積込み、バックホウ・ブルドーザー・ダンプトラック） | NumPy |
| `coaria.rendering` | 描画の設定（レンダラー × 品質）、カメラ画像の後処理、地形の表示色、LiDAR | NumPy（numba は遅延 import。なければ NumPy。JPEG のときだけ PIL） |
| `coaria.backends` | Mock と Genesis の Backend、描画の組み立て、描画ワーカー | NumPy、trimesh。Genesis・numba と、粒子のパッチの torch は遅延 import |
| `coaria.backends.parts` | Genesis の Backend が共通に使う部品: `util`（小さな補助関数）、`unit`（機械のユニットのプロトコル、§4）、`tool`（道具 1 つと T0 地形のやりとり）、`grain_pool`（剛体粒プール）、`pool_scene`（シーンの中の粒プールと道具の代理）、`grain_sources`（ブレードと傾けた荷台から出る粒）、`scene_draw`（表示用のメッシュ）、`wheel_support`（車輪支持の箱）、`loader_dynamics` / `loader_kinematics`（動力学的な型 / 運動学的な型のホイールローダー）、`truck_body`（ダンプトラックの剛体）、`truck_bed`（荷台の材料の出入り）、`taps`（センサーセットのセンサーが機械で測る量） | NumPy、trimesh。Genesis・numba は遅延 import |
| `coaria.control` | 目標値の追従（`TargetTracker`: `Action` の4値 → `wheel_loader/0.1` の入力）、短いルール列（`RaiseLowerPolicy`）、作業装置の手順（`FrontSequencer` / `make_sequencer`）、経路の追従（`PurePursuit` / `PathFollowerParams`）。§11.3 | 標準ライブラリのみ |
| `coaria.adapters` | 外部との接続。ROS 2 の SIM ブリッジと各ノード（`adapters/ros2`、§11.2）。LeRobot のデータセット用の記録（`adapters/lerobot`） | ROS なし: `config`、`scene_config`、`buffers`、`backend`、`convert`、`camera_encode` / `camera_out`、`topic_map`、`tick_profile`、`shm` / `shm_host`。rclpy と `coaria_msgs`: `mapping` とノード（`bridge`、`scene_bridge`、`tracker`、`planner`、`machine_io/`、`samples/`、`ext_topics/`） |
| `scripts/` | 実行・計測・校正・動画化の入口 | 各種 |

### 2.2 依存の向き

```mermaid
flowchart TD
  scripts[scripts/run_*.py] --> backends
  scripts --> policies
  cli[coaria.cli] --> backends
  cli --> core
  cli --> policies
  adapters[coaria.adapters.ros2] --> core
  adapters --> control
  adapters -. bridge のみ .-> ros[(rclpy / coaria_msgs)]
  control[coaria.control] --> core
  control --> machines
  backends --> core
  backends --> machines
  backends --> terrain
  backends --> robots
  backends --> rendering
  backends -. 遅延 import .-> genesis[(Genesis 1.5.0)]
  policies --> core
  policies --> robots
  policies --> machines
  robots --> terrain
  robots -. 遅延 import .-> machines
  machines --> core
  terrain --> numpy[(NumPy)]
  rendering --> numpy
```

下の図は、同じ規則を層の重なりで描いた模式図です。外側の層は内側の層を import できますが、逆はできません（下の例外は図に入れていません）。

![層と依存の向き。内側ほど依存が少ない](images/architecture/layers.png)

*模式図。内側から「標準ライブラリだけ」「import 時は NumPy だけ（trimesh・PIL・numba は使うときに読み込む）」「Backend（Genesis は遅延 import）」「ROS 2 アダプタ」の順。torch は粒子のパッチ（`backends/genesis_granular.py`）だけが遅延 import します。LeRobot は import しません。作り方: `scripts/docs_figures/architecture.py`（`fig_layers`）。*

規則:

- `core`、`machines`、`joint_io`、`machine_io`、`terrain`、`policies` は Genesis・ROS・torch・LeRobot を import しません。`core`、`machines`（確認のツールを除く）、`joint_io`、`machine_io` は NumPy も使いません。`terrain`・`robots`・`rendering` は NumPy と、任意の numba（遅延 import。なければ NumPy）を使います。
  - `tests/test_machine_contract.py` が、`coaria.core.machine`・`coaria.machines.wheel_loader`・`coaria.backends.mock_machine` の import 後に numpy・genesis・torch・rclpy・lerobot が読まれていないことを確かめます。
- `coaria.control` は標準ライブラリだけです（NumPy もなし）。`tests/test_target_tracking.py` が、import 後に torch・genesis・rclpy・numpy が読まれていないことを確かめます。
- `coaria.adapters.ros2` の ROS なしのモジュール（§2.1 の表）は rclpy を import しません。ROS のない環境でテストできます。
- Genesis は Backend の中で、使うときに import します。`import coaria` だけでは Genesis は要りません。
- 現場のシーン用の暫定の指令と状態の型（`SiteDriveCommand`、`SiteJointCommand`、`SiteState`）は `coaria.robots.site_commands`（標準ライブラリのみ）にあります。`coaria.policies.site_scripts` は、`backends` を import せずにこの型を使います。Core の `MachineCommand` とは別の型です。
- 例外: 機械パッケージの確認のツール（`coaria.machines.check`、`check_custom`）は、使うときに `backends`、`policies`、`adapters.ros2.samples` などを import します。`robots/clearance.py` は、メッシュの読み込みに `rendering.lidar_objects` を遅延 import します。`robots/packaged.py` は、機械パッケージのクローラーの値のために `backends.site_physical` を遅延 import します。
- ROS 2 は外部の Adapter です。物理ループは publish / spin / 画像変換を待ちません（CLAUDE.md）。

## 3. 契約

詳細は [interface_contract.ja.md](interface_contract.ja.md) にあります。ここでは構造だけを示します。

### 3.1 型の一覧

| 型 | 場所 | 中身 |
|---|---|---|
| `Stamp(ns, domain, epoch)` | `core/contracts.py` | 整数 ns、時刻領域（`SIM` / `ROS` / `REPLAY` / `STEADY`）、リセットの識別子 |
| `RobotState` | 同上 | 車速 [m/s]、屈曲角・ブーム角・バケット角 [rad] |
| `SensorFrame` | 同上 | 名前、取得時刻、frame_id、encoding、形、dtype、device、payload（記述子のみ。所有権の管理はない） |
| `Observation` | 同上 | `stamp`、`state`、`sensors`、`machine`（`MachineFeedback`、省略可） |
| `Action` | 同上 | 上位の目標値4つ（目標車速、目標屈曲角、ブーム・バケットの目標角速度）と `stamp`、`valid_until_ns`、`sequence` |
| `MachineSchema` / `ChannelSpec` | `core/machine.py` | 機種ごとの入力・出力チャンネル（名前、単位、範囲、解放値、離散値）と `fallback` |
| `MachineCommand` | 同上 | 機械レベルの指令（ペダル・レバー・スイッチ。正規化）。スキーマの順の値 |
| `MachineFeedback` | 同上 | 実機で得られる量、`command_state`（`NO_COMMAND` / `ACTIVE` / `EXPIRED`）、最後に受け付けた sequence、効いている入力 |
| `Capabilities` | `core/contracts.py` | Backend の名前、シミュレーションか、step / reset の可否、デバイス（`devices`）、センサー名、値の出どころ（`state_source`、既定 `"ideal"`） |

### 3.2 2つの層の指令

| 層 | 型 | 使う所 | 状態 |
|---|---|---|---|
| 上位の目標値 | `Action`（4値） | `coaria.policies` のスクリプト、学習 | Genesis の WL・Mock・複数台デモで動く |
| 機械レベル | `MachineCommand`（`wheel_loader/0.1`） | ROS 2 側の追従制御から、シミュレータ・実機へ | `MockMachineBackend` と、Genesis の WL（`control_mode="machine"`、§11.1）で動く。機械 I/O の RAW のプロファイル（`coaria.machine_io`）も同じ型 |
| 関節レベル | `MachineCommand`（`<model>_joints/0.1`。駆動する関節ごとの角速度） | ROS 2 の `--joint-converter`（`coaria.joint_io`）から、駆動モデルを通さずに関節へ | Genesis の WL（`control_mode="joint"`）と、`genesis_site` の機械（`site_joint.SiteJointBackend`）で動く |

目標値を機械レベルの指令に変える追従制御は `coaria.control.TargetTracker` です（§11.3）。ROS 2 の tracker ノードと、ROS なしの直接経路で、同じものを使います。

### 3.3 時刻・期限・sequence

受け手は次をすべて確かめます（`Action.valid_at`、`core.machine.validate_command`）。

- `stamp.domain` と `stamp.epoch` が受け手の時計と一致する。
- `stamp.ns <= now.ns < valid_until_ns`（期限は排他的）。
- `sequence` が前に受け付けた値より大きい。
- 機械レベルでは、スキーマ ID の一致、範囲内・有限・離散値の集合に入ること。範囲外は丸めずに `ValueError` で拒否します。

`reset` のたびに epoch が1つ増えます。前の epoch の指令と画像は捨てます。

期限が切れたとき:

| Backend | 動作 |
|---|---|
| `mock`、`genesis_wl`（Action） | 車速の目標を 0 にし、作業機は今の目標に保持 |
| `mock_machine`、`genesis_wl`（`control_mode="machine"`） | スキーマの `fallback`（解放値 ＋ `service_brake = 1` ＋ `direction = 0`）を使い、`EXPIRED` を返す |
| `TargetTracker`（目標値） | 車速 0 ＋ ブレーキ、屈曲・作業機は今の角度で保持 |

### 3.4 Ground Truth の分離

- 上位の制御に渡すのは `Observation` だけです。実機で得られない真値（正確な土量、地形、真の姿勢）は入れません。
- 真値は Backend ごとの `GroundTruth`（`genesis_wl.GroundTruth`、`site_unit.SiteGroundTruth`）で、`ground_truth()` から取り出します。用途はログ、評価、プロットです。
- 上位の制御が使う「シナリオの既知値」（土山の位置、トラックの位置、掘削時のブーム角の校正値など）は、作業前に分かる計画として構築時に渡します。毎ステップの真値ではありません。
- 描画で使う深度は、空とかすみを描くためだけに使い、`Observation` には入れません。

## 4. Backend

| 名前 | 場所 | 物理 | 指令 | 地形 | 描画 |
|---|---|---|---|---|---|
| `mock` | `backends/mock.py` | なし（玩具の状態遷移） | `Action` | なし | なし |
| `mock_machine` | `backends/mock_machine.py` | なし。駆動モデル（`machines.wheel_loader`）＋質点の速度＋関節角の積分 | `MachineCommand` | なし | なし |
| `genesis_wl` | `backends/genesis_wl.py`、`backends/wl_scene.py` | ホイールローダー 1 台と、置くこともできる停車したダンプトラック。機械が 1 台の `machine_scene` として動く。レイトレーサと Nyx を使うときは専用のシーンで動く（`backends/wl_own_scene.py`）。既定の動力学的な型（`motion="dynamic"`）は Genesis の剛体（ホイールローダー、車輪支持の箱、剛体粒プール、トラックの箱）。運動学的な型（`motion="kinematic"`）は車体と関節の姿勢を指令から直接置く。実験的な粒子のパッチ（`granular`、[granular_entities.ja.md](granular_entities.ja.md)）もある | `Action`、`MachineCommand`（`control_mode="machine"`、§11.1）、関節の指令（`control_mode="joint"`） | T0 | sync / async（ワーカー） / deferred |
| `genesis_site` | `backends/genesis_site.py`、`backends/site_scene.py` | バックホウ・ドーザー・ダンプトラックのどれか 1 台。機械が 1 台の `machine_scene` として動く。レイトレーサと Nyx を使うときは専用のシーンで動く（`backends/site_own_scene.py`）。既定の動力学的な型（`motion="dynamic"`）は Genesis の剛体（`backends/site_physical.py`）。運動学的な型（`motion="kinematic"`）では、機械の物理はなし（Genesis は描画に使い、剛体粒プールか粒子があるときだけ step する） | 暫定の `SiteDriveCommand`（`robots/site_commands.py`）。関節ごとの指令（`SiteJointCommand`）は `backends/site_joint.py` | T0＋剛体粒（`run_site.py` の既定。`--grains 0` で T0 だけ） | sync / deferred / split |
| `genesis_fleet` | `backends/genesis_fleet.py`、`backends/fleet_scene.py` | バックホウ（油圧ショベル）、ホイールローダー、ダンプトラック 2 台。採石場の地面と壁の中に、4 台の機械を置いた `machine_scene` です。レイトレーサか Nyx を使うときは専用のシーン（`backends/fleet_own_scene.py`）で動きます。ダンプトラックはいつも Genesis の剛体です。バックホウとホイールローダーも、既定の動力学的な型（`motion="dynamic"`）では剛体です（`backends/site_physical.py`、`backends/fleet_physical.py`）。`motion="kinematic"` では、この 2 台は運動学的な型です。剛体粒は既定で入ります | バックホウ: 暫定の `SiteDriveCommand`。ホイールローダー: `Action`。ダンプトラック: 車輪の速度（`SiteJointCommand`） | T0（共有）＋剛体粒（`--grains 0` で T0 だけ） | sync / deferred |
| `machine_scene` | `backends/machine_scene.py` | 名前を付けた機械を何台でも動かす。運動モデルは機械ごと。既定の動力学的な型の機械は Genesis の剛体で、物理だけのシーンに入る（`backends/scene_physics.py`。既定は CPU、`device="gpu"` で GPU）。描画は別のシーン（`backends/scene_view.py`）。剛体粒は任意で、すべての機械が共有する（`backends/scene_grains.py`）。実験的な機能として、機械 1 台が扱う土を GPU で粒子にできる（`backends/scene_particles.py`）。機械ごとに LiDAR とセンサーセットを付けられる（`backends/scene_sensors.py`）。ベルトコンベヤも置ける（`backends/parts/conveyor.py`）。全機械が運動学的な型で、粒も粒子もカメラもビューアもなければ、Genesis を読み込まない | 機械ごとに、関節ごとの `MachineCommand` | T0（共有） | sync / deferred / split |

補足:

- `genesis_wl` は `RobotBackend` / `SimulationBackend` のプロトコルを満たします（`connect`、`disconnect`、`observe`、`send_action`、`reset`、`step`）。`genesis_site` と `genesis_fleet` はデモ用のシミュレータで、このプロトコルの形ではありません（`SiteSimulator.send/step`、`FleetSimulator.step`）。
- 機械のユニット: ユニット（`backends/parts/unit.py`）は機械 1 台を受け持ち、その姿勢、関節、指令の目標、道具の姿勢と、動力学的な型ではシミュレーションの剛体を持ちます。残り（地形、粒、粒子、荷台の荷、センサー、`scene.step`、時計）はホスト（`MachineScene`。専用のシーンでは `OwnSceneLoader`、`OwnSceneSite`、`OwnSceneFleet`）が持ち、地形をユニットに渡します。
  - `genesis_wl`: `MachineScene` の中の 1 台です。`KinematicLoader` か `DynamicLoader`（`parts/loader_kinematics.py`、`parts/loader_dynamics.py`）です。
  - `genesis_site`: `MachineScene` の中の 1 台です。`KinematicSiteUnit`、`CrawlerUnit`、`TruckUnit` のどれかで、`make_site_unit`（`backends/site_unit.py`）が選びます。
  - `genesis_fleet`: `MachineScene` の中の 4 台です。バックホウとダンプトラック（`TruckUnit`）は `make_site_unit` で作り、ホイールローダーは `KinematicLoader` か `PhysicalLoader`（`backends/fleet_physical.py`）です。
  - `machine_scene`（`MachineScene`）: ホイールローダーは `PhysicalLoader` か `KinematicLoader`、ほかは `make_site_unit` で作ります。1 台ごとに `SceneMachine` が 1 つあります。
- 機種:
  - ホイールローダー: `cad_wl`（assets/models）。手元の機械モデル（配布しないモデル。Docker ではフォルダを `COARIA_LOCAL_ASSETS` で指定）も使えます（[machine_io.ja.md](machine_io.ja.md) §11）。
  - 現場のシーン（`genesis_site`）の機械: `cad_backhoe` / `cad_dozer` / `cad_truck`、20t の `cad_backhoe20`（MJCF から変換）。運動学的な型と動力学的な型の扱いは [algorithms.ja.md §6](algorithms.ja.md#6-バックホウブルドーザーダンプトラック運動学的な型と動力学的な型)。
  - ダンプトラック: `cad_truck`（assets/models。寸法は `robots/dump_truck.py`）。
  - 機械パッケージ: ソースの外の機械（URDF と `coaria_machine.toml`）を、`$COARIA_MACHINE_PATH` かスクリプトの `--machine-file` で足します（`machines/package.py`）。種類は excavator・dozer・wheel_loader・dump_truck と、独自の機構の `custom` です。形式は [extending/machine_package_format.ja.md](extending/machine_package_format.ja.md)、手順は [extending/tutorial_own_machine.ja.md](extending/tutorial_own_machine.ja.md) にあります。
- `genesis_site` の建機の動力学的な型: 対象は `cad_truck`（車輪・サスペンション・ヒンジの荷台）と、`cad_backhoe` / `cad_backhoe20` / `cad_dozer`（ローラーで支えるクローラー、トルク上限つきの関節）と、クローラー（excavator・dozer・custom）とダンプトラックの機械パッケージです（`site_physical.is_physical_site_machine`）。ほかの機種で `dynamic` を指定するとエラーです。T0 の道具の反力は、動きを妨げる向きの力としてだけ道具のリンクに加えます。トルク上限などの値は暫定です。
- 関節ごとの指令: `site_joint.SiteJointBackend` は、駆動する関節と左右の履帯・車輪の角速度を受け取ります。対象は `cad_backhoe` / `cad_backhoe20` / `cad_dozer` / `cad_truck` と、`genesis_site` で動く種類の機械パッケージです。ROS 2 の Adapter（`adapters/ros2/backend.py`）から使います。
- CLI（`coaria run`）が使えるのは `mock` だけです。`configs/genesis.example.toml` と `configs/real.example.toml` は設計例で、`RunConfig` は `mock` 以外を拒否します。

## 5. メインループ

### 5.1 周期

| 項目 | 既定 | 設定 |
|---|---|---|
| 物理 | 100 Hz（`dt = 0.01 s`、Genesis の substeps 2） | `physics_hz`、`substeps` |
| 制御（上位の制御） | 20 Hz（物理 5 tick ごと） | スクリプトの `control_hz` |
| 地形の全体の緩和・岩の統合 | 20 Hz | `terrain_hz` |
| カメラ | 20 Hz | `camera_hz` / `--camera-hz` |

物理の周期は 1e9 を割り切ること（時刻を整数 ns で表すため）、ほかの周期は物理の周期を割り切ることを、構築時に確かめます。IMU の周期は `RunConfig` にあるだけです。LiDAR は、Mock（`mock_machine`）、Genesis のホイールローダー、cad_backhoe・cad_backhoe20・cad_dozer・cad_truck、機械パッケージの Backend の `lidar_hz`（既定 10 Hz）で撃ちます。

200 ms の間に、どの処理が何回起きるかを並べた模式図です。周期の値は `RunConfig` の既定値から読んでいます。

![周期の模式図。物理100 Hz、制御・地形の緩和・カメラ20 Hz](images/architecture/rates.png)

*模式図。縦線が1回の実行です。制御・地形の全体の緩和・カメラは、物理の5 tick ごとにそろって起きます。灰色の破線（IMU、LiDAR）は `RunConfig` の既定の値ですが、このループでは動かしません。センサーセットの IMU はセットに書いた周期（[machine_io.ja.md](machine_io.ja.md) §5）で、LiDAR は Backend ごとの `lidar_hz`（上）で動きます。作り方: `scripts/docs_figures/architecture.py`（`fig_rates`）。*

### 5.2 `genesis_wl` の 1 制御ステップ

`step(ticks)` は物理 tick を `ticks` 回まわします。下は既定の動力学的な型の 1 tick の中身です。運動学的な型では、車体と関節の姿勢を指令から直接置き、地形の反力は加えません:

```mermaid
flowchart TD
  A[指令の期限を確認<br/>切れていたら None] --> B[_apply_action<br/>関節の位置目標・車輪の速度目標]
  B --> C[_terrain_tick<br/>バケット姿勢 → interact → 局所緩和<br/>terrain_hz の tick では全体の緩和<br/>反力を bucket_link へ]
  C --> D[_update_support<br/>車輪ごとの支持の箱を移動]
  D --> E{terrain_hz の tick?}
  E -- はい --> F[GrainPool.update<br/>岩を高さ場・積載へ戻す]
  E -- いいえ --> G
  F --> G[scene.step<br/>Genesis の剛体]
  G --> H[tick += 1]
  H --> I{カメラの周期?}
  I -- 同期 --> J[表示メッシュ更新 → 描画 → 画像の後処理]
  I -- 非同期 --> K[スナップショットをワーカーへ<br/>待つ / 飛ばす]
  I -- いいえ --> L[次の tick]
```

最後の tick の後、非同期なら届いたフレームを受け取り（`poll`）、`observe()` を返します。

- 指令の適用（`_apply_action`。中身はユニットの `DynamicLoader.apply_action`）:
  - 屈曲: 目標角へ、`steer_rate`（0.5 rad/s）以内で目標を動かす。
  - ブーム・バケット: 目標の角速度を積分して位置目標にする。目標は関節から 0.1 rad より先へ行かない（ワインドアップ防止）。
  - 関節は Genesis の位置制御（PD）。車輪は速度制御で、目標を 1.5 m/s² で傾斜させる。車輪のトルクの上限は `tractive_force / 4 × r`。
  - これらの値は暫定で、機械の値ではありません。
- `control_mode="machine"` では、`_apply_action` の代わりに `_apply_machine` を呼びます（§11.1）。`"joint"` では `_apply_joint` です。
- シミュレーションの剛体と、描く機械は、別々の Genesis のシーンにあります（§5.3 の `machine_scene`）。指令の適用、`_terrain_tick`、`_update_support` はバックエンドが行い、`MachineScene.advance` が上の順に呼びます。剛体、粒、粒子、カメラ、ビューアのどれもなければ、Genesis を読み込みません。
- レイトレーサか Nyx を使うとき（`wl_own_scene.OwnSceneLoader`）は、物理と描画を 1 つの Genesis のシーンで行います。順番は同じです。
- 地形と Genesis の結合は外力（レンチ）1つです。土山は Genesis の衝突体ではなく、車輪だけが支持の箱に乗ります。

### 5.3 `genesis_site` と `genesis_fleet`

- `genesis_site`（`SiteSimulator.step`）: 機械が 1 台の `MachineScene` の物理 tick（`MachineScene.advance`。下を参照）を進め、カメラの周期が来ていれば描画します。
- レイトレーサか Nyx を使う `genesis_site`（`site_own_scene.OwnSceneSite`）: 物理と描画を 1 つの Genesis のシーンで行います。運動学的な型（`_tick_once`）: 走行・関節を積分 → 車体を高さ場に置く → 道具の姿勢 → `interact` → 局所緩和 → 荷台（ダンプトラック cad_truck） → 20 Hz で全体の緩和。剛体粒プール（`run_site.py` の既定）があるときは、続けて道具の代理を動かし、`scene.step` を呼びます。なければ step しません。描画はカメラの周期で同じプロセス内で行います。
  - 動力学的な型（`_tick_dynamic`）: 前の step の姿勢で道具と地形を計算 → 反力を道具に加え、指令を車輪・ローラーと関節の目標にする → 荷台（ダンプトラック） → 20 Hz で全体の緩和 → 支持の箱・板を動かす → `scene.step` → 機械の姿勢と関節を読む。
- `genesis_fleet`（`FleetSimulator.step`、制御周期ごと）: 配車の合図と上位の制御（`policies/fleet_demo.py` の `FleetDirector`）が 4 台の指令を決める → `MachineScene` の物理 tick（`MachineScene.advance`、下記）を繰り返す → カメラがあれば描画。
  - レイトレーサか Nyx を使うとき（`fleet_own_scene.OwnSceneFleet`）: 物理と描画を 1 つの Genesis のシーンで行います。tick の中の順は、型によって違います。運動学的な型: ダンプの車輪の指令 → `scene.step` → ダンプの姿勢を読む → バックホウ → ホイールローダー。動力学的な型: ダンプの車輪の指令 → バックホウ → ホイールローダー → `scene.step` → 4 台の状態を読む。荷台の緩和は 5 tick ごとです。
- `machine_scene`（`MachineScene._tick`）: 全機械の指令 → 設定に書いた順に 1 台ずつ、動きと、道具と地形の計算（荷台の上でこぼした分は荷台へ） → コンベヤ → 荷台の荷: 放土と緩和 → 20 Hz で全体の緩和（どの道具が塞いでいるセルも除く） → 動力学的な型の機械か、粒か、粒子があれば、履帯の下の板、車輪の下の箱、道具の代理を動かし、粒に粘着の力を加えて `scene.step`、姿勢を読む。止まった粒と粒子は 20 Hz で戻す → 時計 → 10 Hz で機械どうしの距離 → カメラの周期で描画 → 周期の来たセンサーセットと LiDAR。時計（`SimClock`）と指令の規則（`CommandSlot`）は `coaria.core` にあります。機械と場面の形は `MachinePort` と `SceneBackend`（`core/interfaces.py`）です。

## 6. プロセスとスレッド

- 既定は1プロセスです。上位の制御、物理、地形、描画を同じスレッドで順に実行します。
- ほかに並行して動くもの: 実時間の LiDAR のスキャン（LiDAR ごとのワーカースレッド、`backends/lidar_producer.py`）、numba の並列カーネルのスレッド（`COARIA_LIDAR_MESH_THREADS`）、ROS 2 ブリッジの C++ のフロントエンド（任意、`--frontend cpp`。共有メモリでつながる別プロセス）。`genesis_site` の `split` 描画は、カメラの仕事を物理 tick に分けるだけで、同じスレッドです。
- `genesis_wl` の非同期描画（`render_mode="async"`）は、描画ワーカーのプロセスを1つ足します。描画にスレッドは使いません。
  - 理由: Genesis / pyrender のスレッド安全性は未確認。OpenGL のコンテキストは作ったスレッドに結びつく。Python のスレッドでは CPU 処理が GIL で並列にならない。
  - 起動: `python -m coaria.backends.wl_render_worker <fd>` を subprocess で起動し、socketpair を multiprocessing の `Connection` で包みます。spawn（呼び出し側の main を再 import する）と fork（Genesis / GL の状態がある）は使いません。
  - ワーカーは表示専用の Genesis シーン（同じ URDF、岩のメッシュ、背景、カメラ）を持ち、物理は回しません。`gs.init(backend=gs.cpu)` で起動します。

```mermaid
sequenceDiagram
  participant P as 物理プロセス
  participant SHM as 共有メモリ
  participant W as 描画ワーカー
  P->>W: 設定、共有メモリ名（起動時）
  W-->>P: ready（シーン構築とウォームアップ後）
  loop カメラの周期
    P->>SHM: 地形の高さ（revision が変わったときだけ）
    P->>W: スナップショット（qpos、岩の姿勢、カメラ姿勢、stamp、epoch、seq）
    Note over P: 物理は先へ進む
    W->>SHM: カメラごとの RGB（描画＋画像の後処理）
    W-->>P: frame（seq、stamp、epoch、描画時間）
    P->>P: RGB をコピーし、取得時刻の stamp を付ける
  end
```

- 同時に処理中のフレームは最大1つです。スナップショットを送ってからフレームが届くまで、共有メモリはワーカーのものです。それ以外は物理プロセスのものです。同時に書くことはありません。
- 2つのモード:

  | モード | 設定 | カメラの周期でワーカーが処理中のとき | 用途 |
  |---|---|---|---|
  | 待つ | `render_wait=True`、`--render async` | 前のフレームを待ってから次を送る（欠けない） | 学習・記録（lockstep） |
  | 待たない | `render_wait=False`、`--render async-drop` | その周期を飛ばす（`skipped` に数える） | 実時間（最新優先） |

- 画像の stamp はスナップショットの時刻（取得時刻）です。届くのは1回の描画分あとなので、20 Hz なら 50 ms 古い観測になります。
- GPU から CPU への読み戻しはワーカーの中で行い、共有メモリ経由でコピーします。ゼロコピーではありません。
- ワーカーが異常終了すると、次の受信で例外になります。自動の再起動はしません。
- 同じプロセスで読み戻しだけを遅らせる `--render deferred`（`render_mode="deferred"`、ホイールローダー・現場のシーン・複数台）もあります。`run_dig.py`・`run_truck_loading.py`・`run_site.py`・`run_fleet.py` の既定はこれです（`--viewer` を付けると sync。`run_fleet.py` にビューワーはありません）。設定のオブジェクト（`GenesisWLConfig` など）の既定は sync です。描画は`step()` の呼び出し（制御ステップ、カメラ周期ごと）の中で行い、GPU が描き終わるのを待つ読み戻しを、次のカメラ周期（その間の物理のあと）に行います。フレームの届き方（1 回遅れ、取得時刻の stamp、`flush_render`）は `async` と同じです。
- 対話ビューワー（`--viewer`）は、物理ループの中で描きます。
- ROS 2 の SIM ブリッジは別のプロセスで、スレッドを使います（§11.2）。

同期描画と、非同期描画の2つのモードで、物理プロセスと描画ワーカーが時間をどう使うかを並べた模式図です。

![同期、待つモード、待たないモードのタイムライン](images/architecture/async_render_timeline.png)

*模式図。横軸は壁時計の時間です。棒の長さは説明用に決めた値で、計測値ではありません。待つモード（中）では、物理は前のフレームを待つ（灰色）ので、フレームは欠けません。待たないモード（下）では、ワーカーが描画中のカメラ周期を飛ばします（×）。どちらも、画像の stamp はスナップショットを送った時刻です。作り方: `scripts/docs_figures/architecture.py`（`fig_async_timeline`）。*

## 7. データの流れ

### 7.1 掘削（`genesis_wl`、同期描画）

```mermaid
flowchart LR
  pol[上位の制御<br/>WheelLoaderDigPolicy /<br/>TruckLoadingPolicy] -- Action --> be[GenesisWheelLoaderBackend]
  be -- 関節・車輪の目標 --> gs[Genesis 剛体]
  gs -- バケット姿勢 --> ter[HeightfieldTerrain<br/>T0 台帳]
  ter -- 反力・積載重量 --> gs
  ter -- cut_sink / spill_sink --> rocks[GrainPool<br/>剛体粒 T1（既定）]
  ter -- spill_sink --> vessel[VesselLoad<br/>トラック荷台]
  rocks -- 粒・粘着の外力 --> gs
  gs -- 車輪位置 --> sup[車輪支持の箱]
  ter -- 支持面 --> sup
  sup --> gs
  ter -- revision が変わったタイル --> vis[WLVisuals<br/>debug mesh]
  vis --> cam[カメラ<br/>ラスタライザ / レイトレーサ]
  cam --> cm[CameraModel<br/>画像の後処理]
  gs -- 関節角・車速 --> obs[Observation]
  cm -- SensorFrame --> obs
  obs --> pol
  ter -. GroundTruth .-> log[ログ・評価]
```

### 7.2 体積の台帳

材料はどこかに必ず記録されます（[algorithms.ja.md §1.1](algorithms.ja.md#11-台帳)）。台帳はかさ体積（ゆるんだ状態の体積、m³）の体積収支で、質量収支ではありません。質量は材料のかさ密度を通してだけ決まります。

```mermaid
flowchart LR
  hf[高さ場<br/>ground_volume] -- 切削 --> pay[バケット積載<br/>payload_volume]
  hf -- 押し出し --> hf
  pay -- こぼれ・放土 --> hf
  hf -- cut_sink --> dyn[剛体粒プール<br/>dynamic_volume]
  pay -- spill_sink --> dyn
  dyn -- 着地・静止 --> hf
  dyn -- バケット内に一定時間いた / 落ち着いた --> pay
  pay -- spill_sink --> ves[荷台<br/>VesselLoad]
  hf -- 格子の外 --> out[outside_volume]
```

## 8. 描画ソフト

画像を描くのは Genesis 1.5.0 の描画系です。COARIA は表示用のメッシュとカメラの姿勢を Genesis に渡し、描いた後の RGB に画像の後処理（投影モデルではない）をかけます。どの描画を使うかは描画の設定 `--renderer` と `--quality`（`coaria.rendering.quality`）で選びます。

### 8.1 版

| もの | 版 | 根拠 |
|---|---|---|
| genesis-world | 1.5.0 | `pyproject.toml` の `[sim]` で固定 |
| numpy | 2.5.5 | 同上 |
| torch | 2.11.0（cu128） | 同上 |
| trimesh | 5.2.2 | 同上 |
| numba | 0.68.1 | 同上（遅延 import。なければ NumPy） |
| PyOpenGL | 3.1.10 | 確かめた版（Genesis の依存。`pyproject.toml` では固定していない） |
| fast_simplification | 0.2.0 | `pyproject.toml` の `[test]` で固定（Genesis の依存。CAD メッシュの間引き） |
| LuisaRender | Genesis のサブモジュールと同じコミット `ac034080`、CUDA 12.3 でビルド | 確かめた版。リポジトリ外。Python の依存には入れない |
| Mesa（WSL2 ホスト） | 23.2.1 | 確かめた版（[manual.ja.md §2.5](manual.ja.md#25-docker-で動かす)） |
| gs-nyx-plugin / gs-nyx | 0.1.12（実験的、別の venv） | [§8.5](#85-nyx実験的) |

### 8.2 ラスタライザ（既定）

- Genesis に同梱の pyrender（`genesis/ext/pyrender`）が OpenGL で描きます。COARIA は `gs.Scene` に `renderer` を渡さないので、Genesis の既定のラスタライザになります（`render_setup.scene_kwargs` が `{}` を返す）。
- 画面なしの描画は EGL です。Genesis 1.5.0 の `ext/pyrender/offscreen.py` は、`PYOPENGL_PLATFORM` がなければ Linux で `egl` を使います（ソースで確認）。
- WSL2 では、EGL の下で Mesa の d3d12 Gallium ドライバが GPU で描きます。
  - Docker では `docker/compose.wsl.yaml` が `/usr/lib/wsl` と `/dev/dxg` を渡し、`LD_LIBRARY_PATH=/usr/lib/wsl/lib` と `GALLIUM_DRIVER=d3d12` を設定します。なければ llvmpipe（CPU のソフトウェア描画）になり、大幅に遅くなります（[realtime_performance.ja.md](realtime_performance.ja.md)）。
  - ネイティブ Linux での NVIDIA の EGL は未確認です。
- カメラは Genesis の debug カメラ（`debug=True`）です。COARIA の地形・積荷・背景は Genesis の debug メッシュ（`scene.draw_debug_mesh`）で、debug カメラにだけ写ります。
- 描画の側に、Genesis 1.5.0 の内部に頼るモジュールがあります: `backends/` の `marker_inplace`、`prim_cull`、`context_sync`、`gl_context`、`gl_release`、`deferred_readback`、`split_render`、`render_setup` と、`_disable_marker_xray`（`parts/util.py`）・`EntityVisibility`（`parts/grain_pool.py`）。何に頼り、合わないときにどうなるかは [genesis_vs_original.ja.md §4.2](genesis_vs_original.ja.md#42-公開の-api-ではないものgenesis-の振る舞いに頼っているもの) にあります。

### 8.3 描画の設定（`rendering/quality.py`）

| `--renderer`／`--quality` | 描画 | 光 | 地形の色 | 解像度 | 画像の後処理 |
|---|---|---|---|---|---|
| `rasterizer`／`fast`（既定） | ラスタライザ | Genesis 既定の光 | 詳細なし | 等倍 | なし |
| `rasterizer`／`balanced` | ラスタライザ | 太陽（仰角 42°）＋青みの環境光 | 詳細 | 等倍 | 軽め（レンズ歪みなし） |
| `rasterizer`／`camera` | ラスタライザ | 同上 | 詳細 | 2倍で描いて縮小 | 深度から空・かすみ、レンズ歪み、色収差、JPEG |
| `raytracer`／`camera` | LuisaRender | 太陽＝遠くの球光源、空＝発光する環境球 | 詳細 | 等倍 | ラスタライザの `camera` と同じ（深度の空・かすみはなし） |

- 描画方式を `--renderer`、見た目を `--quality` で選び、`--quality-set "supersample=1,sky_haze=0,camera_model=none"` で個別に上書きします。レイトレーサの見た目は `camera` だけです（`fast`／`balanced` を付けると拒み、`--quality` を付けなければ `camera`）。旧名 `photo` / `raytrace` は契約 0.4.x の間だけ非推奨の別名です（`--quality camera`、`--renderer raytracer --quality camera`）。`--no-shadow` はどの設定でも影を切ります。
- 描画の設定で変わるのは画素と描画時間だけです。物理、台帳、時刻、`Observation` の形は変わりません。
- `--randomize-camera` で、画像の後処理のパラメータをカメラごとに範囲から引きます（シードで再現できる。見た目だけで、カメラの姿勢と画角は変えない）。範囲は暫定です。
- リアルタイムの目安（共通シーン、640×360、カメラ1台、各1回）: `fast` と `balanced` は実時間より速く、ラスタライザの `camera` は境目、LuisaRender は実時間より遅い（rtf_est 0.2〜0.4）。既定は `fast` のままです。

### 8.4 レイトレーサ（LuisaRender、`--renderer raytracer`）

- Genesis 1.5.0 の `gs.renderers.RayTracer` で、中身は LuisaRender の `LuisaRenderPy`（CUDA と OptiX のパストレーシング）です。pip では入らず、リポジトリ外でビルドして `genesis/ext/LuisaRender/build/bin` に置きます（[manual.ja.md §5.5](manual.ja.md#55-レイトレーサ--renderer-raytracer)）。
- 物理が CPU でも、LuisaRender は CUDA で動かします（`render_setup._luisa_on_cuda`）。
- カメラは debug ではないカメラで、`spp`（既定 64）と `denoise`（OptiX のノイズ除去）を取ります。
- レイトレーサは debug メッシュも頂点色も描きません。そこで `RayTraceMirror`（`backends/raytrace_mirror.py`）が、地形タイル・積荷・荷台の積荷・背景を LuisaRender の変形メッシュとして写します。色は 64 段階 × 3 チャンネルのパレットテクスチャの texel で表します。剛体（URDF、岩、地面）はレイトレーサがそのまま描きます。
- OptiX: WSL2 のドライバには Linux 用の `libnvoptix` がありません。同じ系列の NVIDIA Linux ドライバから4つのファイルを取り出して手元のディレクトリに置き、環境変数 `COARIA_OPTIX_DIR` で指定します。COARIA が絶対パスと `RTLD_GLOBAL` で先に読み込みます（`render_setup.preload_optix`）。ファイルはリポジトリに入れず、再配布しません。
- OptiX が使えない環境では、`--renderer raytracer` は説明付きの `RuntimeError` で止まります。

### 8.5 Nyx（実験的）

Nyx は Genesis のプラグイン（`gs-nyx-plugin`）で、Vulkan の GPU パストレーサです。ホイールローダー（`run_dig.py`、`run_truck_loading.py`）、バックホウ・ブルドーザー・ダンプトラックの 1 台の場面（`run_site.py`: `cad_backhoe`・`cad_backhoe20`・`cad_dozer`・`cad_truck`）、複数台の場面（`run_fleet.py`）が `--renderer nyx`（品質は `balanced`（既定）か `camera`）で使えます。既定の描画はラスタライザのままです。

- **環境**: 素の Linux と、レイトレーシングの Vulkan 拡張を持つ GPU が要ります。WSL2 では使えません（見えるデバイスが llvmpipe だけで、Mesa の dozen にはレイトレーシングの拡張がありません）。プラグインは numpy 2.4 未満を求め、COARIA の固定は 2.5.5 なので、別の venv に入れます。Docker のイメージもあります（[manual.ja.md §2.6](manual.ja.md#26-docker-で-nyx-を使う実験的)）。

  ```bash
  python3 -m venv ../venv-nyx
  ../venv-nyx/bin/pip install torch==2.11.0 --index-url https://download.pytorch.org/whl/cu128
  ../venv-nyx/bin/pip install genesis-world==1.5.0 gs-nyx-plugin==0.1.12 trimesh==5.2.2 networkx==3.7 \
      imageio==2.38.2 imageio-ffmpeg==0.8.2 matplotlib==3.11.2 pycollada==0.9.3 numba==0.68.1
  PYTHONPATH=src ../venv-nyx/bin/python scripts/run_dig.py --machine cad_wl --renderer nyx --cameras ego
  ```

- **表示メッシュ**: Nyx は debug メッシュを描きません。`NyxMirror`（`backends/nyx_mirror.py`、`RayTraceMirror` と同じ `set`）が、プラグインが流体の表面に使う動的メッシュの枠を 1 つ借り、地形タイル・積荷・背景で分け合います。面の数の上限は構築時に決まり、超えると `ValueError` です。
- **機体**: Nyx は URDF の部品をリンク名だけで区別し、1 リンクに visual が複数あると一部しか描きません。そこで visual を 1 つずつ別のインスタンスとして渡します。物理のシーンは変えません（`cad_wl` の掘削 14 s と、`run_site.py` の 4 機種と複数台の場面の運動学的・動力学的な型・剛体粒プールで、時間の計測を除く記録の全列と最後の地形がラスタライザと一致）。色は sRGB からリニア値に変換します。
- **描画だけの機体**: `run_site.py` の `--motion dynamic` と複数台の場面は、表示用の機体を Kinematic ソルバーに置きますが、プラグインは剛体ソルバーしか読みません。`NyxMirror` が 2 つを 1 つに見せます。使っていない剛体粒は床の下へ動かして隠します。
- **使えない組み合わせ**（`ValueError`）: 粒子、ビューア、深度カメラ。ホイールローダーでは運動学的な型・剛体粒プール・`async` の描画、`run_site.py` では `split` の描画も使えません。
- **画像の時刻**: `deferred` でも画像をその場で読むので、`frames` に入るのはラスタライザの `deferred` より 1 枚早い画像です（取得時刻の印は正しい）。
- **版とライセンス**: プラグインの内部に依存するので 0.1.12 だけを受け付けます。`gs-nyx` と `gs-nyx-plugin` 0.1.12 の PyPI の配布物には、ライセンスの記載が見つかりませんでした。COARIA には含めず、使う人が入れます。Nyx を入れた Docker のイメージも配布しないでください。
- **見た目**: 太陽の強さは見た目で決めた暫定値です。山の裾に細い黒い点線が出ることがあります（地形の表示が床から 2 cm 浮いているための影と推測。未対応）。
- **キャッシュ**: プラグインは実行したディレクトリに `__nyx_cache__/` を作ります（この環境で 134 MB、`.gitignore` 済み）。消しても作り直されます。
- **環境変数**: ROS 2 の設定を読み込んだシェルでは、venv に ROS の Python とライブラリが混ざらないように `env -u LD_LIBRARY_PATH PYTHONNOUSERSITE=1` を付けます（`PYTHONPATH` は `src` だけにする）。
- **未確認**: ROS 2 のブリッジ、ほかの GPU とドライバ、`--device gpu`。

計測（2026-12-26、Ubuntu 24.04、RTX 2080 Ti、ドライバ 580.196.07、物理は CPU、`cad_wl` の土の掘削、640x360、`balanced`、`deferred`、制御 1 回 = 50 ms、ROS なし、最初の 1 s を除く 13 s）:

| 描画 | カメラ | LiDAR | RTF | 制御 1 回の中央値 | うち描画 | 50 ms を超えた割合 |
|---|---|---|---|---|---|---|
| nyx（16 spp） | ego | なし | 1.10 | 45.3 ms | 13.7 ms | 32 % |
| nyx（16 spp） | ego | roof | 1.08 | 45.9 ms | 14.0 ms | 37 % |
| nyx（16 spp） | ego, chase | なし | 0.89 | 55.7 ms | 24.0 ms | 72 % |
| rasterizer | ego | なし | 1.16 | 43.2 ms | 8.4 ms | 27 % |
| rasterizer | ego | roof | 1.14 | 43.5 ms | 8.9 ms | 29 % |

バックホウ・ブルドーザー・ダンプトラックの RTF（同じ PC、`run_site.py`、ego カメラ 1 台、剛体粒 60、材料は crushed_stone、640x360、`balanced`、`deferred`、ROS・LiDAR なし、最初の 10 s、各 1 回）:

| 機械 | 運動学的 nyx | 運動学的 rasterizer | 動力学的 nyx | 動力学的 rasterizer |
|---|---|---|---|---|
| `cad_backhoe` | 1.38 | 1.56 | 1.09 | 1.20 |
| `cad_backhoe20` | 1.25 | 1.34 | 0.99 | 1.08 |
| `cad_dozer` | 1.27 | 1.44 | 1.12 | 1.22 |
| `cad_truck` | 1.97 | 2.80 | 1.64 | 2.04 |

ダンプの 10 s は積込の前の走行だけです。

複数台の RTF（同じ PC、`run_fleet.py`、バックホウ・ホイールローダー・ダンプ 2 台、剛体粒 60、640x360、`balanced`、`deferred`、ROS なし、最初の 20 s、各 1 回）。物理だけで制御時間の大半を使うので、どちらの描画でも 1 に届きません:

| カメラ | 運動学的 nyx | 運動学的 rasterizer | 動力学的 nyx | 動力学的 rasterizer |
|---|---|---|---|---|
| 1 台（ego_loader） | 0.83 | 0.91 | 0.63 | 0.71 |
| 4 台（ego_loader, ego_excavator, ego_truck_a, overview） | 0.54 | 0.74 | 0.46 | 0.59 |

描画だけの時間は `scripts/bench_render_methods.py`（静的な地形）と `scripts/bench_nyx_mirror.py`（全面を毎フレーム更新）で測れます。

### 8.6 その他

- バッチ描画（Madrona、`gs_madrona`）は使っていません（未検証）。
- 描画の処理の順番（表示メッシュ → 描画 → 画像の後処理）は [algorithms.ja.md §8](algorithms.ja.md#8-描画の処理) にあります。

## 9. 設定と入口

### 9.1 設定

| 設定 | 場所 | 中身 |
|---|---|---|
| `RunConfig` | `core/config.py`、`configs/mock.toml` | Mock 用の周期・ステップ数・シード。`[run]` だけを受け付ける |
| `GenesisWLConfig` | `backends/genesis_wl.py` | 機種、材料、周期、地形と土山、運動モデル（`motion`）、指令の層（`control_mode`）、剛体粒プール（`grain_pool`）、カメラ、描画モード（`render_mode`）、品質、LiDAR（`lidars`、`lidar_objects`）、粒子のパッチ（`granular`、実験）、トラック、暫定の駆動の上限 |
| `SiteConfig` | `backends/genesis_site.py` | 機種、土山、コンベヤ、運動モデル（`motion`）、剛体粒プール（`grain_pool`）、カメラ、描画モード（`render_mode`）、LiDAR（`lidars`、`lidar_objects`）、粒子のパッチ（`granular`、実験） |
| `FleetConfig` | `backends/genesis_fleet.py` | 複数台デモの配置、機種（`excavator="cad_backhoe"`、`loader="cad_wl"`、`truck="cad_truck"`、`plant`）、運動モデル（`motion`）、剛体粒プール（`grain_pool`）、粒子（`granular`、実験）、カメラ、描画モード（`render_mode`） |
| シナリオ | `backends/truck_scenario.py`、`backends/site_scenarios.py` | 配置とカメラ位置（デモ用の値で、現場のデータではない） |
| `WheelLoaderDriveParams` | `machines/wheel_loader.py` | 駆動モデルの暫定パラメータ |
| `RenderQuality` | `rendering/quality.py` | 描画の設定（レンダラー × 品質ごとに 1 つ） |
| `LidarPattern`・`LIDAR_MOUNTS` | `rendering/lidar_model.py`、`robots/lidar_mounts.py` | LiDAR のプリセット（`generic16`・`generic32`）と取り付け（`roof`）。Backend の設定は `lidars`・`lidar_hz`・`lidar_pattern`・`lidar_objects` |

スクリプトの引数は、これらの設定にそのまま対応します。

### 9.2 入口

| 入口 | Backend | 内容 |
|---|---|---|
| `coaria run` / `coaria benchmark`（`cli.py`） | `mock` | 契約の往復の確認。物理モデルではない |
| `scripts/simulate.py FILE` | 起動するスクリプトによる | 設定ファイル（`configs/sim/`）を読み、下の `run_*.py` のどれかを起動する |
| `scripts/run_dig.py` | `genesis_wl` | ホイールローダーの掘削1回 |
| `scripts/run_truck_loading.py` | `genesis_wl` | ダンプトラックへの積込み（V 字） |
| `scripts/run_site.py` | `genesis_site` | バックホウ・ブルドーザー・ダンプ（コンベヤで積む） |
| `scripts/run_fleet.py` | `genesis_fleet` | バックホウとホイールローダーで2台のダンプに積む |
| `scripts/run_scene.py` | `machine_scene` | 好きな機械を好きな場所に置く（設定ファイルの `layout = "free"`） |
| `python -m coaria.machines.check <パッケージ>` | — | 機械パッケージの確認（関節の向き、道具、図。`--run` で短い動き） |
| `scripts/bench_*`、`calibrate_*`、`make_*`、`plot_dig.py` | — | 計測、校正、動画・表・図 |

使い方は [manual.ja.md](manual.ja.md) §4 にあります。各デモの動きを決める上位の制御・段階・走り方の場所は [demo_motion.ja.md](demo_motion.ja.md) にまとめています。

### 9.3 Docker

- `docker/Dockerfile`（`coaria:dev`）: Ubuntu 24.04、Python 3.12、torch 2.11.0+cu128、`pyproject.toml` の `[sim]` と `[dev]`、Mesa の EGL / OSMesa。Python の環境だけを入れ、ソースは実行時に `/workspace` にマウントします。
- `docker/compose.yaml`: `assets/` は読み取り専用、ネットワークなし、`gpus: all`、`COARIA_OPTIX_DIR` を通すだけ。
- `docker/compose.wsl.yaml`: WSL2 の GPU で OpenGL を描くための追加（§8.2）。
- ROS 2 のイメージ: `Dockerfile.ros2` と `Dockerfile.ros2-genesis`（§11.2）、その上に重ねる `Dockerfile.ros2-mio`（`coaria:ros2-mio`、`coaria_io_msgs`）、`Dockerfile.ros2-camcomp`（`coaria:ros2-camcomp`、画像の圧縮）、`Dockerfile.ros2-ext-topics`（`coaria:ros2-ext-topics`、任意の拡張）。
- 重ねる compose: `compose.local-models*.yaml`（手元の機械モデル。フォルダは `COARIA_LOCAL_ASSETS`）、`compose.machine-packages.*.yaml`（機械パッケージを `/machines` に読み取り専用で入れ、`COARIA_MACHINE_PATH` を設定）、`compose.ros2-simple-teleop*.yaml`（標準のメッセージで動かすサンプルと、そのビューワー）。
- NVIDIA のドライバと LuisaRender はイメージに入れません。

## 10. 出力の置き場所

| パス | 中身 | 作るもの |
|---|---|---|
| `outputs/dig/<機種>_<材料>[_tag]/` | `config.toml`、`report.json`、`log.csv`、`dig_<視点>.mp4`、`dig_grid.mp4`、`frame_*.png`、プロット | `run_dig.py` |
| `outputs/truck/<機種>_<材料>[_tag]/` | `config.toml`、`report.json`、`log.csv`、`load_<視点>.mp4`、`load_grid.mp4`、`frame_<段階>.png`、`plot_truck.png` | `run_truck_loading.py` |
| `outputs/site/<機種>[_tag]/` | `config.toml`、`report.json`、`log.csv`、`site_<視点>.mp4`、`site_grid.mp4`、`frame_<段階>.png`、`plot_site.png` | `run_site.py` |
| `outputs/fleet[/<tag>]/` | `config.toml`、`report.json`、`log.csv`、`fleet_<視点>.mp4`、`fleet_grid.mp4`、`frame_<t>s.png`、`--telemetry` で `telemetry.csv`・`telemetry_meta.json` | `run_fleet.py` |
| `outputs/machine_check/<名前>/` | `check.png`（側面図と道具の断面） | `python -m coaria.machines.check` |
| `outputs/urdf/` | 生成・展開した URDF（サスペンション入り `*_susp.urdf` など） | `WheelLoaderSpec.urdf_path` など |
| `outputs/<機械の名前>/urdf/`、`outputs/<機械の名前>/proxy/` | シーンの機械ごとの URDF と、作業具の代わりの剛体。`genesis_site` では `outputs/machine/` | `machine_scene`、`genesis_site` |
| `outputs/rocks/` | 岩のメッシュ（OBJ） | `GrainPool` |
| `outputs/render_worker/` | 描画ワーカー用の URDF と岩（物理プロセスと書き込みが重ならないように分ける） | `wl_render_worker` |
| `outputs/cache/cad_models/` | 正規化・間引きした CAD メッシュ（元ファイルのハッシュがキー） | `robots/cad_models.py` |
| `outputs/videos/` | 動画のギャラリーとデモの一覧（GALLERY.md・DEMOS.md） | `make_video_gallery.py`（`demos.py` から） |

- `outputs/` は git の管理外です。
- 並列に実行しても壊れないよう、URDF や岩のファイルは「内容が同じなら書かない、違えば一時ファイル＋置き換え」で書きます。

## 11. 機械レベルの駆動と ROS 2

### 11.1 Genesis のホイールローダーを MachineCommand で動かす

- `GenesisWLConfig.control_mode` で選びます。`"action"`（既定）、`"machine"`、`"joint"`（関節レベル。`<model>_joints/0.1` で、駆動モデルを通さずに関節を直接動かす。`coaria.joint_io` の変換器から使う）。
  - 実行中は `set_control_mode()` で切り替えます。保留中の指令を捨て、作業装置は今の姿勢で止まります。
  - `"machine"` では `send_command(cmd)` で受けます。検証は Mock と同じ `validate_command`（スキーマ、時刻領域・epoch、期限、sequence の増加）です。
  - モードと違う入口（`"machine"` での `send_action`、`"action"` での `send_command`）は `RuntimeError` です。
  - `Observation.machine` に `MachineFeedback` が入るのは `"machine"` のときだけです。
- 1 物理 tick の `_apply_machine`（駆動モデル、`_apply_wheels`、関節の目標はユニットの `DynamicLoader.apply_machine`）:

```mermaid
flowchart TD
  A{有効な指令?} -- はい --> B[指令の入力<br/>ACTIVE]
  A -- いいえ --> C[スキーマの fallback<br/>EXPIRED]
  B --> D[WheelLoaderDrive.update<br/>車速 = 車輪の回転の平均 × 半径<br/>負荷 = 前の制御力 ÷ effort_limit]
  C --> D
  D --> E[_apply_wheels<br/>回る車輪: 力モード<br/>止められる車輪: 速度 0 で保持]
  D --> F[屈曲・ブーム・バケット<br/>角速度を積分して位置目標<br/>力の上限 = effort_limit]
  E --> G[_terrain_tick → scene.step]
  F --> G
```

- 動かす自由度は、車輪 4 つと屈曲・ブーム・バケットの 3 つだけです。サスペンション（`*_susp`）と URDF の `mimic` 関節は動かしません。
- 計算の中身は [algorithms.ja.md §11.1](algorithms.ja.md#111-genesis-のホイールローダーの機械レベル駆動) にあります。`cad_wl` で測った応答も同じ節にあります（`scripts/measure_machine_response.py`）。

### 11.2 ROS 2 アダプタ（`src/coaria/adapters/ros2`）

| モジュール | 役割 | rclpy |
|---|---|---|
| `config.py` | SIM の domain の確認、`BridgeConfig`、`BridgeMode`（`ros2_realtime` / `ros2_lockstep`） | なし |
| `buffers.py` | `LatestSlot`（最新優先、置き換えを数える）、`CommandFifo`（上限つき、満杯は拒否） | なし |
| `backend.py` | `make_backend`: ブリッジに載せる `CommandSimBackend`（`core/interfaces.py`）を作る（`mock`、`genesis`。Genesis は `cad_wl`、`SITE_JOINT_MODELS` の機械（関節の指令）、機械パッケージ、手元の機械モデル（opt-in）。刻み 10 ms だけ、遅延 import） | なし |
| `convert.py` | 受けた指令のメッセージ → `MachineCommand`（rclpy のブリッジと共有メモリのホストで共通） | なし |
| `camera_out.py`、`camera_encode.py` | 物理のスレッドから executor へのカメラ・LiDAR の受け渡し、画像の圧縮（`--camera-transport`） | なし |
| `sensor_convert.py` | カメラ・LiDAR のメッセージの変換 | 配置の関数はなし。メッセージは遅延 import |
| `topic_map.py`、`tick_profile.py` | トピック名の付け替え（`--topic-map`、opt-in）、実時間ループの刻みごとの時間の計測 | なし |
| `shm.py`、`shm_host.py` | C++ のフロントエンド（`--frontend cpp`、`ros2/coaria_bridge_cpp`、実験）との共有メモリと、物理のホスト | なし |
| `mapping.py` | Core の型と `coaria_msgs` の変換 | あり |
| `bridge.py` | `SimBridge` ノード。`python3 -m coaria.adapters.ros2.bridge` | あり |
| `scene_config.py` | 場面のブリッジの設定とコマンドライン。`make_scene`: 載せる `SceneBackend`（`MachineScene` か `MockScene`）を作る | なし |
| `scene_bridge.py` | `SceneBridge` ノード。複数の機械の場面を載せ、トピックは機械の名前ごと。`python3 -m coaria.adapters.ros2.scene_bridge` | あり |
| `scene_sensors.py` | `MachineSensorTopics`: その場面の機械 1 台のカメラ・LiDAR・センサーセットのトピック | あり |
| `tracker.py` | `TrackerNode`（目標値 → 指令）。`python3 -m coaria.adapters.ros2.tracker` | あり |
| `planner.py` | `PlannerNode`（feedback → ルール → 目標値） | あり |
| `machine_io/`、`machine_io_demo.py`、`machine_io_eval.py` | 機械 I/O のアルゴリズム側のノードと、デモ・評価 | あり |
| `samples/`、`ext_topics/` | 標準のメッセージで動かすサンプル（`simple_teleop`）、外部のトピックの組へのブリッジ（任意の拡張） | あり（`ext_topics` の変換はなし） |

- メッセージは `ros2/coaria_msgs`（`MachineCommand.msg`、`MachineFeedback.msg`、`Step.srv`、`Reset.srv`、`SceneStep.srv`、`SceneReset.srv`）と `ros2/coaria_io_msgs`（`MachineIoInfo`、`SensorSync`、`SensorFrameInfo`）です。`schema_id` と、名前・値の配列で運びます。時刻は `stamp_ns`、`clock_domain`、`epoch` の整数です。
- トピック（`/<machine>/`）: `command`、`feedback`、`joint_states`、`bridge_status`（ブリッジの状態）、`target`（tracker）、`/clock`。サービスは `reset` と、lockstep の `step`。センサーセット・カメラ・LiDAR を付けると `sensors/...`（GNSS・IMU・関節・車輪速、`camera/<cam>/image_raw`・`camera_info`、`lidar/<name>`）、`machine_io/info`・`machine_io/status`・`machine_io/sensor_sync`（プロファイルなしは `sensors/sync`）、`/tf_static` も出します。Ground Truth は出しません（評価用の opt-in のトピックだけは例外で、`--publish-eval-gt` と `COARIA_EVAL_GT=1` の両方が要ります）。
- 関節レベルの指令は `--joint-converter`（`coaria.joint_io`）で受けます。描画は `--render-mode auto|sync|deferred|split`（既定 `auto`。`async` は `auto` の非推奨の別名）。`auto` は、ホイールローダーでは描画ワーカー、`genesis_site` の機械では realtime で `split`、lockstep で `deferred` です。
- スレッド:
  - realtime: 物理のスレッドが壁時計の周期で進みます。指令は `LatestSlot` で受け、状態は別の `LatestSlot` と guard condition で executor に渡し、publish は executor のスレッドが行います。物理のスレッドは ROS を待ちません。
  - lockstep: 物理のスレッドはありません。`step` サービスが、キューの指令を届いた順に適用し、要求の中の指令を適用し、進めます。executor の既定は single で、指定の sequence が届くまでの待ちは `await` で行います。`--executor multi` も選べます。
- ブリッジと各ノードは、`ROS_DOMAIN_ID` が SIM の domain（既定 42）で、発見の範囲が `LOCALHOST` のときだけ起動します。それ以外は終了コード 2 で止まります。
- 起動の順序: Backend の接続（Genesis のビルド）が終わってから rclpy を始めます。準備ができるまで ROS には何も出ません。
- 失敗: 指令の適用の `ValueError` / `RuntimeError` は拒否として数えます。それ以外の例外（物理のスレッド、`step`、executor）は、ログに出し、`bridge_status` を ERROR にし、物理を止めます。黙って止まりません。
- Docker の中で動かします。
  - `coaria:ros2-jazzy`（`docker/Dockerfile.ros2`）: ROS 2 だけ。Mock を載せます。
  - `coaria:ros2-genesis`（`docker/Dockerfile.ros2-genesis`）: ROS 2 と Genesis（CPU）。同じ `ros:jazzy-ros-base` の上に、NumPy 2.5.5 の venv を `--system-site-packages` で重ねます。ROS のメッセージは apt のもの（NumPy 1.26 でビルド）をそのまま使います。理由は [ros2.ja.md §12.2](ros2.ja.md#122-イメージ-coariaros2-genesis) にあります。
- 使い方・計測は [ros2.ja.md](ros2.ja.md) にあります。

```mermaid
flowchart LR
  planner[planner<br/>ルール] -- target --> tracker[tracker<br/>TargetTracker]
  tracker -- command --> bridge[SimBridge<br/>Backend]
  bridge -- feedback --> tracker
  bridge -- feedback --> planner
  bridge -- joint_states, /clock --> tools[ROS のツール]
```

### 11.3 目標値の追従（`coaria.control`）

- `TargetTracker` は、`Action` の4値（目標車速、屈曲角、ブーム・バケットの角速度）と `MachineFeedback` から、`wheel_loader/0.1` の入力を作ります。真値は使いません。
- 標準ライブラリだけで書いています。ROS 2 の `tracker` ノード、Genesis への直接接続、Mock のどれでも同じものを使います。
- 目標値は `TARGET_SCHEMA`（`wheel_loader_target/0.1`）で、指令と同じ時刻・epoch・sequence・期限の規則を持ちます。ROS 2 では汎用の `MachineCommand` メッセージに載せます。
- 制御の式は [algorithms.ja.md §11.3](algorithms.ja.md#113-目標値の追従) にあります。ゲインは暫定です。

## 12. 未確認・制約

- 契約（`Action`、`wheel_loader/0.1`、時刻の規則）は暫定です。連携先（実機側）と合意していません。
- `SensorFrame` は記述子だけです。バッファの所有権、lease、CUDA event は未実装です。小さなセンサー（GNSS、IMU、関節エンコーダ、車輪速）は `coaria.core.sensors` とセンサーセットで出せます（[machine_io.ja.md](machine_io.ja.md)）。
- LiDAR: 地形は、表示用の高さ場（T0 に、粒子のパッチがあるときは粒子の代理の高さ場を重ねたもの。[granular_entities.ja.md](granular_entities.ja.md) §3.4）へのレイの投射です（`terrain/raycast.py`、`rendering/lidar_model.py`）。物体は `lidar_objects`（opt-in）で足します。機械のリンクとトラックは描画と同じ表示メッシュに投射し（`rendering/lidar_mesh.py` の BVH。numba、なければ NumPy）、剛体粒は球、荷台の積荷は荷台の座標の高さ場です（`rendering/lidar_objects.py`）。実時間ではスキャンをワーカースレッドで回します（`backends/lidar_producer.py`、`rendering/lidar_worker.py`）。取り付けは `robots/lidar_mounts.py` です。debug メッシュは Genesis のレイの対象にならないので、Genesis の `Raycaster` は使いません。
- ネイティブ Linux での NVIDIA の EGL、OptiX（`COARIA_OPTIX_DIR` 不要の見込み）は未確認です。
- コンテナの中のレイトレーサは未確認です。ROS 2 は Docker のイメージ（Jazzy）で動きます（[ros2.ja.md](ros2.ja.md) §12）。
- 性能（RTF など）は、[realtime_performance.ja.md](realtime_performance.ja.md) と [rtf_matrix.ja.md](rtf_matrix.ja.md) の実測値を見てください。ほとんどが各1回の計測です。
