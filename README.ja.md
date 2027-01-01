# COARIA（コアリア）

**Construction Operations Architecture for Robotics Integration and Autonomy**

*Virtual Experience, Real Autonomy.*

[English](README.md) | 日本語

[![License: Apache-2.0](https://img.shields.io/badge/license-Apache--2.0-blue.svg)](LICENSE)
![Python: 3.11+ (core), 3.12 (sim)](https://img.shields.io/badge/python-3.11%2B%20core%20%7C%203.12%20sim-blue.svg)
[![YouTube: デモ動画](https://img.shields.io/badge/YouTube-%E3%83%87%E3%83%A2%E5%8B%95%E7%94%BB-red?logo=youtube)](https://www.youtube.com/watch?v=odLvFnK9Bow)

建設機械の自動化を、ロボティクスの方法で進めるための研究用の土台です。高速な建機シミュレーターと、観測・指令の契約を定める、フレームワークに依存しない Core を持ちます。契約は通信の方式によらないので、外部のシステムとつなぐ使い方もできます（つなぐ部分はこのパッケージに含みません）。

<p align="center">
  <a href="https://www.youtube.com/watch?v=odLvFnK9Bow"><img src="docs/images/demo_motion/fleet_cad_overview.jpg" width="820" alt="CAD のバックホウとホイールローダーが CAD のダンプトラック 2 台に積み込む"></a><br>
  <em>複数台の連携デモ（<code>run_fleet.py --models cad</code>、t = 48 s）。CAD のバックホウとホイールローダーが、到着したダンプトラックにそれぞれ積み込みます。画像を押すと YouTube のデモ動画を開きます。</em>
</p>

## 目次

<!-- toc:start -->
- [COARIA とは](#coaria-とは)
- [画像](#画像)
- [主な機能と制限](#主な機能と制限)
- [必要なものと確認済みの環境](#必要なものと確認済みの環境)
- [クイックスタート](#クイックスタート)
  - [1. Core と Mock（GPU なし）](#1-core-と-mockgpu-なし)
  - [2. シミュレーター（Genesis）](#2-シミュレーターgenesis)
  - [3. Docker](#3-docker)
  - [4. ROS 2 のブリッジ（Docker、Mock）](#4-ros-2-のブリッジdockermock)
- [仕組み](#仕組み)
- [ドキュメント](#ドキュメント)
- [状況と計画](#状況と計画)
- [参加・セキュリティ・行動規範](#参加セキュリティ行動規範)
- [引用](#引用)
- [建機のモデルについて](#建機のモデルについて)
- [ライセンス](#ライセンス)
<!-- toc:end -->

## COARIA とは

- **Genesis の上の建機シミュレーター。** `assets/models` に同梱した CAD モデルのホイールローダー・バックホウ（油圧ショベル。20t クラスの `cad_backhoe20` を含む）・ブルドーザー・ダンプトラック。どれにも動力学的（Genesis の剛体）と運動学的の 2 つの型があります。
- **T0 地形。** 高さ場と体積の台帳。掘削・こぼれ・積込みで体積を保存します。動く材料の一部を剛体の粒のプールで見せます。粒子法（MPM / PBD）は実験の opt-in です。
- **機械レベルの指令。** 運転席の操作と同じ意味の指令（ペダル・レバー・スイッチ）、関節レベルの指令、差し替えられる機械の入出力のプロファイルを受け取ります。
- **フレームワークに依存しない Core。** `coaria.core` は標準ライブラリだけを使います。Backend（Mock、Genesis）と上位の制御（観測から次の指令を決める部分。コードでは `Policy`）は交換できます。シミュレーターだけが知る真値（Ground Truth）は、上位の制御の入力に入れません。
- **コードを変えずに自分の機械を入れる。** ソースツリーの外の機械パッケージ（URDF と `coaria_machine.toml`）で、油圧ショベル、ブルドーザー、ホイールローダー、ダンプトラックを、道具の接触・センサー・指令の変換ごと足せます（[チュートリアル](docs/extending/tutorial_own_machine.ja.md)）。
- **ROS 2 の SIM ブリッジ。** realtime / lockstep の ROS 2 アダプタ（カメラ・深度・LiDAR・IMU・GNSS・関節の状態）と、標準メッセージのトピックで機械を動かすサンプル。

## 画像

| | |
|---|---|
| <img src="docs/images/extending/cad_models_lineup.jpg" width="400"><br>**CAD モデル**（`assets/models`）: `cad_wl`、`cad_backhoe`、`cad_dozer`、`cad_truck`（20t クラスのバックホウ `cad_backhoe20` も同梱。この画像にはない） | <img src="docs/images/demo_motion/cad_backhoe_strip.jpg" width="400"><br>**バックホウ**: 砕石の貫入・すくい上げ・旋回・放土 |
| <img src="docs/images/demo_motion/cad_dozer_berm.jpg" width="400"><br>**ブルドーザー**: ブレードの前に押される土（押土）は、地形として毎ステップ更新 | <img src="docs/images/demo_motion/cad_truck_conveyor.jpg" width="400"><br>**ダンプトラック**: コンベヤの下で積込み、荷台を傾けて排出 |

<p align="center">
  <img src="docs/images/algorithms/ego_demo_views.jpg" width="820" alt="各デモの ego カメラ"><br>
  <em>各デモの <code>ego</code> カメラ（運転席側の正面の視点）: cad_wl の掘削とダンプへの積込み、cad_backhoe、cad_dozer、cad_truck、複数台デモのバックホウ。</em>
</p>

場面と建機ごとのデモ（GIF と YouTube のリンク）は [docs/gallery.ja.md](docs/gallery.ja.md) にあります。

## 主な機能と制限

| 機能 | 内容 | 制限 |
|---|---|---|
| 観測・指令の契約 | 指令と観測に取得時刻・epoch・sequence・有効期限。上位の制御の入力に Ground Truth を入れない（[interface_contract.ja.md](docs/interface_contract.ja.md)） | 暫定 |
| 機械レベルの指令 | `MachineCommand` / `MachineFeedback`。ホイールローダーの駆動モデル（エンジン・油圧・走行）が Mock と Genesis で動く。`cad_wl`・cad_backhoe・cad_backhoe20・cad_dozer・cad_truck、機械パッケージの関節レベルの指令 | 値は推測で、実機データで合わせていない。バックホウ・ブルドーザー・ダンプの機種ごとの駆動モデルはない（ロードマップの M5） |
| 物理 | Genesis の剛体。CAD の全機種に動力学的な型と運動学的な型（[dynamics_scope.ja.md](docs/dynamics_scope.ja.md)）。既定は動力学的な型。`--motion kinematic` で運動学的な型 | 動力学的な型は実行ごとにビット単位では再現しない |
| T0 地形と剛体粒プール | 高さ場＋体積の台帳。掘削・トラック積込み・site・複数台のデモでは剛体粒プールが既定（`--grains 0` で切る） | 土の内部応力は扱わない。材料の値は校正していない |
| 複数台の連携 | 1 枚の地形を複数の機械で共有し、配車の合図で協調する（`run_fleet.py`） | 配置はデモ用で、現場のデータではない |
| カメラ | 多視点、非同期の描画と読み戻しの遅延（描画結果を 1 カメラ周期遅れで読み戻す。deferred shading ではない）、描画の設定 `--renderer` (`rasterizer` / `raytracer` / 実験的な `nyx`) × `--quality` (`fast` / `balanced` / `camera`)、カメラの見た目のばらつき、`ego` 視点。ROS 2 のブリッジで深度画像（opt-in） | カメラが多いと描画が費用の大半になる |
| LiDAR | 高さ場へのレイキャスト、ほかの物体（opt-in。機械・トラックは描画と同じ三角形メッシュ、`[sim]` の numba を使う）、PointCloud2 の `ring` / `time`（opt-in）、2 台目の LiDAR の取付 `rear` | 点の並びと時刻の約束は暫定 |
| IMU・GNSS・エンコーダー | 機械の入出力のセンサーセット: GNSS（2 アンテナの方位と速度）、IMU、関節のエンコーダー、車輪・履帯の速度。`cad_wl`・cad_backhoe・cad_backhoe20・cad_dozer・cad_truck | 取付・雑音・周期・遅れは例で、実機のデータではない |
| ROS 2 の SIM ブリッジ | realtime / lockstep、Mock か Genesis、カメラ、関節の状態、リセット、トラック積込みのサンプル。実験的な C++ の前段と共有メモリ。`/wl` のトピック名への付け替え（opt-in） | Docker（ROS 2 Jazzy）の中で動く。Bridge による低下の目標（10% 以下）を満たすかは機種・前段・センサーで変わる。[ros2.ja.md](docs/ros2.ja.md) を参照 |
| 機械パッケージ | ソースツリーの外のディレクトリから、自分の油圧ショベル・ブルドーザー・ホイールローダー・ダンプトラックを入れる。URDF と `coaria_machine.toml`（関節、道具の接触、カメラ、LiDAR、動力学的な型の値、変換、センサーセット）。`COARIA_MACHINE_PATH`、`--machine-file`、Docker のマウント。確認ツール `python -m coaria.machines.check`（[チュートリアル](docs/extending/tutorial_own_machine.ja.md)） | 種類は `excavator`、`dozer`、`wheel_loader`、`dump_truck`。独自の機構の機械は `custom`（`format = 2`、[§13](docs/extending/machine_package_format.ja.md#13-種類-custom-独自の機構の機械format-2)）。複数台のデモ（`run_fleet.py`）には出せない。積み込みのデモの配置は組み込みの大きさに合わせてある |
| レイトレーサ | `--renderer raytracer`（見た目は `camera`、オフライン用） | 実時間より遅い。LuisaRender のビルドが必要 |
| Nyx（実験的） | `--renderer nyx`: 実時間に近い速さのパストレース。ホイールローダー、バックホウ、ブルドーザー、ダンプトラック、複数台の場面（[architecture.ja.md §8.5](docs/architecture.ja.md#85-nyx実験的)） | 素の Linux とレイトレーシング対応の GPU、別の venv か Docker のイメージが必要。ラスタライザより遅い。粒子と深度画像は使えない |
| 計測 | RTF、ステップ時間の分位点、超過の割合、処理の内訳を `report.json` に記録 | 1 台の環境でだけ計測（[必要なもの](#必要なものと確認済みの環境)） |
| 未実装 | LeRobot / VLA の学習したモデルで動かす経路、Replay | |

任意の拡張: 1 つの外部の ROS 2 トピックの組のための外部トピックブリッジ（SIM 専用）（[docs/ext_topics_bridge.ja.md](docs/ext_topics_bridge.ja.md)）。

条件ごとのリアルタイム係数（RTF）は [docs/rtf_matrix.ja.md](docs/rtf_matrix.ja.md) と [docs/realtime_performance.ja.md](docs/realtime_performance.ja.md) にあります。221 回の掃引（rtf_matrix。1 台の環境、ほとんどの条件は 1 回）では、ホイールローダー `cad_wl` はカメラなしで RTF 3.14、640x360 `fast` のカメラ 1 台で 1.25（`sync`）/ 2.15（`async`）でした。今の既定（剛体粒プール 60、`--render deferred`）のカメラ 1 台 `fast` は、測った 7 場面で 1.34〜3.59 です。物理 100 Hz、指令・地形・RGB 20 Hz、LiDAR 10 Hz、IMU 100 Hz、センサー・ROS 込みの RTF ≥ 1 は設計の目標です。実測した範囲はそれらの文書で確かめてください。

## 必要なものと確認済みの環境

| 項目 | 確認済み | 備考 |
|---|---|---|
| OS | Ubuntu 22.04.5 on WSL2 | ネイティブの Linux は Nyx 用の環境（Ubuntu 24.04、numpy 2.3.5）でだけ確認 |
| GPU | NVIDIA RTX 4060 Ti 8 GB | 描画に使う。物理は既定で CPU。Core と Mock には不要 |
| Python | シミュレーターは 3.12（uv の venv） | Core・Mock・契約のテストは 3.11 以上、標準ライブラリだけ |
| シミュレーター | genesis-world 1.5.0、torch 2.11.0（cu128） | `sim` の extra で固定 |
| Docker | Docker と NVIDIA Container Toolkit | イメージは手元で作り、配布しない |
| ROS 2 | Jazzy（Docker の中） | [docs/ros2.ja.md](docs/ros2.ja.md) |
| レイトレーサ | LuisaRender のソースビルド、CUDA、OptiX | [docs/manual.ja.md](docs/manual.ja.md) §5.5 |

ほかの環境では確認していません。確認済みの版は [docs/manual.ja.md](docs/manual.ja.md) §2.1 にあります。CI（`.github/workflows/ci.yml`）は、ruff、Python 3.11 / 3.12 の Core のテスト、Python 3.12 / 3.13 の GPU を使わないテスト（`.[dev,test]`）を実行する設定です。

## クイックスタート

### 1. Core と Mock（GPU なし）

COARIA はクローンして editable install で入れます。PyPI には出していません。コードがリポジトリの最上位の `configs/`・`assets/` を読むので、wheel だけでは動きません。

```bash
git clone https://github.com/tomson784/coaria.git coaria
cd coaria
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e '.[dev]'
coaria --version
coaria run --config configs/mock.toml
python -m pytest -q tests/test_contract.py tests/test_machine_contract.py tests/test_cli.py
```

- `[dev]` だけでは、NumPy・trimesh・Genesis が要るテストはスキップされます。GPU を使わないテストの全体には `[test]` を足します（Python 3.12 以上）。すべてを流すには次のシミュレーターの環境を使います。
- Mock はテスト用の簡単な関節角度のモデルです。その RTF は Genesis・ROS 2・描画の性能を表しません。

### 2. シミュレーター（Genesis）

```bash
uv venv --python 3.12 .venv
uv pip install --python .venv/bin/python torch==2.11.0 --index-url https://download.pytorch.org/whl/cu128
uv pip install --python .venv/bin/python -e '.[dev,sim]'
source .venv/bin/activate   # 以下のコマンドは venv を有効にしたシェルで実行します
export PYTHONPATH=src            # 文書の例は、リポジトリのルートでこの形で実行します
python -m pytest -q    # 全体のテスト（数分かかる）

# 設定ファイルから起動（配置・機械・フィールド・材料・手法。docs/manual.ja.md 4章）
python scripts/simulate.py configs/sim/wheel_loader.toml
# ホイールローダーの掘削1回（接近 → 押し込み → 巻き込み → 後退 → 放土）
python scripts/run_dig.py --machine cad_wl --material soil
# 4視点の動画（粗い岩）
python scripts/run_dig.py --machine cad_wl --material coarse_rock \
    --cameras side,front,chase,closeup --tag views
# ダンプトラックへの積込み（2杯）
python scripts/run_truck_loading.py --machine cad_wl --truck cad_truck --cameras truck_side,bed,chase,overview
# バックホウ。cad_backhoe20・cad_dozer・cad_truck も同じ（`--motion kinematic` で運動学的な型）
python scripts/run_site.py --machine cad_backhoe
# 機械がフィールドに出てきて何もしない（デモの動きなし。4 つのスクリプトとも --policy idle）
python scripts/run_site.py --machine cad_backhoe --policy idle --viewer --realtime
# 複数台の連携
python scripts/run_fleet.py --models cad --cameras overview,excavator,loader,follow_b
```

- `[sim]` は numba（0.68.1）も入れます。LiDAR が機械とトラックのメッシュに当てる光線計算（`lidar_objects` が `scene` / `all` のとき）に使います。numba がないときは NumPy で計算します。1 回のスキャンが遅くなり、警告が 1 回出ます。地形、車輪の支持、運動学、カメラ画像の後処理、積荷の山の表示の CPU カーネルにも使います（NumPy の代わりの実装があり、`COARIA_*_KERNEL=numpy` でそちらを使います）。
- 結果は `outputs/<デモ>/...`（`outputs/dig`、`outputs/truck`、`outputs/site`、`outputs/fleet`）に出ます。`config.toml`、`report.json`、`log.csv`、動画、グラフ。`outputs/` は git の管理外で、デモの動画はリポジトリに入っていません。
- 手元の機械モデル（配布しないモデル。URDF などの description パッケージ）は、git の対象外のマニフェストで登録できます（[assets/README.ja.md](assets/README.ja.md)）。

### 3. Docker

```bash
export COARIA_UID=$(id -u) COARIA_GID=$(id -g)
C="docker compose -f docker/compose.yaml -f docker/compose.wsl.yaml"   # WSL2。Linux は compose.yaml だけ（未確認）
$C build && $C run --rm coaria                                         # pytest
$C run --rm coaria python scripts/run_dig.py --field river --quality fast --cameras side
```

| イメージ | 用途 |
|---|---|
| `coaria:dev`（`docker/compose.yaml`） | シミュレーターとテスト |
| `coaria:ros2-jazzy`（`scripts/ros2_docker.sh build`） | ROS 2 のブリッジ（Mock） |
| `coaria:ros2-genesis` | ROS 2 のブリッジ（Genesis） |
| `coaria:ros2-mio` | ROS 2 と機械の入出力のプロファイル・センサー |
| `coaria:ros2-ext-topics` | 外部トピックブリッジ |

イメージは Python の環境だけです。ソースと `assets/models` は実行時にマウントします（[docs/manual.ja.md](docs/manual.ja.md) §2.5）。イメージは配布しないでください。

### 4. ROS 2 のブリッジ（Docker、Mock）

```bash
scripts/ros2_docker.sh build     # イメージ coaria:ros2-jazzy
scripts/ros2_docker.sh shell     # コンテナの中の、ROS 2 を読み込んだシェル
python3 -m coaria.adapters.ros2.bridge --mode ros2_realtime   # シェルの中で
```

トピック、Genesis の Backend、lockstep は [docs/ros2.ja.md](docs/ros2.ja.md)、計測は [docs/ros2_measurements.ja.md](docs/ros2_measurements.ja.md) にあります。ブリッジは、シミュレーションの ROS domain（既定の `ROS_DOMAIN_ID` は 42、発見の範囲は `LOCALHOST`）でだけ起動します。

## 仕組み

```mermaid
flowchart LR
  subgraph ROS2["ROS 2 側（計画・ルールベース・追従制御）"]
    P["計画 / ルールベース"]
  end
  subgraph Policy["上位の制御（交換可能）"]
    S["スクリプト上位の制御<br>掘削・積込み"]
    V["VLA / LeRobot<br>（未実装）"]
  end
  subgraph Core["COARIA Core（Genesis・ROS・torch に依存しない）"]
    C["Observation / Action 契約<br>MachineCommand / MachineFeedback<br>時刻・epoch・sequence・有効期限"]
    R[固定tick実行]
  end
  subgraph Backends["Backend（交換可能）"]
    G["Genesis<br>ホイールローダー・バックホウ・ブルドーザー・ダンプ・複数台"]
    M[Mock]
    RP["Replay<br>（未実装）"]
  end
  T["TerrainCore<br>T0 高さ場＋台帳"]
  W[描画ワーカー]
  P -. ROS 2 アダプタ .-> C
  S --> C
  V -.-> C
  C --> R --> G & M
  R -.-> RP
  G --> T
  G -- 状態のスナップショット --> W
  W -- 画像（取得時刻つき） --> G
```

- 共通化するのは、観測・指令の意味と、時刻・座標の契約です。通信方式は共通化しません。
- シミュレーション専用の step / reset は、共通の契約に入れません。
- 地形は T0（高さ場）が既定です。毎フレームのシーン再構築はせず、変わったタイルだけを表示で更新します。
- 詳しくは [docs/architecture.ja.md](docs/architecture.ja.md) と [docs/algorithms.ja.md](docs/algorithms.ja.md) にあります。

## ドキュメント

文書は英語と日本語の両方があります。英語版が `foo.md`、日本語版が `foo.ja.md` です（このファイルと [README.md](README.md) など）。

一覧は [docs/README.ja.md](docs/README.ja.md) にあります。何から読むかは、[docs/README.ja.md の「どこから読むか」](docs/README.ja.md#どこから読むか)にあります。デモを動かす、自分の機械を入れる、地形や Backend を拡張する、ROS 2 とつなぐ、の目的ごとに読む順を示しています。

| 文書 | 内容 |
|---|---|
| [docs/manual.ja.md](docs/manual.ja.md) | 使い方（スクリーンショット付き）、全オプション、Python API、出力、環境構築 |
| [docs/architecture.ja.md](docs/architecture.ja.md) | 全体の構成 |
| [docs/algorithms.ja.md](docs/algorithms.ja.md) | 地形・駆動・上位の制御・カメラのアルゴリズム |
| [docs/references.ja.md](docs/references.ja.md) | 参考文献（アルゴリズムの出典: AGX Terrain、OPERA、標準の方法） |
| [docs/interface_contract.ja.md](docs/interface_contract.ja.md) | 観測・指令の契約（暫定） |
| [docs/machine_io.ja.md](docs/machine_io.ja.md) | 機械の入出力のプロファイルとセンサーセット（暫定） |
| [docs/ros2.ja.md](docs/ros2.ja.md)、[docs/ros2_sensors.ja.md](docs/ros2_sensors.ja.md)、[docs/ros2_measurements.ja.md](docs/ros2_measurements.ja.md) | ROS 2 アダプタ、カメラ・深度・LiDAR、計測の記録 |
| [docs/ext_topics_bridge.ja.md](docs/ext_topics_bridge.ja.md) | 拡張: 外部トピックブリッジ（SIM 専用） |
| [docs/rtf_matrix.ja.md](docs/rtf_matrix.ja.md)、[docs/realtime_performance.ja.md](docs/realtime_performance.ja.md) | リアルタイム係数の実測と条件 |
| [docs/terrain_materials.ja.md](docs/terrain_materials.ja.md) | 土砂・砕石・岩のシミュレーションの仕組み（物理・COARIA 独自の簡易モデル・表示だけの部分、スクリーンショット付き） |
| [docs/genesis_vs_original.ja.md](docs/genesis_vs_original.ja.md) | どこまでが Genesis の標準の機能で、どこからが COARIA のオリジナルか |
| [docs/dynamics_scope.ja.md](docs/dynamics_scope.ja.md) | 運動学的な型と動力学的な型が何をシミュレーションするか、実機との違い、どちらを使うか |
| [docs/contacts.ja.md](docs/contacts.ja.md) | 何と何が接触するか（型ごと）、ショベルのダンプ回避、接触の監視 |
| [docs/demo_motion.ja.md](docs/demo_motion.ja.md) | デモの動きを作っているコードの場所（上位の制御・段階・走り方） |
| [docs/granular_entities.ja.md](docs/granular_entities.ja.md) | 実験: MPM / PBD の entity 版（opt-in） |
| [docs/extending/tutorial_own_machine.ja.md](docs/extending/tutorial_own_machine.ja.md) | チュートリアル: 自分の機械を入れる（機械パッケージ） |
| [docs/extending/README.ja.md](docs/extending/README.ja.md) | 機械・材料・上位の制御・Backend の追加 |

## 状況と計画

研究の初期段階です（版 0.1.0、未リリース）。計画（M1〜M5）は [DEVELOPMENT_ROADMAP.ja.md](DEVELOPMENT_ROADMAP.ja.md) にあります。版ごとの変更は [CHANGELOG.ja.md](CHANGELOG.ja.md) にあります。

> **デモとサンプルの位置づけ**: COARIA に入っている作業手順や動き（デモの上位の制御、建機の動き、複数台の連携、ROS 2 のサンプル）は、物理の挙動と描画を確かめること、COARIA を紹介することが目的です。参照実装ではありません。実際のタスクプランナーや制御は、利用する開発者が ROS 2 または Genesis の API を通じて作ります。

開発には AI の支援（Claude Code）を使っています。commit には `Co-Authored-By` の行が付いています。

## 参加・セキュリティ・行動規範

- [CONTRIBUTING.ja.md](CONTRIBUTING.ja.md): fork と pull request、テストと ruff、設計の判断、DCO の sign-off。
- [SECURITY.ja.md](SECURITY.ja.md): 脆弱性は非公開で報告してください。
- [CODE_OF_CONDUCT.ja.md](CODE_OF_CONDUCT.ja.md)。

## 引用

[CITATION.cff](CITATION.cff) を参照してください。

## 建機のモデルについて

- COARIA に同梱する機械のモデルは、シミュレーションのデモのために作った**架空の機械**です。対象は、`assets/models` の CAD モデル（ベルトコンベヤを含む）です。実在の製品や機種を表すものではなく、どのメーカーとも関係ありません。
- 寸法、質量、重心、慣性、関節の範囲、トルクや速度の上限、油圧・履帯・車輪のパラメータは、おおよその値か、仮に決めた値です。
- 運動学的な型と動力学的な型が何をシミュレーションするか、実機とどう違うかは [docs/dynamics_scope.ja.md](docs/dynamics_scope.ja.md) にまとめています。
- ローカルマニフェストで読み込む手元のモデルは、COARIA に含まれません。

## ライセンス

COARIA は [Apache License 2.0](LICENSE) で公開しています。コード、文書、画像、`assets/models` の機械のモデルが対象です（[NOTICE](NOTICE)）。

- 依存するソフトウェア（Genesis、PyTorch など）は、それぞれのライセンスに従います。このリポジトリはそれらを再配布しません。Docker のイメージも配布しません（Genesis の依存の中に、コピーレフトや配布の制限のあるものがあります）。
- 名称「COARIA」の商標の調査はしていません。
