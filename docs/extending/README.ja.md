# COARIA を拡張する

[English](README.md) | 日本語

対象: COARIA に、オリジナルの建機、土砂・砕石の材料、地形のアルゴリズム、上位の制御、バックエンドを足す人。

このディレクトリの文書は、いまのコードにある拡張点を説明します。無いものは「未実装」と書きます。値の多くは仮のもので、校正していません。

> **デモとサンプルの位置づけ**: COARIA に入っている建機の作業手順や動き（デモの上位の制御、建機の動き、複数台の連携、ROS 2 のサンプル）は、物理の挙動と描画の状態を確かめること、利用者に COARIA を紹介することを目的に用意したものです。実際のタスクプランナーや制御アルゴリズムは、利用する開発者が ROS 2 または Genesis の API を通じて作り、機械ごとに適用するものです。デモの上位の制御は参照実装ではなく、パラメータもデモ用の暫定値です。 独自の作業や制御は、[policies_and_backends.ja.md](policies_and_backends.ja.md) の上位の制御の差し込み口か、ROS 2 のトピック（[../ros2.ja.md](../ros2.ja.md)）から入れてください。

## 目次

<!-- toc:start -->
- [1. 文書の一覧](#1-文書の一覧)
- [2. どこに手を付けるか](#2-どこに手を付けるか)
  - [2.1 指令が動きになるまで](#21-指令が動きになるまで)
  - [2.2 COARIA を変えずにできること](#22-coaria-を変えずにできること)
  - [2.3 COARIA のソースを変えること](#23-coaria-のソースを変えること)
- [3. 層と依存の約束](#3-層と依存の約束)
- [4. 共通の決まり](#4-共通の決まり)
- [5. 変更したら](#5-変更したら)
<!-- toc:end -->

---

## 1. 文書の一覧

| 文書 | 内容 |
|---|---|
| [tutorial_own_machine.ja.md](tutorial_own_machine.ja.md) | **自分の機械はここから。** ソースツリーの外の機械パッケージ（URDF と `coaria_machine.toml`）。値ごとの測り方と確かめ方、道具の接触、ホイールローダー、ダンプトラック、独自の機構の機械（種類 `custom`: 関節ごとの位置・速度・トルクの駆動、走行の型）、センサー、自分の指令信号、ROS 2。サンプル: `examples/machine_package/sample_excavator`、`sample_wheel_loader`、`sample_dump_truck`、`sample_mucking_loader` |
| [machine_package_format.ja.md](machine_package_format.ja.md) | `coaria_machine.toml` のすべてのキー、見つけ方（`COARIA_MACHINE_PATH`、`--machine-file`、Docker）、符号、種類 `custom`（format 2）、制限 |
| [own_machine_models.ja.md](own_machine_models.ja.md) | ソースツリーの中の建機モデル（複数台の場面、サンプルの変更）。`cad_*` はサンプルで、差し替えるか新しい名前で足す。機種ごとの登録、デモの一覧、動力学的な型、複数台、指令、確認、今のコードの制限 |
| [machines.ja.md](machines.ja.md) | 新しい機械を足す（運動学的な型を持つ建機、CAD モデルの登録、車輪のサスペンション、指令スキーマと駆動モデル、上位の制御、テスト、デモ、資産の権利） |
| [materials.ja.md](materials.ja.md) | 土砂・砕石の材料を足す（`Material` の項目、T0 への効き方、剛体粒プール、検証、測るべき値） |
| [terrain_algorithms.ja.md](terrain_algorithms.ja.md) | 地形のアルゴリズムを足す（バックエンドが使う地形の機能、守る約束、T1 / T2 の進め方、差し替えとテスト） |
| [policies_and_backends.ja.md](policies_and_backends.ja.md) | 上位の制御とバックエンドを足す（Observation だけを入力にする、`RobotBackend` / `SimulationBackend`、契約テスト） |
| [control_io.ja.md](control_io.ja.md) | 自分の機械の制御の入出力を書く（2 つの入口と選び方、関節の指令の変換の手順、守る約束） |
| [actuator_models.ja.md](actuator_models.ja.md) | 油圧・アクチュエータのモデルを書く（遅れ、ポンプを分け合う関節）。サンプル、守る約束、確かめ方 |

ソースの中にも短い説明があります（英語と日本語）。

- [src/coaria/adapters/README.ja.md](../../src/coaria/adapters/README.ja.md): ROS 2 のアダプタ（SIM ブリッジ、C++ の前段、machine_io、ext_topics）のモジュールの一覧
- [src/coaria/terrain/README.ja.md](../../src/coaria/terrain/README.ja.md): 地形（T0 の高さ場）のモジュールの説明

先に読むもの:

- `DEVELOPMENT_ROADMAP.ja.md`（M1〜M5）
- `docs/interface_contract.ja.md`（Action / Observation、機械レベルの指令、時刻）
- `docs/manual.ja.md` の 1章（層の関係）と 11章（テスト）
- [../architecture.ja.md](../architecture.ja.md)（層、Backend、プロセス）と [../algorithms.ja.md](../algorithms.ja.md)（計算の中身）

---

## 2. どこに手を付けるか

### 2.1 指令が動きになるまで

```mermaid
flowchart LR
  A["1. 自分の制御<br/>（上位の制御、ROS 2 のノード）"] --> B["2. 変換<br/>自分の信号 → 関節の指令"] --> C["3. 応答<br/>遅れ、油圧"] --> D["4. 関節と車体<br/>剛体か運動学"]
  D <--> E["5. 土<br/>掘削の力、足元の摩擦"]
  D --> F["6. センサー<br/>カメラ、LiDAR、エンコーダ"]
  E --> F
  F --> A
```

| 段 | 差し込み口 | 既定 |
|---|---|---|
| 1. 自分の制御 | `Policy`、または ROS 2 のノード（[policies_and_backends.ja.md](policies_and_backends.ja.md)、[../ros2.ja.md](../ros2.ja.md)） | 付属の動作 |
| 2. 変換 | `--joint-converter`、または RAW のプロファイル（[control_io.ja.md](control_io.ja.md)） | なし。関節の指令をそのまま使う |
| 3. 応答 | `--actuators`（[actuator_models.ja.md](actuator_models.ja.md)） | なし。指令はすぐ効く |
| 4. 関節と車体 | 機械パッケージ: URDF、関節の速度とトルク、`[dynamic]`（[machine_package_format.ja.md](machine_package_format.ja.md)） | その機械の値 |
| 5. 土 | 材料、掘削の抵抗、`--ground-grip`（[materials.ja.md](materials.ja.md)、[terrain_algorithms.ja.md](terrain_algorithms.ja.md)） | `soil` か `crushed_stone` |
| 6. センサー | 機械パッケージの `[cameras]`、`[lidars]`、センサーのセット（[../machine_io.ja.md](../machine_io.ja.md)） | その機械のセンサー |

`cad_wl` のレバーとペダルの指令（`control_mode="machine"`）と、RAW のプロファイルの信号は、3 の代わりに、専用の駆動モデル（エンジン、ポンプ、駆動力）を通ります。ここでは `--actuators` は使えません（[machines.ja.md](machines.ja.md) 6章）。

### 2.2 COARIA を変えずにできること

自分のファイルを書き、オプション、設定ファイル、Python のどれかで指定します。

| やりたいこと | 書くもの | 文書 |
|---|---|---|
| **機械** | | |
| 自分のショベル、ブルドーザー、ホイールローダー、ダンプトラック、独自の機構の機械 | 機械パッケージ: URDF と `coaria_machine.toml`、`COARIA_MACHINE_PATH` | [tutorial_own_machine.ja.md](tutorial_own_machine.ja.md) |
| 自分の機械にカメラや LiDAR を付ける | パッケージの `[cameras.<name>]`、`[lidars.<name>]` | [machine_package_format.ja.md](machine_package_format.ja.md) 7章 |
| **指令、油圧、センサー** | | |
| 自分の指令の信号を使う | 関節の指令の変換（Python のクラス）、または RAW のプロファイル（YAML） | [control_io.ja.md](control_io.ja.md) |
| 関節の動きに遅れを付ける | `actuators` の TOML ファイル | [../manual.ja.md](../manual.ja.md) 4.6節 |
| 自分の油圧・アクチュエータのモデル（例: ポンプの共有） | `JointResponse` のクラスと TOML ファイル | [actuator_models.ja.md](actuator_models.ja.md) |
| レバー指令の `cad_wl` の、エンジン、ポンプ、駆動力の値 | Python で `drive_params=WheelLoaderDriveParams(...)` | [machines.ja.md](machines.ja.md) 6.2節 |
| エンコーダ、IMU、GNSS の雑音、周期、取り付け位置 | センサーのセット（YAML）、`--sensor-suite` | [../machine_io.ja.md](../machine_io.ja.md) 5章 |
| **土と場面** | | |
| 実験用の材料 | Python で `register_material` | [materials.ja.md](materials.ja.md) 2.2節 |
| 機械と山の配置 | 設定ファイル（`configs/sim/`） | [../manual.ja.md](../manual.ja.md) 4章 |
| **制御とデータ** | | |
| 上位の制御（スクリプト、学習済みモデル） | `Policy` の形のクラス | [policies_and_backends.ja.md](policies_and_backends.ja.md) 2章 |
| ROS 2 から制御する | ブリッジのトピックを使う自分のノード | [../ros2.ja.md](../ros2.ja.md) |
| 付属の掘削の動作から、LeRobot のデータセットを作る | `scripts/record_dig_episode.py`、`scripts/lerobot_convert.py`。学習したモデルを LeRobot 経由で動かす経路は未実装 | [アダプタの README](../../src/coaria/adapters/README.ja.md) |

### 2.3 COARIA のソースを変えること

| やりたいこと | 触るところ | 文書 |
|---|---|---|
| ソースツリーの中の新しいホイールローダー | `robots/wheel_loader.py` の `_cad_specs` の `WheelLoaderSpec` | machines.ja.md 2章 |
| 新しい種類の機械（運動学的な型で動かす） | `robots/site_machines.py`（`SiteMachineSpec`、`ToolSpec`）、`policies/site_scripts.py`、`backends/site_scenarios.py` | machines.ja.md 3章 |
| 自分の建機モデルを導入する（全体の流れ） | own_machine_models.ja.md の手順 | own_machine_models.ja.md |
| 自分で作った CAD の URDF を使う | `assets/models/<package>/`、`robots/cad_models.py` の `_models()`（`CadModel`、`Paint`、`Linkage`） | machines.ja.md 4章 |
| 車輪のばね・減衰 | `robots/wheel_suspension.py`（`WheelSuspension`） | machines.ja.md 5章 |
| 機械レベルの指令（ペダル・レバー） | `core/machine.py`（`MachineSchema`、`SCHEMAS`）、`machines/<機種>.py`（駆動モデル） | machines.ja.md 6章 |
| 土砂・砕石の材料 | `terrain/heightfield.py` の `MATERIALS`、または `terrain/protocol.py` の `register_material` | materials.ja.md |
| 道具（バケット・ブレード）と土の扱い | `terrain/heightfield.py` の `BucketGeometry`（`mode`、`heap_factor`、`side_spill_cost`） | materials.ja.md 3章、terrain_algorithms.ja.md 2章 |
| 地形のアルゴリズム（T0 の改良、T1、T2） | `terrain/`（新しいモジュール）、`terrain/protocol.py` の `TerrainModel` | terrain_algorithms.ja.md |
| 掘削の抵抗 | `terrain/resistance.py` の `DiggingResistance` と `RESISTANCE_MODELS`、`core/naming.py` の 2 つの名前の一覧 | terrain_algorithms.ja.md 5.3 節 |
| 上位の制御（スクリプト・学習済みモデル） | `policies/`、`core/interfaces.py` の `Policy` | policies_and_backends.ja.md 2章 |
| バックエンド（別のシミュレーター、記録の再生） | `backends/`、`core/interfaces.py` の `RobotBackend` / `SimulationBackend` | policies_and_backends.ja.md 3章 |
| ROS 2 の接続 | `adapters/ros2/`（SIM ブリッジ、追従・計画のノード）、`ros2/coaria_msgs` | [../ros2.ja.md](../ros2.ja.md)、policies_and_backends.ja.md 3.3 節 |
| 目標値の追従制御 | `control/target_tracking.py`（`TargetTracker`） | [../algorithms.ja.md](../algorithms.ja.md) 11.3 節 |

---

## 3. 層と依存の約束

| 層 | 依存してよいもの | 依存してはいけないもの |
|---|---|---|
| `core` | 標準ライブラリ | NumPy、Genesis、ROS、torch、LeRobot |
| `machines`（駆動モデル、機械パッケージ、確認の道具） | 駆動モデル（`machines/wheel_loader.py`）と `machines/package.py` は `core` と標準ライブラリだけ。確認の道具（`machines/check.py`、`machines/check_custom.py`）は NumPy と trimesh も使う | Genesis、ROS、torch。駆動モデルと `package.py` では NumPy も使わない |
| `terrain` | NumPy | Genesis、ROS、torch |
| `robots` | NumPy、一部は trimesh | Genesis、ROS |
| `policies` | `core`、NumPy | Genesis、ROS、torch を直接 import しない（学習済みモデルは上位の制御の中に閉じ込める） |
| `backends` | Genesis（遅延 import）、上のすべて | ROS（ROS は `adapters` 側） |

- Core が重い依存を持たないことは、`tests/test_machine_contract.py::test_core_and_drive_model_import_no_heavy_frameworks` で確かめています。新しい Core のモジュールを足したら、このテストの import の一覧にも足してください。
- 上位の制御とバックエンドは、契約（`coaria.core.contracts`、`coaria.core.machine`）だけでつながります。

---

## 4. 共通の決まり

- **計測していない性能、実行していないテストを事実として書かない。** 文書やコメントに数値を書くときは、条件とコマンドを添えます。
- **毎フレームのシーンの作り直しをしない。** 表示は変わったタイルだけを作り直します。
- **Ground Truth を上位の制御の入力に入れない。** 正確な土量や真の姿勢は `ground_truth()` などに分けます。
- **資産の権利を確かめる。** 自分で作ったモデルだけを使います。第三者の CAD や、非公開のモデルをコミット・公開しません（machines.ja.md 9章）。
- **ライセンスは Apache-2.0 です**（[LICENSE](../../LICENSE)）。新しいファイルも Apache-2.0 になります。新しいソースファイルには SPDX ヘッダーを付けてかまいません（[CONTRIBUTING.ja.md](../../CONTRIBUTING.ja.md)「ライセンスの表記」）。第三者のコードや資産は、出所とライセンスを確かめてから入れます。

---

## 5. 変更したら

1. テストを足す。NumPy だけで動くテストを優先する（Genesis が無くても動く）。
2. 実行する。

   ```bash
   PYTHONPATH=src python -m pytest -q
   ruff check src tests scripts
   ```

   ROS の環境を読み込んだシェルでは、ROS の pytest プラグインが混ざって失敗することがあります。`PYTHONPATH=src` を付けて、ROS の `PYTHONPATH` を上書きしてください。
3. 設計の判断は、いまの状態として `docs/` の文書に書く（[CONTRIBUTING.ja.md](../../CONTRIBUTING.ja.md#設計の判断) の「設計の判断」）。
4. PR の説明に、実行したコマンド・結果・未確認のことを書く。
