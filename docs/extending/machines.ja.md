# 新しい機械を足す

[English](machines.md) | 日本語

対象: オリジナルの建機（ホイールローダー、バックホウ（油圧ショベル）、ブルドーザー、ダンプトラックなど）を COARIA に足す人。

## 目次

<!-- toc:start -->
- [1. 方法を選ぶ](#1-方法を選ぶ)
- [2. ホイールローダー（`robots/wheel_loader.py`）](#2-ホイールローダーrobotswheel_loaderpy)
  - [2.1 手順](#21-手順)
  - [2.2 守ること](#22-守ること)
  - [2.3 `WheelLoaderSpec` の主な項目](#23-wheelloaderspec-の主な項目)
- [3. 運動学的な型を持つ建機（`robots/site_machines.py`）](#3-運動学的な型を持つ建機robotssite_machinespy)
  - [3.1 手順](#31-手順)
  - [3.2 道具の断面（`BucketGeometry`）](#32-道具の断面bucketgeometry)
- [4. 自作の CAD モデルを登録する（`robots/cad_models.py`）](#4-自作の-cad-モデルを登録するrobotscad_modelspy)
  - [4.1 手順](#41-手順)
  - [4.2 `Paint`（キャブの色など）](#42-paintキャブの色など)
  - [4.3 テスト](#43-テスト)
- [5. 車輪のサスペンション（`robots/wheel_suspension.py`）](#5-車輪のサスペンションrobotswheel_suspensionpy)
- [6. 機械レベルの指令と駆動モデル](#6-機械レベルの指令と駆動モデル)
  - [6.1 スキーマを作る（`core/machine.py`）](#61-スキーマを作るcoremachinepy)
  - [6.2 駆動モデルを作る（`machines/<機種>.py`）](#62-駆動モデルを作るmachines機種py)
  - [6.3 Mock で往復させる](#63-mock-で往復させる)
- [7. テスト](#7-テスト)
- [8. デモのスクリプト](#8-デモのスクリプト)
- [9. 資産の権利](#9-資産の権利)
<!-- toc:end -->

---

## 1. 方法を選ぶ

どの機械（油圧ショベル、ブルドーザー、ホイールローダー、ダンプトラック）も、ソースツリーの外の機械パッケージがいちばん早い。URDF と `coaria_machine.toml` を書き、コードは変えない（[tutorial_own_machine.ja.md](tutorial_own_machine.ja.md)、[machine_package_format.ja.md](machine_package_format.ja.md)）。下の方法 B と同じものを組み立てる。

ソースツリーの中では、機械の足し方は4通りあります。上ほど手間が少なく、下ほど自由です。

| 方法 | 向いているもの | 物理 | 例 |
|---|---|---|---|
| A. ホイールローダー（2章） | Genesis で動かすホイールローダー（屈折、車輪） | Genesis の剛体（車輪、関節の駆動） | `cad_wl` |
| B. 運動学的な型を持つ建機（3章） | クローラーの機械、作業機の動きを見たい | 動力学的な型（既定）では Genesis の剛体。運動学的な型（`motion="kinematic"`、`--motion kinematic`）ではなし（関節と車体の位置を直接決める） | `cad_backhoe`、`cad_backhoe20`、`cad_dozer`、`cad_truck` |
| C. 自作の CAD の URDF（4章） | 見た目を作り込みたい | A か B と組み合わせる | `cad_wl`、`cad_dozer` |
| D. 自分のバックエンド（policies_and_backends.ja.md） | 上のどれにも合わない | 自由 | — |

どの方法でも、次は共通です。

- 座標は REP-103（x 前、y 左、z 上）。関節の正負は COARIA の約束にそろえる（ブーム上げが正、バケット巻き込みが正、屈折は左が正）。
- 寸法・質量・速度の上限は「仮の値」と書く。製品の値を書き写さない（9章）。
- 地形との相互作用は、道具の断面 `BucketGeometry` を通して T0 地形が計算する（3.2節）。

---

## 2. ホイールローダー（`robots/wheel_loader.py`）

ホイールローダーは `MODELS` の `WheelLoaderSpec` です。同梱の `cad_wl` は、`_cad_specs()` が CAD のパッケージ（4章）から作ります。手元だけのモデルは、ローカルマニフェストから作ります（`_local_specs()`）。ほかの名前では、ホイールローダーの機械パッケージを引く。

### 2.1 手順

1. 機械モデルを CAD モデルとして登録する（4章）。
2. `robots/wheel_loader.py` の `_cad_specs()` に、`cad="<名前>"` の `WheelLoaderSpec` を足す（`cad_wl` がその例）。
   - 関節とリンクの名前（`steer_joint`、`boom_joint`、`bucket_joint`、`wheel_joints`、`bucket_link`、`base_link`）を渡す。
   - バケットのメッシュから、バケットの断面 `BucketGeometry` を作る（`bucket_from_mesh`、または `cad_wl` と同じく凸包）。刃先 `edge_xz` と上縁 `lip_xz` を渡す。
   - `dig_boom` と `edge_x0` は、最初は仮の値（例 `0.04`、`6.0`）を入れ、次の手順で測った値に置き換える。
3. 掘削の姿勢を校正する。

   ```bash
   PYTHONPATH=src python scripts/calibrate_dig_boom.py <名前> -0.02,0,0.02,0.04
   ```

   - `dig_boom`: 前輪に荷重が載り、バケットが地面から離れる、いちばん低いブーム角。
   - `edge_x0`: その姿勢での刃先の x。
4. 動かして確かめる。

   ```bash
   PYTHONPATH=src python scripts/run_dig.py --machine <名前> --material soil --cameras side
   ```

### 2.2 守ること

- 関節の符号は COARIA の決まり（1章）に合わせる。関節とリンクの名前の既定は `rear2front`、`front2boom`、`boom2bucket`、4つの車輪の関節、`bucket_link`、`rear_body_link` です。ほかの名前は `WheelLoaderSpec` で渡す。
- バケットの断面 `profile_xz` は、反時計回り（x-z）の凸多角形です。
- `tests/test_terrain_t0.py::test_bucket_profiles_are_ccw_convex_and_sized` は、すべての `MODELS` のバケット容量が 2.5〜6.0 m³ にあることを確かめます。大きく違う機械を足すときは、このテストの範囲を見直す。

### 2.3 `WheelLoaderSpec` の主な項目

| 項目 | 意味 |
|---|---|
| `wheel_radius`、`spawn_height` | タイヤ半径、出現時の base の高さ |
| `bucket` | `BucketGeometry`（地形が使う断面） |
| `cad` / `local` | URDF の出どころ（`cad_models` の名前、ローカルマニフェストの名前） |
| `dig_boom`、`edge_x0` | 2.1節の校正値 |
| `suspension` | `WheelSuspension`（5章）。`None` で車輪を車体に固定 |

- `MODELS` は import のときに作られます。非同期描画のワーカーは別のプロセスで、`MODELS[cfg.model]` を引き直します。実行中に辞書へ足したモデルは、ワーカーからは見えません。新しいモデルは、モジュールのコードで登録してください。

---

## 3. 運動学的な型を持つ建機（`robots/site_machines.py`）

バックホウ・ブルドーザー・ダンプトラックは、既定では動力学的な型で動かします。この章で作るのは運動学的な型です。動力学的な型がない機種は、運動学的な型で動きます。

- 車体: 指令の速度・旋回速度を、速度と加速度の上限つきで積分する。高さ場の上に平面を当てはめて置く。
- 関節: 角速度の指令を積分し、URDF の範囲で止める。
- 道具と土: T0 地形の `interact` で、切り取り・積込み・押し出し・こぼれを計算する。反力は記録するだけで、機械には返さない。

### 3.1 手順

機械パッケージは、マニフェストから手順 1〜4 を行う（油圧ショベル、ブルドーザー、ダンプトラック）。以下はソースツリーの中の機械の手順。

1. `SiteMachineSpec(cad=...)` を作り、`_cad_specs()`（`assets/models` の URDF、4章）に足して、`CAD_SITE_MACHINES` に名前を足す。

   | 項目 | 意味 |
   |---|---|
   | `kind` | `"excavator"`、`"dozer"`、`"dump_truck"`。`"dump_truck"` だと荷台の積荷（`VesselLoad`）を作る。非推奨の別名 `"carrier"` も受け付ける |
   | `joints` | 役割 → URDF の関節名（例 `{"boom": "boom_joint"}`） |
   | `joint_speed` | 役割 → 角速度の上限（rad/s、仮） |
   | `track_length`、`track_gauge` | 接地の長さと左右の間隔（地形への当てはめに使う） |
   | `max_speed`、`max_yaw_rate` | 走行の上限（仮） |
   | `tool` | `ToolSpec(link, BucketGeometry)`。道具が無い機械は `None` |
   | `extra` | 機種ごとの追加（荷台の箱 `vessel_box`、排出口 `vessel_lip` など） |
   | `cad` | `cad_models` の名前（4章） |

2. 道具の断面を作る（3.2節）。
3. 上位の制御を書く（`policies/site_scripts.py`）。入力は `SiteState`（時刻、車体の位置と前後の傾き、速度、関節角）だけにする。
4. シナリオを足す（`backends/site_scenarios.py` の `build_scenario`）。土山・カメラ・初期姿勢を決める。
5. テストを足す（7章）。`scripts/run_site.py --machine` は名前を `is_site_machine`（`CAD_SITE_MACHINES` と機械パッケージ）で確かめるので、スクリプトの変更は要らない。

注意: `run_site.py` の上位の制御が使う指令 `coaria.robots.site_commands.SiteDriveCommand`（速度、旋回速度、関節の角速度）は、仮のものです。`coaria.core.machine.MachineCommand`（機械レベルの指令）とは別のものです。`coaria.backends.genesis_site` の `MachineCommand`、`JointCommand`、`MachineState` は、`SiteDriveCommand`、`SiteJointCommand`、`SiteState` の非推奨の別名です。ROS 2 側からは、関節レベルの指令で動かせます（`site_joint.JOINT_SITE_MACHINES` と機械パッケージ、スキーマは `joint_rate_schema`、ブリッジの `--joint-converter`）。[control_io.ja.md](control_io.ja.md) と [../ros2.ja.md §16](../ros2.ja.md#16-関節レベルの指令と受けた信号からの変換) を見てください。6章のレバー・ペダルのスキーマは任意です。

### 3.2 道具の断面（`BucketGeometry`）

地形は、道具を「リンクの x-z 平面の凸多角形を y 方向に押し出したもの」として扱います。

| 項目 | 意味 |
|---|---|
| `profile_xz` | 断面。反時計回りの凸多角形（リンク座標系） |
| `edge_xz` | 刃先 |
| `lip_xz` | 開口の上縁。刃先から上縁までが開口 |
| `width` | 幅 |
| `heap_factor` | 山盛りの大きさの倍率 |
| `side_spill_cost` | 横へ逃げる量のかかりにくさ（1 = 前と同じ、ブレードは 10） |
| `mode` | `"attitude"`（ホイールローダー）、`"drive"`（バックホウの引き込み）、`"push"`（ブレード、何も持たない） |

- メッシュから作るときは `tool_from_mesh(path, edge_xz, lip_xz, ...)` を使う。メッシュの側面の凸包が断面になります。
- 刃先と上縁は、メッシュを見て手で決めます（`scripts/preview_cad_models.py` の画像が役に立ちます）。
- 道具のモードの詳細は [algorithms.ja.md §1.5](../algorithms.ja.md#15-道具のモード) にあります。

---

## 4. 自作の CAD モデルを登録する（`robots/cad_models.py`）

> 導入の全体の流れ（サンプルとの差し替え、名前を足す箇所の一覧、動力学的な型、複数台、デモの一覧）は [own_machine_models.ja.md](own_machine_models.ja.md) にまとめています。

CAD から書き出した ROS 形式のパッケージ（`<package>/urdf/*.urdf`、`<package>/meshes/*.stl`）を、そのまま使えます。元のファイルは変えず、シミュレータ用の写しを `outputs/cache/cad_models/` に作ります。

### 4.1 手順

1. パッケージを `assets/models/<package>/` に置く。**自分で作ったものだけ**（9章）。
2. `_models()` に `CadModel` を足す。

   | 項目 | 意味 |
   |---|---|
   | `package`、`urdf`、`ros_package` | パッケージのディレクトリ、URDF の相対パス、`package://` の名前 |
   | `kind` | `"wheel_loader"`、`"excavator"`、`"dozer"`、`"dump_truck"`、`"plant"` |
   | `root_origin` | 新しい base の原点（CAD の座標）。ホイールローダーは後軸の中心 |
   | `wheels` | 車輪のリンク → (半径, 幅)。当たり判定は円柱になる |
   | `flip` | 正負を反転する関節（COARIA の約束に合わせる） |
   | `limits` | 関節の範囲の上書き（COARIA の正負で） |
   | `no_collision` | 当たり判定を持たせないリンク（シリンダなど表示だけのもの） |
   | `linkages` | `mimic` で書かれていない油圧シリンダの表示（`Linkage`） |
   | `paint` | 色分け（`Paint`、4.2節） |
   | `visual_faces`、`collision_faces` | メッシュを間引く割合と面数 |

3. 使い道に合わせて、2章（`WheelLoaderSpec(cad=...)`、`robots/wheel_loader.py` の `_cad_specs`）か、3章（`SiteMachineSpec(cad=...)`）に登録する。
4. 姿勢を画像で確かめる。

   ```bash
   python scripts/preview_cad_models.py
   ```

5. 写しの形式を変えたら、`cad_models.FORMAT` の番号を上げる（キャッシュを作り直すため）。

![公開 CAD モデル4機種を正規化して Genesis に読み込んだ初期姿勢](../images/extending/cad_models_lineup.jpg)

図: 公開 CAD モデル4機種（cad_wl / cad_backhoe / cad_dozer / cad_truck）を正規化した URDF で Genesis に読み込み、初期姿勢を斜め前から見たものです。手順4の `scripts/preview_cad_models.py` のコンタクトシートから切り出しました（`scripts/docs_figures/genesis_shots.py cad_lineup`）。

### 4.2 `Paint`（キャブの色など）

- 書き出しでは、1つのリンクに1色しかありません。
- STL の中で、CAD のボディは別々の連結成分として残っています。
- `Paint(link, rgba, bodies)` は、連結成分のうち、バウンディングボックスが `bodies` のどれかと 0.01 m 以内で合うものに色を付けます（正規化したリンク座標系）。
- 1つのリンクで、最初に合った `Paint` が使われます。
- ボディのバウンディングボックスは、`trimesh` でメッシュを `split()` して調べます。

### 4.3 テスト

`tests/test_cad_models.py` が、ゼロ姿勢で形が変わらないこと、リンク機構の表示などを確かめます。パッケージが無いときはスキップします。新しいモデルを足したら、同じ形のテストを足してください。

---

## 5. 車輪のサスペンション（`robots/wheel_suspension.py`）

車輪と車体の間に、上下のばね・ダンパーを入れます。

- `add_wheel_suspension(urdf, wheel_joints, WheelSuspension(...))` が、車輪ごとに直動関節 `<車輪の関節>_susp` とハブのリンクを足します。
- ばね定数は、URDF の総質量を車輪の数で割った荷重と、`sag`（静止時の沈み）から決めます（`spring()`）。減衰は `zeta` から。
- ばね定数は、ビルドの後に `set_dofs_stiffness` で設定します（`backends/parts/loader_dynamics.py` の `bind_loader`）。新しいバックエンドでも同じことが要ります。

| 項目 | 既定 | 意味 |
|---|---|---|
| `sag` | 0.04 m | 静止時の沈み |
| `zeta` | 0.3 | 減衰比 |
| `bump` / `droop` | 0.10 / 0.03 m | 縮み側・伸び側のストローク |
| `hub_mass` | 60 kg | ハブ（ばね下）の質量 |

- 値は仮のものです。タイヤと車軸のたわみをまとめて表します。
- ホイールローダーでは `WheelLoaderSpec.suspension` で指定します。`None` で無しになります。
- サスペンションを変えると、掘削姿勢が変わることがあります。2.1節の校正をやり直してください。
- 運動学的な型の機械（3章）には効きません。

---

## 6. 機械レベルの指令と駆動モデル

[ロードマップ](../../DEVELOPMENT_ROADMAP.ja.md)では、シミュレータは実機の ECU（電子制御ユニット）と同じ意味の入力（ペダル・レバー）を受けます。関節レベルの指令のスキーマ（`<model>_joints/0.1`。種類 `custom` の機械パッケージは `/0.2`）は、すべての機械にあります。レバー・ペダルのスキーマがあるのはホイールローダー（`wheel_loader/0.1`）だけです。ほかの機種は M5 の作業です。

### 6.1 スキーマを作る（`core/machine.py`）

```python
from coaria.core.machine import ChannelSpec, MachineSchema

EXCAVATOR_SCHEMA = MachineSchema(
    machine="excavator", version="0.1",
    inputs=(
        ChannelSpec("swing_lever", "1", -1.0, 1.0, doc="left swing positive"),
        ChannelSpec("boom_lever", "1", -1.0, 1.0, doc="raise positive"),
        # ...
        ChannelSpec("travel_lock", "bool", 0.0, 1.0, discrete=(0.0, 1.0)),
    ),
    outputs=(
        ChannelSpec("swing_angle", "rad", -3.2, 3.2),
        # ...
    ),
    fallback=(("travel_lock", 1.0),),  # applied on expiry (simulation convention only)
)
```

- 上の例は書き方の説明です。入力の一覧・範囲・正負は、連携先（実機側）と合意するまで暫定です。
- `ChannelSpec`: 名前、単位、範囲、解放値（`neutral`）、離散値（`discrete`）。
- 範囲外・非有限・離散値以外は `ValueError` で拒否されます（丸めません）。
- `fallback`: 期限切れのときに解放値を上書きする値（シミュレーションの約束事）。
- `SCHEMAS`（`SchemaRegistry`）は変更できません。`SCHEMAS.with_(EXCAVATOR_SCHEMA)` で新しい一覧を作るか、`core/machine.py` の `SchemaRegistry(...)` の呼び出しに足します。どちらも `"<machine>/<version>"` で引けます。
- `core` は標準ライブラリだけで書きます（NumPy も使わない）。

### 6.2 駆動モデルを作る（`machines/<機種>.py`）

`machines/wheel_loader.py` の `WheelLoaderDrive` が手本です。

- 入力: スキーマの順の値、`dt`、車速、各チャンネルの負荷（0〜1）。
- 出力（`DriveOutput`）: 駆動力、ブレーキ力、関節の角速度の要求と力の上限、エンジン回転、ポンプ圧の推定。
- 中身: エンジンの遅れ、ポンプ流量の取り合い（ステアリング優先）、スプールの不感帯、リリーフ、走行の駆動力。
- 純粋な Python で書く（Genesis にも NumPy にも依存しない）。Mock からも物理のバックエンドからも使うため。
- パラメータは `dataclass(frozen=True)` にまとめ、「仮の値」と書く。実機データ（P8）で合わせられる形にする。

### 6.3 Mock で往復させる

`backends/mock_machine.py` の `MockMachineBackend` が手本です。

- `send_command` で `validate_command`（スキーマ、時計と epoch、期限、sequence）を通す。
- `step` で、有効な指令があればその値、無ければ `fallback_inputs()` を使う。`command_state` を `ACTIVE` / `EXPIRED` にする。
- `observe` で `Observation.machine` に `MachineFeedback` を入れる。

Genesis のホイールローダーは `GenesisWLConfig(control_mode="machine")` で `send_command` を受けます。車輪は力の制御、作業機は角速度を積分した位置目標と力の上限（`effort_limit`）で動かします。中身は [../algorithms.ja.md](../algorithms.ja.md) の 11.1 節です。ほかの機種には、機械レベルの駆動モデルはありません。運動学的な型でも動力学的な型でも、関節を直接駆動します。

---

## 7. テスト

| 足すもの | テストの例 |
|---|---|
| ホイールローダー | バケット断面が反時計回りの凸で、容量がもっともらしい（`test_terrain_t0.py`）。URDF が書ける |
| 3章の建機 | 順運動学が URDF の関節の原点と合う。シナリオを描画なしで回して体積が保存される（`test_site_machines.py`、`test_cad_models.py::test_site_cycles_complete_headless`） |
| CAD モデル | ゼロ姿勢で形が変わらない、色分けが合う（`test_cad_models.py`） |
| サスペンション | 車輪ごとにばねの関節がある、ゼロ姿勢で車輪の位置が変わらない、二重に足さない（`test_wheel_suspension.py`） |
| スキーマ・駆動モデル | 範囲外を拒否する、期限切れで `fallback`、不感帯、流量の取り合い（`test_machine_contract.py`） |

- 資産（`assets/` の下）が無い環境でも、テストはスキップで終わるようにする（`pytest.mark.skipif`）。
- Genesis が要るテストは `pytest.importorskip("genesis")` を付ける。
- 体積の保存は、`coaria.terrain.protocol.ledger_errors` で確かめられる（terrain_algorithms.ja.md 6章）。

---

## 8. デモのスクリプト

- 既存のスクリプトに機種を足すのが簡単です。
  - ホイールローダー: `scripts/run_dig.py --machine`、`scripts/run_truck_loading.py --machine`（`MODELS` から自動で選べる）。
  - 3章の建機: `scripts/run_site.py --machine`（`CAD_SITE_MACHINES` の名前と機械パッケージを受け付ける）。
  - 複数台: `scripts/run_fleet.py`（`backends/genesis_fleet.py`）。
- 組み込みの機械の名前と種類は、1 つの表 `coaria.robots.registry.BUILTIN_MACHINES` にあります（`list_machines(kind)`、`machine_kind(name)`。`COARIA_MACHINE_PATH` の機械パッケージは組み込みの機械の後に来ます）。組み込みの機械を足すときは、この表にも足します。`tests/test_machine_registry.py` が `MODELS`・`CAD_SITE_MACHINES` と合っているかを確かめます。
- 出力は `outputs/`（git 管理外）に出ます。動画や画像をリポジトリに入れるときは、9章を確かめてください。

---

## 9. 資産の権利

- **自分で作ったモデルだけを使ってください。** 寸法・質量・形は、自分で決めた値にします。製品のカタログ値や図面を書き写さないでください。
- **第三者の CAD・非公開の CAD をコミットしないでください。** 権利が確かめられないものは、手元（`assets/` の git 管理外の場所、または外部のディレクトリ）に置きます。
- **手元の機械モデル（ローカルマニフェストに登録したもの）は、コミット・公開しないでください。** 画像・動画・文書の図にも使わないでください。そのモデルを使った実行結果を公開の資料に載せないでください。
- `assets/` は `assets/models/` 以外 `.gitignore` に入っています。手元の機械モデル（配布しないモデル）の場所はローカルマニフェストに書きます（[../machine_io.ja.md](../machine_io.ja.md) §11）。
- `assets/models/` の CAD モデルは COARIA のオリジナルで、Apache-2.0 で公開します（[NOTICE](../../NOTICE)、`assets/README.ja.md`）。
- ライセンスは Apache-2.0 です（[LICENSE](../../LICENSE)）。新しい機械のファイルも Apache-2.0 になります。Apache-2.0 で再配布できないメッシュや CAD は入れません。SPDX ヘッダーの付け方は [CONTRIBUTING.ja.md](../../CONTRIBUTING.ja.md) にあります。
