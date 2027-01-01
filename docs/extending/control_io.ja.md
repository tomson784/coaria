# 自分の機械の制御の入出力を書く

[English](control_io.md) | 日本語

対象: 自分の機械と同じ制御の信号をシミュレーターに受けさせ、同じ種類のフィードバックを返させたい開発者。Gazebo でオリジナルのロボット用にプラグインを書くのに近い作業です。

このページは、COARIA にすでにあるものをまとめたものです。以下のスキーマ、チャンネル名、範囲、サンプルの値は、シミュレーション用の暫定の値です。

## 目次

<!-- toc:start -->
- [1. 考え方](#1-考え方)
- [2. 2 つの入口と選び方](#2-2-つの入口と選び方)
- [3. 関節の指令の変換を書く手順](#3-関節の指令の変換を書く手順)
  - [3.1 シミュレーターが受けるもの](#31-シミュレーターが受けるもの)
  - [3.2 インターフェース](#32-インターフェース)
  - [3.3 サンプルを写して書き換える](#33-サンプルを写して書き換える)
  - [3.4 ブリッジが変換を見つける方法](#34-ブリッジが変換を見つける方法)
  - [3.5 ROS なしで試す](#35-ros-なしで試す)
  - [3.6 SIM ブリッジで動かす](#36-sim-ブリッジで動かす)
  - [3.7 単体テストを書く](#37-単体テストを書く)
- [4. 守る約束](#4-守る約束)
- [5. 次に読むもの](#5-次に読むもの)
<!-- toc:end -->

---

## 1. 考え方

自分のスタック（計画、制御器、遠隔操作、自作のドライバ）は、自分の形で指令を出します。レバー量、ジョイスティックの軸の値、車速と関節の角速度など、形は機械ごとに違います。COARIA は、どの機械にも合わせようとする汎用の制御の枠組み（ros2_control や MoveIt のようなもの）は用意しません。そのかわりに、自分の機械用の小さな **入出力の層** を書きます。

```
自分のスタック ──（自分の信号）──▶ 自分の入出力の層 ──（COARIA の契約）──▶ シミュレーター
              ◀──（フィードバック、センサー）──      ◀──────────────────
```

- 入出力の層は、自分のスタックとシミュレーターを挿げ替える場所です。スタックはこの層とだけ話すので、シミュレーター側のことを知っているのはこの層だけになります。
- COARIA が固定して持つのは 2 つです。契約（`MachineSchema`、`MachineCommand`、`MachineFeedback`、時刻・epoch・sequence・有効期限。[../interface_contract.ja.md](../interface_contract.ja.md)）と、シミュレーターそのものです。
- COARIA には、こうした層のサンプルが入っています。写して書き換える出発点であり、参照実装ではありません（[README.ja.md](README.ja.md)「デモとサンプルの位置づけ」）。

---

## 2. 2 つの入口と選び方

| 入口 | 書くもの | 動く場所 | いま使える機械 | サンプル | 詳しく |
|---|---|---|---|---|---|
| 関節の指令の変換（`--joint-converter`） | Python のクラス。自分の信号のスキーマと、駆動する関節ごと（車輪・履帯を含む）の角速度へ変える `convert` | SIM ブリッジのプロセスの中、Genesis の手前 | cad_wl、cad_backhoe、cad_backhoe20、cad_dozer、cad_truck、機械パッケージ | `src/coaria/joint_io/samples/wheel_loader_drive.py`、`src/coaria/joint_io/samples/skid_steer_drive.py`、`examples/machine_package/sample_excavator/control/sample_converter.py` | [../ros2.ja.md](../ros2.ja.md) §16.3〜16.6 |
| machine_io のプロファイル（RAW のスキーマ、センサーのセット、`RawCommandSink`） | YAML のファイル。較正の曲線とアクチュエータの応答を持つ RAW の指令のスキーマと、センサーのセット | プロファイル: SIM ブリッジの中（`--machine-io-profile`）。センサーのセット: 関節の指令の変換と一緒にも使える（1 台用のブリッジでは cad_backhoe、cad_backhoe20、cad_dozer、cad_truck と、ホイールローダー以外の機械パッケージ。複数台用のブリッジではどの機械でも） | プロファイル: cad_wl、汎用のホイールローダーの例。センサーのセット: cad_wl、cad_backhoe、cad_backhoe20、cad_dozer、cad_truck、機械パッケージ（`[control] suites`） | `configs/machine_io/profiles/`、`configs/machine_io/suites/` | [../machine_io.ja.md](../machine_io.ja.md) §4、§5、§9、§10 |

選び方:

- **自分の信号が、機械への最終的な指令**（組み込みのシステムが受ける値: レバーのカウント、走行と関節の角速度、CAN の値）で、関節を直接動かしたい: **関節の指令の変換** を書きます。「自分のロボット用のプラグインを書く」にいちばん近い形で、§3 で手順を説明します。
- **COARIA の駆動モデルを使い、その手前に自分の信号の形を置きたい**（レバーのストローク・ジョイスティックの軸・ペダルの % を較正の曲線で変換、tick ごとのアクチュエータの遅れと応答、CAN の符号化）うえ、センサーのセットも固定したい: **machine_io のプロファイル** を書きます（[../machine_io.ja.md](../machine_io.ja.md) §9）。プロファイルと関節の指令の変換は同時には使えません。1 台用のブリッジの cad_backhoe、cad_backhoe20、cad_dozer、cad_truck と、ホイールローダー以外の機械パッケージでは、関節の指令の変換にセンサーのセットだけを足せます（`--sensor-suite cad_backhoe_basic/0.1`、[../machine_io.ja.md](../machine_io.ja.md) §4.8）。
- **関節の動きに遅れを付けたい**（むだ時間、一次遅れ）: 変換は要りません。`actuators` を設定します（[../manual.ja.md](../manual.ja.md) 4.6節）。変換の後の、関節の指令に効きます。
- SIM ブリッジのトピックの名前を変えたいだけなら、SIM ブリッジの `--topic-map` で変えられます（表は `configs/machine_io/remaps/`、[../machine_io.ja.md](../machine_io.ja.md) §7.3）。
- プロファイルの逆向き、つまり機械へ向かう RAW の指令の接続口は `RawCommandSink` です（`coaria.core.machine_io`。`schema` と `write(cmd)`）。COARIA は Protocol だけを決めていて、実装は開発者が書きます（[../machine_io.ja.md](../machine_io.ja.md) §10）。

拡張: 外部トピックのブリッジ（ext_topics）は、1 つの外部のトピックの組（cad_backhoe の運動学的な型、cad_wl の Genesis）のための任意の拡張。自分の機械には要らない（[../ext_topics_bridge.ja.md](../ext_topics_bridge.ja.md)）。

---

## 3. 関節の指令の変換を書く手順

### 3.1 シミュレーターが受けるもの

`--joint-converter` を付けると、バックエンドは制御モード `joint` で動きます。駆動する関節ごと（車輪・履帯を含む）に 1 つの角速度（rad/s）を、スキーマ `<model>_joints/0.1`（暫定）で受けます。並びは、作業機の関節が先、車輪または履帯が後です。

| モデル | 作業機の関節 | 駆動 |
|---|---|---|
| cad_wl | アーティキュレーション、ブーム、バケット（URDF の名前） | 車輪 4 つ |
| cad_backhoe、cad_backhoe20 | `swing_joint`、`boom_joint`、`arm_joint`、`bucket_joint` | `track_left`、`track_right` |
| cad_dozer | `blade_lift_joint`、`blade_tilt_joint` | `track_left`、`track_right` |
| cad_truck | `bed_joint`（負で荷台が上がる） | `wheel_0_left` … `wheel_2_right`（車輪 6 つ） |
| 機械パッケージ（油圧ショベル、ブルドーザー） | `[joints]` の関節（その順） | `track_left`、`track_right` |
| 機械パッケージ（ダンプトラック） | `[joints]` の荷台の関節 | `wheel_<k>_<left\|right>`（`[bed]` の車軸ごと） |
| 機械パッケージ（ホイールローダー） | `[joints]` の屈折、ブーム、バケット（URDF の名前） | `[joints]` の `wheels` の車輪 4 つ |
| 機械パッケージ（`custom`） | `[joints]` の関節（その順） | `[locomotion]` の `type` で決まる: `tracks` は `track_left`、`track_right`。`wheels` は `drive_left`、`drive_right`。`articulated` は `drive`。`none` は駆動なし |

- どの入力も範囲は ±上限 の対称です。範囲外の値は丸めずに拒否されます。
- 中立と fallback はすべて 0 です。期限が切れると、駆動は止まり、作業機の関節はその場で保持されます（シミュレーションの約束）。
- 種類 `custom` の機械パッケージ（[tutorial_own_machine.ja.md](tutorial_own_machine.ja.md) §12）は、関節のスキーマ `<name>_joints/0.2` を使います。駆動する関節ごとに駆動方式（`position` は rad か m、`velocity` は rad/s か m/s、`torque` は `N m` か `N`）があり、`MachineInfo.joint_modes` と `MachineInfo.mode_of(joint)` で分かります。期限が切れると、position と torque の関節は、トルクの上限の中でその場に保持されます。組み込みの機械は `/0.1`（すべて velocity）のままです。
- フィードバック（`outputs`）は `<joint>_position`（rad、直動の関節は m。作業機の関節）と `<joint>_velocity`（rad/s、直動の関節は m/s。駆動するすべての関節）です。エンコーダの値で、Ground Truth は含みません。
- 履帯の駆動の値は、シミュレーションの履帯のローラーの角速度です（暫定。スプロケットの回転速度ではありません）。

### 3.2 インターフェース

Protocol は `coaria.joint_io.JointCommandConverter` です（`src/coaria/joint_io/converter.py`）。

| メンバー | 意味 |
|---|---|
| コンストラクタ `Factory(info)` | `MachineInfo` を渡して 1 回呼ばれます。`info` を受けて変換を返す呼び出し可能なものなら何でもよく、ふつうはクラスです |
| `schema: MachineSchema` | 自分の信号。ROS 2 の `command` トピックが運ぶもの。その id（`<machine>/<version>`）が、指令とフィードバックの `schema_id` になります |
| `joint_schema: MachineSchema` | `info.joint_schema` を入れます |
| `convert(values) -> tuple[float, ...]` | `schema` の入力の順から、`joint_schema` の入力の順へ |

`MachineInfo`（frozen の dataclass）が持つもの:

| 項目 | 意味 |
|---|---|
| `model` | 例: `cad_backhoe` |
| `joint_schema` | `<model>_joints/0.1`（種類 `custom` では `/0.2`）のスキーマ（名前、上限は `ChannelSpec.hi`） |
| `work_joints` | 作業機の関節の名前（`joint_schema` の順） |
| `joint_modes` | 作業機の関節ごとの駆動方式（種類 `custom`）。空なら、すべて `velocity` |
| `wheel_joints` | 車輪または履帯の関節の名前（`joint_schema` の順） |
| `wheel_radius` | m。cad_backhoe、cad_backhoe20、cad_dozer では履帯のローラーの半径、cad_truck、cad_wl では車輪の半径 |
| `wheel_sides` | 駆動の関節ごとの `"left"` / `"right"`（cad_backhoe、cad_backhoe20、cad_dozer、cad_truck で入る。cad_wl では空） |
| `track` | 左右の接地線の間隔 m（cad_backhoe、cad_backhoe20、cad_dozer、cad_truck で入る。cad_wl では 0） |

`schema` で決めるもの（`coaria.core.machine.MachineSchema` と、入力の `ChannelSpec`）:

- チャンネルの名前、単位、範囲。単位は閉じた語彙 `UNITS`（`1`、`permille`、`percent`、`V`、`mA`、`rad`、`rad/s`、`m/s`、`1/m`、`deg`、`mm`、`m`、`bool`、`enum`、`rpm`、`bar`、`N m`、`N`）から選びます。それ以外はスキーマを作るときに拒否されます。
- チャンネルごとの `neutral`（離した状態、操作なし。既定は 0）と、必要なら `fallback` の上書き（期限切れのときに使う値）。上書きしても、fallback の入力は変換すると関節のスキーマの fallback（組み込みの機械ではすべて 0）になる必要があります（§4）。
- 符号: 各チャンネルの正の向きを `doc` に書き、関節の向きと合わせます（例: 「上げが正」）。
- `outputs` は `info.joint_schema.outputs` にします（フィードバックはそのまま通します）。
- 開発者の信号には、サンプルと同じく `role=SchemaRole.RAW` を使います。

COARIA が確かめること:

- 読み込むとき（`check_converter`）: `schema`、`joint_schema`、`convert` があること。`joint_schema` が機械のものと同じこと。`schema.outputs` が `joint_schema.outputs` と同じこと。中立と fallback の入力を変換すると関節の上限の中に入ること。fallback の入力を変換すると関節のスキーマの fallback になること。どれかが外れると、ブリッジは起動時にエラーで止まります。
- 指令ごと（`ConvertingBackend.send_command`）: `schema_id` が合うこと、入力が自分の範囲の中にあること（外れれば拒否）、変換した値が関節の上限の中にあること（外れればその指令を拒否。上限を超えうる変換は、出力を自分で制限してください）。時刻の領域、epoch、期限、sequence は、変換の後ろのバックエンドが確かめます。
- `convert` は受け付けた指令ごとに 1 回動きます。tick ごとの動き（フィルター、ランプ、むだ時間）はここには入れません。`actuators` を使ってください（[../manual.ja.md](../manual.ja.md) 4.6節）。machine_io のプロファイルを使うときは、そのアクチュエータのモデルの役目です。
- 期限が切れると、バックエンドは関節の fallback（組み込みの機械ではすべて 0）を使い、フィードバックの `applied_inputs` には自分のスキーマの fallback が入ります。

### 3.3 サンプルを写して書き換える

駆動の形が合うサンプルから始めます。

- `src/coaria/joint_io/samples/wheel_loader_drive.py`（`WheelLoaderDriveSample`、スキーマ `sample_wl_drive/0.1`）: 車速と 3 つの関節の角速度 → すべての車輪に同じ回転。
- `src/coaria/joint_io/samples/skid_steer_drive.py`（`SkidSteerDriveSample`、スキーマ `sample_skid_drive/0.1`）: 車速、ヨーレート、作業機の関節の角速度 → 左右の駆動の回転。

下は、同じ書き方の汎用の例です（作業機の関節ごと、駆動の左右ごとのレバーのパーセント）。左右の駆動を持つ機械（cad_backhoe、cad_backhoe20、cad_dozer、cad_truck）に合います。`my_package` は仮の名前です。

```python
# my_package/lever_converter.py
"""Example converter: lever percent per work joint and per drive side -> joint rates."""
from __future__ import annotations

from coaria.core.machine import ChannelSpec, MachineSchema, SchemaRole
from coaria.joint_io import MachineInfo


def _lever(name: str, doc: str) -> ChannelSpec:
    return ChannelSpec(name, "percent", -100.0, 100.0, doc=doc)  # neutral 0


class LeverConverter:
    def __init__(self, info: MachineInfo) -> None:
        if not {"left", "right"} <= set(info.wheel_sides):
            raise ValueError("needs left / right drives (MachineInfo.wheel_sides)")
        self.joint_schema = js = info.joint_schema
        self.limit = {c.name: c.hi for c in js.inputs}  # rad/s (limits are +-hi)
        self.work, self.drives, self.sides = info.work_joints, info.wheel_joints, info.wheel_sides
        self.schema = MachineSchema(
            machine="my_lever", version="0.1",
            inputs=tuple(_lever(f"{j}_lever", "the joint's sign") for j in self.work)
            + (_lever("left_lever", "forward positive"),
               _lever("right_lever", "forward positive")),
            outputs=js.outputs,  # joint / drive encoder feedback, passed through
            role=SchemaRole.RAW)

    def convert(self, values: tuple[float, ...]) -> tuple[float, ...]:
        n = len(self.work)
        work = tuple(v / 100.0 * self.limit[j] for v, j in zip(values[:n], self.work))
        side = {"left": values[n], "right": values[n + 1]}
        drive = tuple(side[s] / 100.0 * self.limit[d] for s, d in zip(self.sides, self.drives))
        return work + drive  # joint_schema order: work joints, then drives
```

レバーから角速度への比例の対応は例にすぎません。自分の信号の曲線、不感帯、上限に置き換えてください。

### 3.4 ブリッジが変換を見つける方法

`--joint-converter`（または `BridgeConfig.joint_converter`）には、次のどれかを渡します。

- `coaria.joint_io.CONVERTERS` の組み込みの名前: `identity`（トピックが `<model>_joints/0.1` そのものを運ぶ）、`sample_wl_drive`、`sample_skid_drive`。
- `path/to/file.py:Factory`: ブリッジがファイルを直接読みます（`PYTHONPATH` は要らない）。
- `package`: 機械パッケージの `[control]` に書いた変換（[tutorial_own_machine.ja.md](tutorial_own_machine.ja.md) §14。書いていなければ `identity`）。
- `package.module:Factory`: ブリッジが `importlib` で `package.module` を import し、`Factory(info)` を呼びます（`load_converter`）。ブリッジのプロセスから import できる必要があるので、そのディレクトリを `PYTHONPATH` に入れます。Docker のシェル（`scripts/ros2_docker.sh shell-genesis`）では、リポジトリは `/workspace` にマウントされ、`PYTHONPATH` は `/workspace/src` です。

編集する登録ファイルはありません。`MachineInfo` は、動かすバックエンドから作られます（cad_backhoe、cad_backhoe20、cad_dozer、cad_truck と機械パッケージでは `SiteJointBackend` の `machine_info()`、cad_wl では `wheel_loader_info`）。

### 3.5 ROS なしで試す

直接経路では、制御モード `joint` のバックエンドを `ConvertingBackend` で包みます。運動学的な型の cad_backhoe は Genesis のシーンを作らないので、`assets/models` があれば、GPU も ROS もないホストで動きます。要る extra は `test`（Genesis も torch も使わない）か `sim` です。

```python
from coaria.backends.genesis_site import SiteSimulator
from coaria.backends.site_joint import SiteJointBackend
from coaria.backends.site_scenarios import build_scenario
from coaria.joint_io import ConvertingBackend, load_converter

cfg, _ = build_scenario("cad_backhoe", motion="kinematic", grain_pool=0)
inner = SiteJointBackend(SiteSimulator(cfg))
be = ConvertingBackend(inner, load_converter("my_package.lever_converter:LeverConverter",
                                             inner.machine_info()))
obs = be.reset()
st = obs.stamp
cmd = be.schema.command(st, st.ns + 200_000_000, 0, boom_joint_lever=50.0,
                        left_lever=30.0, right_lever=30.0)  # 0.2 s expiry
be.send_command(cmd)
obs = be.step(10)
print(obs.machine.command_state, obs.machine.applied_inputs)  # ACTIVE, your values
obs = be.step(20)  # past the expiry: the fallback (all 0) is applied
print(obs.machine.command_state, obs.machine.applied_inputs)  # EXPIRED, all 0
```

`MachineSchema.command(stamp, valid_until_ns, sequence, **named)` は、名前付きの入力から指令を作ります。名前を渡さなかったチャンネルは中立の値になります。

### 3.6 SIM ブリッジで動かす

`scripts/ros2_docker.sh shell-genesis` の中で（自分のディレクトリを `PYTHONPATH` に足して）:

```bash
# 同じ機械の、同梱のサンプル
python3 -m coaria.adapters.ros2.bridge --backend genesis --model cad_backhoe --machine backhoe \
  --mode ros2_lockstep --joint-converter sample_skid_drive
# 自分の変換
python3 -m coaria.adapters.ros2.bridge --backend genesis --model cad_backhoe --machine backhoe \
  --mode ros2_lockstep --joint-converter my_package.lever_converter:LeverConverter
# 機械のセンサーのセット付き（cad_backhoe、cad_backhoe20、cad_dozer、cad_truck）
python3 -m coaria.adapters.ros2.bridge --backend genesis --model cad_backhoe --machine backhoe \
  --mode ros2_lockstep --joint-converter my_package.lever_converter:LeverConverter --sensor-suite cad_backhoe_basic/0.1
```

- トピックは `/<machine>` の下です（ここでは `/backhoe`）。`command`（`coaria_msgs/MachineCommand`、`schema_id` = 自分のスキーマの id。例: `my_lever/0.1`）、`feedback`（`coaria_msgs/MachineFeedback`: 関節と駆動のエンコーダの値。`applied_inputs` は自分の単位）、`joint_states`（[../ros2.ja.md](../ros2.ja.md) §16.2）。
- 自分のノードは、最新の `feedback` から `stamp_ns`、`clock_domain`、`epoch` を取り、`valid_until_ns` を決め（例: `stamp_ns` + 100 ms）、指令ごとに `sequence` を増やし、`names` と `values` を入れます（`names` が空なら、`values` はスキーマの順ですべて）。`coaria.adapters.ros2.mapping.command_to_msg` で `MachineCommand` をメッセージに変えられます。
- cad_backhoe、cad_backhoe20、cad_dozer、cad_truck は、既定では動力学的な型です。`--motion kinematic` で運動学的な型を選べます。ホイールローダーは `dynamic` だけです。ホイールローダーでは、`--model cad_wl` に `sample_wl_drive` か自分の変換を使います。
- `--joint-converter` には `--backend genesis` が要り、`--machine-io-profile` とは一緒に使えません。`--frontend cpp`（実験的）では、cad_backhoe、cad_backhoe20、cad_dozer、cad_truck と、ホイールローダー以外の機械パッケージで受け付けます（[../ros2.ja.md](../ros2.ja.md) §16.1）。

### 3.7 単体テストを書く

変換のテストには、シミュレーターも ROS も要りません。既存のテストが手本になります。

- `tests/test_joint_command.py`: `coaria.core.machine.joint_rate_schema` で作った小さな `MachineInfo`、`check_converter`、`module:Factory` での読み込み、fallback が誤った変換が拒否されること、偽のバックエンドの上の `ConvertingBackend`。
- `tests/test_site_joint_command.py::test_sample_skid_drive_inverts_the_skid_travel`: cad_backhoe、cad_backhoe20、cad_dozer、cad_truck それぞれの実際の関節のスキーマでの、左右駆動のサンプル。

上の例のテスト:

```python
import pytest

from coaria.backends.site_joint import drive_layout, site_joint_schema
from coaria.joint_io import MachineInfo, load_converter
from my_package.lever_converter import LeverConverter  # your package


def backhoe_info() -> MachineInfo:
    js, lay = site_joint_schema("cad_backhoe"), drive_layout("cad_backhoe")
    work = tuple(c.name for c in js.inputs if c.name not in lay.names)
    return MachineInfo("cad_backhoe", js, work, lay.names, lay.radius,
                       wheel_sides=lay.sides, track=lay.track)


def test_lever_converter():
    info = backhoe_info()
    conv = load_converter("my_package.lever_converter:LeverConverter", info)  # runs the checks
    assert isinstance(conv, LeverConverter) and conv.schema.id == "my_lever/0.1"
    full = conv.convert((100.0,) * len(conv.schema.inputs))
    info.joint_schema.check_inputs(full)  # full lever stays inside the joint limits
    assert conv.convert(conv.schema.fallback_inputs()) == (0.0,) * len(full)
    with pytest.raises(ValueError):  # out of range: rejected, not clamped
        conv.schema.check_inputs((101.0,) + (0.0,) * (len(conv.schema.inputs) - 1))
```

実行は `PYTHONPATH=src:<自分のディレクトリ> python -m pytest -q <自分のテスト>` です（pytest は `dev` の extra で入ります）。

---

## 4. 守る約束

[../interface_contract.ja.md](../interface_contract.ja.md) の約束を、入出力の層に当てはめたものです。

- **単位**: SI と、閉じた単位の語彙（§3.2）。各チャンネルの単位を `ChannelSpec` に書きます。関節の側は rad/s です。
- **符号**: 各チャンネルの正の向きを書き、関節の符号へはっきり変換します。関節の向きは URDF に従います（例: cad_truck の荷台は負の角速度で上がる）。外部のスタックの符号と零点は対応表に書き、コードの奥に隠しません。
- **範囲**: 変換の前でも後でも、範囲外の値は丸めずに拒否されます。最大の入力を変換しても関節の上限の中に入るよう、範囲を決めます。
- **周期**: 物理は 100 Hz（10 ms の tick）。変換は指令ごとに 1 回で、指令の周期は開発者が決めます（[../ros2_measurements.ja.md](../ros2_measurements.ja.md) §16.7 の遅れの計測は 50 Hz と 100 Hz で送っています）。tick ごとの動きは `actuators` に入れます（[../manual.ja.md](../manual.ja.md) 4.6節）。
- **時刻・epoch・sequence・期限**: どの指令も、`stamp`（応える feedback の時刻。シミュレーターの時刻の領域）、`epoch`（リセットのたびに変わる。古い epoch は拒否）、必ず増える `sequence`、終わりを含まない期限 `valid_until_ns` を持ちます。期限が切れると、シミュレーターは fallback を使います。自分のノードのホスト側のタイマーは、単調な時計を使います。
- **fallback**: 自分のスキーマの fallback は、変換すると関節のスキーマの fallback（組み込みの機械ではすべて 0。駆動は停止、関節は保持）になるようにします。読み込むときに確かめます。
- **センサーの時刻**: センサーのメッセージは取得時刻を持ちます。
- **上位の制御や制御器の入力に Ground Truth を入れない**: フィードバック、`joint_states`、センサーのトピックを使います。Ground Truth は評価のためだけにあり、二重の opt-in（`--publish-eval-gt` と `COARIA_EVAL_GT=1`、machine_io のプロファイルのときだけ）の後ろにあります。アルゴリズムのノードはそれを購読しません。
- **版**: 自分のスキーマのチャンネル、範囲、意味を変えたら、`version` を上げて `schema_id` を変えます。

---

## 5. 次に読むもの

- [../ros2.ja.md](../ros2.ja.md) §16（関節レベルの指令、トピック）と [../ros2_sensors.ja.md](../ros2_sensors.ja.md) §17（関節レベルの指令を受ける機械のカメラ、LiDAR、センサー）
- [../ros2.ja.md](../ros2.ja.md) §19（標準のメッセージ `Twist`・`JointState` を、サンプルの変換の指令に変える中継ノード。ブリッジの前に置くノードの小さな例）
- [../machine_io.ja.md](../machine_io.ja.md)（プロファイル、センサーのセット、`RawCommandSink`、§9 の自分の機械のプロファイルの足し方）
- [../ext_topics_bridge.ja.md](../ext_topics_bridge.ja.md)（拡張: 外部トピックのブリッジと、その対応の定数）
- [../interface_contract.ja.md](../interface_contract.ja.md)（契約: 時刻、期限、スキーマ、センサー）
- [policies_and_backends.ja.md](policies_and_backends.ja.md)（入出力の層ではなく、上位の制御やバックエンドとして足す場合）
- [tutorial_own_machine.ja.md](tutorial_own_machine.ja.md)（機械パッケージとしての自分の機械と、その変換）と [own_machine_models.ja.md](own_machine_models.ja.md)（ソースツリーの中のモデル）
- [../ros2.ja.md §16](../ros2.ja.md#16-関節レベルの指令と受けた信号からの変換)（関節レベルの指令）と [../machine_io.ja.md](../machine_io.ja.md)（機械の入出力）
