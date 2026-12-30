# 油圧・アクチュエータのモデルを書く

[English](actuator_models.md) | 日本語

対象: 関節の動き方を、自分の機械に合わせたい開発者。たとえば、複数の関節が 1 つのポンプを分け合い、同時に動かすと遅くなる動きです。

COARIA にあるのは、関節ごとの遅れだけです。油圧やモーターをどうモデルにするかは、開発者が決めます。Python のクラスを 1 つ書き、設定ファイルに名前を書けば使えます。COARIA のソースは変えません。

## 目次

<!-- toc:start -->
- [1. やり方を選ぶ](#1-やり方を選ぶ)
- [2. クラスが受け取るものと返すもの](#2-クラスが受け取るものと返すもの)
- [3. 手順](#3-手順)
  - [3.1 サンプルを写す](#31-サンプルを写す)
  - [3.2 設定を書く](#32-設定を書く)
  - [3.3 動かす](#33-動かす)
- [4. 守る約束](#4-守る約束)
- [5. 確かめる](#5-確かめる)
<!-- toc:end -->

---

## 1. やり方を選ぶ

| やりたいこと | やり方 |
|---|---|
| 関節ごとに、むだ時間、一次遅れ、変化の速さの上限を付ける | コードは要らない。設定 `actuators`（[../manual.ja.md](../manual.ja.md) 4.6節） |
| 関節どうしが影響し合う動きや、別の応答にする | **自作のクラス。このページ** |
| 自分の信号（レバー、CAN の値）を指令にする | 関節の指令の変換（[control_io.ja.md](control_io.ja.md) 3章）。このページのクラスと一緒に使える。クラスは変換の後に効く |
| `cad_wl` のレバー指令の先にある、エンジン、ポンプ、駆動の値を変える | `WheelLoaderDriveParams`（[machines.ja.md](machines.ja.md) 6.2節）。Python で `GenesisWLConfig(control_mode="machine", drive_params=...)` と書く。この指令では `actuators` は使えない |

---

## 2. クラスが受け取るものと返すもの

[`joint_response.py`](../../src/coaria/core/joint_response.py) の `JointResponse` を継いで書きます。指令と関節の間に入り、どちらの運動モデルでも働きます。

| メソッド | 呼ばれるとき | すること |
|---|---|---|
| `__init__(channels, tick_ns, config)` | 最初の指令のとき | 値を読む。`config.params` は、設定の `[params]` の表。値が正しくなければ `ValueError` を出す |
| `reset(position)` | エピソードの始め | 止まった状態から始める |
| `step(command, position, velocity, hold)` | 物理の tick ごと（既定は 0.01 秒） | その tick で効く指令を返す |

- `channels` は、作業の関節が先で、走行が後です。`step` が受け取る値と返す値も、同じ順に並べます。
- 各チャンネルには、`name`（関節）、`group`（役割。例: `boom`。車輪、履帯、走行の速度は `TRAVEL`）、`mode`（`position`、`velocity`、`torque`）、`scale`（ふだんの最高速度）があります。
- 有効な指令がないとき、`hold` が真になります。このとき、`command` の速度は 0 です。
- 土の力、関節にかかる負荷、圧力は渡されません。負荷で変わるポンプは、このインターフェースでは書けません。

---

## 3. 手順

### 3.1 サンプルを写す

[`shared_flow.py`](../../examples/actuator_model/shared_flow.py) は、作業の関節が 1 つの流量を分け合うサンプルです。値は [`shared_flow.toml`](../../examples/actuator_model/shared_flow.toml) にあります。どの値も、例として作ったものです。書き方を示すためのもので、実在の機械のモデルではありません。

```bash
cp -r examples/actuator_model ~/my_actuators
```

`PerJointResponse` を継いでいるので、関節ごとのむだ時間、一次遅れ、変化の速さの上限も、そのまま使えます。新しいのは、最後の部分だけです。

```python
def step(self, command, position, velocity, hold):
    out = super().step(command, position, velocity, hold)       # 関節ごとの応答
    need = sum(k * abs(u) for k, u in zip(self.per_speed, out, strict=True) if k)
    if need <= self.flow:                                       # 全部に足りる
        return out
    share = self.flow / need                                    # 同じ割合で減らす
    return [u * share if k else u for k, u in zip(self.per_speed, out, strict=True)]
```

### 3.2 設定を書く

```toml
model = "shared_flow.py:SharedFlow"   # このファイルからの相対パス

[channels]                            # 関節ごとの応答
default = { deadtime_s = 0.1, tau_s = 0.1 }

[params]                              # 自分のクラスに渡す値
flow = 1.5
use = { boom = 1.0, arm = 0.8, bucket = 0.6, swing = 0.5 }
```

### 3.3 動かす

```bash
PYTHONPATH=src python scripts/run_site.py --machine cad_backhoe --material soil --grains 0 \
    --actuators ~/my_actuators/shared_flow.toml
```

`report.json` に、使ったモデルと値（`actuators`）、作業の各段階の時刻（`phases`）が残ります。サンプルの値では、付属の動作に 44.8 秒かかりました。同じ遅れで流量を分け合わないとき（`--actuators 0.1,0.1`）は 42.55 秒、どちらもないときは 42.2 秒です（1 回ずつ、2026-12-31）。

設定は、次の場所にも書けます。

| 場所 | 書き方 |
|---|---|
| すべての実行スクリプトと、2 つの ROS ブリッジ | `--actuators ファイル` |
| 場面のファイルの中の 1 台 | その機械の `actuators`（[../manual.ja.md](../manual.ja.md) 4章） |
| 自分の機械でいつも使う | 機械パッケージの `[actuators]`（[machine_package_format.ja.md](machine_package_format.ja.md) 11章） |
| Python | シミュレータの設定に `actuators=ActuatorConfig("file.py:Class", params={...})` |

---

## 4. 守る約束

- チャンネルごとに、有限の数を 1 つ返します。`None` を返せるのは `position` と `torque` のチャンネルだけです。そのとき、機械はその関節を保持します。
- 速度の指令が 0 になったら、返す値もちょうど 0 にします。0 に近づくだけではいけません。
- `hold` の後、止まるまでに応答の時間がかかるのはかまいませんが、必ず止まるようにします。
- `position` のチャンネルが受け取るのは、速度ではなく、目標の位置です。
- ROS ブリッジや、Genesis のないテストでも使うなら、import は標準ライブラリと `coaria.core` だけにします。
- 値の横に、どこから取ったか（計測、文献、仮定）を書きます。

これはシミュレータの中の機械のモデルです。安全機能ではありません。

---

## 5. 確かめる

まず、シミュレータなしでクラスを試します。サンプルのテストは [`test_actuator_example.py`](../../tests/test_actuator_example.py) にあります。

```python
from coaria.core.actuator_table import actuators_from_argument
from coaria.core.joint_response import CommandResponse, velocity_channel

config = actuators_from_argument("examples/actuator_model/shared_flow.toml")
joints = [velocity_channel("boom_joint", "boom", 0.5), velocity_channel("arm_joint", "arm", 0.5)]
response = CommandResponse(config, "my_machine", {"joint": joints})
for _ in range(300):  # 3 秒
    speed = response.step("joint", {"boom_joint": 0.5, "arm_joint": 0.5}, {}, {}, 0.01)
print(speed)  # どちらも 0.5 × 1.5 / 1.8
```

1. 1 つの関節だけなら、最高速度まで上がる。
2. 一緒に動かした関節が、思ったとおりに変わる。
3. 指令を 0 にすると、どの速度もちょうど 0 になる。
4. 次に機械を動かし、モデルありとなしの `phases` を比べる。
5. 値を決めるときは、自分の機械とシミュレータに同じ指令を与え、関節の角度の時間変化を比べる。
