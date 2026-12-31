# 上位の制御とバックエンドを足す

[English](policies_and_backends.md) | 日本語

対象: スクリプトや学習済みモデルの上位の制御を作る人、別のシミュレーターや記録の再生をバックエンドとしてつなぐ人。

上位の制御（観測から次の指令を決める部分。コードでは `Policy`、`act(observation) -> Action`）とバックエンドは、契約（`coaria.core.contracts`、`coaria.core.machine`）だけでつながります。どちらも、もう一方を知らずに交換できるようにします。

## 目次

<!-- toc:start -->
- [1. 2つの層の指令](#1-2つの層の指令)
- [2. 上位の制御を足す](#2-上位の制御を足す)
  - [2.1 形](#21-形)
  - [2.2 入力は Observation だけ](#22-入力は-observation-だけ)
  - [2.3 出力の決まり](#23-出力の決まり)
  - [2.4 機械レベルの指令を出す上位の制御](#24-機械レベルの指令を出す上位の制御)
  - [2.5 学習済みモデル](#25-学習済みモデル)
  - [2.6 上位の制御のテスト](#26-上位の制御のテスト)
- [3. バックエンドを足す](#3-バックエンドを足す)
  - [3.1 形（`core/interfaces.py`）](#31-形coreinterfacespy)
  - [3.2 守ること](#32-守ること)
  - [3.3 機械レベルの指令を受けるバックエンド](#33-機械レベルの指令を受けるバックエンド)
  - [3.4 Genesis を使うとき](#34-genesis-を使うとき)
- [4. 契約テスト](#4-契約テスト)
<!-- toc:end -->

---

## 1. 2つの層の指令

| 層 | 型 | 中身 | 受けるバックエンド |
|---|---|---|---|
| 上位の目標値 | `Action` | 目標車速、目標屈折角、ブーム・バケットの目標角速度（4値） | `MockBackend`、Genesis のホイールローダー |
| 機械レベル | `MachineCommand` | ペダル・レバー・スイッチ（正規化、スキーマつき） | `MockMachineBackend`、Genesis のホイールローダー（`control_mode="machine"`） |
| 機械レベル（関節の指令） | `MachineCommand`（スキーマ `<model>_joints/0.1`。種類 `custom` の機械パッケージは `/0.2`） | 駆動する関節ごとの値（車輪・履帯を含む。[control_io.ja.md §3.1](control_io.ja.md#31-シミュレーターが受けるもの)） | Genesis のホイールローダー（`control_mode="joint"`）、`SiteJointBackend`（cad_backhoe・cad_backhoe20・cad_dozer・cad_truck と機械パッケージ） |

- 時刻・期限・sequence の規則は、どちらも同じです（`docs/interface_contract.ja.md`）。
  - `Stamp(ns, domain, epoch)`。`ns` は整数のナノ秒。
  - 指令の `stamp` は、もとにした観測の時刻。
  - 有効なのは `stamp.ns <= now.ns < valid_until_ns`、domain と epoch が一致するときだけ。
  - `sequence` は単調に増える。
- cad_backhoe・cad_backhoe20・cad_dozer・cad_truck と機械パッケージは、関節レベルの指令を `SiteJointBackend`（`backends/site_joint.py`）で受けます。`run_site.py` の上位の制御が使う `SiteDriveCommand`（`robots/site_commands.py`）は仮のもので、上のどれでもありません（machines.ja.md 3.1節）。

2つの層の指令が、どこからどこへ流れるかの模式図です。

![上位の目標値と機械レベルの指令の流れ](../images/extending/two_layer_commands.png)

*模式図。上位の目標値（`Action`）は、そのまま Backend に渡すか、`TargetTracker` で機械レベルの指令（`MachineCommand`）に変えます。灰色の破線の実機の ECU（電子制御ユニット）は、同じ指令を受けられるように形をそろえているだけで、連携先の側にあり、COARIA には含みません。上位の制御と追従制御に戻るのは、実機でも測れる量だけです（真値は入れません）。作り方: `scripts/docs_figures/extending.py`（`fig_two_layers`）。*

---

## 2. 上位の制御を足す

### 2.1 形

`coaria.core.interfaces.Policy` を満たすクラスを作ります。

```python
from coaria.core.contracts import Action, Observation


class CreepForward:
    """Example: drive slowly forward until 4 m have been travelled (dead reckoning)."""

    def __init__(self, period_ns: int) -> None:
        self.period_ns = period_ns
        self.reset()

    def reset(self) -> None:
        self.seq, self.dist, self.last_ns = 0, 0.0, None

    def act(self, obs: Observation) -> Action:
        if self.last_ns is not None:
            self.dist += obs.state.vehicle_velocity * (obs.stamp.ns - self.last_ns) / 1e9
        self.last_ns = obs.stamp.ns
        self.seq += 1
        v = 0.5 if self.dist < 4.0 else 0.0
        return Action(obs.stamp, obs.stamp.ns + 2 * self.period_ns, self.seq,
                      target_vehicle_velocity=v)
```

これは書き方の例です（`policies/` にはありません）。次のように `MockBackend` で 400 ステップ回すと、約 4 m で止まります。`run_episode` が `connect()` も呼びます。

```python
from coaria.backends.mock import MockBackend
from coaria.core.config import RunConfig
from coaria.core.runtime import run_episode

result = run_episode(MockBackend(), CreepForward(50_000_000), RunConfig(steps=400))
```

手本は `policies/wheel_loader_dig.py`（掘削の手順）と `policies/truck_loading.py`（トラックへの積込み）です。

### 2.2 入力は Observation だけ

- 使ってよいもの:
  - `obs.stamp`（時刻）
  - `obs.state`（`RobotState`: 車速、屈折角、ブーム角、バケット角）
  - `obs.sensors`（カメラなどの `SensorFrame`。取得した時刻の `stamp` を持つ）
  - `obs.machine`（`MachineFeedback`。あるときだけ。無いときは `None`）
  - 作るときに渡すシナリオの知識（土山の位置、トラックの位置など）。実機でも人が与えられる情報に限る。
  - 自分の過去の入力から計算した量（推測航法など）。
- **使ってはいけないもの:** バックエンドの `ground_truth()`（正確な積荷の量、真の位置、地形の高さ場、岩の位置など）、`backend.terrain` などの内部の状態。実機では得られないからです。
- 評価や記録のために Ground Truth を読むのは、上位の制御の外（スクリプトの側）で行います。`scripts/run_dig.py` がその例です。
- `run_site.py` の上位の制御（`policies/site_scripts.py`）は、`SiteState`（時刻、車体の位置・高さ・向き・前後の傾き、速度、関節角）だけを受けます。車体の位置と傾きは GNSS と IMU で得られる想定です。

### 2.3 出力の決まり

- `Action.stamp` は、受け取った `obs.stamp` にする。ホストの時計を使わない。
- `valid_until_ns` は観測の時計で決める。制御周期の1〜2倍が目安（例では2倍）。
- `sequence` は1つずつ増やす。`reset()` で戻してよい（バックエンドは `reset` で epoch を進め、前の sequence を忘れる）。
- 値は有限にする。`Action` は非有限の値を `ValueError` で拒否します。
- 範囲の上限はバックエンドがかけます（Mock の上限はテストのための仮の値で、実機の上限ではありません）。

### 2.4 機械レベルの指令を出す上位の制御

スキーマから指令を作ります。指定しないチャンネルは解放値になります。

```python
from coaria.backends.mock_machine import MockMachineBackend
from coaria.core.machine import WHEEL_LOADER_SCHEMA as S

be = MockMachineBackend(tick_ns=10_000_000)
be.connect()
obs = be.observe()
seq = 0
for _ in range(100):  # 50 Hz commands, 100 ms validity
    seq += 1
    cmd = S.command(obs.stamp, obs.stamp.ns + 100_000_000, seq,
                    accelerator=0.6, direction=1.0, boom_lever=0.5)
    be.send_command(cmd)
    obs = be.step(2)
print(obs.machine.command_state, S.named(obs.machine.values, outputs=True)["vehicle_speed"])
be.disconnect()
```

この例は `ACTIVE` と車速を表示します。車速の値は Mock の仮の駆動モデルによるもので、実機の応答ではありません。

- 範囲外の値は丸めずに拒否されます（`ValueError`）。
- 期限が切れると、バックエンドは `fallback` の入力（ブレーキ 1、前後進は中立）を使い、`command_state` を `EXPIRED` にします。これはシミュレーションの約束事です。
- 目標値（`Action` 相当）を機械レベルの指令に変える追従制御は `coaria.control.TargetTracker` です（M4）。ROS 2 の tracker ノードと、ROS なしの直接経路で同じものを使います。計算は [../algorithms.ja.md](../algorithms.ja.md) の 11.3 節にあります。

### 2.5 学習済みモデル

- torch などは上位の制御のモジュールの中に閉じ込めます。`core` や `terrain` から import しないでください。
- 重い import は、上位の制御を作るときに遅延して行うと、テストや Mock で困りません。
- 観測と行動の時刻をそろえて記録します（`SensorFrame.stamp` は取得の時刻です）。
- LeRobot のデータセットは、記録と変換で作れます（[アダプタの README](../../src/coaria/adapters/README.ja.md)）。学習したモデルを LeRobot から動かす経路と、Gymnasium の環境はありません（ロードマップ P5）。

### 2.6 上位の制御のテスト

- バックエンドなしで、合成した `Observation` を入れて、`act` の出力（時刻、期限、sequence、値）を確かめる。
- `MockBackend` と `coaria.core.runtime.run_episode` で、決まった回数を回して結果が同じになることを確かめる（`tests/test_contract.py::test_run_deterministic`）。
- Genesis での作業の成否は、スクリプトで確かめる（`run_dig.py`、`run_truck_loading.py`）。結果の数値は、条件と一緒に記録する。

---

## 3. バックエンドを足す

### 3.1 形（`core/interfaces.py`）

| Protocol | 求めるもの | 対象 |
|---|---|---|
| `RobotBackend` | `capabilities`、`connect()`、`disconnect()`、`observe()`、`send_action(action)` | 実機・シミュレーターの両方 |
| `SimulationBackend` | 上に加えて `reset(seed=)`、`step(ticks)` | シミュレーターだけ |

- **実機に `step` / `reset` を求めません。** 実機の時間は止まりません。
- `Capabilities`: 名前、`simulation`、`can_step`、`can_reset`、`devices`、`sensors`、`state_source`（`ideal`: 雑音のないシミュレーターの値、`measured`: 機械が報告する値だけ。`docs/interface_contract.ja.md`）。

### 3.2 守ること

`backends/mock.py`（`MockBackend`）と `backends/mock_machine.py`（`MockMachineBackend`）が手本です。

| 項目 | 決まり |
|---|---|
| 接続 | 未接続で `observe` / `step` を呼んだら `RuntimeError`。二重の `connect` も `RuntimeError` |
| 時刻 | `Stamp(tick × tick_ns, ClockDomain.SIM, epoch)`。`tick_ns` は整数で、物理の周波数は 1e9 を割り切る |
| reset | epoch を1つ進め、tick を 0 に、受け取った最後の sequence を −1 に、指令を捨てる |
| 指令の受付 | 期限切れ・未来の時刻・別の時計や epoch・sequence が増えていない指令は `ValueError` |
| 指令の期限 | 期限が切れたら使わない。Mock は止まって角度を保つ。機械レベルでは `fallback` |
| 観測 | `Observation` に Ground Truth を入れない。Ground Truth は `ground_truth()` などの別の口にする |
| センサー | `SensorFrame.stamp` は取得の時刻。遅れて届くフレームも、取得の時刻を持つ（非同期描画） |
| 物理のループ | 描画・通信（ROS の publish など）を待たない。待つのは、lockstep・記録のときに明示したときだけ |
| シーン | 毎フレーム作り直さない |

### 3.3 機械レベルの指令を受けるバックエンド

- `send_command(cmd)` を足し、`validate_command(cmd, schema, now, last_sequence)` を通す。
- `step` の中で、指令が有効ならその値、無ければ `schema.fallback_inputs()` を駆動モデルに入れる。
- `observe` で `Observation.machine` に `MachineFeedback`（出力の値、`command_state`、最後の sequence、効いている入力）を入れる。
- ROS 2 の SIM ブリッジ（M3、[../ros2.ja.md](../ros2.ja.md)）は、`CommandSimBackend`（`core/interfaces.py`。`connect`、`disconnect`、`observe`、`send_command`、`step`、`schema`、`tick_ns`）を満たすバックエンドを載せます。`make_backend`（`adapters/ros2/backend.py`）が、`MockMachineBackend`（`mock`）、`GenesisWheelLoaderBackend`（`genesis`）、cad_backhoe・cad_backhoe20・cad_dozer・cad_truck と機械パッケージでは `SiteJointBackend` を作ります。
- 複数の機械を持つバックエンドは `SceneBackend`（`core/interfaces.py`）を満たします。時計・`step`・`reset` は全体で 1 つで、`machines` に名前ごとの `MachinePort`（`name`、`model`、`schema`、`send_command`）があります。時計と指令の規則は `coaria.core.scene` と `coaria.core.command_slot` にあります。例は `backends/mock_scene.py`（標準ライブラリだけ）と `backends/machine_scene.py` です。

### 3.4 Genesis を使うとき

- `import genesis` は遅延して行う（`import coaria` だけで Genesis が要らないように）。
- 地形は `terrain_algorithms.ja.md` の約束を守る（台帳、`revision`、表示・衝突を別に確かめる）。
- 速さを `timing` などで段階ごとに測り、条件と一緒に記録する。

---

## 4. 契約テスト

新しいバックエンドは、Mock と同じ契約テストを通します。次の形で、Mock と自分のバックエンドを並べて回せます。

```python
import pytest

from coaria.backends.mock import MockBackend
from coaria.core.contracts import Action, ClockDomain, Stamp


@pytest.fixture(params=[MockBackend])  # add your backend class here
def backend(request):
    b = request.param()
    b.connect()
    yield b
    b.disconnect()


def _act(obs, seq, ms=50, **kw):
    return Action(obs.stamp, obs.stamp.ns + ms * 1_000_000, seq, **kw)


def test_clock_and_sequence_rules(backend):
    obs = backend.reset(seed=0)
    assert obs.stamp.domain is ClockDomain.SIM
    a = _act(obs, 1)
    backend.send_action(a)
    with pytest.raises(ValueError):
        backend.send_action(a)  # sequence must increase
    obs2 = backend.reset(seed=0)
    assert obs2.stamp.epoch != obs.stamp.epoch
    with pytest.raises(ValueError):
        backend.send_action(_act(obs, 2))  # old epoch
    with pytest.raises(ValueError):
        backend.send_action(Action(Stamp(0, ClockDomain.ROS, obs2.stamp.epoch), 10**8, 3))


def test_time_advances_by_whole_ticks(backend):
    obs = backend.reset(seed=0)
    obs1 = backend.step(5)
    assert obs1.stamp.ns - obs.stamp.ns == 5 * backend.tick_ns


def test_expired_action_is_not_applied(backend):
    obs = backend.reset(seed=0)
    backend.send_action(_act(obs, 1, ms=10, target_vehicle_velocity=1.0))
    backend.step(1)
    later = backend.step(5)
    assert later.state.vehicle_velocity == 0.0
```

- この例は `MockBackend` で通ります。テストのファイルとしてはリポジトリに入っていません。
- 最後のテストは、期限切れで止まる Mock の振る舞いを前提にしています。物理のあるバックエンドでは、すぐに 0 にはなりません。そのバックエンドの決まり（ブレーキ、保持）に合わせて書き換えてください。
- 既存の契約テスト: `tests/test_contract.py`（`Action`、Mock、実行ループ）、`tests/test_machine_contract.py`（スキーマ、駆動モデル、`MockMachineBackend`、Core が重い依存を持たないこと）。
- Genesis が要るテストには `pytest.importorskip("genesis")` を付けます。
- 契約の版は `coaria.core.contracts.INTERFACE_VERSION`（0.4.0、暫定）です。違う版を黙って変換しないでください。
