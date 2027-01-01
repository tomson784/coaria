# 地形のアルゴリズムを足す

[English](terrain_algorithms.md) | 日本語

対象: T0 地形を改良する人、T1（局所の粒子）や T2（局所の MPM）を作る人。

## 目次

<!-- toc:start -->
- [1. いまの構成](#1-いまの構成)
- [2. バックエンドが地形に求めること（`TerrainModel`）](#2-バックエンドが地形に求めることterrainmodel)
  - [2.1 格子と台帳](#21-格子と台帳)
  - [2.2 呼び出し](#22-呼び出し)
  - [2.3 フック（`cut_sink`、`spill_sink`）の約束](#23-フックcut_sinkspill_sinkの約束)
- [3. 守ること](#3-守ること)
- [4. T1 / T2 の進め方（ロードマップ）](#4-t1--t2-の進め方ロードマップ)
  - [4.1 T1 を作る](#41-t1-を作る)
  - [4.2 T2（局所の MPM）を考えるとき](#42-t2局所の-mpmを考えるとき)
- [5. 新しい実装をつなぐ](#5-新しい実装をつなぐ)
  - [5.1 いまのつなぎ方](#51-いまのつなぎ方)
  - [5.2 例: 緩和のやり方を変える](#52-例-緩和のやり方を変える)
  - [5.3 例: 自分の掘削の抵抗を書く](#53-例-自分の掘削の抵抗を書く)
- [6. テスト](#6-テスト)
- [7. チェックリスト](#7-チェックリスト)
<!-- toc:end -->

---

## 1. いまの構成

| 層 | 実装 | 状態 |
|---|---|---|
| T0: 高さ場 ＋ 体積の台帳 | `terrain/heightfield.py` の `HeightfieldTerrain`（NumPy だけ） | 実装済み。全バックエンドで使う |
| 荷台の積荷 | `terrain/vessel.py` の `VesselLoad`（小さな `HeightfieldTerrain`） | 実装済み |
| T1: 局所の粒子 | `backends/parts/grain_pool.py` の `GrainPool`（剛体の粒、上限つき） | `GrainSpec` を持つすべての材料で既定。genesis_wl と複数台で使う（`grain_pool=0` で使わない）。cad_backhoe・cad_backhoe20・cad_dozer・cad_truck は `run_site.py` では既定で使い、`SiteConfig.grain_pool` の既定は 0 |
| T2: 局所の MPM | `backends/genesis_granular.py` の `GenesisParticlePatch`（Genesis の MPM、または PBD） | 実験的な opt-in（`granular="mpm"`、GPU だけ）。既定は T0 のまま |

- T0 は「作業が成り立つこと」のモデルです。土の力学のモデルではありません。
- 高さ場は 2.5 次元です。オーバーハングや空洞は表せません。

---

## 2. バックエンドが地形に求めること（`TerrainModel`）

バックエンドは `HeightfieldTerrain` を直接使っています。使っている機能を `terrain/protocol.py` の `TerrainModel`（Protocol）にまとめました。新しい地形は、これを同じ意味で満たす必要があります。

```python
from coaria.terrain.protocol import TerrainModel
assert isinstance(my_terrain, TerrainModel)  # members exist (signatures are not checked)
```

`isinstance` が確かめるのは、名前があることだけです。意味（単位、正負、台帳）は、6章のテストで確かめます。

### 2.1 格子と台帳

| 名前 | 意味 |
|---|---|
| `cell`、`nx`、`ny`、`x0`、`y0`、`xs`、`ys` | 格子。`height[i, j]` は x = x0 + (i + 0.5)·cell、y = y0 + (j + 0.5)·cell |
| `base` | 削れない地盤の高さ。常に `height >= base` |
| `height` | 地表の高さ（m、世界座標、z 上） |
| `material` | `Material`（1つの地形に1つ） |
| `payload_volume` | 道具の中の体積（m³） |
| `dynamic_volume` | 粒子の層が持っている体積（T1。持ち主の層が増減する） |
| `outside_volume` | 格子の外に出た体積（消さずに記録する） |
| `ground_volume()` | `cell² × Σ(height − base)`。固い土があるときは、ふくらみの分を足す（[algorithms.ja.md](../algorithms.ja.md) §1.12） |
| `total_volume()` | `ground + payload + dynamic + outside` |
| `revision` | `height` が変わるたびに増える番号 |

### 2.2 呼び出し

| 機能 | 呼ぶところ | 周期 |
|---|---|---|
| `interact(geom, pose, dt)` → `StepReport` | `genesis_wl._terrain_tick`、`genesis_site` の tick、`genesis_fleet` の各道具（どれも `backends/parts/tool.py` の `tool_step` を通る） | 物理の tick ごと（既定 100 Hz） |
| `relax_local(center, half=3.0)` | 上と同じ。切削・押し出し・こぼれがあった tick だけ | 物理の tick ごと |
| `relax(iterations=2)` | 全体の緩和 | `terrain_hz`（既定 20 Hz） |
| `support_heights_at(x, y, way=None, tracks=False)`、`support_plane` | 車輪の支持（`backends/parts/wheel_support.py` の `wheel_support_poses`）、クローラーの当てはめ（`site_unit.SiteUnit.place_base`）。地面を掘れる場面では、平らな地面より下を返さない（`enter_pits` の後は返す。`way`（進む向き）と `tracks`（車輪でなく履帯で立つ）を渡すのも、そのときだけ）。`HeightfieldTerrain` を継承した地形は `support_heights_at` も引き継ぎ、その中で自分の `heights_at` が使われる。継承しない地形のクラスには、`support_heights_at` も必要 | 物理の tick ごと |
| `heights_at(x, y)`、`height_at` | 岩の着地、落ちる土 | 物理の tick ごと |
| `deposit(x, y, volume, radius)` | 岩が地面に戻る、荷台から注ぐ、コンベヤの流れが外れる | 必要なとき |
| `open_ground(x, y, depth, firm, wall)` | 掘れる地面（`dig_area`、[manual.ja.md](../manual.ja.md) 6.7節）。山より先 | `reset` のとき |
| `enter_pits(tracks_press=False)`、`pit_box`、`carrying(tracks)` | その地面の中へ機械が下りる（`pit_entry`）。`open_ground` の後。`tracks_press` は、履帯がゆるい土を踏み込む（`track_support`）。使わなければ `pit_box` は `None` | `reset` のときと、物理の tick ごと |
| `add_pile(...)` | シナリオの初期の山 | `reset` のとき |
| `fill_polygon` | 積荷の表示（断面） | 表示の周期 |
| `bucket_capacity` | `interact` の中で使う。バックエンドは直接呼ばない（容量は `StepReport.capacity` で受け取る） | — |
| `cut_sink`、`spill_sink` | T1 の層・トラックの荷台が、切削とこぼれの一部を受け取るフック | `interact` の中から |
| `blocked`、`depth_filtered`、`surcharge_filtered`、`payload_volume`、`sweep_dir`、`shove_hold`、`shove_blocked`、`blade_v` | 道具ごとの状態。複数台では道具ごとに入れ替える（`backends/parts/tool.py` の `_ToolSlot`）。道具を止めた tick（姿勢なしなど）では `blocked`・`shove_blocked`・`shove_hold`・`blade_v` を消す | 道具の tick ごと |
| `other_blocked` | 同じ地形を使うほかの道具が押し出し中のセル。全体の `relax()` が外す。バックエンドが、ほかの道具の `shove_blocked` を入れて、tick の後に None に戻す（`machine_scene`） | 道具の tick ごと |

`StepReport`（`interact` の戻り値）:

| 項目 | 意味 |
|---|---|
| `cut_volume` | この tick に高さ場から取った体積 |
| `to_payload` | そのうち道具に入った体積 |
| `pushed` | 押し出した体積（満杯で入りきらなかった分と、`displaced`） |
| `displaced` | バケット（`drive` / `attitude`）の外面（底・背・天板・側板）が押した分。空きがあっても入れず、移動の向きに押し出す（[algorithms §1.5](../algorithms.ja.md#15-道具のモード)）。満杯のバケットとブレードでは 0 |
| `spilled` | 道具からこぼれた体積 |
| `capacity` | いまの姿勢で道具が持てる体積 |
| `force` | 道具にかかる反力（世界座標、N、仮のモデル） |
| `contact_depth`、`surcharge_height` | 切り込みの深さ、満杯の道具の前の土の高さ |

### 2.3 フック（`cut_sink`、`spill_sink`）の約束

```python
def sink(volume: float, geom: BucketGeometry, pose: BucketPose) -> float:
    taken = ...                    # 0 <= taken <= volume
    terrain.dynamic_volume += taken  # or add it to another ledger the caller tracks
    return taken
```

- 返した量は、地形が扱う量から引かれます。返さなかった量は、地形が T0 のまま扱います。
- 受け取った量は、**フックの側で**どこかの台帳に足します（`dynamic_volume`、`VesselLoad` など）。足さないと体積が消えます。
- 範囲外の戻り値は 0〜`volume` に切り詰められます。
- バケットの `cut_sink` が受け取るのは、開口から入った分だけです（外面が押した分 `displaced` は含みません）。

§2.2 の呼び出しと §2.3 のフックの約束を、1枚にまとめた模式図です。

![物理の tick ごと・20 Hz ごとの呼び出しと、フックの約束](../images/extending/terrain_calls_hooks.png)

*模式図。物理の tick ごとに `interact` を呼び、削った・押した・こぼれた量があれば、その tick に `relax_local` をかけます。フックが返した量（taken）はフックの持ち主の台帳へ移り、残りは T0 のまま扱われます。全体の `relax` は `terrain_hz` ごとです。作り方: `scripts/docs_figures/extending.py`（`fig_terrain_calls`）。*

---

## 3. 守ること

1. **台帳は1つ。** 土砂の体積は `total_volume()` のどれか1つの項にだけある。移すときは、同じ呼び出しの中で引いて足す。
2. **二重に数えない。** 粒子にした体積は、先に高さ場から引いてから `dynamic_volume` に足す。見た目だけの粒子（表面の岩のインスタンスなど）は、台帳に入れない。
3. **負の体積を作らない。** `height >= base` を守る。緩和で動かす量は、元のセルの土の厚さを超えない（いまの `relax` は半分まで）。
   固い土があるとき（`terrain.firm`。なければ `None`）は、`base <= firm <= height` も守る。`height` を下げるコードは、`firm` も一緒に下げる。
4. **消さない。** 格子の外に出た量は `outside_volume` に入れる。原因の分からない減少を許さない。
5. **`revision` を上げる。** `height` を書き換えたら必ず上げる。表示（変わったタイルだけ作り直す）、非同期描画のスナップショット、トラックの積荷の描画は、`revision` が変わったときだけ動く。
6. **表示・衝突・LiDAR は別々に確かめる。** いまの状態は次のとおり。
   - 表示: `scene_assets.TerrainTiles` が、変わったタイル（32×32 セル）だけのデバッグメッシュを作り直す。
   - 衝突: 土山は Genesis の衝突体ではない。車輪ごとの箱を毎 tick 動かして、上面を高さ場の支持面に合わせる。クローラーは高さ場に平面を当てはめて置く。
   - LiDAR: `lidar_hz` ごとに、`backends/lidar_producer.py` が genesis_wl か `SiteJointBackend`（cad_backhoe・cad_backhoe20・cad_dozer・cad_truck）の表示用の高さ場（`_display_terrain()`。T0 に、粒子のパッチがあるときは粒子の代理の高さ場を重ねたもの）を写し、`rendering/lidar_model.scan_heightfield` がその上で光線を進める。光線を進めるための粗い最大値の格子は、地形の `revision` ごとに作り直す。表示・衝突とは別にテストしている（`tests/test_lidar_raycast.py`、`tests/test_lidar_backends.py` などの `tests/test_lidar_*.py`）。
7. **毎フレームのシーンの作り直しをしない。** Genesis のシーンは1回だけ作る。動くものは、既存のエンティティの位置を変える（剛体粒プールは画面外に待機させる）か、変わったタイルのメッシュだけ作り直す。
8. **全山を粒子・MPM にしない。** 既定は T0。粒子は道具のまわりの局所だけ、上限つきのプールで使う。
9. **台帳は float64。** CPU だけのテストでは、丸め以外の誤差を許さない（いまのテストは相対 1e-9 以下）。
10. **Ground Truth を上位の制御に渡さない。** `payload_volume` などはバックエンドの `ground_truth()` に入れ、`Observation` には入れない。

---

## 4. T1 / T2 の進め方（ロードマップ）

ロードマップの順番は T0 → T1 → T2 です。T1・T2 は、必要性と速さを測ってから決めます（`DEVELOPMENT_ROADMAP.ja.md`「TerrainCore」）。

| 段階 | 内容 | 採用の条件 |
|---|---|---|
| T0 | 高さ場 ＋ 連続の積荷 ＋ 簡単な再堆積 | 最優先。質量保存と RTF を確かめる |
| T1 | 上限つきの局所の粒子プール（軽いパケット、または剛体） | 見た目やこぼれを良くしたいとき。T0 と比べた負荷を測る |
| T2 | 局所の MPM など | T1 で表せない要件があり、速さと妥当性が確かめられたときだけ |

### 4.1 T1 を作る

`GrainPool` が手本です。

- **プールの大きさは固定。** シーンを作るときに全部の粒子を作り、使わないものは画面外に待機させる。
- **出す:** `cut_sink` / `spill_sink` で体積を受け取り、`dynamic_volume` に足す。プールに空きがないときは受け取らない（T0 が扱う）。
- **戻す:** 止まった・着地した・古くなった粒子は、`deposit` で高さ場へ、または `payload_volume` へ。同時に `dynamic_volume` から引く。
- **数を記録する:** 出した数、高さ場へ戻した数、積荷へ戻した数（`GrainPool.stats`）。
- **プールが足りないときの扱い**（まとめる、T0 に戻す、切削を制限する）を決めて、記録する。
- 1粒子が持つ体積と、粒の大きさを同じものと考えない。
- 確保した数と動いている数を、別々に変えて速さを測る。

剛体粒の層（`GrainPool`）は Genesis のバックエンドの側（`backends/parts/grain_pool.py`）にあります。`terrain/` には NumPy だけの部分を置きます。物理エンジンに依存しない部分（プールの管理、台帳の出し入れ、戻す条件）を `terrain/` に分けると、NumPy だけでテストできます。

### 4.2 T2（局所の MPM）を考えるとき

- Genesis の MPM は、実験的な opt-in の局所のパッチとして使っています。仕組みと速さは [granular_entities.ja.md](../granular_entities.ja.md) にあります。
- 道具のまわりの領域だけを MPM にする。高さ場から MPM へ移す体積と、MPM から高さ場へ戻す体積を、2.3節と同じ規則で台帳に載せる。
- 非活性の粒子を持つだけで速くなるとは限りません。確保数と有効数を別々にスイープします。
- 採用するときは、設計と測った速さを文書に書きます。

---

## 5. 新しい実装をつなぐ

### 5.1 いまのつなぎ方

**バックエンドは、地形のクラスを選ぶ設定を持っていません。** 各バックエンドは、エピソードの始めに `HeightfieldTerrain(...)` を直接作ります。

| バックエンド | 作るところ |
|---|---|
| `machine_scene.MachineScene._new_episode`（`genesis_wl`、`genesis_site`、`genesis_fleet` もここ） | `HeightfieldTerrain(c.terrain_size[0], ...)`（全部の機械で1つを共有） |
| 非同期描画のワーカー（`wl_render_worker`） | 表示のための写し。`height`、`revision`、`payload_volume` を受け取るだけ |

そのため、つなぎ方は次の2つです。

1. **`HeightfieldTerrain` を継承して、一部を差し替える**（緩和のやり方、切削の計算など）。一番簡単です。NumPy のテストで確かめてから、バックエンドの作るところを変えます。
2. **`TerrainModel` を満たす新しいクラスを作る。** バックエンドを変えて、そのクラスを作るようにします。

掘削抵抗だけなら、地形のクラスを新しく作らずに交換できます。設定の `resistance` が `coaria.terrain.resistance` のモデルの名前で（既定の `auto` は `resolve_resistance` が `wedge` か `simple` に決める）、各バックエンドが `HeightfieldTerrain(..., resistance=...)` に渡します。新しいモデルは `RESISTANCE_MODELS` に加え、名前を `coaria.core.naming.DIGGING_RESISTANCES` に加えます。`simple` 以外のモデルは、動力学的な型では `check_resistance` が拒否します。`DYNAMIC_RESISTANCE_MACHINES` の機械は例外です。

緩和のやり方は `isotropic`（既定）と `axis` の 2 つがあり、設定の `relaxation` で選びます（[algorithms.ja.md](../algorithms.ja.md) §1.8）。自分で書く方法は、次の節にあります。

### 5.2 例: 緩和のやり方を変える

```python
from coaria.terrain.heightfield import HeightfieldTerrain


class EightNeighbourTerrain(HeightfieldTerrain):
    """Example only: relaxation including diagonal neighbours (not implemented in COARIA)."""

    def relax(self, iterations=2, rate=0.25, window=None, tol=None, blocked=None) -> float:
        moved = super().relax(iterations, rate, window, tol, blocked)
        # ... diagonal fluxes; keep height >= base, move volume only between cells ...
        # bump self.revision if the heights changed
        return moved
```

これは書き方の例です。COARIA にこのクラスはありません。

### 5.3 例: 自分の掘削の抵抗を書く

```python
import numpy as np

from coaria.terrain.resistance import V_SMOOTH, ResistanceParts, tool_shape


class PressureResistance:
    """Example only: a constant pressure on the cut (not in COARIA, invented value)."""

    name = "pressure"
    pressure = 100e3  # Pa

    def new_state(self):  # what one tool keeps from tick to tick
        return None

    def observe(self, terrain, geom, pose):  # before the cut
        return None

    def force(self, terrain, geom, pose, report, ahead, state, dt):  # after the cut
        size = self.pressure * geom.width * terrain.depth_filtered  # N
        v = np.array([*pose.velocity[:2], 0.0])
        into = pose.rotation[:, 0] * tool_shape(geom).forward  # horizontal, into the opening
        into = np.array([*into[:2], 0.0]) / max(np.hypot(*into[:2]), 1e-9)
        return ResistanceParts(cut=-size * v / np.sqrt(v @ v + V_SMOOTH**2),
                               push=size, forward=into)
```

結果のどこが使われるかは、運動モデルで違います。

| 項目 | 使うところ |
|---|---|
| `cut`、`passive`（N、ワールド座標） | 運動学的な型。反力として記録するだけで、機械には加わらない |
| `push`、`lift`（N）、`forward`（単位ベクトル） | 動力学的な型。刃先の動きに逆らう力として、道具に加わる。止まる直前の平滑化と上限は、機械の側で付ける |

1. **地形だけで試す。** 登録しなくても、`HeightfieldTerrain(..., resistance=PressureResistance())` とオブジェクトを渡せます。`interact` のたびに、結果が `terrain.last_resistance` に入ります。
2. **名前を登録する。** `--resistance pressure` で選べるようにします。`RESISTANCE_MODELS`（`terrain/resistance.py`）と `DIGGING_RESISTANCES`（`core/naming.py`）に、同じ順で足します。スクリプトのオプション、設定ファイル、ROS ブリッジの選択肢は、ここから決まります。
3. **運動学的な型で動かす**（`--motion kinematic`）。記録された力を見ます。
4. **動力学的な型で動かす。** `DYNAMIC_RESISTANCE_MACHINES` にある機械で使えます。作業の時間を比べ、時間切れの段階がないかを見ます（`report.json` の `phases`、`phase_timeouts`）。抵抗が大きすぎると、作業が遅くなります。

- `observe` と `force` の中で、地形、姿勢、レポートを変えてはいけません。tick をまたいで使う値は、クラスではなく `new_state` のオブジェクトに入れます。1 つのモデルを、複数の機械で使うことがあるためです。
- `auto` は、これまでどおり `wedge` か `simple` を選びます。

---

## 6. テスト

NumPy だけで動くテストを先に作ります（Genesis が無くても動く）。

| 確かめること | 手本 |
|---|---|
| 掘ってダンプしても体積が保存される、負の体積がない | `tests/test_terrain_t0.py::test_drive_bucket_through_pile_conserves_volume_and_fills`、`tests/test_extension_points.py` |
| 積荷が容量を超えない、ダンプでこぼれる | `test_payload_never_exceeds_capacity_and_spills_on_dump` |
| 緩和が安息角を守り、体積を保存する | `test_relaxation_respects_repose_and_conserves` |
| 格子の外への堆積が記録される | `test_deposit_outside_grid_is_ledgered` |
| フック（粒子の層）を使っても台帳が合う | `test_particle_sinks_keep_ledger_exact` |
| 押し込んでも柱が育たない | `test_pushing_into_pile_does_not_grow_columns` |
| 道具のモード（`push`、`drive`）、容量の連続性 | `tests/test_terrain_modes.py` |
| Protocol を満たす | `tests/test_extension_points.py::test_heightfield_and_vessel_satisfy_the_terrain_protocol` |

`ledger_errors` で、台帳の約束をまとめて確かめられます。

```python
from coaria.terrain.protocol import ledger_errors

v0 = t.total_volume()
# ... interact / relax / deposit ...
assert ledger_errors(t, v0) == []                     # conservation, height >= base, finite
assert ledger_errors(t, v0, extra_volume=vessel.volume) == []  # material moved to a vessel
```

- 新しいクラスでは、上のテストを `pytest.mark.parametrize` でそのクラスにも回すのが簡単です。
- Genesis での確認は、`scripts/run_dig.py` の `report.json`（`volume_rel_error`）と、`ground_truth()` の `total_volume` を見ます。
- 速さは、バックエンドの `timing["terrain"]`（地形にかかった時間の合計）で見ます。格子の大きさ・セル・道具の数・CPU を書いて記録してください。測っていない速さを書かないでください。

---

## 7. チェックリスト

- [ ] `TerrainModel` の名前がそろっている（`isinstance`）。
- [ ] `ledger_errors` が空（掘る・運ぶ・ダンプする・緩和する、の後）。
- [ ] `height` を書き換えたら `revision` が上がる。
- [ ] 表示・衝突（車輪の支持、クローラーの当てはめ）・LiDAR（作るなら）を別々に確かめた。
- [ ] シーンを毎フレーム作り直していない。
- [ ] 粒子・MPM は局所で、上限がある。プールが足りないときの扱いを記録した。
- [ ] 計測した速さを、条件と一緒に PR の説明に書いた（統合の担当に渡す）。
- [ ] 設計の判断を `docs/` の文書に書いた。
