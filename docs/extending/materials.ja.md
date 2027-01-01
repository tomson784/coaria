# 土砂・砕石の材料を足す

[English](materials.md) | 日本語

対象: 土、砂、砕石、発破岩などの材料を COARIA に足す人。

いまの材料の値は、すべて仮のものです。実物を測った値ではありません。

## 目次

<!-- toc:start -->
- [1. 材料の定義（`terrain/heightfield.py` の `Material`）](#1-材料の定義terrainheightfieldpy-の-material)
- [2. 足し方](#2-足し方)
  - [2.1 ずっと使う材料](#21-ずっと使う材料)
  - [2.2 実験だけで使う材料](#22-実験だけで使う材料)
- [3. T0 地形への効き方](#3-t0-地形への効き方)
  - [3.1 T0 で表せないこと](#31-t0-で表せないこと)
- [4. 剛体粒プール（全材料の既定）](#4-剛体粒プール全材料の既定)
- [5. 確かめ方](#5-確かめ方)
  - [5.1 NumPy だけのテスト（Genesis 不要）](#51-numpy-だけのテストgenesis-不要)
  - [5.2 Genesis での確認](#52-genesis-での確認)
  - [5.3 実物と比べるときに測るもの](#53-実物と比べるときに測るもの)
<!-- toc:end -->

---

## 1. 材料の定義（`terrain/heightfield.py` の `Material`）

| 項目 | 単位 | 意味 | 既定 |
|---|---|---|---|
| `name` | — | 名前。バックエンドはこの名前で引く（`MATERIALS[cfg.material]`） | — |
| `density` | kg/m³ | ほぐした状態のかさ密度 | — |
| `repose_angle_deg` | 度 | 安息角 | — |
| `cut_resistance` | N/m² | 切削の抵抗（刃の幅 × 切り込みの深さあたり） | — |
| `fill_resistance` | N/m³ | バケットに入っている量あたりの抵抗 | — |
| `color` | RGB 0〜1 | 表示の色 | (0.55, 0.42, 0.3) |
| `display_stone_diameter` | m | (最小, 最大)。地表と積荷の**表示用の石**（剛体プールとは無関係） | `None` |
| `porosity` | — | 堆積の間隙率。値の範囲を確かめるだけで、動きには効かない。剛体粒の体積は `grain` の `porosity`（4章）で決まる | 0.4 |
| `grain` | — | 剛体粒プールの `GrainSpec`（4章）。`None` ならプールなし（T0 だけ） | `None` |
| `firm` | — | `FirmSoil`。掘る前の土（`swell`、`angle_deg`、`cohesion`。[algorithms.ja.md](../algorithms.ja.md) §1.12）。`None` なら山はいつもゆるい土。`soil` だけにある | `None` |
| `strength` | — | `SoilStrength`。掘削の抵抗 `wedge` と、傾けた荷台の積荷に使う摩擦角と粘着力（3章）。`None` なら安息角から決める | `None` |
| `grip` | — | `GripValues`。`--ground-grip soil` で使う、タイヤと履帯の摩擦（3章）。`None` なら、この材料ではオプションを拒否する | `None` |

いまある材料:

| 名前 | 密度 | 安息角 | 切削抵抗 | 充填抵抗 | 表示用の石 | 剛体粒（`grain`） |
|---|---|---|---|---|---|---|
| `soil` | 1600 | 34° | 40e3 | 8e3 | なし | 土塊 6〜12 cm、粘着 4000 Pa・粘性減衰率 10 1/s |
| `crushed_stone` | 1700 | 40° | 70e3 | 12e3 | なし | 角ばった粒 6〜10 cm、乾いた粒 |
| `coarse_rock` | 1750 | 42° | 110e3 | 15e3 | 直径 0.10〜0.20 m | 岩 10〜20 cm（ρ 2650） |

---

## 2. 足し方

### 2.1 ずっと使う材料

`terrain/heightfield.py` の `MATERIALS` に足します。

```python
MATERIALS: dict[str, Material] = {
    ...
    # 20-40 mm crushed stone (illustrative values, not measured)
    "gravel_20_40": Material("gravel_20_40", 1650.0, 38.0, 60e3, 10e3, (0.50, 0.50, 0.48),
                             grain=GrainSpec((0.06, 0.10), porosity=0.4, friction=0.9)),
}
```

- `grain` を付けないと、その材料では剛体粒プールを作りません（T0 だけ、4章）。

- すべてのスクリプトの `--material` で使えます（`run_dig.py`、`run_truck_loading.py`、`run_site.py`、`run_fleet.py`）。
- 値の根拠（測定・文献・仮）を、コメントに書いてください。

### 2.2 実験だけで使う材料

`coaria.terrain.protocol.register_material` を使います。値の範囲を確かめてから、`MATERIALS` に足します。

```python
from coaria.terrain.heightfield import Material
from coaria.terrain.protocol import register_material

register_material(Material("wet_soil", 1800.0, 30.0, 50e3, 9e3, (0.35, 0.27, 0.2)))
```

- 同じ名前がすでにあるときは `ValueError` です（上書きは `replace=True`）。
- **同じプロセスの中でだけ有効です。** 非同期描画（`GenesisWLConfig` の `render_mode="async"`。スクリプトでは `run_dig.py` と `run_truck_loading.py` の `--render async`）のワーカーは別のプロセスで、名前を引き直すので見つかりません。描画なし、または同期描画で使ってください。
- `validate_material` が確かめるのは、コードが扱える範囲だけです（密度 > 0、安息角 0〜80°、抵抗 ≥ 0、間隙率 0〜1、色 0〜1、岩の直径の順序、`grain` の範囲（直径 ≥ 0.06 m、粘着・粘性 ≥ 0 など））。値が正しいかどうかは確かめません。

---

## 3. T0 地形への効き方

T0 地形は、高さ場を体積の台帳にします。台帳の単位はかさ体積（m³）です。質量は、体積に `density` をかけて出します。

| 項目 | 使われるところ | 効き方 |
|---|---|---|
| `density` | `payload_mass`、反力（積荷の重さ、受働土圧）、トラックの積載質量の報告 | 体積は変わらない。重さと力が変わる |
| `repose_angle_deg` | `relax` / `relax_local`（隣のセルとの高さの差の上限 = tan(安息角) × セル幅）、`_push_ahead`（前に押し出した土の斜面）、`bucket_capacity` と `fill_polygon`（山盛りの高さ）、受働土圧の係数 Kp = (1 + sinφ) / (1 − sinφ) | 山の形、バケットに入る量、押し込んだときの抵抗が変わる |
| `cut_resistance` | `_reaction` | 切削の力 = `cut_resistance` × 幅 × 切り込みの深さ（0.1 s の低域フィルタ） |
| `fill_resistance` | `_reaction` | 切削中に、積荷の量 × `fill_resistance` を足す |
| `color` | 地形・積荷・岩の表示（`rendering.shading.terrain_colors` など） | 見た目だけ |
| `display_stone_diameter` | `backends/wl_visuals.py`（地表・積荷の表示用の石、積荷の面の粗さ） | 見た目だけ |
| `strength` | 掘削の抵抗 `wedge`、傾けた荷台の積荷の滑り（`terrain/bed_flow.py`） | 抵抗の大きさ、荷が滑り始める傾きと速さ。`None` なら安息角から決める |
| `firm` | 固い土の山（`--pile-soil firm`）と地面（`--dig-area`） | 掘ったときのふくらみ、面の最大の角度、抵抗 `wedge` の粘着力 |
| `grip` | `--ground-grip soil`（`terrain/grip.py`） | 固い地面とゆるい土での、タイヤと履帯の摩擦（`GripValues`）。`None` なら、この材料ではオプションを拒否する |
| `grain` | `backends/parts/grain_pool.py` の `GrainPool`（4章） | 剛体粒プールを作るかどうか、粒の形・大きさ・密度・摩擦・粘着、粒 1 個の体積 |

- 受働土圧は、安息角を内部摩擦角の代わりに使っています。モデル `simple` に粘着力は入っていません。モデル `wedge` は `strength` の摩擦角と粘着力を使い、固い土では `firm` の粘着力を使います。剛体粒どうしの結合は、これとは別です（4章）。
- 反力はバックエンドで上限をかけます（`GenesisWLConfig.max_terrain_force`、既定 250 kN、仮）。
- 道具の側の設定（`BucketGeometry` の `heap_factor`、`side_spill_cost`、`mode`）も、材料の見え方に効きます。材料ごとに道具の値を変える仕組みはありません。

安息角の違いが、山の形とバケットに入る量にどう効くかを、3つの材料で比べました。

![材料ごとの、緩和後の山の断面とバケットの容量](../images/extending/materials_effect.png)

*NumPy だけの計算です（シミュレーションではありません）。上: 同じ体積の急な円錐を、材料ごとに `relax` で止まるまで崩した断面。安息角が大きいほど山が高く残ります。下: cad_wl のバケットを運搬姿勢（ブーム 0.35 rad、ブーム＋バケット 0.8 rad）にしたときの `bucket_capacity`。灰色（すり切り）は材料によらず同じで、山盛りの分だけが安息角で変わります。作り方: `scripts/docs_figures/extending.py`（`fig_materials`）。*

### 3.1 T0 で表せないこと

- 粘着で保つ斜面、含水、締固め。台帳は、ゆるい土のかさ密度 1 つだけを使います。固い土は、その分だけ多く数えます（`FirmSoil.swell`）。
- 1つの地形に1つの材料だけです（`HeightfieldTerrain.material`）。材料の混合・層は扱いません。
- 荷台の積荷（`VesselLoad`）も、地形と同じ材料を使います。
- オーバーハング、空洞、粒のかみ合い（高さ場は 2.5 次元です）。

---

## 4. 剛体粒プール（全材料の既定）

`Material.grain`（`GrainSpec`）を持つ材料では、ホイールローダーのバックエンド（`backends/genesis_wl.py`）が既定で剛体粒のプールを作ります。複数台（`genesis_fleet`、`FleetConfig.grain_pool=None`）も既定でプールを作り、2 つの道具で共有します。site の場面（`genesis_site`: cad_backhoe・cad_backhoe20・cad_dozer・cad_truck）は、プールの大きさを渡したときに作ります。`run_site.py --grains` の既定は自動（60）で、ライブラリの既定の `SiteConfig.grain_pool` は 0 です。**`grain` なしで登録した材料にはプールがありません**（`grain_pool` を正の数にすると `ValueError`）。

`GrainSpec`（`terrain/heightfield.py`、検査は `terrain/protocol.validate_grain`）:

| 項目 | 単位 | 意味 | 既定 |
|---|---|---|---|
| `diameter` | m | (最小, 最大)。半径はこの範囲で一様。最小は 0.06 以上（バケットの板 5 cm のすり抜け対策） | — |
| `porosity` | — | 粒が代表する堆積の間隙率（粒どうしのすき間。粒の内部ではない）。台帳での粒 1 個のかさ体積 = 凸包の体積 / (1 − porosity)。土塊は 0（土塊がすでにかさの土だから） | 0.0 |
| `friction` | — | Genesis の剛体の摩擦係数 | 0.9 |
| `shape` | — | `angular`（角ばった粒・岩）または `clod`（丸い土塊） | `angular` |
| `rho` | kg/m³ | 剛体の密度。`None` なら かさ密度 / (1 − porosity)（剛体の質量 = 台帳の質量） | `None` |
| `legacy_shape_factor` | — | 固体の体積 = f × 球の体積（coarse_rock が f = 0.55 で使う） | `None` |
| `cohesion` | Pa | 粒どうしの粘着（結合の強さ / 換算の接触面積 π R*²）。0 で乾いた粒 | 0.0 |
| `cohesion_range` | m | 結合が 0 に減るまでのすき間（0 < range ≤ 最小直径） | 0.02 |
| `viscous_damping` | 1/s | 結合した粒の相対速度と相対角速度の減衰率（粘性） | 0.0 |

- 粘着と粘性減衰は Genesis の剛体にないので、`terrain/grain_cohesion.py:cohesion_forces` で力を計算し、物理の毎 tick 外力として加えます（式は [terrain_materials.ja.md §4](../terrain_materials.ja.md#4-剛体粒プールt1全材料の既定)）。soil の値は見た目で決めた値で、校正していません。
- Genesis 1.5.0 の剛体には剛体どうしの反発係数がなく、転がり摩擦はシーン全体の切り替え（車輪にも効く）なので、どちらも項目にしていません。

| 設定（`GenesisWLConfig`） | 既定 | 意味 |
|---|---|---|
| `grain_pool` | `None` | `None` = `grain` があれば 60（粒子モードでは 0）、0 = T0 だけ（opt-out）、N = N 個 |
| `grain_cohesion` | 1.0 | `GrainSpec` の粒の結合（粘着と粘性減衰）の倍率。0 で乾いた粒 |
| `grain_spawn_rate` | 60 個/s | 切削から出す粒の最大の割合 |
| `grain_cut_fraction` | 0.5 | 切削の体積のうち、粒にする最大の割合 |
| `grain_settle_time` | 0.8 s | バケットの中にこの時間続けていた粒を積荷に戻す |
| `grain_bucket_max` | 12 | バケットの中の剛体の粒がこの数あるときは、切削から粒を出さない |
| `hide_parked_grains` | True | 待機中の粒を描画しない（表示だけ） |

非推奨の別名: `rock_pool` / `rock_*` / `hide_parked_rocks` と `--rocks`（警告つきで受け付ける）。`SiteConfig` と `FleetConfig` も同じ項目です。`Material.display_stone_diameter` の非推奨の別名: `rock_diameter`（警告つきで受け付ける）。

- 形は6種類の凸のメッシュ（`scene_assets.grain_mesh`）です。
- 体積は `terrain.dynamic_volume` で台帳に載ります。
  - 切削から出す: `cut_sink` で、切削の体積の一部を粒にする。
  - こぼれから出す: `spill_sink` で、1 tick あたり4個まで。
  - 戻す: 地面に着いた・止まった・落ちた・12秒を超えた粒は高さ場へ（トラックの荷台の中なら荷台の積荷へ）、バケットの中に `grain_settle_time` いた粒（または落ち着いた粒）は積荷へ。
- プールが空いていないときは、粒にならなかった分を T0 がそのまま扱います（消えません）。
- 粒は「見た目と物理の代表」です。積荷の大半は台帳から来ます。
- `register_material` で登録した材料は、非同期描画（`run_dig.py` と `run_truck_loading.py` の `--render async`）のワーカーのプロセスからは見えません（制限）。
- 粒の数と速さの関係は、[realtime_performance.ja.md](../realtime_performance.ja.md) の測定を見てください（条件つきの測定です）。粒の数や大きさを変えたら、測り直してください。

---

## 5. 確かめ方

### 5.1 NumPy だけのテスト（Genesis 不要）

`tests/test_extension_points.py::test_registered_material_conserves_volume_and_relaxes_to_its_repose_angle` が手本です。

1. 体積の保存: 土山を作り、バケットで掘ってダンプし、`ledger_errors(t, v0) == []`。
2. 負の体積が無い: 同じ関数が `height >= base` を確かめる。
3. 安息角: 1つのセルに柱を立てて `relax` を繰り返し、隣との高さの差が tan(安息角) × セル幅 × 1.6 以下になる（格子の誤差を見込んだ許容）。
4. 押し込み: `tests/test_terrain_t0.py::test_pushing_into_pile_does_not_grow_columns` の `parametrize` に名前を足すと、満杯のバケットで山を押したときに柱が育たないことを確かめられる。

```bash
PYTHONPATH=src python -m pytest -q tests/test_extension_points.py tests/test_terrain_t0.py
```

### 5.2 Genesis での確認

```bash
PYTHONPATH=src python scripts/run_dig.py --machine cad_wl --material gravel_20_40 --cameras side
```

- `outputs/dig/<machine>_<material>/report.json` で、`max_load_kg`（積荷の最大）、`volume_rel_error`（体積の保存の誤差）、`rtf` を見る。時系列は `log.csv`（`payload_kg`、`capacity_m3`、`terrain_force_N` など）。
- 剛体粒プールを使う材料では、`grain_stats` と `log.csv` の `active_rocks` も見る。

### 5.3 実物と比べるときに測るもの

| 項目 | 測り方の例 | 合わせる値 |
|---|---|---|
| ほぐした状態のかさ密度 | 容器に入れて量る（骨材の単位容積質量の試験の方法など） | `density` |
| 安息角 | ストックパイルの斜面を測る、漏斗から落として山を作る | `repose_angle_deg` |
| 粒度 | ふるい分け | `grain.diameter`、`display_stone_diameter`（表示用の石） |
| 間隙率 | 固体の密度とかさ密度から | `grain.porosity` |
| 1回の積込み量 | トラックスケール、ホイールローダーの荷重計 | バケットの容量・山盛りの結果を比べる |
| 掘削の抵抗 | 実機のシリンダ圧と、刃の位置・深さのログ（P8） | `cut_resistance`、`fill_resistance` |
| 含水比 | 乾燥前後の質量 | いまのモデルには入らない。記録だけする |

- 測った値は、日付・場所・方法と一緒に記録してください。
- 1つの値に決めず、範囲として持つと、ドメインランダム化に使えます（ロードマップ「研究」）。
- 実機のデータ・現場のデータは、外部に送らないでください（CLAUDE.md）。
