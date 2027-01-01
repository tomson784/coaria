# 土砂・砕石・岩のシミュレーションの仕組み（スクリーンショット付き）

[English](terrain_materials.md) | 日本語

この文書は、積み上がった原料（土砂・砕石・岩）の掘削・運搬・積込みが、画面の裏でどう計算されているかを説明します。見た目のどの部分が物理で、どの部分が COARIA 独自の簡易モデルで、どの部分が表示だけなのかを、スクリーンショットとコードの場所で示します。

- 対象: すべての説明はコード（`ファイル:関数`）を読んで書きました。既存の文書（[algorithms.ja.md](algorithms.ja.md)、[architecture.ja.md](architecture.ja.md)）は参照しましたが、食い違う場合はコードを優先しています。
- 数値は、断りのない限りコードの既定値です。**暫定**の値（実機・実験と照合していない値）が多くあります。
- 性能の数値は、この文書のために計測していません。既存の計測（[realtime_performance.ja.md](realtime_performance.ja.md)）を引用するときは、条件と「計測値」であることを書きます。
- 図の中の文字は英語です。
- 各図の説明に、**何を示すか**（Genesis の物理 / COARIA のモデル / 表示だけ）と、作り方（コマンド、1 回の実行）を書きます。作り直し方は [§11](#11-図の作り方) にあります。

記号: $\Delta$ はセルの辺（既定 0.1 m）、$A=\Delta^2$ はセル面積、$\varphi$ は安息角、$\rho$ はゆるみ嵩密度、$W$ は道具（バケット・排土板）の幅、$g = 9.81\ \mathrm{m/s^2}$。

## 目次

<!-- toc:start -->
- [0. まとめ: 粒度ごとの表し方](#0-まとめ-粒度ごとの表し方)
- [1. 材料と粒度](#1-材料と粒度)
- [2. 高さ場（T0）](#2-高さ場t0)
  - [2.1 格子](#21-格子)
  - [2.2 体積の台帳](#22-体積の台帳)
  - [2.3 切削（`HeightfieldTerrain.interact`）](#23-切削heightfieldterraininteract)
  - [2.4 容量と道具のモード（`bucket_capacity`、`_driving_into_opening`）](#24-容量と道具のモードbucket_capacity_driving_into_opening)
  - [2.5 押し出し（`_push_ahead`）](#25-押し出し_push_ahead)
  - [2.6 こぼれ（`interact` の後半）](#26-こぼれinteract-の後半)
  - [2.7 安息角の緩和（`relax`、`relax_local`）](#27-安息角の緩和relaxrelax_local)
  - [2.8 反力（`_reaction`）](#28-反力_reaction)
- [3. Genesis との結合（何が衝突物か）](#3-genesis-との結合何が衝突物か)
- [4. 剛体粒プール（T1、全材料の既定）](#4-剛体粒プールt1全材料の既定)
- [5. ベルトコンベヤ](#5-ベルトコンベヤ)
- [6. ダンプトラックの荷台](#6-ダンプトラックの荷台)
- [7. 描画](#7-描画)
- [8. 周期とコスト](#8-周期とコスト)
- [9. 計算していないこと・限界](#9-計算していないこと限界)
- [10. コードの場所の一覧](#10-コードの場所の一覧)
- [11. 図の作り方](#11-図の作り方)
<!-- toc:end -->

---

## 0. まとめ: 粒度ごとの表し方

原料は「粒の集まり」としては計算していません。表現は次の 3 層と、荷台用の小さな高さ場に分かれます。

| 層 | 何か | 計算するもの | 物理エンジン | 台帳（体積の保存） | コード |
|---|---|---|---|---|---|
| **T0 高さ場** | 0.1 m 格子の各セルに高さを 1 つ持つ | 切削・積載・押し出し・こぼれ・安息角の緩和・簡易反力 | 使わない（NumPy だけ） | **ただ 1 つの持ち主** | `terrain/heightfield.py:HeightfieldTerrain` |
| **T1 剛体粒プール**（genesis_wl・fleet・run_site.py の既定） | 凸多面体の剛体（最大 60 個）。土砂は土塊、砕石は角ばった粒、粗い岩は岩 | 落下・転がり・粒どうし/バケット/地面の接触。土砂は粒どうしの粘着と粘性（COARIA が力として加える） | **Genesis の剛体** | 飛んでいる間だけ `dynamic_volume` で持つ | `backends/parts/grain_pool.py:GrainPool`、`terrain/grain_cohesion.py` |
| **表示だけ** | 地表と積載の岩、コンベヤ上と落下流の岩、背景の山、採石場の壁（fleet では壁・床の高さの場が別に衝突用の地面になる、下記） | なし（見た目だけ） | 使わない（debug mesh） | 関与しない | `backends/wl_visuals.py`、`backends/parts/conveyor.py:ConveyorFlow`、`backends/scene_assets.py` |
| 荷台の積荷 | 荷台の座標系の小さな T0 高さ場 | 積込み・緩和・排出 | 使わない（fleet ではトラックの質量に反映） | 地面とは別の台帳 | `terrain/vessel.py:VesselLoad` |

**剛体粒プールは、`Material.grain`（`GrainSpec`）を持つ全材料（soil・crushed_stone・coarse_rock）で既定です**（`GenesisWLConfig.grain_pool=None` → 60、`grain_pool=0` / `--grains 0` で T0 だけ。粒子モード `--granular mpm|pbd` のときは自動で 0）。プールを持つときは、粒が入れるようにバケットを中空（板）にします。**地表と積載の表示用の石は別で、`display_stone_diameter` を持つ材料（coarse_rock）だけ**です（`wl_visuals.py:WLVisuals.rocky`）。剛体粒を作るのはホイールローダーの Genesis バックエンド（`genesis_wl`）と、複数台の `genesis_fleet.py`（`FleetConfig.grain_pool`、`run_fleet.py --grains`。2 つの道具で 1 つのプールを共有）です。`genesis_site.py` のバックホウ（油圧ショベル）・ドーザ・ダンプトラックもプールを持ちます。`run_site.py --grains` の既定は自動（60）で、ライブラリの既定の `SiteConfig.grain_pool` は 0 です（§4）。`MachineScene`（`run_scene.py`）は、指定したときだけプールを持ちます。`--grains` と `MachineSceneConfig.grain_pool` の既定は 0 です（§4）。

ベルトコンベヤの上を流れる大きめの粒は、材料とは無関係な**表示だけ**の岩です。台帳上は「0.25 m³/s のスカラーの流量」を落下点に足しているだけです（§5）。

背景の採石場の壁・床（`scene_assets.quarry_pit_field`、river の場は `river_pit_field`）のメッシュは表示だけですが、**fleet では同じ高さの場を 1.5 m 格子に写した非表示の `gs.morphs.Terrain` が、トラックの衝突用の地面になります**（`genesis_fleet.py:add_quarry_collision`、`scenery=True` のとき。§3）。台帳を持つ T0 の山はこれとは別で、衝突体ではありません。車輪と履帯は、その高さに合わせて動く支持の箱と板を通して山に乗ります。

![材料の表現の選び方](images/terrain_materials/material_layers.png)

*図 0-1（模式図、コードから作成）: 材料の表現の選び方。genesis_wl と fleet では全材料で Genesis の剛体粒プール（最大 60 個、fleet は 2 つの道具で共有）が既定で加わる。`grain_pool=0`（`--grains 0`）または粒子モードでは T0 だけ。表示用の石は display_stone_diameter を持つ coarse_rock だけ。site（`run_site.py`）も同じ規則（ライブラリの既定の `SiteConfig.grain_pool` は 0）。コンベヤの岩は材料と無関係な表示だけのもの。色: 青 = COARIA の台帳モデル、橙 = Genesis の剛体物理、灰の破線 = 表示だけ。*

![マゼンタの印が剛体粒](images/terrain_materials/rocks_marked.jpg)

*図 0-2（Genesis の画面、cad_wl・coarse_rock、CAD のプラント、1 回の実行）: 左は通常の画像、右は同じ tick をもう一度描き、活性な GrainPool の岩に半透明のマゼンタの球（半径 r + 0.03 m）を重ねたもの。上は dump の始め（t = 14.05 s、傾けたバケットの中に活性な岩 60 個）、下は dump の途中（t = 14.85 s、落下中の岩 60 個）。この実行では crowd から reverse までの活性な岩は 14 個以下で、バケットと山に隠れて見えないので、dump の 2 時刻を選んだ。**マゼンタの印が付いた岩だけが Genesis の剛体**（最大 60 個、ρ 2650）。印のない地表・山の岩はすべて表示用のインスタンスで、物理にも台帳にも関与しない。剛体岩は着地・静止すると消え、その体積が高さ場に戻る。印は描画のためだけの debug mesh で、衝突物ではなく、シミュレーションを変えない（`terrain_materials_shots.py rocks`）。*

---

## 1. 材料と粒度

材料は `terrain/heightfield.py:Material`（frozen dataclass）で、フィールドは `name`、`density`（kg/m³、ゆるみ嵩密度、暫定）、`repose_angle_deg`、`cut_resistance`（N/m²）、`fill_resistance`（N/m³）、`color`、`display_stone_diameter`（表示用の石の (min, max) m または None）、`porosity`（既定 0.4）、`grain`（剛体粒プールの `GrainSpec` または None）、`strength`（`SoilStrength`。掘削抵抗 `wedge` の摩擦角と粘着力。または None）、`firm`（`FirmSoil`。掘る前の固い土。または None）、`grip`（`GripValues`。`--ground-grip soil` で使う車輪と履帯の摩擦。または None）です。**含水と粒度分布のフィールドはありません。** 高さ場の斜面には粘着がありません。剛体粒どうしの結合には、別の値があります（`GrainSpec.cohesion`、§4）。

既定の 3 材料（`heightfield.py:MATERIALS`。コメントには「illustrative values」とある）:

| name | density [kg/m³] | 安息角 φ | cut_resistance [N/m²] | fill_resistance [N/m³] | display_stone_diameter [m] | porosity | 段差の上限 tan φ·Δ | Kp = (1+sinφ)/(1−sinφ) |
|---|---|---|---|---|---|---|---|---|
| soil | 1600 | 34° | 40e3 | 8e3 | None | 0.4 | 0.0675 m | 3.54 |
| crushed_stone | 1700 | 40° | 70e3 | 12e3 | None | 0.4 | 0.0839 m | 4.60 |
| coarse_rock | 1750 | 42° | 110e3 | 15e3 | (0.10, 0.20) | 0.42 | 0.0900 m | 5.04 |

- 「river gravel」のような材料はありません。fleet の river の場（`scene_assets._RIVER_PILES`）の砂・豆砂利・玉石は、背景の山の**色**の違いだけです。
- 材料の検査は `terrain/protocol.py:validate_material`（安息角 0〜80°、porosity は [0, 1)、0 < d_min ≤ d_max）、追加は `register_material` です。登録は同じプロセスの中だけで有効で、非同期の描画ワーカーのプロセスからは見えません。
- `Material.porosity` は、検査（`validate_material`）と保存（`terrain/protocol.py`）にしか使われません。剛体粒 1 個が台帳の何 m³ に当たるかの換算は `GrainSpec.porosity` を使います（§4。coarse_rock では両方 0.42）。`Material.porosity` を変えても動きは変わりません。

剛体粒の `GrainSpec`（`heightfield.py`、検査は `protocol.validate_grain`。値は暫定、未校正）:

| material | 直径 [m] | 形 | 粒の剛体の密度 [kg/m³] | 粒 1 個の台帳の嵩体積 | 摩擦 | 粘着 cohesion [Pa] / 範囲 [m] / 粘性減衰率 [1/s] |
|---|---|---|---|---|---|---|
| soil | 0.06–0.12 | 土塊（`clod`、丸く少し平たい） | 1600（= 嵩密度。土塊は嵩の土） | 凸包の体積 V_hull | 0.8 | 4000 / 0.02 / 10（見た目で決めた値） |
| crushed_stone | 0.06–0.10 | 角ばった粒（`angular`） | 2833 = 1700 / (1 − 0.4) | V_hull / (1 − 0.4) | 0.9 | 0 / – / 0（乾いた粒） |
| coarse_rock | 0.10–0.20 | 岩（`angular`） | 2650 | 0.55 · 4/3 π r³ / (1 − 0.42)（coarse_rock だけの近似） | 0.9 | 0 / – / 0 |

- 直径の下限は 6 cm（`MIN_GRAIN_DIAMETER`）。バケットの板の厚さ 5 cm と substep 5 ms から、これより小さい粒は板をすり抜けるおそれがあります。
- soil と crushed_stone では、剛体の質量 = 台帳の質量（嵩体積 × 嵩密度）です。coarse_rock は剛体の密度 ρ 2650 と 0.55 の近似を使うので、比は 0.66 です（図 4-1）。

![3 材料のパラメータ](images/terrain_materials/materials_params.png)

*図 1-1（COARIA のモデルのパラメータ、`MATERIALS` を読んで作図）: 3 材料のパラメータ（暫定値、未校正）。Kp は安息角を内部摩擦角とみなして計算する（`_reaction` と同じ）。`strength` と `firm` は図にない（`terrain_materials.py params`）。*

![同じカメラで見た 3 材料](images/terrain_materials/materials_side_by_side.jpg)

*図 1-2（Genesis の画面、cad_wl、CAD のプラント、closeup カメラ、balanced、3 回の実行）: 上から soil（t = 6.95 s）、crushed_stone（t = 7.15 s）、coarse_rock（t = 7.05 s）。どれも crowd の段階が始まってから 0.6 s 後（材料で抵抗が違うので crowd の開始時刻が少し違い、「ほぼ同じ場面」の比較）。違いは材料の色と表示のパラメータ（色のノイズの強さ）、安息角による山の傾きだけ。**地表の岩が描かれるのは coarse_rock だけで、これは表示用のインスタンス**（§7）。土砂・砕石は高さ場の面だけで描いている（`terrain_materials_shots.py materials`）。*

---

## 2. 高さ場（T0）

### 2.1 格子

`HeightfieldTerrain.__init__` は `height[i, j]`（現在の表面）と `base[i, j]`（掘れない底）を float64 の (nx, ny) 配列で持ちます。セル中心は $x = x_0 + (i + 0.5)\Delta$ です。1 列に高さが 1 つなので、**オーバーハング（えぐれ）は表せません**。

| バックエンド | 大きさ | セル | 格子 | 山 |
|---|---|---|---|---|
| genesis_wl（`GenesisWLConfig`） | 24 × 20 m、原点 (−4, −10) | 0.1 m | 240 × 200 = 48,000 | 中心 (13, 0)、半径 4.5、高さ 2.2、頂部半径 0.8、長さ 3.0 の尾根 |
| fleet（`FleetConfig`） | 36 × 54 m、原点 (−12, −44) | 0.2 m | 180 × 270 = 48,600 | 掘削機とローダーの山（機種ごとの配置） |
| site（`site_scenarios.build_scenario`） | シナリオごと（例: cad_backhoe は 10 × 10 m） | 0.1 m | — | シナリオごと |

山は `add_pile` で作ります（円錐台、または y 方向に伸びた尾根、`height = max(height, base + h)`）。高さの読み出し `heights_at` は最近傍のセルで、格子の外では平らな地面の高さ（`ground_level`。`base` の平均。`open_ground` で一部を下げたときは、下げる前の高さ）を返します。`base` は書き込み禁止の配列で、変えるときは新しい配列を代入します（その場の書き換えは `ValueError`）。

`open_ground` は、平らな地面の長方形の範囲を掘れるようにします。そこの `base` を下げ、`height` は変えません（[manual.ja.md](manual.ja.md) 6.7節）。Genesis の地面の平面は z = 0 のままで、機械は穴の上でもその上に立ちます。`enter_pits`（`--pit-entry`）の後は、穴の中へ下ります（[algorithms.ja.md](algorithms.ja.md) §1.13）。

![高さ場のセルとバケットの外形](images/terrain_materials/heightfield_grid.jpg)

*図 2-1（Genesis の画面 + デバッグ表示、cad_wl・soil、CAD のプラント、固定カメラ、1 回の実行、t = 7.30 s = crowd + 1.0 s）: 左右ではなく上下で同じ時刻を比べている。上は通常の表示、下は同じ tick を、刃先の周り 3.2 × 3.6 m の高さ場の各セル（0.1 m）を柱（上端 = h + 0.05 m）で描き直したもの。灰 = 変化なし、橙 = 開始時より低い、緑 = 高い、赤 = 直前の制御周期で削られた列（図の左下に色の凡例）。半透明の角柱は `interact()` が使うバケットの外形（profile_xz を幅 W だけ押し出したもの）。**原料は列ごとの高さ 1 つだけで持っている**。外形と重なった列が削られ、積みきれない分は前方へ押し出されて盛り上がる（緑）。柱と角柱は描画のためだけの debug mesh（`terrain_materials_shots.py grid`）。*

### 2.2 体積の台帳

台帳は体積で持ちます（`heightfield.py` のモジュールの docstring、`total_volume`）。

$$
V_\text{total} = A\sum_{i,j}(h_{ij}-b_{ij}) + V_\text{payload} + V_\text{dynamic} + V_\text{outside}
$$

- 地面の項（`ground_volume`）は、固い土があるときは、ふくらみの分を足します（[algorithms.ja.md](algorithms.ja.md) §1.12）。
- `payload_volume`: 道具（バケット）に入っている体積。**スカラー 1 つ**で、バケットの中の形は持ちません（形は表示のときに `fill_polygon` で作る、§7）。
- `dynamic_volume`: 飛んでいる剛体粒が持っている体積（§4）。
- `outside_volume`: 格子の外へ `_deposit` された体積（黙って消えないようにする）。
- 不変条件（`terrain/protocol.py:ledger_errors`）: 相対誤差 1e-9 以内の保存、h ≥ base、値が有限、payload・outside ≥ 0、dynamic ≥ −1e-9。
- 質量は体積 × `density`（`payload_mass`）。coarse_rock の剛体の岩の質量とは一致させていません（soil・crushed_stone の剛体粒は一致、§4）。
- 荷台の積荷（§6）は別の台帳です。コンベヤの供給は台帳の外からの流入として `fed_volume` に数えます（§5）。

![体積の台帳の流れ](images/terrain_materials/ledger_flow.png)

*図 2-2（模式図、コードから作成）: 体積の台帳の流れ。地面・バケット積載・飛行中の剛体粒・格子外の和を `HeightfieldTerrain.total_volume()` で保存する（相対誤差 1e-9）。矢印には、移す関数と 1 回あたりの上限（cut_sink は切削量の 0.5 倍まで・0.6 個/tick、こぼれは 4 m³/s·dt まで、spill_sink は 1 回 4 個まで、など）を書いた。荷台は別の台帳、コンベヤの供給は台帳の外からの流入（`terrain_materials.py ledger_flow`）。*

### 2.3 切削（`HeightfieldTerrain.interact`）

各道具について、物理の 1 tick（10 ms）に 1 回呼ばれます。

1. 道具の外形は、凸の多角形 `profile_xz` を幅 $W$ だけ押し出した角柱です（`BucketGeometry`）。profile の各頂点を幅の両端（±W/2）に置いた点（2 × 頂点数、cad_wl は 19 頂点で 38 点）の AABB に入る列を走査します。
2. 列ごとに、鉛直線と外形の交差区間 $[t_\text{lo}, t_\text{hi}]$ を、多角形の辺ごとの半平面で切って求めます。幅方向の判定は $|y_b| \le W/2$ で、**ロールは小さいと仮定**しています。
3. `hit = inside_w & (t_hi > t_lo) & (h > t_lo)` の列は、`new_h = max(t_lo, base)` に下げられます。**外形の上端 $t_\text{hi}$ より上にある材料も、その列ごと全部取り除かれます**（外形の下面より上を全部取る）。
4. 取り除いた体積 $dV = A\sum \text{removed}$。バケット（`drive` / `attitude`）では、まず `_opening_share` で、開口から入った分と外面が押した分（`displaced`）に分けます。外面が押した分は $dV$ から除きます。満杯（98 % 以上）のバケットでは分けないので、ここで除く分はありません（[algorithms.ja.md](algorithms.ja.md) §1.5）。`cut_sink`（剛体粒プール、§4）があれば、次にその分を差し引きます。
5. 残りは $\min(dV, \text{capacity} - V_\text{payload})$ を積載に入れ、それでも残る分は `_push_ahead`（§2.5）に回します。外面が押した分（`displaced`）は `_shove` で押し出します。ブレードが主に下向きに、または長さ方向に動いているとき（`_blade_off_axis`）は、残りを `_push_ahead` ではなく `_shove` で置きます（[algorithms.ja.md §1.5](algorithms.ja.md)）。
6. 積載が容量の 98 % 以上のとき、外面が押し出している間（`displaced`）、その後バケットが 0.05 m/s 未満のまま（`shove_hold`）の間は、足跡の列を `blocked` にし、その列には緩和の流束を流しません（満杯のバケットが占めている場所に土が流れ込み、毎 tick 削られて押し出される循環を防ぐ）。押し出しによる分は、満杯でなければ `shove_blocked` にも入れ、格子全体の `relax()` でも外します。

道具の速度は刃先位置の差分 ÷ dt です（`parts/tool.py:tool_pose`。`genesis_wl.py:_update_bucket_state`、`site_unit.py:SiteUnit.track_tool`、`parts/loader_kinematics.py:KinematicLoader.tick`、`fleet_physical.py:PhysicalLoader.tick` が呼ぶ）。

![1 回の interact で起こること](images/terrain_materials/column_cut.png)

*図 2-3（COARIA のモデル、実際の `interact()` を 1 回呼んだ結果）: cad_wl のバケットを、genesis_wl の既定の山の中へ一度に置いた**説明用の配置**（curl −0.05 rad）。実際の掘削では刃先が少しずつ進むので、1 回でこれほどの量は動かない。(a) 空のバケット: 取り除き 6.77 m³ → 積載 3.99 m³（= 容量）、押し出し 2.78 m³。(b) 3 m³ 入ったバケット: 積載 +0.99 m³、押し出し 5.78 m³。y = 0 の断面では、外形の下面より上が、外形の上端より高い材料も含めて列ごと取り除かれる。(c) は (b) の平面図（0.1 m のセル）で、押し出された分は前方と側方に積まれる（`terrain_materials.py column_cut`）。*

### 2.4 容量と道具のモード（`bucket_capacity`、`_driving_into_opening`）

- **struck**: 外形を世界の鉛直方向へ射影し、刃先とリップの低い方の高さより下で切り取った面積 × $W$。
- **heap**: $W \cdot \text{span}^2/4 \cdot \tan\varphi \cdot \text{heap\_factor}$（span は自由表面の長さ）。free = struck + heap。
- **confined**: 開口の前 0.25 m の地形の高さ（幅方向 5 点の中央値、`front_level`）より下を切り取った面積 × $W$。山に埋まっているときは max(free, confined) を使い、こぼしません（`buried`）。
- 道具のモード（`BucketGeometry.mode`）:
  - `attitude`（ホイールローダー）: 上の式のとおり。
  - `drive`（バックホウ）: 開口の方向へ 0.05 m/s 以上、開口の法線から 60° 以内で動いているときは、容量は struck 以上。
  - `push`（ドーザ）: 容量 0。切削した分はすべて押し出し。
  - `drive` / `attitude` 共通: 開口から入った分だけがバケットに入り、外面（底・背・天板・側板）が押した分は押し出し（`displaced`、[algorithms.md §1.5](algorithms.ja.md)）。

| 道具 | W | struck 容量（profile の面積 × W） | mode |
|---|---|---|---|
| cad_wl | 2.75 m | 3.99 m³ | attitude |
| cad_backhoe | 0.36 m | 0.149 m³ | drive |
| cad_dozer | 3.36 m | 1.27 m³ | push（side_spill_cost 10） |

道具の定義は `robots/wheel_loader.py:MODELS`、`robots/site_machines.py:_cad_specs` にあります。容量と姿勢の関係の図は [algorithms.md の capacity_vs_pitch.png、tool_modes.png](algorithms.ja.md) を参照してください（重複を避けて、ここでは作り直していません）。

### 2.5 押し出し（`_push_ahead`）

容量を超えて切った体積 $V$ は、刃先の前に安息角の形で積みます。

- 刃先の線分からの距離 $d$（横方向は `side_spill_cost` 倍）を使って、$c = h + \tan\varphi \cdot d$ を作ります。
- 「水位」$L$ を $\sum \max(L - c, 0)\,A = V$ となるように厳密に解き、新しい高さを $\max(h, L - \tan\varphi \cdot d)$ にします。
- 到達距離は 3 m（+ W/2）、足跡の中には置きません。刃先より前（s > 0）のほか、刃先の 0.3 m 後ろまでは道具の側方（幅の外、w > 0）にも置きます（`(s_ > -0.3) & ((s_ > 0) | (w_ > 0))`）。push モードでは中央が高い三日月形にするため $d$ に $0.25\,W u^2$ を足します。attitude 以外では、水平の速さが 0.05 m/s を超えるときだけ押す向きを移動方向にします。
- 丸め誤差は need/tot の比で補正し、台帳を厳密に保ちます。

図 2-3 の平面図の「pushed」のセルが、この結果です。

### 2.6 こぼれ（`interact` の後半）

埋まっておらず $V_\text{payload} > \text{capacity}$ のとき、$\min(\text{excess}, 4\ \mathrm{m^3/s}\cdot dt)$ を外へ出します。先に `spill_sink`（荷台・剛体粒）に渡し、残りは安息角の山として地形に置きます（`_deposit_heap`）。置く元の線分は、刃先に沿って中心から左右に $\max(W/2 - 0.2, 0)$ の範囲です。`side_pour` を持つバケットが横に傾いているとき（バケットの y 軸の鉛直成分が 0.1 を超える）は、低い側の側板に沿った線分から置きます。放土（dump）もこの仕組みです。積載を傾けて容量を下げると、その分がこぼれます。

### 2.7 安息角の緩和（`relax`、`relax_local`）

隣り合う 4 近傍のセルの段差が $\tan\varphi\cdot\Delta$ を超えた分を、少しずつ低い方へ流します。これは `--relaxation axis` です。既定の `isotropic` は、代わりに勾配の大きさを比べるので、どの向きでも同じ角度になります（[algorithms.ja.md](algorithms.ja.md) §1.8）。

$$
\text{flux} = \operatorname{sign}(\Delta h)\cdot\max(|\Delta h| - \tan\varphi\,\Delta,\ 0)\cdot\text{rate}
$$

- x 方向、y 方向の順に処理します。流束は流れ出す側の $(h - b)$ の半分までに制限し、base より下は掘りません。質量は保存されます。
- `window` を指定すると流束はその内側だけで動き、`blocked` の列は交換しません。
- 呼ばれ方:
  - **局所**（`relax_local`）: 切削・押し出し・こぼれがあった tick に、刃先の ±3 m で最大 12 反復、rate 0.4、段差の超過が 5 mm 未満で打ち切り（`parts/tool.py:tool_step`。道具のある機械はどれも tick ごとに呼ぶ）。
  - **全体**（`relax`）: 格子全体を 2 反復、rate 0.25。20 Hz（genesis_wl は `terrain_hz`、site と fleet は `physics_hz // 20` tick ごと）。結果は格子の全セルを計算したときと同じですが、計算するのは動きうる範囲だけです（2048 セル以上の格子）。段差が安息角を超える隣り合う 2 セル、または `base` より低いセル（NaN も含む）を探し、そこから掃引の回数（2 反復 × 2 軸 = 4）だけ広げた互いに重ならない窓にだけ緩和をかけます。1 回の掃引で影響が広がるのは 1 セルなので、窓の外は全セルの計算でも変わりません。高さは全セルの計算とビット単位で同じで、返す移動量だけは足す順番が変わるため最後の桁が違うことがあります（相対 1e-16 程度）。

![安息角緩和の収束形](images/terrain_materials/relax_materials.png)

*図 2-4（COARIA のモデル、`axis`、実際の `relax()` を収束まで繰り返した結果）: 0.8 × 0.8 m、高さ 1.5 m の柱を 3 材料で緩和（152〜177 回の呼び出しで収束）。軸方向の傾きは tan φ（0.675、0.840、0.901）になるが、**対角方向は約 √2 倍急**（0.95、1.19、1.27）で、平面形はひし形（|x|+|y| = 一定）になる。4 近傍の x・y 方向の段差だけを制限するため。体積の相対変化は 1.2e-16 以下（`terrain_materials.py relax`）。*

### 2.8 反力（`_reaction`）

刃先の速度 $\mathbf v$ と、低域フィルタ（τ = 0.1 s、深さの上限 1.5 m）をかけた切削深さ $d_f$ から、暫定の力を出します。これはモデル `simple` の式です。モデル `wedge` は [algorithms.ja.md](algorithms.ja.md) §1.9 にあります。

- 切削抵抗（$d_f > 10^{-4}$ のとき）:
  $\mathbf F_\text{cut} = -(c_\text{cut} W d_f + c_\text{fill} V_\text{payload})\,\mathbf v/\sqrt{|\mathbf v|^2 + 0.05^2}$
- 受働土圧（Rankine。満杯で埋まったバケットを山に押し込んだとき、および push モード（ドーザ）では毎 tick）: $0.5\,K_p\,\rho g H_s^2 W$、水平方向の動きに逆向き。$H_s$ は前面の高さ − 刃先の高さで、0〜開口の高さに制限し、τ 0.1 s でフィルタします。$K_p$ は安息角を内部摩擦角とみなした値です。
- 積載の重さ: $F_z \mathrel{-}= V_\text{payload}\rho g$。

この力がどこへ行くかは §3 にあります（**機体に作用させるのは動力学的な型だけ**）。

![簡易反力の各項](images/terrain_materials/reaction_terms.png)

*図 2-5（COARIA のモデル、実際の `_reaction()` を定常（dt = 0.1 s でフィルタが 1 回で入力に達する）で呼んだ結果、cad_wl W = 2.75 m）: 左: 切削深さに対する切削抵抗（破線は積載 = struck 容量のとき。fill の項は d_f > 1e-4 のときだけ効く）。中: Hs（開口の高さ 1.73 m まで）に対する受働土圧。右: 積載の重さ。250 kN の線は genesis_wl の上限 `max_terrain_force`。**値は暫定・未校正**（`terrain_materials.py reaction`）。*

---

## 3. Genesis との結合（何が衝突物か）

T0 高さ場は NumPy の配列で、**Genesis の衝突体ではありません**。Genesis の剛体（機体・トラック・岩）が山に触れるようにする仕組みは、バックエンドごとに次のとおりです。genesis_wl の列は、既定の動力学的な型です。

| | genesis_wl（ホイールローダー） | site（バックホウ・ドーザ・ダンプトラック） | fleet（複数台） |
|---|---|---|---|
| 機体の動き | Genesis の剛体（駆動・油圧のモデル） | 動力学的な型（既定）: Genesis の剛体（`site_physical`）。運動学的な型: 指令から姿勢を決めて置く（`collision=False`） | 動力学的な型（既定）: 掘削機・ローダーも Genesis の剛体。運動学的な型: 掘削機・ローダーは運動学的に動かす。**ダンプはどちらの型でも Genesis の剛体** |
| 地面 | 剛体のシーンの `gs.morphs.Plane`（z = 0）。**常に衝突あり**で、描かない。scenery=False のときは、描画のシーンに見える `Plane` が別にある | 運動学的な型の機体: なし（`SiteUnit.place_base` で高さ場の上に置く）。動力学的な型の機体、剛体粒、粒子: `gs.morphs.Plane`（z = 0） | scenery=True（既定）: `add_quarry_collision` で背景と同じ場の静的な `gs.morphs.Terrain`（水平 1.5 m 格子、鉛直 0.01 m、±75 m、非表示）。scenery=False: `gs.morphs.Plane()` |
| T0 の山との接触 | **車輪の支持の箱だけ**（下記） | 運動学的な型: なし（姿勢を高さ場に合わせるだけ）。動力学的な型: 車輪ごとの支持の箱（ダンプトラック）か、履帯ごとの支持の板（バックホウ）だけ。cad_dozer は支持の板を使わず、ローラーは地面の Plane に乗る | 運動学的な型: 掘削機とローダーはなし（`place_base` と `place` で高さ場に合わせる）。動力学的な型: 掘削機の履帯の支持の板と、ローダーの車輪の支持の箱。どちらの型でも、ダンプの車輪ごとに支持の箱がある |
| 反力を機体に作用 | **する**（`apply_links_external_wrench`） | 運動学的な型: しない（計算して記録だけ）。動力学的な型: **する**（切削の分は動きを妨げる向きだけ。`site_physical.py:tool_reaction`。ダンプトラックは道具がないのでなし） | 運動学的な型: しない（計算して記録だけ）。動力学的な型: 掘削機とローダーに**する**（site と同じ `tool_reaction`） |
| 剛体粒 | 全材料で既定 最大 60 個（`grain_pool=0` でなし） | `run_site.py` では全材料で既定 最大 60 個（ライブラリの既定の `SiteConfig.grain_pool` は 0）。粒は地面の Plane と道具の代理に当たる（§4） | 全材料で既定 最大 60 個を 2 つの道具で共有（`grain_pool=0` でなし、粒子のときは 0）。道具は非表示の代理（`ToolProxy`）で粒に当たる。動力学的な型のローダーは代理を使わず、中空のバケット自身が当たる |

- **車輪の支持**（`parts/loader_dynamics.py:LoaderBody.support`。`genesis_wl.py:_update_support` が物理の毎 tick に呼ぶ）: 非表示の固定の箱（2.0 × 0.8 × 1.0 m）が 4 個あります（`wl_scene.py:LoaderMember.add_body`）。車輪ごとに前後 ±0.9 m（9 点）× 横 ±0.25 m（3 点）の高さを取り、横方向の最大を取ってから最小二乗の直線を当て、最も高い列が下に収まるまで持ち上げます（傾きは arctan(±0.9) で制限）。その面を箱の上面にし、山がないとき（h_max ≤ `ground_level` + 0.03 m）は箱を (−120 − 3k, 30, −2) へ退避します。接地と摩擦は Genesis が解きます。計算は 4 輪まとめて `parts/wheel_support.py:wheel_support_poses` で行います（[algorithms.ja.md](algorithms.ja.md) §3）。
- **反力の作用**（`simple`、`genesis_wl.py:_terrain_tick`）: |F| が 250 kN を超えたら全体を同じ比率で縮め、切削の分は刃先に、重さは profile の頂点の平均（面積の重心ではない）に置いて、力とトルクをバケットのリンクに加えます。
- **共有の地形**（fleet）: 1 つの高さ場を掘削機とローダーで共有し、`_ToolSlot` が道具ごとに payload・フィルタ・blocked と押し出しの状態（sweep_dir・shove_hold・shove_blocked・blade_v）を入れ替えます（ほかの道具の shove_blocked は `other_blocked` として全体の relax が外します）（`parts/tool.py:_ToolSlot.swap_in/swap_out`）。

![車輪の下の支持の箱](images/algorithms/wheel_support_boxes.jpg)

*図 3-1（既存の Genesis の画面、[algorithms.ja.md](algorithms.ja.md) から再掲）: 各車輪の下で高さ場に合わせて動かす非表示の箱（4 個、撮影用に表示）。**genesis_wl で山が Genesis の衝突体として働くのはこの箱だけ**。*

![表示だけの背景と台帳を持つ山](images/terrain_materials/scenery_vs_ledger.jpg)

*図 3-2（Genesis の画面、cad_wl・soil、CAD のプラント、overview カメラ、balanced、2 回の実行、どちらも t = 6.25 s）: 上は scenery=True、下は scenery=False。採石場の壁、背景の山、プラントは**表示だけのメッシュ**で、消すと Genesis のチェッカー模様の Plane と手前の T0 の山だけが残る。衝突用の地面は、両方の実行とも描かれない別の Plane。掘削の対象として台帳を持つのは手前の T0 の山だけ。右下の枠は赤枠の部分の 2.2 倍の拡大（`terrain_materials_shots.py scenery`）。genesis_wl では背景の場は衝突体にならない（衝突用の地面にするのは fleet の `add_quarry_collision` だけ）。*

---

## 4. 剛体粒プール（T1、全材料の既定）

`backends/parts/grain_pool.py:GrainPool`。**genesis_wl で、`Material.grain` を持つ全材料のときに既定で**作られます（`resolve_grain_pool`）。`grain_pool=0`（`--grains 0`）で T0 だけ、粒子モードでは自動で 0、粒子モードとプールの明示の併用はエラーです。非同期の描画ワーカーも、表示のために同じプールを作ります（`wl_render_worker.py`。解決済みの cfg を受け取る）。

**形と大きさ**（材料ごとの値は §1 の表）
- `scene_assets.grain_mesh(shape, 100 + k)` で凸包を 6 種類作ります。`angular` は `rock_mesh`（ゆがめた icosphere）、`clod` は `clod_mesh`（ゆがみと平たさが小さい丸い土塊）。
- 半径 $r \sim U(d_{\min}/2, d_{\max}/2)$（乱数の seed は `cfg.seed + 11`、`grain_pool_draws`）。個数は `grain_pool`（既定 60）。
- Genesis では `gs.morphs.Mesh(convexify=True)`、`gs.materials.Rigid(rho=GrainSpec.rigid_density, friction=GrainSpec.friction)`。反発係数（剛体どうし）は Genesis 1.5.0 の `Rigid` にないので、パラメータにしていません。

**台帳上の体積**（`GrainSpec.bulk_volume`）
$$
V_\text{grain} = \frac{V_\text{hull}(\text{shape})\, r^3}{1 - \text{porosity}_\text{grain}}
\qquad(\text{coarse\_rock: } \tfrac{\tfrac43\pi r^3\cdot 0.55}{1-0.42})
$$
soil・crushed_stone は剛体の密度を嵩密度 / (1 − porosity) にするので、**剛体の質量 = 台帳の質量**です。coarse_rock は ρ 2650 と 0.55 の近似を使うので一致していません（中央値 0.66）。どちらの場合も、移すときは常に `vol` を使うので、台帳は厳密です。

**粘着と粘性減衰**（`terrain/grain_cohesion.py:cohesion_forces`、`GrainPool.apply_cohesion`、物理の毎 tick）
- Genesis 1.5.0 の剛体には粘着・付着・剛体どうしの粘性のパラメータがありません。そこで、活性な粒どうしの結合の力を COARIA が計算し、`apply_links_external_wrench` で各粒に加えます（その tick の substep の間は一定）。
- 粒 i, j の中心距離 d、同じ体積の球の半径 a（`equivalent_radius`）で、すき間 gap = d − (a_i + a_j)、重み w = clip(1 − gap / range, 0, 1)（接触以下で 1、range で 0）。
  - 粘着: 引力 w · min(cohesion · π R*², 5 g · m*)（R* = a_i a_j /(a_i + a_j)、m* は換算質量）。
  - 粘性減衰（c は粘性減衰率 [1/s]）: w · c · m* ·（相対速度）と、相対的な回転の減衰のトルク w · c · I* ·（相対角速度）（I = 0.4 m a²）。粒ごとに減衰率の和 × dt ≤ 0.5 になるよう、対ごとに縮めます（近くの粒が多くても行き過ぎない）。
  - どの項も対で逆向き・同じ大きさなので、力・トルクの和は 0。
- soil の既定値（cohesion 4000 Pa、range 0.02 m、粘性減衰率 10 1/s）は、土塊が小さな塊を保ち、ビー玉のように転がらないように**見た目で決めた値**で、土の試験とは照合していません。中央の土塊（直径 9 cm）で結合 1 つの最大の引力は土塊の重さと同程度です（図 4-1 右）。crushed_stone と coarse_rock は 0（乾いた粒）。`GenesisWLConfig.grain_cohesion`（`--grain-cohesion`）は倍率で、0 で切れます。`grain_pool=0` ならプールごとありません。
- 粒と道具・地面の付着は入れていません。地面に着いた粒はすぐ高さ場に戻り、バケットの中の粒は 0.8 s で積載に合流するためです。

**生まれ方**（`_spawn`。空いている粒を、体積の上限に収まる個数だけ使い、その体積を `dynamic_volume` に移す）
- `cut_sink`: 切削の tick ごとに `grain_spawn_rate / physics_hz` = 60/100 = 0.6 個を積算し、整数になった分だけ。体積の上限は切削量 × `grain_cut_fraction`（0.5）。バケットの中の剛体粒は最大 `grain_bucket_max`（12）個。開口の刃先から 5〜35 % の位置の少し内側に、速度 0.8·v_bucket + 内向き 0.8 m/s、角速度 N(0, 2) rad/s で置きます。土砂・砕石の粒は 1 個 0.1〜1 L 程度で、切削量（約 0.5〜1 m³/s）よりずっと小さいので、**切削量の大半は高さ場の台帳の積載のまま**です（粒は動きと接触の代表）。
- `spill_sink`: こぼれ 1 回につき最大 4 個、開口の低い側から、バケットの速度 + 外向き 0.8 m/s で出します。トラックがあるときは、`_spill_sink` が荷台の上の分を VesselLoad へ回し、トラックの近く（near）では粒を作りません。

**消え方**（`update`、terrain_hz = 20 Hz）
- **地面に戻す**: `landed`（中心 z − 0.3r が高さ場より下、そこに山がある、バケットの外、vz < 0.5）、`rest`（速さ 0.2 m/s 未満が 0.6 s 以上、バケットの外）、`lost`（z < −1 または 12 s 超）。**粒はその場で消え**、体積を半径 0.25 m で高さ場に `deposit` します。
- **荷台に戻す**: トラックがあるとき、荷台の箱の中（床より上）で止まった・着地した粒は `VesselLoad.add` へ（`_grain_to_bed`。突き抜けた粒と 12 s を過ぎてまだ動いている粒は地面へ）。荷台の中に剛体粒を残すことはしません。
- **積載に戻す**: `settle`（バケットの中、相対速度 < 0.5 m/s、「4 s 超 または 空きが 10 個未満」、かつ 1 s 超。または `grain_settle_time` 0.8 s 以上バケットの中）。
- 戻した粒は退避位置（x = −130〜−116.7 m、y = −8〜−6.6 m（60 個のとき））へ移し、待機中は `EntityVisibility` でカメラ画像に描きません（Genesis 1.5 の内部の API を使う回避策）。
- `stats`: `spawned`、`to_ground`、`to_vessel`、`to_payload` と、すり抜け・引っかかりを見るための `lost_fell`（z < −1）・`lost_age`（12 s 超）。

**衝突**: 粒どうし、中空バケット（外形の辺ごとの板 + 側板、厚さ 0.05 m、`wheel_loader.bucket_plates_xml`）、車体、支持の箱、地面の Plane、トラックの箱との間を Genesis が解きます。**高さ場とは衝突しません**。山の上に落ちた粒は「着地した」という判定で高さ場に吸収されます。

**fleet（複数台、`genesis_fleet.py`）**
- 既定・opt-out・材料ごとの粒・粘着は genesis_wl と同じ（`resolve_pool_size`）。どちらかの道具が粒子（tool `cut`）ならプールは全体で 0。
- 1 つのプール（60 個）をバックホウとローダーで共有します。粒は生まれたときの道具（`GrainPool.owner`）を覚え、発生の端数とバケットの中の上限（12 個）は道具ごとです。持ち主のバケットの中で落ち着いた粒はその道具の積載（`_ToolSlot.payload_volume`）へ、荷台の中で止まった粒はそのトラックの VesselLoad へ、ほかは高さ場へ戻ります。
- 道具の URDF は粒と衝突しないので、粒子モードと同じ非表示の代理（`ToolProxy`、`tool_plates.bucket_plates`）を作り、物理の毎 tick に道具の姿勢で動かします（動力学的な型のホイールローダーには作りません。バケット自身が粒に当たります）。代理は contype `PROXY_MASK`（1<<16）・conaffinity 0、粒は conaffinity 0xFFFF | `PROXY_MASK` で、代理・採石場の衝突用の高さ場（§3）・トラックと当たります。
- 発生の位置は道具の向きによらない規則（`generic_opening`: 開口の弦の内向きの法線に沿って内側）。こぼれは、荷台に入る分を除いたあと、どのトラックの近くでもないときだけ粒にします。
- ローダーの姿勢が 1 tick で 4 m/s 相当を超えて跳ぶとき（縦の傾きの段差）は、そのバケットの中の粒を一緒に動かし（`SceneGrains._carry`）、その tick に生まれる粒の速度に跳びの速度を使いません（`_calm_pose`）。

**site（`genesis_site.py`、`run_site.py`）**
- cad_backhoe・cad_backhoe20・cad_dozer・cad_truck だけ。`run_site.py --grains` の既定は自動（60）、`--grains 0` で T0 だけ、`--granular mpm` では自動で 0。`SiteConfig.grain_pool` のライブラリの既定は 0（外部トピックブリッジなどでヘッドレスに使うため）。
- プールのときだけ、シーンを重力あり・substeps 2 で作って毎 tick step します（既定は CPU）。粒は地面の Plane と道具の代理（バックホウのバケット、ドーザの排土板。fleet と同じ MeshSet の代理）と当たり、T0 の山とは当たりません。
- 出どころ: バックホウは切削とこぼれ・放土（fleet と同じ）、ドーザは排土板が削った量の一部を排土板の前に（`parts/grain_sources.py:blade_grains`）、ダンプは荷台を傾けて後端から流し出す量の一部をリップの後ろに（`pour_grains`）。どれも量の最大 0.5（`grain_cut_fraction`）を粒にし、残りは高さ場のまま。ドーザとダンプの粒は積載にならず、地面・山に戻るだけです。

**名前を付けた機械の場面（`machine_scene.py`、`run_scene.py`）**
- `scene_grains.py:SceneGrains`。既定は 0 個です（`--grains`、`MachineSceneConfig.grain_pool`。`None` なら 60）。
- 1 つのプールをすべての機械で共有します。発生の端数とバケットの中の上限は、機械ごとです。出どころは上と同じです。バケットは切削・こぼれ・放土、ブレードは切削、傾けた荷台は放土から出します（`parts/grain_sources.py`）。種類 `custom` の機械からは出ません。
- 持ち主のバケットの中で落ち着いた粒はその積載へ、どれかの荷台の上で止まった粒はその荷台の荷へ、ほかは高さ場へ戻ります。
- 粒が当たるのは、地面の Plane、動力学的な型の機械の車体、道具です。道具は、油圧ショベルのバケット、ドーザの排土板、運動学的な型のホイールローダーのバケットでは代理を使います。動力学的な型のホイールローダーでは、中空のバケット自身が当たります。運動学的な型の機械の車体と荷台、山とは当たりません。
- 運動学的な型の機械の道具は、粒を地面の下へ押し抜くことがあります。その粒は `lost_fell` に数え、体積は高さ場に戻します。

![剛体粒プールの大きさ](images/terrain_materials/rock_pool_sizes.png)

*図 4-1（式から計算、Genesis は実行していない）: 左: seed 0 + 11 で引いた 60 個の直径の分布（材料ごと）。中: 1 個あたりの台帳の質量（嵩体積 × 嵩密度）と剛体の質量（ρ × メッシュ体積。Genesis が ρ × メッシュ体積で質量を決めると仮定し、読み戻してはいない）。soil と crushed_stone は一致（比 1.00）、coarse_rock は比 0.66（ρ 2650 と 0.55 の近似）。右: soil の土塊 2 個の結合の引力とすき間（`cohesion_forces`）と土塊の重さ（`terrain_materials.py grain_pool`）。*

![coarse_rock の掘削と放土](images/terrain_materials/coarse_rock_closeup.jpg)

*図 4-2（Genesis の画面、cad_wl・coarse_rock、CAD のプラント、closeup カメラ、balanced、1 回の実行。図 0-2 と同じ実行）: 上は crowd（t = 7.05 s）、下は dump（t = 14.55 s）。地表と山の岩は表示用、放土で落ちていく岩は GrainPool の Genesis 剛体（図 0-2 で区別）。大きさの制限（350 KB）に q85 で収めるため、幅 1100 px で保存（`terrain_materials_shots.py rocks`）。*

---

## 5. ベルトコンベヤ

コンベヤ（`backends/parts/conveyor.py`）は cad_truck のシナリオにあります（`site_scenarios.build_scenario` が `ConveyorConfig` を与える）。名前を付けた機械の場面にも置けます（`MachineSceneConfig.conveyor`。`MachineScene.conveyor.on` の間だけ動く）。図も cad_truck で作りました。**fleet にはコンベヤの流れはなく**、`plant="cad"` はプラントのメッシュを表示するだけです（`scene_assets.field_scenery`）。

**設定**（`ConveyorConfig`）: belt_speed 2.0 m/s、flow 0.25 m³/s（暫定）、width 0.9 m。cad_truck では tail/head を CAD のコンベヤの姿勢から決めます。

**台帳**（`backends/parts/conveyor.py:Conveyor.tick`、毎 tick）
- 動いている間（指令の `conveyor_on`）、`vol = flow · dt` を流入として `fed_volume` に数えます（台帳の外からの供給）。
- 落下点 `landing_point`: $p_0 = \text{head} + 0.25u$、$v_0 = \text{belt\_speed}\cdot u$ の放物線（空気抵抗なし）。着地面の高さ（荷台の積荷の表面、または地形）を固定点反復で 3 回更新します。
- 落下点が荷台の中で、床 − 0.5 m より上なら `VesselLoad.add`（半径 0.25 m）、外なら地形に `deposit`（半径 0.4 m）して `spilled_feed` に数えます。
- **ベルトの上の材料の在庫は持ちません**。スイッチを入れた瞬間から一定流量が落下点に届きます。

**表示**（`ConveyorFlow`、すべて見た目だけ）
- ベルト上の岩 260 個: 位置 $s = (kL/260 + \text{belt\_speed}\cdot t) \bmod L$、横に N(0,1)·0.18 m、ベルトから 0.08 m 上。
- 落下流の岩 160 個: `stream_points`（同じ放物線、位相 t·3.1）に乱れを加えたもの。
- 半径は 0.05〜0.09 m の固定の乱数（`ConveyorFlow`）で、**材料の display_stone_diameter とは無関係**（色だけ材料の色）。
- すべて `RockInstancer` の 1 枚の debug mesh で、**剛体でも台帳でもありません**。`conveyor_on` のときだけ描きます。
- コンベヤ本体と尾部の山（`stockpile`、半径 4 m、高さ 2.4 m）も表示だけで、山は減りません。

**荷台を傾けた排出**: 傾けた荷台の積荷は、床の上を後ろへ滑り、鉛直に垂れたあおりの下から出ます（`terrain/bed_flow.py`、[algorithms.ja.md](algorithms.ja.md) §1.11）。出始める傾きと速さは、材料の摩擦角で変わります。出た分は、滑る速さで後ろ端から飛び出して落ちた所の地形に、荷台の幅に広げて deposit し、`relax_local`（±3 m、6 反復）をかけます。

![コンベヤの近景](images/terrain_materials/conveyor_closeup.jpg)

*図 5-1（Genesis の画面、cad_truck、fast、1 回の実行）: 上はベルトを見るカメラ（load + 3 s、t = 18 s）、下は落下点と荷台を見るカメラ（load + 12 s、t ≈ 27 s、荷台 3.0 m³）。**ベルト上と落下流の岩は表示だけ**（`ConveyorFlow`、剛体でも台帳でもない）。台帳では、流量 0.25 m³/s のスカラーを放物線の落下点で荷台（VesselLoad）に足しているだけ。荷台の円錐形の山は VesselLoad の高さ場（`terrain_materials_shots.py conveyor`）。*

![コンベヤの弾道と台帳の時系列](images/terrain_materials/conveyor_ballistics.png)

*図 5-2（COARIA のモデル、`SiteSimulator` を headless で約 67 s 実行、1 回。カメラなしなので Genesis のシーンは作らない）: 上: t = 23.4 s の側面図（y–z）。ベルト、表示用の岩（ベルト上 260、落下流 160、実寸）、空気抵抗なしの放物線、`landing_point`、荷台の断面と VesselLoad の高さ。中: 段階の帯（色の対応は下の段の凡例。approach・load・settle・haul・tip・lower・drive_off・done）。下: fed_volume、荷台の体積、spilled_feed、荷台の傾き。供給 4.00 m³（load 15.4〜31.4 s）、spilled_feed 0、落下点 (2.0, −0.11, 2.00)。46.6 s から傾け、積荷は 49.0 s ごろに出始めて、51.0 s ごろに 99 % が出る（`terrain_materials.py conveyor`）。*

---

## 6. ダンプトラックの荷台

`terrain/vessel.py:VesselLoad` は、荷台の座標系で持つ `HeightfieldTerrain` です（セル 0.1 m、base = 床の高さ）。

- **壁は格子の境界だけ**で表しています。緩和は格子の中だけで流れるので、緩和では積荷は外へ出ません（壁の高さを渡したときは、縁で頭打ちにした分だけが外へ出ます。下の「縁の扱い」）。
- 追加: `add`（半径 0.25 m）、`add_segment`（線分上に 12 点、半径 0.15 m）。
- 重心 `centroid`: 高さで重みを付けた x, y と、z = 床 + 0.5·Σd²/Σd。
- 緩和: genesis_wl は terrain_hz ごとに 3 反復・rate 0.3、fleet は 5 tick ごとに 2 反復・rate 0.3、site のダンプトラックと `MachineScene` は毎 tick 2 反復・rate 0.3。どれも荷台が水平なとき（傾きが 0.02 rad 以下）で、傾けた荷台では下の「傾けたとき」の計算が崩れも扱います。
- 荷台への入り方: こぼれのフック（`genesis_wl._spill_sink`、`FleetScene._spill`、`MachineScene._spill`。どれも `parts/truck_bed.py:spill_into_beds` を呼ぶ）が、刃先の線を幅方向に 16 点に分け、荷台の上にある点の割合をそのまま荷台へ回します。荷台の近くで外れた分は `side_spill` に数えます（地面へ落ちる。`MachineScene` では数えません）。
- 傾けたとき（site のダンプトラックと `MachineScene`、`parts/truck_bed.py:pour_tipped`、`terrain/bed_flow.py:BedFlow`）: 荷が床の上を後ろへ滑り、あおりの下のすき間から地形へ落ちます。式は [algorithms.ja.md](algorithms.ja.md) §1.11 にあります。
- 物理への結合:
  - fleet、`run_site.py`、`MachineScene` の動力学的な型のトラック: `PhysicalSiteTruck.update_payload` が、積荷の質量・重心・慣性を、傾く荷台の Genesis の `payload` リンクに設定します（質量が 50 kg 以上変わったとき、または重心が 5 cm 以上動いたとき）。
  - genesis_wl のトラック: 固定の箱（荷台の側壁は衝突体ではない）。積荷の質量は効きません。
- 描画: `grid_mesh(h + 0.02, mask dh > 0.01)` を荷台の姿勢で置く**上面だけのメッシュ**です（側面はありません）。

**縁の扱い（注意）**: genesis_wl、fleet、`genesis_site`、`MachineScene` のトラックでは、`VesselLoad` に壁の高さ（`DumpTruckSpec.wall_heights`、側壁は `side_height`（cad_truck は 0.72 m））を渡します。緩和のあと、縁のセルを「壁の上端 + 壁の内面までの距離に安息角の傾きを掛けた高さ」で頭打ちにし、超えた分を壁の外の地面に円錐で置きます（`VesselLoad.spill_over_rim`、`genesis_wl._settle_truck_load`。台帳は荷台 → 地形で正確、量は `truck_rim_overflow`）。縁から離れた内側のセルには上限がないので、頂部は側壁より高く残ることがあります。

![荷台の積荷の形](images/terrain_materials/vessel_heap.png)

*図 6-1（COARIA のモデル、図 5-2 と同じ headless の実行、t = 33.0 s、4.00 m³）: VesselLoad の深さの平面図（側壁の高さ 0.72 m の等高線）と、長手・横の断面（縁と壁の線）。頂部は床から 1.30 m で側壁より 0.58 m 高く、221 セルが側壁の高さを超える。壁際のセルは上の「縁の扱い」の上限より低いので、この積み込みでは縁からこぼれない（`terrain_materials.py conveyor`）。*

![2 回積込み後の荷台](images/terrain_materials/vessel_heap.jpg)

*図 6-2（Genesis の画面、cad_wl・crushed_stone・cad_truck の 2 回積込み、CAD のプラント、balanced、1 回の実行、2 回目の back_off + 3 s、t = 71.55 s）: 上は bed カメラ、下は横から低く見るカメラ。荷台 6.85 m³、最も高いセルは縁（床 + 0.72 m、CAD_TRUCK の `side_height`）より 0.61 m 高い（この実行の `truck_load.hf.height` から）。縁で頭打ちにした分は 2 回の積込みで合計 2.02 m³（`truck_rim_overflow`）で、トラックの横の地面に円錐で置かれる（上の図の荷台の左下）。積荷は荷台座標の小さな高さ場で、上面だけを描いている。縁のセルだけを頭打ちにするので、内側の頂部は側壁より高く残る（`terrain_materials_shots.py vessel`）。*

積込みの回数ごとの荷台の形は [algorithms.md の truck_bed_passes.jpg、vessel_load.png](algorithms.ja.md) にもあります。

---

## 7. 描画

描画は台帳にも物理にも影響しません。ただし `scene_assets.py` には物理に使われる関数が 2 つあります。剛体粒の形を作る `rock_mesh` / `clod_mesh`（`grain_mesh`）と、fleet の衝突用の地面（`genesis_fleet.add_quarry_collision` の静的な `gs.morphs.Terrain`、1.5 m 格子）の高さを返す `field_heights`（中身は `quarry_pit_field` / `river_pit_field`、表示のメッシュと同じ場）です。シーンは作り直さず、`scene.draw_debug_mesh` のメッシュを差し替えます。

**地形のメッシュ**（`wl_visuals._terrain_meshes`、`scene_view.SceneView.pose_scene`）
- `scene_assets.TerrainTiles`: 32 × 32 セル（3.2 m）のタイルに分け、高さが 1e-4 m を超えて変わったタイルだけを作り直します。隣のタイルと縁の頂点を共有します（すき間なし）。LOD はありません。
- `scene_assets.grid_mesh`: 1 つの四角形を 2 つの三角形にし、`mask` の頂点に触れる四角形だけを残します。呼ぶ側（`parts/scene_draw.py:terrain_tile_meshes`。`wl_visuals._terrain_meshes`、`SceneView`、`genesis_fleet._render` が使う）が mask = dh > 0.005 m と、z の +0.02 m（床との z-fighting の回避）を与えます。掘れる地面（`--dig-area`）は、いつも描きます。掘る前は床と同じ高さに描き、床はその範囲だけ穴を開けます（`scene_assets.floor_hole`）。
- 頂点色 `rendering/shading.py:terrain_colors`: 材料の色 × (0.78 + 0.3·dh/pile_height + noise·amp)。`terrain_detail`（品質 `balanced`・`camera`。どちらのレンダラーでも）のときは、フラクタルノイズ、傾斜による暗化、凹部の陰、初期の高さからの変化（掘り跡）の色を加えます。dh < 0.05 m では床の色に溶かします。

**表示用の石**（`display_stone_diameter` を持つ coarse_rock のときだけ、`wl_visuals.py`、表示だけ。剛体粒プールの有無とは別）
- 地表の岩 `_terrain_rocks`: 0.2 m 格子にジッタを付けた候補点のうち、h − base 平均 > 0.06 m の点に 12 頂点の岩を置きます。描き直しは 0.2 s に 1 回まで。山の形に追従するだけで、掘っても岩が「取れる」わけではありません。
- 積載の岩 `_draw_payload`: 積荷の山の上面のうち、壁に接しない自由な面に最大 300 個（自由な面 1 m² あたり 30 個まで）。山は積載の断面（`HeightfieldTerrain.fill_polygon`。重力に垂直な自由表面を二分法で求め、あふれる分は丸い山）から作ります。積荷自体は、この山のメッシュ（`parts/scene_draw.py:payload_heap`、`scene_assets.heap_mesh`）を 0.96 倍に縮めた表示です。
- 剛体粒（GrainPool）は Genesis のエンティティとしてそのまま描かれます。soil・crushed_stone には表示用の石がないので、土塊・砕石の剛体粒は着地して高さ場に戻ると、なめらかな面の中に急に消えて見えます。crushed_stone の 6〜10 cm の粒は、実際の C-40 の骨材より大きい代表の粒です。

**更新の頻度**: genesis_wl は revision が変わり、かつカメラの tick（camera_hz 20）のとき（viewer やカメラがないときは terrain_hz）。site は camera_hz のとき。非同期描画では高さを SHM で送り、revision が変わったときだけ送ります（`genesis_wl._snapshot`）。

**レイトレーサ**（`backends/raytrace_mirror.py:RayTraceMirror`、`--renderer raytracer` のとき `render_setup.make_mirror` が作る）: debug mesh ごとに LuisaRender の deformable を 1 つ持ち、色は 64³ 色のパレットテクスチャ（512²）で面ごとに 1 色、更新では頂点と uv だけを書き換えます。隠すときは z = −5000 の退化三角形にします。レイトレースの画面は遅いので新しく撮っていません（既存の [raytrace_compare.jpg](images/raytrace_compare.jpg) を参照）。

![表示の更新範囲と色](images/terrain_materials/tiles_dirty.png)

*図 7-1（表示だけ、CPU で計算、1 回）: genesis_wl の既定の山を crushed_stone で cad_wl が 1 回掘った後。左: 高さの変化と、作り直される 13/56 個のタイル（3.2 m）。中・右: `terrain_colors` の色（detail=False と detail=True）の拡大。色は頂点色で、物理には関与しない。台帳の誤差 0（`terrain_materials.py tiles`）。*

---

## 8. 周期とコスト

genesis_wl の列は、既定の動力学的な型です。site と fleet の列は、型を書いていなければ両方の型に当てはまります。

| 処理 | genesis_wl | site | fleet |
|---|---|---|---|
| Genesis の step | 100 Hz（substeps 2） | 100 Hz（剛体粒（`run_site.py` の既定）か粒子があるとき、または動力学的な型）。それ以外は進めない | 100 Hz（トラック、剛体粒、道具の代理。動力学的な型では掘削機とローダーも） |
| `interact`（切削） | 100 Hz | 100 Hz | 100 Hz（道具ごと） |
| `relax_local` | 変化のあった tick | 同じ | 同じ |
| 全体の `relax` | 20 Hz（terrain_hz） | 20 Hz | 20 Hz（`MachineScene.advance` の中、全部の機械と荷台のあと） |
| 車輪・履帯の支持 | 100 Hz | 動力学的な型: 100 Hz（cad_dozer はなし） | 100 Hz（ダンプ。動力学的な型では掘削機とローダーも） |
| `GrainPool.update` | 20 Hz | 20 Hz（`update_tools`、プールがあるとき） | 20 Hz（`update_tools`、2 つの道具） |
| `GrainPool.apply_cohesion`（soil の粘着・粘性減衰） | 100 Hz（活性な粒が 2 個以上のとき） | 100 Hz（同じ） | 100 Hz（同じ） |
| 道具の代理（`ToolProxy`） | — | 100 Hz（プールまたは粒子のとき。ダンプトラックは粒子のときだけ、荷台の代理） | 100 Hz（プールまたは粒子のとき。動力学的な型では掘削機だけ） |
| 荷台の緩和 | 20 Hz | 100 Hz | 20 Hz |
| 表示メッシュと描画 | camera_hz 20 Hz | camera_hz 20 Hz | 制御周期 20 Hz |

出典: `genesis_wl.py:GenesisWheelLoaderBackend.step`、`machine_scene.py:MachineScene.advance`、`genesis_fleet.py:FleetSimulator.step`。

![1 tick ごとの処理の割り当て](images/terrain_materials/rates_timeline.png)

*図 8-1（模式図、コードの既定値から作成、計測ではない）: 100 Hz の 10 tick（100 ms）に、各処理がどの tick で動くか。site と fleet は、運動学的な型で剛体粒なし（`--grains 0`）の場合。行はコードの実行順（interact、relax_local、全体の relax と荷台の relax、車輪の支持、GrainPool.update、scene.step、表示と描画）。紫の `_update_support` と `GrainPool.update` は Genesis の物理計算ではなく、Genesis の状態を書き換える・読む COARIA のコード（`terrain_materials.py rates`）。*

**コスト（既存の計測値の引用。この文書のためには測っていない）**
- 1 制御ステップの時間の内訳（動力学的な型、地形 T0、表示メッシュの更新、カメラの描画）は [rtf_matrix.ja.md](rtf_matrix.ja.md) §6 にあります（Genesis の CPU バックエンド、640×360）。
- 材料（土質）× セルの比較は [rtf_matrix.ja.md](rtf_matrix.ja.md) §4.5（プール 60 の既定）にあります。
- 剛体粒プールのコスト（プールあり／なし、プールの上限）は [rtf_matrix.ja.md](rtf_matrix.ja.md) §4.3・§4.4（各 1 回の比較）にあります。

---

## 9. 計算していないこと・限界

**手法として持っていないもの**
- 既定の経路に MPM / DEM はありません。MPM（と PBD）は実験の opt-in の局所パッチだけです（`docs/granular_entities.ja.md`）。T1（局所粒子）として既定で使うのは剛体粒プール（全材料。genesis_wl、fleet、`run_site.py`）だけです（`src/coaria/terrain/README.ja.md`）。SPH は Genesis にありますが、COARIA では使いません。
- 粒子どうしの粒状体の流れはありません。あるのは Genesis の剛体粒どうしの接触（最大 60 個）と、soil の粒どうしの粘着・粘性減衰の力（COARIA が加える、見た目で決めた値）だけです。
- 粒度分布・偏析・破砕はありません。剛体粒の大きさは材料ごとの `GrainSpec.diameter` の一様分布、表示用の石は `display_stone_diameter` の有無だけです。
- 高さ場の斜面には粘着力がなく、含水と締固めもありません。粘着は、剛体粒どうしの結合と、掘削抵抗 `wedge` にだけあります。掘ると土がふくらむのは、固い土だけです。固い山（`--pile-soil firm`、[algorithms.ja.md](algorithms.ja.md) §1.12）と、掘れる固い地面（`--dig-area`、同 §1.13）です。剛体粒の体積換算は `GrainSpec.porosity` を使います（`Material.porosity` は動きに使われません）。

**高さ場の構造からくる限界**
- 1 列に高さ 1 つなので、オーバーハングやトンネルは表せません。外形の上端より上の材料も列ごと取り除きます（図 2-3）。
- ロールは小さいと仮定しています。
- `--relaxation axis` の緩和は 4 近傍を軸ごとに処理するので、対角方向は約 √2 倍急になり、山の平面形はひし形になります（図 2-4）。既定の `isotropic` には、この限界はありません。
- 積載はスカラー 1 つで、バケットの中の分布は持ちません。

**結合の限界**
- 高さ場は、剛体粒・トラック・バケットにとって衝突体ではありません（衝突体になるのは、動力学的な型の機体の下に置く支持の箱・板だけ。§3）。
- 反力は暫定・未校正の係数で、運動学的な型の機械（site・fleet）には戻しません。動力学的な型では、動きを妨げる向きにだけ道具に加えます。
- 剛体粒は着地すると消えて高さ場に混ざるので、地表に見える石はすべて表示用です。coarse_rock の剛体の岩の質量（ρ 2650）と台帳の嵩密度は一致させていません（soil・crushed_stone は一致）。
- 剛体粒が出るのは genesis_wl、fleet、site です（全材料、既定。site は `run_site.py` で）。コンベヤには出ません。site のドーザとダンプの粒は積載になりません。荷台に入った粒はすぐ VesselLoad に戻します。fleet では、他の道具のバケットに入った粒はその道具の積載にはなりません（持ち主のバケットだけで判定）。
- コンベヤは一定のスカラーの流量で、ベルト上の在庫はなく、尾部の山も減りません。
- 荷台の積荷は、縁のセルを頭打ちにして超えた分を外へ置きますが、内側の頂部は側壁より高く残ることがあります（§6 の「縁の扱い」、図 6-1、図 6-2）。

**未確認のこと**
- 性能はすべて既存の計測の引用です（§8）。
- 反力・安息角・密度などは、実験・実機と照合していません。

![1 回の interact の断面（再掲）](images/terrain_materials/column_cut.png)

*図 9-1（図 2-3 の再掲、COARIA のモデル）: 列ごとの高さ 1 つという表現の限界がよく見える図。外形の上の材料も列ごと取り除かれ、オーバーハングは残らない。*

---

## 10. コードの場所の一覧

| 仕組み | ファイル:関数 |
|---|---|
| 材料・既定値 | `src/coaria/terrain/heightfield.py:Material`、`MATERIALS`；検査 `terrain/protocol.py:validate_material`、`register_material` |
| 台帳 | `heightfield.py:HeightfieldTerrain.total_volume`、`terrain/protocol.py:ledger_errors` |
| 切削・積載・こぼれ | `heightfield.py:HeightfieldTerrain.interact` |
| 容量 | `heightfield.py:bucket_capacity`、`front_level`、`_driving_into_opening`、`BucketGeometry.struck_capacity` |
| 押し出し | `heightfield.py:_push_ahead` |
| 安息角の緩和 | `heightfield.py:relax`、`relax_local` |
| 反力 | `heightfield.py:_reaction`；作用 `backends/genesis_wl.py:_terrain_tick` |
| 車輪の支持 | `parts/loader_dynamics.py:LoaderBody.support`（`heightfield.py:support_plane` は同等の単体版） |
| 剛体粒 | `parts/grain_pool.py:GrainPool`（`cut_sink`、`spill_sink`、`update`、`_spawn`、`apply_cohesion`）、`resolve_grain_pool`、`terrain/heightfield.py:GrainSpec`、`terrain/grain_cohesion.py`、`scene_assets.py:grain_mesh` / `rock_mesh` / `clod_mesh` |
| 荷台 | `terrain/vessel.py:VesselLoad`；フック `genesis_wl.py:_spill_sink`、`fleet_scene.py:FleetScene._spill`、`machine_scene.py:MachineScene._spill`、`parts/truck_bed.py:spill_into_beds`；放土 `parts/truck_bed.py:pour_tipped`；質量 `site_physical.py:PhysicalSiteTruck.update_payload` |
| コンベヤ | `backends/parts/conveyor.py`: `ConveyorConfig`、`Conveyor`（`tick`、`landing_point`、`stream_points`）、`ConveyorFlow` |
| 運動学的な型の機械 | `site_unit.py:KinematicSiteUnit.tick`、`SiteUnit.place_base`、`SiteUnit.track_tool`；`parts/loader_kinematics.py:KinematicLoader.tick`、`place` |
| 共有の地形 | `parts/tool.py:_ToolSlot`、`machine_scene.py:MachineScene.advance` |
| 衝突用の地面 | `genesis_fleet.py:add_quarry_collision`（fleet）、`gs.morphs.Plane`（genesis_wl は `scene_physics.py:ScenePhysics`） |
| 地形の表示 | `scene_assets.py:TerrainTiles`、`grid_mesh`；`rendering/shading.py:terrain_colors`；`parts/scene_draw.py:terrain_tile_meshes` |
| 岩の表示 | `wl_visuals.py:_terrain_rocks`、`_draw_payload`；`scene_assets.py:RockInstancer`；`heightfield.py:fill_polygon` |
| 背景（表示だけ） | `scene_assets.py:field_scenery`、`stockpile` |
| 背景の場（表示 + fleet の衝突用の地面） | `scene_assets.py:quarry_pit_field`、`river_pit_field`、`field_heights`；`genesis_fleet.py:add_quarry_collision` |
| レイトレーサ | `backends/raytrace_mirror.py:RayTraceMirror`、`render_setup.py:make_mirror` |
| 周期 | `genesis_wl.py:GenesisWheelLoaderBackend.step`、`genesis_site.py:SiteSimulator.step`、`genesis_fleet.py:FleetSimulator.step` |

![材料の表現の選び方（再掲）](images/terrain_materials/material_layers.png)

*図 10-1（図 0-1 の再掲、模式図）: 上の表の関数が、どの層に属するかの対応。*

---

## 11. 図の作り方

リポジトリの根から実行します。

```bash
# CPU の図（Genesis を import しない。最後にそれを確かめる）
env -u PYTHONPATH PYTHONPATH=src python scripts/docs_figures/terrain_materials.py \
    [layers ledger_flow params column_cut relax reaction grain_pool conveyor tiles rates]
# conveyor は conveyor_ballistics.png と vessel_heap.png の両方を作る

# Genesis の画面（Genesis の CPU バックエンド、1 本ずつ。ほかの Genesis のジョブが走っていないことを確かめてから）
env -u PYTHONPATH PYTHONPATH=src python scripts/docs_figures/terrain_materials_shots.py \
    {materials|rocks|grid|conveyor|vessel|scenery|all} [--compose-only]
```

| 図 | 作るコマンドの名前 | 種類 | 示すもの |
|---|---|---|---|
| material_layers.png | `layers` | 模式図 | 判定の流れ |
| ledger_flow.png | `ledger_flow` | 模式図 | 台帳の流れ |
| materials_params.png | `params` | CPU | パラメータ |
| column_cut.png | `column_cut` | CPU（`interact` 1 回） | COARIA のモデル |
| relax_materials.png | `relax` | CPU（`relax`） | COARIA のモデル |
| reaction_terms.png | `reaction` | CPU（`_reaction`） | COARIA のモデル |
| rock_pool_sizes.png | `grain_pool` | CPU（式） | 剛体粒の大きさ・質量・soil の結合（Genesis なし） |
| conveyor_ballistics.png、vessel_heap.png | `conveyor` | CPU（`SiteSimulator` headless、約 67 s のシミュレーション） | COARIA のモデル + 表示の岩の位置 |
| tiles_dirty.png | `tiles` | CPU | 表示だけ |
| rates_timeline.png | `rates` | 模式図（既定値から） | 周期 |
| materials_side_by_side.jpg | `materials` | Genesis（3 回） | 表示と台帳 |
| coarse_rock_closeup.jpg、rocks_marked.jpg | `rocks` | Genesis（1 回） | 剛体と表示の区別 |
| heightfield_grid.jpg | `grid` | Genesis（1 回） | 高さ場のセル |
| conveyor_closeup.jpg | `conveyor` | Genesis（1 回） | 表示だけの岩 |
| vessel_heap.jpg | `vessel` | Genesis（1 回） | 荷台の積荷 |
| scenery_vs_ledger.jpg | `scenery` | Genesis（2 回） | 表示だけの背景 |

- Genesis の画面はすべてラスタライザ、同期描画、Genesis の CPU バックエンドで、公開のモデル（cad_wl、cad_truck と CAD のプラント。`assets/models` のもの）だけを使っています。
- 重ねた印（マゼンタの球、セルの柱、外形の角柱）は debug mesh で、描いて同じ tick のカメラをもう一度描画し、すぐに消しています（`terrain_materials_shots.py:rerender`）。衝突物ではなく、シミュレーションを変えません。
- 候補のフレームは `outputs/docs_shots/tm_*/`（git の対象外）に保存され、`--compose-only` で Genesis を動かさずに画像だけを作り直せます。
- 時刻はすべてシミュレーションの時刻です。性能は測っていません。

![同じ tick に印を重ねる方法の例](images/terrain_materials/rocks_marked.jpg)

*図 11-1（図 0-2 の再掲）: 重ねた印は、同じ tick をもう一度描画するときだけ置く debug mesh。左右の画像で、印以外が同じであることを確かめられる。*
