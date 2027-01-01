# Genesis の MPM / PBD の entity 版（実験）

[English](granular_entities.md) | 日本語

- 状態: **実験**（opt-in）。既定は T0 の高さ場と剛体粒プールです。計測は §4・§6.2・§7.4・§8.2・§9、未確認のことは §5 にあります。
- 材料のパラメータ（Sand の E・ν・摩擦角、液体の粘性など）は**校正していません**。実機や実験と照合した値ではありません。
- Genesis には SPH（`SPH.Liquid`）と FEM（`FEM.Elastic`）のソルバーもありますが、COARIA では使いません。
- `cad_wl` で T0 と MPM を確かめました（§4、§4.1）。PBD は cad_wl では計測していません（デモでは記録・表示しません。コードの経路は残しています）。
- cad_dozer・cad_backhoe・cad_truck（`scripts/run_site.py`）にも MPM 版があります（§6、各 1 回の計測）。
- **掘った分だけを粒子にするハイブリッド（`cut`）**と、複数台（`scripts/run_fleet.py`）での使い方は §7 にあります（各 1 回の計測）。フラグと機種ごとの設定ファイルは §2 にあります。
- T0・剛体粒プール・MPM の各版（`region`、`cut`、0.1 m の粒子）の比べ方と、それぞれを使える機種は [manual.ja.md](manual.ja.md) 6.4節。

## 目次

<!-- toc:start -->
- [1. 何ができるか](#1-何ができるか)
- [2. 動かし方](#2-動かし方)
  - [2.1 コマンド](#21-コマンド)
  - [2.2 フラグ](#22-フラグ)
  - [2.3 機種ごとの設定ファイル](#23-機種ごとの設定ファイル)
  - [2.4 `run_dig.py` の出力](#24-run_digpy-の出力)
- [3. しくみ](#3-しくみ)
  - [3.1 台帳（T0 と粒子の受け渡し）](#31-台帳t0-と粒子の受け渡し)
  - [3.2 パッチの寿命](#32-パッチの寿命)
  - [3.3 衝突](#33-衝突)
  - [3.4 表示とセンサー](#34-表示とセンサー)
- [4. 計測](#4-計測)
  - [4.1 同じカメラでの比較（T0 と MPM、cad_wl）](#41-同じカメラでの比較t0-と-mpmcad_wl)
- [5. 制約と未確認のこと](#5-制約と未確認のこと)
- [6. cad_dozer・cad_backhoe・cad_truck の粒子版（`run_site.py`、実験）](#6-cad_dozercad_backhoecad_truck-の粒子版run_sitepy実験)
  - [6.1 何をするか](#61-何をするか)
  - [6.2 同じカメラでの比較（T0 と MPM）](#62-同じカメラでの比較t0-と-mpm)
- [7. ハイブリッド: 掘った分だけ粒子、落ちたら高さ場（実験）](#7-ハイブリッド-掘った分だけ粒子落ちたら高さ場実験)
  - [7.1 何をするか](#71-何をするか)
  - [7.2 機種ごとの設定ファイル](#72-機種ごとの設定ファイル)
  - [7.3 複数台（fleet）のしくみ](#73-複数台fleetのしくみ)
  - [7.4 計測（各 1 回、genesis-world 1.5.0、psize 0.05 m）](#74-計測各-1-回genesis-world-150psize-005-m)
  - [7.5 スロットを使い回すときの CPIC の法線のリセット](#75-スロットを使い回すときの-cpic-の法線のリセット)
- [8. 大きな粒子（psize 0.2・0.3 m、実験）](#8-大きな粒子psize-0203-m実験)
  - [8.1 何が変わるか](#81-何が変わるか)
  - [8.2 計測（各 1 回、genesis-world 1.5.0）](#82-計測各-1-回genesis-world-150)
- [9. ブルドーザーの `cut` と fleet の `region`（実験）](#9-ブルドーザーの-cut-と-fleet-の-region実験)
  - [9.1 ブルドーザー（cad_dozer）の `cut`](#91-ブルドーザーcad_dozerの-cut)
  - [9.2 fleet の `region`](#92-fleet-の-region)
<!-- toc:end -->

## 1. 何ができるか

ホイールローダーの掘削（`scripts/run_dig.py`）で、土砂の一部を Genesis の粒子のソルバーで動かせます。全山を粒子にはしません。**固定の局所の箱（パッチ）** の中の T0 の柱を粒子に変え、掘削のあとに T0 に戻します。

| 版 | フラグ | 何を表すか | 装置 | 位置づけ |
|---|---|---|---|---|
| T0 | `--granular t0`（既定） | 高さ場と剛体粒プール（粒なしは `--grains 0`） | CPU / GPU | 既定 |
| MPM | `--granular mpm` | 掘削のまわりの局所の土（Drucker-Prager の砂、`MPM.Sand`、未校正） | GPU のみ | 主な実験 |
| PBD | `--granular pbd` | **液体として振る舞う材料**（泥水・スラリーの見た目と挙動、`PBD.Liquid`）。土ではない | GPU のみ | 比較用（デモには出さない。コードの経路だけ） |

提供しないもの:

- **全山の MPM、MPM の既定化、CPU の MPM**: 実時間から遠いためです。
- **粒子と剛体粒プールの同時使用**: 台帳の欄と結合の設定が重なるためです。粒子を使うとプールは自動で 0 になり、`--grains N` を明示すると起動時にエラーになります。`run_dig.py` と `run_site.py` では `coarse_rock` もエラーです。`run_fleet.py` では、道具が 1 つでも粒子を使うと、プールは全体で 0 になります。
- **`PBD.Particle` と `PBD.Elastic`**: `PBD.Particle` は粒子どうしが衝突しないので、山を作れません。`PBD.Elastic` は剛体との接触に摩擦がありません。
- **cad_dozer・cad_backhoe・cad_truck の PBD**: §6 を見てください。これらの機種の MPM 版も §6 にあります。
- **複数台での荷台の粒子**（`run_fleet.py` の `bed: unload`）。道具の粒子は複数台でも使えます（`cut` は §7.3、`region` は §9.2）。
- **粒子の点群の ROS 2 トピック**。

## 2. 動かし方

すべて Genesis を使います。Genesis の実行は 1 本ずつ流してください。粒子には `--device gpu` が要ります。WSL2 では、`--device gpu` の実行すべて（T0 も）に `LD_LIBRARY_PATH=/usr/lib/wsl/lib` が要ります。

### 2.1 コマンド

下の行では、`PYTHONPATH=src python`（WSL2 では `LD_LIBRARY_PATH` も）を省いています。

```bash
# ホイールローダー。比較の基準: 同じ小さな山を T0 で（CPU）
scripts/run_dig.py --granular-scene small_pile --grains 0 --device cpu
# MPM。小さな山の全体が粒子になる
scripts/run_dig.py --granular mpm --device gpu --cameras side,closeup
# 標準の山の掘削面に MPM のパッチを置く（継ぎ目は未評価）
scripts/run_dig.py --granular mpm --device gpu --granular-scene face
# PBD の液体
scripts/run_dig.py --granular pbd --device gpu --cameras side,closeup

# ブルドーザー。T0 の基準と MPM（§6）
scripts/run_site.py --machine cad_dozer --motion kinematic --granular-scene small_windrow --grains 0 --cameras side,closeup
scripts/run_site.py --machine cad_dozer --motion kinematic --granular mpm --granular-scene small_windrow --device gpu --cameras side,closeup
# バックホウ: --machine cad_backhoe --granular-scene small_pile、ダンプトラック: --machine cad_truck --granular-scene dump

# 設定ファイル（§2.3）を使う: 掘った分だけ粒子（§7）、大きな粒子（§8）
scripts/run_dig.py   --device gpu --granular-scene small_pile --granular-config configs/granular/hybrid_dig.yaml
scripts/run_dig.py   --device gpu --granular-scene small_pile --granular-config configs/granular/coarse_0.2.yaml
scripts/run_site.py  --device gpu --machine cad_backhoe --motion kinematic --granular-config configs/granular/hybrid_dig.yaml
scripts/run_fleet.py --device gpu --models cad --motion kinematic --granular-config configs/granular/fleet_loader_cut.yaml
scripts/run_fleet.py --device gpu --models cad --motion kinematic --granular-config configs/granular/fleet_loader_cut_coarse.yaml
```

### 2.2 フラグ

`run_fleet.py` は、粒子の設定を設定ファイルからだけ受け取ります。下のフラグのうち、`run_fleet.py` にあるのは `--device`・`--granular-config`・`--granular-substeps` です。

| フラグ | スクリプト | 既定 | 意味 |
|---|---|---|---|
| `--device {cpu,gpu}` | すべて | `cpu` | Genesis のバックエンド。粒子には `gpu` が要る |
| `--granular {t0,mpm,pbd}` | `run_dig.py`、`run_site.py` | `t0` | パッチを動かすソルバー。`run_site.py` では `pbd` はエラー（§6） |
| `--granular-scene` | `run_dig.py`: `small_pile`、`face` | 粒子のとき `small_pile` | `small_pile`: 粒子の上限に収まる小さな山（刃先の 2.6 m 先、約 3.2 m³）。`face`: 標準の山の手前の掘削面に領域を置く（上限に収まる奥行きまで 0.1 m ずつ縮める） |
| | `run_site.py`: `small_pile`、`small_windrow`、`dump` | 粒子のとき機種の場面 | 場面は機種ごとに 1 つ（§6.1）。どちらのスクリプトでも、`--granular t0` と組み合わせると同じ場面の T0 の基準になる |
| `--granular-scheme {region,cut}` | `run_dig.py`、`run_site.py` | `region` | `region`: パッチの中を全部粒子にする（§3）。`cut`: 道具が削った分だけ（§7、cad_dozer は §9.1）。cad_truck では使わない |
| `--granular-spawn {bucket,cut}` | `run_dig.py`、`run_site.py` | `bucket` | `cut` の粒子をどこに置くか（§7.1）。cad_dozer では使わない |
| `--granular-config FILE` | すべて | — | 機種ごとの設定ファイル（§2.3）。ソルバー・方式・`spawn`・psize・格子の指定を上書きする。粒子の上限は、ファイルに `budget` があるときだけ上書きする |
| `--granular-region x0,y0,x1,y1` | `run_dig.py` | 場面から | パッチの領域（m） |
| `--granular-psize` | `run_dig.py`、`run_site.py` | 0.05 | 粒子の間隔（m）。T0 の升（0.1 m）の整数分の 1、または整数倍（0.2・0.3 m、§8） |
| `--granular-grid-density` | `run_dig.py`、`run_site.py` | 0（自動） | MPM の格子（1 m あたりの数）。0 は psize 0.1 以下で 10、それより大きい粒子では 0.5 / psize（0.2 m で 2.5、0.3 m で 1.67） |
| `--particle-budget N` | `run_dig.py`、`run_site.py` | 0（自動） | ビルドのときに確保する粒子の数。0 は、psize 0.1 以下なら `run_dig.py` で 32768（0.05 m で約 4.1 m³）、cad_backhoe と cad_dozer で 24576、cad_truck で 40960。それより大きい粒子では、0.05 m のときと同じ体積になる数（`run_dig.py` は 0.2 m で 512、0.3 m で 152）。`region` では、領域の体積が上限を超えると起動時にエラー（黙って切り詰めない）。`cut` では、同時に有効な粒子の数の上限で、入らない分は T0 に残る。cad_truck では、積荷が上限を超えると T0 のまま降ろす |
| `--granular-vis {particle,levelset}` | `run_dig.py`、`run_site.py` | `particle` | 同期・遅延（`deferred`）の描画での粒子の描き方。球（速い）か、面の再構成（levelset、遅い） |
| `--substeps` | `run_dig.py` | 2 | 物理の substep。MPM では Genesis の推奨（格子密度 10 で substep の dt 0.002 s）より大きい。速い動きで不安定なら 3 にする |
| `--granular-substeps` | `run_site.py`、`run_fleet.py` | 5 | MPM の substeps（下の説明） |
| `--granular-show-proxy` | `run_site.py` | なし | 代理物体（§6.1）を描く |

- **substeps**: `run_site.py` と `run_fleet.py` は、MPM の substeps を格子に合わせた下限まで引き上げます（格子 10 で 5、格子 20 で 10。`mpm_substeps`）。格子 10 では、`--granular-substeps 2`・`3` を指定しても 5 で動きます。`run_dig.py` が引き上げるのは大きな粒子（§8）のときだけです。
  - 引き上げは安全のためで、**黙っては引き上げません**。`SubstepsRaisedWarning`（`coaria.terrain.granular_profile.resolve_mpm_substeps`、実行ごとに 1 回）が指定値と使った値を出します。report.json には `mpm_substeps_requested` と `mpm_substeps_used` が残ります（`particle_mode` の中。`run_dig.py` では最上位）。
  - substeps 2・3 を本当に比べるには、下限が 2・3 以下になるまで格子密度を下げる必要があります（未計測）。
- **描画**: `run_site.py` と `run_fleet.py` の描画は同期と遅延（`--render deferred`、既定）で、どちらでも粒子を Genesis が描きます。`run_dig.py` には非同期の描画もあります（§3.4）。
- **Python**: `GenesisWLConfig(granular="mpm", device="gpu", ...)` で、`run_dig.py` と同じことができます。フィールド名はフラグと同じです（`granular_region`、`particle_budget`、`granular_psize`、`granular_grid_density`、`granular_vis`）。`granular_z_hi` にはフラグがありません。

### 2.3 機種ごとの設定ファイル

`configs/granular/*.yaml`（PyYAML がないときは JSON）で、機種ごとに粒子の使い方を決めます。

| キー | 値 | 意味 |
|---|---|---|
| `solver` | `t0` / `mpm` / `pbd` | ソルバー。`pbd` は `run_dig.py` のホイールローダーだけ |
| `psize`、`grid_density`、`budget` | 数 | `--granular-psize`、`--granular-grid-density`、`--particle-budget` と同じ。`grid_density` は、書かなければ自動。`budget` は、書かなければ `--particle-budget` の値（それもなければ自動） |
| `machines.<名前>.tool` | `t0` / `region` / `cut` | 道具の扱い。T0 のまま、パッチ全体を粒子（§1〜§6、§9.2）、削った分だけ粒子（§7、§9.1） |
| `machines.<名前>.spawn` | `bucket` / `cut` | `cut` の粒子をどこに置くか |
| `machines.<名前>.bed` | `t0` / `unload` | 荷台。高さ場のまま、ダンプのときだけ粒子（§6 のダンプトラック） |

`<名前>` は、機械の名前（`loader`、`excavator`、`truck_a` など）→ 種類（`wheel_loader`、`excavator`、`dozer`、`dump_truck`）・別名 → `default` → T0 の順に引きます。

用意したファイル（書いていないものは T0 のまま）:

| ファイル | 使うスクリプト | 粒子にするもの | psize |
|---|---|---|---|
| `hybrid_dig.yaml` | `run_dig.py`、`run_site.py` | ホイールローダーとバックホウ: `cut` | 0.05 |
| `coarse_0.1.yaml` | `run_dig.py`、`run_site.py` | ホイールローダーとバックホウ: `cut` | 0.1 |
| `coarse_0.2.yaml`、`coarse_0.3.yaml` | `run_dig.py` | ホイールローダー: `cut`（§8） | 0.2、0.3 |
| `dozer_cut.yaml`、`dozer_cut_0.1.yaml` | `run_site.py` | ブルドーザー: `cut`（§9.1） | 0.05、0.1 |
| `truck_unload.yaml` | `run_site.py` | ダンプトラック: 荷台 `unload` | 0.05 |
| `region_first_version.json` | `run_dig.py`、`run_site.py` | 道具はすべて `region`、ダンプトラックの荷台 `unload`（§1〜§6） | 0.05 |
| `fleet_loader_cut.yaml` | `run_fleet.py` | ローダー: `cut`（RTF が一番高い組み合わせ、§7.4） | 0.05 |
| `fleet_loader_cut_coarse.yaml` | `run_fleet.py` | ローダー: `cut`（§8） | 0.2 |
| `fleet_cut_0.1.yaml` | `run_fleet.py` | ローダーとバックホウ: `cut` | 0.1 |
| `fleet_region.yaml`、`fleet_region_0.1.yaml` | `run_fleet.py` | ローダーとバックホウ: `region`（§9.2） | 0.05、0.1 |

### 2.4 `run_dig.py` の出力

- `report.json` に `experimental: true`、`particle_patch`（有効化・解放の回数と時間、T0 との受け渡しの体積）、`ledger_max_rel_err`（制御周期ごとの台帳の誤差の最大）、`ledger_errors` が入ります。
- `log.csv` に `patch_state`、`particles_active`、`particles_in_bucket_kg`、`particle_m3`、`ledger_rel_err`、`granular_s` の列が増えます。
- どれも特権の値（`GroundTruth`）で、上位の制御の `Observation` には入りません。

## 3. しくみ

### 3.1 台帳（T0 と粒子の受け渡し）

- 粒子 1 個 = T0 のゆるみ嵩体積 psize³（0.05 m なら 1.25e-4 m³）。質量は `Material.density` × psize³。
- **T0 → 粒子（有効化）**: 領域の各柱の体積 V から N = floor(V / psize³) 個を格子状に置き、T0 からちょうど N·psize³ を引きます。端数（柱 1 本あたり psize³ 未満）は T0 に残ります。有効な粒子の体積は `terrain.dynamic_volume` に入ります。
- **粒子 → T0（解放）**: バケットが持っている粒子は `payload_volume` へ、それ以外は真下の升へ、領域の外・NaN・床より 2·psize 以上下の粒子は `outside_volume` へ数えます（件数を報告）。そのあとの運搬・排出は T0 の通常の経路です。
- **バケットが持っている粒子の判定**（`bucket_hold_mask`）: 衝突の板の外形（`BucketGeometry.plate_profile_xz`、§3.3）の中（広げも狭めもしない。衝突の板は外形の内側にあるので、板の外側に触れている粒子の中心は外形の外になり、数えない）か、**開口の上に盛り上がった粒子**です。盛り上がりの範囲は、開口（刃先 → 上の縁）の上の三角の山（高さ = heap_factor × min(s, L − s) × tan(安息角) + psize、s は開口に沿った位置、L は開口の長さ）で、開口の外向きの向きが上向き（世界の上向きの成分 > 0.3、巻き込んだあと）のときだけ数えます。T0 の山の形を水平の自由表面ではなく開口の線から測る近似です。
- 台帳は COARIA が有効にした粒子の数で数えます。Genesis の `get_mass()` は待機中の粒子も数えるので使いません。
- 毎制御周期に `ledger_errors`（相対 1e-9）と「`dynamic_volume` = 有効な粒子の数 × psize³」を確かめます。
- **見た目の高さは台帳と一致しません**。崩れた粒子は数えた体積より大きく見えます（予備計測の 1 回の推定で約 +33%）。見た目を台帳に合わせて縮めることはしません。

コードは `src/coaria/terrain/granular.py`（NumPy だけ、Genesis を import しない）、テストは `tests/test_granular_core.py`。

### 3.2 パッチの寿命

- `small_pile`: リセットのときに山の全体を粒子にします。
- `face`: 刃先が領域に入り、T0 の積荷が 0 のときに有効にします。
- 解放: 刃先がいったん領域に入ったあとで領域の外へ出たとき、または刃先が粒子の領域の天井（既定 2.6 m）の 0.3 m 下を超えたとき。MPM の領域の壁は摩擦のない壁なので、粒子を持ったままバケットが領域の外へ出られません。そのため領域より 1.5 m 広く粒子の領域を取り、バケットが出る前に解放します。解放のあと 2 秒は再び有効にしません。
- 有効化と解放は位置・速度・有効の旗を書くだけで、scene は作り直しません。粒子のカーネルはビルドのときに 64 粒子で 40 step 回してコンパイルします。

### 3.3 衝突

- 粒子とバケット・車輪・地面は Genesis の結合（MPM は CPIC を有効にする。CPIC がないと中空のバケットに入らない）。バケットは中空の衝突形状を使います。
- バケットの衝突の板:
  - **使うところ**: 動力学的な型のホイールローダーの中空のバケット（`wheel_loader.bucket_plates_xml`。剛体粒プールも同じバケットを使う）と、運動学的な型のホイールローダー・バックホウ・複数台のデモの道具の代理（`tool_plates.bucket_plates`）です。
  - **厚さ**: 5 cm です（`tool_plates.PLATE_THICKNESS`）。外側の面を外形 `BucketGeometry.plate_profile_xz` に置き、厚みは内側に取ります。
  - **外形**: 形状に `plate_outline_xz` があればそれ、なければ見えている外殻（`shell_profile_xz`）、それもなければ T0 の外形 `profile_xz` です。
  - **この外形を使うほかのもの**: 持っている粒子の判定（§3.1）と、バケットの中に置く格子（§7.1）です。判定に使う盛り上がりの範囲は、板の口（`plate_mouth_xz`。バックホウのバケットは歯の先から `plate_lip_xz` まで）から測ります。T0 の台帳とバケットの容量は `profile_xz` を使います。
- cad_wl の板の外形（`bucket_outline.plate_outline_on_inner`）:
  - 板の内側の面を、幅の中ほどの内側の外形（`inner_profile_xz`。描いた内側の面より約 1 cm 内側）に置きます。
  - 外形は、その内側の外形を板の厚さだけ外へ広げ、側板の近く（|y| > 1 m）のメッシュの頂点の凸包で切ったものです。
  - T0 の外形は、ブラケットまで含んで背面より約 0.3 m 後ろへ出るので使いません。側板の凸包そのものも使いません。側板の間では、曲がった背面とかかとがその凸包より 5〜9 cm 内側にあるためです。
- cad_backhoe と cad_backhoe20 の板の外形（`bucket_outline.plate_outline_with_mouth`）も同じ作り方で、次の点が違います。
  - 内側の外形のうち、板に当たらなかった点（歯の間、天板の前の縁より先）は使いません。
  - **口**: 歯の先（刃先。板の角なので、歯が土を切る）から、天板の前の縁（`plate_lip_xz`）までです。天板より上の凸包の上にある `lip_xz` までではありません。
  - **切り取り**: 側板の凸包（cad_backhoe、|y| > 0.15 m）か、T0 の外形（cad_backhoe20）で切ります。T0 の外形はピンのボスを覆い（cad_backhoe では、z ≈ 0 にある天板より上の、z 0.29 m まで）、cad_backhoe の側板の凸包は描いた床より約 0.1 m 下にあります。
  - **刃先の近く**: 厚さ 5 cm の床の板は、歯の間の描いた刃の縁（`tooth_base_xz`）から始まります。その前、歯の先から刃の縁までは、同じ線の上に、歯がその線より上に出ている高さだけの厚さの板（cad_backhoe 2.3 cm、cad_backhoe20 5 cm）と、描いた歯ごとの板（`tooth_plates_xz`、`bucket_outline.tooth_row`）を置きます。外形、その口、持っている粒子の判定は歯の先から測ります。
  - **`cut` の方式の量**: このバケットに入れる粒子は、板の外形が囲む体積（`granular.plate_hold_volume`。面積 × 幅。cad_backhoe は 0.096 m³）までです。cad_wl とほかの道具は T0 の容量までです。
- 車輪支持の箱、荷台の衝突箱は粒子と結合しません（`needs_coup=False`）。URDF は全リンクが結合します（既定の coupler にリンク単位の指定はない）。
- T0 は Genesis のジオメトリではないので粒子から見えません。粒子の床は地面の `Plane` です。

### 3.4 表示とセンサー

- 同期の描画（`--render sync`）と遅延の描画（`--render deferred`、`run_dig.py` の既定）: 粒子の位置を描画用の別の scene（step しない）へ写して描きます（球か levelset）。遅延の描画も `step()` の中で描き、画像を次のカメラの tick で読み出すだけです。T0 の地形のメッシュは、領域の中では端数だけ（ほぼ平ら）になります。
- 非同期の描画（`--render async`）: 描画のプロセスに粒子のソルバーはありません。粒子の位置から作る**代理の高さ場**を T0 に重ねて送ります。升ごとに、**地面につながった粒子の積み重なり**の一番上 + psize/2 を取り、3×3 で平滑化します。積み重なりは、一番下の粒子が T0 の面から 3·psize 以内にあり、上下の粒子の間が 3·psize 以内のものです。それより上（落ちている・飛んでいる・バケットに乗っているが判定に入らない粒子）は数えません。宙の粒子が升の全体を持ち上げて垂直の壁のように見えるのを避けるためです。**バケットの中の粒子は非同期の画像に出ません**（既知の制約）。
- 代理の高さ場は、読む側があるときだけ作ります（`GenesisParticlePatch.want_overlay`）。読む側は、非同期の描画（genesis_wl）と、設定した LiDAR（genesis_wl、genesis_site）です。同期・遅延の描画で LiDAR がないときは粒子そのものを描くので作らず、`surface_heights()` は None を返します。複数台のデモでは作りません。将来、深度画像で `display_height` を読むときは、この旗を立てる必要があります。
- 地表を読むセンサー・表示は、T0 の `height` ではなく代理の高さ場を重ねた地表（`display_height`）を読む決まりです。LiDAR（`backends/lidar_producer.py`）はこれに従い、genesis_wl と genesis_site の `_display_terrain()`（`OverlayTerrainView`。パッチがないときは T0 だけ）を走査します。
- 粒子の位置は描画・正解値の更新（20 Hz）のたびに GPU から CPU へ 1 回写します。ゼロコピーではありません。

## 4. 計測

表の条件（すべての行に共通。**各 1 回の計測**）:

- cad_wl、材料 `soil`、物理 100 Hz・substeps 2、制御 20 Hz、掘削 1 サイクル（接近 → 押し込み → 巻き込み → 後退 → ダンプ）、ROS なし。
- カメラは 640×360・20 Hz で、行に非同期とない限り同期の描画（`--render sync`）。
- RTF は実行全体のシミュレーション時間 / 壁時計。
- T0 の行は既定の剛体粒プール（60 粒）を含む。粒子の行ではプールは 0（自動）。
- GPU メモリは `nvidia-smi` の 1 秒ごとの最大（ほかのプロセスの約 1.3〜1.6 GB を含む。実行ごとの最小は CSV にある）。
- 出典: [docs/bench/granular_cad_wl.csv](bench/granular_cad_wl.csv)（1 行 1 実行、各実行の report.json から）。

| # | 条件 | 装置 | カメラ | RTF | 制御周期の壁時計 平均 / p99（ms、5 tick） | バケットの中身 | 台帳の最大相対誤差 | GPU メモリ最大 |
|---|---|---|---|---|---|---|---|---|
| a | T0、small_pile | CPU | なし | 3.67 | 13.5 / 23.0 | 2471 kg（最大。t = 8 s で 2401 kg） | 5.5e-16 | — |
| b | T0、small_pile | GPU | なし | 1.50 | 33.2 / 65.3 | a と同じ | 5.5e-16 | 1.88 GB |
| c | MPM、small_pile | GPU | なし | 1.49 | 33.3 / 46.5 | 粒子 1.33 m³（最大）、解放で 1.208 m³ が積荷へ。最大 2132 kg、t = 8 s で 1932 kg | 1.4e-16 | 2.28 GB |
| d | MPM、同期、球 | GPU | side、closeup | 0.97 | 51.1 / 64.2 | c と同じ | 1.4e-16 | 2.41 GB |
| e | MPM、非同期（代理の高さ場） | GPU | side、closeup | 1.19 | 41.8 / 58.5 | c と同じ | 1.4e-16 | 2.68 GB |
| f | MPM、同期、levelset | GPU | side | 0.74 | 67.1 / 122.6 | c と同じ | 1.4e-16 | 2.71 GB |
| g | MPM、face（標準の山） | GPU | side、closeup | 0.86 | 58.0 / 82.8 | 粒子 1.68 m³（最大）→ 解放で 1.70 m³ が積荷へ、その後 T0 で最大 6906 kg | 3.1e-16 | 2.56 GB |
| h | T0、標準の山（参考） | CPU | なし | 2.06 | 24.1 / 67.8 | 7053 kg | 3.1e-16 | — |

読み方:

- **台帳**: どの実行も `ledger_errors` は空、外への粒子の喪失（`outside_m3`）は 0、Genesis が粒子の有効フラグを勝手に変えること（`active_mismatch`）も 0。
- **MPM の small_pile**（c）: パッチが 3.15 m³ を変換した（残り 0.052 m³ は T0 に残る）。解放は後退の途中で、1.208 m³ が積荷へ、1.942 m³ が地面の升へ戻った。粒子の位置の読み出しは 1 回 0.14 ms。c・d・e・f のやり取りした体積は同じ。
  - 同じ山の T0（a）と、最大どうし・同じ時刻どうしで比べると、最大は T0 2471 kg に対して MPM 2132 kg、t = 8 s（後退中）の量は 2401 kg に対して 1932 kg。**MPM のほうが少ない**（材料も反力も校正していないので、どちらが正しいとは言えない）。
- **RTF**: カメラなしで、同じ場面の T0 は CPU 3.67・GPU 1.50、MPM（GPU）は 1.49。同期のカメラ 2 台で 0.97、levelset のカメラ 1 台で 0.74、非同期の描画で 1.19。
- **face**（g）: 粒子の上限 32768 で、パッチは 3.79 m³ を変換した。解放で粒子の積荷 1.70 m³ が T0 に移り、その後は T0 で掘削を続けた。**small_pile を勧める。face はやり取りの確認用**。

コマンド（a〜h。Genesis の実行は 1 本ずつ）:

```bash
run_dig.py --no-plots --granular t0 --granular-scene small_pile --device cpu        # a: T0（または --device gpu）
run_dig.py --no-plots --granular mpm --device gpu                                   # c: MPM、カメラなし
run_dig.py --no-plots --granular mpm --device gpu --cameras side,closeup --render sync   # d: MPM、同期・球（または --render async）
run_dig.py --no-plots --granular mpm --device gpu --cameras side --granular-vis levelset --render sync   # f: MPM、levelset
run_dig.py --no-plots --granular mpm --device gpu --granular-scene face --cameras side,closeup --render sync   # g: MPM、face
run_dig.py --no-plots --granular t0 --device cpu                                    # h: T0、標準の山、CPU
```

テスト: `tests/test_granular_core.py`（Genesis なし、11 件。盛り上がった格子の判定、バックエンドの判定の関数、パッチの寿命（有効化・解放・天井・2 秒の待ち・積荷のあるときの抑止）の偽のパッチでの検査、宙の粒子を無視する代理の高さ場を含む）、`tests/test_granular_genesis.py`（Genesis と CUDA があるときだけ）。

Genesis の粒子のソルバーだけを確かめる小さな計測（probe）が `scripts/granular_probe/` にあります。COARIA の地形・岩・反力のモデルは使いません。

- `granular_probe_box.py`: 床の箱の上の山を、速度で動かす剛体の板で押す。ソルバー（MPM・PBD）ごとに、時間・剛体との結合・粒子の数を 1 行の JSON にする。
- `granular_probe_wl.py`: cad_wl のバケットで、前に置いた局所の山（MPM・PBD）を掘る。`--solver none` で機械だけの時間も測る。
- `raytrace_particles_probe.py`: 有効な粒子の数が変わる MPM を、レイトレーサーで描けるかを確かめる。
- `run_probe.sh <probe.py> [引数]` で動かし、結果を `docs/bench/granular_probe.csv` に足します。どれも 1 回の計測で、値は PC と負荷で変わります。

### 4.1 同じカメラでの比較（T0 と MPM、cad_wl）

表と図 1〜3 の条件（**各 1 回の計測**）:

- どの実行も **カメラ 2 台（side・closeup、640×360、20 Hz、同期の描画）** と同じ小さな山（`small_pile`、材料 `soil`）、ROS なし。
- MPM.Sand と T0 の GPU の行、CSV、図 1〜3 は、cad_wl のバケットの板を内側の外形に置く前の実行です。
- T0 の CPU の行は、今のバケットの板での実行です（[docs/bench/granular_cad_wl.csv](bench/granular_cad_wl.csv) の `t0_cpu_2cam`。剛体粒プールあり）。この節の CSV と図には入っていません。
- どの行も、`--relaxation` の既定が `isotropic` に、`--resistance` の既定が `auto` になる前の実行です。

表は [docs/bench/granular_compare.csv](bench/granular_compare.csv)、図は `scripts/docs_figures/granular.py` が作ります（`csv` で出力から表を作り、引数なしで図を描く。Genesis は import しない）。動画は `outputs/videos/granular/<版>/<機種>_soil/`（`dig_side.mp4`、`dig_closeup.mp4`、`dig_grid.mp4`。コミットしない）。

| 版 | 機種 | 装置 | RTF | 制御周期の壁時計 平均 / p99（ms） | 物理（ms/tick） | 粒子の数 | 運搬中の中身（t = 8 s） | 最大 | 台帳の最大相対誤差 | GPU メモリ最大 / 基準 | プロセスの RSS 最大 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| T0 | cad_wl | CPU | 1.55 | 32.0 / 66.2 | 1.40 | — | 2401 kg | 2471 kg | 5.5e-16 | 1.63 / 1.28 GB | 測っていない |
| T0 | cad_wl | GPU | 0.75 | 66.2 / 104.0 | 2.56 | — | 2264 kg | 2380 kg | 4.2e-16 | 1.92 / 1.28 GB | 3.1 GB |
| MPM.Sand | cad_wl | GPU | 0.82 | 60.6 / 100.7 | 3.21 | 25198 | 2018 kg | 2152 kg | 1.4e-16 | 2.34 / 1.28 GB | 3.4 GB |

- 「運搬中の中身」と「最大」は、T0 の積荷の台帳と、バケットが持っている粒子（外形の中と開口の上の盛り上がり、§3.1）の質量の和（特権の `GroundTruth`、上位の制御の入力ではない）。比べるときは最大どうし・運搬中どうしで比べる。MPM は解放のあと（後退の途中）T0 の積荷に移るので、t = 8 s の値は T0 の積荷。
- GPU メモリは `nvidia-smi` の 1 秒ごとの最大で、ほかのプロセスの約 1.28 GB（基準）を含む。RSS は 1 秒ごとに見た `python` という名前のプロセスのうち最大のもので、ほかの Python プロセスを拾った可能性がある（目安）。
- 台帳: どの実行も制御周期ごとの検査が通り、粒子の喪失（`outside_volume`）は 0。
- CSV の `converted_cum_m3` は 2 回の有効化（`connect` と `reset`）の合計で、1 回分は `converted_last_m3`（3.15 m³）。回数は `activations` にある。

![RTF と 1 tick あたりの時間](images/granular/granular_rtf.png)

*図 1: 版ごとの RTF（左、実行全体の sim 時間 / 壁時計）と、物理 1 tick（10 ms）あたりの壁時計の内訳（右。濃い順に物理、T0 の地形、粒子のパッチの管理、描画、その他）。カメラ 2 台の同期の描画を含む。*

![バケットの中身の時間変化](images/granular/granular_bucket.png)

*図 2: バケットの中身（kg）の時間変化。T0 の積荷の台帳 + バケットの外形の中の粒子の質量（cad_wl）。材料も反力も未校正なので、どの版が正しいかは言えない。MPM は押し込みの途中が最大で、そのあと粒子が少しずつこぼれ、後退の途中からは一定になる（解放の前後で値は変わらない）。*

![cad_wl の closeup カメラでの比較](images/granular/granular_frames_cad_wl_closeup.jpg)

*図 3: cad_wl（公開の CAD のホイールローダー）の closeup カメラの画像。行は版（T0・MPM）、列は各段階が始まってから 0.5 s 後（接近・押し込み・巻き込み・後退）。**見えているものの中身**: T0 の行の山は T0 の高さ場のメッシュ（表示）で、反力は T0 の簡易反力モデル。MPM の行の茶色の球は Genesis の粒子そのもの（物理の状態をそのまま描いたもの）。MPM ではバケットの中に粒子が見え、巻き込みと後退でバケットの下に粒子の山が残る。T0 の行のバケットの中の茶色の面は積荷の表示（T0 の台帳から描いたもので、粒子ではない）。*

読み方（この比較から言えること・言えないこと）:

- カメラ 2 台の同期の描画を含めると、**MPM の RTF は 0.82 で 1 に届かなかった**。同じ GPU の T0 は 0.75。物理は T0 が 2.56 ms/tick、MPM が 3.21 ms/tick。
- cad_wl で MPM の掘削・解放・排出が通った（解放で 1.261 m³ が積荷へ、1.888 m³ が地面へ、喪失 0）。運搬中どうしでは MPM 2018 kg 対 T0 2264 kg、最大どうしでは 2152 kg 対 2380 kg。どちらも MPM のほうが少ない（未校正）。
- cad_wl の中身は後退中 2018 kg で一定だった（バケットが回っても判定が変わらない）。
- 比較は `soil` に絞った。粒子が材料から使うのは、密度・安息角（MPM）・色だけのため。

## 5. 制約と未確認のこと

**制約**

- 材料は未校正（Sand の E・ν・摩擦角 = 安息角、液体の粘性）。
- 解放の前も、パッチの中の T0（端数だけのほぼ平らな面）に対して T0 の `interact` が毎 tick 動くので、バケットには粒子との結合の力と T0 の簡易反力の両方がかかる。T0 の側は柱 1 本あたり psize³ 未満の端数だけなので小さいと**想定しているが、未計測**。
- MPM は GPU 必須。MPM を選ぶと scene 全体が GPU になり、剛体と T0 も遅くなる。
- substeps 2 は Genesis の推奨より大きい。計測した速さ（接近 1.5 m/s）では NaN も喪失もなかった。
- 粒子と剛体粒プールは同時に使えない（§1）。
- 非同期の描画では、バケットの中の粒子が見えない。代理の高さ場は台帳ではない。
- レイトレーサ（`--renderer raytracer`）では、粒子を球ではなく、粒子から作った 1 つの表面として描く。`--granular-vis` の指定によらない（報告の `patch.vis` は `levelset` になる）。
- 粒子は T0 の山を見ない（T0 は Genesis の衝突体ではない）。
- 有効化はリセットごとに起きる。報告の数（`activations` など）は、最後のリセットから数える。
- Genesis 1.5.0 の内部用・非推奨の機能（`gs.morphs.Nowhere`、`surface.vis_mode="particle"`）と、PBD の ρ の扱いに頼っている（[genesis_vs_original.ja.md §4.2](genesis_vs_original.ja.md)）。版を上げるときに確かめ直す。

**未確認のこと**

| 対象 | 未確認のこと |
|---|---|
| すべての版 | 複数回の計測でのばらつき（2 回流したのは、fleet のバックホウだけ `cut`（§7.4）と、ブルドーザーの `cut` の 0.05 m（§9.1）だけ。量は 2 回とも同じだった）。ROS 込みの RTF。材料の校正。粒子と T0 の継ぎ目（領域の縁、`face`）の見え方と崩れ |
| cad_wl（§3、§4） | バケットの反力と T0 の簡易反力の比較。盛り上がりの判定（§3.1、三角の山の近似）と、Genesis の粒子が実際に盛り上がる高さとの照合。もっと速いバケットでの substeps 2 の余裕。実時間モード（`--realtime`、`--render async-drop`）で、有効化のあいだ処理が止まることの影響 |
| | §4 の a〜h の実行の画像。§4.1 の比較を、非同期の描画（比べたのは同期だけ）、PBD、別の材料（`gravel` など）で行うこと |
| cad_dozer・cad_backhoe・cad_truck（§6） | ブレード・あおりの寸法の実機との照合 |
| `cut`（§7） | 粒子を置くときの初速度（道具の速度を与える）の影響。fleet のバックホウがトラック A へ運ぶ量が T0 の 28〜53% にとどまる原因。§7.4 の表の実行でのバックホウのこぼれ方の映像 |
| 大きな粒子（§8） | 粗い格子（0.4・0.6 m）での道具との結合の精度。cad_dozer と cad_truck の荷台での 0.2・0.3 m の粒子（CPU のテストのみ。`region` の方式では 1 ブロックに満たない端数が T0 に残るので、ブルドーザーの畝は 0.2 m で約 69%、0.3 m で約 50% だけが粒子になる） |

## 6. cad_dozer・cad_backhoe・cad_truck の粒子版（`run_site.py`、実験）

- 状態: **実験**（opt-in）。既定は T0 のまま。
- 粒子は **MPM（`MPM.Sand`）だけ**です。PBD はこれらの機械には出しません（`--granular pbd` は起動時にエラー。PBD.Liquid はバケットに何もためず、荷台から 34% こぼれたため。予備計測、各 1 回）。PBD を使えるのはホイールローダーだけです（§1）。
- コマンドとフラグは §2 にあります。複数台（`run_fleet.py`）は §7.3（`cut`）と §9.2（`region`）、ブルドーザーの `cut` は §9.1 にあります。
- 公開の CAD の機種（cad_*）だけで計測・撮影しました。

### 6.1 何をするか

| 機種 | 場面（`--granular-scene`） | 粒子にするもの | 粒子に触れる代理物体 |
|---|---|---|---|
| cad_dozer | `small_windrow` | ブレードの前の小さな畝（2.52 m³、20170 粒子）。リセットのときに粒子にし、ブレードを上げて領域を出たら全部を地面の升へ戻す | ブレード（排土板と端の板） |
| cad_backhoe | `small_pile` | 小さな山（1.93 m³、15452 粒子）。掘削・旋回・地面へのダンプまで粒子。領域が作業の範囲全体なので、戻すのは実行の終わり（`release_patch`） | バケット（輪郭の板と両側の板、口は空ける） |
| cad_truck | `dump` | **ダンプ（荷あけ）だけ**。傾け始めたときに荷台の `VesselLoad` を荷台の速度をもった粒子に換え、荷台を下ろしたら荷台の中は `VesselLoad` へ、ほかは地面の升へ戻す。積込み（コンベヤ）と運搬は T0 | 荷台（床・前・両側）とあおり（上で吊った板） |

しくみ:

- 粒子モードのときだけ、物理の scene を `gs.gpu`・重力ありで作り、毎 tick（`physics_hz`。20 の倍数で、既定は 100 Hz）`scene.step()` を呼びます。代理物体は接触のマスクで剛体の接触から外します。毎フレームの scene の作り直しはしません。
- 表示用の URDF は固定で、衝突はありません。粒子に触れるのは別の**道具の代理物体**（MeshSet、自由関節、`gravity_compensation=1`、剛体の接触は持たない）だけで、毎 tick `set_qpos(zero_velocity=False)` と `set_dofs_velocity([v_world, Rᵀ ω_world])` で運動学の姿勢と速度を与えます。粒子からの反力は機械に返しません。
- 動力学的な型（`--motion dynamic`）: 機械・転輪・支持板・荷台は `needs_coup=False` で粒子と作用しません。粒子に触れるのは同じ代理物体で、前の tick からのねじれで次の姿勢へ外挿して置き、step の後のシミュレーションの道具との差を `proxy_tool_err_max_m` に書きます。代理を使う機械には、動力学的な型でも粒子からの反力は返しません（領域の中では T0 の反力も 0）。掘削では、運動学的な型の cad_wl（`run_dig.py --motion kinematic --granular mpm`）も同じバケットの代理で MPM を使えます（PBD はエラー）。複数台では、動力学的な型のホイールローダーに代理はなく、機体のバケットが粒子と結合します（粒子の力がバケットに掛かる）。
- 台帳は §3.1 と同じ部品です。制御周期ごとに検査します。
- 代理物体の板の寸法（ブレード・あおり）は暫定です。
- cad_dozer のブレードの代理は、描いた排土板の前の面の上にあります。
  - **面**: `BucketGeometry.blade_face_xz` は、刃先から上端まで 1 cm ごとに、表示のメッシュの断面（ブレードの幅にわたる 9 断面の中央値）でいちばん前の点を取り、5 mm 以内で 8 本の線分にまとめたものです（`bucket_outline.blade_face_outline`）。
  - **板**（`tool_plates.blade_face_plates`）: 面を 3 cm 以内でさらにまとめ（3 本の線分。継ぎ目はへこんでいるので、弦は描いた面より最大 2.3 cm 前、CPU）、面の後ろに厚さ 5 cm、継ぎ目で重なるように 5 cm 長くした 3 枚の板を置きます（いちばん下の板は刃先より 2.5 cm 下まで）。端の板は面の凸包で、描いた端板の内側に収まります。
  - **重なり**: 押している間、粒子の表面は描いた面の 0.03 m 後ろ〜0.00 m にあり、粒子は描いた面に最大で半径ほど重なります（GPU、各 1 回）。
  - **T0 の側**: 外形、刃先、上端、push の方式は代理とは別で、T0 の外形を使います。
  - **`cut` の方式**（§9.1）では、刃先の後ろ 0.37 m まで、つまりブレード全体の下にある粒子を、押している粒子として数えます（0.05 m + 刃先から後ろのブレードの T0 の外形の奥行き 0.32 m。面は刃先より最大 0.185 m 後ろ）（`BladeFeeder.hold_behind`、`blade_hold_behind`）。

### 6.2 同じカメラでの比較（T0 と MPM）

表と図 4〜9 の条件（同じ一組の実行。**各 1 回の計測**）:

- genesis-world 1.5.0、物理 100 Hz、制御 20 Hz、ROS なし。MPM は psize 0.05、格子密度 10、substeps 5。
- カメラは **side と closeup の 2 台、640×360、20 Hz、同期の描画**（「カメラなし」の行だけ描画なし）。
- cad_backhoe と cad_dozer の MPM の実行は、バックホウの衝突の板・cad_dozer の排土板の代理が今の形になる前のものです。バックホウの今の板での中身は行の中、cad_dozer の今の代理は §6.1 にあります。
- T0 の行は剛体粒プールなし（`--grains 0`）で、粒子もないので `scene.step()` を呼ばず、物理は 0 です。
- RTF は実行全体の sim 時間 / 壁時計。GPU メモリは `nvidia-smi` の 1 秒ごとの最大で、ほかのプロセスの分（基準 1247 MB）を含みます。

表は [docs/bench/site_granular_compare.csv](bench/site_granular_compare.csv)、図は `scripts/docs_figures/site_granular.py` が作ります（`csv` で表、引数なしで図。Genesis は import しない）。動画は `outputs/videos/site_granular/<機種>/<機種>_<版>/`（`site_grid.mp4`、`site_side.mp4`、`site_closeup.mp4`。コミットしない）。

| 機種 | 版 | RTF | 制御周期の壁時計 平均 / p99（ms） | 物理 / 代理物体 / T0 / 描画（ms/tick） | 粒子 | 運んだ量・移った量 | 追従誤差の最大 | 台帳の最大相対誤差（検査の回数、誤差の件数） | NaN | GPU メモリ最大 |
|---|---|---|---|---|---|---|---|---|---|---|
| cad_dozer | T0（CPU） | 1.30 | 38.3 / 67.3 | 0 / — / 0.73 / 5.68 | — | 重心の移動 4.55 m | — | 1.7e-14（実行の始めと終わり） | — | 1423 MB |
| cad_dozer | T0（GPU） | 1.27 | 39.2 / 69.3 | 0 / — / 0.69 / 5.27 | — | 4.55 m | — | 1.7e-14 | — | 1818 MB |
| cad_dozer | MPM | 0.76 | 65.8 / 81.1 | 7.63 / 0.96 / 0.26 / 2.82 | 20170 | 重心の移動 5.83 m。解放で 2.52 m³ が地面へ、領域の外 0 | 0.25 mm / 0.017° | 3.5e-16（389 回、0 件） | 0 | 1892 MB |
| cad_dozer | MPM・カメラなし | 1.06 | 47.2 / 54.4 | 7.57 / 0.94 / 0.24 / 0 | 20170 | 同上 | 同上 | 同上 | 0 | 1732 MB |
| cad_backhoe | T0（CPU） | 1.11 | 45.1 / 66.6 | 0 / — / 0.60 / 7.12 | — | 旋回の始めの中身 0.156 / 0.166 / 0.201 m³ | — | 0（実行の始めと終わり） | — | 1425 MB |
| cad_backhoe | T0（GPU） | 1.11 | 45.0 / 71.0 | 0 / — / 0.58 / 6.47 | — | 同上 | — | 0 | — | 1826 MB |
| cad_backhoe | MPM | 0.70 | 71.2 / 76.7 | 9.07 / 1.11 / 0.07 / 2.29 | 15452 | 旋回の始めの中身 0.036 / 0.046 / 0.047 m³、終わりに 1.93 m³ が地面へ、領域の外 0。今の歯の板では中身 0.030 / 0.041 / 0.025 m³（別の 1 回） | 0.47 mm / 0.047° | 2.3e-16（865 回、0 件） | 0 | 1893 MB |
| cad_backhoe | MPM・カメラなし | 0.91 | 55.0 / 59.7 | 8.93 / 1.08 / 0.07 / 0 | 15452 | MPM の行（板が今の形になる前の値）と同じ | 同上 | 同上 | 0 | 1737 MB |
| cad_truck | T0（CPU） | 0.90 | 55.6 / 84.2 | 0 / — / 0.60 / 9.31 | — | 荷台に残った量 0 m³ | — | 1.5e-14（実行の始めと終わり） | — | 1441 MB |
| cad_truck | T0（GPU） | 0.87 | 57.2 / 93.8 | 0 / — / 0.57 / 8.86 | — | 0 m³ | — | 1.5e-14 | — | 1834 MB |
| cad_truck | MPM | 0.48 | 104.1 / 129.4 | 7.28 / 1.74 / 0.50 / 9.35 | 31678 | 粒子にした 3.96 m³ → 荷台へ 0.72 m³、地面へ 3.24 m³、領域の外 0。荷台に残った量 0.76 m³（T0 の端数を含む） | 荷台 0.06 mm、あおり 0.82 mm / 0.17° | 1.7e-14（1369 回、0 件） | 0 | 2025 MB |
| cad_truck | MPM・カメラなし | 1.12 | 44.6 / 76.2 | 6.30 / 1.62 / 0.49 / 0 | 31678 | 同上 | 同上 | 同上 | 0 | 1863 MB |

- 「物理」は `scene.step()` の壁時計を**全部の tick で平均**した値です（粒子が有効でない tick も含む。ダンプトラックで粒子が有効なのは t = 46.8〜59.5 s だけですが、粒子モードでは毎 tick step します）。「代理物体」は姿勢と速度を与える時間（`ToolProxy.drive`）。粒子のパッチの管理（読み出し・判定・台帳）は 0.31〜0.58 ms/tick で、CSV の `patch_ms_tick` にあります。
- 「重心の移動」は、地面全体の高さの x 方向の重心が実行の前後でどれだけ動いたか（`height_initial.npy` と `height_final.npy` から）。押土の量の目安で、校正した指標ではありません。
- バックホウ（油圧ショベル）の「中身」は、各サイクルの旋回（`swing_dump`）のあいだの最大で、T0 の積荷の台帳 + バケットが持っている粒子（特権の `GroundTruth`。上位の制御の入力ではない）。
- 追従誤差は代理物体の実際の姿勢と目標の姿勢の差（20 Hz で検査）。5 mm を超えた回数はどの実行も 0。
- 台帳: 粒子モードでは制御周期ごとに検査し、誤差（相対 1e-9 超え）は 0 件。T0 の行は実行の始めと終わりの総量の比較（`volume_rel_error`）。

![cad_dozer・cad_backhoe・cad_truck の RTF と 1 tick あたりの時間](images/granular/site_granular_rtf.png)

*図 4: 機種・版ごとの RTF（左）と、物理 1 tick（10 ms）あたりの壁時計の内訳（右。濃い順に物理、代理物体、T0 の地形、パッチの管理、描画、その他）。図のカメラ 2 台の同期の描画では、MPM の RTF はブルドーザー 0.76、バックホウ 0.70、ダンプトラック 0.48 で、どれも 1 に届かなかった。カメラなしではブルドーザー 1.06、ダンプトラック 1.12 が 1 を超え、バックホウは 0.91。図のバックホウの substeps 2・3 の棒は、今のコードでは substeps 5 に引き上げられる設定の実行（§2.2）。図の名前は `cad_` を省いた短い名前（dozer = cad_dozer、backhoe = cad_backhoe、truck = cad_truck）。*

![バックホウのバケットとダンプトラックの荷台の中身](images/granular/site_granular_contents.png)

*図 5: 左はバックホウのバケットの中身（m³）の時間変化（T0 の積荷 + バケットが持っている粒子）。T0 は旋回の始めで 0.156〜0.201 m³、MPM は 0.036〜0.047 m³。今の歯の板の MPM は 0.025〜0.041 m³（表の行）。右はダンプトラックの荷台の中身。T0 は約 53.5 s に空になる。MPM は約 51 s までに 0.7 m³ まで減るが、そこから先はほとんど出ない。*

![ブルドーザーの side カメラでの比較](images/granular/site_frames_cad_dozer_side.jpg)

*図 6: cad_dozer の side カメラ。上が T0、下が MPM。列は押土中（4.0 s・7.0 s）、ブレードを上げたところ（9.5 s）、終わり（18.5 s）。T0 の行の畝は T0 の高さ場のメッシュ（表示）。MPM の行の粒の模様は Genesis の粒子そのもので、9.5 s ではブレードの後ろに粒子が少し残る。18.5 s の MPM の山は解放のあとの T0 の高さ場で、押し出された位置は T0 より先（重心の移動 5.83 m 対 4.55 m）。*

![バックホウの closeup カメラでの比較](images/granular/site_frames_cad_backhoe_closeup.jpg)

*図 7: cad_backhoe の closeup カメラ。1 回目のサイクルの掘削（4.0 s）・巻き込み（6.5 s）・旋回（8.5 s）・ダンプ（11.0 s）。4.0 s の時点で、MPM の山は T0 の山より低く広い（粒子にしたあと崩れた）。バケットに入る量が少ないので、旋回中のバケットの中はほとんど見えない。*

![ダンプトラックの side カメラでの比較](images/granular/site_frames_cad_truck_side.jpg)

*図 8: cad_truck の side カメラ。傾けている途中（48・51・55 s）と、荷台を下ろして走り出したところ（62 s）。MPM では荷台の後ろに粒子が流れ出て山になる（62 s の山は解放のあとの T0 の高さ場）。T0 の山より小さいのは、荷台に 0.76 m³ が残ったため。*

![ダンプトラックの closeup カメラでの比較](images/granular/site_frames_cad_truck_closeup.jpg)

*図 9: 図 8 と同じ時刻の closeup カメラ。MPM の 51・55 s では荷台の後ろの端に粒子の山がたまり、62 s でも荷台の中に土が残っているのが見える。T0 の 48 s の荷台の中の灰色の面は T0 の積荷の表示（台帳から描いたもので、粒子ではない）。*

読み方（言えること・言えないこと）:

- **速さ**: 同じカメラでは、MPM はどの機種でも RTF 1 に届かなかった（0.48〜0.76）。T0 との差の大部分は MPM の物理（6.3〜9.1 ms/tick、substeps 5）と代理物体の駆動（0.9〜1.7 ms/tick）。描画は、ブルドーザーとバックホウでは MPM のほうが短かった（5.68 → 2.82、7.12 → 2.29 ms/tick）。理由は未確認（パッチの中の T0 の面がほぼ平らになり、メッシュの更新が減るためと推定）。ダンプトラックは T0 でも描画が 9 ms/tick 前後と重い。プロジェクトの目標の RTF ≥ 1 は粒子モードでは目標外。
- **バックホウの保持量は、今の歯の板の MPM で T0 の 0.12〜0.25 倍**（旋回の始めの中身 0.030 / 0.041 / 0.025 m³ 対 T0 0.156 / 0.166 / 0.201 m³、各 1 回）。見せるためのもの（showcase）として受け入れています。作業成立性（何 m³ 運べるか）の評価には T0 を使ってください。原因は板の厚み（5 cm）と格子の粗さと推定していますが、検証していません。
- **ダンプトラック**: T0 では荷台が空になるが、MPM では 0.76 m³（粒子にした量の約 19%）が荷台に残った。画像では、荷台の後ろの地面にできた粒子の山が荷台の後ろの端まで届き、流れ出しをふさいでいるように見える。原因は未確認。
- **ブルドーザー**: MPM でも畝が押土として押し出され、解放で全量（2.52 m³）が地面の升へ戻った。押し出された位置は T0 より先だった（重心の移動 5.83 m 対 4.55 m）。どちらが正しいかは言えない（材料も反力も未校正）。
- **GPU メモリ**: MPM の最大はカメラ込みで 1.89〜2.03 GB、T0（GPU）は 1.82〜1.83 GB（どちらも基準 1.25 GB を含む）。
- 機械の脚・履帯・車体は粒子に触れないので、粒子の中をすり抜けて見えます（代理物体は道具だけ）。

再現（各 1 回。Genesis の実行は 1 本ずつ）:

```bash
CAM="--cameras side,closeup --res 640x360 --camera-hz 20 --render sync"
OUT=outputs/videos/site_granular/<機種>
run_site.py --machine <機種> --motion kinematic --granular-scene <場面> --grains 0 --device cpu $CAM --out $OUT --tag t0_cpu     # T0（GPU は --device gpu --tag t0_gpu）
run_site.py --machine <機種> --motion kinematic --granular mpm --granular-scene <場面> --device gpu $CAM --out $OUT --tag mpm
run_site.py --machine <機種> --motion kinematic --granular mpm --granular-scene <場面> --device gpu --out $OUT --tag mpm_nocam
scripts/docs_figures/site_granular.py csv && scripts/docs_figures/site_granular.py
```

GPU メモリと RSS は、実行のあいだ `nvidia-smi`（1 秒ごと）と `/usr/bin/time -f %M` で取った値です（`run_site.py` の出力ではありません）。

## 7. ハイブリッド: 掘った分だけ粒子、落ちたら高さ場（実験）

### 7.1 何をするか

- 地山は T0 の高さ場のままです。**道具（バケット）が削った量だけ**を MPM の粒子にします。削った量は T0 から引かれ、同じ量の粒子が道具の速度をもって置かれます。
- 粒子を置く場所（`spawn`）:
  - `bucket`（既定）: バケットの中に、深い順に置きます。置き場所は衝突の板の外形（§3.3）の中の psize 間隔の格子で、どの辺と側板からも板の厚さ + psize/4 離します（`bucket_fill_lattice`）。板の中から始まる粒子はありません。
  - 格子が尽きた分は、削った位置に置きます。バックホウのバケットでは、その位置を内側のいちばん近い点へ移します（`clamp_into_plates`。T0 の削りは `profile_xz` の範囲で、このバケットでは天板より上のピンのボスまで届くため）。
  - `cut`: 削った位置に置きます。粒子がバケットの口から流れ出て、ほとんど運べませんでした（§7.4）。
- 量はバケットの容量まで、バックホウのバケットでは板の外形が囲む体積（§3.3）までです。残りの削った分は T0 のまま前へ押されます。
- 粒子が T0 の面に触れると、1 個ずつその下の柱に戻ります（20 Hz）。こぼれた土は地面の高さ場になります。
- バケットが領域から出る、または天井に近づくと、バケットの中の粒子は T0 の積荷（payload）になります。荷台へのダンプは T0 の通常の積込みです。
- `region` の方式（§1〜§6）はパッチの中の柱を**全部**粒子にします。`cut` は削った分だけなので、粒子の数が少なく、パッチの箱を大きくできます。
- 台帳（T0 + 積荷 + 粒子 + 荷台）は制御周期ごとに検査します。

### 7.2 機種ごとの設定ファイル

キー、引く順番、用意したファイルは §2.3 にあります。

### 7.3 複数台（fleet）のしくみ

- `tool: cut` の機械が **1 つの MPM の箱**を共有します（Genesis の scene に MPM のソルバーは 1 つ）。箱はそれぞれの領域を囲む最小の直方体です。既定の領域は、バックホウが山とトラック A の荷台を含む範囲、ローダーが山の掘削面のまわりです。2 台とも `cut` だと、箱は約 14 × 33 × 5.3 m になります。
- 荷台は高さ場のままです（fleet では `bed: t0` だけ）。荷台に落ちた粒子はその荷台の積荷になります。
- 粒子を動かすのは、1 台のときと同じ `scene_particles.SceneParticles` です。道具ごとに自分の領域があり、始まりと終わりも別々です。ある道具が終わっても、ほかの道具が持っている粒子と、ほかの道具の有効な `region` のパッチの中の粒子はそのまま残ります。
- 道具の代理物体は `gs.morphs.MeshSet`（板ごとの凸の形）で、トラック・地面・ほかの代理物体とは剛体として接触しません。
- 粒子は GPU のみで、`bed: unload` は起動時のエラーになります。MPM の substeps は格子に合わせて引き上げます（§2.2）。`tool: region` も使えます（§9.2）。

### 7.4 計測（各 1 回、genesis-world 1.5.0、psize 0.05 m）

この節の実行はどれも、地面の斜面のならし方の既定（`--relaxation`）が `isotropic` になる前のものです。

**1 台**: ホイールローダー（`run_dig.py`、cad_wl、カメラは side と closeup の 2 台、同期の描画。行は [docs/bench/granular_cad_wl.csv](bench/granular_cad_wl.csv) から）と、バックホウ（`run_site.py`、今の歯の板）:

| 場面 | 方式 | バケットの粒子の最大 | 運んだ量 | RTF |
|---|---|---|---|---|
| cad_wl・small_pile | `region` | 1.33 m³ | 1.208 m³ | 0.97（カメラ 2 台）、1.49（カメラなし） |
| cad_wl・small_pile | `cut`・spawn cut | 1.12 m³ | **0.79 m³**（1.97 m³ は地面へ戻る） | 0.89（カメラ 2 台） |
| cad_wl・small_pile | `cut`・spawn bucket | 1.345 m³ | 1.345 m³、t = 8 s で 2151 kg | 0.97（カメラ 2 台）、1.49（カメラなし） |
| cad_wl・face | `cut`・spawn bucket | 4.06 m³ | **4.03 m³** | 0.76（カメラ 2 台） |
| cad_backhoe・small_pile | `cut`・spawn bucket | 0.097 m³（板の外形の体積 0.096 m³。T0 0.156 m³） | 3 サイクルの旋回の終わりで 0.093 / 0.096 / 0.094 m³、地面へ（ダンプ先に荷台なし） | 0.996（カメラ 2 台、ego と side、描画は既定の `deferred`） |

cad_backhoe の行のコマンド: `run_site.py --machine cad_backhoe --motion kinematic --granular mpm --granular-scene small_pile --granular-scheme cut --quality fast --cameras ego,side`。

**複数台**（`run_fleet.py --models cad --motion kinematic`、バックホウ 2 サイクル・ローダー 2 回の積込み）。条件:

- トラックの積荷は report.json の値です。カメラのある行は同期の描画です。
- 「T0 のみ」の行は剛体粒プールなしです。今の既定で同じ条件にするには `--grains 0` を付けます。
- どの行も、ローダーのバケットの衝突の板が今の形になる前の実行です。バックホウが `cut` の行は、バックホウの衝突の板が今の形になる前の実行でもあります。
- カメラなしの `cut` の行は、`--device gpu --granular-config <設定> --cycles 2 --passes 2 --seconds 60` で流しました。

| 設定 | 格子 / substeps | カメラ | トラック A（バックホウ） | トラック B（ローダー） | 代理物体の追従誤差の最大 | RTF |
|---|---|---|---|---|---|---|
| T0 のみ（`--grains 0` 相当） | — | なし | 0.0632 m³ | 9.479 m³ | — | 2.79 |
| ローダーだけ `cut` | 10 / 5 | なし | （T0）0.0632 m³ | 9.456 m³ | 0.048 mm | 0.97 |
| ローダーだけ `cut` | 20 / 10 | loader・ego_loader | （T0） | 9.426 m³ | 1.90 mm | 0.25（T0 のみ・同じカメラ 0.29、別の実行） |
| バックホウだけ `cut` | 10 / 5 | excavator・ego_excavator | **0.0180 m³** | （T0） | 0.019 mm | 0.26 |
| バックホウだけ `cut` | 20 / 10 | excavator・ego_excavator | **0.0336 m³** | （T0） | 0.019 mm | 0.27 |
| 2 台とも `cut` | 10 / 5 | なし | 0.0180 m³ | 9.456 m³ | 0.048 mm | 0.89 |
| 2 台とも `cut` | 20 / 10 | なし | 0.0336 m³ | 9.374 m³ | 0.87 mm | 0.38 |

- fleet のバックホウだけ `cut` は 2 回流し、積荷の量は 2 回とも同じ値でした（GPU でも同じ結果）。
- `cut` は 1 台でもスロットを使い回します。使い回すスロットの CPIC の法線は 0 に戻します（§7.5）。
- 台帳の誤差はどの実行も 0 件（最大相対誤差 3.7e-15 以下）、NaN 0、`proxy_jumps` は空。fleet の GPU メモリ（nvidia-smi、ほかのプロセスを含む）は 2.3〜2.5 GB。
- ローダー: 掘削中にバケットの粒子は最大 3.95〜3.99 m³ になり、山から離れたとき T0 の積荷に変わり、トラック B の積荷は T0 とほぼ同じ（99.4〜99.8%）でした。
- バックホウ: 掘削の終わりから巻き込みの始め（t≈5.6〜6.4 s）に、粒子がバケットの口から流れ落ちます（別の実行の ego カメラの映像で確認）。トラック A に届いたのは T0 の 28〜53% です。デモの動きは見せるためのもので、粒子向けには調整しません。**fleet のバックホウの運搬量は T0 で評価してください。**
- 2 台とも `cut` は格子 20 でも使えます。ローダーだけ `cut` は RTF が一番高い組み合わせです。
- 時間の大部分は MPM の物理です。カメラなしで、ローダーだけ `cut` の RTF は 0.97（T0 のみ 2.79）でした。

### 7.5 スロットを使い回すときの CPIC の法線のリセット

**原因（Genesis 1.5.0 の挙動）**: CPIC では、粒子ごと・剛体のジオメトリごとに「粒子が最後に見た側」の法線（`MPMState.particles_cpic.rigid_normal`）を持ちます。これは同じ側にいる間だけ更新され（`legacy_coupler.py` の `kernel_mpm_surface_to_particle`）、0 に戻るのは scene の build のときだけです。`set_particles_pos` は変形（F・C・Jp）しか戻しません。方式 `cut` は空いたスロットを使い回すので、前にバックホウのバケットの中にいたスロットを約 24 m 離れたローダーのバケットに置き直すと、バックホウの板の法線が残ります。すると p2g ではまわりの升がすべて「バックホウの板の向こう側」と判定され、g2p では距離の制限なしにバックホウの板と衝突したことになり（influence 1.0）、反力がバックホウの代理物体に約 24 m の腕で加わります。fleet で 2 台とも `cut` のとき、ローダーが多くの粒子を持ち、バックホウが使っていたスロットまで使うと起きます。自由な箱の上に置いたスロットを 8 m 先へ置き直すと箱が回り出す最小の再現（GPU のテスト）で確かめられます。

**対策**: `GenesisParticlePatch` がスロットを使い始めるとき（`spawn`・`activate_from`・`warmup_begin`、MPM で CPIC のときだけ）、そのスロットの法線をすべてのジオメトリ・環境で 0 にします（`reset_cpic_normals`）。0 の法線は一度も使っていないスロットと同じ扱いで、次の substep で今いる側の法線を取ります。fleet・site（`genesis_site`）・ホイールローダーの backend は同じパッチを使うので、すべてに効きます。Genesis の内部の配列の形に依存するため、`tests/test_granular_cpic_reset_genesis.py`（GPU）がリセットなしの対照で現象がまだ起きることも確かめます。

**確認**: リセットありで、§7.4 のカメラなしの実行の代理物体の追従誤差は、最大 0.048 mm（格子 10）・0.87 mm（格子 20）で、`proxy_jumps` は空です。5.4 s までの診断（同じ場面、tick ごと）では、バックホウ 0.02 mm、ローダー 0.05 mm（格子 10）・0.87 mm（格子 20）でした。

**限界**: 1 substep で薄い板を突き抜けた粒子にも、古い法線が残ります（Genesis の設計で、このリセットの対象外）。

## 8. 大きな粒子（psize 0.2・0.3 m、実験）

### 8.1 何が変わるか

- `psize` は T0 の升（0.1 m）の整数分の 1 だけでなく、**整数倍（0.2・0.3 m）**も使えます。fleet の升の既定は 0.2 m なので、psize 0.3 には `--cell 0.1` が要ります。0.15・0.25 のような半端な値は起動時のエラーです（`lattice_ratio`）。
- 粒子 1 個が k×k 升（k = psize / 升の大きさ）を覆います。T0 → 粒子は k×k のブロック（格子に揃えたもの）ごとに floor(V / psize³) 個を置き、粒子 → T0 は粒子が覆う升に面積の重なりで分けて積みます（1 升に 0.8〜2.7 m の柱が立たない）。
- 1 tick に削る量が粒子 1 個（0.2 m で 0.008 m³）に届かないことがあります。その端数は削った升に戻し、次の tick にまた削ります。前へ押し出して失うことはなく、台帳は毎 tick 正確です。テレメトリの削った量と切削の力は、戻した分を引いた正味の値です。
- 大きな粒子の自動の値と、0.05 m の値（psize 0.1 以下では格子 10 で、許容は psize と同じ）。上限は `run_dig.py` と `run_fleet.py` の値です。`run_site.py` の上限は §2.2 の `--particle-budget` にあります:

| psize | MPM の格子（1 m あたり） | 粒子の上限（同じ約 4.1 m³） | 保持の判定の許容 |
|---|---|---|---|
| 0.05 | 10 | 32768 | 0.05 m |
| 0.2 | 2.5 | 512 | 0.05 m |
| 0.3 | 1.67 | 152 | 0.05 m |

- 格子の 1 升が粒子より小さい設定（psize × 格子密度 > 1）は大きな粒子ではエラーです。
- **バックホウ（cad_backhoe、バケットの内幅 0.36 m）は 0.2 m 以上の粒子を使えません**。粒子が横に 3 個並ばない道具に粒子を指定すると、起動時にエラーになり、`tool: t0` にするよう案内します（黙って T0 にしない）。

設定ファイルとコマンドは §2 にあります（`coarse_0.2.yaml`、`coarse_0.3.yaml`、`fleet_loader_cut_coarse.yaml`）。

### 8.2 計測（各 1 回、genesis-world 1.5.0）

2 つの表の条件: 粒子の行は、CPIC の法線のリセット（§7.5）ありです。この節の実行はどれも、地面の斜面のならし方の既定（`--relaxation`）が `isotropic` になる前のものです。

**1 台**: ホイールローダー（`run_dig.py`、cad_wl、small_pile、`cut`・spawn bucket、カメラ side・closeup、同期の描画、15 s。[docs/bench/granular_cad_wl.csv](bench/granular_cad_wl.csv) の `psize*_15s` の行）:

| psize | 格子 | 作った粒子 | バケットの粒子の最大 | 積荷へ | 地面へ | RTF |
|---|---|---|---|---|---|---|
| 0.05 | 10 | 10756 | 1.345 m³ | 1.345 m³ | 0 | 0.98 |
| 0.2 | 2.5 | 170 | 1.360 m³ | 1.360 m³ | 0 | 1.11 |
| 0.3 | 1.67 | 49 | 1.323 m³ | 1.323 m³ | 0 | 1.15 |

**複数台**（`run_fleet.py --models cad --motion kinematic`、既定の 6 サイクル・2 回の積込み、カメラ loader・ego_loader、同期の描画、96 s、ローダーだけ粒子）。条件:

- 「T0 のみ」の行は剛体粒プールなしです。今の既定で同じ条件にするには `--grains 0` を付けます。
- どの行も、ローダーのバケットの衝突の板が今の形になる前の実行です。地形の升の大きさは記録にありません。

| 設定 | 格子 / substeps | 作った粒子 | バケットの粒子の最大 | トラック B | 代理物体の追従誤差の最大 | RTF |
|---|---|---|---|---|---|---|
| T0 のみ（`--grains 0` 相当） | — | — | — | 8.470 m³ | — | 0.30 |
| psize 0.05 | 10 / 5 | 67422 | 3.99 m³ | 8.456 m³ | 0.048 mm | 0.25 |
| psize 0.2 | 2.5 / 5 | 968 | 3.98 m³ | 8.464 m³ | 0.15 mm | 0.26 |
| psize 0.3 | 1.67 / 5 | 286 | 3.97 m³ | 8.463 m³ | 0.065 mm | 0.26 |

- 台帳の誤差はすべて 0 件（最大相対誤差 1.3e-15）。代理物体の追従誤差は 0.15 mm 以下、`proxy_jumps` は空。GPU メモリ 2.1〜2.2 GB（report.json の `gpu_mem_mb`。nvidia-smi の 1 秒ごとの最大は 2.4〜2.5 GB）。
- 単体（cad_wl、上の表で 170・49 個、下の画像の実行で 169・49 個）では粒子の数が上限より少なくスロットを使い回しません。fleet では使い回します（作った粒子 968・286 個、上限 512・152 個）。
- 大きな粒子では粒子の数が 1/70〜1/230 になりますが、fleet の RTF は変わりません（時間の大部分は描画と機械・トラックの剛体）。
- 大きな粒子はバケットからあまりこぼれません（cad_wl。上の表では地面へ 0.2 m・0.3 m とも 0、下の画像の実行では 0 と 0.081 m³）。粒子 1 個が 8〜27 L なので、こぼれ方や流れ方の細かさは失われます。

**画像**（cad_wl、各 1 回。cad_wl のバケットの板を内側の外形に置く前の実行）:

- 設定: small_pile、`coarse_0.2.yaml`／`coarse_0.3.yaml`、カメラ side・closeup、15 s、描画 `deferred`、genesis-world 1.5.0。
- タイルは、closeup の動画から t = 2〜12 s の 6 枚を並べたものです。`scripts/docs_figures/granular.py coarse_sheet` で作ります（出力は `outputs/docs_shots/granular_coarse_p<psize>/`、コミットしない）。
- t = 4・6 s のバケットの中の球が粒子です。解放のあと（t = 8 s 以降）のバケットの中の面は、T0 の積荷の表示です。

| psize | 作った粒子（上限） | バケットの粒子の最大 | 積荷へ | 地面へ | RTF |
|---|---|---|---|---|---|
| 0.2 | 169（512） | 1.352 m³ | 1.352 m³ | 0 | 1.00 |
| 0.3 | 49（152） | 1.323 m³ | 1.242 m³ | 0.081 m³ | 1.12 |

値は report.json から取りました。喪失は 0、台帳の最大相対誤差は 6.9e-16 です。

![大きな粒子 0.2 m（cad_wl、closeup、t = 2〜12 s）](images/granular/coarse_cad_wl_closeup_p0.2.jpg)
![大きな粒子 0.3 m（cad_wl、closeup、t = 2〜12 s）](images/granular/coarse_cad_wl_closeup_p0.3.jpg)

## 9. ブルドーザーの `cut` と fleet の `region`（実験）

### 9.1 ブルドーザー（cad_dozer）の `cut`

- 地面は T0 のまま。刃先が small_windrow の領域にある間、**ブレードの前の帯**（刃先から 1.5 m 先まで、ブレード幅 + 0.1 m、刃先の高さより上）の T0 をその場で粒子にします（`BladeFeeder`）。ブレードが押している粒子は粒子のまま、置いていかれた粒子（ブレードを上げたあとの山、端からのこぼれ）は T0 に触れると 1 個ずつ T0 に戻ります。
- バケットの `cut`（§7）と違い、T0 が削った分をそのまま粒子にはしません。ブレードの T0 の外形は排土板の前面より後ろにあり、そこに置いた粒子はブレードの後ろに残るためです。
- 台帳は毎 tick 正確です（`dynamic_volume` = 有効な粒子 × psize³）。

```bash
scripts/run_site.py --machine cad_dozer --motion kinematic --granular-config configs/granular/dozer_cut.yaml --device gpu --cameras ego,side --render sync
scripts/run_site.py --machine cad_dozer --motion kinematic --granular-config configs/granular/dozer_cut_0.1.yaml --device gpu --cameras ego,side --render sync   # 0.1 m
```

計測（各 1 回、genesis-world 1.5.0、カメラ ego・side 640×360・20 Hz・同期の描画、`--seconds 40`、場面は 19.45 s で終わる。排土板の代理が今の形になる前の実行）:

| psize | 粒子にした量（個） | ブレードの前の最大 | 地面へ戻った量 | 重心の移動 | 台帳の誤差 | 追従誤差の最大 | RTF | 物理 ms/tick | GPU メモリ |
|---|---|---|---|---|---|---|---|---|---|
| 0.05 | 2.613 m³（20,903） | 2.54 m³ | 2.613 m³（領域の外 0） | 5.82 m | 0 件（390 回、6.9e-16） | 0.22 mm / 0.020° | 0.61 | 6.9 | 1591 MB |
| 0.1（格子 5、上限 4096） | 2.564 m³（2,564） | 2.56 m³ | 2.564 m³（領域の外 0） | 5.87 m | 0 件（390 回、1.0e-15） | 0.26 mm / 0.022° | 0.79 | 5.6 | 1533 MB |

- 重心の移動（地面全体の高さの x 方向の重心が前後でどれだけ動いたか、§6.2）は `region` の 5.83 m とほぼ同じで、T0 は 4.55 m。
- 画像（ego・side）: 畝の前から順に粒子になり、ブレードの前に粒子の山ができて押され、ブレードを上げて下がると山が T0 の山に戻る。ブレードの端の外に T0 の細い筋（こぼれた粒子が戻ったもの）が残る。
- 0.05 m は同じコマンドを 2 回流して同じ量。0.1 m では粒子にならなかった端数（削った升へ戻した量）の合計が 0.040 m³（0.05 m は 0.005 m³）。
- GPU メモリは report.json の `gpu_mem_mb`（ビルド後の nvidia-smi、ほかのプロセスを含む）。
- 今の代理（§6.1）での値（同じ設定ファイルとカメラに `--quality fast`、描画は既定の `deferred`、各 1 回）:
  - 0.05 m: 粒子にした量 2.594 m³（20,748 個、地形の 73 tick）、ブレードの前は最大 2.56 m³、台帳の誤り 0 件、RTF 0.887（ego と side のカメラあり）。
  - 0.1 m: 2.564 m³（表と同じ）。
  - ブレードの前の山は、ブレードを上げている間は粒子のままで、後退中（約 12.65 s から）に T0 に戻ります。押している粒子の帯はブレード全体の下まで届きます（§6.1）。重心の移動は未計測です。

### 9.2 fleet の `region`

- `tool: region` のローダー・バックホウは、刃先が自分のパッチに入ると、パッチの T0 の柱を静止した粒子にします。刃先が出るとバケットの粒子はその機械の T0 の積荷へ、パッチの中のほかの粒子は下の升へ戻ります（単体のホイールローダーの `region` と同じ）。1 つの MPM の箱を `cut` の機械と共有できます。
- パッチ（`genesis_fleet.default_region_patch`）: ローダーは山の掘削面（3 本の掘削線を覆う幅、奥行きは上限に合わせて縮める）、バックホウは掘削の範囲。粒子の上限を `region` の機械の数で等分した数に収め、端は地形の升の境にそろえます。バックホウはパッチの中で T0 のバケットを止めます（`run_site.py` と同じ）。
- report.json の `particle_mode.scheme` は `region`（機械ごとは `schemes`）。

```bash
scripts/run_fleet.py --models cad --motion kinematic --device gpu --granular-config configs/granular/fleet_region.yaml \
    --cameras overview,ego_excavator,ego_loader,ego_truck_b --stream-video --render sync
```

計測（1 回、genesis-world 1.5.0、上のコマンド、カメラ 4 台 640×360・20 Hz・同期の描画、既定の 6 サイクル・2 回の積込み、106.75 s）:

| 項目 | ローダー | バックホウ |
|---|---|---|
| パッチ | x 8.2〜10.0、y −26.8〜−21.2 | x 1.0〜5.0、y ±1.2 |
| 有効化 | 2 回（28,478 個、17,901 個） | 7 回（各 28,966〜30,181 個） |
| 解放でバケットの積荷へ | 1.101 / 0.215 m³ | 0〜0.010 m³（解放の前にバケットに入っていた量は最大 0.058 m³） |
| トラックの積荷 | B 8.132 m³（このほか 1.870 m³ が荷台の壁を越えた） | A 0.031 m³ |

- 台帳の誤差 0 件（2135 回、最大相対誤差 3.5e-16）、NaN・領域の外 0、代理物体の追従誤差の最大 0.23 mm。RTF 0.35（カメラ 4 台、`--stream-video`）、GPU メモリ 2411 MB（report.json）。粒子にした量の合計 31.8 m³ のうち 28.7 m³ が地面へ戻った。
- ローダー: 刃先がパッチに入ると掘削面が粒子になり、バケットの前に粒子が入る。奥行き 1.5 m を越えると解放され、その先は T0 で掘る（単体の face と同じ）。解放のあと、パッチの縁に T0 の垂直な壁が残る（画像で確認）。
- バックホウ: パッチの粒子は崩れて掘削面が平らに広がり、バケットにはほとんど入りません。**fleet のバックホウの運搬量の評価には T0 を使ってください**（§7.4 と同じ）。
- トラックの積荷は、小さな違いで変わります。動力学的な型で、ローダーの出発位置を最大 5 mm ずらして 10 回流すと、トラック B の積荷は 4.8〜7.4 m³（平均 5.6）でした。
