# 3D LiDAR の点群の見え方（可視化と所見）

[English](lidar_viz.md) | 日本語

屋根の 3D LiDAR（COARIA のレイキャスター）が、機械のモデル・ダンプトラック・積荷・地形をどう捉えるかを動画と静止画で確かめるための道具と、その結果をまとめる。LiDAR は機械とトラックを、描画と同じ表示用（visual）の三角形メッシュで見る（§5）。

- 点群の作り方そのもの（地形の高さ場、外側の平面、`lidar_objects`）は [ros2_sensors.ja.md §17.3](ros2_sensors.ja.md#173-いつどこで撃つか) と §5 を参照。
- ここで使うヒットのラベルと、絵を描くための世界座標の姿勢は **描画とテストのための真値** で、観測にも上位の制御の入力にも入れない。公開する点群（`SensorFrame`、ROS 2 の PointCloud2）はラベルの有無で変わらない（ビット単位で同じ。試験あり）。

## 目次

<!-- toc:start -->
- [1. 使い方](#1-使い方)
- [2. ラベル（opt-in の API）](#2-ラベルopt-in-の-api)
- [3. 結果（各 1 回）](#3-結果各-1-回)
- [4. 所見](#4-所見)
- [5. メッシュへの当て方](#5-メッシュへの当て方)
  - [5.1 当てる形と計算](#51-当てる形と計算)
  - [5.2 三角形の数](#52-三角形の数)
  - [5.3 スキャン時間と RTF（1 回ずつの計測）](#53-スキャン時間と-rtf1-回ずつの計測)
  - [5.4 試験で確かめていること](#54-試験で確かめていること)
- [6. 残る課題](#6-残る課題)
<!-- toc:end -->

## 1. 使い方

venv を有効にして、リポジトリのルートで実行する（[manual.ja.md §2.2](manual.ja.md#22-インストール)）。

```bash
# cad_backhoe・cad_backhoe20・cad_dozer・cad_truck（SiteJointBackend、run_site のシナリオ）。既定は動力学的な型
PYTHONPATH=src python scripts/viz_lidar.py --machine cad_backhoe
PYTHONPATH=src python scripts/viz_lidar.py --machine cad_backhoe --motion kinematic
PYTHONPATH=src python scripts/viz_lidar.py --machine cad_backhoe20
PYTHONPATH=src python scripts/viz_lidar.py --machine cad_dozer
PYTHONPATH=src python scripts/viz_lidar.py --machine cad_truck
# ホイールローダーの積込み（GenesisWheelLoaderBackend、cad_wl + cad_truck、既定は動力学的な型）
PYTHONPATH=src python scripts/viz_lidar.py --scene truck_loading
# 近くから見る
PYTHONPATH=src python scripts/viz_lidar.py --machine cad_backhoe20 --motion dynamic \
    --camera closeup --view-dist 9 --seconds 15 --tag closeup
# CPU だけのスキャン時間（Genesis なし）
env -u PYTHONPATH PYTHONPATH=src python scripts/bench_lidar_mesh.py
```

- LiDAR は `roof` 1 台、`lidar_objects="all"`（自機のリンク、トラック、積荷、岩）、パターンは `generic32`（`--pattern generic16` で既定の 16 チャンネル）、10 Hz、lockstep（`lidar_wait=True`。スキャンを 1 つも落とさない）。
- cad_backhoe・cad_backhoe20・cad_dozer・cad_truck は、決まった関節速度の列（旋回・ブーム・アーム・バケット、排土板、荷台、短い走行）を `SiteJointBackend.send_command` で送る。作業計画ではない（デモは物理・描画・センサーの確認と紹介だけ）。積込みは既存のデモの上位の制御（1 パス）を動かす。
- 現場の地形は、機械の出発点の周りに `--grid` m（既定 30 m）四方を含むよう広げる。cad_backhoe のシナリオの格子は 10 m × 10 m しかなく、下向きのチャンネルの多くが格子の外の平面に落ちるため（`tests/test_lidar_backends.py` の既知の制約）。
- 出力は `outputs/lidar_viz/<machine|truck_loading>_<motion>[_tag]/`（git の対象外）: `lidar.mp4`（10 fps、1 スキャン 1 フレーム）、`still_<k>.png`、`report.json`（ラベル別の点の数、`lidar_stats`、使ったカーネル `mesh_kernel`、設定）。
- 画面: 左は Genesis のカメラ（既定 `chase`、同じ刻みに `sync` で描いた画像）に、バックエンドのピンホールの内部パラメーター（`camera_intrinsics`）とカメラの姿勢で点を投影したもの。右は世界の軸に合わせた 3D の透視図（現場では機械を追う。積込みは固定）、30 m 四方の俯瞰図（灰色の枠は地形の格子）、凡例、時刻、点の数、スキャンの時間。
- 色: 自機は暖色で部位ごとに決まった色（車体・旋回体は赤、ブームは橙、アームはマゼンタ、バケットは白、排土板と荷台は黄。どの実行でも、運動学的な型でも動力学的な型でも同じ色）。ほかのリンク（シリンダーなど）は薄い赤・薄い紫などの色。トラックは青系（車体は薄い青、ホイストのシリンダーは水色、荷台とあおりは青、車輪は紺）、積荷は砂色、岩は濃いピンク、格子の中の地形は緑の濃淡で高さ（床が濃く、床から 2.5 m で明るい）、格子の外の平面は灰色。カメラの画像との奥行きの比較はしていない（遠い点から順に描くだけ）。LiDAR には見えてカメラからは隠れている点も描かれる。採石場の壁などの背景は LiDAR のモデルにないので、灰色の平面の点がカメラの画像では壁の上に描かれることがある。
- Genesis を使う。GPU・GL を使う他の作業とは 1 つずつ走らせる。

## 2. ラベル（opt-in の API）

- `coaria.rendering.lidar_model.scan_heightfield(..., return_labels=True)` は `(点群, ラベル)` を返す。ラベルは int32 で、`LABEL_TERRAIN`（-1、格子の中の地形）、`LABEL_GROUND_PLANE`（-2、格子の外の平面）、0 以上はぶつかった物体の番号。
- 物体の名前は `LidarObjects.object_names()`（箱、球、高さ場、メッシュの順）。`"link:<リンク名>"`（自機）、`"truck:<リンク名>"`（cad_truck。汎用のトラックは `"truck:body"`）、`"load"`（荷台の積荷・cad_truck 自身の荷）、`"rock"`。名前のない物体は `"box"` / `"sphere"` / `"field"` / `"mesh"`。
- `coaria.rendering.lidar_objects.intersect(..., return_index=True)` は距離と法線に加えて物体の番号を返す。
- バックエンド（`SiteJointBackend`、`GenesisWheelLoaderBackend`）: `enable_lidar_debug(maxlen)` の後、`drain_lidar_debug()` が点群ごとに `LidarDebug`（名前、epoch、stamp、ラベル、物体の名前、そのスキャンに使ったセンサーの世界の姿勢）を返す。`drain_lidar()` の点群とは stamp で対応する。既定（呼ばない）では何もしない。
- 費用: ホストの CPU で cad_backhoe のメッシュ（14 リンク、70,648 三角形）、30 m の格子で、ラベルあり・なしのスキャンは generic16 で 4.9 / 4.7 ms、generic32 で 13.6 / 12.7 ms（各 7 回の中央値、1 回の計測）。

## 3. 結果（各 1 回）

[manual.ja.md §2.1](manual.ja.md#21-確認済みの環境) の環境（Python 3.12.16、Genesis 1.5.0、NumPy 2.5.5、numba 0.68.1）、`--quality fast`、896×504、generic32、`lidar_objects="all"`、lockstep、カメラは `chase`。現場は 30 s（300 スキャン）、積込みは 70 s（700 スキャン、1 パスは約 45 s で終わる）。点の数は 1 スキャンの平均（32768 本のうち、上向きなどで返らない線を除く）。メッシュのカーネルはどれも numba で、飛ばしたスキャンは 0。

| 実行 | 点 | 地形 | 平面 | 自機のリンク | トラック・積荷 | scan_ms 平均 | 物体の数 |
|---|---|---|---|---|---|---|---|
| cad_backhoe 運動学的な型 | 16231 | 9649 | 4429 | 2152（ブーム 1710、アーム 229、バケット 158、トリム 42、シリンダー 13） | — | 37.1 | 14 |
| cad_backhoe 動力学的な型 | 16333 | 9906 | 4275 | 2152（同上） | — | 37.3 | 14 |
| cad_backhoe20 動力学的な型 | 15113 | 3535 | 4951 | 6627（ブーム 3414、旋回体 2508、ブームのシリンダーのロッド 286、バケット 283、アーム 132） | — | 42.2 | 15 |
| cad_dozer 運動学的な型 | 12657 | 3903 | 6232 | 2522（車体 base_link_2 2496、リフトのシリンダー 26） | — | 36.7 | 14 |
| cad_truck 運動学的な型 | 14896 | 1113 | 4320 | 9007（車体 8766、荷台 241） | 積荷 456 | 17.2 | 14 |
| 積込み cad_wl 動力学的な型 | 14017 | 1175 | 6742 | 5187（後部車体 4670、バケット 338、ブーム 119、チルトのシリンダー 36） | 荷台・あおり 438、車体 310、車輪 14、積荷 152 | 37.9 | 30 |
| 積込み cad_wl 運動学的な型 | 14392 | 1247 | 7007 | 5177（同上 4670、333、116、35） | 荷台・あおり 435、車体 339、車輪 11、積荷 175、岩 1 | 39.2 | 30 |

物体の数はメッシュのリンクの数（自機、積込みはトラックの 13 リンクも）と積荷の高さ場。

CPU だけの計測（§5.3、generic32 で 13.6〜16.5 ms）より長い。同じプロセスで Genesis の描画（sync）と動画の書き出しをするためと考える（分けて測っていない）。

![積込み（cad_wl 動力学的な型、closeup カメラ）](images/lidar/lidar_truck_loading_dynamic.jpg)

積込み（cad_wl 動力学的な型、`--camera closeup`、t = 27.5 s）。荷台の上に上げたバケット（白）は背の曲面に点が並ぶ。ブーム（橙）、チルトとリフトのシリンダー（薄い赤・薄い紫）、トラックの車体（薄い青。CAD のトラックはキャブが車体のリンクに入る）と荷台の縁（青）、荷台の積荷（砂色）、ローダーの後部車体の屋根の板（赤）。

![cad_backhoe20 動力学的な型](images/lidar/lidar_cad_backhoe20_dynamic.jpg)

cad_backhoe20（動力学的な型、`--camera closeup`、t = 7.7 s）。ブーム（橙）は段のない斜めの面に、バケット（白）は外側の曲面に点が並ぶ。ブームのシリンダーのロッド（ピンク）と屋根の手すり（赤）にも点が乗る。

![cad_dozer 運動学的な型](images/lidar/lidar_cad_dozer_kinematic.jpg)

cad_dozer（運動学的な型、`--camera closeup`、t = 4.6 s）。下向きの線の多くはキャブの屋根と屋根の機器に当たる（赤）。リフトのシリンダーの上端（薄い紫・薄い赤）に点が少し乗る。排土板と前の押土には点がない。

## 4. 所見

1. **作業機は描画の形のとおりに見える**: cad_backhoe・cad_backhoe20 のアーム・バケット・ブーム、cad_wl の上げたバケットとブーム、トラックの車体・荷台の縁・積荷は、カメラの画像の上で形の位置に重なる。バケットは中の空いた形の外側の面に、斜めのブームは段のない面に点が並ぶ。描画と LiDAR の姿勢の食い違いは見えなかった（目視。姿勢の一致は試験でも確かめている、§5.4）。
2. **シリンダー・ロッドも写る**: URDF の衝突形状のない表示用のリンクにも点が乗る。cad_backhoe20 のブームのシリンダーのロッドは 1 スキャン平均 286 点、cad_wl のチルトのシリンダーは 36 点、cad_dozer のリフトのシリンダーは左右で 26 点、cad_backhoe のシリンダーは 13 点。
3. **自機による遮蔽が大きい**: 屋根の取付け（屋根の 0.15〜0.24 m 上、暫定値）では、下向きのチャンネルが自機の屋根に当たる。generic32 で自機に当たる点は cad_truck 9007（約 60%）、cad_backhoe20 6627（約 44%）、cad_wl 5187（約 37%、後部車体の屋根の板と屋根の機器）、cad_dozer 2522（約 20%）。cad_backhoe20 では取付けが運転席の側（旋回体の左、y = 0.90 m）にあり、隣のブームが右半分を覆う（ブーム 3414、旋回体 2508）。そのため機械の近くの地形がほとんど写らない（cad_backhoe20 の地形 3535、cad_truck 1113）。排土板（cad_dozer）とローダーの下ろしたバケットは屋根から見えない死角にある。generic16（-15° まで）でも cad_truck 3365、cad_backhoe20 3234 点が自機に当たる（CPU の 1 スキャン、q = 0 の姿勢、§5.3 のベンチ）。実機でも同じ高さに付ければ同じように遮られるはずで、自機の点の除去（self filter）はしていない。
4. **cad_backhoe（小型）は遮蔽が小さい**: 自機の点は約 13%（ブーム 1710、アーム・バケット、屋根のトリム 42 点）。地形の点が最も多い（9649）。
5. **運動学的な型と動力学的な型の差は小さい**: 同じ指令の列で、cad_backhoe の自機の点は同じ（2152 / 2152）、地形の点の差は 3% 程度（動力学的な型の走行・傾きの差）。積込みも同じ程度（上位の制御の動きの違いを含む）。動力学的な cad_truck のメッシュはサスペンションと車輪の回転を含む（§5.1。§3 で撮ったのは運動学的な型の cad_truck だけ）。
6. **岩**: 積込みの剛体粒プールは、記録した範囲ではほとんど写らなかった（平均 0〜1 点）。バケットや荷台の中にある間は自機・荷台の陰になるためと考える（確かめていない）。
7. **トラックの車輪はほとんど写らない**: 屋根の LiDAR から見えるのは手前の車輪の上の端だけ（平均 11〜14 点）。

## 5. メッシュへの当て方

### 5.1 当てる形と計算

- 当てる形: 自機は URDF の各リンクの `<visual>` を 1 リンク 1 メッシュにまとめたもの（`coaria.rendering.lidar_mesh.LinkMeshes`）。collision のないリンク（シリンダー・ロッド・手すり・ライト）も含む。姿勢は描画と同じ: cad_backhoe・cad_backhoe20・cad_dozer・cad_truck は `q` に表示用のリンク機構（`SiteUnit.linkage`: mimic と `LinkageSolver`）を足した値（動力学的な cad_truck は描画と同じサスペンション付きの URDF（`add_wheel_suspension`）に、シミュレーションの車輪の回転とサスペンションの縮み（`cad_truck_wheel_q`）を足す。LiDAR の刻みごとに Genesis から車輪の dof を 1 回読む）。ホイールローダーは運動学的な型で `KinematicLoader.q`（mimic は URDF の式）、動力学的な型で Genesis の dof（continuous の車輪も回す）。積込みの止めたトラックは描画の `scene_assets.truck_mesh` と同じ三角形（cad_truck は URDF の visual をリンクごとに、ホイストのシリンダーは表示のリンク機構で。汎用のトラックは表示のメッシュ 1 つ）。荷台の積荷は高さ場、岩は球。
- 効く条件: `lidar_objects` が `"all"`（自機のリンク）か、積込みの `"scene"` / `"all"`（止めたトラック）のとき。`"off"`（既定）では地形だけで、メッシュは作らない。
- 計算: リンクごとに静的な BVH（三角形の重心の Morton 順に 4 枚ずつを葉にした完全二分木）を接続のときに 1 回作る。スキャンでは光線を各リンクの枠に移し、木をたどって葉の三角形を Moller-Trumbore（両面）で調べ、いちばん近い当たりを取る。法線は光線の向きに向ける（強度は入射角と距離の式）。三角形の判定は重心座標に 1e-9 の余裕を持たせ、2 枚の三角形が共有する辺にちょうど当たる光線が丸めですり抜けない（余裕なしでは、立方体の上面の対角線をねらった 401 本のうち最大 14 本が裏の面まで抜け、距離が 0.24〜2.62 m 長くなった。余裕を入れて 0 本）。
- カーネル: numba（`@njit(parallel=True)`、既定のスレッド数は min(8, このプロセスが使える CPU の数（`os.sched_getaffinity`、コンテナの cpuset も効く）)、`COARIA_LIDAR_MESH_THREADS` で変える）。numba は `pyproject.toml` の `sim` に `numba==0.68.1` として書いてある（Genesis 1.5.0 の依存としても入る。llvmlite 0.50.0 は numba の依存）。
- numba がないとき: 同じ木をたどる NumPy の実装で計算する。Backend の構築（`LidarProducer`、`lidar_mesh.check_kernel`）で `RuntimeWarning` を 1 回出す。文は `sim` の extra（`numba==0.68.1`）を入れるよう案内し、スキャンが遅いことを伝える。NumPy の実装は 1 スキャン 85〜485 ms で（§5.3）、10 Hz に収まらない。realtime ではスキャンの多くが飛ばされ、lockstep では RTF が落ちる。`COARIA_LIDAR_MESH_KERNEL=numpy` で NumPy を強制できる（このときも警告を 1 回出す）。
- 使ったカーネルは `lidar_stats()["mesh_kernel"]` と、ブリッジの `bridge_status` の `lidar_mesh_kernel`（`--lidar-objects` が `off` 以外のとき）に出る。
- メッシュの組み立てと numba の読み込みは接続のときに済ませる（最初のスキャンで待たない）。
- メッシュの間引き: しない（描画と同じ三角形）。間引いた場合の誤差は §5.2。
- ラベル: `link:<リンク名>`（自機）、`truck:<リンク名>`（cad_truck。汎用のトラックは `truck:body`）。`viz_lidar.py` の `report.json` の `counts_mean` は色の分類ごと（トラックのリンクを色でまとめる。たとえばホイストのシリンダーは水色の分類 `truck:cab` に入る）、`object_counts_mean` は物体の名前（リンク）ごとの点の数。

### 5.2 三角形の数

`urdf_text(cad_model(<name>))` の visual（`assets/models` の公開の CAD、cad_models が描画用に間引いた後）。`scripts/bench_lidar_mesh.py` の出力。

| 機械 | 三角形 | リンク（visual あり） |
|---|---|---|
| cad_backhoe20 | 90,052 | 15 |
| cad_truck | 105,376 | 13 |
| cad_dozer | 49,928 | 14 |
| cad_wl | 130,540 | 16 |
| 積込み（cad_wl + cad_truck） | 235,916 | 16 + 13 |

間引いた場合（参考、採らなかった）: fast-simplification で各リンクを 25% にすると、三角形は cad_backhoe20 90,052 → 22,500、cad_truck 105,376 → 26,334、cad_dozer 49,928 → 12,476、cad_wl 130,540 → 32,626。表面どうしの距離（各 2 万点の標本、両方向）は平均 0.4〜1.3 mm、最大 1.9〜4.6 cm（cad_dozer の排土板 4.6 cm、cad_truck の荷台 3.9 cm）。`scripts/bench_lidar_mesh.py --decimate 0.25`（1 回）。間引かなくても時間に収まるので、描画と同じ三角形を使う。

### 5.3 スキャン時間と RTF（1 回ずつの計測）

[manual.ja.md §2.1](manual.ja.md#21-確認済みの環境) の環境（CPU は 28 スレッド、WSL2、Python 3.12.16、NumPy 2.5.5、numba 0.68.1）。ほかの作業と同じ時間帯。

**10 Hz の予算（CPU だけ、`scripts/bench_lidar_mesh.py --repeat 9`、1 回）**: Genesis なし、各 9 回の中央値 / 最大、ms。q = 0、平らな 30 m の格子、`objects` は自機（積込みはトラックも）。1 つずつ（ほかの GPU の作業と同時に走らせない）。

| 場面 | パターン | メッシュ（numba 8 スレッド） | 地形だけ |
|---|---|---|---|
| cad_backhoe20 | generic16 | 6.0 / 6.6 | 3.1 |
| cad_backhoe20 | generic32 | 15.0 / 18.0 | 6.3 |
| cad_truck | generic16 | 5.0 / 5.5 | 2.9 |
| cad_truck | generic32 | 13.6 / 15.7 | 6.2 |
| cad_dozer | generic16 | 5.0 / 6.3 | 3.0 |
| cad_dozer | generic32 | 13.9 / 17.8 | 7.0 |
| cad_wl | generic16 | 5.0 / 5.2 | 2.8 |
| cad_wl | generic32 | 13.8 / 14.2 | 6.4 |
| 積込み | generic16 | 6.5 / 6.6 | 2.9 |
| 積込み | generic32 | 16.5 / 17.0 | 6.8 |

メッシュの最大は 18.0 ms（cad_backhoe20、generic32）で、100 ms に収まる。

**numba 1 スレッドと NumPy（1 回）**: 同じスクリプトの `--repeat 7 --threads 1` と `--repeat 7 --kernel numpy`。各 7 回の中央値 / 最大、ms。重心座標の余裕（§5.1）のない判定で測った値（余裕は判定に比較を 2 つ足すだけ）。

| 場面 | パターン | numba 1 スレッド | NumPy |
|---|---|---|---|
| cad_backhoe20 | generic16 | 11.2 / 11.6 | 167 / 171 |
| cad_backhoe20 | generic32 | 25.6 / 25.7 | 421 / 426 |
| cad_truck | generic16 | 8.7 / 9.1 | 132 / 136 |
| cad_truck | generic32 | 19.9 / 20.2 | 349 / 367 |
| cad_dozer | generic16 | 7.3 / 7.4 | 85 / 88 |
| cad_dozer | generic32 | 20.0 / 20.8 | 340 / 348 |
| cad_wl | generic16 | 8.9 / 9.0 | 122 / 126 |
| cad_wl | generic32 | 21.4 / 21.9 | 377 / 396 |
| 積込み | generic16 | 11.3 / 11.5 | 158 / 161 |
| 積込み | generic32 | 28.6 / 29.2 | 456 / 485 |

NumPy の実装は 85〜485 ms で、10 Hz に収まらない。numba がないときに NumPy で計算すると警告を出すのはこのため（§5.1）。

**地形だけ**（2026-12-27、0.2 m のセルの 200 x 150 の格子、30 回の中央値、1 回の計測）: 地形の numba のカーネルで 1.6 ms（generic16）と 3.7 ms（generic32）、`COARIA_LIDAR_TERRAIN_KERNEL=numpy` では 6.6 ms と 20.5 ms。点群は同じになる。この節のほかの時間は、地形を NumPy の実装で計算して測った。

**可視化の実行の中（§3 の実行）**: Genesis の描画と同じプロセス、lockstep inline、`report.json` の `scan_ms`。1 スキャンごとの時間、平均 / p95 / 最大、ms。

| 実行 | 平均 / p95 / 最大 |
|---|---|
| cad_backhoe 運動学的な型 | 37.1 / 47.9 / 51.8 |
| cad_backhoe 動力学的な型 | 37.3 / 48.3 / 54.9 |
| cad_backhoe20 動力学的な型 | 42.2 / 51.5 / 60.9 |
| cad_dozer 運動学的な型 | 36.7 / 48.4 / 60.5 |
| cad_truck 運動学的な型 | 17.2 / 20.7 / 24.9 |
| 積込み cad_wl 動力学的な型 | 37.9 / 43.1 / 51.8 |
| 積込み cad_wl 運動学的な型 | 39.2 / 44.7 / 58.5 |

- どの実行も 10 Hz の 1 周期 100 ms に収まった（最大 60.9 ms）。
- 可視化の実行は同じプロセスで描画・動画の書き出しをするので、CPU だけの計測より遅い（cad_backhoe20 generic32 で 15.0 → 42.2 ms）。
- スキャンの時間は、物理のスレッドがどれだけ GIL を空けるかにも左右される（realtime ではスキャンは別スレッド。numba のカーネルは GIL を放すが、前後の NumPy・Python の処理は放さない）。物理のループだけで測ると（各 1 回）、休まずに Python・NumPy の処理を回す物理のループ（1 刻み約 0.4 ms、generic32、積込み）で、1 スキャンが 126.9 ms に延び、60 回中 58 回を飛ばした。100 Hz に合わせて休む普通のループ（1 刻み約 2.6 ms の処理）では、1 スキャン 16.4 ms、飛ばしは 0、刻みの時間の p95 は LiDAR なし 2.94 ms に対し 3.05 ms。
- 接続のときに 1 回だけかかるもの（`LinkMeshes(urdf_text(cad_model(<name>)), warm_up=False)` と `bank.warm_up()` を `time.perf_counter` で測った。空の `NUMBA_CACHE_DIR` で 2 回続けて実行、各 1 回）: メッシュと BVH の組み立ては 32〜82 ms（cad_dozer〜cad_backhoe20）。numba のカーネルの読み込みは、キャッシュが空のとき（最初のコンパイル）1.39 s、キャッシュがあるとき 0.33 s。numba と LLVM の読み込みでプロセスのメモリ（RSS）が 108〜138 MB 増える（Genesis を読まない運動学的な型の現場の経路では、これがそのまま増える）。木の配列は cad_dozer 6.9 MB〜cad_truck・cad_wl 16.1 MB（積込みは両方で 32 MB）。カーネルのキャッシュは `src/coaria/rendering/__pycache__`（gitignore 済み。書けなければ numba の既定の場所）に書く。どれも 100 ms のスキャンの外。

**RTF（`bench_ros2_genesis_rtf.py --client direct`、各 1 回）**: `--ticks 3000 --ticks-per-command 2 --warmup-commands 20 --lidars roof --lidar-objects all --lidar-pattern <p>`、関節の指令で動く建機は `--motion <motion>`、cad_wl の平地は `--grains 0`、岩ありは既定の岩。ROS なしの直接経路、カメラなし、1 つずつ（ほかの GPU の作業と同時に走らせない）。RTF = 3000 刻み × 10 ms / 壁時計。括弧はスキャンの平均（ms、`lidar_scan_ms_mean`）。この経路は lockstep で、スキャンは物理のスレッドの中で順に実行される（inline、飛ばしは全実行で 0、カーネルは numba）。

| 機械 | generic32 | generic16 |
|---|---|---|
| cad_backhoe 動力学的な型 | 2.70（9.2） | 3.37（2.8） |
| cad_truck 運動学的な型 | 5.82（12.4） | 9.33（5.9） |
| cad_dozer 運動学的な型 | 4.01（20.0） | 9.64（5.6） |
| cad_wl 動力学的な型 平地（`--grains 0`） | 2.99（10.6） | 3.78（4.6） |
| cad_wl 動力学的な型 岩あり（既定） | 2.55（10.7） | 3.10（4.6） |

- どれも RTF 1 以上（2.55〜9.64）。
- cad_backhoe20 はこのベンチの信号（`bench_site_signals.py`）に入っていないので測っていない。
- realtime（スキャンを別スレッドで、忙しければ飛ばす）の RTF は、ブリッジの realtime の経路が ROS を要るので測っていない。

### 5.4 試験で確かめていること

- 姿勢が描画と同じ: cad_backhoe20・cad_dozer・cad_truck（ランダムな関節値）の LiDAR のメッシュの頂点が、別の経路で作る表示のメッシュ（`cad_models.merged_mesh`: `URDFKinematics` と `display_q`）の頂点と 1e-6 m 以内で一致する（`tests/test_lidar_mesh.py`。`SiteUnit.linkage` を外すと 3 機械とも落ちる）。cad_wl の積込み（運動学的な型・動力学的な型）と動力学的な cad_truck では、LiDAR のメッシュの頂点と、描画する Genesis の entity のリンクの位置・向きで置いた同じ頂点の差が 2 mm 以内（`tests/test_lidar_backends.py`）。
- 点群と、それを撃ったときのスナップショットの整合: 点ごとに同じスナップショットに当て直して距離が 2 mm 以内（自分自身との整合で、描画との比較ではない）。
- 自機の点: cad_backhoe が自分のブーム・アーム・バケットを地面より上に見る。cad_backhoe20 でシリンダーのリンクに点が乗る。cad_truck が自分のリンクと荷台の積荷を見る。積込みで、上げたバケットがローダーの前の高い位置に、トラックの点がローダーの横に出る。
- numba がないときの NumPy への切り替え: 警告が 1 回だけ出て、文に `sim` の extra と `numba==0.68.1` があること、NumPy でも壁の面に点が乗ること（`tests/test_lidar_mesh.py`）。
- `lidar_objects="off"`（既定）では numba を import しない。

## 6. 残る課題

- LiDAR の取付け位置・パターン（generic32 の下向きの角度）は暫定。自機の屋根で失う線を減らすには、取付けを高くするか前に出すか、自機の点の除去が要る。連携先（実機側）とセンサーの位置を合意するまで決めない。
- モデルにないもの: ビームの広がり（光線は太さのない線）、複数のエコー、材料の反射率（強度は入射角と距離だけ）、スキャン中の動き（1 スキャン 1 姿勢、モーションスキューなし）、雨・粉じん。
- メッシュに本当の隙間（穴・つながっていない辺）があれば、そこは光線が抜ける。
- センサーの位置がメッシュの中にあるときは内側の面に当たる（両面のため）。今の `roof` の取付けではそうなっていない（静止画で確かめただけ）。
- 点を描くときにカメラの深度で隠れを判定していない。
- 複数台のデモ `run_fleet.py` には LiDAR がない。`run_scene.py` と複数台用の ROS 2 ブリッジでは、機械ごとに LiDAR を付けられる。
- 計測は各 1 回で、ほかの GPU の作業と同じ時間帯に走らせた。
