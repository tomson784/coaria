# 自分の建機モデルを導入する

[English](own_machine_models.md) | 日本語

対象: 自社・自分の建機モデル（CAD から書き出した URDF とメッシュ）を COARIA に載せ、デモや ROS 2 から動かしたい開発者。

> **自分の機械は機械パッケージを使う。** URDF と `coaria_machine.toml` をソースツリーの外に書き、COARIA にその場所を教える（`COARIA_MACHINE_PATH` か `--machine-file`）。コードは変えない。[tutorial_own_machine.ja.md](tutorial_own_machine.ja.md) から始める。キーは [machine_package_format.ja.md](machine_package_format.ja.md)。油圧ショベル、ブルドーザー、ホイールローダー、ダンプトラック、独自の機構の機械（種類 `custom`、format 2）は、どれもパッケージで動く。このページは、ソースツリーの中での登録を書く。複数台の場面、サンプルの変更。

> **`cad_*` はサンプルです。** `cad_wl`・`cad_backhoe`・`cad_backhoe20`・`cad_dozer`・`cad_truck`・`cad_conveyor`（`assets/models`）は、COARIA の仕組みを示すための例です。寸法・質量・可動範囲・力の上限はどれも暫定の値で、製品のデータではありません。実際に使うときは、各開発者が自分の機械のモデルに置き換えます。

この文書は、導入の流れ（1〜2章）、ファイルの用意（3章）、登録（4〜6章）、動力学的な型と複数台（7〜8章）、指令（9章）、確認（10章）、今のコードの制限（11章）の順に書いています。個々の項目の意味は [machines.ja.md](machines.ja.md) にもあります。

## 目次

<!-- toc:start -->
- [1. 先に決めること](#1-先に決めること)
- [2. 導入のやり方](#2-導入のやり方)
  - [A. サンプルを差し替える（コードの変更が少ない）](#a-サンプルを差し替えるコードの変更が少ない)
  - [B. 新しい名前で足す（勧める）](#b-新しい名前で足す勧める)
  - [C. 機械パッケージ](#c-機械パッケージ)
- [3. 用意するもの](#3-用意するもの)
  - [3.1 description パッケージ（ROS 形式）](#31-description-パッケージros-形式)
  - [3.2 COARIA が写しを作るときにすること（`coaria.robots.cad_models`）](#32-coaria-が写しを作るときにすることcoariarobotscad_models)
  - [3.3 置き場所と権利](#33-置き場所と権利)
- [4. モデルを登録する（`robots/cad_models.py`）](#4-モデルを登録するrobotscad_modelspy)
  - [4.1 `CadModel` を足す](#41-cadmodel-を足す)
  - [4.2 COARIA の正負の約束](#42-coaria-の正負の約束)
  - [4.3 名前に結びついた値（A でも B でも見直す）](#43-名前に結びついた値a-でも-b-でも見直す)
  - [4.4 運転席などの色分け（`Paint`）](#44-運転席などの色分けpaint)
  - [4.5 姿勢を画像で確かめる](#45-姿勢を画像で確かめる)
- [5. 機種ごとの登録](#5-機種ごとの登録)
  - [5.1 ホイールローダー（`robots/wheel_loader.py`）](#51-ホイールローダーrobotswheel_loaderpy)
  - [5.2 ショベル・ブルドーザー・ダンプ（`robots/site_machines.py`）](#52-ショベルブルドーザーダンプrobotssite_machinespy)
  - [5.3 現場の場面（`backends/site_scenarios.py`、`scripts/run_site.py`）](#53-現場の場面backendssite_scenariospyscriptsrun_sitepy)
  - [5.4 ego カメラ（`robots/camera_mounts.py`）](#54-ego-カメラrobotscamera_mountspy)
- [6. デモの一覧（manifest）に載せる](#6-デモの一覧manifestに載せる)
- [7. 動力学的な型](#7-動力学的な型)
- [8. 複数台の場面（`backends/genesis_fleet.py`）](#8-複数台の場面backendsgenesis_fleetpy)
- [9. 指令の与え方（ROS 2・実機の信号）](#9-指令の与え方ros-2実機の信号)
- [10. 確かめること](#10-確かめること)
- [11. 今のコードの制限](#11-今のコードの制限)
<!-- toc:end -->

---

## 1. 先に決めること

| 決めること | 選択肢 | この文書 |
|---|---|---|
| 機種 | ホイールローダー / 油圧ショベル（バックホウ）/ ブルドーザー / ダンプトラック / 独自の機構の機械（`custom`、機械パッケージだけ） | 5章・6章 |
| 導入のしかた | A. サンプル（`cad_*`）の中身を差し替える / B. 新しい名前で足す / C. 機械パッケージ（5 つの種類のどれでも） | 2章 |
| 運動モデル | 運動学的な型だけ / 動力学的な型も | 7章 |
| 使う場面 | 単体のデモ（掘削・積込み・現場）/ 複数台 / ROS 2 | 6章・8章・9章 |
| モデルの扱い | 公開してよい / 社外秘（手元だけ） | 3.3節 |

---

## 2. 導入のやり方

### A. サンプルを差し替える（コードの変更が少ない）

`assets/models/<package>/` の URDF とメッシュを、自分のものに入れ替えます。名前は `cad_backhoe` などのままです。

- 良い点: 場面・カメラ・デモの一覧（manifest）・複数台・動力学的な型が、名前で結びついたまま使えます。
- 注意: 名前に結びついた値（刃先の位置、運転席の色分けの箱、カメラの取付位置、走行の寸法、掘削の筋書きの大きさ、物理の力の上限）は、サンプルの形に合わせてあります。**新しいモデルに合わせて直す必要があります**（4.3節の表）。直さないと、運転席の色分けが見つからずにエラーで止まる、刃先が地面に届かない、カメラが車体の中に入る、などが起きます。
- 注意: `assets/models/` はローカルのリポジトリに commit されています。中身を入れ替えると git の差分に出ます。**社外秘のモデルを入れ替えたまま commit しないでください**（3.3節）。

試しに載せてみる、サンプルの代わりに見せる、といった用途に向きます。

### B. 新しい名前で足す（勧める）

`my_backhoe` のように新しい名前を付け、サンプルと並べて登録します。サンプルはそのまま残ります。

- 良い点: サンプルと比べられます。名前で自分の機械だと分かります。
- 注意: 今のコードには、機械の名前を決め打ちしている箇所があります。場面・動力学的な型・複数台で使うには、その箇所に名前を足します（11章の一覧）。

長く使う、複数の機械を並べる、といった用途に向きます。以下の手順は B を前提に書き、A で違うところは注で書きます。

### C. 機械パッケージ

ソースツリーの外のディレクトリに、URDF、メッシュ、`coaria_machine.toml`（関節、道具、取付位置、動力学的な型の値、デモの大きさ、変換、センサー構成）を置く。COARIA は `COARIA_MACHINE_PATH` か `--machine-file` でそれを見つけ、B と同じものを組み立てる。手順: [tutorial_own_machine.ja.md](tutorial_own_machine.ja.md)。何台か一緒に動かすときは、`run_scene.py` と複数台用の ROS 2 ブリッジで使える。複数台のデモ `run_fleet.py` とデモの一覧は対象外（B を使う）。

---

## 3. 用意するもの

### 3.1 description パッケージ（ROS 形式）

```
<package>/
  urdf/<robot>.urdf
  meshes/*.stl
```

| 項目 | 要件 |
|---|---|
| URDF | 1つのファイル（xacro は展開しておく）。リンクが1本の木になっている（根のリンクは1つ） |
| メッシュの参照 | `package://<ros_package>/meshes/<file>.stl`。`<ros_package>` は 4.1節の `ros_package` と同じ名前にする。`scale` は使える |
| 単位 | m、kg、rad |
| 質量・慣性 | 各リンクに `<inertial>`。**動力学的な型では必須**で、値がそのまま使われる。運動学的な型だけなら表示用 |
| 関節 | 動かす関節は `revolute` / `continuous` / `prismatic`、軸と範囲（`<limit>`）を書く。範囲は 4.1節の `limits` で上書きできる |
| 座標系 | 書き出しのままでよい。COARIA が写しを作るときに、各リンクの座標系をゼロ姿勢の世界の軸（x 前、y 左、z 上）にそろえる（3.2節） |
| 車輪 | 車輪ごとに1つのリンクと回転の関節。当たり判定は円柱に置き換える（4.1節の `wheels`） |
| 油圧シリンダー | 表示だけのリンクにしてよい。`mimic` で連動させるか、`Linkage`（4.1節）で駆動されるリンクから解く |
| 面の数 | 多くてもよい（間引く）。ただし描画の重さは面の数とともに増える |
| 道具 | バケット・ブレードは、1つのリンクにする（地形とのやりとりはこのリンクの断面で計算する。5章） |

### 3.2 COARIA が写しを作るときにすること（`coaria.robots.cad_models`）

元のファイルは変えません。シミュレーター用の写しを `outputs/cache/cad_models/<名前>_<ハッシュ>/` に一度だけ作ります。

- 各リンクの座標系を、原点（関節の位置）を保ったまま、ゼロ姿勢での世界の軸にそろえる。車輪だけは z を車軸（+y）にする（前に転がる向きが正）。
- 関節の軸・範囲・`mimic` の係数を、それに合わせて書き換える。
- `flip` に書いた関節は正負を反転する（COARIA の約束に合わせるため。4.2節）。
- 根のリンクの原点を `root_origin` に移す。
- メッシュを新しい座標系に焼き込み、間引く（表示用は 12%、1 メッシュ 1,500〜40,000 面。当たり判定用は 1,500 面）。
- 元のファイルの内容と `CadModel` の値でハッシュを取るので、どちらかを変えると作り直します。

### 3.3 置き場所と権利

- **自分が使う権利を持つモデルだけを使ってください。** 第三者の CAD や、権利を確かめていないファイルを commit・公開しないでください。
- 置き場所は `assets/models/<package>/` です（`cad_models.MODELS_DIR` で決め打ち。11章）。
- **新しいパッケージのフォルダは、そのままでは git の管理対象になります**（`.gitignore` に入っていません）。社外秘のモデルは、実体をリポジトリの外に置き、`assets/models/<package>` をそこへのシンボリックリンクにできます。
- 社外秘のモデルは、どの置き方でも `.git/info/exclude` に `assets/models/<package>` を足します（このリポジトリだけに効き、commit されない）。
- 生成物（`outputs/cache/cad_models/`、デモの動画）は `outputs/` の下で、git の管理外です。社外秘のモデルを写した画像・動画を外に出すときは、権利と社内の決まりを確かめてください。
- ホイールローダーには、ローカルマニフェストに登録して「明示したときだけ読む」手元の機械モデルの仕組みがあります（[../machine_io.ja.md](../machine_io.ja.md) §11）。ほかの機種で同じ形にする仕組みはありません（11章）。

---

## 4. モデルを登録する（`robots/cad_models.py`）

### 4.1 `CadModel` を足す

`_models()` の中に `CadModel` を足し、返す辞書に入れます。

```python
mb = CadModel(
    "my_backhoe",                 # COARIA の名前
    "my_backhoe_description",     # assets/models/<package>
    "urdf/my_backhoe.urdf",       # パッケージの中の URDF
    "my_backhoe_description",     # package:// の名前
    "excavator",                  # wheel_loader | excavator | dozer | dump_truck | plant
    flip=("bucket_joint",),       # COARIA の正負に合わせて反転する関節
    no_collision=("boom_cyl_barrel_link", "boom_cyl_rod_link"),  # 表示だけのリンク
    linkages=(Linkage("boom_cyl_base_joint", "boom_cyl_tip_joint"),),
    note="my company's backhoe (provisional values)")
return {m.name: m for m in (wl, bh, bh20, dz, dt, bc, mb)}
```

| 項目 | 意味 | 決め方 |
|---|---|---|
| `root_origin` | 新しい根の原点（書き出しの座標） | ホイールローダーは後車軸の中心、ダンプは荷台の中心の真下の地面。ショベル・ブルドーザーは書き出しのままでよいことが多い |
| `wheels` | 車輪のリンク → (半径, 幅) | メッシュから測る |
| `flip` | 正負を反転する関節 | 4.2節の約束と比べて逆向きのもの |
| `limits` | 関節の範囲の上書き（COARIA の正負で） | 書き出しの範囲で作業ができないとき（サンプルのホイールローダーはダンプの側を −100° に広げた） |
| `no_collision` | 当たり判定を持たせないリンク | シリンダー、ロッド、窓など表示だけのもの |
| `linkages` | `mimic` で連動していないシリンダーの表示 | `Linkage(シリンダーの根の関節, ロッドの関節[, ロッドの先が付くリンク])` |
| `paint` | 1つのリンクの中の部品に別の色を付ける | 4.4節。不要なら書かない |
| `visual_faces`、`collision_faces` | 間引きの割合と面数 | 既定のままで始め、描画が重ければ減らす |

> A（差し替え）の場合: 既存の `CadModel`（`wl`、`bh`、`bh20`、`dz`、`dt`）の `package`・`urdf`・`ros_package` を自分のパッケージに合わせ、上の表の値を見直します。サンプルの `paint` は、サンプルの部品の箱を指しています。**消すか書き直さないと、部品が見つからずエラーで止まります。**

### 4.2 COARIA の正負の約束

| 機種 | 関節 | 正の向き |
|---|---|---|
| ホイールローダー | 屈折（`steer_joint`） | 左 |
| | ブーム | 上げ |
| | バケット | 巻き込み（チルトバック） |
| ショベル | 旋回・アーム | サンプル `cad_backhoe` と同じ向き（4.5節のプレビューで比べる） |
| | ブーム | 上げ |
| | バケット | 巻き込み |
| ブルドーザー | ブレードの昇降 | 下げ |
| ダンプ | 荷台 | 負で上がる |

座標は REP-103（x 前、y 左、z 上）です。サンプルと同じ姿勢（4.5節のプレビュー）で同じ向きに動くことを確かめてください。

### 4.3 名前に結びついた値（A でも B でも見直す）

| 値 | 場所 | 機種 |
|---|---|---|
| 刃先・上縁の点、バケットの幅 | `robots/wheel_loader.py` の `_cad_specs`、`robots/site_machines.py` の `_cad_specs` | 全部 |
| 掘削のブーム角 `dig_boom`、刃先の位置 `edge_x0` | `robots/wheel_loader.py` の `_cad_specs` | ホイールローダー |
| 接地の長さ・間隔、速度の上限、関節の速さの上限 | `robots/site_machines.py` の `_cad_specs` | ショベル・ブルドーザー・ダンプ |
| 荷台の箱・寸法 | `robots/site_machines.py`（`vessel_box`、`vessel_lip`）、`robots/dump_truck.py`（`DumpTruckSpec`） | ダンプ |
| ego カメラの取付位置 | `robots/camera_mounts.py` の `EGO_MOUNTS` | 全部 |
| 場面（土山・作業の大きさ・初期姿勢・固定カメラ） | `backends/site_scenarios.py` の `build_scenario` | cad_backhoe・cad_backhoe20・cad_dozer・cad_truck |
| 物理の力の上限など | `backends/site_physical.py` の `crawler_params`、`PhysicalTruckParams`、`backends/fleet_physical.py` の `PhysicalLoaderParams` | 動力学的な型 |
| 複数台の配置 | `backends/genesis_fleet.py` の `EXCAVATOR_GROUPS` | 複数台のショベル |

### 4.4 運転席などの色分け（`Paint`）

- CAD の書き出しは、1つのリンクに1色しか持たないことが多いです。運転席が車体のリンクに含まれていると、車体の色で描かれます。
- STL の中で、CAD の部品は、つながっていない面のかたまりとして残っています。`Paint(link, rgba, bodies, label)` は、そのかたまりのうち、外形の箱が `bodies` のどれかと 0.01 m 以内で合うものに色を付けます（正規化したリンク座標系）。
- 箱の調べ方: `trimesh` で写しのメッシュ（`outputs/cache/cad_models/<名前>_*/<link>_visual.stl`）を読み、`split(only_watertight=False)` した各かたまりの `bounds` を見ます。
- 書いた箱の数だけ部品が見つからないと、エラーで止まります（書き出しが変わったことに気づくため）。

### 4.5 姿勢を画像で確かめる

`scripts/preview_cad_models.py` の `POSES` に、自分のモデルの姿勢（関節名 → 角度）を足し、コンタクトシートを作ります。

```bash
env -u PYTHONPATH PYTHONPATH=src python scripts/preview_cad_models.py --models my_backhoe
# 出力: outputs/experiments/cad_models/
```

見ること: 地面に正しく立つか、関節が 4.2節の向きに動くか、シリンダーがピンを指し続けるか、色分けが合うか。

---

## 5. 機種ごとの登録

はじめに、`robots/registry.py` の `BUILTIN_MACHINES` に名前と種類を足します。ないと、場面と ROS 2 ブリッジは、知らない機械としてエラーにします。

### 5.1 ホイールローダー（`robots/wheel_loader.py`）

`_cad_specs()` に `WheelLoaderSpec(cad="<名前>")` を足します。サンプル `cad_wl` の書き方を写すのが早いです。機械パッケージ（C）がこの節の代わりになる。チュートリアルの §10 を見る。

| 項目 | 意味 |
|---|---|
| `steer_joint`、`boom_joint`、`bucket_joint`、`wheel_joints` | URDF の関節名（屈折、ブーム、バケット、4つの車輪） |
| `bucket_link`、`base_link` | バケットのリンク、車体（後車体）のリンク |
| `wheel_radius`、`spawn_height` | タイヤの半径、出現時の車体の高さ |
| `bucket` | `BucketGeometry`。バケットのメッシュの側面の凸包を断面にし、刃先と上縁の点を手で決める（`cad_wl` は `convex_hull_2d` と `tool_inner_outline` を使っている） |
| `dig_boom`、`edge_x0` | 掘削の姿勢の校正値（下のコマンドで測る） |
| `suspension` | 車輪のばね（[machines.ja.md](machines.ja.md) 5章）。`None` で無し |

`MODELS` に入ると、`run_dig.py --machine` と `run_truck_loading.py --machine` の選択肢に自動で出ます。

```bash
# 掘削のブーム角を測る（前輪に荷重が載り、バケットが地面から離れるいちばん低い角）
env -u PYTHONPATH PYTHONPATH=src python scripts/calibrate_dig_boom.py my_wl -0.02,0,0.02,0.04,0.06
# 動かす（既定は動力学的な型。運動学的な型は --motion kinematic）
env -u PYTHONPATH PYTHONPATH=src python scripts/run_dig.py --machine my_wl --cameras ego,side
env -u PYTHONPATH PYTHONPATH=src python scripts/run_truck_loading.py --machine my_wl
```

- ホイールローダーは、動力学的な型がそのまま使えます（Genesis の関節の駆動と力の上限）。質量・慣性は URDF の値です。
- 物理の力の上限と駆動力（`GenesisWLConfig.tractive_force` など）は暫定値です。大きさが違う機械では見直してください。

### 5.2 ショベル・ブルドーザー・ダンプ（`robots/site_machines.py`）

機械パッケージ（C）が 5.2〜5.4節と7章の代わりになる。以下は B の手順。

`_cad_specs()` に `SiteMachineSpec(cad="<名前>")` を足し、`CAD_SITE_MACHINES` に名前を足します（足さないと `site_machine()` が見つけられません）。

| 項目 | 意味 |
|---|---|
| `kind` | `"excavator"`、`"dozer"`、`"dump_truck"`（荷台の積荷を持つ。非推奨の別名 `"carrier"` も受け付ける） |
| `joints` | 役割 → URDF の関節名。ショベル `swing`・`boom`・`arm`・`bucket`、ブルドーザー `lift`・`tilt`、ダンプ `vessel` |
| `joint_speed` | 役割 → 角速度の上限（rad/s、暫定） |
| `track_length`、`track_gauge` | 接地の長さと左右の間隔（地形への当てはめ。ダンプは軸距） |
| `max_speed`、`max_yaw_rate` | 走行の上限（暫定） |
| `tool` | `ToolSpec(link, tool_from_mesh(メッシュ, edge_xz, lip_xz, mode=...))`。`mode` はショベル `"drive"`、ブルドーザー `"push"`（`side_spill_cost=10.0`） |
| `extra` | ショベル `body_link`（旋回体）、ダンプ `vessel_link`・`vessel_box`・`vessel_lip` |

刃先 `edge_xz` と上縁 `lip_xz` は、写しのメッシュ（道具のリンクの座標系）を見て手で決めます。

### 5.3 現場の場面（`backends/site_scenarios.py`、`scripts/run_site.py`）

1. `build_scenario` に、自分の機械の分岐を足します。土山、作業の大きさ（ショベルは `ExcavatorScenario` の `size`・`dig_r0`・`dump_r` など）、初期の関節角、固定カメラを決めます。サンプルの分岐を写して、機械の大きさに合わせるのが早いです。
2. 剛体粒プールや粒子モードを使うなら、`backends/site_config.py` の `SITE_POOL_MACHINES`、`SITE_GRANULAR_SCENES`、`SITE_PARTICLE_BUDGET` にも足します。

```bash
env -u PYTHONPATH PYTHONPATH=src python scripts/run_site.py --machine my_backhoe --cameras ego,side
```

- デモの作業手順（`policies/site_scripts.py`）は、物理と描画を確かめるための見せ物です。自分の作業は、自分の上位の制御か ROS 2 のノードで作ってください（[README.ja.md](README.ja.md) の「デモとサンプルの位置づけ」）。

### 5.4 ego カメラ（`robots/camera_mounts.py`）

`EGO_MOUNTS` に `CameraMount(親のリンク, 位置, 向き(deg), 縦の画角, メモ)` を足します。運転席の窓の少し前に置き、画像で確かめてください。実機のカメラの取付位置が分かっていれば、その値にします（`ego_mount(model, override)` で実行時にも上書きできます）。

---

## 6. デモの一覧（manifest）に載せる

デモの動画を一覧で管理するなら、`configs/demos/manifest.toml` に足します。

1. `[machines]` に1行足します。

   ```toml
   my_backhoe = { script = "site", label = "バックホウ my_backhoe", granular_scene = "small_pile" }
   ```

   - `label` には機械の名前だけを書きます。運動モデル（動力学的な型・運動学的な型）は表の列で示すので、括弧を付けません。
2. `[groups]` の `site`、`cad_site` など、当てはまる組に足します（どのデモのマスができるかが変わります）。
3. 確かめます。

   ```bash
   env -u PYTHONPATH PYTHONPATH=src python scripts/demos.py status | grep my_backhoe
   env -u PYTHONPATH PYTHONPATH=src python scripts/demos.py record --ids <マスの id> --dry-run
   ```

詳しい書き方は [../demo_videos.ja.md](../demo_videos.ja.md) にあります。

---

## 7. 動力学的な型

| 機種 | 動力学的な型 | 要るもの |
|---|---|---|
| ホイールローダー | そのまま使える | URDF の質量・慣性。力の上限と駆動力の見直し |
| ショベル・ブルドーザー | 名前を足す | `backends/site_physical.py` の `PHYSICAL_SITE_MACHINES` と `PHYSICAL_CRAWLERS` に名前、`crawler_params()` に分岐 |
| ダンプ | `TRUCKS` の名前か、機械パッケージ | `site_physical` のダンプは `robots/dump_truck.py` の `truck_spec()` を使う（`TRUCKS` の `DumpTruckSpec`、またはダンプトラックの機械パッケージの `[bed]`。11章） |

`crawler_params()` の値（`CrawlerParams`）:

- 関節ごとの力の上限（N m）。サンプルは「上限なしで動かしたときの最大の 1.5 倍」を丸めて決めました。同じやり方で測ってください。
- 走行の転輪・支持板の寸法と、地形の反力の扱い。
- 値はどれも暫定です。実機のデータ（リリーフ圧、シリンダーの径、ポンプの流量）があれば、それに合わせてください。

```bash
env -u PYTHONPATH PYTHONPATH=src python scripts/run_site.py --machine my_backhoe --motion dynamic
```

見ること: 関節が力の上限に張り付いたままにならないか（report.json の上限に当たった tick）、車体の上下の加速度、段階の時間切れ（`phase_timeouts`）、体積の台帳の誤差。

---

## 8. 複数台の場面（`backends/genesis_fleet.py`）

複数台の場面は、ショベル1台・ホイールローダー1台・ダンプ2台・設備の組です。`FleetConfig` の `excavator`・`loader`・`truck`・`plant` に名前を渡します。

```python
from coaria.backends.genesis_fleet import FleetConfig
cfg = FleetConfig(excavator="my_backhoe", loader="my_wl", truck="cad_truck", plant="cad")
```

- ショベルは `EXCAVATOR_GROUPS` に、土山・ダンプ A の止まる位置・積む半径と高さ・作業の大きさ・初期姿勢を足します。土山は 2 か所に書きます。`pile` は粒子にする範囲を、`sc` の `pile_center` などの `pile_*` は掘る動きを決めます。地形に置く土山は `EXC_PILE` です。別の土山が要るときは、これも変えます。
- ホイールローダーは `MODELS` にあれば使えます。
- `scripts/run_fleet.py --models cad` は、サンプル4機種の組に決め打ちです。自分の組をコマンドで選ぶには、`run_fleet.py` に選択肢を足します（11章）。
- 動力学的な型（`--motion dynamic`）のショベルは、7章の `crawler_params()` を使います。

---

## 9. 指令の与え方（ROS 2・実機の信号）

今のデモは、どの機械にも「目標値」（速さ・角速度）を直接与えて動かしています。実機の組み込みシステムへの最終的な信号（レバーのストローク、ジョイスティックの軸、CAN の値）は通していません。

| 経路 | 使える機械 | 文書 |
|---|---|---|
| 目標値 `Action`（Core の契約） | ホイールローダー | [policies_and_backends.ja.md](policies_and_backends.ja.md) |
| `genesis_site` の暫定の指令 `SiteDriveCommand`（速度、旋回速度、関節の角速度） | ショベル・ブルドーザー・ダンプ | [machines.ja.md](machines.ja.md) 3章 |
| 機械レベルの指令と RAW のプロファイル | ホイールローダー（Genesis と ROS 2 ブリッジの `cad_wl`） | [../machine_io.ja.md](../machine_io.ja.md) |
| 関節レベルの指令（車輪を含む関節ごとの角速度）と、開発者の信号からの変換 | ホイールローダー（Genesis の動力学的な型）、cad_backhoe・cad_backhoe20・cad_dozer・cad_truck と機械パッケージ（動力学的な型と運動学的な型。組み込みの名前は `site_joint.JOINT_SITE_MACHINES` と `drive_layout` にある）、ROS 2 ブリッジの `--joint-converter`（パッケージの変換は `package`） | [../ros2.ja.md](../ros2.ja.md) §16、§16.6 |

- 自分の機械の最終的な信号（レバーのストローク・CAN の値・デジタル値）を ROS 2 で受け、Genesis の関節（車輪を含む）への指令に変えるには、関節レベルの指令の変換（[../ros2.ja.md](../ros2.ja.md) §16、`coaria.joint_io`）を書きます。サンプル `sample_wl_drive` は車速を車輪の角速度に変えます。自分のモデルでは、関節の指令のスキーマが URDF の関節名から作られます（`<model>_joints/0.1`。種類 `custom` は 0.2）。
- 自分の機械の RAW の形式（チャネル、単位、範囲、中立値、指令が途切れたときの値、CAN の配置）は、[../machine_io.ja.md](../machine_io.ja.md) §9 の手順でプロファイルに書きます。ホイールローダー以外の機種のレバー・ペダルのスキーマはありません（[machines.ja.md](machines.ja.md) 6章、ロードマップ M5）。
- ドライバのつなぎ方と ROS の domain の分離は [../machine_io.ja.md](../machine_io.ja.md) §10 を読んでください。

---

## 10. 確かめること

| 確かめること | やり方 |
|---|---|
| 写しの形がゼロ姿勢で元と同じ | `tests/test_cad_models.py::test_zero_pose_keeps_the_cad_geometry` と同じ形のテストを自分のモデルに足す |
| 座標系がそろい、車輪が前に転がる | `test_link_frames_are_world_aligned_and_wheels_roll_forward` と同じ形 |
| 関節の正負 | 4.5節のプレビューで、4.2節の向きに動く |
| 色分け | `test_cabs_are_painted` と同じ形 |
| 現場の作業が描画なしで最後まで進み、体積が保存される | `test_site_cycles_complete_headless` と同じ形 |
| 描画と RTF | `run_dig.py` / `run_site.py` の report.json の `rtf`、ego カメラの画像 |
| 動力学的な型 | 7章の「見ること」 |

- モデルが無い環境（他の人の手元、CI）でもテストがスキップで終わるように、`CadModel.available()` で分岐してください。
- テスト: `env -u PYTHONPATH PYTHONPATH=src python -m pytest -q tests/test_cad_models.py`

---

## 11. 今のコードの制限

- **置き場所**: 機械パッケージはどこに置いてもよい（`COARIA_MACHINE_PATH`）。コードで登録するモデル（A・B）は `assets/models/` の下だけから読む（`cad_models.MODELS_DIR`。別のフォルダはシンボリックリンクで。3.3節）。
- **登録**: 機械パッケージはマニフェストで登録する。A・B は `cad_models._models()` などのコードに足す。
- **名前の決め打ち**: B で足すときに名前を足す箇所です。機械パッケージはどれも要らない。組み込みでない名前は、どの箇所でもパッケージを引く。

  | 場所 | 中身 |
  |---|---|
  | `robots/cad_models.py` `_models()` | モデルの登録 |
  | `robots/registry.py` `BUILTIN_MACHINES` | 組み込みの機械の名前と種類（場面と ROS 2 ブリッジも読む） |
  | `robots/wheel_loader.py` `_cad_specs()` | ホイールローダーの仕様（`CAD_MODELS["cad_wl"]` を名前で引いている） |
  | `robots/site_machines.py` `_cad_specs()`、`CAD_SITE_MACHINES` | cad_backhoe・cad_backhoe20・cad_dozer・cad_truck の仕様 |
  | `robots/camera_mounts.py` `EGO_MOUNTS` | ego カメラ |
  | `backends/site_scenarios.py` `build_scenario` | 現場の場面 |
  | `backends/site_config.py` `SITE_POOL_MACHINES`、`SITE_GRANULAR_SCENES`、`SITE_PARTICLE_BUDGET` | 粒・粒子 |
  | `backends/site_physical.py` `PHYSICAL_SITE_MACHINES`、`PHYSICAL_CRAWLERS`、`crawler_params()` | 動力学的な型 |
  | `backends/genesis_fleet.py` `EXCAVATOR_GROUPS` | 複数台のショベル |
  | `scripts/run_fleet.py` `--models` | 複数台の場面の機械の組の選択肢 |
  | `configs/demos/manifest.toml` `[machines]`、`[groups]` | デモの一覧 |
  | `backends/site_joint.py` `JOINT_SITE_MACHINES`、`drive_layout()` | cad_backhoe・cad_backhoe20・cad_dozer・cad_truck の関節レベルの指令（走行の駆動の名前・半径） |
  | `adapters/ros2/ext_topics/machines.py` `EXCAVATOR_MODELS` | 外部トピックブリッジ（SIM ブリッジのモデルの一覧は `BUILTIN_MACHINES` から決まる） |

- **ダンプの寸法**: 動力学的な型のダンプと複数台のダンプは、`robots/dump_truck.py` の `DumpTruckSpec`（箱と円柱の剛体、表示はメッシュ）を使います。ダンプトラックの機械パッケージは `[bed]` から作ります。`cad_truck` の表示は名前で選んでいます（`backends/scene_assets.py`、`backends/genesis_fleet.py`）。ソースツリーの中で別のダンプを足すには、`TRUCKS` に `DumpTruckSpec` を足し、表示の分岐も直す必要があります。
- **社外秘のモデル**: リポジトリの外の機械パッケージは、git の差分に出ない。コードで登録するモデル（A・B）には、手元の機械モデル（ホイールローダー）にある「環境変数で明示したときだけ読む」仕組みはない。
- **機械レベルの指令はホイールローダーだけ**。関節レベルの指令は、ホイールローダー、cad_backhoe・cad_backhoe20・cad_dozer・cad_truck、機械パッケージ（9章）。
- **機械パッケージは 5 つの種類の機械**（format 1 の 4 つと、format 2 の `custom`）。複数台のデモ `run_fleet.py` とデモの一覧は B。
