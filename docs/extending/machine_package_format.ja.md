# 機械パッケージの書式（`coaria_machine.toml`）

[English](machine_package_format.md) | 日本語

対象: 自分の機械の機械パッケージを書く開発者。手順は [tutorial_own_machine.ja.md](tutorial_own_machine.ja.md) にある。このページはすべてのキーの一覧。

## 目次

<!-- toc:start -->
- [1. パッケージの構成](#1-パッケージの構成)
- [2. COARIA がパッケージを見つける方法](#2-coaria-がパッケージを見つける方法)
- [3. トップレベル](#3-トップレベル)
- [4. `[model]`: URDF の準備](#4-model-urdf-の準備)
- [5. `[joints]`、`[joint_speed]`、`[travel]`](#5-jointsjoint_speedtravel)
- [6. `[tool]`: 道具の接触](#6-tool-道具の接触)
- [7. `[cameras.<name>]`、`[lidars.<name>]`](#7-camerasnamelidarsname)
- [8. `[dynamic]`: `--motion dynamic`](#8-dynamic---motion-dynamic)
  - [8.1 油圧ショベル、ブルドーザー](#81-油圧ショベルブルドーザー)
  - [8.2 ホイールローダー](#82-ホイールローダー)
- [9. `[bed]`: ダンプトラック](#9-bed-ダンプトラック)
- [10. `[demo]`、`[granular]`](#10-demogranular)
- [11. `[control]`、`[actuators]`](#11-controlactuators)
- [12. 符号と座標系](#12-符号と座標系)
- [13. 種類 `custom`: 独自の機構の機械（format 2）](#13-種類-custom-独自の機構の機械format-2)
  - [13.1 `[joints.<role>]`](#131-jointsrole)
  - [13.2 `[locomotion]`](#132-locomotion)
  - [13.3 独自の機械の `[dynamic]` と `[demo]`](#133-独自の機械の-dynamic-と-demo)
  - [13.4 関節指令 `<name>_joints/0.2`](#134-関節指令-name_joints02)
- [14. できないこと](#14-できないこと)
<!-- toc:end -->

---

## 1. パッケージの構成

機械パッケージは 1 つのディレクトリ。名前が決まっているのは `coaria_machine.toml` だけ。ほかのパスはこのファイルに書く（パッケージのディレクトリからの相対パス）。

```
<package>/
  coaria_machine.toml          # マニフェスト（このページ）
  urdf/<robot>.urdf            # 機械（1 ファイル、xacro は展開済み）
  meshes/*.stl                 # URDF が参照するメッシュ（任意。プリミティブでもよい）
  control/<converter>.py       # 任意: 関節指令の変換（[control] converter）
  control/<suite>.yaml         # 任意: センサー構成（[control] suites）
```

COARIA はパッケージに書き込まない。準備した URDF とメッシュは `outputs/cache/cad_models/<name>_<hash>/` に置く（`[model]`、URDF、メッシュが変わると作り直す）。

---

## 2. COARIA がパッケージを見つける方法

| 方法 | 働き |
|---|---|
| `COARIA_MACHINE_PATH=<entry>[:<entry>...]` | 各エントリは、パッケージのディレクトリ、パッケージを並べたディレクトリ、または `coaria_machine.toml` |
| `--machine-file <path>` | `scripts/run_site.py`、`run_dig.py`、`run_truck_loading.py`、`run_scene.py`、`calibrate_dig_boom.py`、`calibrate_bucket_kinematics.py` と ROS 2 ブリッジ（`python -m coaria.adapters.ros2.bridge` と `.scene_bridge`。設定ファイルではキー `machine_files`）。1 つのパッケージを `COARIA_MACHINE_PATH` の先頭に加える。このプロセスと、そこから起動するプロセス（描画ワーカー）に効く |
| Docker | `scripts/ros2_simple_teleop.sh` / `scripts/ros2_docker.sh` に `COARIA_MACHINE_DIR=<dir>` を渡す。`/machines` に読み取り専用でマウントし、コンテナー内で `COARIA_MACHINE_PATH=/machines` にする |

規則:

- 名前: 英小文字・数字・`_`。先頭は英字。`cad_`（組み込みのモデル）や `local_`（ローカルモデル）で始まる名前と、2 つのパッケージが同じ名前を使うことはエラー。
- 壊れたパッケージは、組み込みでない名前を引いたときにエラーになる（メッセージにファイルとキーが出る）。`--machine-file` を受けるスクリプトと ROS 2 ブリッジ、設定ファイルからの起動は、組み込みの機械を使うときも、始めにパスの上のすべてのパッケージを確かめる。Python で組み込みの名前を引くだけならパスを読まないが、その機械のシミュレーションを作るときは読む。

---

## 3. トップレベル

| キー | 型 | 必須 | 意味 |
|---|---|---|---|
| `format` | 整数 | はい | `1` か `2`（種類 `custom` には `2` が要る、§13） |
| `name` | 文字列 | はい | `--machine`（実行スクリプト）、`--model`（ROS ブリッジ）、`--truck` に渡すモデル名 |
| `kind` | 文字列 | はい | `excavator`、`dozer`、`wheel_loader`、`dump_truck`、`custom`（独自の機構の機械、§13）のどれか |
| `urdf` | パス | はい | URDF（パッケージからの相対パス） |
| `note` | 文字列 | いいえ | 自由記述（レポートに出る） |

---

## 4. `[model]`: URDF の準備

COARIA は URDF のシミュレーター用コピーを作る。各リンクの座標系は原点（関節の位置）を保ち、ゼロ姿勢で機械の軸にそろえる（x 前、y 左、z 上。REP-103）。関節の軸、範囲、`mimic` の係数もそれに合わせる。メッシュは新しい座標系に焼き込み、面を減らす。`<box>`・`<cylinder>`・`<sphere>` で描いたリンクは、それらを 1 つのメッシュにする（そのリンクのプリミティブの visual をすべて。色は最初の visual の色。URDF の material の参照も解決する）。1 つのリンクは、メッシュの visual（最初の 1 つを使う）か、プリミティブの visual のどちらか。

| キー | 型 | 既定値 | 意味 |
|---|---|---|---|
| `root_origin` | [x, y, z] m | [0, 0, 0] | ルートリンクの新しい原点（URDF の座標）。油圧ショベル・ブルドーザーは機械の中心の真下の地面。ホイールローダーは後車軸の中心（車軸の高さ）。ダンプトラックは地面の上。`[bed]` はこの座標系で書く |
| `flip` | [関節, ...] | [] | 符号を逆にする関節（§12 に合わせる） |
| `limits` | {関節 = [下限, 上限]} | URDF | `flip` の後の関節の範囲（rad または m） |
| `no_collision` | [リンク, ...] | [] | 表示だけのリンク（シリンダー、ロッド、ガラス） |
| `wheels` | {リンク = [半径, 幅]} m | {} | 車輪のリンク。座標系の z を車軸にし、衝突は円柱。ホイールローダーは 4 つの車輪のリンクに必須で、半径は `[travel] wheel_radius` と同じ |
| `colors` | {リンク = "r g b a"} | URDF | リンクの visual の色 |
| `visual_faces` | [割合, 最小, 最大] | [0.12, 1500, 40000] | 表示用メッシュの面の削減 |
| `collision_faces` | 整数 | 1500 | 衝突用メッシュの面の数 |
| `[[model.linkages]]` | テーブルの配列 | — | 表示用のシリンダー: `barrel`（関節）、`rod`（関節）、任意で `attach_link`、`tip` [x, y, z] |
| `[[model.paint]]` | テーブルの配列 | — | 1 つのリンクのメッシュの一部の部品に色を付ける: `link`、`rgba`、`bodies` = [[[lo x, y, z], [hi x, y, z]], ...]（準備後のリンク座標系の外形の箱。許容 0.01 m）、`label` |

---

## 5. `[joints]`、`[joint_speed]`、`[travel]`

`[joints]`: 役割 → URDF の関節名（revolute、continuous、prismatic）。`[joint_speed]`: 役割 → 角速度の上限（rad/s）。関節指令の上限になる。役割は種類で決まる（種類 `custom` は代わりに役割と走行を自分で宣言する: §13）。

| 種類 | 役割 | `[joints]` の `wheels` |
|---|---|---|
| `excavator` | `swing`、`boom`、`arm`、`bucket` | — |
| `dozer` | `lift`、`tilt` | — |
| `wheel_loader` | `steer`（車体の屈折）、`boom`、`bucket` | 必須。4 つの関節を、左後、右後、左前、右前の順に |
| `dump_truck` | `vessel`（荷台のヒンジ） | 必須。`[bed] axles_x` の車軸ごとに 2 つ。車軸はその順、各車軸は左、右の順 |

車輪の関節は `continuous`（または `revolute`）。前へ転がる向きが正（確認ツールで確かめる）。

`[travel]`（油圧ショベル、ブルドーザー）:

| キー | 単位 | 意味 |
|---|---|---|
| `track_length` | m | 履帯 1 本の接地長（地形への追従） |
| `track_gauge` | m | 左右の履帯の中心線の間隔 |
| `max_speed` | m/s | 走行速度の上限 |
| `max_yaw_rate` | rad/s | 旋回の角速度の上限 |
| `body_link` | リンク | 油圧ショベルだけ（必須）: 旋回する上部旋回体のリンク |

`[travel]`（ホイールローダー）:

| キー | 単位 | 意味 |
|---|---|---|
| `max_speed` | m/s | 走行速度の上限（車輪の角速度の上限 = `max_speed / wheel_radius`） |
| `wheel_radius` | m | タイヤの半径（`[model.wheels]` と同じ） |
| `spawn_height` | m | 開始時のルートリンクの高さ。車軸の高さに少しの落下分（0〜0.05 m）を足す |
| `base_link` | リンク | 任意: 後部車体（既定値: URDF のルートリンク） |

`[travel]`（ダンプトラック）:

| キー | 単位 | 意味 |
|---|---|---|
| `max_speed` | m/s | 走行速度の上限 |
| `max_yaw_rate` | rad/s | 旋回の角速度の上限 |
| `track_length` | m | 任意: 既定値は `[bed] axles_x` の前と後の車軸の間隔 |
| `track_gauge` | m | 任意: 既定値は `[bed] track` |

パッケージの機械の関節指令は `<name>_joints/0.1`:

| 種類 | 入力（この順） |
|---|---|
| 油圧ショベル、ブルドーザー | 役割の関節ごとの角速度（[joints] の順）の後に `track_left`、`track_right`（履帯ローラーの角速度 rad/s。半径は `[dynamic] roller_radius`、`[dynamic]` がなければ 0.2 m） |
| ホイールローダー | `steer`、`boom`、`bucket` の角速度（名前は URDF の関節名）の後に、4 つの車輪の角速度（rad/s） |
| ダンプトラック | `vessel` の角速度の後に、`wheel_<axle>_<left\|right>` の角速度（`[bed]` の車軸ごと、前の車軸から。rad/s。スキッドステア: 左右の側） |

---

## 6. `[tool]`: 道具の接触

油圧ショベル、ブルドーザー、ホイールローダー、独自の機械（ダンプトラックに `[tool]` はない。荷台は `[bed]`、§9）。道具の外形は、準備後の道具のリンク座標系（ゼロ姿勢で x 前、z 上、原点は道具の関節）での visual のメッシュから作る。点は [x, z]（m）。

| キー | 既定値 | 意味 |
|---|---|---|
| `link` | 必須 | バケット・排土板のリンク |
| `edge_xz` | 必須 | 刃先。外形の上に置く（メッシュの側面の凸包。0.02 m 以内） |
| `lip_xz` | 必須 | 開口の上端（バケット）、排土板の上端。これも外形の上 |
| `mode` | 油圧ショベルと独自の機械 `drive`、ブルドーザー `push`、ホイールローダー `attitude` | `drive`: 積荷はバケットに乗って動く。`attitude`: バケットの姿勢で入る量が積荷。`push`: 排土板は何も運ばず、切った土は前へ押される |
| `heap_factor` | 1.0 | すり切りより上の山の高さ（0〜3） |
| `side_spill_cost` | 1.0（ブルドーザー 10.0） | 道具の両端の外へこぼす費用 |
| `width_margin` | 0.0 m | メッシュの幅から片側ずつ引く量（側板） |
| `shell_abs_y` | なし | abs(y) がこれより大きい頂点で外殻の外形を作る（側板だけ。間のピンのボスを除く） |
| `mouth_lip_xz` | なし | バケット: MPM の衝突板を内側の外形に沿わせ、開口を刃先からこの点までにする |
| `teeth` | false | `edge_xz` に歯が並ぶバケット（`mouth_lip_xz` が要る）。床の板は歯の付け根から、歯ごとに 1 枚の板 |
| `side_pour` | false | 横に傾くと側板を越えてこぼれるバケット（横に捨てるバケット）: すり切りの容量のこぼれる高さを (幅 / 2) sin(ロール) だけ下げ、山盛りの分はロール 0 から 0.1 rad までで直線的になくし、こぼれた分は低い側の側板に沿って落ちる。`push` とは使えない |
| `edge_thickness` | なし | 刃先か歯の厚さ（m、0 より大きく 0.5 以下）。なし: モデルの既定値。このキーと次の 2 つは `--resistance wedge` だけが使う |
| `rake_deg` | なし | 関節の回転が 0 のときの、床の板（排土板では面）の水平からの角度（度）。刃先から離れるほど高くなる向きが正。外形から決まる角度との差は 45 度以下（`python -m coaria.machines.check` が並べて表示する）。なし: 外形から決める |
| `edge_width` | なし | 刃先の幅、または全部の歯を合わせた幅（m、道具の幅以下）。なし: 歯の幅の合計か、道具の幅 |
| `extra_xz` | なし | 外形に加える点（排土板の前の土のくさびなど） |
| `work_links` | [リンク] | ダンプトラックとの衝突・すき間の確認に使うリンク（既定値: 道具のリンク） |

使う場所: T0 の高さ場（切削、積荷の台帳、反力）、剛体粒プール（外形の中の粒を保持）、MPM の粒子の板（`--granular mpm`）。結果は `python -m coaria.machines.check` の図（道具の断面）で確かめる。

---

## 7. `[cameras.<name>]`、`[lidars.<name>]`

機械の座標系に固定した取付位置（`parent`: `base` またはリンク名）。名前が `ego` のカメラが `--cameras ego` の視点。LiDAR はブリッジの `--lidars <name>`。

| キー | 単位 | 意味 |
|---|---|---|
| `parent` | — | `base`（既定値）またはリンク |
| `xyz` | m | 親の座標系での位置（必須） |
| `rpy_deg` | 度 | ロール、ピッチ（正で下を向く）、ヨー（既定値 [0, 0, 0]） |
| `vfov_deg` | 度 | カメラだけ: 縦の画角（1〜170、既定値 60） |
| `note` | — | 自由記述 |

---

## 8. `[dynamic]`: `--motion dynamic`

### 8.1 油圧ショベル、ブルドーザー

動力学的な型は、組み込みの油圧ショベル・ブルドーザーと同じローラー式の履帯（`coaria.backends.site_physical.CrawlerParams`）。この節がないと `--motion dynamic` はエラー。

| キー | 単位 | 必須 | 意味 |
|---|---|---|---|
| `roller_radius` | m | はい | 履帯ローラーの半径 |
| `roller_mass` | kg | はい | ローラー 1 個の質量（車体の質量から引く） |
| `track_width` | m | はい | 履帯の幅 |
| `body` | [x, y, z] m | はい | ローラーの上の車体の衝突用の箱 |
| `[dynamic.joint_torque]` | N m | はい | 役割ごとのトルクの上限（両方向） |
| `n_rollers` | — | いいえ | 片側のローラーの数（既定値 5） |
| `drawbar`、`friction`、`omega`、`joint_lead`、`slip_rad`、`yaw_kp`、`yaw_ki`、`yaw_i_max`、`yaw_boost`、`plates`、`plate_thick`、`plate_threshold`、`plate_rise`、`reaction_clamp_w`、`reaction_tau`、`reaction_rise_w`、`tool_reaction_mass`、`roller_shape` | | いいえ | `CrawlerParams` と同じ（既定値もそこ） |
| `[dynamic.rate_accel]` | rad/s² | いいえ | 役割ごとの角速度指令の変化の上限 |

URDF の質量と慣性はそのまま使う。

### 8.2 ホイールローダー

動力学的な型は組み込みのホイールローダーと同じ（Genesis の剛体、車輪のトルク、タイヤのばね）。この節は任意。なければ組み込みの値を使う。

| キー | 単位 | 既定値 | 意味 |
|---|---|---|---|
| `tractive_force` | N | 200000 | 全車輪の合計の最大けん引力（車輪のトルク = 力 / 4 × 半径） |
| `max_terrain_force` | N | 250000 | バケットにかかる地形の反力の上限 |
| `[dynamic.suspension]` | | あり | 車輪ごとのタイヤのたわみ: `sag`（m、自重での静的な沈み、既定値 0.04）、`zeta`（減衰比、0.3）、`bump`（m、0.10）、`droop`（m、0.03）、`hub_mass`（kg、60）。`enabled = false` で切る |

`[travel] max_speed`、`[joint_speed]`、この 2 つの力は、実行で値を決めていないときに使う（コマンドラインやコードで決めた値が優先）。

ダンプトラックに `[dynamic]` はない。値は `[bed] empty_mass` と `bed_torque`（§9）。

---

## 9. `[bed]`: ダンプトラック

`kind = "dump_truck"` で必須。位置はゼロ姿勢のトラックの座標系（準備後のルートリンク。地面の上、x は運転席へ向かう前、z 上）で書く。単位は m。COARIA は床の箱を、積荷の台帳の荷台と、バケット・粒子の衝突に使う。表示する荷台は URDF の荷台のリンク。

| キー | 必須 | 意味 |
|---|---|---|
| `link` | はい | 荷台のリンク（`vessel` の関節の子） |
| `floor_x`、`floor_y` | はい | 床の内側、[小, 大] |
| `floor_z` | はい | 床の上面。積荷の台帳の床 |
| `side_height` | はい | 床から側板・後あおりの上端まで（縁 = `floor_z + side_height`） |
| `wall` | はい | 壁の厚さ |
| `guard_height` | はい | 床から前の保護枠の上端まで |
| `cab_x`、`cab_z` | はい | 運転席の箱、[小, 大]。ローダーのバケットとの衝突に使う |
| `cab_width` | はい | 運転席の箱の幅 |
| `wheel_radius` | はい | タイヤの半径（駆動） |
| `axles_x` | はい | 車軸の x。2 つ以上、前の車軸から。`[joints] wheels` はこの順 |
| `track` | はい | 左右の車輪の間隔 |
| `floor_top_z` | いいえ | 表示の床の上面が `floor_z` より高いとき、その高さ（物理の床板をそこまで上げる） |
| `nominal_payload_kg` | いいえ | 定格の積載量（既定値 10000）。積荷と並べてレポートに出す |
| `empty_mass` | いいえ | `--motion dynamic`: 生成するトラックの車体の質量（kg。既定値は組み込みのトラック） |
| `bed_torque` | いいえ | `--motion dynamic`: 荷台を上げるトルクの上限（N m、両方向。既定値は組み込みのトラック） |

COARIA は床の箱を、ヒンジ（`vessel` の関節の原点）を通して荷台のリンク座標系に移す。そのため箱は表示の荷台と一緒に傾く。確認ツールは箱と荷台のメッシュを比べる（[チュートリアル](tutorial_own_machine.ja.md)のダンプトラックの章）。

---

## 10. `[demo]`、`[granular]`

`[demo]` は、その種類の組み込みのデモ（油圧ショベル: 掘って放土、ブルドーザー: 押土、ダンプトラック: コンベヤーの下で積んで走り、荷台を傾ける、ホイールローダー: `run_dig.py` の掘削）を、`run_site.py --policy demo`、`run_dig.py`、ブリッジの場面のために設定する。デモは動作の確認用で、制御器ではない。

| キー | 意味 |
|---|---|
| `scale` | 基準のデモの長さをこの倍にする（1.0: 油圧ショベルは約 3.9 t・到達 3.9 m、ブルドーザーは約 12 t の機械） |
| `[demo.init_joints]` | 役割ごとの開始姿勢（rad） |
| `[demo.scenario]` | `ExcavatorScenario` / `DozerScenario` / `DumpTruckScenario`（`coaria.policies.site_scripts`）のフィールド。場面を作るときに確認する |

ホイールローダーの `[demo]`:

| キー | 意味 |
|---|---|
| `dig_boom` | 掘削に近づくときのブームの角度（rad）。`scripts/calibrate_dig_boom.py` で測る（前輪に荷重があり、バケットが地面から浮いている） |
| `edge_x0` | 任意: 近づく姿勢での刃先の x（m、車体を x = 0 に置く）。既定値は `dig_boom` での URDF からの計算 |

`[granular]` の `particles = false` で、この機械の MPM の粒子の場面を止める（既定値 true: 種類の場面を拡大縮小して使う。ダンプトラックの粒子の場面は、放土の場所で荷台を傾ける場面）。

---

## 11. `[control]`、`[actuators]`

| キー | 意味 |
|---|---|
| `converter` | `"<file>.py:<factory>"`: 関節指令の変換。ブリッジは `--joint-converter package` で読む |
| `suites` | [`<file>.yaml`, ...]: センサー構成。その ID（ファイル名）を `--sensor-suite <id>/<version>` に渡せる。ファイルの `suite.machine` はパッケージの名前 |

`[actuators]` には、指令への応答を書きます（[../manual.ja.md](../manual.ja.md) 4.6節）。この機械の既定になります。`--actuators` と、設定ファイルの `actuators` が優先です。

```toml
[actuators]
model = "per_joint"        # 省ける。自作のクラスは "<file>.py:<Class>"
[actuators.channels]       # 役割、関節の名前、"travel"、"default" のどれか
default = { deadtime_s = 0.1, tau_s = 0.1 }
boom = { deadtime_s = 0.2, tau_s = 0.1 }
```

値の横に、出どころ（測定、文献、仮の値）を書いてください。`[actuators]` を書くとき、custom の機械（§13）の役割に `default` と `travel` という名前は使えません。ホイールローダーのレバーの指令は、この節を使いません。

---

## 12. 符号と座標系

| 種類 | 役割 | 正の値 |
|---|---|---|
| excavator | `swing` | 上部旋回体が左へ回る（上から見て反時計回り） |
| | `boom` | ブームが上がる |
| | `arm` | アームが外へ（機械から離れる向きへ）出る |
| | `bucket` | バケットを巻き込む（閉じる） |
| dozer | `lift` | 排土板が下がる |
| | `tilt` | 排土板が前向きの軸のまわりに回る（左端が上がる） |
| wheel_loader | `steer` | 前部車体が左へ曲がる（上から見て） |
| | `boom` | ブームが上がる |
| | `bucket` | バケットを巻き込む（後ろへ傾ける） |
| | 車輪 | 前へ転がる |
| dump_truck | `vessel` | 荷台が下がる。負の値で荷台が上がる（前が持ち上がる） |
| | 車輪 | 前へ転がる |
| custom | 自分の役割 | 各 `[joints.<role>]` の `positive` の文（§13.1）。走行は前へ転がる |

座標系: x 前、y 左、z 上。URDF の向きが逆なら `flip` を使う。確認ツールは `flip` の後の軸と範囲を表示する。

---

## 13. 種類 `custom`: 独自の機構の機械（format 2）

`kind = "custom"` には `format = 2` が要る。format 1 のパッケージは `format = 2` でも読め、同じ機械になる。手順: [tutorial_own_machine.ja.md](tutorial_own_machine.ja.md) §12、サンプル [sample_mucking_loader](../../examples/machine_package/sample_mucking_loader)。

独自の機械のパッケージの節: トップレベル（§3）、`[model]`（§4）、`[joints.<role>]` と `[locomotion]`（下）、`[tool]`（§6、必須）、`[cameras.<name>]` / `[lidars.<name>]`（§7）、`[dynamic]` と `[demo]`（下）、`[control]` と `[actuators]`（§11）。`[joint_speed]`、`[travel]`、`[bed]` はエラー。`[granular] particles` は false だけ（粒子の場面はない）。

### 13.1 `[joints.<role>]`

駆動する関節ごとに 1 つの表。役割は自分で決める名前（a-z、0-9、`_`。先頭は英字。`wheels` は予約）。2 つの役割が同じ URDF の関節を指すことはできない。

| キー | 単位 | 既定 | 意味 |
|---|---|---|---|
| `joint` | — | 必須 | URDF の関節（revolute か continuous。prismatic は運動学的な型でだけ） |
| `mode` | — | `velocity` | `position`、`velocity`、`torque`: この関節について関節指令が運ぶもの |
| `speed` | rad/s（m/s） | 必須 | 角速度の上限: 速度の範囲、位置の目標に近づく最大の速さ、トルクの関節が報告する速度の範囲 |
| `effort` | N m（N） | 必須 | 動力学的な型での駆動部の上限（両方向）。トルクの関節では指令の範囲 |
| `positive` | — | "" | 正の値で何が起きるかを自分の言葉で（確認ツールが表示する。独自の役割には決まった符号の表がない） |

指令が期限切れになると、位置とトルクの関節は止まり始めたときの位置を保ち（`effort` の範囲で）、速度の関節は角速度 0 になり、走行は止まる。これは期限切れの指令に対するシミュレーターの処理。トルクの関節には動力学的な型が要る。運動学的な型はエラーにする。

### 13.2 `[locomotion]`

| キー | 単位 | 型 | 意味 |
|---|---|---|---|
| `type` | — | すべて | `tracks`、`wheels`（スキッドステア）、`articulated`（すべての車輪を駆動し、屈折の関節でかじを取る）、`none` |
| `max_speed`、`max_yaw_rate` | m/s、rad/s | `none` 以外 | 走行の上限 |
| `gauge` | m | すべて | 左右の履帯・車輪の中心線の間の距離 |
| `contact_length` | m | `tracks`、`none` | 接地の長さ（地形への追従） |
| `wheel_radius` | m | `wheels`、`articulated` | タイヤの半径（動力学的な型のローラーの半径にもなる） |
| `wheelbase` | m | `wheels` | 前軸から後軸まで |
| `steer` | 役割 | `articulated` | 屈折の関節の役割（方式は `position` か `velocity`） |
| `front_length`、`rear_length` | m | `articulated` | ヒンジから前軸・後軸まで。等しくする（違う値はエラー） |

ルートのリンク: 地面に置く。`articulated` は屈折のヒンジ、ほかの型は接地の中央の下。`articulated` の運動学的なヨーレート: v sin(γ) / (front_length cos(γ) + rear_length)、γ は屈折角。車輪のリンクは URDF では `fixed` の関節（描かれ、衝突するが、回らない）。

### 13.3 独自の機械の `[dynamic]` と `[demo]`

`[dynamic]` は §8.1 から `[dynamic.joint_torque]` を除いたもの（上限は各関節の `effort`）。違い:

| キー | 独自の機械での既定 |
|---|---|
| `roller_radius` | `[locomotion] wheel_radius` があればその値（`tracks` と `none` では必須） |
| `n_rollers` | `wheels` と `articulated` は片側 2（車軸ごとに 1）、ほかは 5 |
| `plates` | `wheels` と `articulated` では false |
| `[dynamic.rate_accel]` | 役割ごと（rad/s²）: 角速度の変化を制限する。位置の関節は目標に最大 sqrt(2 × 加速度 × 誤差) で近づく |

ローラーは車輪の代わり（タイヤのばねはなく、車輪ごとのかじ取りもない）。屈折のヨーは、ヨーレートのフィードバックで運動学の式に従う。表示のリンク機構は、動力学的な型では固定した物体になる。

独自の機械の `[demo]` は確認の場面で、デモの動きではない:

| キー | 既定 | 意味 |
|---|---|---|
| `terrain_size` | [20, 12] m | 平らな地面の x と y の大きさ |
| `piles` | [] | [[x, y, 半径, 高さ], ...]（m） |
| `[demo.init_joints]` | 0 | 役割ごとの開始の値（rad / m） |

### 13.4 関節指令 `<name>_joints/0.2`

入力の順: `[joints.<role>]` ごとに 1 つ（URDF の関節名）をその方式の単位で、その後に走行の型の駆動:

| 方式 | 単位 | 範囲 | フォールバック |
|---|---|---|---|
| `position` | rad（m） | 関節の範囲 | 0 にいちばん近い値 |
| `velocity` | rad/s（m/s） | ±`speed` | 0 |
| `torque` | N m（N） | ±`effort` | 0 |

| 走行 | 駆動の入力（rad/s、前進が正） |
|---|---|
| `tracks` | `track_left`、`track_right`（ローラーの速さ） |
| `wheels` | `drive_left`、`drive_right` |
| `articulated` | `drive`（すべての車輪） |
| `none` | — |

出力: 駆動する関節ごとの `<joint>_position` と `<joint>_velocity`、その後に `<drive>_velocity`（`<name>_joints/0.1` と同じ）。変換は方式を `info.joint_modes` から読む。フォールバックは上のフォールバックの値に変換する。

---

## 14. できないこと

- 独自の機械（§13）には、組み込みのデモの動き、粒のプール、MPM の粒子がない（T0 だけ）。`[tool]` が要る。屈折は前後の長さが等しいものだけ。`prismatic` の駆動する関節は運動学的な型でだけ使える。複数台のデモ `run_fleet.py` には入らない。
- ホイールローダーは車輪 4 つと屈折 1 つ。ダンプトラックは後ろにヒンジのある荷台 1 つと、スキッドステアの車輪。
- 積み込みのデモ（`run_truck_loading.py`）の配置は、組み込みの `cad_wl` と `cad_truck` に合わせてある。大きさの違う機械には、別の配置が要ることがある。
- メッシュの visual はリンクごとに 1 つ（またはプリミティブ）。
- 表示用の 4 節リンク（`FourBar`）はない。
- 複数台のデモ（`run_fleet.py`）とデモ一覧（`configs/demos/manifest.toml`）はパッケージを受け付けない。`run_scene.py` と複数台用の ROS 2 ブリッジは受け付ける。
