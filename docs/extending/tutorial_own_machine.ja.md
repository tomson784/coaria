# チュートリアル: 自分の機械を入れる

[English](tutorial_own_machine.md) | 日本語

対象: 自分の機械（URDF とメッシュ）を COARIA で動かし、自分の指令信号で操作し、バケット・排土板・荷台の働きを設定したい開発者。

組み込みの `cad_*` モデルはサンプル。自分の機械は COARIA のソースツリーに入れない。**機械パッケージ**（URDF とマニフェストを入れたディレクトリ）を書き、COARIA にその場所を教える。マニフェストのすべてのキーは [machine_package_format.ja.md](machine_package_format.ja.md) にある。作業は 4 つのサンプルのパッケージで示す。どれも箱と円柱で作った独自の機械で、数値は切りのよい値。実在の機械のデータではない。

| サンプル | 種類 | 章 |
|---|---|---|
| [sample_excavator](../../examples/machine_package/sample_excavator) | `excavator` | §3〜§9（ブルドーザーも同じ。違いはその場で書く） |
| [sample_wheel_loader](../../examples/machine_package/sample_wheel_loader) | `wheel_loader` | §10 |
| [sample_dump_truck](../../examples/machine_package/sample_dump_truck) | `dump_truck` | §11 |
| [sample_mucking_loader](../../examples/machine_package/sample_mucking_loader) | `custom`（独自の機構） | §12 |

コマンドはリポジトリのルートで実行する。`PY` は、`src` をパスに入れた自分の環境の Python。

```bash
PY="env -u PYTHONPATH PYTHONPATH=src python"
```

## 目次

<!-- toc:start -->
- [1. できること](#1-できること)
- [2. 作業の進め方](#2-作業の進め方)
- [3. パッケージの構成](#3-パッケージの構成)
- [4. URDF を書く](#4-urdf-を書く)
- [5. マニフェストを書く](#5-マニフェストを書く)
- [6. パッケージを確認する](#6-パッケージを確認する)
- [7. 関節の向きと範囲](#7-関節の向きと範囲)
- [8. 道具の接触を設定する](#8-道具の接触を設定する)
- [9. 動かして動力学の値を決める](#9-動かして動力学の値を決める)
- [10. ホイールローダー](#10-ホイールローダー)
  - [10.1 URDF と座標系](#101-urdf-と座標系)
  - [10.2 マニフェスト](#102-マニフェスト)
  - [10.3 確認の出力](#103-確認の出力)
  - [10.4 掘削のブームの角度: 前輪とバケットの荷重を測る](#104-掘削のブームの角度-前輪とバケットの荷重を測る)
  - [10.5 動力学の値](#105-動力学の値)
  - [10.6 動かす](#106-動かす)
  - [10.7 トラックへの積み込み](#107-トラックへの積み込み)
- [11. ダンプトラック](#11-ダンプトラック)
  - [11.1 URDF と座標系](#111-urdf-と座標系)
  - [11.2 マニフェストと `[bed]`](#112-マニフェストと-bed)
  - [11.3 確認の出力](#113-確認の出力)
  - [11.4 動力学の値: 空車の質量と荷台のトルク](#114-動力学の値-空車の質量と荷台のトルク)
  - [11.5 動かす](#115-動かす)
- [12. 独自の機構の機械](#12-独自の機構の機械)
  - [12.1 URDF: 駆動する関節と表示のリンク機構](#121-urdf-駆動する関節と表示のリンク機構)
  - [12.2 関節を宣言する](#122-関節を宣言する)
  - [12.3 駆動の方式を選ぶ](#123-駆動の方式を選ぶ)
  - [12.4 力の上限: 取り方と確かめ方](#124-力の上限-取り方と確かめ方)
  - [12.5 走行](#125-走行)
  - [12.6 道具](#126-道具)
  - [12.7 確認の出力](#127-確認の出力)
  - [12.8 変換](#128-変換)
  - [12.9 `--run` で確かめる](#129---run-で確かめる)
  - [12.10 動かす](#1210-動かす)
- [13. センサー](#13-センサー)
- [14. 制御の入出力: 自分の指令信号](#14-制御の入出力-自分の指令信号)
- [15. ROS 2](#15-ros-2)
- [16. テストとできないこと](#16-テストとできないこと)
<!-- toc:end -->

---

## 1. できること

| 書くもの | COARIA がすること |
|---|---|
| URDF（とメッシュ） | 表示、衝突、運動学、その種類の動力学的な型（Genesis） |
| `coaria_machine.toml` | 関節の役割と範囲、道具の接触（T0、剛体粒プール、MPM の板）または荷台、カメラ、LiDAR、デモの場面 |
| 変換の `.py`（任意） | ROS 2 のトピックの自分の指令信号を、関節指令に変換する |
| センサー構成の `.yaml`（任意） | 自分の機械と同じ GNSS / IMU / エンコーダーをブリッジが出す |

機械は、その**種類**（`excavator`、`dozer`、`wheel_loader`、`dump_truck`）の機械モデルを使う。運動モデル（`--motion kinematic|dynamic`）、道具の扱い、駆動はその種類のもの。独自の機構（別の関節、横に捨てるバケット、独自の駆動）を持つ機械は種類 `custom`。関節、各関節の指令のしかた、走行の型を自分で宣言する（§12）。

---

## 2. 作業の進め方

目標は、値が自分の機械に合ったパッケージ。デモがきれいに動くことは目標ではない。組み込みのデモは台本どおりに動く紹介用で、機械によい仕事をさせるのは自分の制御器の役目。デモの実行は動作の確認（パッケージが読める、関節が正しい向きに動く、破綻しない）として使う。値が正しいことの証明にはならない。

パッケージのどの値も、同じ手順で決める。

1. **自分のデータから取る。** 図面、CAD、仕様書、機械での計測。値ごとに出どころを書き残す。
2. **書く。** URDF かマニフェストに書く。
3. **静的に確かめる。** 確認ツール（§6）で、符号、座標系、外形、高さを見る。数値と図が出るので、自分のデータと比べる。
4. **シミュレーターで測る。** 各章の計測スクリプト（キャリブレーションのスクリプト、`report.json` の項目）を使う。どの数値を読むか、どの範囲なら正しいかは各章に書く。
5. **原因を調べる。** 数値が合わないときは、各章のよくある原因を見る。

値は 1 つずつ変え、手順ごとに確認の出力を残す。推測で決めた値は、マニフェストのコメントにそう書く。

---

## 3. パッケージの構成

```
examples/machine_package/
  sample_excavator/                     # 1 パッケージ = 1 ディレクトリ
    coaria_machine.toml                 # マニフェスト（名前は固定）
    urdf/sample_excavator.urdf          # 機械
    meshes/bucket.stl                   # バケット（ほかのリンクはプリミティブ）
    tools/make_bucket_stl.py            # サンプルがバケットのメッシュを作った方法
    control/sample_converter.py         # 自分の指令信号 -> 関節指令
    control/sample_excavator_basic.yaml # センサー構成
  sample_wheel_loader/                  # §10（構成は同じ。control/converter.py）
  sample_dump_truck/                    # §11（メッシュなし。荷台は箱で描く）
  sample_mucking_loader/                # §12（種類 custom。control/converter.py、meshes/bucket.stl）
```

パッケージはどこに置いてもよい（自分のリポジトリ、共有ドライブ）。COARIA は読むだけ。準備したコピーは `outputs/cache/cad_models/` に置く。

---

## 4. URDF を書く

規則（詳細: [machine_package_format.ja.md](machine_package_format.ja.md) §4、§12）:

1. 1 ファイル。xacro は展開する。ルートリンクは 1 つ。単位は m、kg、rad。
2. 座標系: x 前、y 左、z 上（REP-103）。ルートリンクの位置は種類で決まる。油圧ショベル・ブルドーザーは機械の中心の真下の地面、ホイールローダーは後車軸の中心、ダンプトラックは地面の上（または `[model] root_origin` で動かす）。
3. 動く関節は `revolute` / `continuous` / `prismatic` で、`<limit>` を書く。正の値で COARIA が期待する動きにする（§7）。URDF の向きが逆なら、URDF を直さず `[model] flip` に関節を書く。
4. すべてのリンクに `<inertial>` を書き、本当の質量と重心にする。動力学的な型はそのまま使う。質量が違うと荷重が違って出る（§9、§10.4、§11.4）。
5. visual: メッシュ（`package://<任意の名前>/meshes/x.stl` または URDF からの相対パス）か、`<box>` / `<cylinder>` / `<sphere>`。メッシュの visual はリンクごとに 1 つ。プリミティブはいくつでもよい。
6. 道具（バケット、排土板）は 1 つのリンク。その visual が道具の形になる。COARIA はそこから外形を取る。

確かめ方: 確認ツール（§6）は、準備後のすべての関節を表示し、ゼロ姿勢の機械を描く。図を自分の機械の側面図と比べる。車輪や履帯の位置、ブームの支点、全長、全高を見る。部品の位置がずれていれば、関節の `<origin>` が違う。部品が回っていれば、リンクの座標系が機械の軸と違い、COARIA が回している（関節の表の軸の列を見る）。

サンプルは、ゼロ姿勢ですべてのリンクの座標系を機械の軸と平行にしている。そのため COARIA の準備で変わるのはルートだけ。バケットは 2 枚の側板の間の閉じた殻で、[tools/make_bucket_stl.py](../../examples/machine_package/sample_excavator/tools/make_bucket_stl.py) で作った。開口は機械の方（後ろ）を向く。バケットの座標系で、刃先は (x, z) = (-0.25, -0.62) m、開口の上端は (-0.10, 0.02) m。

---

## 5. マニフェストを書く

サンプルの [coaria_machine.toml](../../examples/machine_package/sample_excavator/coaria_machine.toml) の前半:

```toml
format = 1
name = "sample_excavator"           # the model name for --machine (run scripts) / --model (ROS bridge)
kind = "excavator"
urdf = "urdf/sample_excavator.urdf"

[joints]                            # role -> URDF joint
swing = "swing_joint"
boom = "boom_joint"
arm = "arm_joint"
bucket = "bucket_joint"

[joint_speed]                       # rad/s, the joint command limits
swing = 0.7
boom = 0.4
arm = 0.5
bucket = 0.8

[travel]
track_length = 1.8                  # m
track_gauge = 1.2                   # m
max_speed = 1.0                     # m/s
max_yaw_rate = 0.4                  # rad/s
body_link = "swing_link"            # the upper structure (swings)
```

値の出どころ:

| 値 | 取り方 | 確かめ方 |
|---|---|---|
| `[joint_speed]` | レバーを全開にしたときの、各関節の全ストロークの時間（仕様書、または機械でストップウォッチ）。角速度 = 関節の範囲 / 時間 | 確認ツールが関節ごとに `rate <=` を出す。実行ではすべての関節指令をこの値で切る |
| `track_length`、`track_gauge` | 図面: 履帯 1 本の接地長、左右の履帯の中心線の間隔 | 確認の図（§6）に機械が出る。地形は履帯の接地面に沿う |
| `max_speed`、`max_yaw_rate` | 仕様書（走行速度。低速段で作業するならその値） | 実行の `log.csv`: 速度がこれを超えない |

`[tool]` は §8、取付位置は §13、`[dynamic]` は §9、`[control]` は §14。`[demo]` は組み込みのデモを機械の大きさに合わせる（`scale = 1.0` は約 3.9 t の機械。長さが 2 倍なら 2.0）。開始姿勢もここで決める。デモは動けばよい。デモの見た目のために機械の値を変えない。

---

## 6. パッケージを確認する

```bash
$PY -m coaria.machines.check examples/machine_package/sample_excavator --run 20
```

すべてのキーを確かめる（エラーにはファイルとキーが出る）。準備後の関節を表示し、機械を作り、変換とセンサー構成を読み込む。`--run <秒>` を付けると、その秒数だけ運動学的な型のデモを CPU で動かす。サンプルの出力（一部）:

```
[2] joints after COARIA's preparation (normalised frames, flip applied)
  swing   swing_joint   revolute  axis [0.0, 0.0, 1.0]   limits [-3.142, +3.142] rad  rate <= 0.70 rad/s  + turns the upper structure left ...
  boom    boom_joint    revolute  axis [0.0, -1.0, 0.0]  limits [-0.700, +0.610] rad  rate <= 0.40 rad/s  + raises the boom
  ...
[6] kinematic demo, 20 s (CPU)
  max payload 0.121 m3, volume error 1.5e-16, wall 0.9 s
OK
```

読み方:

| ブロック | 比べるもの |
|---|---|
| `[2]` 関節 | `flip` の後の軸と範囲。`+` の後の文は、正の値で**そうならなければならない**動き（§7）。規則であって、測った結果ではない。範囲を自分の機械の関節の範囲と比べる |
| `[3]` 種類のブロック | 種類ごとの数値: 道具の外形（油圧ショベル、ブルドーザー）、車輪と刃先の高さ（§10.3）、荷台とヒンジ（§11.3） |
| `[4]` 図 | `outputs/machine_check/<name>/check.png`: ゼロ姿勢、デモの姿勢、道具か荷台の断面 |
| `[6]` デモ | `volume error` は 1e-15 程度にとどまる（体積の台帳が合う）。積荷の量は動作の確認の数値でしかない |

---

## 7. 関節の向きと範囲

| 種類 | 役割 | 正の値 |
|---|---|---|
| excavator | `swing`、`boom`、`arm`、`bucket` | 左へ旋回、ブーム上げ、アームを外へ、バケットの巻き込み |
| dozer | `lift`、`tilt` | 排土板を下げる、左端が上がる |
| wheel_loader | `steer`、`boom`、`bucket` | 前部車体が左、ブーム上げ、バケットの巻き込み（後ろへ傾ける） |
| dump_truck | `vessel` | 荷台を下げる（負の値で上がる） |

車輪は正の角速度で前へ転がる。

確かめ方: `check.png` の中央のデモの姿勢は、デモの開始の関節の値を使う（サンプルの油圧ショベルではブーム +0.4 rad など）。そこでブームがゼロ姿勢より低ければ、向きが逆。ダンプトラックは確認ツールが測る（§11.3）。符号が逆なら URDF を直さず `[model] flip = ["<関節>"]` を書き、もう一度確認する。軸の列の符号が変わる。

範囲: 自分の機械のシリンダーのストローク（または関節のストッパー）から取る。URDF に使える範囲がなければ、`[model] limits` で決める（`flip` の後の値）。範囲が違うと、実機では届かない姿勢に届いたり、デモがある段階で止まったりする（`report.json` の `phase_timeouts`）。

---

## 8. 道具の接触を設定する

```toml
[tool]
link = "bucket_link"
mode = "drive"                      # the payload rides with the bucket
edge_xz = [-0.25, -0.62]            # cutting edge (bucket link frame, m)
lip_xz = [-0.10, 0.02]              # top edge of the opening
mouth_lip_xz = [-0.10, 0.0]         # MPM plates: opening from the edge to here
width_margin = 0.02                 # side plate thickness
work_links = ["bucket_link", "arm_link", "boom_link"]
```

COARIA は道具のリンクのメッシュから 3 つのものを作る。

| 層 | 作り方 | 使う場所 |
|---|---|---|
| T0 の外形（包絡） | メッシュの側面の凸包、`edge_xz`、`lip_xz`、幅 | 高さ場の切削、積荷の台帳（m³）、反力 |
| 内側の外形 | 側板の間のメッシュの断面 | バケットの中の積荷の表示 |
| 衝突の板 | 内側の外形と開口（`mouth_lip_xz`、`teeth`） | 剛体粒プール（`--grains`）と MPM の粒子（`--granular mpm`） |

値の取り方: 道具のメッシュをそのリンク座標系（関節が原点、ゼロ姿勢で x 前、z 上）で開き、y = 0 の側面で刃先と開口の上端を読む。`width_margin` は側板の厚さ。

確かめ方: `check.png` の右の図は、y = 0 で切ったメッシュに、すべての層を重ねて描く。

![サンプルの油圧ショベルの check.png](../images/extending/sample_excavator_check.png)

- 青の T0 の外形が外側の面に沿い、2 つの印を通る。
- 破線の内側の外形が板の内側にある。
- オレンジの板が、開口のほかはバケットを閉じている。
- `edge_xz` や `lip_xz` が外形から 0.02 m より離れていると、作る段階でエラーになる。エラーに外形の角の点が出るので、その上の点を選ぶ。

次に積荷を自分のデータと比べる。外形のすり切りの体積は、自分のバケットのすり切りの定格容量に合うはず。`report.json` の `max_payload_m3`（または確認の実行の `max payload`）は、デモで入った山盛りの量。定格容量よりずっと多いときは、側板の厚いバケットで `width_margin` が 0 のまま、または `lip_xz` が本当の開口より上にあることが多い。

排土板（`kind = "dozer"`）は `mode = "push"` で、刃先と排土板の上端を使う。図には粒子の代わりの板が使う排土板の面が出る。刃先の印が排土板の面のいちばん下にあることを確かめる。デモで排土板が土を切らないときは、たいてい開始姿勢で刃先が地面より上にある。`[demo.init_joints] lift` と `lift` の符号（§7）を見る。

粒子（GPU）: `--granular mpm` は種類の粒子の場面を `[demo] scale` で拡大縮小して使う。

```bash
$PY scripts/run_site.py --machine sample_excavator --device gpu --granular mpm --cameras ego,side
```

---

## 9. 動かして動力学の値を決める

```bash
export COARIA_MACHINE_PATH=$PWD/examples/machine_package     # または --machine-file <package>
$PY scripts/run_site.py --machine sample_excavator --motion kinematic       # 運動学的な型、CPU
$PY scripts/run_site.py --machine sample_excavator --motion dynamic         # Genesis の履帯、CPU
$PY scripts/run_site.py --machine sample_excavator --device gpu --cameras side,ego,chase
```

出力: `outputs/site/sample_excavator/`（report.json、log.csv、plot_site.png、`--cameras` を付けると動画）。見ること: 1 回あたりの体積（サンプルでは約 0.12 m³）。動力学的な型では、`phase_timeouts` が空で、ロールが小さい（サンプルでは 0.1 度より小さい）。report.json の `rtf` は、機械とカメラの数で変わる。

`--motion dynamic` には `[dynamic]` が要る。ローラーの大きさ、車体の箱、関節ごとのトルクの上限。

| 値 | 取り方 | 確かめ方（report.json の `dynamic_summary`） |
|---|---|---|
| `[dynamic.joint_torque]` | シリンダーの力（リリーフ圧 × 面積）× 関節まわりのモーメントアーム。アームがいちばん短い姿勢で求める。データがなければ: g × Σ（リンクの質量 × 関節から重心までの水平距離）を、バケットを満杯にして最も伸ばした姿勢で求め、1.5 倍する | `joint_saturated_ticks`: 関節が上限で止められていたティック数。多くのティックで飽和する関節は荷重を支えられない。トルクが低いか、質量が大きすぎる |
| `roller_radius`、`track_width`、`n_rollers` | 足回りの図面 | `roll_max_deg`、`pitch_max_deg`: 掘削中に数度。大きく揺れるなら、車体の箱（`body`）が小さすぎるか、質量の位置が高すぎる |
| `body` | ローラーの上の下部車体を囲む箱 | 同上 |

サンプルは組み込みの `cad_backhoe`（同じ大きさの機械）の値を使った。`phase_timeouts` も見る。動力学的な型ではタイムアウトし、運動学的な型ではしない段階があれば、原因は形ではなく動力学の値（トルク、けん引力）にある。

---

## 10. ホイールローダー

サンプル [sample_wheel_loader](../../examples/machine_package/sample_wheel_loader) は約 9 t のローダー。後部車体、屈折の関節、ブームの付いた前部車体、バケット、車輪 4 つ。

### 10.1 URDF と座標系

- ルートリンク: 後部車体。原点は後車軸の中心（車軸の高さ、x 前）。`spawn_height` は開始時のルートの高さ。
- 関節: 屈折（縦の軸）、ブーム、バケット、車輪 4 つの `continuous` の関節。
- 車輪: 各車輪のリンクは座標系の z を車軸にする。`[model.wheels]` に `[半径, 幅]` を書く。COARIA は衝突用の円柱を付ける。

### 10.2 マニフェスト

```toml
kind = "wheel_loader"

[model.wheels]                      # wheel link -> [radius, width]
wheel_rl = [0.6, 0.45]
# ... the other three

[joints]
steer = "articulation_joint"        # + turns the front frame left
boom = "boom_joint"                 # + raises the boom
bucket = "bucket_joint"             # + curls (tilts back) the bucket
wheels = ["wheel_rl_joint", "wheel_rr_joint", "wheel_fl_joint", "wheel_fr_joint"]  # rear L, rear R, front L, front R

[travel]
max_speed = 3.0                     # m/s
wheel_radius = 0.6                  # m (the [model.wheels] radius)
spawn_height = 0.62                 # m: axle height + 0.02 m drop

[tool]
link = "bucket_link"
mode = "attitude"                   # the payload is what the bucket holds in its attitude
edge_xz = [0.95, -0.20]
lip_xz = [0.60, 0.70]
width_margin = 0.025
```

| 値 | 取り方 | 確かめ方 |
|---|---|---|
| `wheel_radius` | 荷重のかかったタイヤの半径（仕様書の静荷重半径） | `[model.wheels]` と同じ。違えば確認ツールが受け付けない |
| `spawn_height` | 地面から車軸までの高さ（= 荷重時の半径）+ 0〜0.05 m | §10.3: 車輪の下端が地面から 0〜+0.05 m |
| `[joint_speed]` | ブームの上げ時間、バケットのダンプ・巻き込みの時間、屈折の左右いっぱいの時間 | 確認の出力の `rate <=` |
| `[tool]` | §8 と同じ。バケットのリンク座標系（原点はバケットのピン）で書く | `check.png` の道具の断面 |

### 10.3 確認の出力

```bash
$PY -m coaria.machines.check examples/machine_package/sample_wheel_loader
```

```
[3] wheel loader
  tool bucket_link: mode attitude, width 2.150 m, envelope 8 points, inner outline yes, MPM plate outline no (envelope / shell)
  spawn height 0.620 m (root link), wheel radius 0.600 m
  wheel_rl_joint         centre x +0.000 z 0.620 m, bottom +0.020 m above the ground at spawn
  ...
  wheel_fl_joint         centre x +2.600 z 0.620 m, bottom +0.020 m above the ground at spawn
  (bottom should be 0 .. +0.05 m: below 0 the machine starts in the ground, more drops it)
  cutting edge at the dig approach pose (bucket floor 0.06 rad down), kinematic, no tyre sag:
    boom -0.10 rad: edge x  4.97 m, z -0.179 m
    boom -0.05 rad: edge x  5.06 m, z -0.085 m
    boom +0.00 rad: edge x  5.14 m, z +0.013 m
    boom +0.05 rad: edge x  5.21 m, z +0.115 m
    ...
  [demo] dig_boom +0.030: edge z +0.074 m, edge_x0 5.18 m (computed)
```

![サンプルのホイールローダーの check.png](../images/extending/sample_wheel_loader_check.png)

見るところ:

- **車輪の下端**: 4 つとも 0〜+0.05 m。負なら機械が地面の中から始まる（開始時に跳ねる）。大きければ落ちる。`spawn_height` を直す。車輪ごとに違うなら、車輪の関節の原点を直す。
- **ホイールベース**: 前輪の中心の x（ここでは 2.60 m）がホイールベース。違えば、屈折の関節か前車軸の原点が違う。
- **刃先の表**: 掘削に近づく姿勢での、いくつかのブームの角度ごとの刃先の高さ。z = 0 付近でバケットの底が地面をなでる。この表にはタイヤの沈みが入っていない。本当の値は §10.4 で測る。
- **図**: ゼロ姿勢と、掘削に近づく姿勢。中央の図で刃先の印が地面の高さにある。

### 10.4 掘削のブームの角度: 前輪とバケットの荷重を測る

掘削のデモは、山に近づく間ブームを `[demo] dig_boom` に保つ。ブームが低すぎると、硬いブームのサーボがバケットを地面に押しつけ、前輪を浮かせる。機械は後輪だけで走り、バケットを引きずる。Genesis で測る。

```bash
$PY scripts/calibrate_dig_boom.py sample_wheel_loader -0.03,0,0.03,0.06 \
    --machine-file examples/machine_package/sample_wheel_loader
```

```
sample_wheel_loader: weight 90.6 kN, wheel radius 0.6 m, spawn height 0.62 m
   boom  front kN  rear kN  bucket kN  front z  edge x  edge z
 -0.030       0.0     71.9       18.7    0.608    5.10  -0.000
 +0.000      27.0     58.6        5.1    0.600    5.14  -0.000
 +0.030      37.3     53.3        0.0    0.600    5.18   0.044
 +0.060      37.5     53.1        0.0    0.600    5.23   0.106
suggested: dig_boom = 0.030  edge_x0 = 5.18  (lowest angle with bucket < 1 % and front wheels > 20 % of the weight)
```

読み方:

| 列 | 正しい値 | 違うときとその理由 |
|---|---|---|
| `weight` | URDF の全質量 × g（ここでは 9.2 t） | 自分の機械と違う: リンクの質量が違う |
| `front kN` + `rear kN` + `bucket kN` | 合計 = weight | — |
| `front kN` | バケットが空のときの自分の機械の前軸の荷重（仕様書） | 0: バケットが前を持ち上げている（ブームが低すぎる）。仕様と大きく違う: リンクの重心が違う |
| `bucket kN` | `dig_boom` で 0 | 0 より大きい: バケットが地面に乗っている |
| `edge z` | 地面から数 cm 上 | 0 より下: 刃先が地面の中 |

提案された値を `[demo] dig_boom` に書く。`edge_x0` はそこから計算する。測った値を使いたいときだけ `[demo] edge_x0` を書く。§10.3 の運動学の表では 0.03 rad で +0.074 m だった。Genesis では +0.044 m だった。荷重でタイヤが沈むため。

### 10.5 動力学の値

```toml
[dynamic]                           # optional; without it the built-in values apply
tractive_force = 80000.0            # N at all wheels together
max_terrain_force = 110000.0        # N: clamp of the terrain reaction on the bucket
[dynamic.suspension]
sag = 0.03                          # m, static compression under the machine weight
```

| 値 | 取り方 | 確かめ方 |
|---|---|---|
| `tractive_force` | 自分の機械の定格けん引力。タイヤが伝えられる力を超えない（土の上で自重の約 0.6〜0.8 倍） | 車輪が空転して山に押し込めないなら足りない。山を減速せずに登るなら多すぎる |
| `max_terrain_force` | 仕様書の掘起し力に余裕を足す | バケットが山の中で止まるのに機械が減速しない: 高すぎる。けん引力が最大でもバケットが山に入らない: 低すぎる |
| `sag` | タイヤの静的なたわみ: 無負荷の半径 − 静荷重半径 | §10.4 の `front z` が `spawn_height − 落下分 − sag` 付近。開始後に機械が弾むなら `zeta` を上げる |

`[travel] max_speed`、`[joint_speed]`、この 2 つの力は、実行で値を決めていないときに使う。コマンドラインで決めた値が優先。

### 10.6 動かす

```bash
export COARIA_MACHINE_PATH=$PWD/examples/machine_package
$PY scripts/run_dig.py --machine sample_wheel_loader --motion kinematic         # CPU
$PY scripts/run_dig.py --machine sample_wheel_loader                            # 動力学的な型（既定）、CPU
$PY scripts/run_dig.py --machine sample_wheel_loader --device gpu --cameras side,ego --seconds 25
```

出力: `outputs/dig/sample_wheel_loader_soil/`（report.json、log.csv、各段階の画像、`--cameras` を付けると動画）。`max_load_kg` は、自分のバケットの定格容量 × 材料の密度と比べる（サンプルでは約 2900 kg）。`volume_rel_error`（0 付近）と `phase_timeouts`（空）も見る。

`scripts/calibrate_bucket_kinematics.py sample_wheel_loader --machine-file ...` は、ブームの角度ごとの刃先の位置と、巻き込んだバケットの T0 の容量を出す（サンプルでは `curled 0.6 capacity 1.47` m³）。自分のバケットの山盛りの定格容量と比べる。

### 10.7 トラックへの積み込み

```bash
$PY scripts/run_truck_loading.py --machine sample_wheel_loader --truck cad_truck --motion kinematic
```

積み込みのデモは、ローダー、山、トラックを、組み込みの `cad_wl` と `cad_truck` に合わせて置く。サンプルのローダーは `cad_wl` より小さい。このデモは動いたが、`to_truck` で 2 回タイムアウトし、何も積めなかった。これはデモの配置の限界で、パッケージの誤りではない。自分の機械の積み込みの手順は、自分の制御器として書く。デモは動作の確認にとどめる。

---

## 11. ダンプトラック

サンプル [sample_dump_truck](../../examples/machine_package/sample_dump_truck) は、空車で約 4.5 t の 2 軸のトラック。荷台は後ろにヒンジがある。

### 11.1 URDF と座標系

- ルートリンク: 車台。地面の上（x は運転席へ向かう前）。
- 関節: 荷台のヒンジ（`revolute`、軸は y）と、車輪ごとに 1 つの `continuous` の関節。
- 荷台のリンクの原点はヒンジ。その visual が表示する荷台。COARIA の積荷の台帳は `[bed]` の床の箱を使う（§11.2）。

### 11.2 マニフェストと `[bed]`

```toml
kind = "dump_truck"

[joints]
vessel = "bed_joint"                # negative tips the bed up (front rises)
wheels = ["wheel_front_left_joint", "wheel_front_right_joint",   # axle by axle as bed.axles_x,
          "wheel_rear_left_joint", "wheel_rear_right_joint"]     # left then right

[bed]                               # truck frame (root link), m
link = "bed_link"
floor_x = [-1.80, 1.60]             # inner floor
floor_y = [-0.95, 0.95]
floor_z = 1.05                      # floor top (the load ledger's floor)
side_height = 0.50
wall = 0.06
guard_height = 0.90
cab_x = [2.00, 3.60]                # cab box (a collider for the loader's bucket)
cab_width = 2.00
cab_z = [0.70, 2.60]
wheel_radius = 0.45
axles_x = [2.40, -0.90]             # front axle first
track = 1.70
nominal_payload_kg = 4000.0
empty_mass = 4500.0                 # --motion dynamic
bed_torque = 300000.0               # --motion dynamic: hoist torque limit (N m)
```

| 値 | 取り方 | 確かめ方 |
|---|---|---|
| `floor_x`、`floor_y`、`floor_z` | 図面の荷台の床の内のり。ゼロ姿勢のトラックの座標系で書く | §11.3: 箱が荷台のメッシュに合う |
| `side_height`、`guard_height`、`wall` | 図面 | `床の面積 × side_height` が荷台のすり切りの体積 |
| `cab_x`、`cab_z`、`cab_width` | 運転席を囲む箱 | `check.png` の左の図（オレンジ）が運転席を覆う |
| `axles_x`、`track`、`wheel_radius` | 図面 | `check.png` の緑の円が車輪に重なる |
| `nominal_payload_kg` | 定格の積載量 | レポートで積荷と並べて出る |

`[travel] track_length` と `track_gauge` の既定値は、車軸の間隔と `track`。

### 11.3 確認の出力

```bash
$PY -m coaria.machines.check examples/machine_package/sample_dump_truck
```

```
[2] joints after COARIA's preparation (normalised frames, flip applied)
  vessel  bed_joint        revolute   axis [0.0, 1.0, 0.0]    limits [-0.900, +0.000] rad  rate <= 0.25 rad/s  + lowers the bed (negative tips it up: the front rises)

[3] dump truck
  drives (...): radius 0.45 m, track 1.7 m, limit 3.99 rad/s
  vessel joint bed_joint: limits [-0.900, +0.000] rad; at -0.900 the bed front is +2.74 m higher (OK: negative tips it up)
  hinge at x -1.950 z 0.950 m (truck frame); floor box in the bed frame x [0.150, 3.550], floor 0.100 m above the hinge
  bed mesh x [0.090, 3.610] (floor box with walls [0.090, 3.610]), y [-1.010, 1.010] (floor_y (-0.95, 0.95) + walls)
  mesh floor top under the bed centre 0.100 m (floor_z in the bed frame 0.100: OK)
```

![サンプルのダンプトラックの check.png](../images/extending/sample_dump_truck_check.png)

見るところ:

- **荷台の向き**: これは測った結果。`WRONG` なら荷台が逆に傾く。確認ツールは終了コード 1 で終わる。関節を `[model] flip` に書く。
- **ヒンジ**: トラックの座標系での `vessel` の関節の原点。図面と比べる。
- **荷台のメッシュと床の箱**: メッシュの範囲は床の箱に壁を足したものと同じ。メッシュの床の上面は `floor_z` と同じ。違えば `[bed]` と URDF が合っていない。そのとき積荷は、荷台が描かれていない場所の箱で数えられる。
- **図**: 左はゼロ姿勢で、URDF に `[bed]` の箱を重ねたもの。中は荷台を上げた姿勢。右は荷台の座標系での荷台の断面で、床の箱と注ぎ口を描く。

### 11.4 動力学の値: 空車の質量と荷台のトルク

`--motion dynamic` は、`[bed] empty_mass` からトラックの車体を作り、トルクの上限 `bed_torque` のサーボで荷台を動かす。

まずトルクを見積もる: τ = g ×（荷台の質量 × d_荷台 + 積荷の質量 × d_積荷）。d は、荷台が上がり始めるときの、ヒンジから各重心までの水平距離。`bed_torque` はその約 1.5 倍にして、測る。

```bash
$PY scripts/run_site.py --machine sample_dump_truck --motion dynamic
```

`report.json` の `dynamic_summary` を読む:

| 項目 | 正しい値 | 違うときとその理由 |
|---|---|---|
| `bed_torque_max_Nm` | `bed_torque_limit_Nm` より小さい | 同じ: 荷台を上げる力が上限に達している |
| `bed_torque_saturated_ticks` | 0 か、数ティック | ティックが多く、荷台が傾ける角度に届かない: トルクが低い（または荷台・積荷の質量が大きい） |
| `mass_kg` | 自分のトラックの空車の質量 | 違う: `empty_mass` か URDF の質量 |

サンプルでの読み方の例: `bed_torque = 100000` では 1763 ティック飽和し、荷台は傾かない。200000 では最大 194 kN m で傾く。300000（マニフェストの値）では最大 185.5 kN m、飽和 0 ティック。

### 11.5 動かす

```bash
export COARIA_MACHINE_PATH=$PWD/examples/machine_package
$PY scripts/run_site.py --machine sample_dump_truck --motion kinematic          # 運動学的な型、CPU
$PY scripts/run_site.py --machine sample_dump_truck --device gpu --cameras side,ego
$PY scripts/run_site.py --machine sample_dump_truck --device gpu --granular mpm --cameras side   # 粒子で荷台を傾ける
$PY scripts/run_truck_loading.py --machine cad_wl --truck sample_dump_truck --motion kinematic
```

サイトのデモは、ベルトコンベヤーの下でトラックに積み、走り去り、荷台を傾ける。見ること: すべての段階が終わる（`phase_timeouts` が空）。荷台の積荷（サンプルでは約 3.8 m³。コンベヤーは 4.0 m³ を落とし、残りはあおりを越えてこぼれる: `rim_overflow_m3`）。MPM の粒子では、放土の場所で積荷が荷台の後ろへ流れ出る。`cad_wl` との積み込みでは、デモの放土の位置が `cad_truck` に合わせてあるため、荷台の形が違うと横へこぼれる（サンプルでは荷台に 2.52 m³、横へ 3.48 m³）。`max_vessel_m3` は `床の面積 × side_height` に山の分を足した量と比べる。

---

## 12. 独自の機構の機械

4 つの種類のどれでもない機械（横に捨てるバケットを持つずり出しのローダー、トンネルの機械、マニピュレーターを積んだ運搬車など）は `kind = "custom"`（format 2）。駆動する関節とその役割を自分で名付け、関節ごとに指令のしかた（位置、速度、トルク）を選び、走行の型を選ぶ。COARIA はこの機械に、道具の T0 の地形の接触、運動学的な型と動力学的な型の運動モデル、カメラ、LiDAR、関節指令、確認ツールを与える。組み込みのデモの動きはない。場面は平らな地面と山で、機械を動かすのは自分の制御器の仕事。

関節は関節で直接駆動する。油圧シリンダーは描く（表示のリンク機構）が、力は持たない。関節の力の上限（effort）が、シリンダーが押せる力の代わりになる。

サンプルの [sample_mucking_loader](../../examples/machine_package/sample_mucking_loader) は、トンネルのずり出し用の約 12 t の背の低いローダー。運転席のある後部車体、屈折の関節、ブームのある前部車体、バケット、バケットの台とバケットの間の横に捨てる関節、4 つの車輪。

### 12.1 URDF: 駆動する関節と表示のリンク機構

規則は §4 と同じ。独自の機械では次の 3 点がある。

1. **ルートのリンク。** ルートは地面に置く。走行の型が `articulated` なら屈折のヒンジに置く（ヒンジの軸がルートの原点を通る）。`tracks`、`wheels`、`none` なら接地の中央の下に置く。URDF が違うなら `[model] root_origin` で動かす。
2. **駆動する関節**は指令を送る関節。`revolute` か `continuous`（`prismatic` の関節は運動学的な型でだけ使える）。ほかの動く部品は `fixed` か表示のリンク機構にする。
3. **表示のリンク機構。** 油圧シリンダーは、2 つの回転関節に付いた 2 つのリンク（筒とロッド）。それぞれの組を `[[model.linkages]]` に書く。COARIA は毎フレーム、駆動する関節からその姿勢を決める（筒をロッドのピンに向け、ロッドをその向きに滑らせる）。シリンダーのリンクは `[model] no_collision` に入れる。力は持たず、質量の効果は `<inertial>` の分だけ。動力学的な型では固定した物体になる。

独自の機械の車輪は、URDF では `fixed` の関節。運動モデルが車体を動かす（運動学的な型）か、車体の下にローラーを置く（動力学的な型、§12.5）。車輪のリンクは描かれて衝突もするが、回らない。

確かめ方: 確認の図（§12.7）は、機械をゼロの姿勢と上げた姿勢で描く。どのシリンダーも関節に付いて動く。筒とロッドは一直線にあり、ロッドの端はピンにある。

### 12.2 関節を宣言する

駆動する関節ごとに `[joints.<role>]` の表を 1 つ書く。役割の名前は自分で決める（a-z、0-9、`_`。先頭は英字）:

```toml
format = 2
name = "sample_mucking_loader"
kind = "custom"
urdf = "urdf/sample_mucking_loader.urdf"

[joints.steer]
joint = "articulation_joint"
mode = "position"                   # the command is the articulation angle (rad)
speed = 0.5                         # rad/s: how fast the target is approached
effort = 40000.0                    # N m: actuator limit (dynamic variant)
positive = "turns the front frame left"

[joints.boom]
joint = "boom_joint"
mode = "velocity"                   # the command is the boom rate (rad/s)
speed = 0.4
effort = 170000.0
positive = "raises the boom"

[joints.side_dump]
joint = "side_dump_joint"
mode = "torque"                     # the command is the joint torque (N m), clamped to effort
speed = 1.5                         # rad/s: range of the reported velocity only
effort = 20000.0
positive = "lifts the bucket's left end (pours to the right)"
```

`positive` は、その役割の符号の規則を自分の言葉で書いたもの。独自の機械には決まった符号の表（§7）がない。規則は自分で書き、確認ツールが関節の横に表示し、それを図で確かめる。符号が逆なら、ほかの種類と同じく `[model] flip` で直す。

`[joint_speed]` と `[travel]` は使わない。角速度の上限は `speed`、走行は `[locomotion]`（§12.5）。

### 12.3 駆動の方式を選ぶ

| 方式 | 指令の中身 | 使う場面 | 期限切れのとき |
|---|---|---|---|
| `velocity`（既定） | 関節の角速度（rad/s）、`speed` の範囲 | 制御器が角速度かレバーを出す（油圧の弁は角速度を開く）。ほかの種類の関節はすべてこれ | 角速度 0: 関節はその場で止まる |
| `position` | 関節の目標値（rad）、関節の範囲 | 制御器が角度を出す（かじ取りの角度、サーボ）。関節は最大 `speed` で目標に向かう | 関節はその場で止まる |
| `torque` | 関節のトルク（N m）、`effort` の範囲 | 制御器がトルクで自分のループを閉じる（インピーダンス、力の制御） | 関節はその場で止まる（`effort` の範囲で） |

注意:

- トルクの方式では、指令のほかに関節を支えるものはない。トルクの方式のブームには、毎ティック少なくとも保持トルク（§12.4）が要る。足りなければ下がる。重力の補償（フィードフォワード）はない。
- トルクの方式には動力学的な型（`--motion dynamic`）が要る。運動学的な型には力がなく、トルクの関節はその名前を示すエラーになる。
- `articulated` の走行の屈折の関節は `position` か `velocity`（走行がその角度を読む）。`torque` にはできない。
- 期限切れで「その場で止まる」のは、期限切れの指令に対するシミュレーターの処理（止まり始めたときの位置を `effort` の範囲で保つ。車輪は止まる）。

### 12.4 力の上限: 取り方と確かめ方

`effort` は、関節の駆動部が出せる最大のトルク（両方向）。動力学的な型の上限になり、トルクの方式では指令の範囲にもなる。

取り方: シリンダーで動く関節なら、リリーフ圧 × ピストンの面積（縮む向きはロッド側）× 関節まわりのモーメントアームを、アームがいちばん短い姿勢で求める。電動か油圧のモーターなら、関節での定格トルク（減速の後）。データがなければ、確認ツールが表示するバケット満杯の保持トルクの 1.5 倍から始め、推定であることをコメントに書く。

静的な確かめ方: 確認ツールのブロック `[3]` は、関節ごとに、すべての関節を 5 つの値の格子で動かしたときの最大の保持トルクを、空とバケット満杯（1800 kg/m³）で表示する。effort が満杯の保持トルクの 1.5 倍より小さい関節には `LOW` と付ける:

```
    steer      position speed 0.50  effort 40000 N m  hold empty 0 / full 0 N m  OK
    boom       velocity speed 0.40  effort 170000 N m  hold empty 38181 / full 109739 N m  OK
    bucket     velocity speed 0.80  effort 40000 N m  hold empty 4761 / full 17137 N m  OK
    side_dump  torque   speed 1.50  effort 20000 N m  hold empty 1218 / full 4030 N m  OK; your controller must send at least the holding torque ...
```

サンプルのブームは最初 150000 N m で、1.5 × 109739 より小さかった。確認ツールは `LOW` と表示し、値を 170000 に上げた。保持トルクが自分の機械に要る値から大きく離れているなら、原因は effort ではなく、URDF の質量か重心（`<inertial>`）にある。

シミュレーターでの測り方: `--run`（§12.9）の `dynamic:` の行と、`run_site.py`（§12.10）の `report.json` の `dynamic_summary`:

| 項目 | 意味 | 正しい範囲 |
|---|---|---|
| `joint_saturated_ticks` | 関節が力の上限で止められていたティック数 | 動き始めと止まるときに数ティック。多ければ、荷重に対して effort が低い |
| `torque_clamped_ticks` | トルクの方式で、指令が `effort` を超えたティック数 | 制御器が範囲を守れば 0 |
| `hold_ticks` | 期限切れの指令で関節が止まっていたティック数（`joint_mode`: 役割ごとの方式） | 制御器が送るのをやめた後だけ |

位置の方式の関節が、多くの飽和のティックとともに目標を行き過ぎるなら、effort で止められる以上の速さで動いている。加速度の制限を付ける: `[dynamic.rate_accel] <role> = <rad/s²>`。関節は、目標までの誤差に対して最大 sqrt(2 × 加速度 × 誤差) で近づく。サンプルのかじ取りは、`rate_accel` がないと 711 ティックの飽和で 0.115 rad 行き過ぎる。`rate_accel steer = 0.5` で誤差 0.0000 rad で目標に着く。

### 12.5 走行

```toml
[locomotion]
type = "articulated"                # all wheels driven together, steered by the articulation
steer = "steer"                     # role of the articulation joint
wheel_radius = 0.6
front_length = 1.6                  # m: hinge -> front axle
rear_length = 1.6                   # m: hinge -> rear axle
gauge = 1.9                         # m between the left and right wheel centre lines
max_speed = 2.5                     # m/s
max_yaw_rate = 0.4                  # rad/s
```

| `type` | 走行の入力 | 運動学的な型 | 動力学的な型 |
|---|---|---|---|
| `tracks` | `track_left`、`track_right`（ローラーの rad/s） | スキッドステア | 油圧ショベルのローラーの履帯 |
| `wheels` | `drive_left`、`drive_right`（車輪の rad/s） | スキッドステア | 車軸の下に片側 2 つのローラー |
| `articulated` | `drive`（すべての車輪、rad/s） | 屈折角 γ からヨーレート v sin(γ) / (L_f cos(γ) + L_r) | 車軸の下に片側 2 つのローラー。ヨーはヨーレートのフィードバックで同じ式に従う |
| `none` | なし | 止まったまま | 車体の箱で立つ |

取り方: 図面（車輪の半径、ヒンジから車軸までの長さ、輪距）、仕様書（作業で使う段の速度）。動力学的な型のローラーは車輪の半径で、車軸の下に置く。タイヤの代わり（タイヤのばねはなく、車輪ごとのかじ取りもない）。`front_length` と `rear_length` は等しくする（違う値はエラー）。

確かめ方: 確認ツールは走行の型と、自分の数値を入れたヨーレートの式を表示する。`--run`（§12.9）では、機械が 2 秒走り、決まった屈折角で曲がる。距離を速度 × 時間と、ヨーレートを運動学の行と比べる。

### 12.6 道具

`[tool]` は §8 と同じ。独自の機械では次の 2 点がある。

- `mode` は `drive`、`attitude`、`push`（独自の機械の排土板）のどれでもよい。
- `side_pour = true`（バケットだけ）で、バケットが横に傾くと荷が側板を越えてこぼれる（横に捨てるバケット）。すり切りの容量のこぼれる高さを (幅 / 2) × sin(ロール) だけ下げ、山盛りの分はロール 0 から 0.1 rad までで直線的になくし、こぼれた分は低い側の側板に沿って落ちる。付けなければロールは小さいとみなす（組み込みのバケットと同じ）。

確かめ方: 確認ツールは、ゼロの姿勢と、各関節を範囲の端に置いたときの空き容量を表示する:

```
  tool bucket_link: struck capacity 1.716 m3, edge at x 3.80 z +0.25 m at the zero pose, side_pour yes
    free capacity (T0) at the zero pose 0.451 m3; each joint at its limits (others 0):
      steer      -0.70: 0.451, +0.70: 0.451 m3
      boom       -0.30: 0.000, +1.00: 2.089 m3
      bucket     -1.20: 0.000, +0.90: 2.050 m3
      side_dump  -0.05: 0.226, +0.80: 0.000 m3
```

横に捨てる関節を捨てる側の端に置くと 0（バケットは空）になる。巻き込んだバケットは、定格の山盛りの容量くらいを持つ。横に捨てる端でまだ荷が残るなら、ロールが小さすぎるか、`side_pour` がない。

### 12.7 確認の出力

```bash
$PY -m coaria.machines.check examples/machine_package/sample_mucking_loader
```

ブロック `[2]` は、関節ごとに方式と自分の `positive` の規則を並べる。ブロック `[3]` は、走行、質量、力の上限の表（§12.4）、道具の容量（§12.6）。図:

![サンプルのずり出しローダーの check.png](../images/extending/sample_mucking_loader_check.png)

| 枠 | 比べるもの |
|---|---|
| 側面、ゼロの姿勢 | 車輪が地面にある、ヒンジが x = 0、全長と高さを図面と比べる |
| 側面、上げた姿勢 | 横の軸まわりに回る関節を、範囲の上端の半分に置く。自分の `positive` の規則と比べる（ブームが上がる、バケットを巻き込む）。逆に動いた部品は符号が逆 |
| 正面、上げて傾けた姿勢 | 前後の軸まわりに回る関節を、範囲の上端の 80 % に置く（サンプルでは横に捨てる関節: バケットの左端が上がる） |
| 道具の断面 | T0 の輪郭が刃先と上縁の印を通る（§8） |

### 12.8 変換

独自の機械の関節指令は `<name>_joints/0.2`。駆動する関節ごとに 1 つの入力をその方式の単位で（位置 rad か m、速度 rad/s か m/s、トルク N m か N）並べ、その後に §12.5 の走行の入力が続く。フォールバックは、角速度とトルクが 0、位置が 0 にいちばん近い値。

サンプルの [control/converter.py](../../examples/machine_package/sample_mucking_loader/control/converter.py) が受け取るもの:

| チャンネル | 単位 | 意味 |
|---|---|---|
| `travel_speed` | m/s | すべての車輪: `drive` = 速度 / 車輪の半径 |
| `articulation` | rad | 屈折角の目標（位置の関節） |
| `boom_lever`、`bucket_lever` | percent | 角速度: 100 % = その関節の speed |
| `side_dump_lever` | percent | トルク: 100 % = 横に捨てる関節の effort（N m） |

§14 との違い: 変換は各関節の方式を `info.joint_modes`（`info.mode_of(<joint>)`）から読み、フォールバックは関節指令のスキーマのフォールバックの値に変換する（サンプルではすべて 0）。確認ツールは変換を読み込み、ブロック `[5]` でフォールバックを確かめる。

### 12.9 `--run` で確かめる

```bash
$PY -m coaria.machines.check examples/machine_package/sample_mucking_loader --run 40
```

独自の機械の `--run` は、関節指令を 20 Hz、期限 0.2 秒で送る関節の手順（トルクの方式の関節があれば動力学的な型、なければ運動学的な型。`--motion` で選べる）。サンプルの出力:

```
[6] joint-level step procedure, dynamic, up to 40 s (CPU)
  no command, 1.0 s: largest joint drift 0.0000 rad (held)
  steer      position target +0.350 rad from -0.000 (speed 0.5 rad/s, 2.2 s): reached +0.350, error +0.0000 rad
  boom       velocity +0.200 rad/s for 1.0 s: moved +0.2015 rad (expected +0.200 less the start-up)
  bucket     velocity -0.400 rad/s for 1.0 s: moved -0.4030 rad (expected -0.400 less the start-up)
  side_dump  torque +2000 N m for 0.5 s: moved +0.4915 rad; expired, held: after 1.0 s at +0.7408 rad, then -0.0000 rad in the next 0.5 s
  drive ('drive',) -1.25 rad/s (reverse) for 2.0 s: travelled 1.47 m (no slip: 1.50 m less the ramp), yaw -0.01 deg
  articulated turn at steer +0.300 rad: yaw rate -0.056 rad/s (kinematics -0.071)
  dynamic: torque max {'steer': 40000.0, 'boom': 91935.7, ...} N m, saturated ticks {'steer': 1, 'boom': 0, 'bucket': 0, 'side_dump': 4}, ...
  simulated 18.9 s, wall 11.9 s
```

1 行ずつの読み方:

| 行 | 正しい結果 | ずれたときのよくある原因 |
|---|---|---|
| 指令なし | ずれがほぼ 0: どの関節も止まっている | 止まらないトルクの関節。保持トルクより小さい effort |
| 位置 | 時間内に誤差がほぼ 0 | 行き過ぎ: `rate_accel` を付ける（§12.4）。届かない: effort が低い、目標が範囲の外 |
| 速度 | 動いた量が角速度 × 時間に近い | 少ない: effort が低い（飽和のティック）、関節の範囲に当たった |
| トルク | 正の向きに動き、期限切れの後に止まる（最後の数がほぼ 0） | 逆に動く: 符号（`flip`）。止まらない: effort が保持トルクより小さい |
| 走行 | 距離が滑りなしの値に近い | ずっと少ない: ローラーが滑る（`drawbar`、`roller_mass`）、道具が地面を引きずる |
| 屈折の旋回 | ヨーレートが運動学と同じ符号で同じくらいの大きさ | 符号が逆: 屈折の符号。ずっと小さい: 旋回でローラーが滑る（`drawbar`）、道具が山を押している |

サンプルの旋回は、山から離れる後ろ向きに走る。前に走るとバケットが山を押し、ヨーレートが下がる。動力学的な型のヨーレートが運動学より小さいのは、代わりのローラーが旋回で少し滑るため。

### 12.10 動かす

```bash
export COARIA_MACHINE_PATH=$PWD/examples/machine_package
$PY scripts/run_site.py --machine sample_mucking_loader --motion kinematic --seconds 5    # 運動学的な型、CPU
$PY scripts/run_site.py --machine sample_mucking_loader --motion dynamic --device gpu --cameras side,ego --seconds 8
```

場面は `[demo]` で決まる。`terrain_size` の平らな地面と `piles`（[x, y, 半径, 高さ]、m）、止まったままの機械（組み込みのデモの動きはない）。動力学的な型では、ロールとピッチが小さい（サンプルでは 0.1 度より小さい）ことを見る。

自分の制御器で動かすには、パッケージの変換でブリッジを起動する（§14、§15）。トルクの関節がある機械には、ブリッジの `--motion dynamic`（動力学的な型）が要る（運動学的な型はエラーになる）:

```bash
COARIA_MACHINE_DIR=examples/machine_package scripts/ros2_simple_teleop.sh up sample_mucking_loader --motion dynamic
COARIA_MACHINE_DIR=examples/machine_package scripts/ros2_simple_teleop.sh pub -r 10 --times 60 \
  /sample_mucking_loader/joint_cmd sensor_msgs/msg/JointState \
  "{name: [travel_speed, articulation, side_dump_lever], velocity: [-1.0, 0.3, 10.0]}"
COARIA_MACHINE_DIR=examples/machine_package scripts/ros2_simple_teleop.sh shell   # ros2 topic echo /sample_mucking_loader/joint_states
scripts/ros2_simple_teleop.sh down
```

JointState の名前は変換のチャンネル（§12.8）。メッセージにないチャンネルは中立の値になる。位置の関節は中立の目標に戻り、トルクの関節は 0 N m になる（自分の重さで下がる）。上のコマンドの間、`joint_states` の屈折角は 0.300 rad 付近、横に捨てる関節は範囲の端 0.80 rad 付近になる（2000 N m は、空のバケットを保つのに要る 1218 N m よりずっと大きい）。

---

## 13. センサー

カメラと LiDAR は、機械の座標系に固定した取付位置で書く。

```toml
[cameras.ego]                       # --cameras ego
parent = "swing_link"
xyz = [0.75, 0.30, 1.35]
rpy_deg = [0.0, 22.0, 0.0]          # positive pitch looks down
vfov_deg = 72.0

[lidars.roof]                       # bridge --lidars roof
parent = "swing_link"
xyz = [0.30, 0.30, 1.43]
```

値の取り方: 自分の機械での取付位置（図面、またはリンクの原点から巻尺で測る）、カメラの縦の画角はデータシートから。確かめ方: `site_ego.mp4`（または `dig_ego.mp4`）の最初のフレームを見る。実際のカメラの写真と同じ見え方になるはず。機械自身の部品が画面を埋めるなら、取付位置が車体の中にあるか、下を向きすぎている。

GNSS、IMU、エンコーダー、履帯の速度はセンサー構成で書く。[control/sample_excavator_basic.yaml](../../examples/machine_package/sample_excavator/control/sample_excavator_basic.yaml) をコピーし、`suite.id` をファイル名に、`suite.machine` をパッケージの名前にして、取付位置を直す（リンクと関節は自分の URDF のもの）。`[control] suites` に書く。ブリッジは `--sensor-suite <id>/<version>` で出す（センサー構成のトピックには `coaria:ros2-mio` のイメージが要る。[../machine_io.ja.md](../machine_io.ja.md) §4.8）。

---

## 14. 制御の入出力: 自分の指令信号

ブリッジは 1 ティックに 1 つの関節指令を受け取る（`<name>_joints/0.1`、[machine_package_format.ja.md](machine_package_format.ja.md) §5。独自の機械は `<name>_joints/0.2`、§12.8）。自分の制御器はたぶん別の信号を使う（レバー、走行速度と旋回の角速度など）。その間に**関節指令の変換**を置く。サンプルの油圧ショベルの [control/sample_converter.py](../../examples/machine_package/sample_excavator/control/sample_converter.py) が受け取るもの:

| チャンネル | 単位 | 意味 |
|---|---|---|
| `vehicle_speed` | m/s | 走行速度。前が正 |
| `yaw_rate` | rad/s | 旋回の角速度。左が正 |
| `swing_lever`、`boom_lever`、`arm_lever`、`bucket_lever` | -1..1 | レバー。角速度 = レバー × 関節の上限。不感帯 0.05 |

ホイールローダーとダンプトラックのサンプルは、組み込みの駆動のサンプルを包む。チャンネルは `vehicle_speed`、`articulation_rate`、`boom_rate`、`bucket_rate`（ホイールローダー）と、`vehicle_speed`、`yaw_rate`、`bed_joint_rate`（ダンプトラック）。

変換は、オブジェクトを返すファクトリー `make_converter(info)`。オブジェクトは `schema`（自分の信号: チャンネル、単位、範囲）、`joint_schema`（`info.joint_schema`）、`convert(values) -> 関節の値` を持つ。規則: フォールバック（すべてのチャンネルがフォールバックの値）は、関節指令のスキーマのフォールバックの値に変換する（4 つの種類ではすべて 0。§12.8）。関節の範囲の外の出力は拒否されるので、自分で制限する。`schema.outputs` = `joint_schema.outputs`（エンコーダーのフィードバックはそのまま渡す）。確認ツールは変換を読み込み、フォールバックを確かめる（`[5] control I/O`）。詳細とほかの拡張点: [control_io.ja.md](control_io.ja.md)。

マニフェストに書く。

```toml
[control]
converter = "control/sample_converter.py:make_converter"
suites = ["control/sample_excavator_basic.yaml"]
```

ブリッジは `--joint-converter package` で起動する。インストールした Python のモジュールの変換も使える: `--joint-converter mypkg.module:make_converter`。

---

## 15. ROS 2

Docker（イメージ `coaria:ros2-genesis`、ネットワークなし、SIM のドメイン 42）で、標準メッセージの遠隔操作のサンプル（[../ros2.ja.md](../ros2.ja.md) §19）を使う。

```bash
COARIA_MACHINE_DIR=examples/machine_package scripts/ros2_simple_teleop.sh up sample_excavator
COARIA_MACHINE_DIR=examples/machine_package scripts/ros2_simple_teleop.sh pub -r 10 --times 30 \
  /sample_excavator/joint_cmd sensor_msgs/msg/JointState "{name: [swing_lever, arm_lever], velocity: [0.5, 1.0]}"
COARIA_MACHINE_DIR=examples/machine_package scripts/ros2_simple_teleop.sh pub -r 10 --times 30 \
  /sample_excavator/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.8}, angular: {z: 0.2}}"
COARIA_MACHINE_DIR=examples/machine_package scripts/ros2_simple_teleop.sh shell   # ros2 topic echo /sample_excavator/joint_states
scripts/ros2_simple_teleop.sh down
```

ほかのサンプルも同じ:

```bash
COARIA_MACHINE_DIR=examples/machine_package scripts/ros2_simple_teleop.sh up sample_dump_truck
COARIA_MACHINE_DIR=examples/machine_package scripts/ros2_simple_teleop.sh pub -r 10 --times 40 \
  /sample_dump_truck/joint_cmd sensor_msgs/msg/JointState "{name: [bed_joint_rate], velocity: [-0.25]}"

COARIA_MACHINE_DIR=examples/machine_package scripts/ros2_simple_teleop.sh up sample_wheel_loader
COARIA_MACHINE_DIR=examples/machine_package scripts/ros2_simple_teleop.sh pub -r 10 --times 30 \
  /sample_wheel_loader/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 1.0}, angular: {z: 0.3}}"
COARIA_MACHINE_DIR=examples/machine_package scripts/ros2_simple_teleop.sh pub -r 10 --times 30 \
  /sample_wheel_loader/joint_cmd sensor_msgs/msg/JointState "{name: [boom_rate, bucket_rate], velocity: [0.3, 0.5]}"
```

`COARIA_MACHINE_DIR` は `/machines` に読み取り専用でマウントし、コンテナー内で `COARIA_MACHINE_PATH=/machines` にする（`docker/compose.machine-packages.*.yaml`）。トピックの名前空間はパッケージの名前。中継はパッケージの変換を使い、JointState の名前はその変換のチャンネル名。ホイールローダーでは `angular.z` が屈折の角速度。見ること（サンプル）: 油圧ショベルはレバー 0.5（0.35 rad/s）で 3 秒に約 1.2 rad 旋回し、アームは範囲の端に達する。トラックの荷台は範囲の端 -0.90 rad に達する。ホイールローダーの `joint_states` は、屈折 0.70 rad（範囲の端）、ブーム約 1.0 rad、バケット 0.90 rad（範囲の端）になる。`scripts/ros2_docker.sh` も、Genesis のコマンドで同じように `COARIA_MACHINE_DIR` を受け付ける。

ブリッジを直接起動する場合（COARIA と Genesis の入った任意の ROS 2 環境）:

```bash
python3 -m coaria.adapters.ros2.bridge --backend genesis --model sample_excavator --machine sample_excavator \
  --joint-converter package --machine-file examples/machine_package/sample_excavator
```

ホイールローダーのパッケージも `--model` に渡す。ダンプトラックのパッケージは、ブリッジの `--truck` にも渡せる。

---

## 16. テストとできないこと

変更の後に実行するテスト:

```bash
$PY -m coaria.machines.check <your package> --run 30
$PY -m pytest -q tests/test_machine_package.py tests/test_machine_package_wl_truck.py tests/test_machine_package_custom.py   # 書式、登録、サンプル
scripts/ros2_simple_teleop.sh test tests/test_ros2_machine_package.py                  # ブリッジ（Docker）
```

自分のパッケージには、これらのテストの形をまねる。`monkeypatch` で `COARIA_MACHINE_PATH` を決め、機械を作り、このチュートリアルで測った数値（車輪の下端、前軸の荷重、荷台のトルクの最大値、積荷）を確かめる。デモを数秒動かし、体積の台帳も確かめる。こうすると、測った数値を変えてしまうパッケージの変更でテストが失敗する。

できないこと:

- 独自の機械（§12）には、組み込みのデモの動き、粒のプール、MPM の粒子がない（T0 だけ）。`[tool]` が要る。屈折は前後の長さが等しいものだけ。`prismatic` の駆動する関節は運動学的な型でだけ使える。
- 積み込みのデモの配置は、組み込みの `cad_wl` と `cad_truck` に合わせてある（§10.7、§11.5）。
- 複数台のデモ（`run_fleet.py`）とデモ一覧はパッケージを受け付けない。`run_scene.py` と複数台用の ROS 2 ブリッジは受け付ける。
- サンプルの値はすべて切りのよいデモの値で、実在の機械のデータではない。
