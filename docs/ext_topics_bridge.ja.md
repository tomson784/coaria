# 外部トピックブリッジ（SIM 専用）

[English](ext_topics_bridge.md) | 日本語

ROS 2 Jazzy（Docker、`coaria:ros2-ext-topics`）。このブリッジは、ショベルをサイトシミュレータの運動学的な型で、ホイールローダーを Genesis で動かします。SIM ブリッジの cad_backhoe・cad_dozer・cad_truck の関節の指令（[ros2.ja.md](ros2.ja.md) §16.6）は使いません。

このブリッジは任意の拡張です。COARIA の主な経路は [ros2.ja.md](ros2.ja.md) の SIM ブリッジと [machine_io.ja.md](machine_io.ja.md) の機械の入出力で、このブリッジ（と `com3_msgs`）を使いません。

> SIM 用の ROS domain でしか起動しません。
> トピック名、符号、零点、単位は**暫定**です。外部スタックの側と合意していません。
> トピック名は外部スタックのコードが使う形に合わせたもので、共通の規格ではありません。

## 目次

<!-- toc:start -->
- [1. 概要](#1-概要)
  - [1.1 外部スタックのトピックの形](#11-外部スタックのトピックの形)
- [2. トピック](#2-トピック)
  - [2.1 入力（QoS: RELIABLE、VOLATILE、KEEP_LAST 10）](#21-入力qos-reliablevolatilekeep_last-10)
  - [2.2 指令の有効期限](#22-指令の有効期限)
  - [2.3 出力](#23-出力)
- [3. 関節の対応表（暫定）](#3-関節の対応表暫定)
- [4. 走行](#4-走行)
- [5. オドメトリと GNSS の分け方](#5-オドメトリと-gnss-の分け方)
- [6. 実行のしかた](#6-実行のしかた)
- [7. ライセンス](#7-ライセンス)
- [8. 未対応・未確認](#8-未対応未確認)
- [9. コンテナの分離と短い計測](#9-コンテナの分離と短い計測)
- [10. サンプル（外部スタックのトピックだけを使う）](#10-サンプル外部スタックのトピックだけを使う)
- [11. ブリッジとサンプルをつないだ結果（E2E）](#11-ブリッジとサンプルをつないだ結果e2e)
<!-- toc:end -->

---

## 1. 概要

- 外部の ROS 2 スタック（以下「外部スタック」）のサンプルや自律化のコードが使う ROS 2 トピックで、COARIA のシミュレータを動かします。
- 実装は `src/coaria/adapters/ros2/ext_topics/` です。
  - `mapping.py`: 変換、指令の有効期限、オドメトリ。ROS なし。
  - `machines.py`: シミュレータのアダプタ。ROS なし。
  - `bridge.py`: rclpy のノード。
- 載せる機械は2つです。
  - 油圧ショベル（外部スタックの主な対象）: COARIA のサイトシミュレータの運動学的な型。モデルは `assets/models` の `cad_backhoe`。
  - ホイールローダー（COARIA の拡張。外部スタックには定義がありません）: Genesis の `cad_wl`（`assets/models` の公開の CAD）、machine モード。
- 不整地運搬車（クローラダンプ、`rot_dump_cmd`）はありません（§8）。
- 外部スタックのトピックだけを使うサンプル（経路追従、作業機の手順、走行してから掘る）は §10 にあります。ブリッジとサンプルをつないだ結果は §11 にあります。

### 1.1 外部スタックのトピックの形

- 対象は、建設機械の自律化のための外部の ROS 2 スタックです（Humble）。機械ごとに同じ形のトピックを使います。
- 形の要点（外部スタックのコードが実際に使うもの。コミットを固定した公開の文書とコードから）:
  - 指令: 作業機の関節は `front_cmd`（関節名と、位置・速度の配列）。走行は `cmd_vel`（Twist）か `track_cmd`。非常停止の扱いは `emg_stop_cmd`（Bool）。
  - 状態: `joint_states`、`odom_pose`（推測航法）、`global_pose`（GNSS などによる位置）。
  - 指令に stamp はありません。周期、QoS、有効期限も決まっていません。
- ここでの実装は、外部スタックのコードが使う形に合わせたものです。トピック名そのものを共通の規格とみなす根拠はなく、規格に合うとは言えません。

## 2. トピック

名前空間 `/<m>` の既定は、ショベル `backhoe`、ホイールローダー `wheel_loader` です（`--name` で変えられます）。

トピックのつながりを図にしました。上から下へ指令、緑の矢印が状態の流れです。

![外部スタックのトピックとブリッジのつながり（模式図）](images/ext_topics/topics.png)

*模式図。左の矢印が指令、緑の矢印が状態です。[ ] は QoS と周期です。測った値ではありません。`env -u PYTHONPATH PYTHONPATH=src python scripts/docs_figures/ext_topics.py fig_topics` で作成（graphviz）。*

### 2.1 入力（QoS: RELIABLE、VOLATILE、KEEP_LAST 10）

| トピック | 型 | 機械 | 内容 |
|---|---|---|---|
| `/<m>/front_cmd` | `com3_msgs/msg/JointCmd` | 両方 | 関節を**名前で**探します（順番は見ません）。ショベル: `swing_joint`、`boom_joint`、`arm_joint`、`bucket_joint`。ホイールローダー: `lift_joint`、`tilt_joint`。一部の関節だけでもかまいません。知らない名前は無視して数えます。 |
| `/<m>/cmd_vel` | `geometry_msgs/msg/Twist` | 両方 | `linear.x`（m/s、前進が正）と `angular.z`（rad/s、左回りが正）。ほかは無視します。 |
| `/<m>/track_cmd` | `com3_msgs/msg/JointCmd` | ショベル | `left_track`、`right_track` の `velocity`。**履帯の速さ m/s** とします（スプロケットの rad/s ではありません）。`cmd_vel` と同じ枠で、新しいほうが効きます。 |
| `/<m>/emg_stop_cmd`（別名 `/<m>/emg_stop`） | `std_msgs/msg/Bool` | 両方 | true で止めて保持します。true の間に届いた指令は捨てます。false で解除します。解除のあとは新しい指令が要ります。 |

`com3_msgs/msg/JointCmd` の中身（要約）: 関節名の配列、制御の種類（位置・速度・力の番号）、関節ごとの位置・速度・力の配列。stamp はありません。

前方の関節の指令の種類:

- 既定は位置（`position` の配列、rad、絶対値）です。`--front-control-mode velocity` で速度（`velocity` の配列、rad/s）になります。
- `control_type` の扱い（外部スタックのシミュレータは見ていません。外部スタックの油圧ショベルの制御ノードと teleop は設定しません）:
  - 既定: 0 は「設定なし」とみなし、ブリッジのモードで使います。0 以外でブリッジのモードと違うもの（例: 位置のブリッジに速度のサンプルが 1 を送る）は拒否し、`control_type_mismatch` に数えます。違う配列を使うと、サンプルが入れた 0 へ関節を動かしてしまうためです。0 で速度のブリッジに届いたものも、受け付けたうえで同じ数に入れます。
  - `--use-control-type`: メッセージの値でモードを選びます（0 位置、1 速度。2 の力は拒否）。
  - `--ignore-control-type`: まったく見ません（外部スタックのシミュレータと同じ）。
- 位置の指令は P 制御（既定 `--kp 2.0` 1/s）で関節の速さの指令にします。速さの上限で切ります。
- 旋回の目標は 2π ごとに同じとみなし、今の角度にいちばん近い角度にしてから使います。`cad_backhoe` の旋回の関節は ±π で止まります（連続回転しません）。近い向きに回ると ±π を越えるときは、±π で止まります（遠回りはしません）。

### 2.2 指令の有効期限

- 外部スタックの指令には stamp がありません。ブリッジが受けたときに、シミュレーションの時刻、ブリッジの通し番号、有効期限を付けます。
- 有効期限は既定 0.3 秒（シミュレーションの時刻、`--command-ttl`）。関節ごとに数えます。
- 期限が切れると、走行は 0 にし、関節はその場で止めます。状態は `ext_topics_bridge_status` に出します。
- **位置の指令も、流し続ける必要があります**（例: 10 Hz）。1回だけ送ると、0.3 秒後にその場で止まります。外部スタックのサンプルは 10 Hz で送っています。

有効期限の動きを、ショベルのアダプタ（運動学的な型、ROS なし）で確かめた図です。

![指令の有効期限: ブームを流してやめる、アームに1回だけ送る、emg_stop](images/ext_topics/command_ttl.png)

*上: ブームの指令を 10 Hz で流してやめると、最後の指令から 0.3 秒で止まり、目標の手前で保持します。赤い帯（emg_stop）の間の指令（×）は捨てられます。下: アームに1回だけ送ると、0.3 秒動いて目標の手前で止まります。`CommandBook` と `ExcavatorAdapter`（cad_backhoe）を 100 Hz で回した1回の実行。`env -u PYTHONPATH PYTHONPATH=src python scripts/docs_figures/ext_topics.py fig_ttl` で作成。*

### 2.3 出力

| トピック | 型 | QoS | 内容 |
|---|---|---|---|
| `/<m>/joint_states` | `sensor_msgs/msg/JointState` | RELIABLE、KEEP_LAST 10、50 Hz（`--state-hz`） | 角度 rad、角速度 rad/s（外部スタックの向き）。effort は空。stamp はシミュレーションの時刻。 |
| `/<m>/odom_pose` | `nav_msgs/msg/Odometry` | 同上 | 推測航法（機械が自分で測れる量から）。frame `<m>/odom_pose`、child `<m>/base_link`。起動時の位置が原点。twist も入れます（基準は機械）。z は 0。 |
| `/<m>/global_pose` | `nav_msgs/msg/Odometry` | 同上 | **GNSS の代わり**: シミュレータの真の姿勢（`--gnss-noise` で位置に雑音）。frame `world`、child `<m>/base_link`。twist も入れます。 |
| `/clock` | `rosgraph_msgs/msg/Clock` | RELIABLE、KEEP_LAST 1、毎刻み（100 Hz） | シミュレーションの時刻。クライアントは `use_sim_time:=true`。 |
| `/<m>/ext_topics_bridge_status` | `diagnostic_msgs/msg/DiagnosticStatus` | RELIABLE、TRANSIENT_LOCAL、KEEP_LAST 1、1 Hz（単調増加の時計 steady のタイマー）と変化のとき | COARIA の拡張。OK、WARN（emg_stop、新しい期限切れ）、ERROR。期限切れの WARN は切れたときに1回だけ出し、そのあとは OK「idle: holding」です。`hardware_id` は `sim:<機械>` です（サンプルはこれを見るまで指令を送りません、§10）。値: `front_state`、`drive_state`（none / active / expired）、`emg_stop`、受信・拒否・期限切れの数、`control_type_mismatch`、`window_rtf`、`step_ms_mean` など。 |

`joint_states` の名前:

- ショベル: `swing_joint`、`boom_joint`、`arm_joint`、`bucket_joint`、`right_track`、`left_track`（外部スタックの順）。履帯の position は進んだ距離（m）、velocity は m/s です。
- ホイールローダー: `lift_joint`、`tilt_joint`、`articulation_joint`、`rear_left_wheel_joint`、`rear_right_wheel_joint`、`front_left_wheel_joint`、`front_right_wheel_joint`（車輪は rad、rad/s。Mock には車輪がありません）。cad_wl の車輪の関節（`wheel_rear_left_joint` など）も同じ名前で出します（`mapping.WHEEL_JOINTS`）。

外部スタックのシミュレータとの違い:

- `odom_pose` の twist を入れています（外部スタックのシミュレータは入れていません）。
- `global_pose` の child は `<m>/base_link` です（外部スタックのシミュレータは `<m>_tf/base_link`）。
- `global_pose` の型は、外部スタックのシミュレータと同じ `nav_msgs/Odometry` です。外部スタックの README では、実機の `global_pose` は `geometry_msgs/PoseStamped` です。今のサンプルは Odometry を購読するので、実機の型のままでは受け取れません（合わせるのは未対応）。
- 油圧（`main_fluid_pressure` など）、`upper_body_rot`、`soil_volume`、`machine_setting`、MoveIt・Nav2 の action はありません。

## 3. 関節の対応表（暫定）

式: COARIA の角度 = 符号 × 外部スタックの角度 + オフセット。表はコードの `EXCAVATOR_JOINTS`、`WHEEL_LOADER_JOINTS`（`mapping.py`）と同じです。

外部スタックの向きは、外部スタックの油圧ショベルの公開 URDF の軸から推定しました（実機の `joint_states` では確かめていません）。旋回は上から見て左回りが正。ブーム、アーム、バケットは +y 軸まわりで、正がブーム下げ、アーム引き込み、バケット巻き込みです。

ショベル（`cad_backhoe`）:

| 外部スタックの関節 | COARIA | 符号 | オフセット (rad) | 外部スタック側の範囲 (rad) | 最大の速さ (rad/s) |
|---|---|---|---|---|---|
| `swing_joint` | swing（左回りが正） | +1 | 0 | -3.142 〜 3.142 | 0.7 |
| `boom_joint` | boom（上げが正） | -1 | 0 | -0.611 〜 0.698 | 0.4 |
| `arm_joint` | arm（押し出しが正） | -1 | 1.0 | 0.564 〜 2.309 | 0.5 |
| `bucket_joint` | bucket（巻き込みが正） | +1 | 0 | -0.698 〜 1.658 | 0.8 |

- アームのオフセット 1.0 rad は、外部スタック側の範囲を、参照した油圧ショベルの範囲（0.59 〜 2.69 rad）に近づけるためだけのものです。2つの機械の零点の姿勢は、形として対応していません。
- 初めの姿勢（外部スタック側）: 旋回 0、ブーム -0.4、アーム 1.6、バケット 1.2。

ホイールローダー（COARIA の拡張）:

| 名前 | COARIA | 符号 | オフセット | 正の向き |
|---|---|---|---|---|
| `lift_joint` | boom | +1 | 0 | 上げ |
| `tilt_joint` | bucket | +1 | 0 | チルト（巻き込み） |
| `articulation_joint` | articulation | +1 | 0 | 左（状態だけ） |

- 範囲（cad_wl、シミュレータ用の URDF の値）: lift 0 〜 1.484、tilt -1.745 〜 0.698（CAD の書き出しの -0.873 を `cad_models` が広げた値）、articulation -0.698 〜 0.698 rad。COARIA の正規化で上げ・巻き込み・左が正です。
- 速さの上限は lift +0.35 / -0.45、tilt +0.8 / -0.9 rad/s（`WheelLoaderDriveParams` の暫定値）。

外部スタック側と COARIA 側の範囲を、同じ rad の軸に並べた図です。

![関節ごとの 外部スタック側と COARIA 側の範囲](images/ext_topics/joint_mapping.png)

*青が 外部スタック側、橙が COARIA 側の範囲です。矢印は 外部スタックの両端が COARIA のどこに移るかを示します。ブームとアームは矢印が交差します（符号 −1）。アームは 1.0 rad ずれます。▼は初めの姿勢です。ホイールローダーは同じ値のままです。範囲は、ショベルが `SiteSimulator` の関節の範囲、ホイールローダーが cad_wl のシミュレータ用の URDF の値です。`env -u PYTHONPATH PYTHONPATH=src python scripts/docs_figures/ext_topics.py fig_joint_map` で作成。*

## 4. 走行

ショベル:

- `cmd_vel` の (v, ω) をそのまま運動学的な型のシミュレータに渡します。上限は |v| 1.0 m/s、|ω| 0.4 rad/s、加速 0.8 m/s²、0.6 rad/s²（`cad_backhoe` の暫定値）。
- `track_cmd` は v = (左 + 右) / 2、ω = (右 − 左) / 軌間 にします。軌間は 1.2 m（暫定）。
- 滑り、沈下、けん引力の限界はありません。

ホイールローダー:

- `cmd_vel` → 4つの目標値（速さ、アーティキュレーション角、ブームの速さ、バケットの速さ）→ `TargetTracker` → `MachineCommand` → Genesis。追従は 20 Hz です。
- ω はアーティキュレーション角にします。定常の旋回で、後軸の中心の曲率 κ = ω / v を使います。
  - κ = sin γ / (L_f + L_r cos γ)。L_r は後軸からヒンジまで、L_f はヒンジから前軸まで。cad_wl は L_r = L_f = 1.65 m（`geometry_from_model("cad_wl")` が `assets/models` の URDF から実行時に読む）。
  - γ は ±40°（0.698 rad、`WL_ARTICULATION_LIMIT` = `coaria.machines.wheel_loader.ARTICULATION_LIMIT_RAD`）でちょうど切ります。内側の余裕はありません。関節の範囲（Genesis は URDF、Mock は `JOINT_LIMITS`）がこれより狭ければ、その範囲で切ります。
  - 最小の旋回半径（後軸の中心）R = (L_f + L_r cos γ) / sin γ は、γ = 40° で cad_wl が約 4.53 m です（計算値）。
  - Mock では `mock_machine.JOINT_LIMITS` の範囲が効きます（Mock も ±40°）。
  - |v| < 0.05 m/s では曲率が決まらないので、角度の目標をそのまま保ちます（その場では回れません）。
- 速さは |v| ≤ 3.0 m/s で切ります。

アーティキュレーション角と旋回半径の関係を図にしました。

![cad_wl の屈折の形と、角度ごとの旋回半径](images/ext_topics/articulation_geometry.png)

*上: cad_wl を限界の ±40° まで曲げたときの上から見た形（模式図）。後軸の中心は半径 4.53 m の円を通ります。下: 角度ごとの旋回半径（cad_wl）。40° で切るので、これより小さくはなりません。値は `articulated_curvature` の計算で、測った値ではありません。`env -u PYTHONPATH PYTHONPATH=src python scripts/docs_figures/ext_topics.py fig_steering` で作成。*

## 5. オドメトリと GNSS の分け方

- `odom_pose` は、機械が自分で測れる量だけから積分します。
  - ショベル: 履帯の速さ（シミュレータが実際に動かした速さ）。運動学的な型のシミュレータで滑りがないので、ショベルの odom は真の動きと同じです。§11 の「odom と global の差」は、実機の推測航法の誤差を表しません。
  - ホイールローダー: 車輪の速さ（machine feedback の `vehicle_speed`）とアーティキュレーション角、その変化の速さ。
    - 後ろの車体のヨーレート ω = (v sin γ − L_f γ̇) / (L_f + L_r cos γ)。前後の車軸が横に滑らないとした式です。
    - γ̇ の項は、角度を変えている間に後ろの車体が逆向きに回る分です。この項がないと、角度を変える経路で向きがずれます（下の図）。
- `--odom-scale` で速さに倍率をかけられます（較正の誤差のかわり。既定 1.0）。
- `global_pose` は、シミュレータの真の姿勢です。実機では GNSS（とその姿勢）にあたります。
  - 実機で得られない量（地形、土量、バケットの中身）は、どのトピックにも出しません。
  - `global_pose` を使う制御は、実機の GNSS の精度と遅れを前提にしてください。雑音は `--gnss-noise` で入れられます（既定 0）。遅れのモデルはありません。

γ̇ の項があるときとないときのオドメトリを比べた図です。

![γ̇ の項の有無によるオドメトリの違い](images/ext_topics/odom_gamma_dot.png)

*(a)(b) E2E の path の場面の計画経路を、cad_wl の長さを使う Mock で走らせ（Mock には真の姿勢がありません）、同じ v と γ から2つの odom を積分しました。項がないと、向きのずれは1つ目の曲がりのあとで −0.328 rad、2つ目のあとで +0.328 rad（どちらの曲がりでも大きさは同じ）になり、終わりの位置は 2.15 m ずれます（終わりの γ は +0.634 rad）。真の姿勢と比べる Genesis の E2E（cad_wl、項あり）は §11 にあります。`env -u PYTHONPATH PYTHONPATH=src python scripts/docs_figures/ext_topics.py fig_odom` で作成（1回の実行）。*

## 6. 実行のしかた

```bash
scripts/ros2_ext_topics.sh build     # coaria:ros2-ext-topics を作る（FROM coaria:ros2-genesis）
scripts/ros2_ext_topics.sh test      # テストのファイルを渡さないときは tests/test_ext_topics_mapping.py と tests/test_ros2_ext_topics_bridge.py
scripts/ros2_ext_topics.sh demo excavator --rtf 1 -- ros2 topic echo --once /backhoe/joint_states
scripts/ros2_ext_topics.sh demo excavator        # ブリッジ + dig_and_drive のサンプル（走行してから掘る）
scripts/ros2_ext_topics.sh demo wheel_loader     # 同じ（ホイールローダー、Genesis）
scripts/ros2_ext_topics.sh e2e --machine all --out-dir docs/bench   # §11 の計測（約 5 分）
scripts/ros2_ext_topics.sh test tests/test_ros2_ext_topics_e2e.py        # E2E のテスト（約 4 分）
scripts/ros2_ext_topics.sh shell
```

- `test` は、テストのファイルを渡さないとき（引数なし、または `-rs` などのオプションだけ）、上の 2 つのファイルを足します。
- `demo` はブリッジのコンテナを起動し、"ready" を待ってから、同じネットワークの名前空間のサンプルのコンテナでコマンドを動かします。コマンドを書かないと `dig_and_drive` を動かします。
- グラフは、ホストで `python scripts/plot_ext_topics_e2e.py` を実行すると、`docs/bench/ext_topics_e2e_*.csv` から `docs/images/ext_topics_e2e_*.png` を作ります（matplotlib が要ります）。

- コンテナの中で手で起動する例:

```bash
python3 -m coaria.adapters.ros2.ext_topics.bridge --machine excavator
python3 -m coaria.adapters.ros2.ext_topics.bridge --machine wheel_loader --scenario flat
python3 -m coaria.adapters.ros2.ext_topics.bridge --machine wheel_loader --model cad_wl --scenario flat
python3 -m coaria.adapters.ros2.ext_topics.bridge --machine excavator --front-control-mode velocity
```

- 主なオプション: `--rtf`（シミュレーション秒 / 壁時計の秒。0 はできるだけ速く）、`--command-ttl`、`--state-hz`、`--kp`、`--odom-scale`、`--gnss-noise`、`--scenario pile|flat`、`--duration`。
- 機械とモデル: `--machine excavator|wheel_loader`、`--name`（名前空間）、`--model`（ショベルは `cad_backhoe`、ホイールローダーは `cad_wl`）、`--backend genesis|mock`（ホイールローダーだけ。既定 genesis）、`--material`、`--seed`。
- 実行の形: 物理のスレッドが 10 ms ずつ、壁時計に合わせて進めます。ROS は待ちません。指令は `CommandBook`（短いロック）から読み、状態は最新優先の枠で渡し、executor が publish します。
- `--rtf 0` では、有効期限もシミュレーションの時刻で数えます。壁時計で 10 Hz のクライアントでは、指令がすぐ切れます。

ベースのイメージ:

- `coaria:ros2-genesis` を使います。作り直しません。
- `scripts/ros2_ext_topics.sh build` は、ローカルに `coaria:ros2-genesis` がないときは止まります（`scripts/ros2_docker.sh build-genesis` で作ります）。作った後に `scripts/ros2_ext_topics.sh test` を流してください。
- ビルドのコンテキストは空です（`docker/Dockerfile.ros2-ext-topics.dockerignore`）。リポジトリのファイルはイメージに入りません。

コンテナの分離（`docker/compose.ros2-ext-topics.yaml`、プロジェクト名 `coaria-ext-topics`）:

- ネットワークなし（`network_mode: none`）。デモのサンプルは、ブリッジのコンテナの名前空間（ループバックと IPC）を共有します。
- `assets/` は tmpfs で隠し、`assets/models` だけを読み取り専用でマウントします。手元の機械モデルはマウントしません。手元だけで使う場合は `scripts/ros2_ext_topics.sh --private-models <command>` で、読み取り専用のマウントと `COARIA_ALLOW_PRIVATE_MODELS=1` を足せます（[machine_io.ja.md](machine_io.ja.md) §11）。
- `outputs/` は tmpfs です（CAD のメッシュのキャッシュ）。
- ROS_DOMAIN_ID=42、localhost の discovery。ブリッジは `check_sim_domain` を通らないと起動しません。

## 7. ライセンス

- COARIA 自身は Apache-2.0 です（[LICENSE](../LICENSE)）。
- 指令の型 `JointCmd` は `com3_msgs` にあります。`com3_msgs` は、OPERA（国立研究開発法人 土木研究所）の公開リポジトリ `com3_ros`（[github.com/pwri-opera/com3_ros](https://github.com/pwri-opera/com3_ros)）の中のパッケージです。Docker のビルド時に取得します（Dockerfile に URL と版を固定）。
- `com3_msgs` は COARIA のリポジトリに入れていません（コピーしていません）。同梱も再配布もしません。
- イメージを作るときに、固定したコミットの tarball を取得し、sha256 を確かめて、`com3_msgs` だけをビルドします。コミットと sha256 は `docker/Dockerfile.ros2-ext-topics` に書いてあります。
- `com3_msgs/LICENSE.md` は Apache-2.0 の本文です。`package.xml` の license は `TODO` です。com3_ros の最上位に LICENSE はありません。
- イメージ `coaria:ros2-ext-topics` には、ビルドした `com3_msgs` が入っています。イメージを渡すと再配布になるので、イメージは配布しません。
- イメージの `/opt/ext_topics_ws/SOURCE.txt` に、取得元と sha256 を書いています。

## 8. 未対応・未確認

- 不整地運搬車（`rot_dump_cmd`、`dump_joint`）、ブルドーザ（`blade_cmd`）は未対応です。
- 力の指令（effort）は拒否します。単位が合意されていないためです。
- ショベルは運動学的な型です。反力、油圧、滑りはありません。土は掘れます（T0 の地形）が、その反力は機械に返りません。
- 関節の符号と零点は推定です。実機の `joint_states` と比べていません。
- `track_cmd` の単位（m/s か rad/s か）は外部スタックの中でも揃っていません。COARIA は m/s にしました。
- QoS、周期、有効期限は外部スタックに定めがありません。COARIA の選択です。
- 外部スタックの実際のサンプル（Humble）とつないだことはありません。
- 外部スタックにはホイールローダーの定義がありません。`lift_joint`、`tilt_joint` などは COARIA が決めた暫定の名前です。
- ショベルが土の山を掘れているか（バケットが地形に入って土を取るか）は、E2E では確かめていません。外部スタックのトピックに地形や土量を出していないためです。
- カメラの描画はブリッジにありません。動画は作っていません。

## 9. コンテナの分離と短い計測

- コンテナの分離はテストで確かめています（`tests/test_ros2_ext_topics_bridge.py`）。`assets/` は tmpfs で、`assets/models` だけが読み取り専用で見えます。書き込みは拒否されます。
- イメージを作るとき、`com3_msgs` の tarball の sha256 を確かめます（§7）。
- ショベルのアダプタの1刻み: 約 0.66 ms（ホスト、ROS なし、500 刻みの平均、1回）。
- 接続の時間: ショベル 0.8 〜 6.6 秒（CAD のメッシュのキャッシュがないと長い）。
- cad_wl（CPU、RTF 1 で 5 秒、1 回）: `window_rtf` 1.0、1 刻み 平均 2.95 ms、最大 11.9 ms、overrun 1 / 500 刻み。lift を +0.4 rad、左に曲がる、`global_pose` と `odom_pose` が前へ 1 m 以上、前輪が前へ回る、期限切れで止まる、を確かめた。
- ROS を含めた RTF は §11 の E2E の値です。Bridge による低下は測っていません。

## 10. サンプル（外部スタックのトピックだけを使う）

置き場所: `src/coaria/adapters/ros2/ext_topics/samples/`（rclpy のノード）、`src/coaria/control/path_following.py`、`src/coaria/control/front_sequence.py`（ROS なしのアルゴリズム、Core から使える）、`examples/ros2_ext_topics/*.yaml`（設定の例）。

- どのサンプルも、使うのは `joint_states`、`global_pose`（既定）か `odom_pose`、そして `cmd_vel`、`front_cmd` だけです。真値の地形や土量は使いません。
- `global_pose` は GNSS のかわりです。実機では GNSS の精度と遅れがあります。既定では雑音も遅れもないので、サンプルはシミュレータの真の姿勢で動いています。
- 起動の前に SIM の ROS domain を確かめます（`check_sim_domain`）。違うと終了コード 2 で止まります。
- そのうえで、`/<m>/ext_topics_bridge_status` に `hardware_id` が `sim:` で始まる状態を受けるまで、指令を1つも送りません（この topic は COARIA の拡張です）。この確認を外すオプションはありません。
- 止めるとき（時間切れ、SIGINT）は、まず周期の処理を止めてから、最後の 0 を送ります。最後に送る指令は 0 です。
- 経路の終わりを越えて、ゴールの許容差の外で止まったときは `done_outside_tolerance` として、終了コード 1 にします。
- 指令は 10 Hz で送り続けます（ブリッジの有効期限 0.3 秒より短い間隔）。
- 周期のタイマーは、`--use-sim-time` が無いときは単調増加の時計（steady）で回します。rclpy のノードの既定の時計（sim time なしではシステムの時計）では、システムの時計が後ろへ飛ぶと、その分だけ送信が止まり、ブリッジの有効期限で指令が切れます。システムの時計は後ろへ戻ることがあります（WSL2 で確認）。
- 入力が 0.5 秒より古いとき: 経路追従は速度 0 を送ります。速度モードは関節の速さ 0 を送ります。位置モードは何も送らず、ブリッジの有効期限で止まります。

| サンプル | 起動 | 内容 |
|---|---|---|
| 経路追従 | `python3 -m coaria.adapters.ros2.ext_topics.samples.path_follower examples/ros2_ext_topics/excavator_path.yaml --machine backhoe` | pure pursuit。先読み 1.5 m + 1.0 s × \|v\|（1〜5 m）。速さはゴールまでの距離、曲率、ヨーレートの上限で下げます。クローラは向きの誤差が 60° を超えるとその場で回ります。アーティキュレートは最小の旋回半径 5 m で曲率を切り、その場では回りません。 |
| 作業機の手順 | `python3 -m coaria.adapters.ros2.ext_topics.samples.front_controller examples/ros2_ext_topics/excavator_cycle.yaml --machine backhoe --mode position` | 手順ごとに目標の角度へ S 字の参照を作ります。位置モードは参照を送り、0.1 rad 以内で次へ進みます。速度モード（`--mode velocity`、ブリッジも `--front-control-mode velocity`）は 参照の速さ + 1.5 ×（参照 − 実測）を送ります。1手順 15 秒で失敗とします。モードがブリッジと違うと、ブリッジは指令を拒否します（§2.1）。 |
| 走行してから掘る | `python3 -m coaria.adapters.ros2.ext_topics.samples.dig_and_drive examples/ros2_ext_topics/excavator_dig_and_drive.yaml --machine backhoe` | 経路で山の前まで走り、止まってから作業機の手順を動かします。`return: true` で同じ経路を戻ります。 |

- ショベルの手順（既定）: 山へ旋回 → 腕を伸ばす → ブーム下げ → アーム引き込み → バケット巻き込み → ブーム上げ → 90° 旋回 → 放土 → 戻る。
- ホイールローダーの手順（既定）: 運搬の姿勢 → チルト → リフト上げ → ダンプ → 水平 → リフト下げ。
- 経路の点は既定で `frame: start`（最初に受けた姿勢での機械の座標。x が前、y が左）です。
- 角度、速さ、ゲイン、許容差はすべて暫定です。実機で調整していません。
- ショベルの関節の範囲（サンプル側）は、ブリッジの範囲と、参照した油圧ショベルの範囲の重なりです: 旋回 ±π（ブリッジに合わせて連続回転とはみなさない）、ブーム -0.61〜0.69、アーム 0.60〜2.30、バケット -0.62〜1.65 rad。

## 11. ブリッジとサンプルをつないだ結果（E2E）

> ショベルの行とホイールローダー（cad_wl）の行は、別々の実行です（どちらも 1 回だけ。やり方を参照）。

やり方:

- ショベル: `scripts/ros2_ext_topics.sh e2e --machine all --out-dir docs/bench`（イメージ `coaria:ros2-ext-topics`、CPU、RTF 1、1回だけ）。
- ホイールローダー: `scripts/ros2_ext_topics.sh e2e --machine wheel_loader --out-dir docs/bench --prefix ext_topics_e2e_cad_wl`（Genesis の cad_wl、イメージ `coaria:ros2-ext-topics`、ソースをマウント、CPU、RTF 1、1回だけ）。
- ブリッジは別のプロセスです。サンプルと記録のノードは、同じコンテナの E2E のプロセスで動きます（ノードごとに別の rclpy の Context）。ブリッジとは 外部スタックのトピックだけでつながります。
- 1つのブリッジで続けていくつかの場面を動かします（機械の状態は戻しません）。速度モードの場面は `--front-control-mode velocity` のブリッジで動かします。
- 時刻はブリッジの stamp と `/clock`（シミュレーションの時刻）です。
- 横ずれは、`global_pose`（真の姿勢、雑音なし）とサンプルが決めた経路（折れ線）の距離です。経路の上の進み（弧長）を前にだけ進めて、その近く（2 m 先まで）の点との距離をとります。角で別の辺に近づいても小さく数えません。
- サンプルの制御も同じ `global_pose` を使うので、独立した確かめではありません。
- 関節の誤差は、サンプルの 10 Hz の刻みでの |参照 − `joint_states`| です。位置モードでは、ブリッジの P 制御（kp 2）の遅れを含みます。
- 結果: `docs/bench/ext_topics_e2e_summary.csv`（指標）、`_pose.csv`、`_joints.csv`、`_paths.csv`、`_expiry.csv`（時系列）。ショベルの行はこれらのファイルにあります。cad_wl のホイールローダーは `docs/bench/ext_topics_e2e_cad_wl_*.csv`（同じ 5 つ）です。

経路追従:

| 機械 / 場面 | 経路の長さ | 横ずれ 最大 / RMS | ゴールまで | ゴールの誤差 | odom と global の差（終わり） |
|---|---|---|---|---|---|
| ショベル / path（四角） | 12.0 m | 0.47 / 0.19 m | 17.0 s | 0.47 m（許容 0.5） | 0.006 m |
| ショベル / dig_and_drive（山の前へ） | 7.6 m | 0.48 / 0.21 m | 10.0 s | 0.36 m（許容 0.4） | 0.001 m |
| ホイールローダー / path（右へ曲がる） | 14.0 m | 0.99 / 0.55 m | 13.1 s | 1.00 m（許容 1.0） | 0.48 m、向き 0.063 rad |
| ホイールローダー / dig_and_drive（直進 3.5 m） | 3.5 m | 0.005 / 0.001 m | 5.3 s | 0.46 m（許容 0.5） | 0.001 m |

- ショベルの横ずれは、主に角のまわりで出ます（先読みのため角を丸めて回り、外へ 0.3〜0.5 m ふくらみます）。
- ホイールローダーは最小回転半径 5 m で回るので、(3, 0) → (7, −3) → (7, −9) の角で外へふくらみます。
- ショベルの odom の差は、運動学的な型で滑りがないため小さいだけです（§5）。実機の推測航法の誤差ではありません。
- path でのホイールローダーの odom（`ext_topics_e2e_cad_wl_pose.csv` から）: odom が積分した距離と真の経路の長さの差は 0.3%（14.51 m と 14.56 m）で、終わりの差 0.48 m は主に向きから来ます。odom の向きは、1.83 rad の旋回で真の向きより 0.063 rad 遅れました（3.4%）。位置の差の一部（0.17 m）は最初の加速の間にたまります。E2E のテスト（`tests/test_ros2_ext_topics_e2e.py`）は、この差の上限を 1.5 m、向きの差の上限を 0.18 rad にしています。差は実行によってばらつきます。16 回の実行（ほかの処理と同時に動かした回を含む）では 0.35〜0.75 m、0.04〜0.12 rad で、1.0 m になった実行もあります。γ̇ の項を外した 3 回の実行では 2.7〜3.0 m、0.24〜0.28 rad でした。ばらつきの原因は調べていません。
- 経路追従のゴールの誤差は、どれも許容差の内側です（`done_outside_tolerance` はなし）。ショベルの四角は、許容差の近くで止まっています。サンプルは許容差の内側に入ったところで終わるので、ホイールローダーの path のゴールの誤差は許容差と同じです（1.0 m。cad_wl に合わせた値）。

作業機の手順（関節の誤差の最大、rad）:

| 機械 / 場面 | 手順の時間 | swing | boom | arm | bucket | lift | tilt |
|---|---|---|---|---|---|---|---|
| ショベル / 位置モード | 39.3 s | 0.21 | 0.15 | 0.19 | 0.29 | | |
| ショベル / 速度モード | 39.4 s | 0.007 | 0.006 | 0.008 | 0.013 | | |
| ショベル / dig_and_drive（位置） | 39.3 s | 0.21 | 0.15 | 0.19 | 0.29 | | |
| ホイールローダー / 位置モード | 21.4 s | | | | | 0.13 | 0.25 |
| ホイールローダー / 速度モード | 20.6 s | | | | | 0.012 | 0.072 |
| ホイールローダー / dig_and_drive（位置） | 21.3 s | | | | | 0.12 | 0.24 |

- どの場面も、すべての手順が終わりました（失敗の手順なし）。手順の間に指令が期限切れになったことはありません（ブリッジの数で 0）。
- 位置モードの誤差が大きいのは、ブリッジが位置を P 制御（kp 2 1/s）で追うので、動いている間は 速さ / kp だけ遅れるためです。止まったあとは 0.1 rad 以内に入ります。
- 速度モードはサンプルが実測でフィードバックするので、誤差が小さくなります。

指令の有効期限（`cmd_vel` と位置の `front_cmd` を 10 Hz で 1.5 秒送り、0 を送らずにやめる）:

| 機械 | 期限切れの報告（最後の送信から） | 速さ 0.02 m/s 未満まで | 最後の送信のあとに進んだ距離 | 期限切れのあとの関節の動き |
|---|---|---|---|---|
| ショベル（v 0.5 m/s、boom_joint） | 0.31 s（走行、関節とも） | 0.91 s | 0.30 m | 0.000 rad |
| ホイールローダー（v 0.8 m/s を指令、lift_joint） | 0.31 s（走行、関節とも） | 0.81 s | 0.33 m | 0.003 rad |

- 期限 0.3 秒のあと、走行は 0 に向かって減速し、関節はその場で止まりました（目標まで 0.4〜0.9 rad 残っていました）。
- 0.8 m/s の指令で、ホイールローダーの速さは最大 0.86 m/s（最後の送信のときの速さ 0.81 m/s）。

実行の様子:

- RTF（シミュレーションの時間 / 壁時計の時間）: ショベルは場面ごとに 0.99〜1.00、ホイールローダーは 0.98〜0.99。
- 1刻みの最大: ショベル 6〜13 ms、overrun は場面ごとに 0〜3 回。ホイールローダー（Genesis）185〜186 ms（まれなスパイク。ブリッジの実行ごとの平均 3.5〜4.1 ms）、overrun は場面ごとに 2〜42 回。
- 接続の時間: ショベル 0.5〜6.6 s、ホイールローダー 9.7〜9.8 s。

グラフ:
グラフは `ext_topics_e2e_*.csv` のショベルの実行のものです（`scripts/plot_ext_topics_e2e.py` で作成）。cad_wl のホイールローダーは図にしていません。


- 経路: ![経路と姿勢](images/ext_topics_e2e_paths.png)
- 関節: ![関節の参照と実測](images/ext_topics_e2e_joints.png)
- 有効期限: ![有効期限のあとの速さと関節](images/ext_topics_e2e_expiry.png)

テスト:

- `tests/test_ros2_ext_topics_e2e.py`（コンテナ）: ショベル（path、expiry、速度モードの手順、dig_and_drive）とホイールローダー（dig_and_drive、expiry、右に曲がる path、速度モードの手順）。右折では odom の向きのずれが 0.18 rad 未満、位置のずれが 1.5 m 未満であることを確かめます。上限はゆるい目安で、機械の要求ではありません。
- `tests/test_ext_topics_e2e_metrics.py`（ホスト）: 指標の計算。

この結果について言えないこと:

- 1回だけの計測です。ばらつきは分かりません。
- 実機、外部スタックの実際のサンプル（Humble）、実際の GNSS の誤差と遅れでは確かめていません。
- 数値はこのシミュレータ（運動学的な型のショベル）と暫定のゲインでのものです。
