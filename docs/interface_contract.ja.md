# Interface Contract v0.4.0 — provisional

[English](interface_contract.md) | 日本語

## 目次

<!-- toc:start -->
- [API境界](#api境界)
- [ActionとState](#actionとstate)
- [機械レベルの指令](#機械レベルの指令)
- [スキーマの役割と単位](#スキーマの役割と単位)
- [機械の入出力の契約](#機械の入出力の契約)
- [観測の値の出どころ（暫定）](#観測の値の出どころ暫定)
- [時刻・期限](#時刻期限)
- [センサー](#センサー)
  - [ポリシー用カメラ（ego、暫定）](#ポリシー用カメラego暫定)
- [リセット（ROS 2、暫定）](#リセットros-2暫定)
- [互換性の検証](#互換性の検証)
- [用語集](#用語集)
  - [契約 0.4.0 で変えた名前](#契約-040-で変えた名前)
  - [用語](#用語)
<!-- toc:end -->

## API境界

`RobotBackend.connect/disconnect/observe/send_action` は共通。`SimulationBackend.step/reset` はシミュレーションにのみ要求。`Policy.act` はObservationからActionを生成。Mockのconnect/resetは時刻を初期化する。別Backendの互換性は将来のContract Testで検証する。センサーの要求指定、バッチ環境、能力交渉、非同期Action Chunkは未実装。

## ActionとState

| Action | State | 意味・単位（暫定） |
|---|---|---|
| target_vehicle_velocity | vehicle_velocity | m/s、前進正 |
| target_articulation_angle | articulation_angle | rad、左操舵正 |
| target_boom_velocity | boom_angle | rad/s、rad、上げ正 |
| target_bucket_velocity | bucket_angle | rad/s、rad、巻き込み正 |

![cad_wl の上面図と側面図。屈曲は左が正、車速は前進が正、ブームは上げが正、バケットは巻き込みが正](images/interface/sign_conventions.png)

*模式図（暫定の契約）。cad_wl（CAD のホイールローダ）の URDF の関節を動かして描きました。リフト/チルトのシリンダとベルクランクは URDF の mimic 関節で追従させています。灰色が関節 0、色つきが正の向き（屈曲 +0.3、ブーム +0.4、バケット +0.6 rad）。どれも、その図の向きで反時計回りが正です。`scripts/docs_figures/ros2.py signs` で作成。*

連携先（実機側）と正規化レバー量、位置/速度指令の意味、正負、範囲、制御周波数を合意するまでは固定しない。Mockのclampはテスト用仮値であり実機限界ではない。

## 機械レベルの指令

`MachineCommand` は、実機の ECU（電子制御ユニット。エンジン・変速機・油圧を電気信号で制御する、機械に載ったコンピュータ） が受け取るものと同じ意味の入力（ペダル・レバー・スイッチ、正規化）である。シミュレータはこれを駆動モデルで走行と作業装置の動きに変え、`MachineFeedback`（実機で得られる量）を返す。上の4値の `Action` は、上位の目標値として残る。目標値を機械レベルの指令に変える追従制御は `coaria.control.TargetTracker`。ROS 2 の tracker ノードと直接経路で同じものを使う。

- 型は `coaria.core.machine` にある。
  - `MachineSchema`: 入力・出力のチャンネル（名前、単位、範囲、解放値、離散値）と、期限切れのときの `fallback`。
  - `MachineCommand`: `stamp`、`valid_until_ns`、`sequence`、`schema_id`、入力の値（スキーマの順）。
  - `MachineFeedback`: 出力の値、`command_state`（`NO_COMMAND` / `ACTIVE` / `EXPIRED`）、最後に受け付けた `sequence`、効いている入力。
- 範囲外・非有限・離散値以外は拒否する（丸めない）。指定しないチャンネルは解放値になる。
- 時刻・期限・sequence の規則は `Action` と同じ（下記）。受け手は `validate_command` で確かめる。
- 期限が切れると、シミュレータは `fallback` の入力を使う。`fallback` は、解放値にサービスブレーキ 1 と前後進レバー中立を加えたもの。
- `Observation.machine` に `MachineFeedback` を入れる（省略可、既存の Backend は `None`）。

![指令の検証の順番。schema_id、名前と長さ、有限、範囲、時刻領域と epoch、期限、sequence を順に確かめ、どれかが違えば拒否。受け付けた指令は期限が切れると EXPIRED になる](images/interface/command_validation.png)

*模式図。`validate_command` の順（schema_id → 入力の数・有限・範囲 → 時刻領域・epoch・期限 → sequence）。2 の名前の確認は ROS のメッセージの変換（`mapping.msg_to_command`）でします。5 と 6 は、コードでは 1 つの確認（`valid_at`）です。`scripts/docs_figures/ros2.py validation` で作成（graphviz）。*

**ホイールローダー（`wheel_loader/0.1`、暫定）**

| 入力 | 範囲 | 意味 |
|---|---|---|
| accelerator | 0〜1 | アクセル（エンジン回転の要求。走行と油圧に効く） |
| service_brake | 0〜1 | ブレーキ |
| parking_brake | {0, 1} | 駐車ブレーキ |
| direction | {-1, 0, 1} | 前後進レバー |
| steering | -1〜1 | ステアリング弁。屈曲の**角速度**に対応、左が正 |
| boom_lever | -1〜1 | 上げが正 |
| bucket_lever | -1〜1 | チルトバック（巻き込み）が正 |

| 出力 | 単位 |
|---|---|
| engine_speed | rpm |
| vehicle_speed | m/s（前進が正） |
| articulation_angle、boom_angle、bucket_angle | rad |
| pump_pressure | bar（推定） |
| direction_state、parking_brake_state | 状態 |

推奨（暫定）: 指令は 20 ms（50 Hz）ごと、有効期限は 100 ms。実機の CAN の周期と合わせる。`wheel_loader/0.1` の解放値はすべて 0。

次は連携先（実機側）と合意するまで固定しない。(1) 入力の一覧・単位・範囲・正負と、正規化の基準（ペダルの全ストロークなど）。(2) ステアリングの意味（角速度か角度か）。(3) 指令の周期・有効期限と、途切れたときの実機の動作。(4) 実機で読める出力（センサーの有無・周期・遅れ）。(5) CAN のメッセージとの対応と、ROS 2 のメッセージの形。変速段、キックダウン、ブーム・バケットの浮動とポジショナ、エンジン回転のモード、作業機のロック、ホーン・灯火は決めていない（自動変速を仮定）。

**受ける Backend。** `MockMachineBackend`（点質量）と `GenesisWheelLoaderBackend`（`control_mode="machine"`）。Genesis では、駆動モデルが物理の 1 ステップごとに車輪のトルクと、屈曲・ブーム・バケットの角速度の目標（力の上限つき）を決める。受付の規則と期限切れの動作は Mock と同じ。既定の `control_mode="action"` では、`Action` だけを受け、`Observation.machine` は `None`。

## スキーマの役割と単位

- `MachineSchema.role`（`SchemaRole`）: `intent`（動きの意図: 車速・ヨーレート・作業装置の角速度）、`target`（`wheel_loader_target/0.1`）、`canonical`（`wheel_loader/0.1`、シミュレーション内部の正規化入力。既定）、`raw`（機械ごとの生指令: レバーのストローク、ジョイスティックの軸、CAN の値、ペダル %、角速度）、`joint`（シミュレーションの機械の関節レベルの指令: `<machine>_joints/0.1`、種類 `custom` の機械パッケージでは `/0.2`）。役割の既定値は `canonical` で、既存のスキーマの ID は変わらない。
- 単位は閉じた語彙（`UNITS`）から選ぶ: `1`、`permille`、`percent`、`V`、`mA`、`rad`、`rad/s`、`m/s`、`1/m`、`deg`、`mm`、`m`、`bool`、`enum`、`rpm`、`bar`、`N m`、`N`。語彙にない単位は拒否する。
- スキーマは不変の `SchemaRegistry` に登録する（`SCHEMAS` は Mapping のまま）。

## 機械の入出力の契約

機械ごとに **RAW スキーマ（プロファイル）** と **センサーセット** の 2 つのファイルで、アルゴリズムと機械の間を固定する。詳細は [machine_io.ja.md](machine_io.ja.md)。

- 意図（`wheel_loader_intent/0.1`）・RAW・正規化の三層はすべて `MachineCommand` で運ぶ。時刻・epoch・sequence・期限・範囲外の拒否の規則は機械レベルの指令と同じ。
- プロファイルの種類: `ecu`（ECU が受ける生の値（CAN の値など）と較正曲線）、`joint_rate`（関節の角速度）、`cab_lever`（後付けのレバー操作）、`canonical`（恒等）。RAW の期限切れのときは、プロファイルの RAW `fallback` をシミュレーションが使う。
- プロファイルとセンサーセットは sha256 を持つ。ROS では `MachineIoInfo` で配り、受け手は一致を確かめる。
- 同梱の例（暫定スキーマ）: プロファイル（`configs/machine_io/profiles/`）は `wl_ecu_example`、`wl_joint_rate_example`、`wl_cab_lever_example`、`cad_wl_canonical`。センサーセット（`configs/machine_io/suites/`）は `wl_full_example`、`wl_retrofit_example` と、機械ごとの `cad_*_basic` など。RAW のスキーマ ID（`feedback` の `schema_id`）は `wl_ecu_example/0.2` の形。
- 真値（姿勢など）は `Observation` に入らない。評価用だけ、二重の opt-in で `/coaria_eval/...` に出せる。
- RAW の出力（`feedback` の値。ECU が報告する車速など）は、プロファイルの出力ごとの `noise_std`・`quantum`・`latency_s`（報告の雑音・分解能・遅れ）を通して出す。省略した出力は**理想化した値**（シミュレーションの状態そのもの）になる。同梱のプロファイルは、低レベル制御器（controller。意図 → RAW）が読む出力すべてに仮の値を付けている。

## 観測の値の出どころ（暫定）

`Capabilities.state_source` が、その Backend の `Observation.state`（`RobotState`）と `Observation.machine`（`MachineFeedback`）の値の出どころを示す。値そのものは変えていない（分類だけ）。センサーのフレーム（`observe().sensors`、カメラ、LiDAR）はここに含めない（センサーごとに取得時刻・遅れ・雑音を持つ、下の「センサー」）。

| `state_source` | 意味 | Backend |
|---|---|---|
| `ideal` | 測れる量についての、雑音のないシミュレータの値（剛体の速度、関節の角度そのもの。雑音・遅れ・分解能なし）。シミュレーションだけで得られる | `MockBackend`、`MockMachineBackend`、`GenesisWheelLoaderBackend`（action / machine / joint の全モード、動力学的・運動学的の両方の型）、`SiteJointBackend`（cad_backhoe・cad_backhoe20・cad_dozer・cad_truck、動力学的・運動学的）、`ConvertingBackend`（内側の Backend のものを返す） |
| `measured` | 機械が報告する値だけ。`state` は既定の `RobotState()`、`machine` は RAW の出力（プロファイルの出力ごとの遅れ・雑音・分解能を通した値） | `MachineIoBackend` |

`privileged` は 0.4 より前の `ideal` の名前で、いまも受け付ける（`DeprecationWarning` を出して `ideal` に置き換える）。

`ideal` の値でも、実機で同じ量を測れるものはある。下の表の「実機で」の列は、実機でその量を得る方法（測れる・推定・得られない）を示す。測り方は案で、連携先（実機側）と合意していない。複数台デモ（`FleetSimulator`・`PhysicalLoader.observe`）と `SiteSimulator.state()`（`SiteState`）は `Capabilities` を持たないが、値はどれも理想の値（`ideal`）である。

**`RobotState`（ホイールローダー）**

| フィールド | Mock / MockMachine | Genesis 動力学的（全モード） | Genesis 運動学的 | MachineIo | 実機で |
|---|---|---|---|---|---|
| vehicle_velocity | 点質量の積分 | 後車体の剛体の速度の前向き成分（`get_vel() @ R[:,0]`） | `KinematicLoader` の積分した速度（滑りなし） | 0（既定値） | 測れる（近似）: 車輪の回転の平均 × タイヤの半径（`wheel_speed`。滑りの分ずれる）、または GNSS の速度 |
| articulation_angle | 積分した角度 | 関節の角度そのもの（`get_dofs_position`） | 積分した角度 | 0 | 測れる: 屈曲のエンコーダ（遅れ・分解能つき） |
| boom_angle | 同上 | 同上 | 同上 | 0 | 測れる: ブームの角度センサー、またはシリンダの伸び |
| bucket_angle | 同上 | 同上 | 同上 | 0 | 測れる: バケットの角度センサー、またはシリンダの伸びとリンクの幾何 |

**`MachineFeedback`（`wheel_loader/0.1`、Genesis の machine モード、MockMachine）**

| 出力 | シミュレータでの値 | 実機で |
|---|---|---|
| engine_speed | 駆動モデルのエンジン回転数 | 測れる: ECU が報告 |
| vehicle_speed | Genesis: 車輪の回転の平均 × タイヤの半径（`_wheel_speed`）。MockMachine: 点質量の速度 | 測れる: 変速機の出力軸・車輪の回転 × タイヤの半径（ECU が報告） |
| articulation_angle、boom_angle、bucket_angle | 関節の角度そのもの | 測れる: 角度センサー（遅れ・分解能つき） |
| pump_pressure | **推定**: 駆動モデルが作業装置の力（制御の力 / 力の上限）から出す値 | 測れる（圧力センサーがあれば）。シミュレータの値は流体のモデルではない |
| direction_state、parking_brake_state | 駆動モデルの状態 | 測れる: ECU・スイッチの状態 |

Genesis の joint モード（`<model>_joints`）の出力は、関節の角度・角速度と車輪の角速度そのもの（`get_dofs_position` / `get_dofs_velocity`）。実機では関節のエンコーダと車輪の回転センサーで測れる。

**`MachineFeedback`（関節レベルの指令で動く建機、`SiteJointBackend`、`<machine>_joints/0.1`）と `RobotState`**

| 値 | シミュレータでの値 | 実機で |
|---|---|---|
| `<joint>_position` | 作業関節の角度そのもの（`sim.q`） | 測れる: 関節のエンコーダ・角度センサー |
| `<joint>_velocity` | 動力学的なクローラ: 関節の角速度（Genesis）。動力学的なダンプの荷台: 荷台の角速度（Genesis）。それ以外: 1 tick の角度の差分 | 測れる: エンコーダの差分 |
| `<drive>_velocity`（車輪・履帯） | 動力学的: 車輪・履帯の回転の角速度（Genesis）。運動学: 走行速度・ヨーレートから逆算した値（滑りなし） | 測れる: 走行モーターの回転センサー |
| `RobotState.vehicle_velocity` | `sim.v`（動力学的: 車体の剛体の速度。運動学: 積分した速度） | 測れる（近似）: 履帯・車輪の回転 × 半径（滑りの分ずれる）、または GNSS の速度 |
| `RobotState.articulation_angle`、`boom_angle`、`bucket_angle` | 使わない（いつも既定の 0）。これらの建機の関節の角度は上の `<joint>_position` にある | – |

**`SiteState`（`SiteSimulator.state()` と `SceneMachine.state()`、付属の動作用）**

| 値 | シミュレータでの値 | 実機で |
|---|---|---|
| t | 模擬時刻 | 測れる: 機械の時計 |
| x、y、yaw | 車体の姿勢そのもの（理想の値。GNSS の測位ではない: 雑音・遅れ・アンテナの位置なし） | 推定: GNSS（2 つのアンテナの方位）と IMU・車輪速の融合 |
| v | `sim.v`（上と同じ） | 測れる（近似）: 履帯・車輪の回転 × 半径、または GNSS の速度 |
| joints | 作業関節の角度そのもの | 測れる: 関節のエンコーダ |
| z、pitch | 車体の高さと、前後の傾き（前上がりが正）そのもの（理想の値） | 推定: GNSS と IMU の融合 |
| conveyor_on | `SiteSimulator`: 指令した状態（動力学的な型で荷台のない機械では、いつも False）。`SceneMachine`: いつも False（コンベヤは場面が持つ） | 測れる: スイッチの状態 |

- Ground Truth（土量、地形、荷台の荷、刃先の位置、姿勢のロール）は、どの表にも入らない（`ground_truth()` / `SiteGroundTruth`、評価だけ）。姿勢の z とピッチが入るのは `SiteState` だけ。
- `MachineIoBackend` が計測した値だけを出す経路（`measured`）。理想の値で学習・評価した手順を実機に向けるときは、この経路（またはセンサーセット）で同じ量を雑音・遅れつきで与えて確かめる（[machine_io.ja.md](machine_io.ja.md) §8）。

## 時刻・期限

`Stamp(ns, domain, epoch)`：整数ns、SIM/ROS/REPLAY/STEADYの時刻領域、リセット識別子。Mockはインスタンス内でepochを進め、reset後の古い指令を拒否する。将来のIPCではプロセス再起動識別子も必要。Actionのstampは対応する観測の時刻、期限は排他的。`stamp.ns <= now.ns < valid_until_ns`、domain/epoch一致、sequence単調増加が必要。実機では通信タイムアウトに単調増加するホスト時計を別途使い、ROS clockだけを安全監視に用いない。SIMのROSノードでも、ホスト側で作業を刻むタイマー（指令を送る周期、ブリッジの状態のタイマー、lockstepの待ち時間切れ）と経過時間の計測は単調増加の時計（steady / `time.monotonic`）を使い、システムの時計の飛びで止めない（`use_sim_time` のノードは `/clock`）。指令の有効期限（`valid_until_ns`、任意の拡張の ext_topics ブリッジの0.3秒の期限切れ）はこれに含まれず、stampの時刻領域（SIM/ROS）で判定する。メッセージのstampと取得時刻もこの契約の時刻領域のまま。

![Mock で指令を止めると 100 ms 後に EXPIRED になり、ブレーキ 1 で止まる](images/ros2/expiry_epoch_mock.png)

*Mock、ROS なし、1回の実行。期限は排他的で、最後の指令から 100 ms 後の刻みで fallback になります。リセットの後は、古い epoch の指令を拒否します。`scripts/docs_figures/ros2.py expiry` で作成（[ros2.ja.md](ros2.ja.md) §5 と同じ図）。*

## センサー

`SensorFrame` はname、stamp、frame_id、encoding、shape、dtype、device、payloadを保持する。

小さなセンサー（v0.3.0。`coaria.core.sensors`）: payload は float の tuple、shape (n,)、dtype float64、device cpu。

| type | encoding | payload |
|---|---|---|
| gnss | `coaria/gnss-0.1` | 緯度 deg、経度 deg、高さ m、fix（0〜3）、共分散の対角（E, N, U）。方位・速度は出さない（任意の別の種類、下の 2 行） |
| imu | `coaria/imu-0.1` | qx, qy, qz, qw（無効は 0,0,0,0）、角速度 rad/s、比力 m/s²（静止で z ≈ +9.81） |
| joint_encoder | `coaria/joint-0.1` | 角度 rad |
| wheel_speed | `coaria/speed-0.1` | 周速 m/s（前進が正） |
| gnss_heading（任意） | `coaria/gnss-heading-0.1` | 2 アンテナの基線の yaw rad（ENU、東が 0、反時計回りが正）、pitch rad（REP-103）、それぞれの分散。roll なし |
| gnss_velocity（任意） | `coaria/gnss-velocity-0.1` | アンテナの点の速度 v_e, v_n, v_u m/s（map の ENU の軸）、それぞれの分散 |
| track_speed（履帯の建機） | `coaria/track-speed-0.1` | 履帯（left / right）の周速 m/s（前進が正。ローラーの角速度 × 半径、滑りなし） |

- `stamp` は**取得時刻**。値は宣言した遅れ（tick に量子化）の後に出る。
- 欠測はフレームを出さないことで表し、数える。ゼロ埋めしない。
- 周期・遅れ・雑音・取付位置はすべて暫定の例で、実機の値ではない。
- センサーセットは機械の種類（`SensorSuite.machine`、既定 `wheel_loader`）の論理リンク・関節で取付を書く。cad_backhoe、cad_backhoe20、cad_dozer、cad_truck は URDF の名前（`coaria.machines.site_machine_io`）で、プロファイルなしに `SensorSuiteBackend` で関節レベルの指令に足す。動力学的な型・運動学的な型の両方。
- `INTERFACE_VERSION` 0.4.0。

LiDAR（ROS 2、暫定）: `/<m>/sensors/lidar/<name>`、`sensor_msgs/PointCloud2`、x y z intensity の float32（16 バイト/点、height 1、並びなし）、既定 10 Hz、`frame_id = lidar_<name>`、stamp = スキャンを撃った刻みの取得時刻、`frame_info` に epoch ごとの sequence。既定では地表だけを見る。T0 の高さ場に、粒子のパッチがあるときは粒子の代理の高さ場を重ねたもの（`display_height`、[granular_entities.ja.md](granular_entities.ja.md) §3.4）と、グリッドの外の平らな地面。Backend の口は `enable_lidar_drain` / `drain_lidar` / `flush_lidar` / `lidar_extrinsics`（`SensorFrame`、encoding `xyzi_f32`、(M, 4) float32）で、`observe().sensors` には入れない。名前を付けた機械の場面（`MachineScene`）では、点群とセンサーセットの値を、その機械の `Observation` の `sensors` に 1 回ずつ入れ、ROS の `frame_id` は `<名前>/<frame>` とする。ring・点ごとの時刻は opt-in（`--lidar-fields xyzirt` / `lidar_fields="xyzirt"`、暫定）: Velodyne 風に x y z intensity の後ろに `ring`（uint16、オフセット 16、パターンのチャンネル番号）と `time`（float32、オフセット 18、stamp からの秒 = 方位 / 360° × 1 / lidar_hz。スキャン全体は 1 つの姿勢なのでモーションスキューはない）、22 バイト/点。Backend の口は encoding `xyzirt_f32`、(M, 6) float32（ring は整数値の float32）。既定は `xyzi` のまま。地形のほかの物体は opt-in（`--lidar-objects scene|all` / `lidar_objects`）: トラック（表示用のメッシュと積荷）、剛体の粒（球）、`all` で自分の機械のリンク。機械とトラックは、描画と同じ表示用（visual）の三角形メッシュに当てる。物体の姿勢は描くためだけに使い、Observation には入れない。既定は `off`（地形だけ、出力は同じ）。並びのある点群は連携先（実機側）と合意するまで入れない。

### ポリシー用カメラ（ego、暫定）

VLA などのポリシーに入れる、機械に固定した前向きのカメラ。実機に後付けするカメラと同じ扱いにする。

- 名前: `SensorFrame.name = "camera_ego"`、`frame_id = "camera_ego_optical"`（REP-103 の光学フレーム: z 前、x 右、y 下）。複数台デモ（`genesis_fleet`）は `ego_excavator`、`ego_loader`、`ego_truck_a`、`ego_truck_b`。名前を付けた機械の場面（`MachineScene`）ではカメラ名が `ego_<名前>` で、その機械の `Observation` に `camera_ego` として画像が入る。
- 取付: 機械のフレームに固定した外部パラメータ（`coaria.robots.camera_mounts.EGO_MOUNTS`、親フレーム・xyz・rpy）。作業機を追わない。親フレームと一緒にヨー・ピッチ・ロールし、バックホウ（油圧ショベル）では旋回にも付いて回る。
  - ホイールローダー: 後車体（`base`、後軸の中心）。キャブは後車体にあるので、運転席・後付けカメラの視点になる。操舵するとバケットが画像の中で横に動く。
  - 油圧ショベル: 上部旋回体（`spec.extra["body_link"]`）。
  - ブルドーザー・ダンプ: 車体（`base`）。
  - 値はキャブの屋根の前端のすぐ前（ガラスの外。cad_dozer だけはブレードが見えるようにボンネットの前端）で、メッシュの範囲と画像から決めた暫定値。実機の取付とは合わせていない。設定の `ego_mount`（`CameraMount` か dict）で置き換えられる（実機で校正した外部パラメータを入れる想定）。手元の機械モデル（配布しないモデル）には取付がなく、`ego` を指定すると `ValueError`。
- 内部パラメータ: 解像度は `camera_res`（既定 640×360）、垂直の視野角は取付ごとの `vfov_deg`（55〜75°）。どちらも実行中は変えない。ピンホールの $K$ は $f = (h/2)/\tan(\mathrm{vfov}/2)$、$c = (w/2, h/2)$（`coaria.rendering.ego_camera.pinhole_K`）。レンズの歪みは `render_randomize` のときだけ足し、そのパラメータは報告する。
- 周期: `camera_hz`（既定 20 Hz）。`stamp` は描画した時刻（取得時刻）。site のシーン（`SiteSimulator`）と複数台デモ（`FleetSimulator`）は `SensorFrame` を出さず、`frames[name]` と同じ名前の `frame_stamps[name]`（模擬時間の整数 ns）に取得時刻を持つ。非同期の描画では 1 周期前の時刻のまま届く。
- データ: `rgb8`、HWC、uint8、CPU。
- Ground Truth を入れない: カメラの世界での姿勢は Observation に入れない。入れるのは静的な外部パラメータだけで、これは実機でも校正で得られる。画像にデバッグ用の印（真値の点・矢印）は描かない。
- 版: ego カメラは `Observation`・`SensorFrame` の既存の型と名前で表す。`INTERFACE_VERSION` は 0.4.0 のまま。machine_io のセンサー一式（`configs/machine_io/suites/`）には宣言しない（画像は machine_io を通らない。宣言すると「未対応」の数とスイートのハッシュが変わる）。LeRobot のデータセットには `coaria.adapters.lerobot` の記録で入る。
- ROS 2（暫定、opt-in の `--cameras`）: `/<m>/sensors/camera/<cam>/image_raw`（`sensor_msgs/Image`、rgb8）、`camera_info`（`sensor_msgs/CameraInfo`、上の $K$、歪みなし）、`frame_info`（`coaria_io_msgs/SensorFrameInfo`: epoch と、epoch ごとに 0 から数える sequence）。3 つとも header.stamp = 取得時刻、frame_id = `camera_<cam>_optical`。直接経路と同じ `SensorFrame` から作る（lockstep では、同じ時刻の画像は直接経路と画素まで同じ）。画像はゼロコピーではない（ROS のメッセージへ 1 回コピーし、rclpy がシリアライズする）。
  - 機械に固定したカメラ（`ego`）の取付は、`--publish-tf-static` で `/tf_static` に `rear_body` → `camera_ego_optical` として出す（実機でも校正で得られる静的な外部パラメータ。センサー一式の取付と同じ 1 通のメッセージ）。世界に固定・追従するプリセット（`side`、`chase` など）には出さない（その姿勢は Ground Truth になる）ので、その frame_id は解決できない。
  - lockstep では画像を失わない。非同期の描画では画像が 1 回の描画の分遅れて届くので、リセットと停止のときは描画中の画像を待ち、その epoch のまま出してから、同じ時刻の同期の印をもう一度出す。
- 全フレームの受け渡し: `observe()` はカメラごとに最新の 1 枚だけ。複数 tick の `step` の途中の画像も要るときは、Backend の `enable_frame_drain(maxlen)` / `drain_frames()` で、取得の順にすべて受け取る（有界、あふれは数える）。受け取った配列は受け取った側のもの（Backend は二度と書かない）。
- 深度画像（暫定、opt-in の `depth_cameras` / `--depth-cameras`、既定なし）: `drain_frames()` で色のフレームの直後に、同じ名前（`camera_<cam>`）・同じ stamp・同じ frame_id の `SensorFrame`（encoding `32FC1`、(h, w) float32、m）を渡す。値は光軸方向の距離（z、REP-118）で、光線の長さではない。何も描かれていない画素（遠方の面 600 m まで何もない）は +inf（NaN は使わない）。カメラモデル（雑音・ぼけ・JPEG など）を通さない、ラスタライズした形そのもの。`observe().sensors` には入れない。ROS 2 は `/<m>/sensors/camera/<cam>/depth`（`sensor_msgs/Image` 32FC1）で、header・`camera_info`・`frame_info` は同じカメラの `image_raw` のものと同じ（1 枚ごとに 1 回）。ラスタライザーで supersample 1 のときだけ（レイトレーサーと supersample は拒否）。

## リセット（ROS 2、暫定）

`/<m>/reset`（`coaria_msgs/srv/Reset`: `int64 seed` → `bool success`、`string message`、`uint32 epoch`、`MachineFeedback feedback`）。tick の境目で Backend をリセットし、模擬時刻を 0、epoch を +1 にする。待っている指令（realtime の枠、lockstep の FIFO）と古い epoch の画像は捨てて数える。リセットの後は、古い epoch の指令は拒否される（上の「時刻・期限」）。lockstep の指令のトピックは今の epoch に結び付け、ほかの epoch の指令は届いたときに拒否し、その sequence は `step` の `wait_sequence` を満たさない（sequence は新しい epoch で 0 からやり直せる）。`/clock` は 0 に戻る。SimulationBackend の reset であり、実機には要求しない。複数の機械の場面を載せるブリッジでは、全機械に 1 つのリセット `/sim/reset`（`coaria_msgs/srv/SceneReset`）で、規則は同じ（[ros2.ja.md](ros2.ja.md) §20）。

以下は画像・点群などの大きなデータについての方針（未実装）。CPU/GPUの不必要な変換はしない。現コードはdescriptorのみで、バッファ所有権、lease、CUDA event、時刻同期は未実装。実装前に整合性と再利用条件を確定する。

ROS REP-103準拠を基本とする。baseはx前、y左、z上。カメラ光学フレームはz前、x右、y下。Quaternionはxyzw（導入時に明記）。GNSS/IMU/LiDAR/カメラの外部パラメータは実機に合わせる。画像RGB uint8 HWC、LiDAR XYZ(+強度) float32の候補。実機のscan formatやリング/点時刻は別途合意。データ欠損と不正値は明示し、ゼロ埋めで隠さない。Ground Truth（正確な土量、地形、真値姿勢）はPolicy用Observationから分離。

## 互換性の検証

契約の版を記録し、異なる版を暗黙変換しない。同じ観測名、単位、配列順、Action意味、時刻、制御周期、センサーの可用性を検証。

## 用語集

コードと文書で使う名前と用語。1 つ目の表は契約 0.4.0 で変えた名前、2 つ目の表は読み違えやすい用語の定義。

### 契約 0.4.0 で変えた名前

契約 0.4.0 で決めた名前（描画の設定、実行スクリプトの `--machine`、ROS ブリッジの `--motion` は 0.4.x の間に変えた）。新しい名前が正で、2 列目の古い名前は非推奨の別名としていまも受け付ける（CLI: 読み替えて警告を 1 行出す。Python: `DeprecationWarning`。YAML / TOML: どちらのキーでもよく、両方あれば誤り。report.json / CSV を読む側: 両方を読む）。記録済みのデータ（`docs/bench/`、記録済みの report.json）は書いたときの名前のまま。別名は 0.4 の次の契約の版で外す。

| 名前 | 古い名前（いまも受け付ける） | 意味 | 使う所 |
|---|---|---|---|
| 運動モデル: `--motion kinematic\|dynamic`。運動学的な型 / 動力学的な型（kinematic / dynamic variant） | `--dynamics kinematic\|physical`（`physical` は `dynamic`）。ROS ブリッジ、`shm_host`、ROS のベンチマークの `--site-motion`・`--site-dynamics`（`physical` は `dynamic`。ホイールローダー以外の機械だけに効く。ホイールローダーでは無視し、その旨を表示する）。設定の `dynamics`、`site_motion`・`site_dynamics`（`BridgeConfig.site_motion`、`make_backend(site_motion=...)`）。report の `dynamics`・`physical` | 機械の動かし方。運動学的な型は指令から姿勢を直接決める（力なし）。動力学的な型は Genesis が力・トルクから剛体として解く。両方を持つ機械は、運動学的な型と動力学的な型を持つという | `run_dig.py`、`run_truck_loading.py`、`run_site.py`、`run_fleet.py`、`viz_lidar.py`（`--motion`）。ROS ブリッジ、`shm_host`、ROS のベンチマーク（どの機械も `--motion`。省くと機械ごとの既定: `dynamic`。ホイールローダーはブリッジではこれだけ。動力学的な型のない機械パッケージは `kinematic`）。`GenesisWLConfig`・`SiteConfig`・`FleetConfig.motion`、`BridgeConfig.motion`、`make_backend(motion=...)`。report.json の `motion`・`dynamic_summary`。デモのマニフェストの `[motion.*]` |
| 実行スクリプトの機械: `--machine` | `--model`（`run_dig.py`、`run_truck_loading.py`、`measure_machine_response.py`、`granular_probe_wl.py`）。report.json の `model`（同じ値をいまも書く） | 実行スクリプトが動かす機械。ROS ブリッジは `--model`（機械）と `--machine`（トピックの名前空間）のまま | `run_dig.py`、`run_truck_loading.py`、`run_site.py`、`measure_machine_response.py`、`granular_probe_wl.py`（`--machine`）。`calibrate_dig_boom.py`・`calibrate_bucket_kinematics.py` の位置引数 `machine`。report.json の `machine` |
| 低レベル制御器（controller） | `encoder`（`EncoderSpec`、`CommandEncoder`、プロファイルのキー `encoder:`、`encoder_node`、`<ns>/encoder_status`） | 機械の入出力で INTENT を RAW の指令に変える部品。単に「エンコーダ」と言えばセンサー（`joint_encoder`）を指す。Protocol のメソッド `encode()` と `EncodeInfo` は名前を変えない | `coaria.machine_io.controllers`、`ControllerSpec`、`ActuationProfile.controller`、プロファイルの形式 0.2 の `controller:`、ROS の `controller_node`、`<ns>/controller_status` |
| `state_source`: `ideal` / `measured` | `privileged`（= `ideal`） | `ideal`: 実機でも測れる量についての、雑音のないシミュレータの値（シミュレーションだけ）。`measured`: 機械が報告する値だけ（プロファイルの遅れ・雑音・分解能を通した RAW の出力）。**真値（Ground Truth）**: 実機では測れない量（土量、地形、荷台の荷、刃先の位置、真の姿勢）。`Observation` には入れず、評価用の `ground_truth()` / `SiteGroundTruth` だけに出す。コメントの「privileged data / taps」は、いまも「シミュレーションだけで得られる」の意味 | `Capabilities.state_source`（上の「観測の値の出どころ」） |
| 機種の種類 `dump_truck` | `carrier`（`CarrierScenario`、`CarrierLoadPolicy`、「crawler carrier」） | 車輪のダンプトラック（`cad_truck`） | `SiteMachineSpec.kind`、粒のプロファイルの `machines:` のキー、`DumpTruckScenario`、`DumpTruckLoadPolicy` |
| 粒、粒プール（剛体粒プール、grains / grain pool） | rocks（`--rocks`、`--show-parked-rocks`、`RockPool`、`rock_pool`、`rock_spawn_rate`、`rock_cut_fraction`、`rock_settle_time`、`rock_bucket_max`、`hide_parked_rocks`。report の `rock_pool`・`rock_stats`・`timing_s.rocks`） | 材料の塊を運ぶ Genesis の剛体の球（すべての材料） | `--grains`、`--show-parked-grains`、`GrainPool`、`grain_pool`、`grain_*`、`hide_parked_grains`。report.json の `grain_pool_size`・`grain_stats`・`timing_s.grains` |
| 表示用の石: `display_stone_diameter` | `Material.rock_diameter` | 地表と積荷に描く、表示だけの石の大きさ（min, max。物理なし、粒プールとは無関係） | `Material`（地形の材料） |
| ブリッジの描画の方式 `auto` | `async` | ROS ブリッジの `--render-mode` の既定。ホイールローダーは描画のワーカーのプロセスで描き、cad_backhoe・cad_backhoe20・cad_dozer・cad_truck は realtime なら `split`、lockstep・直接なら遅らせた読み戻し（deferred）。ブリッジの値だけで、`run_*.py --render async`（描画のワーカー）は名前を変えない | ROS ブリッジの `--render-mode`、`BridgeConfig.render_mode`、ROS のベンチマーク |
| 描画の設定: `--renderer rasterizer\|raytracer\|nyx` × `--quality fast\|balanced\|camera` | `--quality photo`（= `--quality camera`）、`--quality raytrace`（= `--renderer raytracer --quality camera`）。`render_quality` とブリッジの `--render-quality` の同じ値 | renderer は描画の方式（rasterizer: 実時間。raytracer: LuisaRender のパストレース、オフライン。nyx: Nyx のパストレース、実験的）、quality は見た目（`camera`: カメラ風の後処理）。レイトレーサーの見た目は `camera` だけ、nyx は `balanced` と `camera` で、見た目を省くと描画の方式の既定（`fast`・`camera`・`balanced`）になる。デモのセル ID と RTF の表はセル名 `photo`・`raytrace` のまま | `run_dig.py`・`run_truck_loading.py`・`run_site.py`・`run_fleet.py`（`--renderer`、`--quality`）、ROS ブリッジ（`--renderer`、`--render-quality`）、`GenesisWLConfig`・`SiteConfig`・`FleetConfig`・`BridgeConfig` の `renderer`・`render_quality`、`coaria.rendering.render_quality`、report.json の `renderer`・`quality` |

### 用語

| 用語 | 意味 | 取り違えやすいもの |
|---|---|---|
| エンコーダ（encoder）/ 制御器（controller） | encoder だけなら、関節の角度や速度を測るセンサーを指す（`joint_encoder`、`articulation_encoder`）。機械の入出力で INTENT から RAW を作る部品は制御器（controller、上の表） | `--camera-encoder`（画像の圧縮） |
| 正解値（ground truth）/ 理想値（ideal）/ 計測値（measured） | 正解値: 実機では測れないシミュレータの正確な量（姿勢、地形、土量、積載）。`Observation` には入れない。理想値（`state_source="ideal"`）: 実機でも測れる量の、雑音のない値。計測値（`"measured"`）: 機械が出す値だけ（プロファイルの遅れ・雑音・分解能を通す） | コメントの「privileged」は「シミュレーションでだけ得られる」の意味 |
| 粒、粒プール（grain）/ 岩（rock）/ 表示用の石 | 粒: 剛体粒プールの剛体 1 個（土塊、砕石の粒、岩。全材料）。岩: 材料 `coarse_rock`。粒のフラグの旧名にも使っていた。表示用の石: 描くだけで物理なし | – |
| 時刻領域（`ClockDomain`、`Stamp.domain`） | stamp が属する時計: `SIM` / `ROS` / `REPLAY` / `STEADY`。指令と観測は同じ時刻領域と epoch の中でだけ比べる（上の「時刻・期限」）。ROS 2 との大まかな対応（暫定、コードでは確かめない）: `SIM` = シミュレーション時刻（`/clock` で進む ROS time、`use_sim_time`）、`ROS` = ROS time（`RCL_ROS_TIME`）、`REPLAY` = 再生した記録の時刻、`STEADY` = 単調な時計（`RCL_STEADY_TIME`）（`core/contracts.py`、`validate_command`） | – |
| tick（物理ステップ）/ 制御ステップ / カメラ周期 | tick = 物理ステップ 1 回、10 ms（100 Hz、Genesis の substep 2）。制御ステップ = `step()` の呼び出し 1 回、5 tick（20 Hz）。指令・地形の更新・カメラの周期。`--render sync` / `deferred` は制御ステップの中でカメラ周期ごとに描画する（毎 tick ではない） | – |
| 運動モデル: 運動学的な型（kinematic）/ 動力学的な型（dynamic） | 運動学的な型: 指令から姿勢を計算して直接書き込む（力なし）。動力学的な型: Genesis が力とトルクのもとで機械を剛体として解く。運動学も動力学も運動の記述のしかたで、どちらかが「物理」というわけではない | – |
| 型（variant） | 同じ場面の同じ機械モデルの、運動学的な型と動力学的な型 | リリースの版、モデルの改訂、契約の版 |
| セル（cell） | (1) T0 の格子のセル。`--cell` はその大きさ（m）。(2) `configs/demos/manifest.toml` の撮影の 1 項目（`[[cell]]`、cell id）。表の中では「同じセル」ではなく「同じ条件」と書く | – |
| 体積台帳（かさ体積） | T0 の、かさ（ゆるんだ状態）の体積 m³ の収支（`ground_volume`、`payload_volume`、`dynamic_volume`）。まだ掘られていない固い土は、掘ってゆるくなった後の体積で数える。質量はかさ密度を通してだけ決まる | 質量収支 |
| 堆積の間隙率（`GrainSpec.porosity`） | 粒が代表する堆積の、粒どうしのすき間の割合。台帳での粒 1 個のかさ体積 = 凸包の体積 / (1 − porosity) | 粒の内部の間隙率 |
| 粘着 / 粘性減衰率 | 剛体粒プール（土砂）の粒の結合。粘着 [Pa] は粒をつなぎ、粘性減衰率 [1/s] は相対運動を減衰させる（粘性減衰）。`--grain-cohesion` は両方の倍率 | 流体の粘性 |
| ego カメラ | 機械のフレームに固定した前向きのカメラ。上位の制御の入力 | プリセット `front`（斜め前の、世界に固定した視点） |
| 読み戻しの遅延（deferred readback、`--render deferred`） | 制御ステップの中で描画し、次のカメラ周期に読み戻す（1 周期遅れ、取得時刻つき） | deferred shading（照明計算の手法） |
| 画像の後処理（`CameraModel`、`--randomize-camera`） | 描画の後のカメラ風の処理（露出、ホワイトバランス、レンズ、雑音、JPEG。深度からの空とかすみ）。`--randomize-camera` はこのパラメータだけを変える | 投影モデル（内部パラメータ）、カメラの姿勢・画角のランダム化 |
| バックホウ（油圧ショベル、excavator） | 油圧ショベル。モデル ID は `backhoe` のまま（`cad_backhoe`、`cad_backhoe20`） | バックホーローダー（backhoe loader） |
| ホイールローダーの段階 | 接近、押し込み（crowd）、巻き込み（curl）、後退、放土（dump） | – |
| 押土（blade load） | ブルドーザーのブレードの前に押される土 | 盛土（築堤） |
| ダンプトラックの荷台 | ダンプトラックの傾く荷箱（積荷は `VesselLoad`） | – |
| 連携先（real-machine integrator） | COARIA を実機につなぎ、契約を合意する相手（実機側） | 数値積分器（integrator） |
| メンテナー（maintainer） | このリポジトリを保守する人（公開の文書での呼び方） | – |
