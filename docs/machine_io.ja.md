# Machine I/O: アルゴリズムと機械の間の入出力契約（暫定）

[English](machine_io.md) | 日本語

この文書は、COARIA で「アルゴリズムから機械への指令」と「機械からアルゴリズムへのセンサー値」を、機械ごとのファイル（プロファイルとセンサーセット）で固定する方法を説明する。

> **暫定**: ここに出てくる数値（曲線、周期、遅れ、雑音、取付位置）はすべて例であり、どの実機のデータでもない。`wl_*_example` は汎用のホイールローダーを想定した構成の例で、どの製品の仕様でもない。連携先（実機側）と合意するまで固定しない。
>
> **範囲**: COARIA はシミュレーション側と、変換器（低レベル制御器（controller）。意図 → RAW）を提供する。機械のドライバ（シリアル、CAN、PWM の出力）は含まない。§10 で接続口（`RawCommandSink`）を示す。期限切れ時の fallback はシミュレーションの約束。

状態: 暫定。**実装済み**: Core（プロファイル・センサーセットのファイル §4, §5、較正、低レベル制御器、ActuatorModel、CAN の例の符号化、センサーのモデル、`MachineIoBackend`、直接経路と GNSS のサンプル §8、`check` コマンド）、Genesis の `sensor_taps()`、ROS 2 の部分（§7: SIM ブリッジのプロファイル動作、制御器ノード、サンプルノード、`coaria_io_msgs`）、Docker（`coaria:ros2-mio`、手元の機械モデルの opt-in の重ね合わせ §11）。Mock と Genesis の cad_wl（§4.6）で確認した。**無いもの**: 実機の指令の型への中継、油圧ショベルなど、ほかの機械の RAW プロファイル（関節レベルの指令とセンサーセットは §4.8）、手元の機械モデルでの実行（opt-in の仕組みだけ確認済み）。

> **関節レベルの指令**: 自分の信号を ROS 2 で受け、COARIA の駆動モデルを通さずに Genesis の関節（車輪を含む）へ直接の指令に変える形もある。変換は開発者が差し替える（[ros2.ja.md](ros2.ja.md) §16、`coaria.joint_io`）。この文書のプロファイル（RAW → 正規化入力 → 駆動モデル）とは別の経路で、同時には使えない。

> **自分の機械の制御の入出力を書く**: プロファイル、関節の指令の変換、外部トピックの対応表のどれを選ぶかは [extending/control_io.ja.md](extending/control_io.ja.md) にある。

## 目次

<!-- toc:start -->
- [1. 全体の形](#1-全体の形)
- [2. 三つの層と種類](#2-三つの層と種類)
- [3. 意図のスキーマ `wheel_loader_intent/0.1`（暫定）](#3-意図のスキーマ-wheel_loader_intent01暫定)
- [4. プロファイルのファイル（`configs/machine_io/profiles/*.yaml`）](#4-プロファイルのファイルconfigsmachine_ioprofilesyaml)
  - [4.1 `ecu` の例（`wl_ecu_example.yaml`、弁の PWM デューティ % と J1939 のアクセル %）](#41-ecu-の例wl_ecu_exampleyaml弁の-pwm-デューティ--と-j1939-のアクセル-)
  - [4.2 `joint_rate` の例（`wl_joint_rate_example.yaml`、角速度入力）](#42-joint_rate-の例wl_joint_rate_exampleyaml角速度入力)
  - [4.3 `cab_lever` の例（`wl_cab_lever_example.yaml`、レバーの操作量）](#43-cab_lever-の例wl_cab_lever_exampleyamlレバーの操作量)
  - [4.4 既定（`cad_wl_canonical.yaml`）](#44-既定cad_wl_canonicalyaml)
  - [4.5 公開の CAD ホイールローダー（`cad_wl_canonical.yaml` と `cad_wl_basic.yaml`）](#45-公開の-cad-ホイールローダーcad_wl_canonicalyaml-と-cad_wl_basicyaml)
  - [4.6 cad_wl の Genesis での確認](#46-cad_wl-の-genesis-での確認)
  - [4.7 任意の GNSS の方位・速度（`cad_wl_gnss_heading.yaml`）](#47-任意の-gnss-の方位速度cad_wl_gnss_headingyaml)
  - [4.8 関節レベルの指令のセンサーセット（`cad_backhoe_basic` など）](#48-関節レベルの指令のセンサーセットcad_backhoe_basic-など)
- [5. センサーセットのファイル（`configs/machine_io/suites/*.yaml`）](#5-センサーセットのファイルconfigsmachine_iosuitesyaml)
- [6. 時刻・期限・epoch](#6-時刻期限epoch)
- [7. ROS 2 のトピック](#7-ros-2-のトピック)
  - [7.1 ノードと起動のしかた](#71-ノードと起動のしかた)
  - [7.2 Docker](#72-docker)
  - [7.3 実機のスタックのトピック名へのリマップ（opt-in、暫定）](#73-実機のスタックのトピック名へのリマップopt-in暫定)
- [8. 直接経路（ROS なし）](#8-直接経路ros-なし)
- [9. 自分の機械のプロファイルを足す](#9-自分の機械のプロファイルを足す)
- [10. 実機のドライバのつなぎ方（実装しない）](#10-実機のドライバのつなぎ方実装しない)
- [11. 手元の機械モデルの opt-in（配布しないモデル）](#11-手元の機械モデルの-opt-in配布しないモデル)
- [12. 対象外](#12-対象外)
- [13. E2E の計測（cad_wl、暫定のパラメータ、1 回ずつ）](#13-e2e-の計測cad_wl暫定のパラメータ1-回ずつ)
  - [13.1 手元の機械モデル（配布しない）](#131-手元の機械モデル配布しない)
- [14. Genesis の IMU の加速度の性質（cad_wl、1 回）](#14-genesis-の-imu-の加速度の性質cad_wl1-回)
<!-- toc:end -->

## 1. 全体の形

```mermaid
flowchart LR
  subgraph ALG["アルゴリズム側（利用者のコード。実機でも同じ形で使える）"]
    PP["経路追従 / 計画<br/>（速度・旋回速度・作業装置の速度）"]
    LOC["自己位置推定など<br/>（利用者のアルゴリズム）"]
    ENC["CommandController<br/>（プロファイル固有）"]
    PP -- "INTENT<br/>wheel_loader_intent/0.1" --> ENC
    LOC --> PP
  end
  ENC == "RAW（固定する契約）<br/>例 wl_ecu_example/0.2: %・enum" ==> RX
  subgraph SIM["機械側: COARIA シミュレーション"]
    RX["受信と検証<br/>期限切れ → RAW の fallback"]
    ACT["ActuatorModel<br/>遅れ・一次遅れ・較正"]
    DRV["WheelLoaderDrive<br/>エンジン・油圧・走行"]
    PHY["Genesis / Mock"]
    SMP["SensorSampler<br/>（センサーセット）"]
    RX --> ACT -- "CANONICAL<br/>wheel_loader/0.1" --> DRV --> PHY
    PHY -- "sensor_taps（特権、外に出さない）" --> SMP
  end
  SMP == "センサー値（固定する契約）<br/>GNSS ×2, IMU, 関節のエンコーダ, 車輪速" ==> LOC
  RX -- "MachineFeedback（RAW の出力だけ）" --> ENC
  ENC -. "実機（実装しない）: 利用者のドライバ → シリアル / CAN / PWM" .-> REAL["実機"]
```

ASCII で書くと:

```
[経路追従] --INTENT--> [CommandController] ==RAW==> [検証 → ActuatorModel → WheelLoaderDrive → Genesis]
                              ^                                         |
                              |                MachineFeedback(RAW出力) |  sensor_taps（特権）
                              +-----------------------------------------+       |
[自己位置推定] <==センサー値（GNSS, IMU, 関節のエンコーダ, 車輪速）== [SensorSampler] <-+
```

固定するのは **太線の二つ**:

1. **RAW スキーマ**: 実機が受け付ける入力の形式（チャネル名、単位、範囲、中立値、fallback）。
2. **センサーセット**: シミュレーションが返す、あらかじめ定義したセンサー（種類、取付位置、周期、遅れ、雑音、メッセージ）。

意図（INTENT）と低レベル制御器（controller。意図 → RAW）は COARIA が用意する参照の層。制御器の代わりに自分のコードで RAW を直接出してもよい。

用語: 単に「エンコーダ」と言えばセンサー（`joint_encoder`。関節の角度）を指す。意図 → RAW の部品は低レベル制御器（controller）と呼ぶ（非推奨の別名（契約 0.4.x の間）: `encoder`。§4 の `encoder:` キー、§7 の `encoder_status`・`encoder_node`）。

## 2. 三つの層と種類

| 層 | スキーマの役割 | 例 | 誰が作る |
|---|---|---|---|
| 意図 | `intent` | `wheel_loader_intent/0.1`（車速 m/s、ヨーレート rad/s、ブーム・バケットの角速度 rad/s） | 経路追従・計画 |
| 生指令 | `raw` | `wl_ecu_example/0.2`（弁のデューティ %、ペダル %、FNR） | 低レベル制御器（または利用者自身のコード） |
| 正規化入力 | `canonical` | `wheel_loader/0.1`（機械レベルの指令のレバー・ペダル量） | シミュレーション内部（ActuatorModel） |

どの層も同じ型 `MachineCommand`（stamp、排他的な期限、epoch、厳密に増える sequence、名前と値）で運ぶ。範囲外・非有限・許されない離散値は**拒否**し、丸めない。

プロファイルの種類（`kind`）:

| kind | 実機の入力形式 | RAW の例 | シミュレーション側のモデル |
|---|---|---|---|
| `ecu` | 車両の ECU（電子制御ユニット。エンジン・変速機・油圧を電気信号で制御する、機械に載ったコンピュータ） への電気信号（PWM のデューティ、電圧、電流）や、J1939 のペダル位置のような ECU の値。CAN はエンコーディングとして付けられる | `steer_valve` %、`accel_pedal_pct` %、`fnr` enum | 較正（曲線）＋むだ時間・一次遅れ・速度制限 |
| `joint_rate` | 関節の角速度・走行速度を受ける機械（機械側に低レベル制御器がある） | `articulation_rate` rad/s、`travel_speed` m/s | 機械の低レベル制御器（速度の追従）のモデル |
| `cab_lever` | 操縦席のレバー・ペダルを機械的に動かすレトロフィット | `steer_lever` deg、`brake_pedal` deg | レトロフィットのアクチュエータ（遅れ・バックラッシ）＋リンク機構 |

## 3. 意図のスキーマ `wheel_loader_intent/0.1`（暫定）

| チャネル | 単位 | 範囲 | 中立 | 意味 |
|---|---|---|---|---|
| `vehicle_velocity` | m/s | -15〜15 | 0 | 前進が正 |
| `yaw_rate` | rad/s | -2〜2 | 0 | 後車体（基準の車体）のヨーレート。左回り（CCW）が正。`cmd_vel` の `angular.z` と同じ |
| `boom_velocity` | rad/s | -1.5〜1.5 | 0 | 上げが正 |
| `bucket_velocity` | rad/s | -2〜2 | 0 | 巻き込み（チルトバック）が正 |

- fallback は全部 0（＝保持: 停止してブレーキ、屈曲と作業装置は保持）。
- 屈曲角の目標は、曲率 κ = ω / v から屈曲式の幾何（後車軸→ヒンジ、ヒンジ→前車軸）で求める。|v| < `v_eps` のときは前の目標を保つ（`twist_to_articulation` と同じ）。屈曲角は ±40°（`ARTICULATION_LIMIT_RAD`）で制限する。
- 作業装置の位置の目標は、アルゴリズム側で `position_rate` を使って角速度にする（ROS の便宜の入口では、関節のエンコーダの値を使って制御器ノードが行う。§7）。

## 4. プロファイルのファイル（`configs/machine_io/profiles/*.yaml`）

共通の規則:

- 未知のキーはエラー。数値の単位はキー名か `unit` で明示する。
- ファイル形式は `coaria.machine_io.profile/0.2` で、意図 → RAW の節は `controller:`。非推奨の別名（契約 0.4.x の間）: 形式 `0.1` のファイルと、`controller:` の別名のキー `encoder:`（どちらの形式でも警告を出して受け付ける。1 つのファイルに両方あるとエラー）。
- `raw.inputs` の中立値と fallback は範囲内、`calibration` の `maps_to` は正規化スキーマに存在し、正規化スキーマの全入力が RAW のチャネルか `constants` で覆われていること。
- 曲線 `curve` は `[[raw, fraction], ...]` の区分線形の表で、raw は狭義増加、fraction は単調（増加または減少）。平らな区間（同じ fraction が続く）が不感帯で、逆写像（fraction → raw）はその区間の中点を返す。表の外の raw は端の fraction になる（シミュレーション側。受信の範囲検査は別）。
- 指紋 `sha256` は、読み込んで正規化した内容（キーの順を揃えた JSON）から計算する。ROS では `<ns>/machine_io/info` で配り、低レベル制御器とシミュレーションで一致しないと動かない。
- `${ENV}` の展開は `identified.path` だけで行う。変数が未設定ならエラー（黙って仮の値で動かさない。仮の値で動かすなら `path: null`）。同定値のファイルはリポジトリの外か、gitignore した `configs/local/` の下だけから読む（リポジトリのほかの場所はエラー。誤って commit しないため）。同定値のファイルに書けるのは `actuators:` だけ（同じ形で上書き。他のキーはエラー）。読み込みのエラーはキーの名前だけを示し、同定値の数値は表示しない。
- `raw.outputs` の各出力に `noise_std`（報告 1 回ごとの標準偏差、同じ単位）、`quantum`（分解能）、`latency_s`（報告の遅れ。tick に丸める）を書ける。シミュレーションはこれを通して `feedback` に出す。**省略した出力は理想化した値**（シミュレーションの状態そのもの。真値と同じ質）になる。離散の出力（FNR の状態など）は `latency_s` だけ。`kind: canonical` では同じキーを `output_models:` に書く。同梱のプロファイルは、低レベル制御器が読む出力すべてに仮の値を付けている。
- `geometry` には `articulation_limit_deg`（意図 → 屈曲の目標の上限、既定 40 度。`from_model` のときは min(40 度, モデルの関節の止め) で、この値はそれを狭めることしかできない。§11）を足せる。
- `actuators` の `type` は、使う動特性を決める: `identity` は `deadtime_s`・`tau_s`・`rate_limit_per_s` を持たない、`deadtime` は `tau_s`・`rate_limit_per_s` を持たない（書くとエラー）。`joint_rate` は `default` の 1 つだけ（機械自身の低レベル制御器のモデル。チャネルごとの指定はエラー）。
- `controller:` に書けるキーは `type`、`tracker`、`feedback`、`saturation`、`resolution`、`articulation_kp`（joint_rate）、`sensor_timeout_s`（既定は 2 周期 = 100 ms。これより古いフィードバックしか無いと fallback）。プロファイルとセンサーセットを結びつけるとき、`sensor:` の出どころの各センサーについて「周期 + 遅れ + 1 tick < `sensor_timeout_s`」を確かめる（満たさないとエラー。黙って fallback し続けないため）。
- `actuators.signal_loss` は `null` だけ（ECU の信号断の振る舞いは未定。null 以外はエラー）。`servo_rate` の `speed_loop` は `tracker` だけ、`ff` は `valve_inverse` か `none`。
- `can` の `byte_order: big` は簡略化した並び（8 バイトを big endian の整数とみなし、`start_bit` はその最下位ビットから数える）で、DBC の Motorola の start bit の約束とは違う。実機の DBC とビット位置を照合すること。
- `kind: canonical`（`cad_wl_canonical`）には `raw`、`calibration`、`constants` を書かない。RAW のスキーマ ID は正規化スキーマと同じ `wheel_loader/0.1` になる（プロファイル ID とは別）。

### 4.1 `ecu` の例（`wl_ecu_example.yaml`、弁の PWM デューティ % と J1939 のアクセル %）

この例は特定の機械に対応しません。生指令の信号の形式は公開資料に従い、ほかの値（周期、アクチュエータの応答、ECU の報告の雑音、EEC2 以外の CAN フレーム）は例として作った値です。

例の出典:

- 弁のチャネル（`steer_valve`、`boom_valve`、`bucket_valve`）: Danfoss, "PVE Series 4 for PVG 32/100/120 and PVHC, Technical Information", BC152886484010en-000910, April 2020, 節 "PVE Control"。電気油圧のアクチュエータへの指令に二つの方法が書かれている: 電圧比 U<sub>S</sub>/U<sub>DC</sub>（中立 0.5、P→A 0.5〜0.25、P→B 0.5〜0.75）か、PWM のデューティ比（中立 50 %、A 25 %、B 75 %。PVEA/H/S/U では PWM の周波数 1 kHz より上を推奨）。例はデューティ比を % で使う。資料に不感帯の記述はないので、例にも不感帯はない。A 側・B 側のどちらを負にするかは、この例の約束。
- アクセル（`accel_pedal_pct`）: SAE J1939 SPN 91 "Accelerator Pedal Position 1"（EEC2、PGN 61443 = 0xF003）、0〜100 %、0.4 %/bit、オフセット 0、2 バイト目。公開の FMS-Standard description, version 02.00（2010-11-11）の記載による。
- ブレーキ（`brake_pct`、0〜100 %）、`fnr`、`parking` は、特定の出典のない一般的なチャネル。
- 文献: [references.ja.md](references.ja.md) の [14][15]。

```yaml
format: coaria.machine_io.profile/0.2     # ファイル形式の版
profile:
  id: wl_ecu_example                       # RAW スキーマの機械名。スキーマ ID は "wl_ecu_example/0.2"
  version: "0.2"
  kind: ecu                                # ecu | joint_rate | cab_lever
  canonical: wheel_loader/0.1              # シミュレーション内部の正規化スキーマ
  intent: wheel_loader_intent/0.1
  sensor_suite: wl_full_example/0.1        # configs/machine_io/suites/ の ID
  provisional: true                        # 実機のデータではない
  doc: "汎用ホイールローダの ECU 構成の例（公開資料の信号形式に基づく。特定の機械ではない）"
geometry:                                  # 意図 → 屈曲角の変換に使う
  from_model: cad_wl                       # 実行時にモデルから読む。または
  # rear_axle_to_hinge_m: 1.55             # 数値で与える（実機ではこちら。値は仮）
  # hinge_to_front_axle_m: 1.55
  # articulation_limit_deg: 40             # 屈曲の目標の上限（省略時 40 度）
timing:
  command_hz: 20                           # 100 を割り切ること
  ttl_periods: 3                           # 期限 = 3 周期 = 150 ms（1〜5）
intent:
  ttl_s: 0.3                               # 便宜の入口（Twist 等）の期限
  max_age_s: 0.2                           # stamp の許容窓（古さ）
  clock_skew_s: 0.01                       # stamp の許容窓（未来）
  accept_unstamped: false                  # stamp=0 を受信時刻で受けるか
  v_eps: 0.05                              # これより遅いと屈曲の目標を保持
  implement_position_kp: 2.0               # JointState の position を角速度にするゲイン
raw:
  inputs:                                  # この順が RAW の値の順
    # 弁: Danfoss PVE Series 4 の PWM 制御の例（デューティ比 %。中立 50、A 側 25、B 側 75）
    - {name: steer_valve,     unit: percent, lo: 0,  hi: 100, neutral: 50, doc: "ステア弁 PWM デューティ比"}
    - {name: boom_valve,      unit: percent, lo: 0,  hi: 100, neutral: 50}
    - {name: bucket_valve,    unit: percent, lo: 0,  hi: 100, neutral: 50}
    # アクセル: SAE J1939 SPN 91 Accelerator Pedal Position 1（0〜100 %、0.4 %/bit）
    - {name: accel_pedal_pct, unit: percent, lo: 0,  hi: 100, neutral: 0, doc: "アクセル開度（J1939 SPN 91）"}
    - {name: brake_pct,       unit: percent, lo: 0,  hi: 100, neutral: 0}
    - {name: fnr,             unit: enum,    lo: -1, hi: 1,   neutral: 0, discrete: [-1, 0, 1]}
    - {name: parking,         unit: bool,    lo: 0,  hi: 1,   neutral: 0, discrete: [0, 1]}
  outputs:                                 # ECU から読める量だけ（正規化スキーマの出力から選ぶ）
    # noise_std / quantum / latency_s: ECU が報告するときの雑音・分解能・遅れ（仮の値）。
    # 省略すると理想化した値（シミュレーションの状態そのもの）になる
    - {name: engine_speed,  from: engine_speed,  noise_std: 5.0,  quantum: 1.0,  latency_s: 0.02}
    - {name: vehicle_speed, from: vehicle_speed, noise_std: 0.02, quantum: 0.01, latency_s: 0.02}
    - {name: pump_pressure, from: pump_pressure, noise_std: 2.0,  quantum: 1.0,  latency_s: 0.02}
    - {name: fnr_state,     from: direction_state,     latency_s: 0.02}
    - {name: parking_state, from: parking_brake_state, latency_s: 0.02}
  fallback: {brake_pct: 100, fnr: 0}       # 期限切れ時（シミュレーションの約束）
calibration:                               # RAW ↔ 正規化（シミュレーションでは順、低レベル制御器では逆）
  # 弁は資料の 25 / 50 / 75 % をそのまま使う（不感帯なし）。A 側を負、B 側を正とした（例の約束）
  steer_valve:     {maps_to: steering,      curve: [[25, -1.0], [50, 0.0], [75, 1.0]]}
  boom_valve:      {maps_to: boom_lever,    curve: [[25, -1.0], [50, 0.0], [75, 1.0]]}
  bucket_valve:    {maps_to: bucket_lever,  curve: [[25, -1.0], [50, 0.0], [75, 1.0]]}
  accel_pedal_pct: {maps_to: accelerator,   curve: [[0, 0.0], [100, 1.0]]}
  brake_pct:       {maps_to: service_brake, curve: [[0, 0.0], [100, 1.0]]}
  fnr:             {maps_to: direction,     table: {-1: -1.0, 0: 0.0, 1: 1.0}}
  parking:         {maps_to: parking_brake, table: {0: 0.0, 1: 1.0}}
constants: {}                              # RAW にない正規化入力の固定値
controller:
  type: tracker_calibrated                 # 意図 → TargetTracker → 正規化 → 逆較正 → 飽和・量子化
  tracker: {}                              # TrackerParams の上書き
  feedback:                                # TargetTracker が使う量の出どころ（真値は選べない）
    vehicle_speed:      output:vehicle_speed
    articulation_angle: sensor:articulation_encoder
    boom_angle:         sensor:boom_encoder
    bucket_angle:       sensor:bucket_encoder
  saturation:                              # 低レベル制御器が出す範囲（受信側は範囲外を拒否）
    steer_valve: [25, 75]                  # 資料の A 側・B 側の端
    boom_valve: [25, 75]
    bucket_valve: [25, 75]
  resolution: {steer_valve: 0.1, boom_valve: 0.1, bucket_valve: 0.1, brake_pct: 0.4, accel_pedal_pct: 0.4}
actuators:                                 # シミュレーション側の応答（正規化した値に掛ける）
  default:    {type: deadtime_lag, deadtime_s: 0.04, tau_s: 0.05, rate_limit_per_s: null}
  steer_valve: {type: deadtime_lag, deadtime_s: 0.06, tau_s: 0.08}
  fnr:        {type: deadtime, deadtime_s: 0.2}  # 離散チャネルはむだ時間だけ
  signal_loss: null                        # ECU 自身の信号断の振る舞い（実機の資料で埋める）
identified:                                # 同定値（任意）。リポジトリの外からだけ読む
  path: null                               # 例 ${COARIA_PRIVATE_PARAMS}/wl_identified.yaml
can:                                       # 任意。RAW ↔ CAN フレームの例（契約ではない）
  bitrate: 250000                          # J1939 の 250 kbit/s
  frames:
    # SAE J1939 EEC2（PGN 61443 = 0xF003、優先度 3、送信元アドレス 0x00 は例）。
    # SPN 91 Accelerator Pedal Position 1 = 2 バイト目、0.4 %/bit、オフセット 0。
    # ほかのバイトは使わない（このコーデックは 0 で埋める）
    - id: 0x0CF00300
      extended: true
      period_ms: 50
      byte_order: little
      signals:
        - {channel: accel_pedal_pct, start_bit: 8, length: 8, factor: 0.4, offset: 0, signed: false}
    # 以下の 2 つは例として作ったフレーム（J1939 の Proprietary B の範囲の PGN。標準のメッセージではない）
    - id: 0x18FF1000
      extended: true
      period_ms: 50
      byte_order: little
      signals:
        - {channel: steer_valve,  start_bit: 0,  length: 16, factor: 0.01, offset: 0, signed: false}
        - {channel: boom_valve,   start_bit: 16, length: 16, factor: 0.01, offset: 0, signed: false}
        - {channel: bucket_valve, start_bit: 32, length: 16, factor: 0.01, offset: 0, signed: false}
      alive_counter: {start_bit: 48, length: 4}
      checksum: {type: xor8, byte: 7}
    - id: 0x18FF1001
      extended: true
      period_ms: 50
      byte_order: little
      signals:
        - {channel: brake_pct, start_bit: 0,  length: 8, factor: 0.4, offset: 0,  signed: false}
        - {channel: fnr,       start_bit: 8,  length: 2, factor: 1,   offset: -1, signed: false}
        - {channel: parking,   start_bit: 10, length: 1, factor: 1,   offset: 0,  signed: false}
      alive_counter: {start_bit: 48, length: 4}
      checksum: {type: xor8, byte: 7}
```

### 4.2 `joint_rate` の例（`wl_joint_rate_example.yaml`、角速度入力）

```yaml
format: coaria.machine_io.profile/0.2
profile:
  id: wl_joint_rate_example
  version: "0.1"
  kind: joint_rate
  canonical: wheel_loader/0.1
  intent: wheel_loader_intent/0.1
  sensor_suite: cad_wl_basic/0.1
  provisional: true
geometry: {from_model: cad_wl}
timing: {command_hz: 20, ttl_periods: 3}
intent: {ttl_s: 0.3, max_age_s: 0.2, clock_skew_s: 0.01, accept_unstamped: false, v_eps: 0.05,
         implement_position_kp: 2.0}
raw:
  inputs:
    - {name: articulation_rate, unit: rad/s, lo: -0.6, hi: 0.6, neutral: 0, doc: "左が正"}
    - {name: boom_rate,         unit: rad/s, lo: -1.0, hi: 1.0, neutral: 0}
    - {name: bucket_rate,       unit: rad/s, lo: -1.5, hi: 1.5, neutral: 0}
    - {name: travel_speed,      unit: m/s,   lo: -4.0, hi: 4.0, neutral: 0, doc: "前進が正"}
    - {name: brake,             unit: "1",   lo: 0,    hi: 1,   neutral: 0}
    - {name: parking,           unit: bool,  lo: 0,    hi: 1,   neutral: 0, discrete: [0, 1]}
  outputs:                                  # 低レベル制御器が報告する量の例（雑音・分解能・遅れは仮）
    - {name: articulation_angle, from: articulation_angle, noise_std: 0.002, quantum: 0.001, latency_s: 0.02}
    - {name: boom_angle,         from: boom_angle,         noise_std: 0.002, quantum: 0.001, latency_s: 0.02}
    - {name: bucket_angle,       from: bucket_angle,       noise_std: 0.002, quantum: 0.001, latency_s: 0.02}
    - {name: vehicle_speed,      from: vehicle_speed,      noise_std: 0.02,  quantum: 0.01,  latency_s: 0.02}
  fallback: {brake: 1.0}
calibration: {}                             # 正規化入力は ActuatorModel（低レベル制御器）が作る
controller:
  type: rate_passthrough                    # 意図 → 屈曲の目標 → P で屈曲角速度。他はそのまま
  articulation_kp: 2.0                      # 1/s
  feedback:
    articulation_angle: output:articulation_angle
  saturation: {}
actuators:
  default:
    type: servo_rate                        # 機械の低レベル制御器のモデル
    ff: valve_inverse                       # TargetTracker の弁の逆写像を前向き補償に使う
    kp: 0.5                                 # レバー / (rad/s)
    ki: 0.0
    speed_loop: tracker                     # 走行は TargetTracker の速度ループ（アクセル・ブレーキ・FNR）
    deadtime_s: 0.03
    tau_s: 0.05
```

- `servo_rate` は、シミュレーション内部の関節速度と車速を読んで追従する。これは「機械自身の制御器が自分のセンサーを読む」ことに当たり、読んだ値はアルゴリズムに渡らない。
- 関節を直接動かすときは、プロファイルの経路ではなく関節レベルの指令を使う（位置・速度・トルクの駆動方式は [extending/machine_package_format.ja.md §13](extending/machine_package_format.ja.md#13-種類-custom-独自の機構の機械format-2)）。

### 4.3 `cab_lever` の例（`wl_cab_lever_example.yaml`、レバーの操作量）

```yaml
format: coaria.machine_io.profile/0.2
profile:
  id: wl_cab_lever_example
  version: "0.1"
  kind: cab_lever
  canonical: wheel_loader/0.1
  intent: wheel_loader_intent/0.1
  sensor_suite: wl_retrofit_example/0.1     # 後付けのエンコーダと車輪速を含む
  provisional: true
geometry: {from_model: cad_wl}
timing: {command_hz: 20, ttl_periods: 3}
intent: {ttl_s: 0.3, max_age_s: 0.2, clock_skew_s: 0.01, accept_unstamped: false, v_eps: 0.05,
         implement_position_kp: 2.0}
raw:
  inputs:
    - {name: steer_lever, unit: deg, lo: -20, hi: 20, neutral: 0, doc: "左が正"}
    - {name: joystick_y,  unit: deg, lo: -20, hi: 20, neutral: 0, doc: "ブーム。手前（上げ）が正"}
    - {name: joystick_x,  unit: deg, lo: -20, hi: 20, neutral: 0, doc: "バケット。巻き込みが正"}
    - {name: accel_pedal, unit: deg, lo: 0,   hi: 25, neutral: 0}
    - {name: brake_pedal, unit: deg, lo: 0,   hi: 25, neutral: 0}
    - {name: fnr_switch,  unit: enum, lo: -1, hi: 1,  neutral: 0, discrete: [-1, 0, 1]}
  outputs: []                               # 後付けでは ECU を読めない
  fallback: {brake_pedal: 25, fnr_switch: 0}
calibration:
  steer_lever: {maps_to: steering,      curve: [[-20, -1.0], [-2, 0.0], [2, 0.0], [20, 1.0]]}
  joystick_y:  {maps_to: boom_lever,    curve: [[-20, -1.0], [-3, 0.0], [3, 0.0], [20, 1.0]]}
  joystick_x:  {maps_to: bucket_lever,  curve: [[-20, -1.0], [-3, 0.0], [3, 0.0], [20, 1.0]]}
  accel_pedal: {maps_to: accelerator,   curve: [[0, 0.0], [2, 0.0], [25, 1.0]]}
  brake_pedal: {maps_to: service_brake, curve: [[0, 0.0], [2, 0.0], [25, 1.0]]}
  fnr_switch:  {maps_to: direction,     table: {-1: -1.0, 0: 0.0, 1: 1.0}}
constants: {parking_brake: 0.0}             # 駐車ブレーキは後付けで操作しない
controller:
  type: tracker_calibrated
  tracker: {}
  feedback:                                 # ECU の出力がないので、すべて後付けのセンサーから
    vehicle_speed:      sensor:wheel_speed
    articulation_angle: sensor:articulation_encoder
    boom_angle:         sensor:boom_encoder
    bucket_angle:       sensor:bucket_encoder
  saturation: {}
  resolution: {steer_lever: 0.1, joystick_x: 0.1, joystick_y: 0.1, accel_pedal: 0.1, brake_pedal: 0.1}
actuators:
  default: {type: retrofit_linkage, deadtime_s: 0.05, tau_s: 0.10, rate_limit_per_s: 60.0,
            backlash: 0.5}                  # 単位は RAW（deg）
```

### 4.4 既定（`cad_wl_canonical.yaml`）

RAW = 正規化スキーマ `wheel_loader/0.1`、ActuatorModel は恒等、低レベル制御器は今の `TargetTracker`。プロファイルを指定しないときも、この動きになる。低レベル制御器が読む 4 つの出力（車速、屈曲・ブーム・バケットの角）には `output_models:` で仮の雑音・分解能・遅れ（20 ms）を付けている（プロファイルを指定しない経路には付かない）。

### 4.5 公開の CAD ホイールローダー（`cad_wl_canonical.yaml` と `cad_wl_basic.yaml`）

`assets/models` の `cad_wl`用。`cad_wl_canonical` は §4.4 の恒等のプロファイル（`output_models` 付き）、`cad_wl_basic` は §5 の最小のセンサーセット。cad_wl に固有なのは次の 2 つ。どちらも暫定で、機械のデータでも実際の取付でもない。

- `geometry: {from_model: cad_wl}`: `geometry_from_model("cad_wl")` が `assets/models/wheel_loader_description/urdf/wheel_loader.urdf` をそのまま読む（`geometry_from_urdf`、メッシュのキャッシュも trimesh も使わない）。後車軸 → ヒンジ 1.65 m、ヒンジ → 前車軸 1.65 m、屈曲の止め ±40°（= COARIA の上限）。シミュレータ用のコピー（`cad_models.urdf_text`、根を後車軸の中央へ移し、フレームを世界の軸へ回したもの）からも同じ値になることをテストで確かめた。`assets/models` が無い場所ではエラー。ホイールローダーの機械パッケージの名前も `from_model` に書ける（パッケージの URDF の屈曲の関節と車輪から読む。[extending/machine_package_format.ja.md](extending/machine_package_format.ja.md)）。
- 取付位置（`cad_wl` の座標。公開の CAD の正規化したリンクフレームとメッシュの頂点の範囲から）:

| センサー | link | xyz (m) | 根拠 |
|---|---|---|---|
| `gnss_rear` | `rear_body` | (-1.6, 0, 2.3) | 後部フードの上面が地面から約 2.1 m（x -1.8〜-1.4）。その 0.2 m 上 |
| `gnss_front` | `front_body` | (0.3, 0, 0.8) | ヒンジ（地面から 1.15 m）のすぐ前。前フレームの上面はヒンジの約 0.15 m 上。ブームの回転軸（ヒンジの 1.05 m 前、1.0 m 上）より後ろ。z 0.8 は前フレームの上面から約 0.65 m 上の**仮想のポール**（取り付けの面ではない。ブームを上げると腕の間に入りうる。見た目の確認だけで、衝突はない） |
| `imu_rear` | `rear_body` | (0, 0, 1.2) | 後車軸の上（車軸の中心は地面から 0.8 m） |
| `articulation_encoder`、`wheel_speed` | `rear_body` | (0, 0, 0) | `rear_body` の原点 |

- Genesis の `sensor_taps()` は関節から論理リンクをたどるので、cad_wl でもモデル別のコードはない（`rear_body` = 屈曲の関節の親リンク、`front_body` = `front_frame`）。cad_wl で動かした結果は §4.6。
- ブリッジで使うには `--model cad_wl --machine-io-profile cad_wl_canonical`。プロファイルの `from_model` とブリッジの `--model` が合っているかは検査しない（別のモデルのプロファイルで動かしても止まらない。未対応）。

### 4.6 cad_wl の Genesis での確認

`tests/test_ros2_machine_io_genesis_cad_wl.py`（`scripts/ros2_machine_io.sh test-genesis tests/test_ros2_machine_io_genesis_cad_wl.py`、イメージ `coaria:ros2-mio`、CPU の物理、平らな地面）。

- 論理リンクの対応: `rear_body` → `base_link`（Genesis が固定の `base_link_2` をまとめる）、`front_body` → `front_frame`、`boom` → `boom`、`bucket` → `bucket`。`rear_body` の原点のずれ（base link のフレーム）(0, 0, -0.8)。reset の姿勢で `rear_body` の z 0.020 m、後車軸 → ヒンジ 1.650 m、ヒンジの高さ 1.150 m（URDF の 1.65 / 1.15 と一致）。
- 直接経路（`MachineIoBackend` の step(1) を 300 回、RAW = 正規化の指令 accelerator 0.5、direction 1、steering 0.3、boom_lever 0.5）: フレームの数 gnss_rear / gnss_front 29、imu_rear 300、articulation_encoder 300、wheel_speed 150（期待どおり）。すべてのフレームで stamp = 取得の tick（reset からセンサー周期の倍数）、epoch は reset のもの、出てくるのは取得のちょうど latency 後（GNSS 0.1 s、ほか 0）。
- 取得時の状態（テストだけが読む特権の `sensor_taps()`）との差: GNSS 最大 0.127 m（雑音 std 0.02 / 0.02 / 0.04 m）、屈曲角 最大 0.0007 rad（分解能 0.0015）、車輪速 最大 0.056 m/s（std 0.02）。IMU の az（101 サンプル目以降）中央値 9.78、最小 9.35、最大 10.00 m/s²。3 秒後の真値 x 8.88 m、y 0.55 m、yaw 12.1°、v 5.75 m/s。
- SIM ブリッジ（lockstep、1.01 s）: メッセージ数 gnss 9 + 9、imu 101、articulation 101、wheel_speed 50。ヘッダの stamp はどれも取得時刻（周期の倍数で、フィードバックの時刻 − latency 以前）。最後の gnss_rear は 0.90 s（フィードバック 1.01 s）。
- 壁時計の数値（300 tick で 0.99 s、テスト側の taps の読み出しを含む）は 1 回だけの参考値で、性能の計測ではない。

### 4.7 任意の GNSS の方位・速度（`cad_wl_gnss_heading.yaml`）

`gnss_heading`（2 アンテナの方位）と `gnss_velocity`（GNSS の速度）は**任意の種類**で、既存のセンサーセットには入っていない（既定の出力・sha256 は変わらない）。例のセット `cad_wl_gnss_heading/0.1` は `cad_wl_basic` のセンサーそのままに次の 2 つを足したもの（暫定の例。実機の取付でも受信機の仕様でもない）。

| センサー | link | 取付 | 周期・遅れ | 雑音 |
|---|---|---|---|---|
| `gnss_heading` | `rear_body` | 主 (0.4, 0, 3.43)、副 `secondary_xyz` (1.5, 0, 3.43)。キャブの屋根（地面から 3.33 m、x 0.27〜1.62）の 0.1 m 上、中心線上で前後 1.1 m。x 軸 = 基線なので `rpy_deg` 0 | 10 Hz、0.1 s | アンテナごと std 0.01 / 0.01 / 0.02 m（方位の sd ≈ 0.013 rad） |
| `gnss_velocity` | `rear_body` | `gnss_rear` と同じアンテナの点 (-1.6, 0, 2.3) | 10 Hz、0.1 s | std 0.03 / 0.03 / 0.05 m/s |

```python
from coaria.machine_io import MachineIoBackend, load_bound
profile, suite = load_bound("cad_wl_canonical", "cad_wl_gnss_heading/0.1")  # 別のセットを許して結ぶ
io = MachineIoBackend(inner, profile, suite, check_binding=False)          # 結びつけは上で済み
```

ブリッジでは `--machine-io-profile cad_wl_canonical --sensor-suite cad_wl_gnss_heading/0.1`。約束（yaw は ENU で東が 0・反時計回りが正。コンパスの方位ではない、速度は map の ENU の軸）は §5 の表にある。Genesis（cad_wl、4 s の走行）で、方位と真の yaw の差 rms 0.0127 rad（報告の sd 0.0129）、速度とアンテナの点の真の速度の差 最大 0.155 m/s（1 回）。

### 4.8 関節レベルの指令のセンサーセット（`cad_backhoe_basic` など）

関節レベルの指令で動かす機械（cad_backhoe、cad_backhoe20、cad_dozer、cad_truck。動力学的な型・運動学的な型の両方）には RAW プロファイルがない。センサーセットだけを `SensorSuiteBackend` で足す（指令はそのまま内側へ、§1 の RAW の層はない）。セットの先頭に `suite.machine` を書き、リンク・関節は URDF の名前（カメラ・LiDAR の外部パラメータの親、ブリッジの joint_states と同じ）で書く。機械パッケージの機械も同じ形で使える。パッケージの `[control] suites` に書いたセンサーセットは、その ID で `find_suite` と `--sensor-suite <id>/<version>` に渡せる（[extending/machine_package_format.ja.md](extending/machine_package_format.ja.md#11-controlactuators) §11）。

| セット | 機械 | センサー（暫定の例、公開の CAD のメッシュの範囲から） |
|---|---|---|
| `cad_backhoe_basic/0.1` | cad_backhoe | GNSS 2（カウンターウェイトの左右、`swing_link` の (-0.9, ±0.6, 1.05)）、IMU 2（`swing_link`、`base_link`）、エンコーダ 4（`swing_joint`、`boom_joint`、`arm_joint`、`bucket_joint`）、`track_speed` 2（left、right） |
| `cad_backhoe20_basic/0.1` | cad_backhoe20 | cad_backhoe_basic と同じ種類と数。GNSS 2（カウンターウェイトの左右、`swing_link` の (-2.4, ±0.9, 1.3)）、IMU 2（`swing_link` (0, 0, 0.5)、`base_link` (0, 0, 0.8)）、エンコーダ 4、`track_speed` 2 |
| `cad_dozer_basic/0.1` | cad_dozer | GNSS 3（キャブの屋根 `base_link` (-0.2, 0, 3.1)、ブレードの両端のマスト `blade` (0.15, ±1.5, 1.8)）、IMU 2（`base_link`、`blade`）、エンコーダ 2（`blade_lift_joint`、`blade_tilt_joint`）、`track_speed` 2 |
| `cad_truck_basic/0.1` | cad_truck | GNSS（キャブの屋根 `base_link` (3.8, 0, 3.1)）、IMU（`base_link`）、エンコーダ（`bed_joint`）、`wheel_speed`（全輪の平均の周速） |

```python
from coaria.backends.genesis_site import SiteSimulator
from coaria.backends.site_joint import SiteJointBackend
from coaria.backends.site_scenarios import build_scenario
from coaria.machine_io import SensorSuiteBackend, find_suite, load_suite

cfg, _ = build_scenario("cad_backhoe", motion="dynamic")      # または "kinematic"
io = SensorSuiteBackend(SiteJointBackend(SiteSimulator(cfg)),
                        load_suite(find_suite("cad_backhoe_basic/0.1")))
io.connect()
# 毎周期: 関節指令（cad_backhoe_joints/0.1）を送り、io.step(n).sensors を受け取る
```

- 値の出どころ（`SiteJointBackend.sensor_taps()`、特権。評価と `SensorSuiteBackend` だけ）: リンクの姿勢は土台の姿勢と関節の値からの順運動学、速度は土台の速度を関節の速度とともに鎖に沿って伝えたもの。土台の速度は、動力学的な型が模擬した車体（Genesis）、運動学的な型が直前の 1 tick の差分（x・y・yaw は運動学的に動かしたときの走行速度・ヨーレートと同じ）。関節の速度は、動力学的な型が模擬した関節、運動学的な型が直前の tick の差分。
- `track_speed`: その側の履帯のローラーの周速（m/s、前進が正。滑りは含まない）。履帯のない機械では読み込みでエラー。
- ブリッジ: `--joint-converter ... --sensor-suite cad_backhoe_basic/0.1`（プロファイルなし）で、§7 と同じ `sensors/...`、`machine_io/info`（プロファイルの欄は空、`raw_*` は command のスキーマ）、`machine_io/status`、`machine_io/sensor_sync`、/tf_static の取付を出す。joint_states は出したまま。評価の真値トピックはプロファイルが要るので出せない。
- 確認（1 回）: 運動学的な型・動力学的な型の 3 機種で、GNSS は取得時刻の真のアンテナの点から 5σ 以内、エンコーダは量子の半分以内。動力学的な型の taps と Genesis の模擬リンク（同じ名前のリンクの原点）の差は位置 4.3e-7 m 以下、速度 2.2e-7 m/s 以下。

## 5. センサーセットのファイル（`configs/machine_io/suites/*.yaml`）

```yaml
format: coaria.machine_io.suite/0.1
suite:
  id: cad_wl_basic
  version: "0.1"
  provisional: true
  doc: "公開の cad_wl 用の最小構成（取付位置は cad_wl の寸法から）"
datum: {lat_deg: 35.0, lon_deg: 139.0, alt_m: 50.0}   # シミュレーションの map 原点（ENU）の測地座標
seed: 0                                              # 乱数（センサー名・epoch と組み合わせる）
sensors:
  - name: gnss_rear
    type: gnss
    mirrors: "rear GNSS antenna (RTK rover)"         # 実機のどの機器に当たるか
    frame_id: gnss_rear_link
    mount: {link: rear_body, xyz: [-1.6, 0.0, 2.3], rpy_deg: [0, 0, 0]}
    rate_hz: 10
    latency_s: 0.1                                   # tick に量子化
    noise: {std: [0.02, 0.02, 0.04], bias_rw: [0.0, 0.0, 0.0], dropout_p: 0.0, outages_s: []}
    params: {fix: rtk_fixed}                         # none | single | rtk_float | rtk_fixed
  - name: gnss_front
    type: gnss
    mirrors: "front GNSS antenna (RTK rover)"
    frame_id: gnss_front_link
    mount: {link: front_body, xyz: [0.3, 0.0, 0.8], rpy_deg: [0, 0, 0]}
    rate_hz: 10
    latency_s: 0.1
    noise: {std: [0.02, 0.02, 0.04]}
    params: {fix: rtk_fixed}
  - name: imu_rear
    type: imu
    mirrors: "IMU on the rear body"
    frame_id: imu_rear_link
    mount: {link: rear_body, xyz: [0.0, 0.0, 1.2], rpy_deg: [0, 0, 0]}
    rate_hz: 100
    latency_s: 0.0
    noise: {gyro_std: 0.002, accel_std: 0.03, gyro_bias_rw: 1.0e-5, accel_bias_rw: 1.0e-4}
    params: {orientation: false, accel_lowpass_samples: 1}
  - name: articulation_encoder
    type: joint_encoder
    mirrors: "steering (articulation) encoder"
    frame_id: articulation_joint
    mount: {link: rear_body, xyz: [0, 0, 0], rpy_deg: [0, 0, 0]}
    rate_hz: 100
    latency_s: 0.0
    noise: {std: [0.0], quantum: 0.0015}             # rad（12 bit 相当）
    params: {joint: articulation}                    # articulation | boom | bucket
  - name: wheel_speed
    type: wheel_speed
    mirrors: "transmission output speed sensor"
    frame_id: base_link
    mount: {link: rear_body, xyz: [0, 0, 0], rpy_deg: [0, 0, 0]}
    rate_hz: 50
    latency_s: 0.0
    noise: {std: [0.02], scale_error: 0.0}
    params: {wheels: all}                            # all（全輪の平均の周速 m/s。front / rear は未実装でエラー）
```

- `suite.machine`（任意、既定 `wheel_loader`）: どの機械のリンク・関節の名前で書くか。`cad_backhoe`、`cad_backhoe20`、`cad_dozer`、`cad_truck` は URDF の名前（§4.8）。機械パッケージの名前も書ける（そのパッケージの URDF のリンク・関節の名前。ホイールローダーのパッケージは `wheel_loader` と同じ論理名。[extending/machine_package_format.ja.md](extending/machine_package_format.ja.md#11-controlactuators) §11）。プロファイル（`bind`）は `wheel_loader` のセットだけと結ぶ。
- `mount.link` は論理名（ホイールローダー: `rear_body`、`front_body`、`boom`、`bucket`）。読み込んだモデルのリンクに実行時に対応づける（モデルにない名前は接続時にエラー）。座標は REP-103（x 前、y 左、z 上）、quaternion は xyzw。
- 論理リンクの原点: `rear_body` = 後車軸の中央の真下の地面の点（向きは後車体）、`front_body` = 屈曲の関節（ヒンジ）、`boom` = ブームのピン、`bucket` = バケットのピン。Genesis ではモデルの関節からリンクをたどって対応づける（`rear_body` は屈曲の関節の親リンク。後車軸の位置は reset 時の後輪の中心から車輪半径を引いて求める）。Mock は同じ定義の近似（平地 z = 0）。
- `type` と出力の中身（Core の `SensorFrame.payload`、`encoding`）:

| type | encoding | payload | ROS メッセージ |
|---|---|---|---|
| `gnss` | `coaria/gnss-0.1` | 緯度 deg、経度 deg、高さ m、fix（0 なし / 1 単独 / 2 RTK float / 3 RTK fix）、共分散の対角 3 つ | `sensor_msgs/NavSatFix`（RTK は `STATUS_GBAS_FIX`、違いは共分散で表す） |
| `imu` | `coaria/imu-0.1` | qx, qy, qz, qw（無効なら 0,0,0,0）、wx, wy, wz、ax, ay, az | `sensor_msgs/Imu`（姿勢なしは `orientation_covariance[0] = -1`） |
| `joint_encoder` | `coaria/joint-0.1` | 角度 rad | `sensor_msgs/JointState`（name = センサー名の関節） |
| `wheel_speed` | `coaria/speed-0.1` | 周速 m/s | `geometry_msgs/TwistWithCovarianceStamped` の `linear.x`（前進が正。他の成分は 0、共分散は `linear.x` だけ） |
| `gnss_heading`（任意） | `coaria/gnss-heading-0.1` | yaw rad（ENU: 東が 0、反時計回りが正、(-π, π]）、pitch rad（REP-103、副アンテナが低いと正）、yaw の分散、pitch の分散 | `sensor_msgs/Imu` の姿勢だけ（roll 0 の四元数。`orientation_covariance` の対角 = (1e6、pitch、yaw)、角速度・加速度は `covariance[0] = -1`） |
| `gnss_velocity`（任意） | `coaria/gnss-velocity-0.1` | v_e, v_n, v_u m/s（map の ENU の軸）、それぞれの分散 | `geometry_msgs/TwistWithCovarianceStamped` の `linear`（ENU。`header.frame_id` はアンテナの名前で、値の軸ではない）、角速度の分散は 1e6 |
| `track_speed`（履帯の建機） | `coaria/track-speed-0.1` | 履帯（`params.side` = left / right）の周速 m/s（前進が正） | `geometry_msgs/TwistWithCovarianceStamped` の `linear.x`（`wheel_speed` と同じ形） |
- `strain`、`env`（温湿度）は定義だけ置ける（`unsupported` として数える）。`camera`、`lidar` は既存の描画・レイトレーサの経路を参照する（このセットでは出さない）。
- `gnss` はアンテナ 1 本の位置だけで、方位・速度・オドメトリを出さない。方位と速度は任意の種類 `gnss_heading`（`mount` = 主アンテナ、`params.secondary_xyz` = 同じリンクの副アンテナ。センサー座標の x 軸が基線の向きであること、基線 0.1 m 以上を読み込みで確かめる。`noise.std` / `bias_rw` はアンテナごと・ENU の軸ごと m）と `gnss_velocity`（`noise.std` / `bias_rw` は ENU の軸ごと m/s）で、セットに書いたときだけ出る（§4.7）。roll は出さない。IMU の加速度は比力（静止で z ≈ +9.81）。シミュレーションでは、取付点の速度の差分（前のサンプルからの 1 サンプル周期の平均の加速度）から重力を引き、センサーの向きへ回す。最初のサンプルは前の速度がないので加速度 0（比力 +g）とする。Genesis では reset の直後の着地と、強いブレーキの接触の衝撃で大きな値が出ることがある（§14）。
- 雑音の約束: `std`・`gyro_std`・`accel_std`・`orientation_std` は**サンプル 1 回ごとの標準偏差**（密度ではない。`rate_hz` を変えても 1 回あたりの値は同じ）。`bias_rw`・`*_bias_rw` はランダムウォークで単位は 単位/√s（1 サンプルごとに N(0, bias_rw·√(1/rate_hz)) だけ動く）。ROS の `Imu` の共分散の対角は、これらの 2 乗（0 は「モデルにない」）。`gnss`・`gnss_heading`・`gnss_velocity` が出す分散も std だけから出し、バイアスのランダムウォークは含めない。
- `params` の型を確かめる: `orientation` は true / false（文字列の "false" はエラー）、`accel_lowpass_samples` は 1 以上の整数（平均する IMU のサンプルの数。tick の数ではない。既定 1 = 平均しない。§14）。
- 論理リンクの座標（`rear_body` など）自体は `/tf_static` に出さない（map での姿勢は真値のため）。map → `rear_body` は利用者の自己位置推定が出す。1 台用のブリッジでは、フレーム名に名前空間を付けない。複数台用のブリッジでは、フレーム名は `<名前>/` で始まる（[ros2.ja.md](ros2.ja.md) §20.3）。`frame_id` が取付のリンクと同じセンサー（§4.8 の建機の履帯速度・車輪速の `base_link`）は恒等の取付なので出さない（tf2 は自分自身への変換を拒否する。そのような取付は恒等でなければ読み込みで拒否）。
- 欠測はフレームを出さないことで表し、`<ns>/machine_io/status` の数に載せる。ゼロ埋めしない。

## 6. 時刻・期限・epoch

| 層 | 時計 | 期限 | 期限切れ・欠落のとき |
|---|---|---|---|
| 意図（INTENT、`MachineCommand`） | シミュレーション時刻（`/clock`、`use_sim_time`） | 送り手が付ける | 低レベル制御器は「保持」（停止してブレーキ、屈曲・作業装置は保持）の RAW を出す |
| 意図（ROS の便宜の入口: Twist 等） | stamp（許容窓で検査）または受信時刻 | stamp + `intent.ttl_s`（既定 0.3 s） | 同上。走行と作業装置は別々に期限切れになる |
| 生指令（RAW） | 低レベル制御器の周期の時刻 | stamp + `ttl_periods` × 周期（既定 150 ms） | シミュレーションは RAW の fallback を ActuatorModel に通す。`MachineFeedback.command_state = EXPIRED` |
| センサー | 取得時刻（`header.stamp`） | — | 欠測は数える。低レベル制御器がセンサーを `sensor_timeout` より長く受けないと fallback を出し、状態を WARN にする |

- epoch は reset ごとに増え、古い epoch の指令は拒否される。reset で低レベル制御器とアクチュエータの状態、遅れのキュー、センサーの乱数を初期化する。
- realtime モード: 物理は ROS を待たない。最新優先で、上書きは数える。
- lockstep モード: 制御器ノードは `step` サービスに RAW を載せる（`with_command=true`）か、トピックで送って `wait_sequence` で待つ。その step の中で取得したセンサー値は、応答の後に発行される。欠損しないのは、1 回の step が 100 tick（1 秒）以下のとき（ブリッジはそれより長い step を拒否する。待ち行列とトピックの深さがその範囲で足りるように決めてある）。待ち行列があふれたら `machine_io/status` が ERROR になる。
- すべての周期・遅れ・期限は未実測の暫定値。実機の値と合わせること。
- 機械の側では、通信のタイムアウトにホストの単調時計を使う（[interface_contract.ja.md](interface_contract.ja.md) の「[時刻・期限](interface_contract.ja.md#時刻期限)」）。

## 7. ROS 2 のトピック

名前空間 `<ns>`（既定 `/wheel_loader`、`--machine wl` で `/wl`）。SIM の ROS domain でだけ動く（`check_sim_domain`）。

| トピック | 型 | 向き | 内容 |
|---|---|---|---|
| `<ns>/intent` | `coaria_msgs/MachineCommand`（`wheel_loader_intent/0.1`） | アルゴリズム → 低レベル制御器 | 厳密な意図（stamp・epoch・sequence・期限付き） |
| `<ns>/intent/twist` | `geometry_msgs/TwistStamped` | アルゴリズム → 低レベル制御器 | 便宜の入口。`linear.x` m/s、`angular.z` rad/s。他の成分は 0 でないと拒否 |
| `<ns>/intent/implement` | `sensor_msgs/JointState` | アルゴリズム → 低レベル制御器 | 便宜の入口。name = `boom` / `bucket`、velocity（rad/s）優先、position（rad）は P で角速度に |
| `<ns>/command` | `coaria_msgs/MachineCommand`（RAW スキーマ） | 低レベル制御器 → シミュレーション | **固定する契約**。利用者自身のコードが直接出してもよい |
| `<ns>/feedback` | `coaria_msgs/MachineFeedback`（RAW の出力） | シミュレーション → アルゴリズム | `applied_inputs` は適用中の RAW（遅れの前）、`command_state`、数 |
| `<ns>/sensors/gnss/<name>` | `sensor_msgs/NavSatFix` | シミュレーション → アルゴリズム | |
| `<ns>/sensors/imu/<name>` | `sensor_msgs/Imu` | 同 | |
| `<ns>/sensors/joint/<name>` | `sensor_msgs/JointState` | 同 | |
| `<ns>/sensors/wheel_speed/<name>` | `geometry_msgs/TwistWithCovarianceStamped` | 同 | |
| `<ns>/sensors/gnss_heading/<name>` | `sensor_msgs/Imu`（姿勢だけ） | 同 | 任意（セットに `gnss_heading` があるときだけ） |
| `<ns>/sensors/gnss_velocity/<name>` | `geometry_msgs/TwistWithCovarianceStamped` | 同 | 任意（`gnss_velocity`、値は ENU の軸） |
| `/tf_static` | `tf2_msgs/TFMessage` | 同（任意） | 論理リンク → センサー座標の取付（スイートから） |
| `<ns>/machine_io/info` | `coaria_io_msgs/MachineIoInfo`（transient local） | シミュレーション → 全員 | プロファイル・スイートの ID と sha256、RAW の名前・単位・範囲・中立値・fallback、map 原点の測地座標、`INTERFACE_VERSION` |
| `<ns>/machine_io/status` | `diagnostic_msgs/DiagnosticStatus` | シミュレーション → 全員 | RAW の受理・拒否・期限切れの数、最後の拒否の理由、センサーごとの取得・欠測の数、送り出しの待ち行列のあふれ |
| `<ns>/machine_io/sensor_sync` | `coaria_io_msgs/SensorSync`（transient local、深さ 1） | シミュレーション → 全員（lockstep だけ） | step ごとに、センサーごとの累計の発行数。ROS はトピックをまたいだ順序を保証しないので、lockstep の利用者はこの数がそろうまで待つ。比べるのは step の前に見た印との**差**（後から加わった利用者も、latched の印を基準にできる） |
| `<ns>/controller_status` | `diagnostic_msgs/DiagnosticStatus` | 低レベル制御器 → 全員 | intent / hold / fallback の数、飽和、意図の拒否の数、契約（sha256）の状態。1 秒ごと（単調増加の時計 steady のタイマー。サンプルの `node_status` も同じ）。ノード名は `coaria_controller_<machine>` |
| `<ns>/encoder_status` | `diagnostic_msgs/DiagnosticStatus` | 低レベル制御器 → 全員 | **非推奨の別名**（契約 0.4.x の間）: `controller_status` と同じメッセージ |
| `/clock`、`<ns>/step`、`<ns>/bridge_status` | 既存 | | |
| `/coaria_eval/<ns>/ground_truth/odom` | `nav_msgs/Odometry` | 評価用だけ | `--publish-eval-gt` と `COARIA_EVAL_GT=1` の両方で出る。**アルゴリズムは購読しない** |

- プロファイルを使うブリッジは、既存の `<ns>/joint_states`（真の関節角）を出さない。
- C++ の前段（`--frontend cpp`）は、プロファイルを使うときは使えない（拒否、終了コード 2）。
- `MachineIoInfo` と `SensorSync` はパッケージ `ros2/coaria_io_msgs` にある（`coaria_msgs` に足すと、Genesis を含む既存のイメージを作り直す必要があるため。イメージ `coaria:ros2-mio` は `coaria:ros2-genesis` の上にこのパッケージだけを足す）。
- 標準のセンサーメッセージには epoch が無い。受け手は、最新の `feedback`（または `sensor_sync`）の epoch のものとして扱う。reset の直後は、古い epoch の値が 1 周期ほど届きうる。
- `NavSatFix` では RTK の float と fix を区別できない（どちらも `STATUS_GBAS_FIX`、違いは共分散）。受け手に戻すと fix = 2。

### 7.1 ノードと起動のしかた

すべて SIM の ROS domain でだけ起動する（`check_sim_domain`）。

```bash
# SIM ブリッジ（プロファイルで動かす。Genesis は --backend genesis --model cad_wl）
python3 -m coaria.adapters.ros2.bridge --machine-io-profile wl_ecu_example [--mode ros2_lockstep] \
    [--sensor-suite wl_full_example/0.1] [--publish-tf-static]
# 低レベル制御器（意図 → RAW）。lockstep では step サービスを駆動する
python3 -m coaria.adapters.ros2.machine_io.controller_node --machine-io-profile wl_ecu_example \
    [--drive realtime|lockstep] [--expect-sha <hex>]
# サンプル（差し替え前提の例）
python3 -m coaria.adapters.ros2.machine_io.samples.gnss_localizer --machine-io-profile wl_ecu_example
python3 -m coaria.adapters.ros2.machine_io.samples.path_follower examples/ros2_machine_io/l_path.yaml
python3 -m coaria.adapters.ros2.machine_io.samples.implement_sequence \
    examples/ros2_machine_io/implement_cycle.yaml --machine-io-profile wl_ecu_example
```

- 低レベル制御器とサンプルは、プロファイルとセンサーセットのファイル（公開する契約）を自分で読み、`machine_io/info` の sha256 が自分のものと一致するまで何も出さない（`controller_status` が ERROR / WARN）。
- `python3 -m coaria.adapters.ros2.machine_io.encoder_node`（非推奨の別名のモジュール名）でも制御器ノードが起動し、非推奨の 1 行を出す。
- 低レベル制御器の意図の入口は 3 つ。`<ns>/intent`（厳密な `MachineCommand`）が有効な間はそれを使い、そうでなければ `intent/twist` と `intent/implement`（`IntentBook`: stamp の許容窓、走行と作業装置で別々の期限）を使う。どれも無効なら「保持」。
- realtime: フィードバックの stamp（シミュレーション時刻）で指令の周期を数え、周期ごとに 1 回出す。lockstep: `step` サービスに RAW を載せ（ticks = 1 周期）、その step の `sensor_sync` が告げる数のセンサー値をすべて受けてから次を計算する。同じ入力なら直接経路と同じ RAW の列になる（テストで 200 周期を比較）。
- 購読は `safe_subscribe`（`coaria.adapters.ros2.machine_io.safe`）だけを通す。`/coaria_eval` の下は拒否する。これは配線の誤りを防ぐもので、アクセス制御ではない。
- サンプルのローカライザは EKF ではない。前後の GNSS と屈曲角から後車軸の姿勢を解き、その間を IMU のヨーレートと車輪速で進める最小の例（`coaria.machine_io.samples.GnssLocalizer`）。推測航法の状態は 1 サンプルずつ先へ進め（GNSS が長く途切れても同じ）、新しい測位の後はその取得時刻より後のサンプルだけを積分し直す（保持は 2 秒分）。簡略化: IMU は `rear_body` に回転なしで付いていること（そうでなければ起動時にエラー）、ピッチ・ロールのときのアンテナの高さは無視する。連携先（実機側）の自己位置推定に置き換える前提。オドメトリの stamp はフィードバックの時刻（姿勢はその時刻まで IMU で進めたもの）で、経路追従のサンプルは Twist にその stamp を付ける。低レベル制御器の許容窓（`max_age_s` 0.2 s）の残りは、ROS の受け渡しの遅れの分だけ減る。
- アルゴリズム側のノードは、契約（sha256）を確かめるまでセンサー値をためない（捨てて `frames_dropped` に数える）。確かめた後も、周期の間にためるのは 5000 件まで。
- 評価用の実行器 `python3 -m coaria.adapters.ros2.machine_io_demo [--backend genesis] [--eval]`: ブリッジ・低レベル制御器・サンプルを 1 つのプロセスで動かし、`--eval` のときだけ真値を評価の名前空間に出して、経路からのずれと推定の誤差を表示する（アルゴリズムのノードは真値を見ない）。`--eval` には、呼び出す側の環境の `COARIA_EVAL_GT=1` も要る（実行器は自分では立てない。二重の opt-in）。
- E2E の評価 `python3 -m coaria.adapters.ros2.machine_io_eval --scenario straight|turn|implement|expiry --profile <id>`（1 プロセス 1 シナリオ、同じく `COARIA_EVAL_GT=1` が要る）。まとめて回すのは `scripts/run_machine_io_e2e.sh`、docs への集計は `scripts/plot_machine_io.py`（公開モデルの結果だけ。手元の機械モデルの結果は `runs/` に残す）。§13。

### 7.2 Docker

```bash
scripts/ros2_machine_io.sh build                 # coaria:ros2-mio（coaria:ros2-genesis + coaria_io_msgs）
scripts/ros2_machine_io.sh test                  # Mock の ROS テスト
scripts/ros2_machine_io.sh test-genesis          # Genesis の ROS テスト（cad_wl、CPU）
scripts/ros2_machine_io.sh test-genesis tests/test_ros2_machine_io_genesis_cad_wl.py   # cad_wl（§4.6）
COARIA_EVAL_GT=1 scripts/ros2_machine_io.sh demo [--backend genesis] --eval [--implement examples/ros2_machine_io/implement_cycle.yaml]
COARIA_EVAL_GT=1 scripts/ros2_machine_io.sh eval --scenario turn --profile wl_ecu_example --backend genesis
scripts/run_machine_io_e2e.sh [--backend genesis|mock] [--model cad_wl]   # 3 プロファイル × 4 シナリオ
scripts/ros2_machine_io.sh --private-models shell   # 手元の機械モデルを読み取り専用で見せる（§11）
scripts/ros2_machine_io.sh --wsl-gpu shell           # WSL2: カメラの描画を GPU（Mesa D3D12）で。物理は CPU のまま
```

`docker/compose.ros2-mio.yaml`: ネットワークなし、ROS domain 42、`assets/` は tmpfs で隠し、`assets/models` だけ読み取り専用で見せる。`outputs/` は tmpfs。`COARIA_EVAL_GT` は compose に書かない。ホストで立てたときだけ、`demo` と `eval` のコンテナに渡す（`run -e COARIA_EVAL_GT`）。

実機のスタックへの当てはめ（一般的な例）:

- 経路追従の出力（速度とヨーレート）→ `/wl/intent/twist`（`TwistStamped` への中継かリマップ）。
- 指令を RAW に変換するノードの役割 → 制御器ノード（`wl_ecu_example`）。出力 `/wl/command` は % の RAW（弁のデューティ、ペダル位置）。
- 実機の指令の境界が別のメッセージ型なら、その定義が分かってから薄い中継を足す（COARIA には無い）。指令の切り替え（手動・自動など）は利用者のノードで、RAW か意図の上流に置く。
- 利用者の自己位置推定のノードは `/wl/sensors/gnss/*` を入力にして、利用者の構成で動かす。別の名前で読ませるなら §7.3 のリマップ表を使う。

### 7.3 実機のスタックのトピック名へのリマップ（opt-in、暫定）

ブリッジの一部のトピックを、実機のスタックが使う名前に付け替える表。**既定では使わない**（`--topic-map` を付けたときだけ。付けなければ §7 の名前のまま）。同梱の表 `wl_example_names` は、COARIA の名前を実機のスタックの名前に当てはめる書き方を示す**例**で、先の名前は一般的な例の名前（暫定）。どの実機・連携先の名前でもない。

- 自分のスタックに使うときは、自分の表を書く（新しい id で `configs/machine_io/remaps/` に置くか、YAML のパスを `--topic-map <path>` に渡す）。公開しない構成の表は、git に入らない `configs/local/` の下（例: `configs/local/machine_io/remaps/<id>.yaml`）に置いて、パスで渡せる。

- 表: `configs/machine_io/remaps/wl_example_names.yaml`（`coaria.ros2.topic_map/0.1`、id `wl_example_names/0.1`、名前空間 `/wl`）。読み込みと検査は `coaria.adapters.ros2.topic_map`（ROS なし）。
- 仕組み: 表の 1 行が ROS 2 のリマップの規則 1 つ（`--ros-args -r <元>:=<先>`）になり、**ブリッジのノードだけ**に渡す（`Node(cli_args=...)`）。publisher・subscription は元の名前で作られ、rcl が名前を付け替える。メッセージの中身（`header.stamp` = 取得時刻、`header.frame_id`）は変わらない。**tf のフレーム名は付け替えない**（`gnss_front_link`、`lidar_roof` などのまま）。
- 読み込みの検査: どの名前も正しい ROS の絶対名、元・先とも重複なし、元と先の連鎖なし、先は表の名前空間の下、`/coaria_eval` の下の名前は元にも先にも使えない（**真値を実機のスタックの名前に付け替えることはない**）。ブリッジの起動時: 先が、付け替えないで出しているトピックとぶつかれば拒否（exit 2）。今の設定で出ていない元（例: `--lidars` なしの LiDAR）の規則は使わない（起動の表示で「not published」に数える）。
- ブリッジの `--machine` は表の名前空間と合わせる（`wl_example_names` は `--machine wl`。違えば拒否）。場面のブリッジ（[ros2.ja.md](ros2.ja.md) §20.4）では、名前空間は機械の名前。`--frontend cpp` は拒否（exit 2）。
- `/wl/machine_io/info`（付け替えない）の `sensor_topics` は、ブリッジが実際に使っている名前（有効な規則の先の名前）を書く。`--topic-map` なしでは §7 の名前のまま。
- **SIM の domain の中だけ**: 付け替えは SIM のブリッジにだけ効き、ブリッジは SIM の domain でしか起動しない（`check_sim_domain`、compose は domain 42）。付け替えた名前でも、中身はシミュレーションのセンサーのモデルの出力である。

```bash
# 表に書いた前提の構成（cad_wl、複数センサーの一般的な例のセンサーセット cad_wl_multi_sensor、ego カメラ、LiDAR 2 台）
python3 -m coaria.adapters.ros2.bridge --backend genesis --model cad_wl --machine wl \
    --machine-io-profile cad_wl_canonical --sensor-suite cad_wl_multi_sensor/0.1 \
    --cameras ego --lidars roof,rear --publish-tf-static --topic-map wl_example_names
# 表の中身、または同じ規則を別のノードに渡す引数を表示
python3 -m coaria.adapters.ros2.topic_map wl_example_names [--ros-args]
```

| 元（COARIA） | 先（例、暫定） | 型 | 備考 |
|---|---|---|---|
| `/wl/sensors/gnss/gnss_front` | `/wl/gps/antenna1/navsat` | `sensor_msgs/NavSatFix` | 前のアンテナ（自己位置推定の入力） |
| `/wl/sensors/gnss/gnss_rear` | `/wl/gps/antenna2/navsat` | `sensor_msgs/NavSatFix` | 後ろのアンテナ |
| `/wl/sensors/imu/imu_front` | `/wl/inertial/front_body` | `sensor_msgs/Imu` | 前フレーム |
| `/wl/sensors/imu/imu_rear` | `/wl/inertial/rear_body` | `sensor_msgs/Imu` | 後フレーム |
| `/wl/sensors/imu/imu_cab` | `/wl/inertial/cabin` | `sensor_msgs/Imu` | キャブ |
| `/wl/sensors/joint/articulation_encoder` | `/wl/joint_sensors/articulation_angle` | `sensor_msgs/JointState` | 屈曲（ステアリング）のエンコーダ。name = `articulation`（関節の名前）、rad |
| `/wl/sensors/camera/ego/{image_raw,camera_info,frame_info}` | `/wl/front_camera/{image,info,meta}` | `Image`・`CameraInfo`・`SensorFrameInfo` | 体に固定の ego カメラ（屋根の前の縁、前向き）。`frame_info` は COARIA だけのもの |
| `/wl/sensors/lidar/roof`（`/frame_info`） | `/wl/top_lidar/cloud`（`/wl/top_lidar/meta`） | `PointCloud2`・`SensorFrameInfo` | キャブの屋根の LiDAR（frame は `lidar_roof` のまま） |
| `/wl/sensors/lidar/rear`（`/frame_info`） | `/wl/back_lidar/cloud`（`/wl/back_lidar/meta`） | 同上 | 後フレームの後端の LiDAR（cad_wl の `rear`、下記） |

付け替えない（COARIA の名前のまま）もの: `/wl/command`（RAW の `MachineCommand`。実機の指令の境界はふつう連携先が定義する別のメッセージ型なので、**名前の付け替えではなく、定義が分かってから薄い中継を足す**）、`/wl/feedback`、`/wl/machine_io/{info,status,sensor_sync}`、`/wl/bridge_status`、`/clock`、`/tf_static`、深度画像（`--depth-cameras`、この例には入れない）、車輪速（この例のセットに無い）。`/wl/joint_states`（真の関節角）はプロファイルを使うと出ない（真値で、センサーではない）。

シミュレーションしていないもの（表の `not_simulated`）:

- **モデルの無い種類のセンサー（例: ひずみ）**: センサーセットには宣言だけ書ける。`cad_wl_multi_sensor` には例として種類 `strain` を 1 つ宣言してあり（`unsupported` に数える）、何も出さない。作り物の値は出さない。
- **姿勢の推定値**: 実機のスタックの GNSS による姿勢の推定値で、センサーではない。COARIA はこれに当たるオドメトリを出さない（真値は評価用の `/coaria_eval` の下に、二重の opt-in のときだけ）。基準点の違い（下記の残り）はそのまま。

センサーセット `cad_wl_multi_sensor/0.1`（`configs/machine_io/suites/cad_wl_multi_sensor.yaml`、opt-in。`cad_wl_canonical` の既定は `cad_wl_basic` のまま）: よくあるセンサーの種類と数（GNSS 2、IMU 3、屈曲のエンコーダ）を、モデルがある範囲で並べ、モデルの無い種類の宣言の例（ひずみ）を 1 つ加えた例。**取付位置は実機のものではない**。公開の CAD の寸法から決めた仮の値。

| センサー | link | xyz (m) | 根拠 |
|---|---|---|---|
| `gnss_front`・`gnss_rear`・`imu_rear`・`articulation_encoder` | `cad_wl_basic` と同じ | 同じ（§4.5） | 名前・値とも同じなので、トピックも `cad_wl_basic` と同じ |
| `imu_front` | `front_body` | (0.5, 0, 0) | ヒンジの 0.5 m 前、前フレームの中 |
| `imu_cab` | `rear_body` | (0.95, 0, 1.5) | キャブ（x 0.27〜1.62）の中央、床（地面から約 1.4 m）の 0.1 m 上 |
| `strain` | `boom`（仮置き） | (0, 0, 0) | 宣言だけの例。出力しない |

車輪速は入れていない（この例のセットには無い）。カメラと LiDAR はセットではなくブリッジの指定（`--cameras ego --lidars roof,rear`）。LiDAR の 2 台目 `rear` は cad_wl だけにある取付（`coaria.robots.lidar_mounts`、親は後フレーム、(-1.9, 0, 1.25)、水平。フードの後端（x -1.7、高さ 1.16）の後ろで、カウンターウェイトの上面（0.6）から 0.65 m の仮想の台の上、地面から 2.05 m。`gnss_rear` のアンテナの 0.3 m 後ろ。公開のメッシュに縦のレイを当てて決めた）。[ros2_sensors.ja.md](ros2_sensors.ja.md) §17。

確認: ホストの `tests/test_topic_map.py`（表の検査、元がすべてその構成で出ること、型、重複・不正な名前・`/coaria_eval`・衝突の拒否、既定は付け替えないこと、セットと取付）。Docker の `tests/test_ros2_topic_map.py`（Mock、ROS のグラフで先の名前・型があり元の名前が無いこと、ほかのトピックは元の名前のまま、メッセージが先の名前で届くこと、既定では付け替えないこと）と `tests/test_ros2_topic_map_genesis.py`（Genesis の cad_wl、LiDAR 2 台の点群が先の名前で届き、stamp は取得時刻、frame_id が別々）。`/wl/machine_io/info` の `sensor_topics` が先の名前でグラフにあることも確かめる。

残り（未対応・未確認）:

- 同梱の表の名前はすべて例（暫定）。実機のスタックの名前・型・QoS・frame_id に合わせるときは、自分の表を書く。
- COARIA の制御器ノードとサンプルは元の名前で購読するので、`--topic-map` と一緒には動かない（ブリッジだけが付け替える）。利用者のノード（付け替えた名前）で使う前提。
- 実機の指令の型への中継（メッセージ定義が要る）。実機の姿勢の推定値との基準点・frame の違い。
- 取付位置（GNSS・IMU・カメラ・LiDAR）はどれも実機のものではない。

## 8. 直接経路（ROS なし）

```python
from coaria.machine_io import load_profile, load_suite, MachineIoBackend, make_controller
from coaria.backends.mock_machine import MockMachineBackend

profile = load_profile("configs/machine_io/profiles/wl_ecu_example.yaml")
suite = load_suite("configs/machine_io/suites/cad_wl_basic.yaml")
backend = MachineIoBackend(MockMachineBackend(), profile, suite)   # Genesis も同じ形
controller = make_controller(profile)
backend.connect(); obs = backend.reset(seed=0)
state = controller.init()
# 毎周期: 意図を作り（利用者の経路追従）、RAW にして送る
state, raw, info = controller.encode(state, intent_cmd, obs.machine, obs.sensors)
backend.send_command(raw)
obs = backend.step(backend.ticks_per_command)
```

`obs.sensors` は、その step の間に放出されたセンサー値（取得時刻順）。`obs.machine` は RAW の出力だけの `MachineFeedback`。真値は `obs` に入らない（`obs.state` は既定値の `RobotState()`）。この Backend の `capabilities.state_source` は `"measured"`、ほかの Backend（Genesis・Mock・`SiteJointBackend`）は `"ideal"`（理想の値。非推奨の別名 `"privileged"`（契約 0.4.x の間））。フィールドごとの出どころと実機での得方は [interface_contract.ja.md](interface_contract.ja.md#観測の値の出どころ暫定) の「観測の値の出どころ」。

- `encode` の最後の引数 `now`（`Stamp`）は省略でき、省略するとフィードバックの stamp を使う。reset 直後の観測にはセンサー値が無いので、最初の 1 周期は低レベル制御器が fallback を出す。
- プロファイルとセンサーセットをまとめて読むには `load_bound("wl_ecu_example")`（ID か YAML のパス。センサーセットはプロファイルが指すもの）。
- 1 周期ごとの繰り返しは `coaria.machine_io.episode.run_profiled_episode(backend, policy, controller, ProfiledRunConfig(steps=...))` にある。
- アルゴリズム側のサンプル `coaria.machine_io.samples.GnssPathFollowerPolicy`: 前後 2 つの GNSS アンテナと屈曲のエンコーダ（センサー）から後車軸の位置と方位を解き、GNSS の遅れの間は IMU のヨーレートと車輪速で進める。その姿勢で pure pursuit を回し、意図を出す。取付位置と map 原点はセンサーセット（公開する契約の情報）から読む。
- Mock（`MockMachineBackend`）は、センサーのために後車体の平面の姿勢を積分する（cad_wl の長さ: 後車軸 → ヒンジ 1.65 m、ヒンジ → 前車軸 1.65 m。滑りなし、平地 z = 0）。ブーム・バケットのリンクの位置は近似。この姿勢は特権の `sensor_taps()` / `ground_truth()` からだけ読め、`observe()` には入らない。

## 9. 自分の機械のプロファイルを足す

1. 実機が受け付ける入力の形式を決める（`ecu` / `joint_rate` / `cab_lever`）。
2. `raw.inputs` を書く: チャネル名、単位（語彙: `1`、`permille`、`percent`、`V`、`mA`、`rad`、`rad/s`、`m/s`、`1/m`、`deg`、`mm`、`bool`、`enum`、`rpm`、`bar`、`m`、`N m`、`N`）、電気的・機械的な範囲、中立値。範囲外はシミュレーションでも拒否される。
3. `raw.outputs` に、その入力形式で読み返せる量だけを書く（読めないなら空）。
4. `calibration` に、各 RAW チャネルが正規化入力のどれに、どの曲線で対応するかを書く（不感帯は平らな区間）。覆わない正規化入力は `constants` に書く。
5. `raw.fallback` に、指令が途切れたときに実機（の ECU・ドライバ）が取るはずの値を書く（分からなければ解放＋ブレーキ）。
6. `actuators` に応答（むだ時間、時定数、速度制限）を書く。同定値がリポジトリに置けないものなら `identified.path` でリポジトリの外を指す。
7. センサーセットを書く（実機に付いているセンサー、取付位置、周期、遅れ、雑音）。
8. 検証: `python -m coaria.machine_io.check configs/machine_io/profiles/<id>.yaml`（読み込み、往復の誤差、低レベル制御器の出力範囲、sha256 を表示）。Mock で閉ループの例を回す。
9. ID か内容を変えたら `version` を上げる。同じ ID で中身が違うと sha256 で拒否される。

## 10. 実機のドライバのつなぎ方（実装しない）

- 実機側のドライバは、RAW の `MachineCommand` を受けて、その機械の電気信号・CAN・レバーの駆動に変える。Protocol は次の形（`coaria.core.machine_io`）:

```python
class RawCommandSink(Protocol):
    schema: MachineSchema                       # RAW スキーマ
    def write(self, cmd: MachineCommand) -> None: ...   # 検証は validate_command と同じ
```

- CAN の場合は、プロファイルの `can` 節から `CanCodec` を作り、`encode(values, counter)` でフレームを得られる。送信（SocketCAN 等）は利用者の実装。
- ドライバは、ホストの単調時計で通信を独自に監視する。
- 実機の ROS domain と SIM の domain は分ける。COARIA のノードは SIM domain でだけ起動する（ros2.ja.md §9）。

## 11. 手元の機械モデルの opt-in（配布しないモデル）

- リポジトリに含めない手元の機械モデル（種類はホイールローダーだけ）は、既定では読み込まず、opt-in のときだけ使える。ファイルの場所と名前はリポジトリに書かず、git の対象外のローカルマニフェスト（`configs/local/local_models.toml`、または環境変数 `COARIA_LOCAL_MODELS` が指すファイル）にだけ書く（`coaria.local_models`、例は `configs/local_models.example.toml`）。マニフェストに載り、その `dir` がある機種だけが登録される。自分の機械を持ち込む一般の方法は、機械パッケージ（[extending/tutorial_own_machine.ja.md](extending/tutorial_own_machine.ja.md)）。
- ホスト: `COARIA_ALLOW_PRIVATE_MODELS=1` を設定し、マニフェストがそのモデルを載せていて `dir` がある場合だけ `--model <name>` が使える。表の名前（= モデルの名前）は `local_` で始める。この接頭辞で始まる名前は、マニフェストがなくても配布しないモデルとして扱う。`private = true` は省いてよい（`private = false` はエラー）。
- 各表は、COARIA がそのモデルに使う数値も持つ（追跡するコードには置かない）。マニフェストを読むときに確かめる（有限の数。壊れた項目は警告を出して外し、公開のモデルはそのまま動く）: `wheel_radius_m`（> 0）、`spawn_height_m`（出現時のベースリンクの高さ、> 0）、`bucket_edge_xz_m` と `bucket_lip_xz_m`（バケットのリンク座標の `[x, z]`）、`dig_boom_rad`（掘削の姿勢のブーム角、0 以上 pi/2 未満）、`edge_x0_m`（開始の姿勢の刃先の x、> 0）。省略できるもの: `bucket_mesh_offset_m`（`[x, y, z]`、既定 0）、`bucket_x_min_m`（既定 0.04）、`note`、`kind = "wheel_loader"`（これだけ）。ファイル: `xacro`、`bucket_mesh`（`dir` からの相対）。例は `configs/local_models.example.toml`。
- 名前が `local_` で始まらない表は、警告を出して無視する。
- Docker: `scripts/ros2_machine_io.sh --private-models <command>` で `docker/compose.local-models.yaml` を重ねる（手元の機械モデルのフォルダとローカルマニフェストを読み取り専用でマウントし、`COARIA_ALLOW_PRIVATE_MODELS=1` を立てる）。フォルダは、このリポジトリの `assets/<名前>` を環境変数 `COARIA_LOCAL_ASSETS` で指す（既定 `assets/local`。`assets/models` は指せない）。コンテナの中でも同じパスにマウントするので、マニフェストの `dir` はリポジトリからの相対パス（`assets/<名前>/...`）で書く。マニフェストが別の場所にある場合は `COARIA_LOCAL_MODELS_FILE` で指す。ホストにフォルダかマニフェストが無ければ拒否する。イメージには入らない（ビルド時に検査）。既定のコンテナ（ros2・ros2-genesis・mio・ext-topics）では、git の対象外の `configs/local/`（マニフェスト、ローカルのプロファイル）も tmpfs で隠す。`--private-models` のときだけ、マニフェストと `configs/local/machine_io`（`COARIA_LOCAL_PROFILES_DIR`、無ければ作る）を読み取り専用で重ねる。
- 同じ `--private-models`（最初の引数）を `scripts/ros2_docker.sh`（Genesis のコマンド `*-genesis` だけ。Mock のイメージには Genesis が無いので拒否する）と `scripts/ros2_ext_topics.sh`（`ext-topics`・`bridge`・`samples` のすべてのサービス）にも付けられる。重ねるファイルはそれぞれ `docker/compose.local-models.ros2-genesis.yaml`、`docker/compose.local-models.ext-topics.yaml`（中身は同じ: 読み取り専用のマウント 3 つと `COARIA_ALLOW_PRIVATE_MODELS=1`）。フラグが無いときは重ねない。ホストでの確かめ方は共通の `scripts/private_models_optin.sh`。
- テスト: `tests/test_ros2_config.py` の `test_container_private_models_mount_is_read_only`（フラグ付きのコンテナだけ。手元の機械モデルが見えて、書き込めないこと）と `test_container_hides_private_files`（フラグ無しだけ。`assets/` に `models` のほかが見えないこと）。イメージのビルドの最後に、`assets/local*`、`assets/` の下の `*.xacro`、`local_models.toml` が無いことを `find /` で確かめる。
- 確かめたこと: フォルダを `COARIA_LOCAL_ASSETS` で指すと、ホストの `assets/<名前>` がコンテナの同じパスに読み取り専用でマウントされる（`docker compose config` で確認）。フラグ付きのコンテナを、この形で実行したことはない。
- 屈曲の角度の上限: 低レベル制御器が使う上限は min(COARIA の 40 度, モデルの関節の止め)。`geometry_from_urdf` が屈曲の関節の `<limit>` を読む（モデルの止めが 40 度より狭い場合は、その止めの値になる）。上限は左右で 1 つの値で、0 の側は無視する（URDF では書かれていない lower / upper が 0 になるため）。片側だけの止めは表せず、もう片方の値（なければ 40 度）を両側に使う。プロファイルの `articulation_limit_deg` は、`from_model` のときはモデルの上限を狭めることしかできない。Genesis のバックエンドは、これとは別に関節の目標を URDF の止めで切る。
- 生成した URDF などは `outputs/`（git の対象外）に置く。手元の機械モデルのファイルや寸法をコミット・引用しない。プロファイルは寸法を `geometry: {from_model: <name>}` で実行時に読む。
- 既定の動作・テスト・CI は公開のモデル（cad_wl。`assets/models` が要る）と Mock だけで動く。

## 12. 対象外

- 実機のドライバ（USB シリアル・マイコン、SocketCAN、ECU）。
- 実機の指令の型への中継（メッセージ定義が分かってから）、手動・自動の切り替え。
- ひずみ・温湿度・カメラ・LiDAR のこの契約での出力（カメラ・LiDAR は既存の経路）。
- DBC ファイルの読み込み（YAML の部分集合だけ）、CAN の調停や bus の時間。
- GNSS のマルチパスや遮蔽、自己位置推定そのもの（サンプルだけ）。
- 油圧ショベルなど、ほかの機械の RAW プロファイル（関節レベルの指令とセンサーセットは §4.8）。

## 13. E2E の計測（cad_wl、暫定のパラメータ、1 回ずつ）

`scripts/run_machine_io_e2e.sh --backend mock --rtf 2` と `--backend genesis --rtf 1`（cad_wl、平地、CPU、コンテナ `coaria:ros2-mio`）で、3 プロファイル × 4 シナリオ（straight 30 m、turn = L 字 (0,0)–(20,0)–(20,20)、implement = 作業装置の順序、expiry = 低レベル制御器を止める）を回した。アルゴリズムはサンプル（GNSS ローカライザ、pure pursuit、作業装置の順序）で、真値は評価用の記録だけが読む。集計は `scripts/plot_machine_io.py`。

- 生データ: [bench/machine_io_e2e_cad_wl_summary.csv](bench/machine_io_e2e_cad_wl_summary.csv)（1 行 1 実行）、[bench/machine_io_e2e_cad_wl_turn.csv](bench/machine_io_e2e_cad_wl_turn.csv)、[bench/machine_io_e2e_cad_wl_expiry.csv](bench/machine_io_e2e_cad_wl_expiry.csv)、Genesis の個別の計測 [bench/machine_io_genesis_measured_cad_wl.txt](bench/machine_io_genesis_measured_cad_wl.txt)。
- 24 回すべて終了条件に届いた（ゴール、順序の完了、期限切れの後の記録）。RAW の拒否 0、センサーの取りこぼしと待ち行列のあふれ 0。
- Genesis: 経路からのずれの最大は straight 1.30〜1.69 m、turn 4.88（ecu）/ 3.03（joint_rate）/ 8.91 m（cab_lever）。turn のずれは角を外側に膨らむ分（最小旋回半径 5 m の pure pursuit と応答の遅れ）。サンプルの推定の誤差の最大 0.083〜0.128 m。低レベル制御器の encode → ブリッジの適用は p95 5.1〜9.4 ms（壁時計。9.4 は ecu の expiry の 1 回で、ほかは 6.1 以下）。RTF 0.998〜1.000。expiry: 最後の RAW から 150 ms で EXPIRED、fallback が適用され、停止まで 0.24〜0.39 s、0.20〜0.38 m（1.5〜1.6 m/s から）。
- Mock も同じ傾向（turn 3.23〜7.41 m、推定の誤差の最大 0.067〜0.077 m）。
- Genesis の overrun（周期に間に合わなかった刻み）は実行によってばらつく。ecu の implement・expiry は記録の実行で 98 / 29、同じ条件でさらに 2 回ずつ測ると 1〜14。ほかの実行は 1〜6。RTF はどれも 1.0。
- 図: ![turn](images/machine_io_e2e_turn.png) ![expiry](images/machine_io_e2e_expiry.png)
- 性能の目標ではない。RAW の出力の雑音・遅れ、センサーの値、応答はすべて仮。
- `wl_ecu_example`（ecu）の 8 回は §4.1 の生指令のチャネル（版 0.2）で測った。ほかの 16 回とは別の実行で、条件は同じ。

### 13.1 手元の機械モデル（配布しない）

`scripts/run_machine_io_e2e.sh --model <name> --backend genesis --rtf 1`（`--private-models` のコンテナ）で、手元の機械モデルでも同じ通し試験を手元で流せる。プロファイルは公開のものの `geometry.from_model` だけを書き換えた手元のファイル（`configs/local/`、git の対象外）を使い、生データ・ログ・時系列は手元の `runs/`（git の対象外）にだけ置き、コミットしない。

## 14. Genesis の IMU の加速度の性質（cad_wl、1 回）

§13 の Genesis の計測（[bench/machine_io_genesis_measured_cad_wl.txt](bench/machine_io_genesis_measured_cad_wl.txt)）で、`imu_rear` の比力 z が最小 −0.06、最大 14.79 m/s² になった。どこから来るかを調べた。

- 計測: `scripts/measure_imu_accel.py`（ホスト、ROS なし、Genesis 1.5.0 CPU、cad_wl、平らな地面、`cad_wl_canonical` と `cad_wl_basic` の `imu_rear` 100 Hz）。決まった RAW の指令の列で、静止 0–2 s、直進の加速 2–5 s（アクセル 0.25）、操舵 5–7 s、一定の屈曲で旋回 7–10 s、フルブレーキ 10–12 s。物理の 1 tick ごとに、雑音なしの比力（`ImuModel` と同じ差分）と、Genesis 自身のリンクの加速度（`get_links_acc`、`get_links_acc_ang` を取付点へ移したもの）を記録した。生データ [bench/imu_accel_cad_wl.csv](bench/imu_accel_cad_wl.csv)、図は `--plot` で作る。1 回の実行。
- **計算の誤りではない**: 直進の加速のあいだ、差分と Genesis の加速度の差は最大 0.093 m/s²。重力の向き（車体の傾き）、サンプルの周期（`rate_hz` が物理より遅いとき）、取付点への移し替えは、`tests/test_sensor_suite.py` の解析解の検査で確かめた。差分はサンプル周期の平均の加速度なので、1 tick の中の衝撃を Genesis の瞬間の値（最後の substep）より小さく見せることがある（ブレーキのとき、Genesis の最小 −47.6 m/s² の tick で差分は −24.7。差分の最小 −48.4 は別の tick）。
- **外れ値の出どころ**（雑音なし、1 サンプルごと）:

| 区間 | fx m/s² | fy m/s² | fz m/s² | 原因 |
|---|---|---|---|---|
| 静止（reset から 2 s） | −9.81〜1.24 | −0.15〜0.14 | −0.04〜14.93 | reset の姿勢が釣り合いの位置より上: 約 0.05 s 自由落下（比力 0、正しい。最初のサンプルは前の速度がないので +g）、着地の衝撃が 1 サンプル（fx −9.8、fz 11.1）、サスペンションで 14.9 まで、0.9 s で ±0.3、1.5 s で ±0.1 に収まる |
| 静止（1.0 s より後〜2.0 s、(1.0, 2.0]） | −0.07〜0.20 | 0.00〜0.00 | 9.52〜9.96 | 揺れの残り |
| 直進の加速 | 0.77〜1.73 | 0.00〜0.00 | 9.44〜9.99 | 外れ値なし |
| 操舵 | 0.00〜1.24 | −0.20〜2.09 | 9.58〜10.04 | 外れ値なし |
| 旋回（一定の屈曲） | −0.06〜0.75 | 1.97〜3.56 | 9.70〜9.90 | 外れ値なし（中央値の fy 3.1 は向心の加速度） |
| フルブレーキ（6.0 m/s から） | −48.4〜1.2 | −12.0〜22.8 | 1.6〜51.9 | 車輪のロック（200 tick 中 185 tick で少なくとも 1 輪が保持。記録の `wheels_held` と車輪の周速）と接触の衝撃（タイヤと地面の接触の解き方の細部は調べていない）。1 tick だけの値が多い（|fx| > 15 は 200 サンプル中 9 個）。止まるまで 0.88 s、平均の減速 6.9 m/s² |

- 当てはまらなかった候補: 車輪の支え（地形の箱）は平地では一度も動いていない（記録の `support_active` が 0）。`MachineIoBackend` の `step(1)` の繰り返しは、`sensor_taps()` を各 tick の物理の後に読むだけで、差分は Genesis 自身の加速度と一致する。屈曲は、一定の屈曲の旋回で外れ値を出さない。
- §13 の 14.79 は、この reset の直後の着地（そのテストは reset から加速を始め、最初の 200 サンプルを集める）。同じテストの 101–200 番目のサンプルは 8.46〜12.46 m/s²（センサーセットの雑音あり。そのテストは reset から加速するので、上の表の静止の区間はそのままは当てはまらない）。
- **フィルタ**: `params.accel_lowpass_samples` を N にすると、直前の N サンプルの比力を平均する（移動平均、遅れは (N−1)/2 サンプル。速度の変化の合計は変わらない）。ブレーキの区間で N = 5: fx −17.9〜0.5、N = 10: fx −11.0〜0.5、fz 4.6〜16.6。着地の山（ゆっくりした揺れ）はほとんど小さくならない（N = 10 で 14.6）。既定は 1（平均しない）: 衝撃と着地はシミュレーションの中では起きた運動で、実機の IMU にも衝撃は入る。実機の IMU の帯域（内部のフィルタ）に合わせたいときに、センサーセットで指定する。
- 利用者への注意: reset の直後のおよそ 1.5 s は、静止していても比力が揺れる。静止の判定や IMU のバイアスの推定は、その後で始める。フルブレーキや段差での 1 サンプルの大きな値は、アルゴリズムの側で外れ値として扱う。
- 図（雑音なし。細い線 = 1 サンプルごと、太い線 = 10 サンプルの平均）: ![IMU の比力](images/machine_io_imu_accel.png)
- 確かめていないこと: 坂・山・柔らかい地面、積荷、ほかのモデル、GPU、Genesis の `substeps` を変えたとき、繰り返しの実行。値は暫定の駆動モデルとサスペンションの結果で、実機のデータではない。
