# デモの動きを作っているコードの場所

[English](demo_motion.md) | 日本語

デモの機械を動かしているコードが、どのファイルにあるかをまとめます。動きを変えたいとき、足したいときの入口です。

- 対象のソース: `scripts/run_*.py`、`scripts/run_*.sh`、`src/coaria/policies/`、`src/coaria/control/`、`src/coaria/backends/`、`src/coaria/adapters/ros2/`（機種と運動モデルの選び方は [dynamics_scope.ja.md](dynamics_scope.ja.md)）。
- 式は [algorithms.ja.md](algorithms.ja.md) §9 にあります。この文書は「どこにあるか」と「何で止まり、何で次へ進むか」を書きます。
- パラメータの値は、すべてデモ用の暫定値です。機械や現場の値ではありません。

> **デモとサンプルの位置づけ**: COARIA に入っている建機の作業手順や動き（デモの上位の制御、建機の動き、複数台の連携、ROS 2 のサンプル）は、物理の挙動と描画の状態を確かめること、利用者に COARIA を紹介することを目的に用意したものです。実際のタスクプランナーや制御アルゴリズムは、利用する開発者が ROS 2 または Genesis の API を通じて作り、機械ごとに適用するものです。デモの上位の制御は参照実装ではなく、パラメータもデモ用の暫定値です。

## 目次

<!-- toc:start -->
- [1. 一覧](#1-一覧)
- [2. 制御の流れ](#2-制御の流れ)
- [3. ホイールローダーの掘削（run_dig.py）](#3-ホイールローダーの掘削run_digpy)
- [4. ダンプトラックへの積込み（run_truck_loading.py）](#4-ダンプトラックへの積込みrun_truck_loadingpy)
- [5. バックホウ・ブルドーザー・ダンプトラック（run_site.py）](#5-バックホウブルドーザーダンプトラックrun_sitepy)
  - [5.1 バックホウ（`ExcavatorDigPolicy`）](#51-バックホウexcavatordigpolicy)
  - [5.2 ブルドーザー（`DozerPushPolicy`）](#52-ブルドーザーdozerpushpolicy)
  - [5.3 ダンプとコンベヤ（`DumpTruckLoadPolicy`）](#53-ダンプとコンベヤdumptruckloadpolicy)
- [6. 複数台の連携（run_fleet.py）](#6-複数台の連携run_fleetpy)
  - [6.1 物理量を重ねた動画（テレメトリ）](#61-物理量を重ねた動画テレメトリ)
- [7. ROS 2 の上のルール（planner / tracker）](#7-ros-2-の上のルールplanner--tracker)
- [8. 走行の仕方](#8-走行の仕方)
- [9. 動きを変えたい・足したいとき](#9-動きを変えたい足したいとき)
<!-- toc:end -->

## 1. 一覧

動きはどれも、段階（phase）を順に進めるルールの手順です。学習した上位の制御ではありません。段階の中は、目標値への比例制御などの簡単なフィードバックで動かします。各段階は、次へ進む条件を満たさなくても、`phase_timeout`（30 s。site の上位の制御は 60 s）を過ぎると次へ進みます。

| デモ | 起動するスクリプト | 配置・設定 | 動きを決めるコード（上位の制御） | 指令を実行する側 | 動き方 |
|---|---|---|---|---|---|
| ホイールローダーの掘削 | [scripts/run_dig.py](../scripts/run_dig.py) | `GenesisWLConfig`（土山の位置）。`DigParams` の一部はスクリプトで決める | [`WheelLoaderDigPolicy`](../src/coaria/policies/wheel_loader_dig.py)（`DigParams`） | [`GenesisWheelLoaderBackend`](../src/coaria/backends/genesis_wl.py)（`_apply_action`） | 動力学的な型（既定）: Genesis の剛体。車輪と地面の摩擦で走る。`--motion kinematic` では運動学的な型 |
| ダンプトラックへの積込み | [scripts/run_truck_loading.py](../scripts/run_truck_loading.py) | [`truck_scenario.py`](../src/coaria/backends/truck_scenario.py)（`truck_loading_config`、`make_policy`） | [`TruckLoadingPolicy`](../src/coaria/policies/truck_loading.py)（`LoadingParams`、`LoaderGeometry`） | `GenesisWheelLoaderBackend`（`_apply_action`） | ローダーは上と同じ。トラックは動かない箱 |
| バックホウ（油圧ショベル。`cad_backhoe`、20 t 級の `cad_backhoe20`） | [scripts/run_site.py](../scripts/run_site.py) `--machine` | [`site_scenarios.py`](../src/coaria/backends/site_scenarios.py)（`build_scenario`） | [`ExcavatorDigPolicy`](../src/coaria/policies/site_scripts.py)（`ExcavatorScenario`） | [`SiteSimulator`](../src/coaria/backends/genesis_site.py)（`step`） | 動力学的な型（既定、CAD の機種だけ）: Genesis の剛体のクローラー（[`site_physical.py`](../src/coaria/backends/site_physical.py)）。`--motion kinematic` では運動学的な型 |
| ブルドーザー（`cad_dozer`） | 同上 | 同上 | `DozerPushPolicy`（`DozerScenario`）。地面を削る動作は `DozerCutPolicy`（5.2節） | 同上 | 動力学的な型（既定、`cad_dozer` だけ）: 剛体のクローラー。`--motion kinematic` では運動学的な型 |
| ダンプ＋コンベヤ（`cad_truck`） | 同上 | 同上 | `DumpTruckLoadPolicy`（`DumpTruckScenario`） | 同上 | 動力学的な型（既定、`cad_truck` だけ）: 剛体のダンプ。`--motion kinematic` では運動学的な型 |
| 複数台の連携（バックホウ＋ホイールローダー＋ダンプ2台） | [scripts/run_fleet.py](../scripts/run_fleet.py) | [`genesis_fleet.py`](../src/coaria/backends/genesis_fleet.py)（`FleetConfig`、`EXCAVATOR_GROUPS`、`FleetSimulator`） | `ExcavatorDigPolicy`、`TruckLoadingPolicy`、ダンプは `RouteDriver`（[`truck_route.py`](../src/coaria/policies/truck_route.py)）。配車の合図は `FleetDirector`（[`fleet_demo.py`](../src/coaria/policies/fleet_demo.py)） | `CrawlerUnit` / `KinematicSiteUnit` と `TruckUnit`（`site_unit.py`）、`PhysicalLoader`（`fleet_physical.py`）/ `KinematicLoader`（`parts/loader_kinematics.py`） | 動力学的な型（既定）: 4 台とも Genesis の剛体（バックホウとダンプは [`site_physical.py`](../src/coaria/backends/site_physical.py)、ホイールローダーは [`fleet_physical.py`](../src/coaria/backends/fleet_physical.py)）。`--motion kinematic` ではダンプだけ剛体で、ほかは運動学的な型 |
| ROS 2 の掘削・`raise_lower` | `python3 -m coaria.adapters.ros2.planner` / `tracker` / `bridge`（[ros2.ja.md](ros2.ja.md) §7） | ブリッジの `--backend`、`--scenario` | `WheelLoaderDigPolicy`、[`RaiseLowerPolicy`](../src/coaria/control/rule_sequence.py)。目標への追従は [`TargetTracker`](../src/coaria/control/target_tracking.py) | ブリッジの Backend（`mock` = `MockMachineBackend`、`genesis` = `GenesisWheelLoaderBackend` の `_apply_machine`） | Genesis なら剛体。駆動モデルのトルクで車輪を回す |

ほかのスクリプト:

- [scripts/run_matrix.sh](../scripts/run_matrix.sh)、[scripts/run_cad_matrix.sh](../scripts/run_cad_matrix.sh): 上の `run_*.py` を、機種・材料・カメラ・品質を変えて順に呼ぶだけです。動きのコードは持っていません。
- `coaria run`（[src/coaria/cli.py](../src/coaria/cli.py)、`configs/mock.toml`）: `mock` の Backend に [`ScriptedPolicy`](../src/coaria/policies/scripted.py)（いつも同じ一定の Action を出す玩具）をつなぐ、契約の往復の確認です。デモの動きではありません。
- `scripts/simulate.py`: `configs/sim/` の TOML ファイルを読み、上の `run_*.py` のどれかを起動します（[manual.ja.md](manual.ja.md) 4章）。動きのコードはありません。ファイルで決めるのは機械・場面・手法です。動きのパラメータで書けるのは、サイクル数か積込みの回数だけです。
- `configs/mock.toml` は `coaria run` 用です。デモの動きのパラメータは入っていません。

## 2. 制御の流れ

`run_*.py` のデモと複数台デモは、制御周期 20 Hz（物理 100 Hz の 5 tick ごと）で次をくり返します（ROS 2 の `PlannerNode` は既定で `period_ns=20_000_000`、50 Hz です）。

```mermaid
flowchart LR
  A[run_*.py のループ] --> B["上位の制御.act(観測)"]
  B -->|Action（4値）| C1["GenesisWheelLoaderBackend<br/>send_action → step"]
  B -->|SiteDriveCommand| C2["SiteSimulator<br/>send → step"]
  C1 --> D1["_apply_action<br/>関節: 位置制御（PD）<br/>車輪: 速度制御"]
  D1 --> E1["scene.step<br/>Genesis の剛体"]
  C2 -->|"動力学的な型（既定）"| D3["CrawlerUnit / TruckUnit<br/>関節: 位置制御（PD）<br/>履帯・車輪: 速度制御"]
  D3 --> E1
  C2 -->|運動学的な型| D2["KinematicSiteUnit.tick<br/>速度・角速度を積分<br/>地形の上に置く"]
  E1 --> F["observe()<br/>Observation / SiteState"]
  D2 --> F
  F --> A
```

- ホイールローダー（`run_dig.py`、`run_truck_loading.py`）: `pol.act(obs)` → `be.send_action(act)` → `be.step(ticks)`。指令は契約の `Action`（目標車速、目標屈曲角、ブームとバケットの目標角速度）です。
- cad_backhoe・cad_backhoe20・cad_dozer・cad_truck（`run_site.py`）: `policy.act(st)` → `sim.send(cmd)` → `sim.step(ticks)`。指令は暫定の `SiteDriveCommand`（`robots/site_commands.py` の `v`、`yaw_rate`、`joint_rates`、`conveyor_on`）で、契約の `Action` ではありません。機械レベルの `MachineCommand`（`core/machine.py`）とは別の型です。
- 複数台（`run_fleet.py`）: ループは `sim.step()` を呼ぶだけです。上位の制御は、`FleetSimulator.step` の中で `FleetDirector` が呼びます（§6）。
- 上位の制御の入力は、実機でも得られる値だけです。
  - ホイールローダー: `Observation.state`（車速、屈曲角、ブーム角、バケット角）と時刻。
  - `run_site.py`: `SiteState`（時刻、車体の位置・高さ・向き・前後の傾き（GNSS と IMU 相当）、車速、関節角）。
  - これに、作業の前に分かるシナリオの値（土山・トラック・コンベヤの位置、機械の寸法）を加えます。
  - 地形や積載の真値（`ground_truth()`）は、ログと評価にだけ使います。

## 3. ホイールローダーの掘削（run_dig.py）

```bash
PYTHONPATH=src python scripts/run_dig.py --machine cad_wl --material soil
PYTHONPATH=src python scripts/run_dig.py --material coarse_rock --cameras side,front,chase,closeup
```

- 上位の制御: [`WheelLoaderDigPolicy`](../src/coaria/policies/wheel_loader_dig.py)。パラメータは `DigParams`。
- `run_dig.py` が決めるパラメータ:
  - `dig_boom`: 機種ごとの校正値（`MODELS[model].dig_boom`）。
  - `approach_distance`: 土山の裾 ＋ 食い込み 3 m（`PENETRATION`）− 開始時の刃先の位置（`edge_x0`）。
  - `dump`: `--no-dump` で放土をしない。
- 使う観測: ブーム角、バケット角、車速、時刻。
  - 走った距離は、車速を積分した推測航法（`odom`）です。段階が変わるたびに 0 に戻します。
  - バケット床の対地角は `ブーム角 + バケット角`（`rel`）で近似します。
- ブームとバケットの指令は、目標角との差に比例する角速度です（`_p`、上限つき）。

| 段階 | すること | 次へ進む条件 |
|---|---|---|
| `prepare` | ブームを `dig_boom` へ。刃先を `attack` だけ下げる | ブームの誤差 < 0.02 rad、かつ `rel` の誤差 < 0.03 rad |
| `approach` | `approach_speed`（1.5 m/s）で前進 | `odom` ≥ `approach_distance`、または失速（1 m 走った後に車速 < `stall_speed` が `stall_time` 続く） |
| `crowd` | 0.8 m/s で前進しながら、ブーム・バケットを一定の角速度で上げる | `rel` ≥ 0.7 × `curl_rel`、または `crowd_max_time`（4 s） |
| `curl` | ブームを `carry_boom` へ、`rel` を `curl_rel` へ | `rel` ≥ `curl_rel` − 0.03、かつ ブーム > `carry_boom` − 0.1 |
| `reverse` | −1.5 m/s で後退。屈曲 `reverse_steer` | 後退した距離 ≥ `reverse_distance`（4 m）。`dump=False` なら `done` へ |
| `dump_raise` | ブームを `dump_boom` へ | ブーム > `dump_boom` − 0.05 |
| `dump` | バケットを返す（`rel` を `dump_bucket_rel` へ） | `dump_time`（4 s）経過 |
| `done` | 運搬姿勢で保持 | — |

- 終わり: `done` に入って 1.5 s、または `--seconds`（既定 40 s）。
- 段階の記録: `report.json` の `"phases"`（`[時刻, 段階]` の並び）と、`log.csv` の `phase` 列。最初の `prepare` は記録しません（移ったときだけ記録）。

同じ上位の制御を Mock の機械で動かし、段階が切り替わる様子を描きました。土山がないので、`approach` は走った距離（4 m）で終わります。

![Mock での掘削の段階、車速、ブーム角、rel](images/demo_motion/dig_phases_mock.png)

*Mock（`WheelLoaderDigPolicy` → `TargetTracker` → `MockMachineBackend`、制御 20 Hz、地形なし）の1回の実行です。点線が表の閾値です（`crowd` は rel が 0.7 × `curl_rel` を超えると `curl` へ）。Mock はバケット角の下限が −1.0 rad なので、`dump` で rel が `dump_bucket_rel` まで下がりません。Genesis で土山を掘ったときの図は [algorithms.ja.md](algorithms.ja.md) §9 にあります。作り方: `scripts/docs_figures/demo_motion.py dig`。*

## 4. ダンプトラックへの積込み（run_truck_loading.py）

```bash
PYTHONPATH=src python scripts/run_truck_loading.py
PYTHONPATH=src python scripts/run_truck_loading.py --cameras truck_side,bed,chase,overview
```

- 上位の制御: [`TruckLoadingPolicy`](../src/coaria/policies/truck_loading.py)。パラメータは `LoadingParams`、機械の寸法は `LoaderGeometry.from_spec`（URDF から）。
- 配置: [`truck_scenario.py`](../src/coaria/backends/truck_scenario.py)。
  - `truck_loading_config`: トラックの位置 `TRUCK_POSE`、地形の範囲、`--passes` から荷台の狙い（`bed_x_targets`）。
  - `make_policy`: 開始位置を後軸の位置にずらして、上位の制御を作る。
- 使う観測: 車速、屈曲角、ブーム角、バケット角、時刻。
  - 自分の位置（後軸の x, y, 向き）は、車速と屈曲角から屈折式車両の式で求めます（`_odometry`、推測航法）。GNSS も真値も使いません。
  - トラックの位置は、作業前に分かっている値（`LoadingParams.truck_pose`）を使います。
- 線の追従（`_follow`）: 前軸の横ずれと向きの誤差から、屈曲角の指令を決めます。

| 段階 | すること | 次へ進む条件 |
|---|---|---|
| `prepare` | 掘削の姿勢にする（掘削と同じ） | 掘削と同じ |
| `approach` | 掘る線に沿って前進（ブームが下りていなければ 0.6 m/s） | 推測した x ≥ `dig_end_x`、または失速 |
| `crowd` | 掘削と同じ | 掘削と同じ |
| `curl` | 運搬姿勢へ | 掘削と同じ |
| `reverse_turn` | 後退。最初の `breakout`（1 m）は真っ直ぐ、その後 `turn_steer` で屈曲 | 向き ≤ `turn_heading`（−50°）、または 9 m 後退 |
| `to_truck` | `dump_goal` の線に沿ってトラックの横へ。ブームを `dump_boom` へ | 残りの距離 ≤ 0.03 m。残り 3 m でブームが上がっていない、または残り 6 m で `truck_ready` が False なら止まって待つ |
| `dump` | バケットを返す | `dump_time`（3 s）経過 |
| `back_off` | 0.8 m/s で後退。刃先がトラックの側面から出るまでブームを上げたまま | 必要な距離を後退。最後の杯なら `park`、ほかは `return_turn` |
| `return_turn` | 逆の屈曲で後退 | 向き ≥ `return_heading`（−15°）、または 9 m 後退 |
| `prepare_dig` | 運搬姿勢のまま、次の掘る線（`dig_line_ys`）に合わせる | 線にそろう、または x ≥ `dig_end_x` − 3 m。`approach` へ戻る |
| `park` | ブームとバケットを下ろす | 3 s 経過 |
| `done` | 保持 | — |

- 終わり: `done`、または `--seconds`（既定 160 s）。
- 段階の記録: `report.json` の `"phases"`（`[時刻, 段階]`）、`log.csv` の `phase` と `pass` 列。放土のたびの推測航法の誤差は `"dumps"` にあります。

2杯積み込むときの、上から見た経路です。V 字に後退してトラックの横へ進み、戻って次の掘る線へそろえる様子が分かります。

![積込みの経路（上から）と段階の時間](images/demo_motion/truck_loading_path.png)

*Genesis を使わない運動学的な型のローダー（`backends/parts/loader_kinematics.py` の `KinematicLoader`、滑りなし、`yaw_rate_scale=1`）で、配置は `truck_scenario.truck_loading_config`（cad_wl、2杯）と同じにした1回の実行です。トラックは輪郭を描いただけで、シミュレーションしていません。★は各杯の `dump_goal`（後軸の停止点）、破線はそこからバケットの刃先までの届く距離です。赤の線は 0.15 m 以上削れた所です。Genesis での結果（cad_wl と cad_truck）は [images/plot_truck_cad_wl.jpg](images/plot_truck_cad_wl.jpg) です。作り方: `scripts/docs_figures/demo_motion.py truck`。*

![bed カメラで見た荷台の積荷と、2杯目のダンプの側面](images/algorithms/truck_bed_passes.jpg)

*Genesis（`run_truck_loading.py` と同じ組み立て）での荷台の様子です。上段は1杯目・2杯目の後の荷台（3.7 m³、6.9 m³）、下段は2杯目のダンプ（t ≈ 67 s）。cad_wl・crushed_stone・cad_truck・CAD のプラント・2杯の1回の実行です。algorithms.md §1.11 と同じ画像です。作り方: `scripts/docs_figures/genesis_shots.py truck_bed`。*

## 5. バックホウ・ブルドーザー・ダンプトラック（run_site.py）

```bash
PYTHONPATH=src python scripts/run_site.py --machine cad_backhoe
PYTHONPATH=src python scripts/run_site.py --machine cad_dozer --cameras side,chase,closeup,overview
PYTHONPATH=src python scripts/run_site.py --machine cad_truck --cameras side,front,chase,overview
PYTHONPATH=src python scripts/run_site.py --machine cad_backhoe20 --motion kinematic
```

- 機種と上位の制御の組み合わせは [`build_scenario`](../src/coaria/backends/site_scenarios.py) で決めます。土山・コンベヤの位置、初めの関節角、カメラの位置もここです。
- 上位の制御はすべて [`site_scripts.py`](../src/coaria/policies/site_scripts.py) にあります。共通の段階の管理は `_Phased`（`_goto`、`_tick`）です。
- 指令は、走行の速度・旋回の角速度・関節の角速度です。運動学的な型では、`KinematicSiteUnit.tick`（[`site_unit.py`](../src/coaria/backends/site_unit.py)）が上限をかけて積分します（§8）。
- 終わり: `done` に入って 1.5 s、または `--seconds`（既定 180 s。`--motion kinematic` では 90 s）。
- 段階の記録: `report.json` の `"phases"`。**並びは `[段階, 時刻]`** で、ホイールローダーと逆です。`log.csv` の `phase` 列にもあります。

| `--machine` | 上位の制御 | シナリオのパラメータ |
|---|---|---|
| `cad_backhoe` | `ExcavatorDigPolicy` | `ExcavatorScenario(...)`（小さい機械に合わせた値、`size=0.55`） |
| `cad_backhoe20` | `ExcavatorDigPolicy` | `ExcavatorScenario(...)`（`cad_backhoe` の配置の長さを 2.2 倍して丸めた値、`size=0.55 × 2.2`。掘る深さ、引く速さ、巻き込みの角度は別に決めた値） |
| `cad_dozer` | `DozerPushPolicy` | `DozerScenario()` |
| `cad_truck` | `DumpTruckLoadPolicy` | `DumpTruckScenario(load_x, dump_x, creep=1.2, tip=-0.85)`。`load_x` はコンベヤの落下点と荷台の位置から計算 |

### 5.1 バックホウ（`ExcavatorDigPolicy`）

- バケットピンの通り道（半径 r、高さ z）を決め、`ExcavatorIK.solve` でブームとアームの目標角にします。バケットは目標角を直接決めます。
- 追従: `_track` が `ゲイン ×（目標角 − 今の角）` を角速度の指令にします（ゲイン 2.5、`dig` では 4.0、`dump` では 3.0）。旋回も同じです。上限は機械の `joint_speed` で、`site_unit.py` の `tick` がかけます。
- 土山の表面の高さは、円錐台の既知の形から計算します（`_surface`）。地形の真値は読みません。
- 掘る深さは、サイクルごとに `depth_step` ずつ深くします。

| 段階 | すること | 次へ進む条件 |
|---|---|---|
| `to_dig` | 掘削の方位へ旋回し、土山の上にバケットを構える | 目標角との差 < 0.05 rad |
| `penetrate` | 食い込む | 目標角との差 < 0.05 rad、または 4 s |
| `dig` | 引き寄せる（`dig_speed` でピンを手前へ、バケットを巻く） | 引き寄せの距離を走り切る |
| `curl` | 巻き込んで持ち上げる | （目標角との差 < 0.06 rad、または 4 s）かつ `dump_ready` |
| `swing_dump` | 放土の方位へ旋回 | 目標角との差 < 0.06 rad |
| `dump` | バケットを開く | 3 s。`cycles` 回に達していなければ `to_dig`、達したら `home` |
| `home` | 終わりの姿勢へ | 目標角との差 < 0.05 rad |
| `done` | 何もしない | — |

`--dig-area`（[manual.ja.md](manual.ja.md) 6.7節）を付けると、どちらのバックホウでも、`build_scenario` は `ExcavatorTrenchPolicy`（`TrenchScenario`）を返します。段階は同じで、正面に溝を掘ります。

- 経路は、バケットのいちばん低い点の通り道です。バケットの傾きも決めておくので（`attitudes`）、背が刃先より深く削ることはありません。
- `dig` は、刃先を半径 `reach[0]` から `reach[1]` まで、同じ深さで引きます。サイクルごとに `layer` ずつ深くし、`depth` まで掘ります。
- `curl` は、溝の底で巻き込んでから、まっすぐ上げて溝から出します。旋回はその後です。
- 溝の横にダンプトラックがいるとき（`run_scene.py --policy trench`、`TrenchLoading`）は、荷台の上でバケットを開きます。開く場所は、サイクルごとに荷台の前後へずらします。ダンプトラックには当たらないように動きます（[contacts.ja.md](contacts.ja.md) §2）。

`run_scene.py --policy pit`（`PitDrive`）は、どちらの運動モデルでも使えるサンプルです。ブレードかローダーのアームを上げ、`--dig-area` の真ん中まで 1 m/s で走り、3 s 待ってから、範囲の端の 5 m 先まで走ります。走った距離は、報告された車輪か履帯の速度から数えます。かじ取りはしません。

`run_scene.py --policy strip`（[`LoaderCutPolicy`](../src/coaria/policies/loader_cut.py)）は、ホイールローダーで平らな地面を薄く削るサンプルです。1 層ごとに `cut` → `curl` → `carry` → `raise` → `dump` → `reverse` と進みます。

- `line(x)` が、刃先の高さの目標です。勾配 0.2 で下がり、`layer` の深さで進み、また上がります。
- `arm(...)` は、車体の高さと前後の傾きから、刃先を目標の高さに置くブームとバケットの角度を求めます。バケットの底は、ほぼ水平（−0.06 rad）に保ちます。ブームが下限にあるときは、バケットをさらに傾けます。
- 位置と姿勢は `SiteState`（`SceneMachine.state()`、理想の値）から取ります。

`dump_ready` は複数台デモの配車の合図です。`run_site.py` では常に True です。

`cad_backhoe` で3サイクル掘ったときの、段階・各関節の角度・バケットの中の土量です。

![バックホウの段階、関節角と目標、バケットの土量](images/demo_motion/backhoe_phases.png)

*`SiteSimulator(build_scenario("cad_backhoe"))` をカメラなし（Genesis のシーンを作らない）で動かした1回の実行です（運動学的な型）。破線は上位の制御が `_track` に渡した目標角、実線は実際の角度です。角度は関節の速さの上限で、目標に遅れて追いつきます。土量はログ用の真値（`ground_truth().payload_volume`）で、上位の制御は読みません。作り方: `scripts/docs_figures/demo_motion.py backhoe`。*

Genesis で描画した1サイクルです。

![cad_backhoe の1サイクル（penetrate、curl、swing_dump、dump）](images/demo_motion/cad_backhoe_strip.jpg)

*cad_backhoe の1サイクルを4コマで示します: penetrate（2.6 s）→ curl（6.8 s）→ swing_dump（8.7 s）→ dump（11.1 s）。side カメラの切り出しです。放土は向こう側なので、落とした土は見えません。`build_scenario` で cycles=1 にした1回の実行です。作り方: `scripts/docs_figures/genesis_shots.py backhoe_strip`。*

### 5.2 ブルドーザー（`DozerPushPolicy`）

- ブレードの上げ下げは、目標角との差に比例する角速度（ゲイン 2.0）です。
- 進路の保持（`_heading`）: 向きの誤差と横ずれから旋回の角速度を決めます（±0.3 rad/s まで）。
- 押す区間は `DozerScenario.passes`（x の始まりと終わり）です。

| 段階 | すること | 次へ進む条件 |
|---|---|---|
| `lower` | ブレードを `blade_down` へ（始点の手前なら 0.5 m/s で進む） | 誤差 < 0.01 rad |
| `push` | `push_speed`（1.1 m/s）で押す。動力学的な型では失速のやり直し（`stall_retry`）: 押し始めて 2 s 後から、速さ 0.1 m/s 未満が 1.5 s 続くと、ブレードの目標を 0.05 rad 上げて押し続ける（1 回の区間で最大 0.2 rad） | x ≥ 区間の終わり |
| `raise` | 止まってブレードを `blade_up` へ | 誤差 < 0.02 rad |
| `reverse` | `return_speed`（−1.4 m/s）で後退 | x ≤ 区間の始まり − 1 m。区間が残っていれば `lower`、なければ `done` |

`cad_dozer` で2回押したときの、位置・ブレードの角度と、終わった後の地形の変化です。

![ブルドーザーの位置、ブレード角、地形の高さの変化](images/demo_motion/dozer_push.png)

*`SiteSimulator(build_scenario("cad_dozer"))` をカメラなしで動かした1回の実行です（運動学的な型）。下の図は、終わった後の高さから初めの高さを引いたものです。赤（削れた所）は初めの土の列、青（盛られた所）は押し出した先の山と、ブレードの両端からこぼれた土です。作り方: `scripts/docs_figures/demo_motion.py dozer`。*

![cad_dozer が押している最中の chase カメラと closeup カメラの画像](images/demo_motion/cad_dozer_berm.jpg)

*Genesis で、cad_dozer が押している最中（t ≈ 8 s）を chase カメラ（上）と closeup カメラ（下）で同じ時刻に撮りました。ブレードの前の三日月形の押土と、両脇に残る土の列を見てください。1回の実行です。作り方: `scripts/docs_figures/genesis_shots.py dozer_berm`。*

**地面を削る動作（`DozerCutPolicy`）**: `--dig-area` と `--pit-entry` を付けると（[manual.ja.md](manual.ja.md) 6.7節）、上の動作の代わりにこの動作になります。1 回ごとに `cut` → `raise` → `reverse` と進みます。

- `line(x)` は、刃先の高さの目標です。傾き 0.25 で地面に入り、その回の深さ（1 回ごとに 0.1 m 深くなる）で水平に進み、範囲の終わりの手前で上がります。
- `edge(...)` は、`SiteState`（車体の高さと前後の傾き、リフトの角度）から刃先の高さを計算します。リフトの角速度は、目標との差に比例します（ゲイン 3.0、±0.25 rad/s まで）。
- 止まりかけたときの対処: `cut` が始まって 3 s たった後、速度が 0.15 m/s 未満の状態が 1 s 続くと、その回の目標を 0.02 m 上げます。
- 進路の保持では、0.06 rad/s 以上の旋回だけを指令します。強く押しているブルドーザーは、それより小さい旋回についていけず、旋回の制御が左右の履帯を逆に回してしまうためです。
- 写して使うための出発点です。値は `DozerCutScenario` にあります。

### 5.3 ダンプとコンベヤ（`DumpTruckLoadPolicy`）

- 位置の追従（`_goto_x`）: `0.8 ×（目標の x − 今の x）` を速度の指令にします（上限つき）。
- 向きは、向きの誤差と横ずれから旋回の角速度を決めて、レーンに保ちます。
- コンベヤは、`load` の間だけ `conveyor_on=True` を出して動かします。

| 段階 | すること | 次へ進む条件 |
|---|---|---|
| `approach` | コンベヤの下（`load_x`）へ | 位置の誤差 < 0.05 m、かつ 速度 < 0.05 m/s |
| `load` | コンベヤを動かし、前後に `creep` だけ動いて荷を広げる | `load_time`（16 s）経過 |
| `settle` | 落ちている途中の砕石を待つ | 1.5 s |
| `haul` | `dump_x` へ運ぶ | 位置の誤差 < 0.05 m、かつ 速度 < 0.05 m/s |
| `tip` | 荷台を `tip` まで傾ける | 9 s |
| `lower` | 荷台を戻す | 角度 < 0.01 rad |
| `drive_off` | 4 m 先へ走る | 位置の誤差 < 0.05 m、かつ 速度 < 0.05 m/s |

![ベルトコンベヤの下で積込み中の cad_truck と、荷下ろしの様子](images/demo_motion/cad_truck_conveyor.jpg)

*Genesis での cad_truck。上はベルトコンベヤの下で積込み中（`load`、t ≈ 26 s、荷台 2.5 m³）で、落ちてくる材料の流れと荷台の山を見てください。シナリオの side カメラより近い固定カメラを、このスクリプトで足して撮りました。下は chase カメラで見た荷下ろし（`tip`、t ≈ 51 s）。1回の実行です。作り方: `scripts/docs_figures/genesis_shots.py truck_conveyor`。*

## 6. 複数台の連携（run_fleet.py）

```bash
PYTHONPATH=src python scripts/run_fleet.py
PYTHONPATH=src python scripts/run_fleet.py --cameras overview,excavator,loader,follow_b
PYTHONPATH=src python scripts/run_fleet.py --models cad   # assets/models の機械
PYTHONPATH=src python scripts/run_fleet.py --models cad --grains 0   # 剛体粒なし（T0 だけ）
```

2 つの道具の切削・こぼれの一部が剛体の粒（既定 60 個を共有、材料は `--material`、既定 crushed_stone）になります（[terrain_materials.md §4](terrain_materials.ja.md#4-剛体粒プールt1全材料の既定)）。下の図（上から見た画像と段階の帯）と §6.1 のテレメトリの画像は、プールありで撮ったものです。複数台デモの RTF は [rtf_matrix.ja.md](rtf_matrix.ja.md)（§3、§4.1 (d)、§6）にあります。

配置とシミュレータは [`genesis_fleet.py`](../src/coaria/backends/genesis_fleet.py)、4 台の機械のシーンは [`fleet_scene.py`](../src/coaria/backends/fleet_scene.py) にあります。`KinematicSiteUnit`、`CrawlerUnit`、`TruckUnit` は [`site_unit.py`](../src/coaria/backends/site_unit.py)、`KinematicLoader` は [`parts/loader_kinematics.py`](../src/coaria/backends/parts/loader_kinematics.py)、`TruckRoute` と `RouteDriver` は [`truck_route.py`](../src/coaria/policies/truck_route.py) にあります。配車の合図を出し、上位の制御を呼ぶのは [`fleet_demo.py`](../src/coaria/policies/fleet_demo.py) の `FleetDirector` で、Genesis は使いません。

| 機械 | 動きを決めるコード | 実行する側 | 配置 |
|---|---|---|---|
| バックホウ | `ExcavatorDigPolicy`（§5.1） | 動力学的な型（既定）では `CrawlerUnit`（剛体は `site_physical.PhysicalSiteCrawler`）。運動学的な型では `KinematicSiteUnit`。地形はどちらも共有 | `EXCAVATOR_GROUPS`（機種ごとの土山、トラック A の停車位置、`ExcavatorScenario` の値） |
| ホイールローダー | `TruckLoadingPolicy`（§4。`yaw_rate_scale` は、動力学的な型で 0.94、運動学的な型で 1.0） | 動力学的な型（既定）では `fleet_physical.PhysicalLoader`。運動学的な型では `KinematicLoader` | `genesis_fleet.py` の `LoadingParams`、`LOADER_Y`、`LOADER_PILE` |
| ダンプ A・B | `RouteDriver`（経路の追従）と `wheel_command`（車輪の速度） | どちらの型でも `TruckUnit`（Genesis の剛体。`site_physical.PhysicalSiteTruck`） | `TruckRoute`（停車位置 `park`、向き、`approach`・`leave` の距離、速度と加減速） |

1 制御周期（`FleetSimulator.step`）の順番:

1. 配車の合図を渡す。
   - `exc_policy.dump_ready = ダンプ A が停車中`。バックホウは、すくった土を持ったまま `curl` で待ちます。
   - `loader_policy.truck_ready = ダンプ B が停車中`。ホイールローダーは、放土の停止点（`dump_goal`）まで残り 6 m で止まって待ちます。
   - バックホウが `home` / `done`、ホイールローダーが `park` / `done` になったら、それぞれのダンプに出発（`depart`）を指示します。
2. バックホウとホイールローダーの上位の制御と、ダンプの `RouteDriver` を呼ぶ（20 Hz）。
3. 物理の tick ごとに、どちらの型でも、バックホウ → ホイールローダー → ダンプ（動きの指令、道具と地形）→ 荷台の荷と地形の斜面（20 Hz）→ `scene.step` → 姿勢を読む、の順に行う（`MachineScene.advance`。[architecture.ja.md §5.3](architecture.ja.md#53-genesis_site-と-genesis_fleet)）。

ダンプの段階（`RouteDriver`）:

| 段階 | すること | 次へ進む条件 |
|---|---|---|
| `approach` | 停車位置へ。残りの距離から止まれる速度に落とす | 停車位置まで 0.05 m 以内 |
| `parked` | 停車 | `depart()` が呼ばれる |
| `leave` | `max_speed` で走り去る | `leave` の距離を走る、または 3 s の間 0.5 m 進めない（`blocked` も記録） |
| `gone` | 止まる | — |

- 向きの保持: 向きの誤差と横ずれから旋回の角速度を決め、左右の車輪の速度差にします（スキッドステア。操舵の機構はありません）。
- 終わり: ダンプ 2 台が `gone` になってから 3 s、または `--seconds`（既定 150 s）。
- 段階の記録: `report.json` の `"excavator_phases"`（`[段階, 時刻]`）、`"loader_phases"`（`[時刻, 段階]`）、`"truck_a"` / `"truck_b"` の `"log"`（`[時刻, 段階]`）、配車の出来事 `"events"`。`log.csv` の `exc_phase`、`wl_phase`、`truck_a`、`truck_b` 列。
- 動力学的な型（既定）では、4 台とも同じシーンの剛体で、ぶつかれば互いに押し合います。運動学的な型のバックホウとホイールローダーは、互いにも、トラックとも衝突しません。どちらの型でも、干渉は経路と配置で避けます。

公開 CAD モデル（`--models cad` と同じ設定）で動かした1回の実行です。

![公開 CAD モデルの複数台の連携を上から見た画像](images/demo_motion/fleet_cad_overview.jpg)

*2台のトラックがどちらも停車して積込みを受けている時刻（t ≈ 48 s）を overview カメラで撮りました（剛体粒プールあり）。左がバックホウとトラック A、右がホイールローダーとトラック B です。バックホウとホイールローダーは運動学的な型で、トラックだけが Genesis の剛体です。作り方: `scripts/docs_figures/genesis_shots.py fleet`。*

![複数台の連携の段階の帯と、トラック2台の荷台の量](images/demo_motion/fleet_gantt.png)

*上の画像と同じ実行の、各機械の段階（掘削・すくい、ダンプ、停車・待機、移動・旋回の4色）と、下段はトラック2台の荷台の量です。破線はトラックが出発した時刻です（`report.json` の `events` には出発しか記録されないので、`dump_ready` / `truck_ready` の印はありません）。この実行（剛体粒プールあり、1 回）では、トラック B（ホイールローダー）の荷台に 8.48 m³ が残り（2 杯目の直後は約 9.5 m³ で、ヘリを越えた分は荷台の外へ）、トラック A（cad_backhoe）は6サイクルで 0.47 m³ しか受けていません。作り方: `scripts/docs_figures/genesis_shots.py fleet` の後に `scripts/docs_figures/genesis_shots.py fleet_gantt`（`outputs/docs_shots/fleet/report.json` を読む）。*

### 6.1 物理量を重ねた動画（テレメトリ）

各機械の関節角、バケットの反力、積載量、ダンプの速度・タイヤの接地力、1 ステップの時間の内訳（リアルタイム性）を、カメラの映像の横にグラフと数値で重ねた動画を作れます。デモの動きの調整のためではなく、物理と描画の状態を見るためのものです。

```bash
# 1. 実行しながら telemetry.csv を記録する（1 制御周期 = 1 行、20 Hz）。--stream-video はフレームをメモリに溜めずに書く
PYTHONPATH=src python scripts/run_fleet.py --models cad --motion kinematic \
    --cameras overview,excavator,loader,follow_b --res 1280x720 --stream-video --telemetry \
    --out outputs/videos/cad_models --tag fleet_telemetry
# 2. 後から動画を組み立てる（1920x1080、20 fps。--view excavator | loader | truck_b | overview）
PYTHONPATH=src python scripts/make_fleet_telemetry_video.py \
    outputs/videos/cad_models/fleet_telemetry --view excavator   # --window 30 で直近 30 s の窓
```

- 記録: [`fleet_telemetry.py`](../src/coaria/backends/fleet_telemetry.py) の `FleetTelemetry`（`FleetSimulator.on_tick` で物理の tick ごとにバケットの力の最大を取り、制御周期ごとに 1 行）。列の単位と出どころは `telemetry_meta.json` に書かれます。`--telemetry` を付けないときは何も変わりません。
- **バケットの反力は COARIA の T0 地形モデルが計算した値**です（`HeightfieldTerrain._reaction`。掘削の抵抗 cut、満杯のバケットを押し込むときの受働土圧 passive、積荷の重さ weight のベクトルの和。係数は仮のもので校正していません）。運動学的な型では、バックホウとホイールローダーに**この力は加わっていません**（動力学的な型では、動きを妨げる向きにだけ道具に加えます）。計測した値でも、機械の動力学の結果でもありません。動力学的な型の既定のモデル `wedge` では、掘削の力は全部 `*_F_cut_kN` に入り、`*_F_passive_kN` は 0 です。内訳は `exc_R_*`・`wl_R_*` の列です。
  - 運動学的な型では、大きさは、指令どおりの運動学的な動きに対してモデルが出す値です。機械はこの力で減速しないので、山に押し込み続けると passive が大きくなります（下の実行でローダーは最大 498 kN）。掘起し力（breakout force）ではありません。
  - cut / passive / weight は向きの違うベクトルの大きさなので、足しても |F| になりません（例: 42 s で 314 + 175 + 67 kN に対して |F| 488 kN）。
- 関節角の符号（cad_backhoe / cad_wl の URDF。`fleet_telemetry.JOINT_SIGN`）: バックホウ swing + = 左旋回（上から見て反時計回り）、boom + = 上げ、arm + = 押し出し（刃先が機械から離れる）、bucket + = 巻き込み（刃先が機械に近づく）。ホイールローダー artic + = 前フレームが左、lift + = 上げ、tilt + = 後傾（刃先が上がる）、− = ダンプ。
- ダンプの速度・姿勢・タイヤの接地力・駆動トルク・サスペンションの縮みは Genesis の剛体の値です（接触の解の値で、検証はしていません）。関節角は URDF の関節の座標で、メーカーの角度の定義とは違います。
- リアルタイム性: `RTF` は「シミュレーション時間 ÷ `sim.step()` の実時間の和」で、ループの中の全カメラの描画を含み、動画の書き出しを含みません（書き出しの時間は `encode_s` 列）。動画の組み立ては後からするので、表示の RTF には影響しません。最初のステップはウォームアップを含みます。表示の値はその 1 回の実行のもので、計測した RTF は [rtf_matrix.ja.md](rtf_matrix.ja.md) にあります。
- 荷台の壁を越えた量（§1.11 の `spill_over_rim`）: `truck_rim_overflow_m3`（2 台の合計）と `truck_<a|b>_rim_overflow_m3`。truck_b と overview の表とグラフに出ます。壁の外の T0 地形に置くだけなので、ダンプの車体は素通りしますが、車輪は支持の箱に乗って山を踏み越えます。
- 画面: 左上がカメラ（左上に時刻・RTF・段階）、左下が現在の値の表、右が 4 つのグラフ（カーソルより先は薄く表示、背景の色は段階）。overview の力と体積のグラフは対数（symlog）軸、truck_b の payload リンクの質量は破線です。動画の中の文字は英語です。

![テレメトリ動画（バックホウ）](images/demo_motion/fleet_telemetry_excavator.jpg)

![テレメトリ動画（ホイールローダー）](images/demo_motion/fleet_telemetry_loader.jpg)

![テレメトリ動画（トラック B）](images/demo_motion/fleet_telemetry_truck_b.jpg)

*上の 3 枚は同じ 1 回の実行（Genesis CPU、1280x720・4 カメラ、fast、剛体粒プールあり（既定の 60 個、crushed_stone））の `telemetry_<視点>_preview.jpg` です（48 s、26 s、60 s）。4 カメラ・1280x720 では実時間よりずっと遅く、1 ステップの大半は描画です。複数台デモの RTF と時間の内訳は [rtf_matrix.ja.md](rtf_matrix.ja.md) §4.1 (d)、§6 にあります。トラック B 8.48 m³ + 壁を越えた量 2.34 m³、トラック A 0.47 m³。*

## 7. ROS 2 の上のルール（planner / tracker）

[interface_contract.ja.md](interface_contract.ja.md) の層の分け方（ルール → 目標値 → 追従制御 → 機械の指令）を、ROS 2 の上で動かす経路です。動画のデモ（§3〜§6）はこの経路を使っていません。起動の仕方は [ros2.ja.md](ros2.ja.md) §7 にあります。

| 役割 | コード | 内容 |
|---|---|---|
| ルール（planner） | [`adapters/ros2/planner.py`](../src/coaria/adapters/ros2/planner.py)（`PlannerNode`）、`--policy dig` / `raise_lower` / `truck_loading` | feedback から `observation_from_feedback` で Observation を作り、上位の制御を回して `/<machine>/target` に出す |
| 上位の制御 `dig` | `WheelLoaderDigPolicy`（§3） | 掘削と同じ |
| 上位の制御 `truck_loading` | [`policies/truck_loading_site.py`](../src/coaria/policies/truck_loading_site.py) | ブリッジのシナリオ "truck_loading" のための積込みのサンプル |
| 上位の制御 `raise_lower` | [`control/rule_sequence.py`](../src/coaria/control/rule_sequence.py)（`RaiseLowerPolicy`、`RaiseLowerParams`） | `approach`（3 m 前進）→ `stop`（車速 < 0.05 m/s）→ `raise`（ブーム 0.6 rad まで）→ `lower`（0 rad まで）→ `reverse`（2 m 後退）→ `done` |
| 追従（tracker） | [`adapters/ros2/tracker.py`](../src/coaria/adapters/ros2/tracker.py)（`TrackerNode`）、中身は [`control/target_tracking.py`](../src/coaria/control/target_tracking.py)（`TargetTracker`、`TrackerParams`） | 目標値の `Action` と `MachineFeedback` から、`wheel_loader/0.1` の入力（アクセル、ブレーキ、前後進、レバー）を作る。車速は PI、屈曲は比例。`--source dig` なら tracker の中で上位の制御を回す |
| 実行 | ブリッジ `--backend mock`（`MockMachineBackend`）または `genesis`（`GenesisWheelLoaderBackend`、`control_mode="machine"`） | Genesis では `_apply_machine` が駆動モデルの力を車輪と関節にかける（§8） |

`make_policy`（`tracker.py`）が、名前から上位の制御を作ります。新しいルールを ROS 2 で使うなら、ここと `POLICIES` に足します。

## 8. 走行の仕方

| 機械・デモ | 走り方 | タイヤと地面の摩擦で進むか | コード | 詳細 |
|---|---|---|---|---|
| ホイールローダー（掘削・積込み） | Genesis の剛体 | **はい**。車輪の関節を速度制御で回し、地面との接触と摩擦で進む。駆動系のモデルはなく、目標の車速を 1.5 m/s² で増減させるだけ。車輪のトルクの上限は `tractive_force / 4 × r`。摩擦係数は設定していない（Genesis の既定値） | `GenesisWheelLoaderBackend._apply_action`、`DynamicLoader.configure`（`parts/loader_dynamics.py`） | [algorithms.ja.md §3](algorithms.ja.md#3-車輪の支持) |
| ホイールローダー（機械レベルの指令） | Genesis の剛体 | **はい**。駆動モデル（エンジン、トルクコンバータ風の牽引力、ブレーキ）の力を車輪のトルクとしてかける | `GenesisWheelLoaderBackend._apply_machine`、`DynamicLoader.apply_machine`、`_apply_wheels` | [algorithms.ja.md §11.1](algorithms.ja.md#111-genesis-のホイールローダーの機械レベル駆動) |
| ホイールローダー（複数台、`--motion kinematic`） | 運動学的な型 | いいえ。屈折式車両の式で位置を進め、前後の車軸の下の地面の高さに置く（滑り・牽引力の上限なし） | `KinematicLoader.tick`、`place` | [algorithms.ja.md §9.4](algorithms.ja.md#94-複数台の連携backendsgenesis_fleetpy) |
| ホイールローダー（複数台、既定） | 動力学的な型（Genesis の剛体） | **はい**。掘削の動力学的な型と同じ action モードの機体。道具の反力は動きを妨げる向きにだけ返す | `fleet_physical.PhysicalLoader` | [algorithms.ja.md §9.4](algorithms.ja.md#94-複数台の連携backendsgenesis_fleetpy)、[dynamics_scope.ja.md](dynamics_scope.ja.md) §2.3 |
| ダンプトラック（複数台） | Genesis の剛体 | **はい**。左右の車輪の速度差で曲がる。トラックの摩擦係数は 1.0。地面は Genesis の高さ場（背景ありのとき。`--no-scenery` では平面）と、T0 に合わせて動く車輪ごとの支持の箱。サスペンションあり | `site_physical.PhysicalSiteTruck`（摩擦 1.0）、`RouteDriver.drive`、`wheel_command`、`add_quarry_collision` | [algorithms.ja.md §5](algorithms.ja.md#5-ダンプトラックの物理)、[§4](algorithms.ja.md#4-車輪のサスペンション) |
| ダンプトラック（積込みのデモ） | 動かない | — 。見えない固定の箱（衝突用）＋荷台の 4 枚の壁（`truck_walls`） | `backends/wl_scene.py::truck_boxes`（`truck.collision_boxes()`） | [algorithms.ja.md §9.2](algorithms.ja.md#92-トラック積込みpoliciestruck_loadingpy) |
| バックホウ、ブルドーザー、`cad_truck`（`run_site.py --motion kinematic`、複数台のバックホウ） | 運動学的な型 | いいえ。速度・旋回の角速度を上限と加速度の制限をつけて積分し、履帯の下の地面に平面を当てて置く（滑り・沈下・牽引力の上限なし）。道具の反力は計算するが機械には返さない。Genesis の物理は回さない | `KinematicSiteUnit.tick`、`place_base` | [algorithms.ja.md §6](algorithms.ja.md#6-バックホウブルドーザーダンプトラック運動学的な型と動力学的な型) |
| バックホウ、ブルドーザー、`cad_truck`（`run_site.py` の既定、複数台のバックホウ。cad_backhoe20 も） | 動力学的な型（Genesis の剛体） | **はい**。クローラーは左右のローラーの速度制御（トルク上限つき）、`cad_truck` は 6 輪。地面は平面と、T0 に合わせて動く支持板・支持箱。道具の反力は動きを妨げる向きにだけ返す | `site_physical.PhysicalSiteCrawler`、`PhysicalSiteTruck` | [algorithms.ja.md §6](algorithms.ja.md#6-バックホウブルドーザーダンプトラック運動学的な型と動力学的な型)、[dynamics_scope.ja.md](dynamics_scope.ja.md) §2.2 |

補足:

- **ホイールローダーは、土山の上を物理だけでは走れません。** 土山（T0 の高さ場）は Genesis の衝突体ではないためです。毎 tick、盛り上がった地形の上にある車輪の下に支えの箱を動かし、上面を車輪の下の地形の高さに合わせます。それ以外の車輪の箱は、届かない場所へ退けます（`_update_support`）。床は Genesis の平面です。
- **関節（屈曲、ブーム、バケット）は、Genesis の位置制御（PD）です。** `_apply_action` は、ブームとバケットでは目標の角速度を積分して位置の目標にします。この目標は関節より 0.1 rad 以上先に行きません（ワインドアップ防止）。屈曲は目標角で指令し、位置の目標を `steer_rate`（0.5 rad/s）以下の速さで目標角へ近づけます。0.1 rad の制限は屈曲にはかけません。
- **デモの動画は、`Action` の経路（`control_mode="action"`、既定）で撮っています。** 機械レベルの指令の経路は、ROS 2 のブリッジ（`--backend genesis`）、`scripts/measure_machine_response.py`、テスト（`tests/test_genesis_machine.py` など）で使います。
- **既定の運動モデルは、どのスクリプトでも動力学的な型です。** 質量は、CAD から書き出した URDF の値です。`--motion kinematic` のほうが計算は軽くなります。費用と違いは [dynamics_scope.ja.md](dynamics_scope.ja.md) にあります。

## 9. 動きを変えたい・足したいとき

| したいこと | 変えるところ |
|---|---|
| 速さ、角度、時間、距離を変える | 上位の制御のパラメータの dataclass（`DigParams`、`LoadingParams`、`ExcavatorScenario`、`DozerScenario`、`DumpTruckScenario`、`RaiseLowerParams`）。スクリプトやシナリオで上書きしている値もある（`run_dig.py`、`truck_scenario.py`、`site_scenarios.py`、`EXCAVATOR_GROUPS`） |
| 土山・トラック・コンベヤの位置を変える | `GenesisWLConfig`（`pile_center` など）、`truck_scenario.TRUCK_POSE`、`build_scenario`、`genesis_fleet.py` の `EXC_PILE`、`LOADER_PILE`、`EXCAVATOR_GROUPS`（トラック A の `park`）、`TRUCK_B_PARK` |
| 段階を足す・順番を変える | 上位の制御の `act` の中の分岐と `_goto`。`PHASES` を持つクラス（`WheelLoaderDigPolicy`、`RaiseLowerPolicy`）はそれも合わせる。掘削の段階の並びは `tests/test_ros2_tracking.py` と `tests/test_ros2_genesis.py` の `DIG_PHASES` でも確かめている。静止画（`frame_<段階>.png`）を作る段階の名前は、`run_dig.py` と `run_truck_loading.py` に書いてある |
| 機械の速さの上限を変える | ホイールローダー: `GenesisWLConfig`（`max_speed`、`boom_rate` など）。cad_backhoe・cad_backhoe20・cad_dozer・cad_truck: `SiteMachineSpec`（`max_speed`、`max_yaw_rate`、`joint_speed`、[`robots/site_machines.py`](../src/coaria/robots/site_machines.py)） |
| 新しい上位の制御を作る | [extending/policies_and_backends.ja.md](extending/policies_and_backends.ja.md) §2 |
| 新しい機械を足す・デモに機種を足す | [extending/machines.ja.md](extending/machines.ja.md)（§8 デモのスクリプト） |
| 式を知りたい | [algorithms.ja.md](algorithms.ja.md) §9（上位の制御）、§5（ダンプトラック）、§6（`run_site.py` の建機の運動学的な型と動力学的な型）、§7・§11（駆動モデルと追従） |

守ること:

- 上位の制御の入力に、実機で得られない真値（`ground_truth()`）を入れない。
- パラメータを変えたら、`tests/` の関係するテストを流す。
