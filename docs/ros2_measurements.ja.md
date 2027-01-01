# ROS 2 ブリッジの計測の記録

[English](ros2_measurements.md) | 日本語

ROS 2 ブリッジ（SIM）の遅れと RTF を測った記録です。条件、コマンド、表、生データの場所があります。
使い方は [ros2.ja.md](ros2.ja.md)、今の値のまとめと勧める設定は [rtf_matrix.ja.md](rtf_matrix.ja.md) §9 にあります。

- **節の番号は [ros2.ja.md](ros2.ja.md)、[ros2_sensors.ja.md](ros2_sensors.ja.md)、[ros2_internals.ja.md](ros2_internals.ja.md) と共通**です。機能の説明は、そのどれかの同じ番号の節にあります。計測のない番号は抜けています。
- 計測は WSL2 の上で行いました（[manual.ja.md](manual.ja.md) §2.1 の環境）。別の節の値は条件が違うので、直接は比べないでください。
- ほかの環境（ネイティブの Linux など）では測っていません。

## 目次

<!-- toc:start -->
- [8. 遅れの計測（`scripts/bench_ros2_bridge.py`）](#8-遅れの計測scriptsbench_ros2_bridgepy)
- [12. Genesis のホイールローダーを載せる](#12-genesis-のホイールローダーを載せる)
  - [12.5 遅れの計測（Genesis、各条件 3 回）](#125-遅れの計測genesis各条件-3-回)
  - [12.6 RTF と Bridge による低下（Genesis）](#126-rtf-と-bridge-による低下genesis)
  - [12.10.1 計測（cad_wl、高さ場だけ）](#12101-計測cad_wl高さ場だけ)
- [13. C++ の ROS の前段（実験的）](#13-c-の-ros-の前段実験的)
  - [13.7 cad_backhoe・cad_dozer・cad_truck（関節の指令のスキーマ）](#137-cad_backhoecad_dozercad_truck関節の指令のスキーマ)
- [15. カメラとリセット](#15-カメラとリセット)
  - [15.6 計測の条件（cad_wl、各 3 回、剛体粒プールが既定）](#156-計測の条件cad_wl各-3-回剛体粒プールが既定)
  - [15.7 計測の結果（cad_wl、各 3 回）](#157-計測の結果cad_wl各-3-回)
  - [15.8.4 計測（目安）](#1584-計測目安)
- [16. 関節レベルの指令と、受けた信号からの変換](#16-関節レベルの指令と受けた信号からの変換)
  - [16.7 cad_backhoe・cad_dozer・cad_truck の遅れと RTF（各条件 3 回、目安）](#167-cad_backhoecad_dozercad_truck-の遅れと-rtf各条件-3-回目安)
- [17. LiDAR と、cad_backhoe・cad_dozer・cad_truck のセンサー](#17-lidar-とcad_backhoecad_dozercad_truck-のセンサー)
  - [17.6 計測（各 3 回、目安）](#176-計測各-3-回目安)
- [18. 深度画像](#18-深度画像)
  - [18.5 計測（各 3 回、同じセッション、目安）](#185-計測各-3-回同じセッション目安)
- [19. 標準のメッセージで動かすサンプル](#19-標準のメッセージで動かすサンプル)
  - [19.5 Genesis のビューアでシミュレーションを見る（`--viewer`）](#195-genesis-のビューアでシミュレーションを見る--viewer)
- [20. 1 つのブリッジに複数の機械を載せる（場面のブリッジ）](#20-1-つのブリッジに複数の機械を載せる場面のブリッジ)
  - [20.6 RTF](#206-rtf)
<!-- toc:end -->

## 8. 遅れの計測（`scripts/bench_ros2_bridge.py`）

**結果**

- 環境: WSL2 の Docker。ほかに重い処理は動かしていません。
- イメージ: `coaria:ros2-jazzy`。ベースは [ros2.ja.md](ros2.ja.md) §2 のもの。Fast DDS は Jazzy の既定、CycloneDDS は 2.2.4。
- Backend は Mock（物理エンジンなし）。ブリッジは realtime、RTF 1。指令は 100 Hz、有効期限 100 ms、30 秒。各条件 3 回。
- コマンド（`--out` は回ごとに分け、1 つの CSV にまとめる）:

```bash
scripts/ros2_docker.sh bench --seconds 30 --rate 100 --tick-ns 10000000 --out docs/bench/<file>.csv --note "rep N"
scripts/ros2_docker.sh bench --seconds 30 --rate 100 --tick-ns 1000000  --out docs/bench/<file>.csv --note "rep N"
```

- CSV: `docs/bench/ros2_bridge_latency.csv`（24 行。表は `bridge_executor` が `single` の 12 行。`note` が回の番号）。
- 表の値は、3 回の値をそのまま並べたもの（ms）。「受理」は 3000 件のうち、自分の sequence が feedback に出た数です。

| 物理の刻み | RMW | p50 | p99 | 最大 | 受理 / 3000 | 物理の遅れ（overrun） |
|---|---|---|---|---|---|---|
| 10 ms | Fast DDS（B05/B08） | 3.07 / 3.89 / 2.74 | 3.77 / 4.56 / 3.47 | 4.1 / 5.4 / 4.3 | 3000 ×3 | 0 ×3 |
| 10 ms | CycloneDDS（B05/B09） | 3.15 / 3.30 / 2.40 | 3.63 / 3.94 / 3.08 | 4.3 / 4.7 / 3.8 | 3000 ×3 | 0 ×3 |
| 1 ms | Fast DDS | 1.21 / 0.54 / 0.63 | 1.30 / 0.74 / 0.83 | 1.6 / 2.7 / 1.3 | 3000 ×3 | 2 / 3 / 2 |
| 1 ms | CycloneDDS | 0.88 / 0.94 / 0.59 | 1.01 / 1.13 / 0.75 | 2.7 / 2.3 / 2.7 | 3000 ×3 | 4 / 8 / 4 |

![指令から feedback までの往復の p50 と p99。左が Mock（刻み 10 ms と 1 ms）、右が Genesis の cad_wl](images/ros2/latency.png)

*縦軸は対数です。点は 1 回ずつ（各条件 3 回）。左は `docs/bench/ros2_bridge_latency.csv`（Mock）、右は `docs/bench/ros2_bridge_genesis_cad_wl.csv`（§12.5）。`scripts/docs_figures/ros2.py latency` で作成。*

読み方:

- 刻み 10 ms の遅れの大部分は、次の物理の刻みまでの待ちです。指令の周期と刻みが同じなので、位相で値が決まります。
- 刻み 1 ms にすると、p50 0.5〜1.2 ms、p99 0.7〜1.3 ms でした。これがブリッジ（rclpy、Mock）と DDS の往復の目安です。
- 1 ms の刻みでも、物理の遅れはわずか（30 秒で 2〜8 回）でした。Mock なので、Genesis を載せたときの値ではありません。
- 計測したのは、指令 → 受理の feedback の往復だけです。Genesis を載せた遅れと RTF（cad_backhoe・cad_dozer・cad_truck）は §16.7 にあります。

## 12. Genesis のホイールローダーを載せる

### 12.5 遅れの計測（Genesis、各条件 3 回）

- コマンド: `scripts/ros2_docker.sh bench-genesis --seconds 30 --rate 100 --reps 3 --out docs/bench/<file>.csv`
  - `--reps` は各条件の回数、`--append` は CSV に足す（既存の CSV と見出しの列が違うと拒否する。古い列の CSV を壊さないため）。
- 計測: `scripts/ros2_docker.sh bench-genesis --seconds 30 --rate 100 --reps 3 --out docs/bench/ros2_bridge_genesis_cad_wl.csv`。
- 条件: Genesis の cad_wl、平地、CPU、ブリッジの既定（`--grains` なし）、realtime、RTF 1、刻み 10 ms。指令は 100 Hz、有効期限 100 ms、30 秒、ブレーキをかけてその場に止める（`--inputs hold`、Genesis の既定）。ブリッジとクライアントは別のプロセス。順番は rep 1 の 4 条件 → rep 2 → rep 3（ほかの計測と重ねていない）。
- 環境: イメージ `coaria:ros2-genesis`、WSL2。表の値は 3 回をそのまま並べたもの（ms）。1 回のセッションで、目安です。

| RMW | p50 | p99 | max | 受理 / 3000 | overrun | resync | step 平均 |
|---|---|---|---|---|---|---|---|
| Fast DDS | 10.09 / 6.05 / 4.81 | 12.09 / 7.49 / 6.41 | 14.9 / 9.5 / 8.1 | 3000 ×3 | 0 ×3 | 0 ×3 | 3.14 / 2.63 / 2.65 |
| CycloneDDS | 3.66 / 5.99 / 11.62 | 5.03 / 7.49 / 13.12 | 7.0 / 12.3 / 14.8 | 3000 ×3 | 0 ×3 | 0 ×3 | 2.60 / 2.61 / 3.01 |

読み方:

- 物理が壁時計に追いついた（3090〜3123 刻みで overrun 0）。`backend.step` の平均は 2.6〜3.1 ms。
- p50 は 3.7〜11.6 ms で、回ごとに大きく変わった。指令の周期と刻みが同じ周期なので、両者の位相で決まると考えている（確かめていない）。3 回では Fast DDS と CycloneDDS の差は言えない。
- 仮の目標「指令の届くまでの P99 が 5 ms 以内」は満たさない（p99 は 5.0〜13.1 ms。次の刻みまでの最大 10 ms の待ちを含む）。
- 接続の時間（シーンの構築とコンパイル、キャッシュあり）は 8.6〜10.4 s。
- cad_backhoe・cad_dozer・cad_truck の遅れは §16.7 にあります。

### 12.6 RTF と Bridge による低下（Genesis）

`scripts/bench_ros2_genesis_rtf.py`（`scripts/ros2_docker.sh rtf-genesis [args]`）で測りました。

- 同じ Genesis の建機（`--model`、既定 cad_wl。平地、CPU、カメラなし、`control_mode="machine"`）を、同じ指令の列で動かします。
  - 指令の列（`lever_values`）: ブレーキをかけたまま、アクセル 0.5、ブームのレバー ±0.6（100 指令ごとに符号を変える）、バケットのレバー ±0.5（50 指令ごと）。
- 3 つの動かし方:
  - **direct**: ROS なし。同じコンテナの別のプロセスで `send_command` と `step` を呼びます。
  - **lockstep**: ブリッジを別のプロセスで起動（`--mode ros2_lockstep`）。クライアントが `step` サービスを、指令を要求に入れて、待たずに次々と呼びます（速度の制限なし）。
  - **realtime**: ブリッジを RTF 1 で起動（`--mode ros2_realtime`）。クライアントが同じ指令の列を topic で送ります。
- 1 回 3000 刻み（シミュレーション 30 秒）。指令 1 つあたり 2 刻み（50 Hz の指令、tracker の既定）と 1 刻み（100 Hz）。
- RTF は、進めたシミュレーション時間 / その壁時計の時間です。接続（ビルドとコンパイル）の時間は別に測り、RTF には入れていません。
  - lockstep の刻みの数は、最初と最後の feedback の stamp の差から数えます（拒否された要求は進まないため）。
  - realtime の RTF は、クライアントが受け取った feedback の stamp と受け取った時刻から求めます。overrun はブリッジの全体（起動の直後から停止まで）で数えます。
- 回ごとに新しいプロセスで Genesis を作り直します（カーネルのキャッシュは温まっています）。
- Bridge による低下は 1 − lockstep の RTF / direct の RTF。direct と lockstep は同じ時間帯の組で比べます（日によって direct の RTF が変わるため）。

**realtime（RTF 1 に合わせて進める）**（cad_wl、センサーなし、ブリッジの既定（`--grains` なし）、各条件 3 回。イメージ `coaria:ros2-genesis`。1 回のセッションで、目安）。コマンド（この順に 1 つずつ、ほかの計測と重ねていない）:

```bash
scripts/ros2_docker.sh rtf-genesis --modes realtime --reps 3 --ticks 3000 --ticks-per-command {2|1} \
    --rmw {rmw_fastrtps_cpp|rmw_cyclonedds_cpp} [--append] --out docs/bench/ros2_bridge_genesis_rtf_cad_wl.csv
```

| 指令 | RMW | RTF | overrun / ブリッジの刻み | `backend.step` 平均 / 最大（ms） |
|---|---|---|---|---|
| 50 Hz | Fast DDS | 1.000 ×3 | 0 / 0 / 0（3090 刻み） | 2.91 / 2.85 / 2.94、最大 7.1〜8.2 |
| 50 Hz | CycloneDDS | 1.000 ×3 | 0 / 0 / 0（3101〜3102 刻み） | 2.95 / 2.73 / 2.82、最大 6.7〜8.7 |
| 100 Hz | Fast DDS | 1.000 ×3 | 4 / 0 / 0（3090 刻み） | 3.09 / 2.64 / 2.94、最大 6.9〜12.6 |
| 100 Hz | CycloneDDS | 1.000 ×3 | 0 / 0 / 0（3102 刻み） | 2.83 / 2.71 / 2.66、最大 7.4〜9.8 |

- 12 回すべてで **realtime の RTF 1 を保った**（3090〜3102 刻みで overrun 0〜4、拒否 0）。`backend.step` の平均は 2.6〜3.1 ms で、10 ms の刻みに余裕がある。overrun 4 の回は最大 12.6 ms。
- 接続の時間（構築とコンパイル、キャッシュあり）は 8.7〜9.0 s。
- ホイールローダーの lockstep の低下は §12.10.1（C++ 前段と rclpy、高さ場だけ）と §15.7（センサーあり・なし）にあります。
- cad_backhoe・cad_dozer・cad_truck の値は §16.7、§16.7.2 にあります。
- ブリッジの今の値（低下、realtime、センサー、勧める設定）は [rtf_matrix.ja.md](rtf_matrix.ja.md) §9 に 1 か所にまとめています。

### 12.10.1 計測（cad_wl、高さ場だけ）

- 比べ方: rep と指令の周期ごとに（周期の順も rep ごとに `shuf` で入れ替えた）、direct 2 回と 3 つのブリッジ（rclpy、C++ 前段の `--spin-us 0` と `--spin-us 5000`）を、毎回 `shuf` で決めた順に 1 つずつ流した。低下は同じ rep の direct 2 回の平均と比べる。「まとめ」は 3 回の平均（direct は 6 回）どうしで比べる。
- 条件: Genesis の cad_wl、平地、`--grains 0`（高さ場だけ）、センサーなし、Fast DDS、Python のクライアント（spin）、3000 刻み。1 回ごとに新しいコンテナ。イメージ `coaria:ros2-genesis`。1 回のセッションで、目安。
- コマンド（1 回分）: `docker compose -f docker/compose.ros2-genesis.yaml run --rm ros2-genesis python3 scripts/bench_ros2_genesis_rtf.py --reps 1 --ticks 3000 --rmw rmw_fastrtps_cpp --ticks-per-command {1|2} --modes {direct|lockstep} [--frontend cpp --spin-us {0|5000}] --grains 0 --append --out docs/bench/ros2_bridge_genesis_rtf_v5_cad_wl.csv --note v5-<種類>-tpc<1|2>-r<rep>-p<順番>`。
- CSV: [bench/ros2_bridge_genesis_rtf_v5_cad_wl.csv](bench/ros2_bridge_genesis_rtf_v5_cad_wl.csv)（30 行）。

| 指令 | ブリッジ | lockstep RTF（rep 1 / 2 / 3） | rep ごとの低下 | まとめ |
|---|---|---|---|---|
| 100 Hz | rclpy（既定） | 4.40 / 4.52 / 4.48 | 21.8 / 21.6 / 22.6% | 22.0% |
| 100 Hz | C++ 前段（`--spin-us 0`） | 5.24 / 5.19 / 5.28 | 6.9 / 10.0 / 8.8% | **8.6%** |
| 100 Hz | C++ 前段（`--spin-us 5000`） | 5.23 / 5.40 / 5.43 | 7.1 / 6.2 / 6.4% | 6.6% |
| 50 Hz | rclpy（既定） | 5.07 / 5.27 / 5.21 | 14.6 / 10.6 / 11.5% | 12.2% |
| 50 Hz | C++ 前段（`--spin-us 0`） | 5.62 / 5.67 / 5.62 | 5.2 / 3.8 / 4.5% | **4.5%** |
| 50 Hz | C++ 前段（`--spin-us 5000`） | 5.72 / 5.58 / 5.68 | 3.5 / 5.3 / 3.6% | 4.1% |

- direct: 100 Hz で 5.57〜5.80（平均 5.728）、50 Hz で 5.83〜5.97（平均 5.903）。拒否は 0。ブームとバケットの最後の角度は、すべての回で direct と同じ。
- C++ 前段（`--spin-us 0`）は、まとめで 100 Hz 8.6%、50 Hz 4.5%。100 Hz の 1 回は 10.0% で、10% の目標までの余裕は小さい。既定の rclpy は 22.0%、12.2% で満たさない。
- 前段の CPU の使用量は cad_wl では測っていない。

**確かめていないこと**: センサーあり、CycloneDDS、岩（`coarse_rock`）、粒子のパッチ、ネイティブの Linux、tracker を通した lockstep RTF、C++ 前段を既定にするか（C++ 前段では機械 I/O のプロファイルを使えない）。

## 13. C++ の ROS の前段（実験的）

### 13.7 cad_backhoe・cad_dozer・cad_truck（関節の指令のスキーマ）

**ブリッジの費用**（各 3 回、センサーなし、3000 刻み、2 刻み / 指令、準備運転なし）

- 環境: `coaria:ros2-mio` と WSL の GPU のオーバーレイ、物理は CPU、Fast DDS、平地、WSL2。`--spin-us 0`。rep ごとに機械と組を順に回し、各組は direct と lockstep を 1 回ずつ（1 回ごとに新しいコンテナ）。
- CSV: [bench/ros2_bridge_genesis_rtf_site_cpp.csv](bench/ros2_bridge_genesis_rtf_site_cpp.csv)（36 行、`note` は `laneC1-<機械>-<前段>-<クライアント>-r<rep>`）。
- コマンド（1 回分）: `docker compose -f docker/compose.ros2-mio.yaml -f docker/compose.ros2-mio.wsl.yaml run --rm -T -v <scratch>:/scr mio python3 scripts/bench_ros2_genesis_rtf.py --reps 1 --ticks 3000 --rmw rmw_fastrtps_cpp --model cad_backhoe|cad_dozer --motion kinematic --modes direct,lockstep --ticks-per-command 2 --append --out /scr/rtf_cpp_site.csv --note ... [--frontend cpp --spin-us 0 [--client-impl cpp]]`

| 機械（運動学的な型） | 前段 / クライアント | 直接 RTF | lockstep RTF | 低下（rep ごと） | ブリッジの費用 平均 / p99 の差（ms / step） |
|---|---|---|---|---|---|
| cad_backhoe | rclpy / Python | 18.8〜21.1 | 12.5〜13.8 | 34〜37% | 0.51〜0.59 / 0.64〜0.88 |
| cad_backhoe | C++ / Python | 19.2〜20.7 | 12.7〜13.5 | 33〜35% | 0.50〜0.53 / 0.63〜0.64 |
| cad_backhoe | C++ / C++ | 19.7〜20.4 | 14.9〜15.9 | **22〜24%** | **0.27〜0.33** / 0.28〜0.35 |
| cad_dozer | rclpy / Python | 30.1〜31.2 | 17.6〜18.0 | 41〜42% | 0.46〜0.48 / 0.59〜0.69 |
| cad_dozer | C++ / Python | 27.4〜30.1 | 14.6〜17.8 | 40〜47% | 0.46〜0.64 / 0.53〜1.47 |
| cad_dozer | C++ / C++ | 28.8〜30.6 | 19.8〜20.9 | **31〜33%** | **0.30〜0.34** / 0.31〜0.42 |

- **Python のクライアントでは、C++ 前段にしても費用はほとんど変わらなかった**（cad_backhoe 平均 0.54 → 0.51 ms、cad_dozer 0.47 → 0.52 ms。cad_dozer の C++ / Python の 2 回目は、直接も 27.4 と低く、lockstep の p99 も 1.47 ms と大きい。ほかの負荷と推定したが確かめていない。除くと 0.46〜0.47 ms）。ホイールローダーでは、物理ホストが次の刻みの地形の分（`prepare_next_tick`）を回している間に、別のプロセスの前段とクライアントが往復を済ませられる（ros2_internals.ja.md §12.10）。これらの建機のバックエンド（`SiteJointBackend`）には `prepare_next_tick` がなく、往復に重ねる仕事がない。これが理由と推定したが、分けて測ってはいない。
- C++ の前段とクライアントの組では、費用は 0.27〜0.34 ms / step（Python の組の約 6 割）、低下は cad_backhoe 22〜24%、cad_dozer 31〜33%。**運動学的な型の cad_backhoe・cad_dozer では、どの組も目標の 10% 以下に届かない**（直接の 1 step が約 0.65〜1.0 ms と軽いため）。C++ のクライアントは別の条件（指令の名前が 4 つだけ、Python のクライアントの手間がない）。
- 拒否は 0。最後の関節の位置（cad_backhoe の swing / boom、cad_dozer の blade lift / tilt）は、全回で直接と同じ（小数 4 桁）。
- 未計測: 動力学的な型、cad_truck、`--spin-us 5000`、CycloneDDS、realtime（遅れ）、tracker を通した lockstep。

## 15. カメラとリセット

### 15.6 計測の条件（cad_wl、各 3 回、剛体粒プールが既定）

- 何を比べたか（すべて同じイメージ `coaria:ros2-mio` + `docker/compose.ros2-mio.wsl.yaml`（描画は D3D12 の GPU、物理は CPU））:
  - **S3**: ego カメラ（640×360、20 Hz、`fast`、非同期のワーカー）+ `--machine-io-profile cad_wl_canonical`（IMU 100 Hz、屈折のエンコーダ 100 Hz、車輪速 50 Hz、GNSS 2 個 10 Hz）。剛体粒プールは既定（soil で 60 粒）。
  - **S0**: センサーなし。プールは既定（60 粒）。
  - **R0**: センサーなし、`--grains 0`（高さ場だけ。§12.10.1 と同じ地形の条件）。
  - プールの粒数は CSV の `rock_pool` の列。`--scenario flat`（土山を外へ動かしたもの）なので、掘削はなく、粒は駐車したまま。
- 条件: cad_wl、3000 tick、Fast DDS、rclpy の既定のブリッジ（`lockstep_prepare` あり）、Python のクライアント（spin）、指令 100 Hz（`--ticks-per-command 1`）と 50 Hz（2）、準備運転 20 指令（計時の外）。各 3 回。rep ごと・周期ごとのブロックの中で 7 つの実行（S3 の direct / lockstep / realtime、S0 と R0 の direct / lockstep）の順を `shuf` で決め、周期の順も rep ごとに `shuf` した。1 回ごとに新しいコンテナとプロセスで、ほかの計測と重ねていない。WSL2。1 回のセッションで、目安。
- direct: 同じバックエンドの設定（カメラありは `render_wait=True`）を同じプロセスで動かし、`drain_frames()` ですべての画像を受け取るだけ（ROS も変換もない）。lockstep / realtime のクライアントは、すべてのセンサーのトピックを購読して数える。
- CSV: [bench/ros2_bridge_genesis_rtf_sensors_cad_wl.csv](bench/ros2_bridge_genesis_rtf_sensors_cad_wl.csv)（42 行。`note` は `<条件>-<モード>-tpc<1|2>-r<rep>-p<ブロックの中の順番>`）。
- コマンド（1 回分）:

  ```
  docker compose -f docker/compose.ros2-mio.yaml -f docker/compose.ros2-mio.wsl.yaml run --rm \
    mio python3 scripts/bench_ros2_genesis_rtf.py --reps 1 --ticks 3000 \
    --rmw rmw_fastrtps_cpp --sensor-columns --append \
    --out docs/bench/ros2_bridge_genesis_rtf_sensors_cad_wl.csv --warmup-commands 20 \
    --ticks-per-command {1|2} --modes {direct|lockstep|realtime} --note <note> \
    [S3: --cameras ego --camera-res 640x360 --machine-io-profile cad_wl_canonical] [R0: --grains 0]
  ```

### 15.7 計測の結果（cad_wl、各 3 回）

rep ごと（低下 = 1 − lockstep / direct、同じ rep・同じ周期どうし。1 tick あたりの増え = (lockstep の壁時計 − direct の壁時計) / 3000）:

| 指令 | 条件 | rep | direct の RTF | lockstep の RTF | 低下 | 1 tick あたりの増え |
|---|---|---|---|---|---|---|
| 100 Hz | S3 カメラ + IMU など | 1 | 3.316 | 2.339 | 29.5% | 1.26 ms |
| 100 Hz | S3 カメラ + IMU など | 2 | 2.964 | 2.215 | 25.3% | 1.14 ms |
| 100 Hz | S3 カメラ + IMU など | 3 | 3.090 | 2.230 | 27.8% | 1.25 ms |
| 100 Hz | S0 センサーなし | 1 | 4.346 | 3.523 | 18.9% | 0.54 ms |
| 100 Hz | S0 センサーなし | 2 | 4.278 | 3.432 | 19.8% | 0.58 ms |
| 100 Hz | S0 センサーなし | 3 | 4.237 | 3.378 | 20.3% | 0.60 ms |
| 100 Hz | R0 センサーなし、`--grains 0` | 1 | 5.760 | 4.533 | 21.3% | 0.47 ms |
| 100 Hz | R0 センサーなし、`--grains 0` | 2 | 5.755 | 4.445 | 22.8% | 0.51 ms |
| 100 Hz | R0 センサーなし、`--grains 0` | 3 | 5.642 | 4.133 | 26.7% | 0.65 ms |
| 50 Hz | S3 カメラ + IMU など | 1 | 3.293 | 2.479 | 24.7% | 1.00 ms |
| 50 Hz | S3 カメラ + IMU など | 2 | 3.273 | 2.549 | 22.1% | 0.87 ms |
| 50 Hz | S3 カメラ + IMU など | 3 | 3.267 | 2.532 | 22.5% | 0.89 ms |
| 50 Hz | S0 センサーなし | 1 | 4.363 | 4.032 | 7.6% | 0.19 ms |
| 50 Hz | S0 センサーなし | 2 | 4.401 | 3.880 | 11.8% | 0.31 ms |
| 50 Hz | S0 センサーなし | 3 | 4.334 | 3.764 | 13.2% | 0.35 ms |
| 50 Hz | R0 センサーなし、`--grains 0` | 1 | 6.071 | 5.201 | 14.3% | 0.28 ms |
| 50 Hz | R0 センサーなし、`--grains 0` | 2 | 5.893 | 5.217 | 11.5% | 0.22 ms |
| 50 Hz | R0 センサーなし、`--grains 0` | 3 | 5.874 | 5.015 | 14.6% | 0.29 ms |

まとめ:

| 指令 | 条件 | direct の RTF 平均（最小〜最大） | lockstep の RTF 平均（最小〜最大） | 平均どうしの低下 | rep ごとの低下（最小〜最大） |
|---|---|---|---|---|---|
| 100 Hz | S3 カメラ + IMU など | 3.12（2.96〜3.32） | 2.26（2.21〜2.34） | **27.6%** | 25.3〜29.5% |
| 100 Hz | S0 センサーなし | 4.29（4.24〜4.35） | 3.44（3.38〜3.52） | **19.7%** | 18.9〜20.3% |
| 100 Hz | R0 センサーなし、`--grains 0` | 5.72（5.64〜5.76） | 4.37（4.13〜4.53） | **23.6%** | 21.3〜26.7% |
| 50 Hz | S3 カメラ + IMU など | 3.28（3.27〜3.29） | 2.52（2.48〜2.55） | **23.1%** | 22.1〜24.7% |
| 50 Hz | S0 センサーなし | 4.37（4.33〜4.40） | 3.89（3.76〜4.03） | **10.9%** | 7.6〜13.2% |
| 50 Hz | R0 センサーなし、`--grains 0` | 5.95（5.87〜6.07） | 5.14（5.01〜5.22） | **13.5%** | 11.5〜14.6% |

- **RTF ≥ 1（センサーと ROS を含む）は、この環境・この場面では満たした**: realtime（RTF 1 の歩調）は 6 回とも RTF 1.000 で、overrun は 5 回で 0、1 回（100 Hz）で 2（約 3390 tick 中）。歩調なしの lockstep は 2.21〜2.55。
- **Bridge による低下 ≤ 10% は満たしていない**: センサーあり（S3）で 27.6%（100 Hz）/ 23.1%（50 Hz）。センサーなしでは、プールありで 19.7% / 10.9%、高さ場だけ（R0）で 23.6% / 13.5%。
- 剛体粒プール（駐車した 60 粒）の分（RTF の平均から）: direct で 1 tick あたり +0.58 ms（100 Hz、R0 1.75 → S0 2.33 ms）/ +0.61 ms（50 Hz）。ブリッジの 1 tick あたりの増えは S0 と R0 でほぼ同じ（100 Hz で 0.54〜0.60 / 0.47〜0.65 ms）なので、低下の % は分母（direct）の違いで動く。
- センサー（カメラ + IMU など）の分: direct で 1 tick あたり +0.87 ms（100 Hz）/ +0.76 ms（50 Hz）（S0 → S3）。ブリッジの 1 tick あたりの増えは、100 Hz で S0 の 0.54〜0.60 ms から S3 の 1.14〜1.26 ms へ。カメラと IMU などの内訳は分けて測っていない。
- 終わりのブームとバケットの角度は、どの条件・どの rep でも direct と lockstep で同じ（小数 4 桁）。拒否は 0。lockstep の overrun は 0。

センサー（S3）の詳細（3 回の最小〜最大）:

| 項目 | lockstep 100 Hz | lockstep 50 Hz | realtime 100 Hz | realtime 50 Hz |
|---|---|---|---|---|
| 受信した画像（計時の間） | 600 / 600（3 回とも） | 600 / 600 | 662〜664 | 661〜666 |
| 画像の受信の周期（壁時計） | 44.3〜46.8 Hz（歩調なし。模擬時間では 20 Hz） | 49.5〜50.9 Hz | 19.91〜19.94 Hz | 19.87〜20.01 Hz |
| 取りこぼし | 0（IMU も 3001 / 3001） | 0（IMU 3002） | `frame_info` 665〜666 通に対して画像 2〜3 枚（best effort） | 0〜4 枚 |
| publish した画像（ブリッジの一生） | 605（接続・準備運転・最後の 1 枚を含む） | 609 | 676〜678 | 677 |
| エピソードの最後の画像（`camera_tail_published`） | 1 | 1 | 0（realtime は待たない） | 0 |
| あふれ / 上書き / 描画器の飛ばし | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0〜1 | 0 / 0 / 0 |
| 描画した / 届いた | 605 / 605 | 609 / 609 | 677〜678 / 676〜678 | 678 / 677 |
| 取得から publish まで p50 | 17.3〜17.9 ms | 16.5〜18.8 ms | 30.83〜30.87 ms | 30.86〜30.88 ms |
| 取得から publish まで p99 | 21.9〜24.7 ms | 24.1〜28.8 ms | 32.1〜40.6 ms | 32.0〜32.3 ms |
| ndarray → `Image.data` | 0.102〜0.108 ms | 0.102〜0.107 ms | 0.094〜0.100 ms | 0.097〜0.113 ms |
| `publish()` | 0.20〜0.21 ms | 0.20〜0.21 ms | 0.18〜0.19 ms | 0.19 ms |
| ワーカーの `cam.render`（GPU → CPU の読み戻しを含む）平均 / p99 | 10.2〜12.7 / 14.9〜21.1 ms | 8.8〜12.7 / 14.2〜21.0 ms | 18.5〜19.2 / 22.1〜28.6 ms | 19.0〜19.4 / 22.4〜23.9 ms |
| ワーカーの共有メモリへの書き込み | 0.038〜0.040 ms | 0.037〜0.040 ms | 0.037 ms | 0.037〜0.039 ms |
| 物理のプロセスの `poll()` のコピー | 0.052〜0.057 ms | 0.050〜0.052 ms | 0.048〜0.054 ms | 0.047〜0.052 ms |
| CPU（コア）: ブリッジ / ワーカー / クライアント | 1.04〜1.06 / 0.29 / 0.28 | 1.02〜1.06 / 0.30〜0.31 / 0.21〜0.23 | 0.46〜0.49 / 0.12〜0.13 / 0.09〜0.10 | 0.44〜0.47 / 0.12〜0.13 / 0.09〜0.10 |

- direct（S3）: 描画 605 / 609 回、届いた 604 / 608（ベンチの direct は最後に描画中の画像を待たない。ブリッジの取りこぼしではない）、`cam.render` 平均 6.0〜6.7 ms、CPU 1.03〜1.04 コア / ワーカー 0.35〜0.36 コア。
- CPU は `/proc` の utime + stime を計時の間だけ取り、壁時計で割った。GPU の使用率は取っていない。
- GPU → CPU の読み戻し（`glReadPixels`）は `cam.render` に含まれ、分けていない。その後のコピーは CPU だけ（共有メモリ → 新しい配列 → `Image.data` → rclpy のシリアライズ）。ゼロコピーではない。
- realtime の取得から publish までが約 30.9 ms なのは、画像を待たず、描き終わった後の最初の tick（10 ms 刻み）の `poll()` で受け取るため。描画のワーカーの `cam.render` は realtime で 18.5〜19.4 ms、lockstep で 8.8〜12.7 ms だった（差の原因は確かめていない）。lockstep はカメラの刻みで前の画像を待つ。
- realtime で数枚の画像を失った: 同じ時刻の小さな `frame_info` は届いたので、best effort の DDS が大きいメッセージ（691 kB）を落としたと考えている（Fast DDS の設定は既定のまま。確かめていない）。上書きは 0。

**未確認**: CycloneDDS。ネイティブの Linux。GPU の使用率。realtime の画像の取りこぼしの原因（Fast DDS の設定）。2 台のカメラ。`sync` の描画。土山のある場面（粒が動く）でのセンサーありの計測。カメラと IMU などの増えの内訳。リセットの所要時間。C++ の前段のカメラ（未実装）。

### 15.8.4 計測（目安）

- 共通: `cad_wl`、`--scenario pile`、`fast`、20 Hz、非同期の描画、イメージ `coaria:ros2-camcomp` + `docker/compose.ros2-mio.wsl.yaml`（描画は D3D12 の GPU、物理は CPU）、Fast DDS、WSL2。ほかの GPU の仕事とは重ねていない。(1)(2) は各条件 1 回（1280×720 の ego の raw と JPEG は 2 回）、(3) は各 2 回なので、ばらつきはほとんど分からない。
- 走らせ方: 前進・後退を 4 s ごとに切り替え、ステアリング・ブーム・バケットも動かす固定の指令（`drive_values`）。ego は車体に付いて動く、side は固定のカメラ。
- CSV: [bench/ros2_camera_transport_offline.csv](bench/ros2_camera_transport_offline.csv)、[bench/ros2_camera_transport_live.csv](bench/ros2_camera_transport_live.csv)、[bench/ros2_camera_transport_lockstep.csv](bench/ros2_camera_transport_lockstep.csv)。

**(1) 大きさ・圧縮の時間・画質（同じ画像で比べた）**。Genesis が直接（ROS なし）描いた 100 枚（5 s、準備 2 s の後）を、同じプロセスの 1 スレッドで各方式に圧縮し、復号して raw と比べた。圧縮の時間は呼び出しの壁時計（RGB → YUV の変換を含む）。

```
docker compose -f docker/compose.ros2-mio.yaml -f docker/compose.ros2-camcomp.yaml -f docker/compose.ros2-mio.wsl.yaml \
  run --rm -v <scratch>:/s mio python3 scripts/bench_ros2_camera_transport.py offline \
  --res {640x360|1280x720} --cameras ego,side --frames 100 --out /s/offline.csv
```

1280×720（raw は 1 枚 2,764,800 B、20 Hz で 55.3 MB/s）:

| 方式 | ego: 平均 B / 1 枚（p95） | ego: raw の何分の 1 | ego: 20 Hz の MB/s | 圧縮 ms 平均（p95） | ego: PSNR 平均 dB（最小） | ego: SSIM 平均 | side（固定）: 平均 B |
|---|---|---|---|---|---|---|---|
| JPEG q50 | 36,028（41,840） | 77 | 0.72 | 1.4（1.6） | 38.3（37.2） | 0.987 | 36,232 |
| JPEG q75 | 50,202（59,956） | 55 | 1.00 | 1.4（1.6） | 40.3（39.2） | 0.992 | 51,488 |
| JPEG q90 | 82,225（100,010） | 34 | 1.64 | 1.5（1.6） | 42.8（41.7） | 0.996 | 85,052 |
| PNG レベル 1（可逆） | 565,549 | 4.9 | 11.3 | 22.2（24.2） | ∞ | 1 | 647,554 |
| zstd（gzip 1、可逆） | 674,088 | 4.1 | 13.5 | 12.7（15.2） | ∞ | 1 | 804,897 |
| H.264 libx264 CRF 23 | 21,503（61,325） | 129 | 0.43 | 5.5（6.0） | 40.3（39.2） | 0.989 | 9,368 |
| H.264 libx264 CRF 28 | 12,258（39,853） | 226 | 0.25 | 5.4（5.9） | 38.8（37.0） | 0.982 | 6,196 |
| H.264 NVENC CQ 28 | 8,838（26,742） | 313 | 0.18 | 4.6（5.0） | 40.0（38.5） | 0.991 | 3,778 |
| HEVC libx265 CRF 30 | 4,485（24,001） | 616 | 0.09 | 8.4（12.5） | 37.7（36.1） | 0.978 | 3,958 |
| HEVC NVENC CQ 30 | 6,963（19,117） | 397 | 0.14 | 4.4（4.9） | 39.7（38.2） | 0.990 | 3,057 |

640×360（raw 691,200 B、13.8 MB/s）: JPEG q75 18,830 B（1/37、0.42 ms、PSNR 37.6 dB）、H.264 libx264 CRF 28 5,006 B（1/138、2.6 ms、36.4 dB）、H.264 NVENC CQ 28 3,166 B（1/218、2.8 ms、37.4 dB）、HEVC NVENC CQ 30 2,595 B（1/266、2.6 ms）、PNG 1 189,802 B（6.7 ms）、zstd 234,788 B（4.3 ms）。

- H.264 / HEVC の p95 の大きさはキーフレーム（1 s ごと、5 枚）。平均はキーフレームを含む。固定のカメラ（side）では動画の圧縮がさらに効く（H.264 NVENC で 1/732）。
- SSIM は 8×8 の区画の輝度で計算した近似（方式どうしの比較用。絶対の値ではない）。
- NVENC の圧縮の時間（約 5 ms）の多くは CPU の RGB → YUV420 の変換（PyAV の `reformat`）と GPU への転送と考えているが、分けて測っていない。

**(2) realtime のブリッジ（RTF 1 の歩調、30 s）**。ブリッジのプロセスと、同じコンテナの購読者（best effort、keep last 10。すべて復号する）。遅れは `perf_counter`（CLOCK_MONOTONIC）どうしで、取得の開始（描画のワーカーへのスナップショットの送信）から受信のコールバックの入口まで。feedback は同じ購読者が受けた machine の feedback（100 Hz、best effort）の数と間隔。

```
... run --rm -v <scratch>:/s mio python3 scripts/bench_ros2_camera_transport.py live \
  --res {1280x720|640x360} --cameras {ego|ego,side} --transport {raw|jpeg|h264|zstd|hevc} \
  [--quality 75] [--encoder h264_nvenc|libx264|hevc_nvenc] [--tick-profile] --duration-s 30 --out /s/live.csv
```

| 解像度 | カメラ | 方式 | 届いた / publish（30 s） | 1 枚 B | 受信 MB/s | 圧縮 ms 平均 / p95 | publish → 受信 p50 / p99 ms | 取得 → 受信 p50 / p95 / p99 ms | 受け手の復号 ms | ブリッジの CPU（コア） | feedback 通/s / 間隔 p99 ms | overrun（約 3,314 tick） |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1280×720 | ego | raw | 584 / 600（**16 枚失った**）、2 回目 589 / 600（11 枚） | 2,764,800 | 53.8 | — | 2.5 / 3.0 | 33.9 / 34.9 / 35.6 | — | 0.48 | 100.0 / 15.0 | 3、2 回目 2 |
| 1280×720 | ego | JPEG q75 | 600 / 600、2 回目 600 / 600 | 48,544 | 0.97 | 1.4 / 1.6 | 0.14 / 0.26 | 32.3 / 33.3 / 34.4 | 4.4 | 0.55 | 100.0 / 11.2 | **24**、2 回目 **17** |
| 1280×720 | ego | H.264 NVENC | 599 / 599 | 8,571 | 0.17 | 5.0 / 7.3 | 0.17 / 0.28 | 36.3 / 38.7 / 45.2 | 1.6 | 0.56 | 100.0 / 11.3 | 2 |
| 1280×720 | ego | H.264 libx264 | 599 / 599 | 11,756 | 0.23 | 3.2 / 3.7 | 0.18 / 0.34 | 34.3 / 35.4 / 43.1 | 0.6 | 0.66 | 100.0 / 11.2 | 2 |
| 1280×720 | ego | HEVC NVENC | 599 / 599 | 6,637 | 0.13 | 4.6 / 7.0 | 0.17 / 0.33 | 36.0 / 38.2 / 40.3 | 2.2 | 0.57 | 100.0 / 11.3 | 2 |
| 1280×720 | ego | zstd（gzip 1） | 598 / 600（2 枚失った） | 579,476 | 11.6 | 12.4 / 16.4 | 0.45 / 0.75 | 43.4 / 46.3 / 52.6 | 5.9 | 0.75 | 100.0 / 15.5 | 10 |
| 1280×720 | ego,side | raw | 1150 / 1196（**46 枚失った**） | 2,764,800 | 106.0 | — | 2.7 / 4.2 | 36.0 / 54.8 / 56.8 | — | 0.56 | 100.0 / 17.4 | 4 |
| 1280×720 | ego,side | JPEG q75 | 1200 / 1200 | 49,805 | 1.99 | 1.4 / 1.7 | 3.0 / 4.0 | 37.1 / 57.1 / 58.2 | 4.3 | 0.68 | 100.0 / 12.3 | **29** |
| 1280×720 | ego,side | H.264 NVENC | 1184 / 1184 | 5,964 | 0.23 | 4.4 / 9.2 | 0.16 / 0.36 | 38.6 / 66.3 / 71.5 | 1.2 | 0.67 | 100.0 / 12.0 | 3 |
| 1280×720 | ego,side | H.264 libx264 | 1198 / 1198 | 8,776 | 0.35 | 3.3 / 3.8 | 0.18 / 0.31 | 37.2 / 57.0 / 59.0 | 0.6 | 0.82 | 100.0 / 11.8 | 3 |
| 640×360 | ego | raw | 600 / 600 | 691,200 | 13.8 | — | 0.70 / 0.91 | 31.1 / 32.0 / 32.5 | — | 0.47 | 100.0 / 11.7 | 2 |
| 640×360 | ego | JPEG q75 | 600 / 600 | 18,309 | 0.37 | 0.46 / 0.51 | 0.10 / 0.21 | 31.1 / 32.0 / 33.0 | 1.3 | 0.48 | 100.0 / 11.2 | **17** |
| 640×360 | ego | H.264 NVENC | 600 / 600 | 3,207 | 0.06 | 2.7 / 4.2 | 0.14 / 0.27 | 33.5 / 35.4 / 36.5 | 0.7 | 0.51 | 100.0 / 11.3 | 3 |
| 640×360 | ego | H.264 libx264 | 600 / 600 | 4,852 | 0.10 | 0.98 / 1.1 | 0.14 / 0.25 | 31.6 / 32.5 / 33.4 | 0.4 | 0.51 | 100.0 / 11.1 | 2 |
| 640×360 | ego,side | raw | 1186 / 1200（14 枚失った） | 691,200 | 27.3 | — | 0.91 / 1.4 | 31.8 / 41.9 / 51.9 | — | 0.49 | 100.0 / 12.4 | 2 |
| 640×360 | ego,side | JPEG q75 | 1200 / 1200 | 18,230 | 0.73 | 0.45 / 0.55 | 0.88 / 1.3 | 32.4 / 42.6 / 52.5 | 1.2 | 0.54 | 100.0 / 11.2 | **24** |
| 640×360 | ego,side | H.264 NVENC | 1199 / 1199 | 2,286 | 0.09 | 2.1 / 3.9 | 0.13 / 0.30 | 34.1 / 45.6 / 58.8 | 0.6 | 0.55 | 100.0 / 11.1 | 2 |
| 640×360 | ego,side | H.264 libx264 | 1200 / 1200 | 3,603 | 0.14 | 0.96 / 1.2 | 0.14 / 0.28 | 32.6 / 51.3 / 53.1 | 0.4 | 0.58 | 100.0 / 11.0 | 3 |

- 「失った」= 計時の間にブリッジが publish した画像（`--camera-timing-log`）のうち、受け手に届かなかったもの。同じ時刻の小さな `frame_info` はすべて届いた。**best effort の DDS で落ちたのは大きいメッセージ（raw、それより少なく zstd）だけ**で、JPEG / H.264 / HEVC は 0 枚だった。raw は 1280×720 の 1 台で 5 回とも 11〜24 枚（約 2〜4%。`--tick-profile` の回を含む）、2 台で 35〜46 枚。
- RTF は 20 行とも 0.9999〜1.0001。上書きは 0。描画器の飛ばしは 1280×720 の 2 台の NVENC で 8 枚、ほかは 0〜1。
- **feedback**: 20 行とも 100.0 通/s（間隔 p99 11〜17 ms）。圧縮のある行の間隔 p99（11〜12 ms、zstd 15.5 ms）は raw（15〜17 ms）より小さい。raw の変換と publish は executor にあり、圧縮は `images` スレッドに移ったため（ros2_sensors.ja.md §15.8.3）。
- **取得から受信までの遅れの絶対の値は、回によって変わる**: この表では 1280×720 の 1 台で p50 32〜36 ms。描画と tick（10 ms 刻み）の位相と考えているが、確かめていない。**比べるのは同じ組の中だけ**にする: 同じ組の中では、JPEG と x264 は raw とほぼ同じ（−1.6〜+0.4 ms）、NVENC は 2.4 ms 遅い（1280×720 の 1 台）。圧縮の時間は、raw の DDS の受け渡し（720p で publish → 受信 2.5 ms、圧縮は 0.14〜0.18 ms）とほぼ相殺する。zstd は圧縮に 12 ms かかり、約 10 ms 遅くなった。2 台では、同じスレッドで 2 枚を順に圧縮するので、後の 1 枚の publish → 受信が延びる（JPEG で p50 3.0 ms）。
- **overrun（ブリッジの一生、接続と準備を含む約 3,314 tick あたり）: JPEG だけが多い**。6 回で 17〜29、raw・H.264・HEVC は 2〜4、zstd は 10。tick の 1% 未満で、RTF と feedback の数は落ちていない。`--tick-profile` の 1 回ずつ（1280×720 の 1 台）: JPEG の 29 回は全部カメラの tick で、遅れの平均 12.8 ms（最大 33 ms）、その内訳は物理のスレッドの起き遅れ（wake）が平均 12.6 ms、step は 9.9 ms。raw（2 回、wake 3.7 ms）や NVENC（3 回、wake 4.7 ms）より起き遅れが大きい。圧縮の CPU 時間（1.4 ms）は x264 より短く、JPEG の圧縮が直接の原因とは言えない。OpenCV の並列のスレッドを 1 本にしても（`cv2.setNumThreads(1)`、2 回）、overrun の数は 19 と 17 で変わらなかった。**原因は分かっていない**。
- CPU は `/proc` の utime + stime を計時の間だけ取り、壁時計で割った。圧縮しても、ブリッジの CPU は raw より 0.0〜0.3 コア多いだけ。
- CSV の最後の 5 行は `--tick-profile` の行（列 `tp_*`）と、上の OpenCV のスレッドの試しの 2 行。

**(3) lockstep（歩調なし）の RTF**。`scripts/bench_ros2_genesis_rtf.py --camera-transport`（クライアントはそのトピックを購読して数える）。1280×720 の ego、2000 tick、指令 50 Hz、準備運転 20 指令、各 2 回（`--reps 2`）:

```
... run --rm -v <scratch>:/s mio python3 scripts/bench_ros2_genesis_rtf.py --ticks 2000 \
  --ticks-per-command 2 --model cad_wl --scenario pile --cameras ego --camera-res 1280x720 \
  --sensor-columns --warmup-commands 20 --modes {direct|lockstep} --reps 2 --out /s/lock.csv --append \
  [--camera-transport jpeg --camera-quality 75 | --camera-transport h264 --camera-encoder h264_nvenc|libx264]
# --out は必ず作業用の場所に。省くと outputs/bench/ros2_bridge_genesis_rtf.csv に書く。
# ROS のコンテナでは outputs/ が tmpfs で隠れているので、終了と同時に消える
```

| 方式 | RTF（1 回目 / 2 回目） | 1 tick の壁時計 ms | 物理の step ms / tick | 1 枚の変換（圧縮）ms | 描画 ms 平均 / p99 | 取得 → publish p50 / p99 ms | 届いた / publish |
|---|---|---|---|---|---|---|---|
| direct（ROS なし） | 3.43 / 3.37 | 2.92 / 2.97 | 2.91 / 2.96 | — | 6.8 / 12.7、6.9 / 12.8 | — | — |
| raw | 2.65 / 2.60 | 3.77 / 3.84 | 3.17 / 3.24 | 0.39（+ publish 0.79） | 11.2 / 15.6、11.1 / 15.7 | 19.4 / 25.1、19.5 / 25.5 | 401 / 409、400 / 409 |
| JPEG q75 | 2.65 / **2.36** | 3.78 / 4.23 | 3.11 / 3.52 | 1.5 | 7.8 / 13.1、**14.0 / 24.5** | 14.9 / 23.5、21.1 / 33.3 | 400 / 409 |
| H.264 NVENC | 2.46 / 2.41 | 4.07 / 4.15 | 3.21 / 3.28 | 2.5 | 7.0 / 13.1、6.9 / 13.0 | 15.7 / 24.6、15.9 / 22.2 | 400 / 409 |
| H.264 libx264 | 2.20 / 2.30 | 4.55 / 4.36 | 3.50 / 3.33 | 3.2 | 14.3 / 24.8、11.8 / 23.5 | 21.6 / 35.5、20.2 / 34.0 | 400 / 409 |

- **lockstep では圧縮で RTF が下がることがある**: raw（2 回の平均 2.63）に比べて、JPEG は 1 回目 ±0%、2 回目 −10%。NVENC −7〜−8%、libx264 −13〜−16%。lockstep の圧縮は executor のスレッドで、step の後のトピックの publish の中にある（専用スレッドは realtime だけ）。下がった回は描画のワーカーの時間も延びている（JPEG の 2 回目、x264。CPU の取り合いと考えているが、確かめていない。raw でも描画の時間は 7〜11 ms で回によって違う）。取りこぼしは 0。終わりのブーム・バケットの角度は 10 行とも同じ。
- CSV（[bench/ros2_camera_transport_lockstep.csv](bench/ros2_camera_transport_lockstep.csv)）はこの 10 行。

## 16. 関節レベルの指令と、受けた信号からの変換

### 16.7 cad_backhoe・cad_dozer・cad_truck の遅れと RTF（各条件 3 回、目安）

`scripts/bench_ros2_bridge.py`（遅れ）と `scripts/bench_ros2_genesis_rtf.py`（RTF）は、`--model cad_backhoe | cad_backhoe20 | cad_dozer | cad_truck`、`--motion`、`--joint-converter sample_skid_drive`、センサー（`--cameras`・`--lidars`）を受け付ける。計り方はホイールローダーと同じ（遅れ: 指令の publish から、その sequence を受け付けた feedback まで、クライアントの monotonic 時計。RTF: realtime は feedback の stamp、lockstep は pace なし）。

- 試験の信号（調整していない固定の信号。`scripts/bench_site_signals.py`）: 走行 0（その場に止まる）、1 番目の作業の関節を上限の 0.25 倍で 100 指令ごとに符号を反転、2 番目を 50 指令ごと。
- 環境: `coaria:ros2-mio` と WSL の GPU のオーバーレイ、物理は CPU、Fast DDS、1 本の executor、平地。どの実行も 1 回ずつ新しいコンテナで、各 rep の中で順番を混ぜて実行した。生データ: `docs/bench/ros2_bridge_latency_site.csv`、`docs/bench/ros2_bridge_genesis_rtf_site.csv`。

**遅れ**（realtime、30 s、3 回の p50 / p99 の範囲、ms）。受け付けなかった指令は全条件で 0。

| 機械 | 100 Hz の指令 p50 / p99 | 50 Hz の指令 p50 / p99 |
|---|---|---|
| cad_backhoe 運動学的な型 | 3.2〜7.6 / 3.9〜8.4 | 4.8〜11.1 / 5.7〜11.9 |
| cad_backhoe 動力学的な型 | 8.2〜12.9 / 9.7〜14.4 | 3.4〜13.1 / 4.8〜14.5 |
| cad_dozer 運動学的な型 | 4.1〜12.4 / 5.2〜13.6 | 2.7〜4.9 / 3.9〜5.9 |
| cad_dozer 動力学的な型 | 5.8〜13.0 / 7.0〜14.4 | 5.2〜10.3 / 6.4〜11.4 |
| cad_truck 運動学的な型 | 2.7〜6.5 / 4.0〜7.3 | 6.1〜10.6 / 7.1〜11.7 |
| cad_truck 動力学的な型 | 4.8〜13.0 / 5.9〜14.3 | 6.0〜12.6 / 7.3〜14.6 |

- p99 はすべて 15 ms 以下（物理の 1 刻み 10 ms の待ちを含む端から端まで）。同じ条件でも p50 が回ごとに 2〜3 倍ばらつくので、3 回では機械や型の違いは言えない。指令と刻みの位相によると推定したが確かめていない。
- cad_truck 運動学的な型の 100 Hz の 1 回で、3000 指令のうち 199 が同じ刻みの新しい指令に置き換わった（最新優先。overrun 0）。原因は確かめていない。

**RTF**（3000 刻み、3 回の値）

| 機械 | 直接 | lockstep（pace なし） | ブリッジによる低下 | realtime の RTF / overrun |
|---|---|---|---|---|
| cad_backhoe 運動学的な型 | 21.6〜22.6 | 14.0〜14.8 | 34% | 1.000 / 0 |
| cad_backhoe 動力学的な型 | 4.21〜4.46 | 3.91〜3.97 | 9% | 1.000 / 0 |
| cad_dozer 運動学的な型 | 33.1〜35.3 | 19.2〜19.8 | 43% | 1.000 / 0 |
| cad_dozer 動力学的な型 | 5.53〜5.64 | 4.88〜4.98 | 12% | 1.000 / 0 |
| cad_truck 運動学的な型 | 32.4〜33.9 | 19.0〜20.5 | 41% | 1.000 / 0 |
| cad_truck 動力学的な型 | 6.20〜6.31 | 5.23〜5.29 | –（§16.7.1 の計測） | 1.000 / 0 |
| cad_backhoe 運動学的な型 + LiDAR | – | 10.7〜10.9（LiDAR なしより −20〜−21%、§17.6） | – | 1.000 / 0 |
| cad_backhoe 動力学的な型 + LiDAR | – | 3.49〜3.51（−8〜−9%、§17.6） | – | 1.000 / 0〜1 |
| cad_backhoe 運動学的な型 + ego カメラ（`--render-mode deferred`） | – | – | – | 1.000 / **153〜171**（刻みの 4.5〜5.0%） |
| cad_backhoe 動力学的な型 + ego カメラ（`--render-mode deferred`） | – | – | – | 1.000 / **81〜120**（2.4〜3.5%） |

- 直接と lockstep の最後の関節の位置は、全条件で一致した（同じ信号で同じ結果）。
- 運動学的な型の機械は 1 刻みが軽い（直接の経路で約 0.3〜0.5 ms）ので、ブリッジの一定の費用の割合が大きくなり、低下は 34〜43%。動力学的な cad_backhoe・cad_dozer では 9〜12%。目標の 10% 以下は cad_backhoe 動力学的な型だけが満たした。ブリッジの費用の絶対値（1 回の step あたり約 0.44〜0.63 ms）と 1 回の step の刻みの数は §16.7.2。
- realtime の RTF 1 は全条件で保てた。センサーなしの overrun は 0（cad_truck 動力学的な型は §16.7.1）。LiDAR の行の lockstep は §17.6 の計測（スキャンを物理のスレッドで行う）、realtime はこの計測。
- cad_truck 動力学的な型の行は §16.7.1 の計測（`--warmup-commands 20`）。
- `--render-mode deferred` のカメラありの overrun は、運動学的な型（153〜171）のほうが動力学的な型（81〜120）より多い。動力学的な型のほうが 1 刻みは重いので、逆に見える。§17.6 の計測（132〜239）と同じ程度。内訳は §16.7.2: overrun はすべて（動力学的な型は各回 0〜2 回を除く）カメラを描いた刻みで、その刻みの step が約 10.7 ms（vis・描画・読み出しで運動学的な型は約 9.3〜9.5 ms、動力学的な型は約 7.4〜7.9 ms）。realtime の既定の `split` では、overrun はほぼなくなる（§16.7.3）。
- 未計測: CycloneDDS、ネイティブの Linux、センサーありの遅れ、cad_wl の同じ条件の基準。`--frontend cpp` と `--client-impl cpp` の運動学的な型の cad_backhoe・cad_dozer は §13.7。

#### 16.7.1 cad_truck 動力学的な型の最初の刻み（荷のリンクのカーネル）

**計測**（3 回、各回を新しいコンテナで。`coaria:ros2-mio` と WSL の GPU のオーバーレイ、物理は CPU、Fast DDS、1 本の executor、平地、`--warmup-commands 20`。生データ: `docs/bench/ros2_bridge_genesis_rtf_truck_stall.csv`、`docs/bench/ros2_bridge_latency_truck_stall.csv`。表は `note` が `stall-fix-*` の行）

| 項目 | 値 |
|---|---|
| 直接: 接続 | 9.46〜9.59 s |
| 直接: RTF（測る区間） | 6.20〜6.31 |
| lockstep: step の最大（ブリッジの一生、1 刻みあたり） | 4.4〜6.0 ms |
| lockstep: step の平均 | 1.66〜1.69 ms |
| lockstep: RTF（pace なし） | 5.23〜5.29 |
| lockstep: 接続 | 8.8 s |
| realtime（50 Hz、RTF 1）: step の最大 | 4.8〜8.8 ms |
| realtime: overrun / resync | 0 / 0（3 回とも） |
| realtime: 接続 | 8.8〜9.3 s |
| 遅れ 100 Hz: p50 / p99 | 6.4〜10.5 / 7.6〜12.1 ms |
| 遅れ 100 Hz: 置き換わった指令 / overrun | 0 / 0 |
| 遅れ 50 Hz: p50 / p99 | 4.7〜11.5 / 5.9〜12.7 ms |
| 遅れ 50 Hz: 置き換わった指令 / overrun | 0 / 0 |
| 遅れ: ブリッジの step の最大 | 4.8〜9.7 ms |
| 遅れ: 接続 | 9.4〜9.8 s |

- 直接と lockstep の最後の荷台の角度は同じ（−0.1019）。拒否は 0。
- 未確認: カーネルのキャッシュが冷えたとき（新しいボリューム）の接続の長さと最初の刻み。

#### 16.7.2 overrun の内訳とブリッジの一定の費用

**計測の条件**: `coaria:ros2-mio` と WSL の GPU のオーバーレイ、物理は CPU、Fast DDS、1 本の executor、WSL2、平地、3000 刻み、`--warmup-commands 20`。§16.7 と違い、**1 つの条件の 3 回を 1 つのコンテナで続けて回した**（各モードは別のプロセス）。ほかの負荷がホストの CPU を使っていた可能性がある（下の cad_truck 動力学的な型）。生データ: [bench/ros2_bridge_genesis_rtf_site_overrun.csv](bench/ros2_bridge_genesis_rtf_site_overrun.csv)（カメラあり）、[bench/ros2_bridge_genesis_rtf_bridge_cost.csv](bench/ros2_bridge_genesis_rtf_bridge_cost.csv)（センサーなし）。`note` は `laneE-<条件>-rall-p<順番>`（乱れた cad_truck 動力学的な型の 2 行は末尾に `-disturbed`、下の B）。

```
docker compose -f docker/compose.ros2-mio.yaml -f docker/compose.ros2-mio.wsl.yaml run --rm -T \
  -v <scratch>:/scr mio \
  python3 scripts/bench_ros2_genesis_rtf.py --reps 3 --ticks 3000 --rmw rmw_fastrtps_cpp \
  --sensor-columns --append --out /scr/rtf.csv --warmup-commands 20 --note <note> \
  --model cad_backhoe --motion kinematic|dynamic --cameras ego --render-mode deferred \
  --modes direct,lockstep,realtime --ticks-per-command 2      # cad_wl: --model cad_wl --cameras ego
```

**A. カメラありの realtime の overrun の内訳**（50 Hz の指令、ego 640×360 20 Hz。cad_backhoe は deferred、cad_wl は別プロセスの描画ワーカー（`auto`）。値は 3 回の範囲。overrun と遅れはブリッジの一生（約 3390 刻み）で数える）

| | cad_backhoe 運動学的な型 | cad_backhoe 動力学的な型 | cad_wl |
|---|---|---|---|
| RTF / overrun（刻みの %） | 1.000 / 199〜254（5.9〜7.5%） | 1.000 / 210〜325（6.2〜9.6%） | 1.000 / 0〜1 |
| 描いた刻みの overrun / 自分の刻みが 10 ms を超えた overrun | 199〜254 / 172〜225（全部が描いた刻み） | 208〜324 / 185〜307 | 0〜1 / 0 |
| 遅れ p99 / 最大 | 1.4〜2.2 / 4.2〜5.2 ms | 2.1〜2.4 / 4.9〜5.8 ms | 0 / 0〜1.3 ms |
| resync（5 周期以上の遅れ） | 0 | 0 | 0 |
| overrun の刻みの step（平均） | 10.6〜10.9 ms | 10.8〜10.9 ms | （1 回だけ） |
| 　うち vis（姿勢と地形の描き直し） | 3.4〜3.7 | 1.7〜1.9 | – |
| 　うち描画（render_draw） | 3.1〜3.3 | 3.0〜3.3 | – |
| 　うち読み出し（readback） | 2.6〜2.7 | 2.5〜2.7 | – |
| 　うち物理・地形・機械（physics + terrain + machine） | 1.1〜1.2 | 2.4〜2.8 | – |
| 　うち step_other | 0.15〜0.16 | 0.6〜0.7 | – |
| overrun の刻みの bridge / wake | 0.06〜0.07 / 0.10〜0.12 ms | 0.06 / 0.07〜0.13 ms | – |
| 全刻みの step の平均 | 2.6〜2.7 ms | 4.2〜4.4 ms | 3.1〜3.3 ms |
| 画像の取得から publish まで p50 | 60 ms | 60 ms | 30 ms |

- **overrun の刻みは、運動学的な型ではすべて、動力学的な型でもほぼすべて（各回 0〜2 回を除く）がカメラを描いた刻み**（20 Hz なので 5 刻みに 1 回）。その刻みの step が約 10.7 ms で、周期 10 ms を少し超える。運動学的な型では時間の大半がカメラの 3 つ（vis + 描画 + 読み出しで約 9.3〜9.5 ms）。動力学的な型ではカメラの 3 つが約 7.4〜7.9 ms で、残りの多くは物理・地形・機械（2.4〜2.8 ms）。ブリッジ（step の外）は 0.06 ms、wake は 0.1 ms で、ROS 側と GIL の取り合いは主因ではない。
- 遅れは小さい（p99 約 2 ms、最大 6 ms 以下、resync 0）。次の描かない刻み（1〜4 ms）で取り戻すので、RTF 1 は保たれる。
- **同じ処理が realtime では lockstep・直接より遅い**（バックエンドのタイマーの 1 刻みあたりの直接比）。運動学的な型では約 1.6〜3.6 倍（vis 1.6〜1.7、地形 1.7〜1.8、machine 1.9〜2.0、読み出し 3.3〜3.6 倍）、動力学的な型では読み出しが 1.4〜1.5 倍、vis・地形・物理は 1.0〜1.3 倍。運動学的な型の描いた刻みあたり（1 刻みあたりの 5 倍）の読み出し: 直接 0.64〜0.66 ms・lockstep 0.77〜0.78 ms → realtime 2.1〜2.3 ms（動力学的な型: 1.4〜1.5・1.5〜1.6 → 2.2 ms）、vis: 直接 1.9 → realtime 3.1〜3.3 ms。運動学的な型の machine（1 刻み）: 直接 0.18・lockstep 0.21 → realtime 0.35 ms。cad_wl のワーカーの描画も直接 6 ms・lockstep 9.5〜9.9 ms → realtime 19 ms（`render_ms_mean`）。**比べる範囲が違う**: realtime・lockstep の `be_*`（ブリッジの `backend_*_ms_per_tick`）はブリッジの一生（接続の後の準備運転・リセット・止めるときの `flush_render` のタイマーの時間を含む）をそのあいだの刻みの数で割ったもの、直接は時間を測る区間だけ。運動学的な型の差（1.6 倍以上）はこの違いでは説明しにくいと見ているが、分けて確かめてはいない。realtime は 1 周期の多くを眠っているので、CPU・GPU のクロックやキャッシュが下がる、と推定した（確かめていない。WSL2 で CPU の周波数は見ていない）。lockstep で計った描画の時間から realtime の overrun は予想できない。
- 1 刻みが 10 ms の境目にあるため、少しの違い（同じホストのほかの負荷など）で overrun の数が大きく変わる。
- cad_wl は描画が別のプロセスなので、物理のスレッドの描画は 0.1 ms（投げると受けるだけ）。overrun は 0〜1。

**描画の分け方**

- cad_backhoe・cad_dozer・cad_truck の realtime の既定は render_mode `split`（vis・描画・読み出しを別の刻みに分ける。§16.7.3）。
- これらの建機には、cad_wl のような描画のワーカーのプロセスはない。cad_wl では overrun 0（取得から publish まで 30 ms で、cad_backhoe の deferred の 60 ms より短い）。ワーカーにするには、現場の地形と機械の姿勢をワーカーに渡す仕組み（共有メモリ・メッシュの更新）が要る。
- realtime で処理が遅くなる現象（上）は `split` でも残る。

**B. ブリッジの一定の費用（lockstep − 直接、1 指令の step あたり、ms）と 1 回の step の刻みの数**（センサーなし、3 回の範囲）

| 機械 | 刻み / 指令 | 直接の step（平均 / p99） | lockstep の step（平均 / p99） | ブリッジの費用（平均 / p99 の差） | 直接 RTF → lockstep RTF（低下） |
|---|---|---|---|---|---|
| cad_backhoe 運動学的な型 | 1 | 0.47〜0.49 / 0.62〜0.67 | 0.92〜1.01 / 1.18〜1.33 | **0.45〜0.52** / 0.55〜0.68 | 20.4〜21.1 → 9.95〜10.8（48〜51%） |
| cad_backhoe 運動学的な型 | 2（既定） | 0.91〜0.98 / 1.13〜1.23 | 1.44〜1.49 / 1.81〜1.89 | **0.48〜0.53** / 0.65〜0.73 | 20.4〜21.9 → 13.4〜13.9（33〜37%） |
| cad_backhoe 運動学的な型 | 5 | 2.24〜2.36 / 2.77〜3.17 | 2.82〜2.87 / 3.54〜3.68 | **0.50〜0.63** / 0.37〜0.91 | 21.1〜22.3 → 17.4〜17.7（18〜22%） |
| cad_backhoe 動力学的な型 | 2 | 4.74〜4.78 / 5.68〜6.05 | 5.23〜5.26 / 6.73〜6.79 | **0.45〜0.50** / 0.68〜1.11 | 4.18〜4.22 → 3.80〜3.83（9%） |
| cad_dozer 運動学的な型 | 2 | 0.61〜0.64 / 0.84〜0.95 | 1.07〜1.19 / 1.31〜1.54 | **0.44〜0.55** / 0.44〜0.67 | 31.0〜32.9 → 16.8〜18.6（40〜46%） |
| cad_dozer 動力学的な型 | 2 | 3.68〜3.75 / 4.36〜4.73 | 4.21〜4.26 / 5.43〜5.56 | **0.46〜0.58** / 0.83〜1.17 | 5.33〜5.44 → 4.70〜4.75（11〜14%） |
| cad_truck 運動学的な型 | 2 | 0.61〜0.63 / 0.79〜0.83 | 1.08〜1.14 / 1.41〜1.48 | **0.45〜0.53** / 0.58〜0.69 | 31.9〜32.9 → 17.5〜18.5（42〜47%） |
| cad_truck 動力学的な型 | 2 | 3.27（3 回目） / 3.87 | 3.76 / 4.56 | **0.49**（3 回目だけ） / 0.69 | 6.12 → 5.32（13%、3 回目） |

- **ブリッジの費用は機械・運動学的な型か動力学的な型か・1 回の刻みの数によらず、1 回の step あたり約 0.44〜0.63 ms**（平均の差、乱れた cad_truck 動力学的な型を除く全回）。運動学的な型の低下（33〜51%）が大きいのは、直接の 1 刻みが約 0.3〜0.5 ms と軽く、同じ 0.5 ms の割合が大きいため。動力学的な型（1 刻み約 1.6〜2.4 ms）では 9〜14%。§16.7 の割合（運動学的な型 34〜43%、動力学的な cad_backhoe・cad_dozer 9〜12%）と合う。
- カメラありの lockstep では費用が増える: cad_backhoe 運動学的な型 0.90〜0.95 ms、動力学的な型 1.0〜2.8 ms、cad_wl 0.85〜1.04 ms（画像の変換と publish を含む。A の CSV）。
- cad_truck 動力学的な型は、直接の 2 回目で全部の部分（タイマーの全項目）が約 1.6〜1.8 倍遅く、接続も 14 s と長かった。lockstep の 1 回目も全部の部分が約 1.2 倍遅かった（RTF 4.42、ほかの 2 回は 5.19〜5.32）。ほかの負荷と推定（確かめていない）。この 2 行は CSV の `note` の末尾を `-disturbed` にして、**表と範囲から除いた**。lockstep の 2 回目は乱れていないが、そのブリッジの費用の列（−2.0 ms）は乱れた直接の 2 回目を引いたものなので使わない（lockstep の 1 回目の費用 +1.3 ms も同じく使わない）。表の cad_truck 動力学的な型は両方とも乱れのない 3 回目だけ。

- 未計測: センサーありで刻みを変えたとき、動力学的な機械で刻みを変えたとき。
- C++ の前段（`--frontend cpp`、§13.7）では、運動学的な型の cad_backhoe・cad_dozer（2 刻み / 指令）で、ブリッジの費用は C++ 前段 + Python のクライアントで 0.46〜0.64 ms（rclpy 0.46〜0.59 ms とほぼ同じ）、C++ 前段 + C++ のクライアントで 0.27〜0.34 ms。低下は、C++ 前段 + Python のクライアントで cad_backhoe 33〜35%・cad_dozer 40〜47%、C++ 前段 + C++ のクライアントで 22〜33%（cad_backhoe 22〜24%、cad_dozer 31〜33%）で、どれも 10% 以下には届かない。

#### 16.7.3 描画を刻みに分ける: render_mode `split`（realtime の既定）

**画像の一致**（Docker なし、Genesis 1.5.0、WSL の GPU）: cad_backhoe、ego 640×360、500 刻み（走行と旋回・ブームを 100 刻みごとに反転、粒のプールは素材の既定）で、deferred と split の全フレームの sha256 を比べた。

| 条件 | フレーム（stamp） | 一致 | 集約の sha256（先頭 16 桁、両モード同じ） |
|---|---|---|---|
| 運動学的な型 | 101 | 101 / 101（違う画像 101） | `0eaf924586841892` |
| 運動学的な型 + 深度 | 202（色 101 + 深度 101） | 202 / 202 | `6f2a24ccdd074282` |
| 動力学的な型 | 101 | 101 / 101 | `d922f531d5fbf4b3` |
| 動力学的な型 + 深度 | 202 | 202 / 202 | `bb7c2ac8884e2347` |

- 最後の関節の位置も一致（描画は物理を変えない）。
- 凍結の確かめ（`tests/test_site_split_render.py`）: vis の後に機械の姿勢を変えて `scene.step()` しても、描いた画像は deferred の同じ刻みと一致する。凍結を外すと違う画像になる（試験が古い描画を見分けられること）。

**計測**: `coaria:ros2-mio` と WSL の GPU のオーバーレイ、物理は CPU、Fast DDS、WSL2、平地、3000 刻み、`--warmup-commands 20`、`--ticks-per-command 2`、ego 640×360 20 Hz、cad_backhoe。各条件 3 回。**1 回ずつ新しいコンテナで、3 回の中で deferred と split を交互に**回した（深度なしと深度ありは見出しが違うので別のセッション。どちらもほかの計測と重ねずに続けて実行）。生データ: [bench/ros2_bridge_genesis_rtf_site_split.csv](bench/ros2_bridge_genesis_rtf_site_split.csv)（深度なし）、[bench/ros2_bridge_genesis_rtf_site_split_depth.csv](bench/ros2_bridge_genesis_rtf_site_split_depth.csv)（`--depth-cameras ego`）。表は `note` が `laneA2b-<運動モデル>-<async|split>-depth<no|yes>-r<回>` の行。`note` の `async` は deferred の行（`--render-mode deferred` と同じ）。`laneA2-…` は別のセッションの行（`splitk2` は読み出しを k+2 にした試し。k はカメラの刻みで、刻みの表は ros2_sensors.ja.md §16.7.3）。

```
docker compose -f docker/compose.ros2-mio.yaml -f docker/compose.ros2-mio.wsl.yaml run --rm -T \
  -v <scratch>:/scr mio \
  python3 scripts/bench_ros2_genesis_rtf.py --reps 1 --ticks 3000 --rmw rmw_fastrtps_cpp \
  --sensor-columns --append --out /scr/<csv> --warmup-commands 20 --note <note> \
  --model cad_backhoe --motion kinematic|dynamic --cameras ego --camera-res 640x360 \
  [--depth-cameras ego] --render-mode deferred|split --modes lockstep,realtime --ticks-per-command 2
```

**A. realtime**（3 回の範囲。overrun と遅れはブリッジの一生、約 3390 刻み）

| 条件 | overrun（刻みの %） deferred → split | 遅れ p99 / 最大 [ms] deferred → split | 取得から publish まで p50 [ms] deferred → split |
|---|---|---|---|
| 運動学的な型 | 185〜280（5.5〜8.3%）→ **0〜1**（0〜0.03%） | 1.6〜1.9 / 4.5〜11.0 → 0 / 0〜1.7 | 60 → 44 |
| 動力学的な型 | 165〜194（4.9〜5.7%）→ **0〜1** | 1.6〜1.8 / 3.8〜5.7 → 0 / 0〜0.2 | 60 → 45 |
| 運動学的な型 + 深度 | 650〜655（19.2〜19.3%）→ **10〜19**（0.3〜0.6%） | 4.7〜5.2 / 8.4〜9.7 → 0 / 1.2〜4.2 | 63 → 47 |
| 動力学的な型 + 深度 | 686〜696（20.2〜20.5%）→ **40〜52**（1.2〜1.5%） | 4.8〜5.6 / 9.1〜12.6 → 0.1〜0.4 / 3.4〜6.7 | 64 → 48 |

- 全条件で RTF 1.000、resync 0、画像の上書き・キューのあふれ 0、深度の欠け 0。publish の数はブリッジの一生の刻みの数で決まる（ほぼ全部 678。運動学的な型 + 深度の split の 2 回目だけ 3423 刻みで 684）。
- 深度ありで残る overrun は、ほぼ読み出しの刻み（overrun の刻みの内訳で読み出しが 6.2〜9.7 ms）。深度の blit と `glReadPixels` が 1 刻みに収まりきらない。この表の深度ありの split は、深度の読み出しを 1 刻み前に分けない形で測った値。深度を分ける形の値は §16.7.4。

**B. lockstep（pace なし）の RTF**（3 回の範囲）

| 条件 | deferred | split | 差（中央どうし） |
|---|---|---|---|
| 運動学的な型 | 4.35〜5.10 | 4.88〜5.00 | 範囲が重なる |
| 動力学的な型 | 2.54〜2.55 | 2.41〜2.46 | 約 −4% |
| 運動学的な型 + 深度 | 4.00〜4.23 | 3.61〜3.75 | 約 −12% |
| 動力学的な型 + 深度 | 2.16〜2.23 | 2.12〜2.13 | 約 −3% |

- split の lockstep は少し遅い（深度ありの運動学的な型で約 −12%、中央どうし）。カメラのタイマーの和（vis + render_draw + readback の 1 刻みあたり）は、運動学的な型で deferred 1.04〜1.10 → split 1.07〜1.10 ms、動力学的な型で 1.13〜1.14 → 1.20〜1.25 ms、運動学的な型 + 深度で 1.38〜1.45 → 1.65〜1.72 ms、動力学的な型 + 深度で 1.56〜1.60 → 1.68 ms。lockstep の刻みは 1〜2 ms と短いので、k+4 でも描いてから数 ms しか経たず、読み出しが待つと推定した（確かめていない）。GL のコンテキストを 1 つのカメラの周期に 1 回でなく 2 回（描画と読み出し）掴むことも差の候補（分けて計っていない）。
- lockstep で画像が失われないこと、stamp・sequence が同じことは `tests/test_ros2_site_sensors_genesis.py`（split の 2 件と、周期 1 刻みの lockstep のリセットの 1 件）で確かめた。

#### 16.7.4 深度の読み出しを 1 刻み前に分ける

**どこに時間がかかるか**（ホスト、Genesis 1.5.0、WSL の GPU、cad_backhoe 運動学的な型、ego 640×360 20 Hz、1000 刻み、各 1 回。生データは残していない）

| 条件 | GPU を待つ（`glFinish`）[ms/フレーム] | 転送（`glReadPixels`）[ms/フレーム] |
|---|---|---|
| 深度なし、歩調なし（lockstep 相当） | 0.2〜0.5 | 0.7〜1.0 |
| 深度なし、10 ms の歩調（sleep / busy-wait） | 0.3 | 1.8〜2.3 |
| 深度あり、歩調なし | 0.2〜0.7 | 2.1〜3.1 |
| 深度あり、10 ms の歩調 | 0.3 | 5.1〜6.3 |

- 待つ時間は小さく、ほとんどが転送。転送は歩調を合わせると 2〜3 倍に延びた。busy-wait にしても延びたので、CPU のアイドルが原因ではない（GPU のクロックか WSL の経路と推定、確かめていない）。
- ホストの同じ歩調で深度を k + 3 に分けたときの 1 フレームあたりの時間は、深度の半分（blit と深度の読み出し）が 3.7〜4.2 ms、色の読み出しが 1.7〜1.9 ms（歩調あり）。

**計測**（ブリッジ）: `coaria:ros2-mio`、WSL の GPU、Fast DDS、平地、3000 刻み、`--warmup-commands 20`、`--ticks-per-command 2`、cad_backhoe、ego 640×360 20 Hz + `--depth-cameras ego`、`--render-mode split`、`--modes lockstep,realtime`。各条件 3 回、1 回ずつ新しいコンテナ。生データ: [bench/ros2_bridge_genesis_rtf_site_split_prefetch.csv](bench/ros2_bridge_genesis_rtf_site_split_prefetch.csv)（表は `note` が `dpre-<運動モデル>-branch-r<回>` の行）。

| 条件 | realtime の overrun | 取得から publish まで p50 [ms] | lockstep の RTF |
|---|---|---|---|
| 運動学的な型 + 深度 | 1〜8（0.03〜0.24%） | 43 | 3.28〜3.55 |
| 動力学的な型 + 深度 | 40〜97（1.2〜2.9%） | 45〜46 | 1.83〜2.01 |

- 深度の欠け 0、画像の上書き・キューのあふれ 0。動力学的な型の 2 回目は、1 回だけ 131 ms の遅れがあり、resync 2、publish 673 だった（ほかの負荷か分からない。ほかの回は 678）。
- 動力学的な型で残る overrun は読み出しの刻みで起きる（overrun の刻みの内訳の平均: 読み出し 3.7〜5.8 ms、地形 2.5〜2.9 ms、物理 1.3 ms）。深度の刻み（k + 3）と色の刻み（k + 4）は同じ「読み出し」のタイマーに入るので、この CSV ではどちらか分けられない。ホストでは深度の半分のほうが長かった（上）ので、深度の刻みの可能性が高いと推定している（確かめていない）。

**lockstep で split が少し遅い理由**（§16.7.3 B の残り）

- 待つ時間ではなかった。ホストで読み出しを描画の 3・4・5 刻み後に動かしても、合計（1 刻みの壁時計時間）は一定の向きに変わらなかった（深度なし 1.81〜1.95 ms、深度あり 2.19〜2.47 ms。3 つのセッションの各 1 回を合わせた範囲）。
- 差はフレームあたりの GL のコンテキストの持ち替えの回数にある。deferred は 1 回、split は 2 回（描画と読み出し）。コンテキストを放す処理は WSL2 で約 0.7 ms かかる（`gl_context`）。放さない実験では split の描画がフレームあたり約 0.3 ms 短くなり、lockstep の差は 1 刻みあたり約 +5〜12% から約 +5% になった（深度なし 1.66 → 1.75 ms、深度あり 2.00 → 2.10 ms）。残りの差（1 刻みあたり約 0.1 ms、フレームあたり約 0.5 ms）の原因は分からない。
- コンテキストを放さない方式は採らない。GL を使うスレッドが 1 つでない（接続は main、realtime は物理のスレッド、lockstep は executor のスレッド）ので、ほかのスレッドがコンテキストを持てなくなる。lockstep の既定は deferred のまま。
- 深度ありの split では、深度を読む刻みでもう 1 回持ち替える（フレームあたり 3 回）。realtime ではその刻みに余裕がある。
- 未計測: カメラ 2 台以上、cad_dozer・cad_truck、深度なしの計測（深度なしの経路は §16.7.3 と同じ）、ネイティブの Linux。

## 17. LiDAR と、cad_backhoe・cad_dozer・cad_truck のセンサー

### 17.6 計測（各 3 回、目安）

`coaria:ros2-mio` と WSL の GPU のオーバーレイ、物理は CPU、Fast DDS。realtime は 50 Hz の指令で 30 s。

| 条件 | RTF | overrun（30 s） | 備考 |
|---|---|---|---|
| cad_backhoe realtime、なし / LiDAR | 1.000 | 0〜1 | 運動学的な型・動力学的な型とも |
| cad_backhoe realtime、ego カメラ（`--render-mode deferred`） | 1.000 | **132〜239** | 刻みの 4〜8 %。画像 19.9 Hz、取得から publish まで p50 約 60 ms |

- 1 スキャン（ホスト CPU）: cad_backhoe で generic16 1.6 ms、generic32 6.1 ms。
- lockstep のスキャンは物理のスレッドで行う（ros2_sensors.ja.md §17.3）。LiDAR なしとの比（3 回、50 Hz の指令、平地、generic16）: cad_backhoe 運動学的な型 **10.7〜10.9**（なし 13.4〜13.8。−20〜−21%）、cad_backhoe 動力学的な型 **3.49〜3.51**（なし 3.81〜3.86。−8〜−9%）。スキャン 1 回は物理のスレッドで 1.5〜2.0 ms。点群は全回 304 枚、落ち 0、tail 0。生データ [bench/ros2_bridge_genesis_rtf_lidar_inline.csv](bench/ros2_bridge_genesis_rtf_lidar_inline.csv)（表は `note` が `branch-` で始まる行）。
- **物体（`--lidar-objects all`）**: メッシュでの RTF は、ROS なしの直接経路で [lidar_viz.ja.md](lidar_viz.ja.md) §5.3 に載せた（どれも 1 以上）。ブリッジを通した計測はしていない。
- 未計測: ブリッジを通した `--lidar-objects all` の RTF、cad_wl の LiDAR ありの RTF、100 Hz の指令、カメラと LiDAR の同時、CycloneDDS、ネイティブの Linux。cad_backhoe・cad_dozer・cad_truck の遅れと lockstep は §16.7。

## 18. 深度画像

### 18.5 計測（各 3 回、同じセッション、目安）

`coaria:ros2-mio` と WSL の GPU のオーバーレイ（Mesa D3D12）、物理は CPU、Fast DDS。ego カメラ 640×360、20 Hz、`fast`、`--scenario flat`、50 Hz の指令（`--ticks-per-command 2`）、3000 tick（realtime は 30 s）。各 rep で、機械ごとに「深度なし → あり」を回した（ほかの仕事と重ねていない）。クライアントは深度のトピックも購読して数える。生データ [bench/ros2_bridge_genesis_rtf_depth.csv](bench/ros2_bridge_genesis_rtf_depth.csv)（18 行、`note` = `S4-<機械>-<depth|nodepth>-r<回>`）。

コマンド（1 回分）:

```bash
docker compose -f docker/compose.ros2-mio.yaml -f docker/compose.ros2-mio.wsl.yaml run --rm \
  -v <scratch>:/scr mio python3 scripts/bench_ros2_genesis_rtf.py \
  --reps 1 --ticks 3000 --rmw rmw_fastrtps_cpp --modes direct,lockstep,realtime --cameras ego \
  --camera-res 640x360 --sensor-columns --append --scenario flat [--depth-cameras ego] \
  [--model cad_backhoe --motion kinematic --joint-converter sample_skid_drive --render-mode deferred] \
  --out /scr/<機械>_<depth|nodepth>.csv --note S4-...
```

| 機械（描画） | 指標 | 深度なし（3 回） | 深度あり（3 回） | 差（平均） |
|---|---|---|---|---|
| cad_backhoe 運動学的な型（deferred、物理のスレッドで描く） | direct の RTF | 5.95 / 6.57 / 6.60 | 5.30 / 4.29 / 5.41 | −21% |
| | lockstep の RTF | 4.94 / 4.98 / 5.05 | 3.98 / 3.28 / 4.06 | **−24%**（r2 を除くと −19%） |
| | realtime の overrun（約 3390 tick） | 196 / 145 / 213（4.3〜6.3%） | 660 / 636 / 642（**18.8〜19.5%**） | |
| | realtime の 1 tick の step の平均 | 2.51〜2.60 ms | 3.30〜3.38 ms | +0.77 ms（1 枚あたり約 3.9 ms） |
| | 取得から publish まで p50（realtime） | 59.3〜59.8 ms | 63.4〜63.6 ms | +4 ms |

- 深度の 32FC1 への変換は 1 枚 0.12〜0.16 ms、`publish()` は 0.19〜0.26 ms（executor のスレッド。CSV の `depth_convert_ms_mean` / `depth_publish_ms_mean`、cad_backhoe の lockstep と realtime の 6 行）。同じ CSV の色（`camera_convert_ms_mean` / `camera_publish_ms_mean`）は、深度なしの 6 行で 0.084〜0.095 / 0.184〜0.201 ms、深度ありの 6 行で 0.080〜0.098 / 0.194〜0.239 ms（深度で色の分は変わらない）。lockstep では深度の欠けはなかった（`depth_missing` 0）。realtime の受信は best effort（色の画像と同じ程度の落ち）。
- **cad_backhoe**: これらの建機はワーカーがなく、deferred の読み戻し（`collect`）も物理のスレッドなので、深度の blit・`glReadPixels`（WSL の D3D12）・線形化がそのまま物理のスレッドに乗る。realtime の overrun は深度なしでもこの CSV の 3 回で 4.3〜6.3%（145〜213 / 約 3390 tick。§17.6 の別の回では 4〜8%）あり、深度で 18.8〜19.5% になる。**これらの建機の realtime で深度を使うのは、`--render-mode deferred` では勧めない**（realtime の既定の `split` では深度ありの overrun は、運動学的な型で 0.03〜0.24%、動力学的な型で 1.2〜2.9%、§16.7.4）（lockstep は失わない）。
- Docker なし（同じ GPU、1 回、200 枚）の cad_backhoe 運動学的な型の ego 640×360: deferred の `collect` 0.71 → 2.08 ms（+1.37 ms。うち `depth_from_render` 0.13 ms。`bridge_status` の `depth_convert_ms_mean` はブリッジの側の `Image` への変換で、別のもの）、1 枚の間の wall 7.50 → 9.05 ms。sync の `render` 3.36 → 4.60 ms。コンテナ（上の +3.9 ms）より小さい。残りの内訳（深度の blit・`glReadPixels`・numba の線形化）は分けていない。

## 19. 標準のメッセージで動かすサンプル

### 19.5 Genesis のビューアでシミュレーションを見る（`--viewer`）

確かめたこと（WSL2、イメージ `coaria:ros2-genesis`、物理は CPU、Fast DDS。それぞれ 1 回の実行）: 窓 `Genesis 1.5.0` が WSLg の画面に GL のエラーなしで開き（GLX と Mesa。llvmpipe か、`--wsl-gpu` で D3D12）、機械、山、地形が映りました。`cmd_vel` と `joint_cmd` への `ros2 topic pub` で機械が動きました（`joint_states` も追従）。RTF は `bridge_status` の `window_rtf` から（2 秒の窓、1 回の実行で 8 窓、動かしている間）:

| 機種（運動モデル） | ビューア | `window_rtf` | 窓ごとの step の平均 | overrun / tick |
|---|---|---|---|---|
| cad_backhoe（kinematic） | なし | 1.000（すべて） | 0.7〜1.0 ms | 0 / 4200 |
| cad_backhoe（kinematic） | llvmpipe | 0.81〜1.00（平均 0.95） | 6.7〜11.9 ms | 9280 / 11779 |
| cad_backhoe（kinematic） | `--wsl-gpu` | 1.00〜1.005 | 4.4〜6.1 ms | 381 / 4000 |
| cad_wl（dynamic） | なし | 1.000（すべて） | 2.5〜3.7 ms | 2 / 3783 |
| cad_wl（dynamic） | `--wsl-gpu` | 1.000、1 窓だけ 0.06 | 5.0〜7.3 ms | 429 / 3749 |

- ビューアなしの kinematic の cad_backhoe は、Genesis のシーンをまったく作りません。ビューアありではシーンを作り、tick ごとに同期するので、step が長くなります。
- ビューアありの cad_wl: 最初の指令で 1 つの step が 2.5 秒かかりました（RTF 0.06 の窓）。ビューアなしでは、その最初の step は 183 ms でした。llvmpipe での cad_wl は測っていません。
- llvmpipe は CPU のスレッドをたくさん使い、物理と取り合います。この計測では、ほとんどの窓で RTF が 1 を下回りました。WSL2 では `--wsl-gpu` を使ってください。

## 20. 1 つのブリッジに複数の機械を載せる（場面のブリッジ）

### 20.6 RTF

`free_scene.toml`（4 台）で、全機械に 20 Hz で `SceneSample` の指令を送ったときの値です。粒なし、10 s、3 回の平均です（2026-12-27、イメージ `coaria:ros2-genesis`、CPU。RTF は、指令を送る側のループで測りました）。

| 運動モデル | ROS なし | lockstep | 差 |
|---|---|---|---|
| 動力学的な型 | 1.66 | 1.61 | -3% |
| 運動学的な型 | 6.4 | 6.4 | 実行ごとのばらつき（5.8〜7.2）の中 |

終わりの関節の値は、ROS があってもなくても同じでした。realtime の RTF は、どちらの型でも 1.00 でした。動力学的な型（3 回）では、約 1090 tick のうち 5〜7 回が間に合わず、いちばん長い tick は約 0.2 s でした。運動学的な型（1 回）では、遅れはありませんでした。

センサーを付けたとき（同じ場面、同じ日、動力学的な型、6 s、3 回の平均。GPU で描画しないイメージなので、カメラなし。センサーのトピックを受ける相手もなし）。「センサー」は、LiDAR `roof` 1 台（10 Hz、`lidar_objects` は `off`）と、センサーセット `<model>_basic` です。

| センサーのある機械 | ROS なし | lockstep | realtime |
|---|---|---|---|
| なし | 1.86 | 1.72 | 1.00 |
| 4 台のうち 1 台（`loader_1`） | 1.65 | 1.61 | 1.00 |
| 4 台すべて | 1.40 | 1.25 | 0.96 |

- 1 台だけに付けたとき、realtime では約 680 tick のうち 15〜20 tick が遅れました（センサーなしでは 4〜10 tick）。
- 4 台すべてに付けると、realtime は実時間にわずかに届かず、ほとんどの tick が遅れます。物理と並んで、毎秒およそ 2000 のメッセージを送るためです。
- `lidar_hz` を 5 にするか、LiDAR の数を減らすと軽くなります。
