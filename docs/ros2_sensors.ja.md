# ROS 2 ブリッジのカメラ・深度・LiDAR

[English](ros2_sensors.md) | 日本語

ROS 2 ブリッジ（SIM）から、カメラの画像、深度画像、LiDAR の点群を出す方法です。
ブリッジの起動は [ros2.ja.md](ros2.ja.md)、計測の記録は [ros2_measurements.ja.md](ros2_measurements.ja.md)、テストの内容は [ros2_internals.ja.md](ros2_internals.ja.md) にあります。

- **節の番号は、この 4 つの文書で共通**です。ここにない番号は、ほかの文書にあります。
- 知りたいことから探す:

| 知りたいこと | 節 |
|---|---|
| カメラの画像を出す、オプション、トピック | §15.1、§15.2 |
| 画像を圧縮する、方式を選ぶ | §15.8、§15.8.5 |
| 描画のモード（`split` と `deferred`） | §16.7.3 |
| LiDAR の点群を出す | §17.1、§17.2 |
| 深度画像を出す | §18.1、§18.2 |
| realtime と lockstep の違い（画像や点群の取りこぼし、1 回の step の上限、遅れ） | §15.3、§17.3 |

## 目次

<!-- toc:start -->
- [15. カメラ](#15-カメラ)
  - [15.1 動かし方](#151-動かし方)
  - [15.2 トピック](#152-トピック)
  - [15.3 物理のスレッドから出すまで](#153-物理のスレッドから出すまで)
  - [15.6 計測の条件（cad_wl、各 3 回、剛体粒プールが既定）](#156-計測の条件cad_wl各-3-回剛体粒プールが既定)
  - [15.7 計測の結果（cad_wl、各 3 回）](#157-計測の結果cad_wl各-3-回)
  - [15.8 画像の圧縮（opt-in）](#158-画像の圧縮opt-in)
- [16. cad_backhoe・cad_dozer・cad_truck の描画のモード](#16-cad_backhoecad_dozercad_truck-の描画のモード)
  - [16.7.3 描画を刻みに分ける: render_mode `split`（realtime の既定）](#1673-描画を刻みに分ける-render_mode-splitrealtime-の既定)
  - [16.7.4 深度の読み出しを 1 刻み前に分ける](#1674-深度の読み出しを-1-刻み前に分ける)
- [17. LiDAR と、cad_backhoe・cad_dozer・cad_truck のセンサー](#17-lidar-とcad_backhoecad_dozercad_truck-のセンサー)
  - [17.1 動かし方](#171-動かし方)
  - [17.2 トピック](#172-トピック)
  - [17.3 いつ・どこで撃つか](#173-いつどこで撃つか)
  - [17.4 cad_backhoe・cad_dozer・cad_truck のカメラとリセット](#174-cad_backhoecad_dozercad_truck-のカメラとリセット)
  - [17.6 計測（各 3 回、目安）](#176-計測各-3-回目安)
- [18. 深度画像](#18-深度画像)
  - [18.1 動かし方](#181-動かし方)
  - [18.2 トピックと値](#182-トピックと値)
  - [18.3 受け渡し](#183-受け渡し)
  - [18.5 計測（各 3 回、同じセッション、目安）](#185-計測各-3-回同じセッション目安)
  - [18.6 未確認](#186-未確認)
<!-- toc:end -->

## 15. カメラ

カメラは opt-in で、付けなければカメラのトピックも処理もありません（リセットのサービスだけは、`Reset` のあるイメージでは常に出ます）。

### 15.1 動かし方

```bash
scripts/ros2_docker.sh build-genesis                   # 最初の 1 回：土台のイメージ coaria:ros2-genesis
scripts/ros2_machine_io.sh build                       # coaria:ros2-mio（Reset と SensorFrameInfo を含む overlay）
scripts/ros2_machine_io.sh --wsl-gpu shell             # WSL2: GPU（Mesa D3D12）で描く
python3 -m coaria.adapters.ros2.bridge --backend genesis --mode ros2_lockstep \
    --cameras ego --camera-res 640x360 --machine-io-profile cad_wl_canonical
```

| オプション | 既定 | 意味 |
|---|---|---|
| `--cameras` | なし | カンマ区切り。Genesis はプリセット名（`ego`、`side` など）、Mock は合成の画像（画素に tick と epoch を書く） |
| `--camera-res` | `640x360` | 幅x高さ |
| `--camera-hz` | 20 | 物理の周期（100 Hz）を割り切る値 |
| `--render-mode` | `auto` | `auto`（`async` は非推奨の別名。警告を出す）: 機械に合わせて選ぶ。ホイールローダーは描画のワーカー（別プロセス）で描く。cad_backhoe・cad_dozer・cad_truck は **realtime なら `split`、lockstep なら `deferred`**（画像・stamp は同じ）。`sync`: `step` の中で描く（lockstep だけ。realtime では拒否）。`deferred` / `split`: これらの建機だけ、そのモードに固定する（§16.7.3）。`deferred` は読み戻しを遅らせること（描いた画像を次のカメラの刻みで読み戻す）で、deferred shading（遅延シェーディング）ではない |
| `--renderer` | `rasterizer` | Genesis の描画方式。`rasterizer` か `raytracer`（オフライン用、見た目は `camera` だけ）。カメラでは `rasterizer` だけ |
| `--render-quality` | `fast` | Genesis の見た目。`fast`・`balanced`・`camera`。カメラでは `fast` か `balanced`。`camera`（どちらのレンダラーでも）はレンズの歪みと色収差をかけ、CameraInfo（歪みなしのピンホール）で表せないので拒否する（終了コード 2）。古い値 `photo` / `raytrace` は `camera` / `--renderer raytracer --render-quality camera` の非推奨の別名で、同じく拒否する |
| `--publish-tf-static` | なし | 機械に固定したカメラ（`ego`）の取付を `/tf_static` に出す（プロファイルがあれば、センサーの取付と 1 通にまとめる） |

- IMU などの小さなセンサーは`--machine-io-profile cad_wl_canonical`（ros2.ja.md §14）。
- `--frontend cpp` と `--cameras` は同時に使えない（終了コード 2）。
- `coaria:ros2-mio` でだけ動く（`coaria_io_msgs` が要る）。WSL2 では `--wsl-gpu`（`docker/compose.ros2-mio.wsl.yaml`）を付けないと、コンテナの中の描画は llvmpipe（CPU）になる。

### 15.2 トピック

| 名前 | 型 | QoS |
|---|---|---|
| `/<m>/sensors/camera/<cam>/image_raw` | `sensor_msgs/Image`（rgb8、step = 3 × 幅） | realtime: best effort、keep last 1、volatile。lockstep: reliable、keep last 40（20 Hz で、100 tick の step の 2 倍） |
| `/<m>/sensors/camera/<cam>/image_raw/compressed`、`.../image_raw/zstd`、`.../image_raw/ffmpeg` | `CompressedImage` / `FFMPEGPacket`（`--camera-transport` を付けたときだけ、`image_raw` の代わりに 1 本。§15.8） | 同上 |
| `/<m>/sensors/camera/<cam>/camera_info` | `sensor_msgs/CameraInfo`（ピンホールの K、`plumb_bob` の 0、R = 単位、P = [K \| 0]） | 同上 |
| `/<m>/sensors/camera/<cam>/frame_info` | `coaria_io_msgs/SensorFrameInfo`（sensor、epoch、sequence、stamp_ns） | 同上 |
| `/<m>/sensors/sync` | `coaria_io_msgs/SensorSync` | lockstep でプロファイルなしのとき。プロファイルありは `machine_io/sensor_sync` にカメラの枚数も入る |
| `/<m>/sensors/lidar/<name>` | `sensor_msgs/PointCloud2`（x y z intensity、float32） | `--lidars` のとき（§17） |

- 3 つのカメラのトピックは同じ header: stamp = **取得時刻**（描いた状態の模擬時刻。publish の時刻ではない）、frame_id = `camera_<cam>_optical`（REP-103 の光学フレーム）。
- `frame_info.sequence` は epoch ごとに 0 から、ブリッジが受け取った順に数える。realtime で上書きされたフレームや通信で失ったフレームは番号が飛ぶ。飛ばないもの: 描画器が忙しくて飛ばしたカメラの刻み（フレームができない。`render_skipped`）と、バックエンドの有界の受け渡しであふれたフレーム（番号を付ける前。`camera_drain_dropped`、lockstep では ERROR）。
- K は `coaria.rendering.ego_camera.pinhole_K`（ego は取付の `vfov_deg`、ほかのプリセットは 55°）。歪みのない画像にだけ出す（fail closed、`coaria.rendering.quality.pinhole_refusal`）: `render_randomize` と、画素を動かすカメラモデル（`--render-quality camera` の k1・k2・倍率色収差）は拒否する。後者は plumb_bob とは向きが逆の写像で、拡大と色ごとのずれも入るので、厳密な plumb_bob の係数がない。`balanced` は周辺減光・ぼけ・雑音・露出だけで、画素は動かないので通る。
- Ground Truth は出さない。カメラの世界での姿勢も出さない。
- `--publish-tf-static`: `ego` の取付を `rear_body` → `camera_ego_optical` として出す（実機でも校正で得られる静的な外部パラメータ。cad_wl では x 1.78 m、z 約 3.4 m（後軸の下の地面から。後軸の中心からは 2.60 m）、12° 下向き）。`/tf_static` は transient local・深さ 1 なので、センサー一式の取付と 1 通にまとめる（2 通に分けると、後から来た購読者には最後の 1 通しか届かない）。`side`・`chase` などの世界に固定・追従するプリセットには出さない（その姿勢は Ground Truth になる）。その frame_id は解決できない。`rear_body` の地図での姿勢はシミュレータは出さない（自己位置推定が出す）。

### 15.3 物理のスレッドから出すまで

- バックエンドの `drain_frames()` が、受け入れたフレームを取得の順にすべて渡す（`observe()` は最新の 1 枚だけで、5 tick を超える step では途中を失う）。物理のスレッドは、そのフレームの参照を `CameraOut` に移すだけ。変換と publish は executor のスレッド。
- realtime: カメラごとの最新優先の枠。描画は非同期で `render_wait=False`（忙しければそのカメラの刻みを飛ばす）。
- lockstep: 有界の FIFO。step の応答の後に、その step の間に戻った画像、同期の印の順に出す。非同期の描画は `render_wait=True` で、カメラの刻みで前の画像を待つ。画像は 1 回の描画の分遅れて届くので、step の終わりの時刻の画像は、次のカメラの刻みまでに出る。カメラありの lockstep の step は 100 tick まで。
- エピソードの最後には次のカメラの刻みがないので、lockstep のリセットと停止では、描画中の画像をバックエンドの `flush_render()` で待ち、その epoch のまま出して、同じ時刻の同期の印をもう一度出す（`camera_tail_published` に数える）。realtime のリセットで捨てる描画中の画像は `camera_reset_dropped` に数える。
- 接続のとき（t = 0）の画像は、最初の step（realtime は最初の tick）と一緒に出す（起動の時点では、まだ購読者がいないため）。
- コピー（ゼロコピーではない）: 描画器の出力 → 共有メモリ（ワーカー）→ 新しい配列（物理のプロセス、`poll()`）→ `Image.data`（executor、1 回）→ rclpy のシリアライズ。同期の描画では、渡すフレームを 1 回コピーする（描画器が出力を使い回すかを確かめた範囲では使い回していなかった: `tests/test_genesis_camera_drain.py` の出力 `aliases ... False`）。

### 15.6 計測の条件（cad_wl、各 3 回、剛体粒プールが既定）

- 比べた組: カメラと IMU などあり（S3）、センサーなし（S0）、センサーなしで高さ場だけ（R0）。
- 条件・表・コマンドは [ros2_measurements.ja.md](ros2_measurements.ja.md) §15.6 にあります。

### 15.7 計測の結果（cad_wl、各 3 回）

- realtime は、センサーありでも RTF 1.000（6 回とも）。overrun は 0〜2。
- lockstep の低下（指令 100 Hz / 50 Hz）: センサーあり 27.6% / 23.1%、センサーなし 19.7% / 10.9%。10% 以下の目標は満たしません。
- realtime の画像は best effort なので、数枚落ちることがあります。lockstep では落ちませんでした。取得から publish までは realtime で約 31 ms です。
- 条件・表・コマンドは [ros2_measurements.ja.md](ros2_measurements.ja.md) §15.7 にあります。

### 15.8 画像の圧縮（opt-in）

既定は `raw`（`sensor_msgs/Image` rgb8）。圧縮すると、image_transport の標準のトピック名で **1 本だけ** 出す（`image_raw` は出さない）。

**未確認**: ばらつき（ほとんど 1〜2 回）。JPEG の realtime の overrun の多さの原因（物理のスレッドの起き遅れ）。lockstep の RTF の低下を、lockstep でも専用のスレッドにして減らせるか（`sync` の印の順を守る必要がある）。購読者がいないときに圧縮しないこと。`h264_cuvid` で lockstep の束で届いたときに stamp と画素が合わない原因。rqt_image_view と RViz での表示。CycloneDDS、ネイティブの Linux、実機の回線。深度の圧縮。C++ の前段。

#### 15.8.1 動かし方

```bash
# イメージ coaria:ros2-camcomp（= coaria:ros2-mio + image_transport の plugin と FFMPEGPacket、apt の版を固定）
docker compose -f docker/compose.ros2-mio.yaml -f docker/compose.ros2-camcomp.yaml build mio
docker compose -f docker/compose.ros2-mio.yaml -f docker/compose.ros2-camcomp.yaml \
    -f docker/compose.ros2-mio.wsl.yaml run --rm mio bash      # WSL: GPU の描画と NVENC
python3 -m coaria.adapters.ros2.bridge --backend genesis --model cad_wl --scenario pile \
    --cameras ego --camera-res 1280x720 --camera-transport jpeg --camera-quality 75
```

| オプション | 既定 | 意味 |
|---|---|---|
| `--camera-transport` | `raw` | `raw` / `jpeg` / `png` / `zstd` / `h264` / `hevc` |
| `--camera-quality` | 方式ごと | `jpeg`: 品質 1〜100（75）。`png`: 圧縮レベル 0〜9（1）。`zstd`: zlib のレベル 1〜9（1、下の注意）。`h264` / `hevc`: CRF（libx264 / libx265）または CQ（NVENC）0〜51（28 / 30、小さいほど高画質） |
| `--camera-encoder` | `auto` | `h264` / `hevc`: `auto`（NVENC が開ければ `h264_nvenc` / `hevc_nvenc`、開けなければ `libx264` / `libx265`）か、その名前 |
| `--camera-bitrate-kbps` | 0 | `h264` / `hevc`: 0 = CRF / CQ。正なら目標のビットレート |
| `--camera-preset` | `ultrafast` / `p1` | `h264` / `hevc` のエンコーダのプリセット |
| `--camera-gop-s` | 1.0 | `h264` / `hevc`: キーフレームの間隔（秒） |
| `--camera-timing-log` | なし | 計測だけ（短いベンチ用）: 1 枚ごとの取得・圧縮・publish の時刻（CLOCK_MONOTONIC）をメモリに持ち、停止のときに CSV に書く（最大 200,000 行、2 カメラ 20 Hz で約 1.4 時間分） |

- `docker/Dockerfile.ros2-camcomp` の apt の版は、イメージ `coaria:ros2-genesis` が使う ROS の保管庫（[ros2_internals.ja.md](ros2_internals.ja.md) §12.2）の版に固定している（`-1noble.<日時>` まで）。新しい版を使うときは、`docker/Dockerfile.ros2-genesis` の `ROS_SNAPSHOT` を変え、その保管庫の `dists/noble/main/binary-amd64/Packages.gz` で版を調べて、2 つの Dockerfile の `ros-jazzy-*` の版を書き換え、`coaria:ros2-genesis` から順にイメージを作り直す。

#### 15.8.2 トピック

| 方式 | トピック | 型 | format / encoding |
|---|---|---|---|
| `raw` | `.../<cam>/image_raw` | `sensor_msgs/Image` | `rgb8` |
| `jpeg` | `.../<cam>/image_raw/compressed` | `sensor_msgs/CompressedImage` | `rgb8; jpeg compressed bgr8`（compressed_image_transport 4.0.7 と同じ。4:2:0、libjpeg-turbo） |
| `png` | `.../<cam>/image_raw/compressed` | `sensor_msgs/CompressedImage` | `rgb8; png compressed bgr8` |
| `zstd` | `.../<cam>/image_raw/zstd` | `sensor_msgs/CompressedImage` | `zstd`（zstd_image_transport 4.0.7 と同じ 17 バイトの頭 + encoding + **gzip**） |
| `h264` / `hevc` | `.../<cam>/image_raw/ffmpeg` | `ffmpeg_image_transport_msgs/FFMPEGPacket` | `h264;yuv420p;rgb8;rgb8`（codec;av の画素形式;cv_bridge の形式;元の encoding）、flags の bit 0 = キーフレーム、pts = 通し番号。公式の ffmpeg_image_transport 3.0.5 の publisher は rgb8 の入力で `h264;yuv420p;bgr8;rgb8` と書く（BGR に直してから符号化するため）。こちらは RGB から直接 YUV にするので 3 つ目を `rgb8` にしている。同じではない互換の形で、公式の subscriber（`republish`）で正しい色に復号できることを確かめた（`tests/test_ros2_camera_transport.py`） |

- QoS、header（stamp = 取得時刻、frame_id）、`camera_info`（1 枚ごとのまま。`serialize_message` の CDR で 1 通 373 B、`frame_info` 76 B。CompressedImage の圧縮データ以外の分は 72 B、FFMPEGPacket は 92 B。コンテナで rclpy の `serialize_message` で測った）、`frame_info`、`sync`、深度（`32FC1` のまま）は変えない。
- 標準の `image_transport republish` で読める（コンテナで確認、`tests/test_ros2_camera_transport.py`）:
  `ros2 run image_transport republish --ros-args -p in_transport:=compressed -p out_transport:=raw --remap in/compressed:=/wheel_loader/sensors/camera/ego/image_raw/compressed --remap out:=/view`
  （`zstd` は `in_transport:=zstd` と `in/zstd:=...`、H.264 / HEVC は `in_transport:=ffmpeg` と `in/ffmpeg:=...`）。
- **realtime では QoS の上書きが要る**: realtime のブリッジはカメラを best effort で出す。`republish` は既定で reliable で購読するので、QoS が合わず 1 枚も受け取らない（「incompatible QoS ... RELIABILITY」と出る）。次を足す:
  `-p qos_overrides./wheel_loader/sensors/camera/ego/image_raw/compressed.subscription.reliability:=best_effort`
  （トピック名は購読するもの。`tests/test_ros2_camera_transport.py::test_standard_republish_realtime_best_effort` で確認）。lockstep（reliable）では要らない。
- rqt_image_view と RViz では確かめていない。どちらも image_transport の plugin で読む作りなので読めるはずだが、未確認。realtime では同じく best effort の購読が要る。
- **H.264 の受け手は、ソフトウェアのデコーダを指定する**: `-p in.ffmpeg.decoders.h264:=h264`（HEVC は `in.ffmpeg.decoders.hevc:=hevc`）。指定しないと ffmpeg_image_transport 3.0.5 は NVIDIA の GPU が見えると `h264_cuvid` を最初に使う。`h264_cuvid` で見たこと（WSL の NVIDIA の GPU、Mock の画像）:
  - lockstep のブリッジ（step ごとに 2 枚ずつまとめて届く）から: 出力の stamp が画素と合わなかった。テスト（320×240、6 step）で 3 回とも 2 枚ずれた。20 step を続けて送ると 41 枚のうち 7 枚しか出ず、stamp は画素より 30 枚ほど先だった（1 回）。
  - realtime（20 Hz で一定に届く）: stamp と画素は合った（1 回）。直接の publisher と壊れにくい画素の番号で確かめても合い、4〜5 枚分（20 Hz で 200〜250 ms）出力が遅れた。
  - HEVC の `hevc_cuvid` は 64×48 で何も出さなかった（320×240 では出た）。
  - 原因（plugin の側）は調べていない。ソフトウェアのデコーダでは、どの条件でも stamp と画素は合った。
- **`zstd` の注意**: zstd_image_transport 4.0.7（Jazzy）の publisher は、名前に反して **gzip** で圧縮していた（公式の publisher の出力が `1f 8b` で始まる。本当の zstd のフレームを渡すと、その subscriber は空の画像を出した）。互換のため同じく gzip で書く。可逆だが、下のとおり速くも小さくもない。
- `--topic-map` の置き換えは `image_raw` のトピックだけを対象にしている（`image_raw/compressed` などはそのまま）。

#### 15.8.3 スレッドと取りこぼし

- 物理のスレッドでは圧縮しない。
- **realtime: 専用の `images` スレッド**で圧縮して publish する。executor は machine の feedback・`/clock`・`joint_states` を出した後、このスレッドを起こすだけで、圧縮を待たない。カメラごとの最新優先の枠で上書きされた画像は **圧縮する前に** 捨てる（数える）。H.264 の流れは壊れない。raw は executor で出す。
  - 確かめ（Mock、realtime、1280×720、ego と side、6 s、各 2 回）: 受信した feedback は raw 100.0 通/s（間隔 p99 19.7 ms、最大 20.5 ms）、JPEG 100.0〜100.2 通/s（p99 14.0〜14.6 ms、最大 15.5 ms）、PNG 100.0 通/s（p99 12.5 ms、最大 13.2 ms）、H.264 libx264 640×360 100.0 通/s（p99 11.6 ms）。圧縮は 4 方式とも `images` スレッドだけで走った。raw の変換と publish は executor にある。
- lockstep: executor のスレッドで、step の後のトピックの publish の中で圧縮する（`sync` の印は画像の後に出す必要があるため）。lockstep の応答は feedback を含むので、トピックの feedback が遅れても step は遅れない。
- OpenCV の JPEG / PNG は、RGB → BGR を `cv2.cvtColor`（GIL を放して変換する）でしてから `imencode` に渡す。
- **best effort の通信でパケットを失うと、H.264 / HEVC の受け手は次のキーフレームまで復号できない**（`--camera-gop-s`、既定 1 s。送り手は失ったことを知らない）。JPEG / PNG / zstd は 1 枚ずつ独立。
- 接続とリセット（epoch が変わった最初の画像）は必ずキーフレーム。途中から購読した受け手は次のキーフレームから復号できる。lockstep（reliable）では失わない。
- **非可逆（`jpeg`、`h264`、`hevc`）は画素を変える**。学習のデータ、画素まで比べるテストには `raw`（または可逆の `png` / `zstd`）を使う。

#### 15.8.4 計測（目安）

- 大きさ（1280×720、ego）: raw に比べて JPEG q75 は 1/55、H.264 は 1/226（libx264）〜1/313（NVENC）。
- realtime: raw は 1280×720 の 1 台で約 2〜4% の画像が落ち（640×360 の 1 台では 0 枚）、JPEG・H.264・HEVC は 0 枚。JPEG だけ overrun が 17〜29 と多く、原因は分かっていません。
- lockstep: 圧縮で RTF が 0〜16% 下がりました。
- 条件・表・コマンドは [ros2_measurements.ja.md](ros2_measurements.ja.md) §15.8.4 にあります。

#### 15.8.5 どれを使うか（この計測からの目安）

- **realtime の監視・遠隔の表示: JPEG q75**。1280×720 で 1/55（1 カメラ 1 MB/s）、PSNR 約 40 dB、圧縮 1.4 ms、1 枚ずつ独立（落としても次の 1 枚は読める）、標準の `image_transport republish` で読める（realtime は best effort の購読が要る、§15.8.2。rqt / RViz は未確認）。**ただし realtime の overrun が raw・H.264 の 2〜4 に比べて 17〜29（約 3,300 tick あたり、1% 未満）と多く、原因は分かっていない**（[ros2_measurements.ja.md](ros2_measurements.ja.md) §15.8.4 (2)）。RTF と feedback（100 通/s）は落ちていない。overrun を避けたいときは H.264 にする。
- **帯域の狭い回線、長いログ（rosbag）: H.264**（NVENC があれば `h264_nvenc`、なければ `libx264`）。1280×720 で 1/220〜1/310（0.2 MB/s）。ただし best effort で落とすと次のキーフレームまで読めない（`--camera-gop-s` を短くすると回復は早く、大きさは増える）。受け手はソフトウェアのデコーダを指定する（§15.8.2）。HEVC はさらに小さいが、復号できる受け手が少ない。
- **学習・画素まで正確に要るとき: raw**（既定）。可逆の PNG / zstd は 4〜5 分の 1 にしかならず、圧縮に 13〜22 ms（1280×720）かかるので、勧めない。
- **lockstep の RTF を落としたくないとき: raw**（圧縮で 0〜16% 下がった。JPEG は回によって 0〜10%、[ros2_measurements.ja.md](ros2_measurements.ja.md) §15.8.4 (3)）。
- 既定は raw のまま（学習の経路と画素の一致のテストを変えないため）。

#### 15.8.6 GPU を速くすれば速くなるか（未計測）

- カメラの 1 枚は、描画（GPU、WSL では Mesa D3D12）→ GPU から CPU への読み戻し（`glReadPixels`）→ 共有メモリ → 変換（raw は executor でコピー、圧縮は realtime では `images` スレッドの CPU、NVENC は RGB → YUV の変換が CPU で符号化が GPU）→ DDS。GPU を速くして縮むのは描画と NVENC の符号化の部分だけで、読み戻し・コピー・JPEG / x264 の圧縮・DDS は CPU と回線で決まる。別の GPU では測っていないので、どれだけ速くなるかは分からない。

## 16. cad_backhoe・cad_dozer・cad_truck の描画のモード

### 16.7.3 描画を刻みに分ける: render_mode `split`（realtime の既定）

cad_backhoe・cad_dozer・cad_truck の `SiteConfig.render_mode` には、`deferred` のほかに `split` がある。**ブリッジの `--render-mode auto`（既定）は、これらの建機では realtime なら `split`、lockstep（とベンチの直接）なら `deferred`**（`SITE_RENDER_MODES`、`make_backend` の `render_wait` で分ける）。`--render-mode deferred` / `split` でどちらかに固定できる（これらの建機だけ。ホイールローダーでは `BridgeConfig` と `make_backend` が拒否）。`deferred` と `split` を比べた計測は、この節の最後にまとめてある。

**刻みの割り振り**（`coaria.backends.split_render`、`camera_ticks.CameraTicks.split_step`。物理 100 Hz・カメラ 20 Hz の例）

| 刻み | deferred | split |
|---|---|---|
| k（カメラの刻み、取得） | vis + 描画 + 前の刻み k−5 の画像の読み出し | vis（姿勢・地形のメッシュ・粒の表示）、カメラの姿勢、描画の節点の同期 |
| k+1 | – | 描画（全カメラ） |
| k+4（次のカメラの刻みの前の刻み） | – | 読み出し（色、深度があれば深度も）。stamp は k |
| k+5 | 刻み k の画像を読み出す | 次の vis |

- 同期と凍結: Genesis 1.5.0 は、ソルバーの状態を描画の節点に写すのを `RasterizerContext.update` だけで行う（`Camera.render` が描く前に呼ぶ。強制されたとき、またはシミュレーションの刻みの数が進んだとき）。split は刻み k に `update(force_render=True)` を呼んで写し、刻み k+1 の描画の間は `update` を何もしないようにする（`split_render.frozen()`）。地形のタイル・荷のメッシュ（`marker_inplace`）、粒の表示（`EntityVisibility`）、カメラの節点（`Camera.set_pose`）は vis が節点に直接書く。だから刻み k+1 の物理（動力学的な機械の `scene.step()`、粒、粒子）は描画に写らない。
- 読み出しは、次のカメラの刻みの前の刻み（周期が 3 刻み以下なら描画の次の刻み）に行う。もう一度描く前には必ず読む（`step` も `flush_render` も、読み出し → 描画の順）。
- stamp・epoch・sequence・フレームの数は deferred と同じ（取得の刻みの時刻）。画像の渡しが 5 刻み後から 4 刻み後になる（20 Hz）。lockstep の要求の応答の中で見える画像の刻みも 1 つ早くなる。
- リセット: 同期だけして描いていない画像は、deferred の読み出していない画像と同じく捨てて `render_discarded` / `reset_dropped` に数える。`flush_render` は、描いたものを先に読み、それから同期だけしたものを描いて読む。カメラの周期が 1 刻み（`camera_hz` = 物理の周期）だと両方がある（最後の刻みに描いたものと、同期したもの）: `SiteJointBackend.flush_render` は 1 回目の読み出しの画像を、2 回目で `frames` が上書きされる前に渡す（`take`）。`SiteSimulator.flush_render` を直接呼んで `take` を渡さないときは、1 回目の画像を `render_discarded` に数える。シーンを作るときの最初の描画と `render_now`（リセットの画像）は、3 つをその場で行う（リセットの後とシーンを作るときは残りがない。途中で呼ぶと、残りを読んでから今の画像で上書きするので `render_discarded` に数える）。
- 周期 1・2 刻みでの flush とリセット（cad_backhoe・cad_dozer・cad_truck、本物の描画と読み出し）は `tests/test_site_split_render.py` で確かめる（`--camera-hz 100` の lockstep のリセットは Docker の `test_backhoe_split_camera_every_tick_lockstep_reset`）。`flush_render` は、描いたものを先に読んでから、同期だけしたものを描いて読む。[ros2_measurements.ja.md](ros2_measurements.ja.md) §16.7.3 の計測（周期 5 刻み、20 Hz）では `flush_render` で 2 回読むことはない。
- 制限: 画面の viewer なし（deferred と同じ）、ラスタライザーだけ（レイトレーサーは拒否）。1 回の `SiteSimulator.step(ticks)` を 1 つの「刻み」として数える（ブリッジ・`SiteJointBackend` は 1 刻みずつ呼ぶ）。
- タイマーの意味: split では、vis に節点の同期（deferred では描画に入っていた）が入る。`render_draw` はその分小さい。合計で比べること。

**計測のまとめ**（cad_backhoe、ego 640×360 20 Hz）

- 画像は deferred と全フレームがビット単位で同じです。
- realtime の overrun は、深度なしで刻みの 4.9〜8.3% から 0〜0.03% に減りました。深度ありでは 19〜21% から 0.3〜1.5% に減り、残りはほぼ読み出しの刻みです（§16.7.4 の分け方をする前の値）。
- lockstep の RTF は、split のほうが同じか少し低い値です（中央どうしで最大 −12%）。
- 条件・表・コマンドは [ros2_measurements.ja.md](ros2_measurements.ja.md) §16.7.3 にあります。

**判断**

- realtime では split が全条件で良い（overrun は深度なしで 0〜1、深度ありで 19〜21% → 0.03〜2.9%（§16.7.4）、publish まで 15 ms 短い）。画像は deferred と同じ（ビット単位）。
- lockstep では split が同じか少し遅い（中央どうしで −0〜−12%）。したがって「どの場合も良い」とは言えない。
- 既定: ブリッジの `auto` は、cad_backhoe・cad_dozer・cad_truck では **realtime なら split、lockstep なら deferred**（`SITE_RENDER_MODES` をモードで分ける）。画像・stamp は同じなので、学習の記録（lockstep）は変わらない。Genesis 1.5.0 の内部（`RasterizerContext.update`）への依存は realtime の既定の経路に入る（Genesis の版を上げるときは `tests/test_site_split_render.py` の凍結の試験で確かめる）。
- 未計測: cad_dozer・cad_truck、カメラ 2 台以上、640×360 以外の解像度、ネイティブの Linux、CycloneDDS、周期 2〜3 刻み（50・33.3 Hz）の realtime（読み出しは描画の次の刻み。周期 1・2 刻みはホストの試験で順番と flush・リセットだけ確かめた）。ブリッジの `camera_hz` は物理の周期を割り切る値だけ（30 Hz は拒否）。`SiteConfig` を直接使うときは周期を `physics_hz // camera_hz` 刻みに切り捨てる（30 Hz は 3 刻み = 33.3 Hz）。

### 16.7.4 深度の読み出しを 1 刻み前に分ける

§16.7.3 で残る深度ありの realtime の overrun（読み出しの刻み）を減らすため、split は深度カメラがあるとき読み出しを 2 つに分ける。読み出しの前の刻み（20 Hz で k + 3）に色と深度の blit と深度の読み出し（`deferred_readback.prefetch_depth`）を行い、k + 4 は色だけを読む。画像・stamp・枚数は変わらない（`tests/test_site_split_render.py`、deferred とビット単位で同じ。深度を読んだ直後の flush とリセットも確かめた）。深度なしと `deferred` は変わらない。

- realtime の overrun（深度あり、split）: 運動学的な型 0.03〜0.24%、動力学的な型 1.2〜2.9%。深度の欠けは 0。
- 読み出しの時間の多くは GPU からの転送（`glReadPixels`）です。GPU を待つ時間は 1 フレーム 0.2〜0.7 ms です。
- lockstep で split が少し遅い理由の一部は、GL のコンテキストの持ち替えが 1 フレームに 2 回（深度ありは 3 回、deferred は 1 回）あることです。lockstep の既定は deferred です。
- 条件・表・コマンドは [ros2_measurements.ja.md](ros2_measurements.ja.md) §16.7.4 にあります。

## 17. LiDAR と、cad_backhoe・cad_dozer・cad_truck のセンサー

点群の形、時刻の約束、frame の名前は連携先（実機側）と合意するまで暫定です。

### 17.1 動かし方

```bash
# ホイールローダー、lockstep、屋根の LiDAR（coaria_io_msgs が要るので ros2-mio）
scripts/ros2_machine_io.sh shell                       # この中で:
python3 -m coaria.adapters.ros2.bridge --backend genesis --model cad_wl --mode ros2_lockstep \
    --lidars roof --lidar-hz 10 --lidar-pattern generic16 --publish-tf-static
# cad_backhoe: カメラと LiDAR（render_mode auto は realtime なら split、lockstep なら deferred）
... --model cad_backhoe --joint-converter sample_skid_drive --cameras ego --lidars roof
```

- `--lidars`: `LIDAR_MOUNTS` の名前（`roof`。cad_wl だけ 2 台目の `rear` もあり、`--lidars roof,rear`）。対象は cad_wl・cad_backhoe・cad_backhoe20・cad_dozer・cad_truck と、`[lidars.<名前>]` を書いた機械パッケージ（手元の機械モデルは対象外）。
- `--lidar-hz`: 物理の周期を割り切り、10 以下（3D LiDAR のスキャン周期は最大 10 Hz。既定 10）。`--lidar-pattern`: `generic16`（16 ch、−15〜15°、水平 1024、0.5〜100 m、既定）か `generic32`（32 ch、−22.5〜22.5°）。
- `--frontend cpp` は LiDAR を拒否する（exit 2）。このブリッジに載るのは 1 台。複数台の LiDAR は、複数台用のブリッジを使う（[ros2.ja.md](ros2.ja.md) §20.3）。

### 17.2 トピック

| 名前 | 型 | QoS |
|---|---|---|
| `/<m>/sensors/lidar/<name>` | `sensor_msgs/PointCloud2`（x y z intensity の float32、16 バイト/点、height 1、並びなし、`frame_id = lidar_<name>`。`--lidar-fields xyzirt` で ring・time を足して 22 バイト/点） | realtime: best effort、keep last 1。lockstep: reliable、depth = 2 × 最大の step の点群の数 |
| `/<m>/sensors/lidar/<name>/frame_info` | `coaria_io_msgs/SensorFrameInfo`（epoch ごとの sequence） | 同上 |
| `/<m>/sensors/sync` | `coaria_io_msgs/SensorSync` | lockstep。累計に `lidar_<name>` が入る（カメラがなくても出す） |

- stamp は**スキャンを撃った刻みのシミュレーション時刻**（取得時刻）。点は LiDAR の座標系（REP-103）。intensity は入射角と距離だけのモデル（0〜1、材料のラベルは使わない）。
- 取付（`coaria.robots.lidar_mounts`、どれも公開のモデルの寸法から決めた仮の値で、実機の取付ではない）: 各機種の `roof` はキャブの屋根の 0.15 m 上で水平。cad_wl の `rear` は後フレームの後端、base link（後車軸の中心）から (-1.9, 0, 1.25)、水平。フードの後端（x -1.7、高さ 1.16）の後ろ、カウンターウェイトの上面（0.6）から 0.65 m の仮想の台の上（地面から 2.05 m）。公開のメッシュに縦のレイを当てて決めた。2 台の LiDAR の例として、例のリマップ表 `wl_example_names` では `roof` を `/wl/top_lidar/cloud`、`rear` を `/wl/back_lidar/cloud` に付け替える（opt-in、名前は一般的な例で暫定。docs/machine_io.md §7.3）。frame は `lidar_roof`・`lidar_rear` のまま。2 台はそれぞれの worker（lockstep は物理のスレッドで続けて）でスキャンし、同期の印には `lidar_roof`・`lidar_rear` が別々に入る。
- `--publish-tf-static`: ホイールローダーは `rear_body` → `lidar_roof`（cad_wl は約（1.05, 0, 3.57）。cad_wl の `rear` は `rear_body` → `lidar_rear`（-1.9, 0, 2.05））、cad_backhoe は `swing_link` → `lidar_roof`（0.35, 0.40, 1.94）、cad_dozer・cad_truck は `base_link` → `lidar_roof`。カメラと同じ 1 通のメッセージに入る。cad_backhoe の `swing_link` を `base_link` につなぐには `joint_states` と URDF が要る。
- `bridge_status` に LiDAR の数（published、skipped、drain/reset の dropped、stale）と `lidar_fields`。
- **`--lidar-fields xyzi|xyzirt`**（暫定。既定 `xyzi` は 16 バイト/点）: `xyzirt` は Velodyne 風に x y z intensity（float32、オフセット 0 / 4 / 8 / 12 はそのまま）の後ろに `ring`（UINT16、オフセット 16、パターンのチャンネル番号 0〜channels−1、仰角の低い順）と `time`（FLOAT32、オフセット 18、`header.stamp` = スキャンの始まりからの秒）を足し、詰めて `point_step` 22。`time` = 方位の番号 k（+x から反時計回り）/ n_azimuth × (1 / lidar_hz)。**スキャン全体は 1 つの姿勢で撃つ**ので、`time` は名目の値で、回転中の機械の動き（モーションスキュー）は点に入っていない（デスキューしても何も変わらない）。読み手は `sc.pointcloud2_points` / `sc.pointcloud2_ring_time`（どちらの形も検査する）。連携先（実機側）と合意するまで暫定（方位の向き・時刻の起点・詰め方を含む）。
- **`--lidar-objects off|scene|all`**（opt-in、Genesis だけ。既定 `off` は地形だけ）: `scene` は剛体の粒（体積の等しい球）と、ホイールローダーの `--scenario truck_loading` ではトラック（車台・キャブ・荷台と、荷台の積荷の高さ場）、`all` はそれに自分の機械のリンクを足す。機械とトラックは、描画と同じ表示用（visual）の三角形メッシュで当てる（下）。LiDAR の刻みに物理のスレッドで姿勢のスナップショットを取り、地形と物体の近いほうを返す。実機と同じく自分の機械が写って地面の一部を隠し、rmin（0.5 m）より近い物体はビームをふさぐ。姿勢は描くためだけで Observation には入らない。`bridge_status` に `lidar_objects` と `lidar_objects_ms_mean`。Mock は拒否する。
- **機械とトラックのメッシュ**（`--lidar-objects scene|all` のとき）: 自分の機械のリンクとトラックを、描画と同じ表示用（visual）の三角形メッシュで当てる（collision のないシリンダー・ロッドも写る、バケットの中が空く、車輪が丸い）。光線の計算は numba（`[sim]` に `numba==0.68.1` として書いてある。`coaria:ros2-genesis` などのイメージは `[sim]` を入れる）。numba が import できないときは NumPy で計算し、警告を 1 回出す。NumPy では 1 スキャン 85〜485 ms かかり、10 Hz に収まらない（[lidar_viz.ja.md](lidar_viz.ja.md) §5.3）。`COARIA_LIDAR_MESH_KERNEL=numpy` で NumPy を強制できる。`bridge_status` に `lidar_mesh_kernel`（`--lidar-objects` が `off` 以外のとき）。

### 17.3 いつ・どこで撃つか

- `tick % (physics_hz / lidar_hz) == 0` の刻みで撃つ。レイの行進は numba のカーネルで計算する。numba がないときに使う NumPy の実装と、距離は同じになる（`terrain/raycast.py`）。
- lockstep: スキャンは**物理のスレッドでその刻みのうちに**行う（`LidarWorker(inline=True)`、別スレッドなし）。1 枚も落とさない。点群はその刻みの `step` で渡るので、step の最後の刻みのスキャンもその step の同期の印に入る。リセット・停止の tail に LiDAR の点群は残らない（`lidar_tail_published` は 0）。
- realtime: 別スレッド。物理のスレッドは高さのコピーと姿勢を渡すだけ（1 回 0.07〜0.15 ms）。ワーカーが忙しければその刻みを飛ばして数える（`lidar_skipped`）。物理は待たない。
- リセット・停止: 実行中のスキャン（realtime）を待って、その epoch のまま出してから同期の印を出す。リセットの直後の t = 0 のスキャンは撃たない。
- `bridge_status` / `lidar_stats` の `lidar_capture_ms_mean`（物理のスレッドの LiDAR の刻み 1 回。lockstep はスキャンを含む）と `lidar_scan_ms_mean`（スキャン 1 回の wall 時間）。
- モデル: 地形の面は、セル中心の高さの双線形補間（表示のメッシュと同じ面）。グリッドの側面は中身の詰まった壁として当たる。当たらずにグリッドを出たレイは、外の平らな地面（`ground_level`）で返る（幻の壁はできない）。`rmin` より近くで遮られたビームは点を返さない。intensity = clip(cos(入射角), 0, 1) × min(1, (10 m / r)²)。距離の雑音は既定で 0（決定的）。`noise_std` と `rng` を渡すと正規雑音を足す。取り付けの `rpy_deg` は R = Rz·Ry·Rx（URDF・カメラと同じ）。

**見えないもの**（既知の制約）: 既定（`--lidar-objects off`）では機械自身とほかの機械、トラックの荷台と積荷、剛体の粒、オーバーハング。地形のグリッドの外は平らな地面（`ground_level`）だけ。`scene` / `all` ではトラック・積荷・粒・自分の機械が写る。機械とトラックは描画と同じ三角形、粒は球、積荷は高さ場。オーバーハングと粒子は見えない。ほかの機械が見えるのは、複数台用のブリッジだけ（ros2.ja.md §20.3）。Genesis の `Raycaster` は T0 の地形に当たらないので使っていない。

### 17.4 cad_backhoe・cad_dozer・cad_truck のカメラとリセット

- カメラ: `--cameras ego` など（`SiteSimulator` のプリセット）。これらの建機には別プロセスの描画ワーカーがないので、描画は物理のスレッド。ブリッジの `auto`（既定）はこれらの建機では realtime なら `split`（vis・描画・読み出しを別の刻みに分ける、§16.7.3）、lockstep なら `deferred`（読み出しを次のカメラの刻みに回す）。画像・stamp は同じ。`--render-mode deferred` / `split` で固定できる。`sync` は lockstep だけ。`/tf_static` は ego だけ（`swing_link` または `base_link` → `camera_ego_optical`）。
- `joint_states` は ros2.ja.md §17 にある。
- リセット: `/<m>/reset` が届く。epoch + 1、`/clock` 0、前の epoch の画像・点群は出ない。リセットは t = 0 の画像を 1 枚描く。
- 運動学的な型の機械に LiDAR だけを載せても Genesis のシーンは作らない（接続 0.0 s。カメラがあると 6.9 s）。

### 17.6 計測（各 3 回、目安）

- LiDAR（generic16）ありの cad_backhoe は、realtime で RTF 1.000、overrun 0〜1。
- lockstep の RTF は、LiDAR なしより運動学的な型で 20〜21%、動力学的な型で 8〜9% 下がりました。
- `--lidar-objects all` は、ブリッジを通しては測っていません。直接経路の値は [lidar_viz.ja.md](lidar_viz.ja.md) §5.3 にあります。
- 条件・表・コマンドは [ros2_measurements.ja.md](ros2_measurements.ja.md) §17.6 にあります。

## 18. 深度画像

カメラごとに任意で、既定ではなにも変わらない（トピックも、描画の呼び方も）。

### 18.1 動かし方

```bash
python3 -m coaria.adapters.ros2.bridge --backend genesis --mode ros2_lockstep \
    --cameras ego --depth-cameras ego --camera-res 640x360
```

| オプション | 既定 | 意味 |
|---|---|---|
| `--depth-cameras` | なし | カンマ区切り。`--cameras` の部分集合（そうでなければ終了コード 2）。Mock は合成（1 m + tick × 0.01 m、上の 4 分の 1 の行は +inf） |

- ホイールローダー（`--render-mode auto` = 描画のワーカー、`sync`）と cad_backhoe・cad_dozer・cad_truck（`auto` = realtime は split、lockstep は deferred の読み戻し、`sync`）の両方。
- ラスタライザーで supersample 1 のときだけ（`fast`、`balanced`）。レイトレーサーと supersample の上書きは拒否する（fail closed）。

### 18.2 トピックと値

| 名前 | 型 | QoS |
|---|---|---|
| `/<m>/sensors/camera/<cam>/depth` | `sensor_msgs/Image`（32FC1、step = 4 × 幅、little endian） | 同じカメラの `image_raw` と同じ |

- header は同じカメラの `image_raw` と同じ（stamp = **取得時刻**、frame_id = `camera_<cam>_optical`）。`camera_info`・`frame_info`（epoch、sequence）は 1 枚に 1 回で、深度と色で共通。`sensors/sync` の数も色の枚数のまま（深度の枚数は同じ）。
- 値: m、**光軸方向の距離（z、REP-118）**。光線の長さではない（光線の長さ = z × |K⁻¹[u+0.5, v+0.5, 1]|）。何も描かれていない画素（遠方の面 600 m まで何もない）は **+inf**。NaN は使わない。近い面は 0.1 m。景色（`scenery`）があるときは遠くの景色の面に当たるので、+inf がほとんど出ないこともある。
- 高さ場の LiDAR と違い、描いたものはすべて写る（機械自身・バケット・トラック・岩・景色）。
- カメラモデル（雑音・ぼけ・周辺減光・JPEG）は通さない。深度センサーの雑音・欠けも模していない（下流で足す）。

### 18.3 受け渡し

- 色と同じ描画の、同じ読み戻しで読む（Genesis 1.5.0 では描き足しはなく、深度バッファの blit と `glReadPixels` と線形化が増える）。deferred では深度も次のカメラの刻みで読む。
- Backend の `drain_frames()` に、色の `SensorFrame` の直後に同じ名前・stamp・frame_id の深度（encoding `32FC1`）を入れる。`observe().sensors` には入れない。ブリッジの `CameraOut` が色の項目に付け、色の直後に `depth` を publish する。数: `bridge_status` の `depth_published`、`depth_missing`（色に深度が付かない）、`depth_orphaned`（色が落ちて深度だけ来た）、`depth_convert_ms_mean`、`depth_publish_ms_mean`。lockstep で `depth_missing` か `depth_orphaned` が出たら ERROR。
- コピー（ゼロコピーではない）: Genesis の深度 → 新しい float32 の配列（`depth_from_render`、必ずコピー）→（ホイールローダーの描画のワーカー: 共有メモリ → `poll()` の新しい配列）→ `Image.data`（1 回）→ rclpy のシリアライズ。

### 18.5 計測（各 3 回、同じセッション、目安）

- cad_backhoe 運動学的な型（`deferred`）の lockstep の RTF は、深度で平均 24% 下がりました。
- **realtime で深度を使うときは `--render-mode deferred` を避けてください**。overrun が刻みの 18.8〜19.5% になります。既定の `split` では 0.03〜2.9% です（§16.7.4）。lockstep では深度は欠けません。
- 条件・表・コマンドは [ros2_measurements.ja.md](ros2_measurements.ja.md) §18.5 にあります。

### 18.6 未確認

- 深度の読み戻しの内訳（GPU の待ち、D3D12 の変換、numba の線形化、コピー）。ネイティブの Linux。100 Hz の指令。2 台のカメラ。CycloneDDS。
- 深度センサーの模型（雑音・欠け・最小距離）、supersample・レイトレーサー、`observe().sensors`・`genesis_fleet`・C++ の前段での深度、`compressedDepth`。
