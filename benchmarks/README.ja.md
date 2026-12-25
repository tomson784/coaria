# ベンチマーク

[English](README.md) | 日本語

計測の方針と、結果の置き場所です。値は 1 台の環境で計測したものです（条件は docs/rtf_matrix.ja.md §2.1 を参照）。ほかのハードウェアでは計測していません。

## 目次

<!-- toc:start -->
- [あるもの](#あるもの)
- [測っていないもの](#測っていないもの)
- [決まり](#決まり)
<!-- toc:end -->

## あるもの

- `coaria benchmark --config configs/mock.toml`: おもちゃの Mock のループだけです。Genesis、描画、ROS 2 は計測しません。
- シミュレーションのベンチマーク: `scripts/bench_*.sh` / `scripts/bench_*.py`（リアルタイム係数、ステップ時間の分位点、超過の割合、段階ごとの内訳、描画の方法、非同期の描画、剛体粒プール、プロセスを並べた実行、レイトレーサ）。コマンドラインは各スクリプトの先頭にあります。
- 結果: docs/rtf_matrix.ja.md（今の値）、docs/realtime_performance.ja.md（測り方と基準）、docs/bench/*.csv（生の表）。実行のたびに `outputs/` の下に `report.json` も書きます。

- numba のカーネルの CPU のマイクロベンチマークは、ここ `benchmarks/` にあります。Genesis は使わず（車輪の支持のベンチの `--scene` は除く）、GPU も使いません。どれも同じ入力で NumPy の経路と numba のカーネルの時間を測ります。カーネルは環境変数で選びます（`=numpy` で NumPy を使わせます）。表に書いたものは、スクリプト自身が設定します。リポジトリの直下から、1 つずつ実行してください。

  | スクリプト | 測るもの | カーネルの切り替え | コマンド |
  |---|---|---|---|
  | `bench_numba_terrain_heightfield.py` | 台本どおりの CAD の道具の動き（cad_wl / cad_backhoe / cad_dozer）での `interact`、`bucket_capacity`、`relax_local`、`relax`、`fill_polygon` | `COARIA_TERRAIN_KERNEL`（2 回実行） | `PYTHONPATH=src python benchmarks/bench_numba_terrain_heightfield.py [--reps 3]` |
  | `bench_camera_postprocess.py` | `CameraModel.process`（photo 1280x720 -> 640x360 で深度あり、balanced 640x360） | `COARIA_CAMERA_KERNEL`（スクリプトが両方を実行。スレッド数は `COARIA_CAMERA_THREADS`） | `PYTHONPATH=src python benchmarks/bench_camera_postprocess.py [--n 50] [--kernel both]` |
  | `bench_numba_payload_heap.py` | `backends/parts/scene_draw.py` の `payload_heap`（cad_wl）から取った入力での `payload_heap.heap_surface` | `COARIA_PAYLOAD_HEAP_KERNEL`（2 回実行） | `PYTHONPATH=src python benchmarks/bench_numba_payload_heap.py [--reps 200]` |
  | `bench_numba_wheel_support.py` | `backends/parts/wheel_support.py` の `wheel_support_poses`（車輪 4 つ、float32 の姿勢）。`--scene`: 動力学的な cad_wl の掘削の中（Genesis CPU） | `COARIA_WHEEL_SUPPORT_KERNEL`（スクリプトが両方を実行） | `PYTHONPATH=src python benchmarks/bench_numba_wheel_support.py [--n 20000] [--scene]` |
  | `bench_kinematics_fk.py` | `URDFKinematics.link_transform` / `link_twist`、`site_physical.holding_torques`（cad_backhoe、cad_dozer） | `COARIA_KINEMATICS_KERNEL`（2 回実行） | `PYTHONPATH=src python benchmarks/bench_kinematics_fk.py [--n 2000]` |

  プロセスで最初に numba を呼ぶと、カーネルをコンパイルするか、numba のキャッシュ（`__pycache__`、git の管理外）から読み込みます。スクリプトは時間を測る前にウォームアップします。値は docs/rtf_matrix.ja.md §4.8 にあります。関数ごとのマイクロベンチマークで、場面全体の RTF ではありません。

## 測っていないもの

DEVELOPMENT_ROADMAP.ja.md のベンチマーク（B01–B13）のうち、B10（Zenoh）、B11（RViz）、B12（MCAP）は測っていません。ROS 2 のブリッジのベンチマーク（`scripts/bench_ros2_bridge.py`、`scripts/bench_ros2_genesis_rtf.py`、`scripts/bench_ros2_camera_transport.py`）と、それで測ったもの（Mock での B05、B06、B08、B09、B07 の実験的な C++ / SHM の前段、Genesis を載せたブリッジ）は docs/ros2.ja.md と docs/rtf_matrix.ja.md §9 にあります。LiDAR のスキャンの時間（`scripts/bench_lidar_scan_time.py`、`scripts/bench_lidar_mesh.py`）は docs/lidar_viz.ja.md にあります。

## 決まり

- ハードウェア、バージョン、プロファイル、シード、ウォームアップ、繰り返しの回数、RTF、遅延の分位点、欠損、CPU / GPU / VRAM を記録します。
- 同じ負荷（同じ場面、指令、解像度、周期、GPU の条件）どうしを、実時間に合わせる待ちなしで比べます。壁時計での超過は別に測ります。
- 並列の実行を調べるベンチマークでなければ、重いジョブは 1 つずつ実行します。
- 計測していない値を書きません。
- 動く層: ホイールローダーの実行（`run_dig.py`、`run_truck_loading.py`）は、既定ですべての材料に剛体粒プールを使います。T0 だけを測るには `--grains 0` を渡してください（粒プール以外のベンチのスクリプトはそうしています）。どの結果にも `report.json` の `grain_pool_size` / `dynamic_layer` を一緒に記録してください。
