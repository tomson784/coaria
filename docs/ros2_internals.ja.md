# ROS 2 ブリッジの内部の仕組みとテスト

[English](ros2_internals.md) | 日本語

ROS 2 ブリッジ（SIM）を**直す人、調べる人**のための説明です。イメージの作り方、スレッドと待ち方、C++ の前段、テストの内容があります。
使い方は [ros2.ja.md](ros2.ja.md)、カメラ・深度・LiDAR は [ros2_sensors.ja.md](ros2_sensors.ja.md)、計測の記録は [ros2_measurements.ja.md](ros2_measurements.ja.md) にあります。

- **節の番号は、この 4 つの文書で共通**です。ここにない番号は、ほかの文書にあります。

## 目次

<!-- toc:start -->
- [10. テスト](#10-テスト)
- [12. Genesis を載せたブリッジ](#12-genesis-を載せたブリッジ)
  - [12.2 イメージ `coaria:ros2-genesis`](#122-イメージ-coariaros2-genesis)
  - [12.4 テスト（`tests/test_ros2_genesis.py`）](#124-テストteststest_ros2_genesispy)
  - [12.8 lockstep の executor](#128-lockstep-の-executor)
  - [12.9 lockstep のクライアントの待ち方](#129-lockstep-のクライアントの待ち方)
  - [12.10 lockstep の先回り: 次の刻みの地形の分を往復の間に回す](#1210-lockstep-の先回り-次の刻みの地形の分を往復の間に回す)
- [13. C++ の ROS の前段（実験的）](#13-c-の-ros-の前段実験的)
  - [13.1 動かし方](#131-動かし方)
  - [13.2 テスト（`tests/test_ros2_cpp_frontend.py`）](#132-テストteststest_ros2_cpp_frontendpy)
  - [13.3 RTF と Bridge による低下](#133-rtf-と-bridge-による低下)
  - [13.4 イメージ](#134-イメージ)
  - [13.5 判断と残り](#135-判断と残り)
  - [13.6 壊れ方への備え](#136-壊れ方への備え)
  - [13.7 cad_backhoe・cad_dozer・cad_truck（関節の指令のスキーマ）](#137-cad_backhoecad_dozercad_truck関節の指令のスキーマ)
  - [13.8 プロセス・共有メモリ・寿命](#138-プロセス共有メモリ寿命)
- [15. カメラのテスト](#15-カメラのテスト)
  - [15.5 テスト](#155-テスト)
  - [15.8.7 テスト](#1587-テスト)
- [16. 時間の内訳（`--tick-profile`）](#16-時間の内訳--tick-profile)
  - [16.7.2 overrun の内訳とブリッジの一定の費用](#1672-overrun-の内訳とブリッジの一定の費用)
- [17. LiDAR のテスト](#17-lidar-のテスト)
  - [17.5 テスト](#175-テスト)
- [18. 深度画像のテスト](#18-深度画像のテスト)
  - [18.4 テスト](#184-テスト)
- [19. 標準のメッセージのサンプルのテスト](#19-標準のメッセージのサンプルのテスト)
  - [19.4 テストと確かめたこと](#194-テストと確かめたこと)
<!-- toc:end -->

## 10. テスト

| ファイル | 場所 | 内容 |
|---|---|---|
| `tests/test_ros2_config.py` | ホストとコンテナ | domain の確認、設定、最新優先の枠、FIFO、Backend の選択 |
| `tests/test_ros2_bridge.py` | コンテナ（ホストでは飛ばす） | メッセージの変換、ROS 経由の往復、期限切れと fallback、拒否、lockstep で指令を落とさないこと、FIFO 満杯の拒否、非 SIM domain の拒否 |
| `tests/test_ros2_tracking.py` | コンテナ（ホストでは飛ばす） | M4: lockstep の掘削サイクルが直接経路と同じ指令になること、realtime の planner → tracker で掘削サイクルが終わること、目標が途切れたときの保持、目標の sequence の拒否、非 SIM domain の拒否 |
| `tests/test_ros2_genesis.py` | `coaria:ros2-genesis`（ほかでは飛ばす） | Genesis の cad_wl を載せたブリッジ（ros2.ja.md §12） |
| `tests/test_ros2_cpp_frontend.py` | コンテナ（ホストでは飛ばす） | 実験的な C++ の前段と共有メモリ（§13） |
| `tests/test_ros2_scene_config.py` | ホストとコンテナ | 場面のブリッジのコマンドラインと設定（ros2.ja.md §20） |
| `tests/test_ros2_scene_bridge.py` | コンテナ（ホストでは飛ばす） | 場面のブリッジ（ros2.ja.md §20）: 機械ごとのトピック、場面を直接進めたときと同じ結果になること、何台かの指令を待つこと、拒否、リセット、故障 |
| `tests/test_ros2_scene_sensors.py` | `coaria_io_msgs` のあるコンテナ（ほかでは飛ばす） | 場面のブリッジのセンサー（ros2.ja.md §20.3）: 画像・点群・センサーの値を、場面を直接進めたときと比べる。realtime、リセット |
| `tests/test_ros2_scene_options.py` | `coaria_io_msgs` のあるコンテナ（ほかでは飛ばす） | 場面のブリッジのオプション（ros2.ja.md §20.3、ros2.ja.md §20.4）: 深度画像、圧縮した画像、センサーセットの状態、トピックの付け替え、変換器 |
| `tests/test_ros2_convert.py` | ホストとコンテナ | ROS なしの指令の変換（`sequence` の範囲）、共有メモリの枠の NUL の印（§13） |
| `tests/test_target_tracking.py` | ホストとコンテナ | 追従制御（Mock）: 車速・前後進の切り替え・停止、屈曲角、ブーム / バケットの角速度、期限切れの保持、掘削と raise_lower のサイクル、Core に依存を足さないこと。Genesis の cad_wl の試験は Genesis があるときだけ（コンテナでは飛ばす） |

- `scripts/ros2_docker.sh test` は、テストのファイルを渡さないとき（引数なし、または `-rs` などのオプションだけ）、`test_ros2_config.py` と `test_ros2_bridge.py` を足して実行します。M4 のテストは、ファイルを指定してください。

```bash
scripts/ros2_docker.sh test tests/test_ros2_config.py tests/test_ros2_bridge.py \
    tests/test_ros2_tracking.py tests/test_target_tracking.py
```

## 12. Genesis を載せたブリッジ

### 12.2 イメージ `coaria:ros2-genesis`

- `docker/Dockerfile.ros2-genesis`。ベースは ros2.ja.md §2 と同じ `ros:jazzy-ros-base`（同じ固定）。
- apt で足したもの: `python3-venv`、`python3-dev`、`python3-pytest`（7.4.4）、`ros-jazzy-rmw-cyclonedds-cpp`（2.2.4。CycloneDDS 本体は `ros-jazzy-cyclonedds` 0.10.5）、Mesa の OpenGL のライブラリ（`docker/Dockerfile` と同じもの）。
  - 名前を書いたパッケージは、版を固定しています。ROS のパッケージは、日付ごとの保管庫 `snapshots.ros.org/jazzy/2026-11-16` から取ります（ビルドの引数 `ROS_SNAPSHOT`）。通常の ROS のリポジトリには、最新の版しか残らないためです。保管庫の公開鍵は `docker/ros-snapshot-key.asc` です（期限は 2027-06-01）。期限が切れると、`apt-get update` が署名のエラーで失敗する見込みです。そのときは、期限が延びた鍵を `keyserver.ubuntu.com` から取り（[SnapshotRepository](https://wiki.ros.org/SnapshotRepository)）、指紋が Dockerfile に書いたものと同じことを確かめて、置き換えます。
  - Ubuntu のパッケージは、通常の Ubuntu のリポジトリから取ります。固定した版がそこから消えると、黙って変わらずにビルドが失敗します。Ubuntu の依存は固定していません。入ったパッケージの一覧は、イメージの `/opt/dpkg-list.txt` にあります。
- `/opt/venv`（`--system-site-packages`）: torch `2.11.0+cpu`、NumPy 2.5.5、genesis-world 1.5.0 など `pyproject.toml` の `[sim]`。推移的な依存も `docker/ros2-genesis-constraints.txt` で固定しています（pip のハッシュの確認はしていません）。
  - gs-madrona（Genesis の依存）が、pip の `nvidia-cuda-nvrtc-cu12` と `nvidia-nvjitlink-cu12`（12.8.93）を要求します。NVIDIA のライブラリはイメージに入れないので、入れた直後に消します。`libnv*`、`libcuda*` が残るとビルドが失敗します。
  - 消した後でも `gs.init(backend=gs.cpu)` と下のテストが通ることを確かめました。GPU はコンテナに渡しません。
- ビルドの最後に、ローカル専用の機械モデルのパス（`assets/local*`、`assets/` の下の `*.xacro`、`local_models.toml`）がイメージにないことを `find` で確かめます。
- `coaria_msgs` と ROS のメッセージは、apt と同じくシステムの NumPy 1.26 のヘッダーでビルドされたものを、NumPy 2.5.5 の venv から使います。生成された C のコードは NumPy の C-API の表を使わないためです。イメージのビルドの最後に、import と、メッセージを作ることを確かめます。
- ビルドのコンテキストは、`docker/Dockerfile.ros2-genesis.dockerignore` で `pyproject.toml`、制約のファイル、公開鍵 `docker/ros-snapshot-key.asc`、`ros2/coaria_msgs`、`ros2/coaria_bridge_cpp` だけにしています。
- compose（`docker/compose.ros2-genesis.yaml`）: `network_mode: none`、`ROS_DOMAIN_ID=42`、GPU なし。
  - `assets/` は空の tmpfs で隠し、公開の `assets/models` だけを読み取り専用でマウントします（`ros2-mio` と同じ）。
  - `outputs/` も空の tmpfs で隠します。ホストの `outputs/` には、手元の機械モデルから作った URDF や報告がありうるためです。Genesis が書く `outputs/urdf/` の URDF などは、コンテナの中だけに残り、終わると消えます。ベンチの CSV は `docs/bench/` に書きます。
  - `docker/compose.ros2.yaml`（Mock）も同じです。
  - `tests/test_ros2_config.py` の `test_container_hides_private_files` が、コンテナの中で `assets/` に `models` のほかが見えず、`assets/`・`outputs/` に手元の機械モデルの名前のファイルがないことを確かめます（ホストと `--private-models` のコンテナではスキップ。後者は `test_container_private_models_mount_is_read_only` が読み取り専用のマウントを確かめます）。
- イメージの中の版: Python 3.12.3、rclpy 7.1.13、NumPy 2.5.5（venv）/ 1.26.4（apt）、torch 2.11.0+cpu、genesis 1.5.0。中の版の一覧は `/opt/venv/pip-freeze.txt`（制約のファイルから NVIDIA の 2 つを除いたものと一致）と `/opt/dpkg-list.txt`。

### 12.4 テスト（`tests/test_ros2_genesis.py`）

- Genesis のシーンは、モジュールで1回だけ作ります（cad_wl、平地）。ブリッジごとに接続し直します（epoch が変わり、地形を作り直す）。テストでは、接続の前に `cfg.pile_center` を変えて、平地と山を切り替えます。
- 内容:
  - lockstep: 往復と `bridge_status`（ready）、ブームのレバーでブームが上がり、離すと保持する、加速して 3 m/s を超え、ブレーキで止まる、期限切れで EXPIRED と fallback、拒否（sequence、epoch）を数える、要求の指令が拒否されたら進めない。
  - lockstep の raise_lower（tracker が `step` を呼ぶ）: 全 phase を通り、ブームが上がる。拒否 0。
  - lockstep の掘削（山）: ROS 経由の指令が、同じ Backend を直接回したときと**ビット単位で同じ**。phase の時刻も同じ（approach → crowd → curl → reverse → dump_raise → dump → done）。
  - realtime: 50 Hz の指令を 4 秒。feedback が届き、車が進み、ブームが上がる。物理のスレッドは生きている。`bridge_status` が OK か WARN。指令を送った区間の RTF（feedback の stamp の差 / 壁時計）が 0.9 より大きい。
  - opt-in なしで手元の機械モデルを指定した `--model` と、`--tick-ns 5000000` は終了コード 2。
- 失敗の扱いは、Mock で `tests/test_ros2_bridge.py` に入れました。
  - 物理のスレッドの例外で ERROR になり、黙って止まらない。lockstep の `step` が失敗を返す。feedback のない Backend の拒否。
  - ほかに: 指令の適用で想定外の例外（`TypeError`）が出ても `step` に答え、`stop()` の前に ERROR が出て、executor は回り続ける（要求の指令と topic の指令の 2 通り）。feedback が NaN なら失敗。`main` が失敗で終了コード 1。起動の途中の失敗で Backend を切断する。状態の最後が stopped（STALE）になる。

### 12.8 lockstep の executor

- executor は single-threaded の 1 種類だけです（realtime も同じ）。`wait` は `await` で待ち、feedback・`/clock`・`joint_states` の topic を応答の後に publish します（ros2.ja.md §6）。
- multi-threaded の executor を使わない理由: rclpy 7.1.13 では、実行中のコルーチンへ別のスレッドから予約した再開が捨てられることがあり、`step` が答えないまま止まりえます。publish が次の `step` と重なりうるので、「次の step の前に topic を出す」も保てません。

### 12.9 lockstep のクライアントの待ち方

- tracker の lockstep のクライアントは、`step` の応答を `spin_until_future_complete` で待ちます（executor のスレッドを持たない）。ベンチ（`scripts/bench_ros2_genesis_rtf.py`）の `--client-wait` の既定も `spin` です（`event` も選べる。CSV の `client` の列）。
- 未確認: tracker を通した lockstep の RTF（tracker 自身の計算が入る。RTF はベンチのクライアントで測っている）。

### 12.10 lockstep の先回り: 次の刻みの地形の分を往復の間に回す

- 仕組み:
  - `GenesisWheelLoaderBackend.prepare_next_tick()`: 次の刻みの地形の処理（バケットの位置、掘削と盛り、バケットへの外力）を先に済ませる。次の `step` は、指令を当ててから、その刻みの地形の処理を飛ばす。車輪の支えの箱と岩は、`step` の中で指令の後に動く。
  - lockstep のブリッジと C++ 前段の物理ホストは、`step` に答えた後に、これを呼ぶ。応答の送信と、クライアントが次の要求を作って送る間に、物理の側が地形の分を進める。
  - 既定で有効。`--no-lockstep-prepare`（`BridgeConfig.lockstep_prepare=False`）で止める。realtime では使わない。
  - どちらのホストも、コマンドラインから起動したとき（`freeze_gc=True`）だけ、Backend の接続の後に 1 回 GC を回してから `gc.freeze()` する（凍らせないと、3000 回の `step` の中で約 100 ms の世代 2 の GC が 1 回ある。direct にはない）。プロセス全体に効くので、ライブラリとしての利用では凍らせず、凍らせたブリッジは `stop()` で `gc.unfreeze()` する（ほかが先に凍らせていたときはそのまま）。
- 結果は同じか:
  - 指令と地形の処理は、別の状態を触る（指令: 駆動のモデル、アクチュエータの目標と力。関節の状態から読む。地形: 地形、バケットへの外力。バケットのリンクの位置から読む）。
  - 山を掘るサイクル（tracker と掘削の上位の制御、20 ms ごと）で、指令・feedback・地形の ground truth が、ビット単位で同じだった（`tests/test_genesis_machine.py::test_prepare_next_tick_gives_the_same_dig`）。ROS 経由（rclpy、C++ 前段）でも、直接経路と指令がビット単位で同じ（`tests/test_ros2_genesis.py`、`tests/test_ros2_cpp_frontend.py`、どちらも `prepares > 0` を確かめる）。
  - 車輪の支えの箱を指令の前に動かすと、同じ掘削で 210 回目の指令（4.2 s）から値が変わった。そのため、支えの箱は先に回さない。原因は調べていない（Genesis の `set_base_links_pos` の中の処理と考えている）。
  - 粒子のパッチ（granular）を使うときは確かめていないので、何もしない（`False` を返す）。
  - `prepare_next_tick` の後、次の `step` の前には、`ground_truth()` と地形がすでに次の刻みの地形の処理を含む。`observe()`（関節の状態）は変わらない。`reset()` で捨てる。
- CPU: `--spin-us 5000` では前段が step の間ずっと回る（設計の上で）ので、`--spin-us 0` を勧める。cad_wl では `--spin-us 0` に対する改善は 100 Hz で 2.0 ポイント、50 Hz で 0.4 ポイントだった（[ros2_measurements.ja.md](ros2_measurements.ja.md) §12.10.1）。CPU の使用量は cad_wl では測っていない。
- なぜ rclpy では効かないか:
  - C++ 前段では、ROS の仕事は別のプロセスにある。物理ホストが地形の分を回している間に、前段とクライアントの往復が終わり、次の要求はもう届いている。ホストは待たない。
  - rclpy のブリッジでは、ROS の仕事（要求の取り出し、応答の送信、topic の publish、executor の Python）も同じスレッドにある。地形の分を往復に重ねると、今度はブリッジのスレッドが詰まる。
- `realtime` では prepare は使わない（テストで確かめた）。`--spin-us` の realtime への影響は測っていない（realtime では使わない設定）。

#### 12.10.1 計測（cad_wl、高さ場だけ）

- lockstep の低下（指令 100 Hz / 50 Hz）: 既定の rclpy 22.0% / 12.2%、C++ 前段（`--spin-us 0`）**8.6% / 4.5%**。100 Hz の 1 回は 10.0% で、余裕は小さいです。
- 条件・表・コマンドは [ros2_measurements.ja.md](ros2_measurements.ja.md) §12.10.1 にあります。

## 13. C++ の ROS の前段（実験的）

- ROS の側を C++（rclcpp）の別のプロセスにし、物理の Python のプロセスと POSIX の共有メモリでつなぐ。物理のプロセスは rclpy を import しない。
- **既定は変えない**。`--frontend cpp` で選ぶ。プロセス、共有メモリとその寿命は §13.8。

### 13.1 動かし方

```bash
scripts/ros2_docker.sh build-genesis      # coaria_bridge_cpp もイメージの中でビルドする
scripts/ros2_docker.sh shell-genesis
python3 -m coaria.adapters.ros2.bridge --frontend cpp --mode ros2_lockstep \
    --backend genesis --model cad_wl --spin-us 5000
```

- トピック、`step` サービス、メッセージ、QoS は rclpy のブリッジと同じ。リセットのサービスはない。tracker もベンチもそのまま使える。
- `--spin-us N`（lockstep だけ）: 2 つのプロセスが、眠る前に共有メモリを最大 N µs 見続ける。速くなるが、設計の上では lockstep の間 1〜2 コアを回し続ける（使用量は測っていない）。既定は 0（すぐ眠る）。
- 前段は、ホストが起こしたときだけ動く。単独では動かない。
- 置き場所: `ros2/coaria_bridge_cpp`（ament_cmake、`coaria_bridge_cpp` と計測用の `coaria_lockstep_client`）、`src/coaria/adapters/ros2/{shm,shm_host,convert}.py`。
- 調べるための時刻の記録: 環境変数 `COARIA_CPP_TRACE=<ファイル>` で、前段が step ごとの時刻（CLOCK_MONOTONIC）を書く。

### 13.2 テスト（`tests/test_ros2_cpp_frontend.py`）

- 共有メモリの形（C++ と Python の大きさと位置）、指令の枠の往復。
- SIM でない domain の拒否（ホストと前段の両方。前段は終了コード 2）。前段だけが拒んだときの報告。
- 止めたあと `/dev/shm` に何も残らない。名前はつないだ直後に消える。ホストがいなくなると前段も止まる。
- realtime: 往復、期限切れの代わりの入力、拒否の数と理由、枠に入らない指令の拒否、最新優先の置き換えの数（届いた数 = 取った数 + 置き換えた数）。
- lockstep（すぐ眠る / `--spin-us` の両方）: 指令を落とさない、後から来る指令を待つ、時間切れ、待ちの負荷（200 回）、列が満杯の拒否、拒否の数、期限切れ、物理の失敗（ERROR の状態、以後の `step` を断る）。
- CLI: `--frontend cpp` が rclpy のモジュールから exec し、SIGTERM で終了コード 0 で止まる。
- 壊れ方: 文字列の中の NUL と 2^63 以上の sequence の拒否（feedback は読めるまま）、lockstep で 2^63 以上の sequence はその `step` だけ失敗、最新の指令の枠が書きかけのままでも物理は進む、feedback が書きかけのままでも前段は止まれる（realtime / lockstep）、ホストを SIGKILL すると前段も止まる、前段を SIGKILL するとホストは失敗にする（realtime / lockstep）、計測用の C++ のクライアントも SIM でない domain を拒む。
- ROS なしのテスト（`tests/test_ros2_convert.py`、ホストでも動く）: `sequence` の範囲、枠の NUL の印。
- Genesis のイメージだけ: tracker と掘削の上位の制御で、指令が直接経路と**ビット単位で同じ**、段階も同じ時刻。

### 13.3 RTF と Bridge による低下

- ホイールローダー（cad_wl、高さ場だけ、Fast DDS、Python のクライアント）: `--spin-us 0` で 100 Hz 8.6%、50 Hz 4.5%。`--spin-us 5000` で 6.6%、4.1%。既定の rclpy は 22.0%、12.2%（[ros2_measurements.ja.md](ros2_measurements.ja.md) §12.10.1）。
- C++ 前段が効きうるのは、物理ホストが次の刻みの地形の分（`prepare_next_tick`）を回している間に、別のプロセスの前段とクライアントが往復を済ませるためです（§12.10）。
- 運動学的な型の cad_backhoe・cad_dozer の値は §13.7 にあります。
- 未計測: CycloneDDS、C++ のクライアント（`--client-impl cpp`）のホイールローダー、realtime。

### 13.4 イメージ

- ビルドは、`ros2/coaria_bridge_cpp` を最後の層で colcon でビルドするだけ。ベースの ROS のパッケージ（rclcpp、`diagnostic_msgs`、`sensor_msgs`、`rosgraph_msgs`）だけを使う。NVIDIA のライブラリは入れない。手元の機械モデルはビルドの文脈に入らない（dockerignore）。

### 13.5 判断と残り

- **既定は rclpy（`--frontend python`）**。lockstep で速さが要るときは `--frontend cpp --spin-us 0` を推奨のオプションとして使う。既定を rclpy にしている理由: C++ 前段は機械の入出力のプロファイルに対応していない。realtime の遅れと取りこぼしを rclpy と比べていない。センサーのトピックや粒子のモードで試していない。100 Hz では余裕が小さい。
- 未確認: センサーを載せたとき、長時間の運転（300 s）、ネイティブの Linux、tracker を通した lockstep の RTF、realtime の Bridge による低下、x86-64 以外。

### 13.6 壊れ方への備え

- ホストの feedback の書き込み: 先にバイト列に詰めてから seqlock の番号を奇数にする（詰められない値で例外が出ても、番号が奇数のまま残らない）。
- `sequence` は 0〜2^63−1 だけ受ける（`convert.msg_to_command`。rclpy のブリッジも同じ）。
- seqlock を読む側を有限にした。ホスト（realtime の最新の指令）は 64 回でその刻みをあきらめる（`latest_busy`）。前段（feedback）は 50 ms であきらめる。物理は前段を待たない。どちらかが落ちても、もう一方は EOF に気づいて止まる。
- 前段は `PR_SET_PDEATHSIG` で、ホストが SIGKILL されても止まる（`--host-pid` で起動直後の親を確かめる）。
- 文字列の中の NUL: 前段が印をつけ、ホストが拒否する。
- 計測用の C++ のクライアントも、前段と同じ SIM の domain の確かめ（`sim_domain.hpp`）。
- tracker（lockstep）: 歩みのループが終わった後も、止めるまで executor を回す（feedback の購読が古くならない）。外から context が止められたときは静かに終わる。
- `bridge.main([...])` を関数で呼んだときは `exec` しない。
- Dockerfile: 手元の機械モデルと NVIDIA のライブラリがないことを、C++ の層の後（最後）に確かめる。`Dockerfile.ros2` も手元の機械モデルがないことを確かめる。

### 13.7 cad_backhoe・cad_dozer・cad_truck（関節の指令のスキーマ）

- `--frontend cpp` は `cad_backhoe`・`cad_backhoe20`・`cad_dozer`・`cad_truck`（`--motion kinematic|dynamic`）と、ホイールローダー以外の機械パッケージ（`--machine-file`）の `--joint-converter` を受ける。ホストは rclpy のブリッジと同じ `ConvertingBackend` を作る。ホイールローダーの `--joint-converter`（`identity`・`sample_wl_drive`）は、C++ 前段で rclpy と比べていないので拒否する（終了コード 2。`ShmHost` はバックエンドを作る前に拒否する）。
- 指令と feedback の長さはスキーマから取る（最大 16 チャンネル、名前は頭に書く）。これらの建機のスキーマは 6〜10 チャンネルで、枠の形は変えていない。
- `joint_states`: rclpy のブリッジと同じ規則。これらの建機は作業の関節（URDF の名前）の位置と速度。ホストがバックエンドの `joint_state_indices()`（`SiteJointBackend` が持つ。`joint_state(obs)` が読む feedback の値の位置）を共有メモリの頭に一度だけ書き、前段は毎回 feedback の値からそのまま詰める（Python を呼ばない）。`joint_state()` はあるが `joint_state_indices()` がないバックエンドは、始める前に拒否する。`joint_state` のない建機は出さない（rclpy と同じ）。
- 共有メモリの頭の版は 2。版 1 の頭の項目はそのままの位置にあり、その後ろに `joint_states` の表（数、名前、位置と速度の添え字）がある。feedback・指令・要求・返事の区画の位置と大きさは版 1 と同じ。ホストは、表が空でないとき（cad_backhoe・cad_dozer・cad_truck）は版 2、表が空のとき（ホイールローダー）は版 1 を書く（`shm.header_version`）。前段は、版 1 を表が 0 個のときだけ受ける。それ以外の版の違い（版 1 の前段に版 2 の頭、版 1 で表が空でない、未知の版）は、つながずに止まる（前段の終了コード 3、ホストは終了コード 1）。ホイールローダーは表が空（0 個）で、`Feedback.joints` から articulation・boom・bucket を出す。
- 拒否: カメラ・LiDAR・`--machine-io-profile`・`--tick-profile`、それに `--sensor-suite`は C++ 前段では終了コード 2。ホスト（`ShmHost`）もこれらを設定に持つときは拒否する。
- 計測用の C++ のクライアント: `--ns <名前空間> --site <w0>:<上限>,<w1>:<上限>` で `scripts/bench_site_signals.py` と同じ試験の信号を送る（名前は 4 つ）。1 回の step の wall 時間（`step_wall_ms_mean/p50/p99`、Python のクライアントと同じ定義）も出す。ベンチはこれらの建機で `--client-impl cpp` を受け付ける。C++ のクライアントには準備運転がないので、ベンチは `--client-impl cpp` と `--warmup-commands` 1 以上の組を拒否する（直接だけ準備運転をした `bridge_cost_ms_*` になり、現場の信号の位相もずれるため）。
- テスト（`tests/test_ros2_cpp_frontend.py`）: Genesis のない偽の cad_backhoe（関節のスキーマ、`sample_skid_drive` の変換器の後ろ）で、rclpy のブリッジと C++ 前段に同じ lockstep の要求（要求の中の指令、topic の指令と `wait_sequence`、古い sequence の拒否、期限切れ）を送り、応答の feedback（stamp・値・名前・状態・数）と `joint_states`（名前・位置・速度・stamp）が**すべて同じ**こと。realtime の `joint_states`、`--no-joint-states`、ホイールローダーの表が空のこと、拒否（添え字なし、カメラ、表が空でない版 1 と未知の版 3 の頭、前段の表の確かめ: 名前の終わりの NUL なし・範囲外の位置・負の速度の添え字・17 個）、ホイールローダーの頭が版 1 のこと、ホイールローダーの `--joint-converter` の拒否、CLI の `--sensor-suite` の拒否。Genesis のイメージでは、設定から作った Genesis の cad_backhoe（運動学的な型）で同じ比べ方（60 指令）。ROS なし（`tests/test_ros2_convert.py`）: 頭の形と表の詰め方、`joint_state_map` の規則。

**ブリッジの費用**（運動学的な型の cad_backhoe・cad_dozer、2 刻み / 指令）

- Python のクライアントでは、C++ 前段にしても費用はほとんど変わりません（1 回の step あたり約 0.5 ms）。
- C++ の前段とクライアントの組では 0.27〜0.34 ms。低下は cad_backhoe 22〜24%、cad_dozer 31〜33% で、10% 以下には届きません。
- 条件・表・コマンドは [ros2_measurements.ja.md](ros2_measurements.ja.md) §13.7 にあります。

### 13.8 プロセス・共有メモリ・寿命

- 物理のホスト（`shm_host.py`。Python で、rclpy を import しない）が Backend を持ち、ROS の前段（`coaria_bridge_cpp`、rclcpp）を子プロセスとして起こす。`--frontend cpp` はブリッジのモジュールからホストへ exec する。
- 共有メモリは 1 つで、名前は `/dev/shm/coaria_bridge_<pid>_<乱数>`（権限 0600、`O_EXCL`）。中身は、頭（版・大きさ・位置・スキーマの名前）、feedback（ホストが書く。seqlock）、最新の指令（realtime。前段が書く。seqlock と書いた数）、要求と返事の 1 組（lockstep）。呼び鈴は AF_UNIX の `SOCK_SEQPACKET` の組を 2 つ使う。EOF は相手がいなくなったこと。
- 共有メモリはホストが作り、前段がつないだらすぐに名前を消す。その後は `/dev/shm` に何も残らない。前段がつなぐ前（最大 10 s）にホストが SIGKILL されたときは、`coaria_bridge_*` を手で消す（`ipc: private` のコンテナではコンテナが消す）。
- 前段は SIGINT を無視し、ホストの終わりの知らせ・EOF・`PR_SET_PDEATHSIG` で止まる。`ShmHost.start()` は、ホストが続く間生きているスレッドから呼ぶ。
- 指令の確かめは Python のまま（`convert.msg_to_command` と Backend の `send_command`）。前段は数えるだけで、自分で拒否するのは lockstep の列が満杯のときとブリッジが失敗した後だけ。`commands_received` は前段が数え、`commands_rejected` は両側の拒否の和、`last_reject_reason` は最後に数えた側の理由。`bridge_status` には `frontend=cpp` が入り、`window_step_ms_max` はない。
- 限界: seqlock は x86-64 の記憶の順序（TSO）を前提にする。前段の executor のスレッドは 1 つで、`step` の間は返事を待つ。その間に来た指令は DDS に溜まる（KEEP_ALL）。

## 15. カメラのテスト

### 15.5 テスト

| ファイル | 場所 | 内容 |
|---|---|---|
| `tests/test_ros2_sensor_buffers.py` | ホストとコンテナ | `CameraOut`（最新優先と上書きの数、lockstep の FIFO とあふれ、epoch ごとの sequence、リセット）、CameraInfo と PointCloud2 の形、オプションの拒否、Mock の合成カメラと `drain_frames`、`MachineIoBackend` を通すこと |
| `tests/test_ros2_sensors.py` | `coaria:ros2-mio`（Mock） | トピックの型と QoS、frame_id、K、stamp = 取得時刻、20 Hz、lockstep で 1・10・100 tick の step で失わないこと、100 tick を超える step の拒否、同期の印の枚数、プロファイルと一緒のとき、realtime、リセット（両方のモード: epoch + 1、FIFO と枠を捨てる、古い epoch の指令の拒否、`/clock` 0）、`cpp` の拒否、Ground Truth のトピックがないこと、Image と PointCloud2 の往復 |
| `tests/test_ros2_sensors_genesis.py` | `coaria:ros2-mio`（Genesis、`--wsl-gpu`） | lockstep の画像が、同じ時刻の直接経路の画像と画素まで同じ（160×96、10 枚中 10 枚）。描画のワーカーが動いたままのリセット（リセットの画像が最初の t = 0 の画像と同じ）。realtime の RTF > 0.9 とカメラの受信の周期 |
| `tests/test_genesis_camera_drain.py` | ホスト（Genesis） | 複数 tick の step でもすべてのフレームを順に渡すこと、所有権（同期でも別の配列）、同期と非同期で同じ画素、内部パラメータ |

### 15.8.7 テスト

| ファイル | 場所 | 内容 |
|---|---|---|
| `tests/test_camera_encode.py` | ホスト（OpenCV / PyAV がなければスキップ） | オプションの検査、zstd の頭の並び、JPEG / PNG の往復と色の順、zstd が gzip で可逆、H.264 / HEVC が 1 フレーム 1 パケット・キーフレームの間隔・強制キーフレーム・途中からの復号、NVENC が開けないときの切り替え |
| `tests/test_ros2_camera_transport.py` | `coaria:ros2-camcomp`（Mock） | 既定の raw が変わらないこと、各方式のトピック名と型・format・stamp・sequence、H.264 のキーフレーム（epoch ごとの最初）と pts、realtime の圧縮が `images` スレッドだけで走ること、`ros2 run image_transport republish` での復号（JPEG・PNG・zstd・H.264・HEVC（320×240）のソフトウェアのデコーダは画素と stamp まで、`h264_cuvid` の既定は画像が出ることだけ。realtime の JPEG を best effort の QoS の上書きで受けること） |

## 16. 時間の内訳（`--tick-profile`）

### 16.7.2 overrun の内訳とブリッジの一定の費用

**計測の仕組み（計測だけ、既定の動き・出力は変えない）**

- `SiteSimulator.timing_snapshot()`（`SiteJointBackend.timing_snapshot()` が転送）: `timing`（machine・terrain・physics・granular・grains・vis・render。累積の wall 秒）に `readback` を足したもの。`readback` は render のうち deferred の画像の読み出し（`CameraFrames.flush`: GPU の終わりを待つ + `glReadPixels` + 後処理）。render に含まれる（`render_draw = render − readback`）。sync のときは 0（読み出しは描画の中）。
- ブリッジ（`coaria.adapters.ros2.tick_profile`、ROS なし。**opt-in**: `--tick-profile` / `BridgeConfig.tick_profile`、既定は off）: realtime の物理のループで、刻みごとに「締め切りからの遅れ」（刻みの終わり − 締め切り。間に合った刻みは 0）と内訳を取る。内訳は wake（予定の開始より遅れて始まった分）、step（backend.step）、バックエンドの各タイマーの分、step_other（step のうちタイマーの外: ラッパー・画像のコピー・変換器）、bridge（step の外のループ: 指令の適用・画像と点群の受け渡し・feedback のスロット）。全刻みと overrun の刻みに分けて平均を持つ。`bridge_status` に `late_ms_p50/p99/max`、`late_ticks`（= overruns）、`late_own`（自分の刻みが周期より長かった overrun）、`late_render`（描いた刻みの overrun）、`tick_ms_<部分>`、`overrun_ms_<部分>`、`backend_<タイマー>_ms_per_tick`（lockstep でも）を出す。止めるときに `tick_profile` の 1 行の JSON を出す。物理のスレッドの追加は刻みごとにタイマーの辞書のコピー 2 回と足し算（別には計っていない）。
  - off（既定）のときは `bridge_status` のキーも `tick_profile` の行も増えず、物理のスレッドで刻みごとの計測もしない（`TickProfile` を作らない。overrun は数える）。`--frontend cpp` とは組み合わせられない（exit 2）。
  - 遅れの値は有界の一様な標本（リザーバー、4096 個。overrun がそれ以下なら全部で厳密）に持つ。標本から外れた overrun も遅れた刻みとして数え、百分位は遅れた刻みの中の順位を標本に縮めて取る（落とした刻みを間に合った刻みとして数えない）。最大と overrun の平均は全部から（累積）。
  - `bridge_status` / 止めるときの集計は、物理のスレッドが毎刻み取る統計のロックの中では生の値のコピー（標本と部分ごとの和）だけを取り、並べ替えと平均はロックの外で行う。
- `scripts/bench_ros2_genesis_rtf.py`: ブリッジに `--tick-profile` を渡す（python の前段のとき。`--no-tick-profile` で渡さない）。列 `TIMING_FIELDS` を最後に出す（`step_wall_ms_mean/p50/p99`、`bridge_cost_ms_mean/p99`、`late_ms_p99/max`、`late_own`、`late_render`、`be_vis_ms_tick`・`be_render_ms_tick`・`be_readback_ms_tick`・`be_ms_tick`、`overrun_ms`・`tick_ms`）。`step_wall_ms` は 1 指令の step の wall 時間（直接: 指令 + step + 画像の取り出し。lockstep: クライアントの要求から応答まで）。`bridge_cost_ms` は同じ rep の lockstep − 直接（mean は平均の差、p99 は p99 の差で、差の p99 ではない）。`TIMING_FIELDS` のない古い見出しの CSV に `--append` するときは、その見出しのまま書く（新しい列は書かない）。どちらの CSV も DictReader で読める（テスト）。
- テスト: `tests/test_tick_profile.py`（ホスト: 遅れの百分位、標本から落ちた後の百分位、スナップショットが有界の生のコピーであること、内訳の割り振り、タイマーの取り方、`CameraFrames.readback_s`、ベンチの列と `--append` の見出し）、`tests/test_ros2_config.py`（既定 off）、`tests/test_ros2_bridge.py`（Docker の Mock: off で `bridge_status` のキーと `tick_profile` の行がないこと、on で遅れの刻み = overrun、集計がロックの外であること、lockstep の Mock は `{}`、`--frontend cpp` との組み合わせの拒否）。

## 17. LiDAR のテスト

### 17.5 テスト

| ファイル | 場所 | 内容 |
|---|---|---|
| `tests/test_lidar_raycast.py`・`test_lidar_model.py`・`test_lidar_worker.py` | ホスト | 総当たりとの比較、側面・rmin・グリッドの外の平面（幻の壁がないこと）、パターン、取り付け、ワーカーの待ち・飛ばし・リセット、inline（lockstep）のスキャン |
| `tests/test_lidar_backends.py`・`test_site_camera_drain.py` | ホスト（Genesis） | ホイールローダー・cad_backhoe・cad_dozer・cad_truck の LiDAR の口、これらの建機のカメラの受け渡し、リセット、inline とスレッドの lockstep の点群がビット単位で同じこと。物体: cad_backhoe が自分のブーム・バケットを、cad_wl が上げたバケットとトラックを見ること（メッシュ）、メッシュの姿勢が描画する Genesis のリンクと一致すること |
| `tests/test_ros2_lidar.py`・`test_ros2_lidar_buffers.py` | `coaria:ros2-mio`（Mock） | トピック・QoS・同期の印・tail・リセット・`cpp` の拒否・PointCloud2 の形（既定 16 バイト、`xyzirt` の 22 バイトと ring・time） |
| `tests/test_lidar_objects.py` | ホスト | 物体（`--lidar-objects`）: レイと箱・球・枠付きの高さ場、粗い選別と総当たりの一致、地形との近いほう、物体なしでビット単位で同じ、rmin、URDF の関節からのリンクの姿勢 |
| `tests/test_ros2_lidar_genesis.py` | `coaria:ros2-mio`（Genesis） | cad_wl の lockstep で全スキャン（stamp の間隔、sequence、同期の数）、平面の当てはめ、`/tf_static`、リセット。realtime の最新優先。`xyzirt` の ring・time が点の向きと合うこと。`--lidar-objects all` の積込みの配置でトラックが写ること（`off` では写らない） |
| `tests/test_ros2_topic_map_genesis.py` | `coaria:ros2-mio`（Genesis） | cad_wl の LiDAR 2 台（`roof`・`rear`）と `cad_wl_multi_sensor` をリマップ表 `wl_example_names` の下で。両方の点群が例の表の先の名前で届き、stamp は取得時刻、frame_id が別々、平地の高さが取付と合うこと、`/tf_static` の `lidar_rear` |
| `tests/test_ros2_site_sensors_genesis.py` | `coaria:ros2-mio`（Genesis） | cad_backhoe（動力学的な型・運動学的な型）のカメラ・LiDAR・`joint_states`・`/tf_static`・リセット。cad_dozer・cad_truck の LiDAR だけでシーンを作らないこと。これらの建機のセンサーセット: 全センサーの数・GNSS とエンコーダーの誤差・/tf_static に自己変換がないこと・reset で epoch ごとに数え直すこと |

e2e のテストのカメラは llvmpipe（`--wsl-gpu` なし）で動かした。

## 18. 深度画像のテスト

### 18.4 テスト

| ファイル | 場所 | 内容 |
|---|---|---|
| `tests/test_depth_camera.py` | ホストとコンテナ | 変換（float32 のコピー、+inf、NaN なし、バッファを使い回されても変わらない）、拒否、`BridgeConfig` の検査、`CameraOut` の組み合わせ（落ち・欠けの数）、Mock の受け渡し、`CameraPipeline` / `CameraFrames`（偽のカメラ）、32FC1 のメッセージの往復 |
| `tests/test_ros2_sensors.py`（深度の 7 件） | `coaria:ros2-mio`（Mock） | lockstep の 1 tick × 100 と 100 tick × 1 で 21 枚を失わない、header が `image_raw`・`camera_info` と同じ、値、realtime。drain から深度か色を落とす Mock で、lockstep は `bridge_status` が ERROR（`depth_missing` / `depth_orphaned` > 0）、realtime は数えるだけで ERROR にしない |
| `tests/test_genesis_depth_camera.py` | ホスト（Genesis） | cad_wl の sync / deferred / async で同じ深度（ビット単位、10 枚中 10 枚）、色の直後、別の配列。T0 の高さ場への光線の計算（`tests/depth_geometry.py`）との一致。cad_backhoe の sync と deferred（5 枚中 5 枚）と幾何 |
| `tests/test_ros2_sensors_genesis.py`（深度の 1 件） | `coaria:ros2-mio`（Genesis、`--wsl-gpu`） | cad_wl 平地、lockstep、async のワーカー: header・`camera_info`・`frame_info` が同じ、高さ場との一致、直接経路と同じ深度（10 枚中 10 枚） |
| `tests/test_ros2_site_sensors_genesis.py`（深度の 1 件） | 同上 | cad_backhoe 運動学的な型、deferred: header が同じ、高さ場との一致 |

幾何の検査: カメラの姿勢と地形はテストの側でシミュレータから読む（出してはいない）。地形に当たる画素のうち、|深度 − 光線の計算| ≤ 0.15 m + 3% の割合（`match`）と、それより遠い割合（`behind`、地形の向こうが見えている）を数える。機械・岩は手前に写るので `nearer` になる。

幾何の検査の結果（Docker なしとコンテナで各 1 回）: cad_backhoe の ego で `match` 0.92・`behind` 0。

## 19. 標準のメッセージのサンプルのテスト

### 19.4 テストと確かめたこと

- ホスト: `tests/test_simple_teleop_mapping.py`（ROS も Genesis も使わない）。中継ノードが backend と同じ関節のスキーマを作ること、機種ごとの対応、チャンネルごとのタイムアウト、切り詰め（切り詰めた値はブリッジの範囲の確認を通る）、使えない入力、sequence、compose のファイルの分離を確かめます。
- Docker（`coaria:ros2-genesis`、CPU、Fast DDS）: `scripts/ros2_simple_teleop.sh test` で、ホストのテストと `tests/test_ros2_simple_teleop.py` を実行します。cad_wl、cad_backhoe、cad_backhoe20、cad_dozer、cad_truck のそれぞれで（ブリッジは同じプロセス、`ros2_realtime`、運動モデルはブリッジの既定の dynamic）、テストのノードが `Twist` と `JointState` だけを 10 Hz で出します。

| 機種 | `cmd_vel` 0.8 m/s を 3 秒 → 走行の速さ | 最後のメッセージから 1.5 秒後 | `joint_cmd` を 2 秒 | タイムアウトのあと（1 秒あけて） |
|---|---|---|---|---|
| cad_wl | 0.800 m/s | −0.002 m/s | `boom_joint` 0.2 rad/s: 0.000 → 0.399 rad | 0.480 → 0.480 rad |
| cad_backhoe | 0.800 m/s | 0.000 m/s | `swing_joint` 0.3: 0.000 → 0.594 | 0.720 → 0.720 |
| cad_backhoe20 | 0.800 m/s | 0.000 m/s | `swing_joint` 0.3: 0.000 → 0.591 | 0.720 → 0.720 |
| cad_dozer | 0.800 m/s | 0.000 m/s | `blade_lift_joint` 0.1: −0.300 → −0.103 | −0.060 → −0.060 |
| cad_truck | 0.800 m/s | 0.000 m/s | `bed_joint` −0.15: 0.000 → −0.297 | −0.360 → −0.360 |

- 走行の速さは、車輪か履帯のエンコーダの速さの平均 × 半径です。拒否された指令は、どの実行でも 0 でした。cad_backhoe に 100 m/s の `Twist` を出すと、拒否されずに範囲の上限で使われました（`test_teleop_clamps_instead_of_being_rejected`）。
- 関節は、最後のメッセージのあとも少し動きます（ここでは 0.04〜0.13 rad）。タイムアウトの最大 0.5 秒と、メッセージと指令が届くまでの時間の分です。
- 起動用のスクリプトを通しても確かめました（`up` のあと、`shell` のサービスから本物の `ros2 topic pub -t 40 -r 10` を出し、同じネットワークのノードで feedback を読む）。どの機種も `linear.x 0.8, angular.z 0.1` で走り（左の履帯・車輪が右より遅い）、出すのを止めて 1.5 秒後に止まり、`joint_cmd` で関節が動きました。この実行の cad_wl のブリッジは、4787 tick で overrun 10、resync 1（step の最大 183 ms）。ほかの機種は 0 でした。いくつかの実行（cad_backhoe、cad_backhoe20、cad_truck）では、ブリッジが最初のころの指令を 1 つだけ期限切れとして拒否しました（`seq 2`）。中継ノードはそれをログに出し、その後の指令はすべて受け付けられました。この 3 機種で中継ノードの起動を 83 回繰り返した確認では、拒否は 0 件でした。原因は分かっていません。
