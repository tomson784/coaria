# COARIA 詳細マニュアル

[English](manual.md) | 日本語

対象: COARIA のシミュレーターを使って、上位の制御の開発、学習データの収集、性能の計測をする人。
確かめた環境: Genesis 1.5.0、CPU 物理、WSL2（§2.1）。数値は、節ごとに書いた条件での計測です。

最初に動かすときの読み順: [README](../README.ja.md#クイックスタート) のクイックスタート → §2（環境とインストール）→ §4 の冒頭（各スクリプトでできること、機械ごとに 1 つのコマンド）→ §9.4〜§9.6（グラフと `log.csv` の見方）。ほかの節は、全オプション、Python からの使い方、出力ファイル、拡張のしかたを調べるためのものです。

出力の数値（積載量、作業時間など）はシナリオの出力で、実機の性能値ではありません。

---

## 目次

<!-- toc:start -->
- [1. 全体の構成](#1-全体の構成)
- [2. 環境とインストール](#2-環境とインストール)
- [3. 共通の約束事（周期・時刻・契約）](#3-共通の約束事周期時刻契約)
- [4. シナリオとスクリプト](#4-シナリオとスクリプト)
- [5. カメラと描画](#5-カメラと描画)
- [6. 地形と材料](#6-地形と材料)
- [7. 機械のモデル](#7-機械のモデル)
- [8. Python から使う](#8-python-から使う)
- [9. 出力ファイル](#9-出力ファイル)
- [10. 計測・補助スクリプト](#10-計測補助スクリプト)
- [11. テスト](#11-テスト)
- [12. 上位の制御・バックエンドを追加する](#12-上位の制御バックエンドを追加する)
- [13. 困ったとき](#13-困ったとき)
- [14. 制限と未対応](#14-制限と未対応)
<!-- toc:end -->

---

## 1. 全体の構成

```
src/coaria/
  core/        契約（Observation / Action / Stamp）、インターフェース、実行ループ。Genesis・ROS・torch に依存しない
  terrain/     T0 地形（高さ場＋体積の台帳）、荷台の積荷。NumPy のみ
  rendering/   描画の品質プリセット、カメラ画像の後処理、地形の表示色。NumPy のみ
  robots/      機械の寸法・関節の定義（ホイールローダー、ダンプトラックなどの CAD の建機）
  policies/    スクリプト上位の制御（掘削、トラック積込み、バックホウ・ブルドーザー・ダンプの作業、何もしない idle）
  backends/    Genesis を使うバックエンド（ホイールローダー、site の場面、複数台）、描画ワーカー、Mock
  adapters/    外部アダプタ。ROS 2（ros2/）、LeRobot のデータセット用の記録（lerobot/）
scripts/       実行・計測・作図のスクリプト
tests/         pytest
docs/          ドキュメント、計測の生データ（docs/bench/）、画像
assets/        機械モデル（URDF などの description パッケージ。一部は git 管理外。7章）
outputs/       実行結果（git 管理外）。動画の整理は outputs/videos/README.md
```

層の関係:

| 層 | 役割 | 依存してよいもの |
|---|---|---|
| `core` | 契約と実行ループ。実機とシミュレーターで共通 | 標準ライブラリ |
| `terrain`, `rendering`, `robots`（の大半） | 純粋な計算 | NumPy（`robots` の一部は trimesh） |
| `policies` | 契約の Observation を受けて Action を返す | `core`, NumPy |
| `backends` | Genesis でシミュレーションし、契約の Observation を作る | Genesis、上のすべて |

上位の制御（Policy）とバックエンド（Backend）は契約だけでつながっているので、独立に交換できます。

![1回の実行で起きること](images/overview_flow.svg)

*1回の実行で起きること: コマンド、20 Hz の制御ループ（上位の制御、機械モデル、T0 地形、任意のカメラ描画）、出力ファイル（9章）。*

---

## 2. 環境とインストール

### 2.1 確認済みの環境

| 項目 | 値 |
|---|---|
| OS | Ubuntu 22.04.5 on WSL2 |
| GPU | RTX 4060 Ti 8 GB（描画に使用。物理は CPU） |
| Python | 3.12（uv の venv） |
| 主なパッケージ | genesis-world 1.5.0、torch 2.11.0+cu128、numpy 2.5.5、trimesh 5.2.2、imageio 2.38.2、imageio-ffmpeg 0.8.2、matplotlib 3.11.2、numba 0.68.1、pycollada 0.9.3 |

### 2.2 インストール

```bash
cd coaria   # リポジトリのルート
uv venv --python 3.12 .venv
uv pip install --python .venv/bin/python torch==2.11.0 --index-url https://download.pytorch.org/whl/cu128
uv pip install --python .venv/bin/python -e '.[dev,sim]'
```

`[sim]` には numba 0.68.1 も入ります。LiDAR が機械・トラックを描画と同じ三角形メッシュで見るとき（`lidar_objects` が `scene` / `all` のとき）に使います。numba のない環境では NumPy で計算します。警告が 1 回出て、1 回のスキャンに 85〜485 ms かかります（10 Hz に収まりません。[ros2_sensors.ja.md](ros2_sensors.ja.md) §17、[lidar_viz.ja.md](lidar_viz.ja.md)）。

numba は CPU の重い所のカーネルにも使います。numba が import できないときは、どれも同じ処理の NumPy の実装で動きます（LiDAR のメッシュは、上のとおり警告を出して NumPy で計算します）。次の環境変数を `numpy` にすると、その部分だけ NumPy を強制します（比較・切り分け用。既定は numba）。

| 環境変数 | 対象 | NumPy との一致 |
|---|---|---|
| `COARIA_TERRAIN_KERNEL` | T0 地形（`relax` / `relax_local`、`interact` の列の切り取り、`bucket_capacity`、`fill_polygon`） | 高さ・体積はビット単位で同じ。`fill_polygon`（表示）は丸めの範囲 |
| `COARIA_WHEEL_SUPPORT_KERNEL` | 車輪の支持の箱（`backends/parts/wheel_support.py` の `wheel_support_poses`、動力学的な掘削・積込み・複数台・現場のダンプ） | `active` と標本の高さは同じ、姿勢は丸めの範囲 |
| `COARIA_KINEMATICS_KERNEL` | 順運動学（`URDFKinematics.link_transform` / `link_transforms` / `link_twist`）、`run_site.py` の動力学的なクローラーと荷台の保持トルク（`site_physical.holding_torques`） | 相対 1e-12 以内（試験の許容差） |
| `COARIA_CAMERA_KERNEL` | カメラ画像の後処理（`CameraModel.process`、identity でないプリセット）。スレッド数は `COARIA_CAMERA_THREADS`（既定 min(8, 使える CPU 数)） | uint8 の出力で 1 以内 |
| `COARIA_PAYLOAD_HEAP_KERNEL` | バケットの積荷の山の形（表示だけ、`payload_heap.heap_surface`） | 丸めの範囲 |
| `COARIA_LIDAR_TERRAIN_KERNEL` | LiDAR の光線と地形の交点の計算（`terrain/raycast.py`） | 距離はビット単位で同じ |
| `COARIA_LIDAR_MESH_KERNEL` | LiDAR のメッシュのレイキャスト（`numpy` は警告つき、10 Hz に届かない）。スレッド数は `COARIA_LIDAR_MESH_THREADS` | 当たりは同じ（丸めの範囲） |

カーネルは最初の使用でコンパイルされ、numba のキャッシュ（`src/coaria/**/__pycache__`、gitignore 済み）に残ります。書き込めるキャッシュの場所がない（読み取り専用のインストールで `NUMBA_CACHE_DIR` も書き込めるホームもない）ときは、モジュールごとに RuntimeWarning を 1 回出して、プロセスごとにコンパイルします（`coaria.numba_cache`）。地形・運動学・車輪の支持・カメラ・積荷の山は、Backend の組み立てのときに読み込みます（最初の tick で待たない）。

以降のコマンドは、venv を有効にした状態（`source .venv/bin/activate`）で、リポジトリのルートで `PYTHONPATH=src` を付けて実行します（`export PYTHONPATH=src` でも可）。

### 2.3 GPU バックエンド

物理を GPU で動かす場合（`--device gpu`）、WSL では次が必要です。

```bash
export LD_LIBRARY_PATH=/usr/lib/wsl/lib
```

既定は CPU です。

### 2.4 機械モデル（assets）

| フォルダ | 機械 | git |
|---|---|---|
| `assets/models` | `cad_wl`、`cad_backhoe`、`cad_backhoe20`（20t、MJCF から変換）、`cad_dozer`、`cad_truck`、ベルトコンベヤ＋ホッパー（CAD の書き出し） | 管理対象（Apache-2.0） |
| 手元の機械モデル（配布しないモデル。場所はローカルマニフェスト `configs/local/local_models.toml` に書く。Docker では 1 つのフォルダ `assets/<名前>` にまとめ、`COARIA_LOCAL_ASSETS` で指す。既定 `assets/local`） | 手元だけのホイールローダー（名前はローカルマニフェストに登録） | 管理外（ROS 2 のブリッジと機械の入出力では `COARIA_ALLOW_PRIVATE_MODELS=1` も要る） |

管理外の機械モデルは、マニフェストに登録して手元にあるときだけ使えます（実行スクリプトの `--machine <name>`、ROS ブリッジの `--model <name>` など。書き方は `configs/local_models.example.toml` と [machine_io.ja.md](machine_io.ja.md) §11）。ないと、関連するテストは自動でスキップされます。自分の機械を持ち込む一般の方法は、機械パッケージです（[extending/tutorial_own_machine.ja.md](extending/tutorial_own_machine.ja.md)）。

### 2.5 Docker で動かす

イメージには Python の環境だけが入ります。ソースと `outputs/` は、リポジトリをそのまま `/workspace` にマウントして使います。`assets/` は読み取り専用でマウントするだけで、イメージには入りません（一般公開していない記述があるため）。

前提: Docker と NVIDIA Container Toolkit（`docker info` の Runtimes に `nvidia`）。

```bash
cd coaria   # リポジトリのルート
export COARIA_UID=$(id -u) COARIA_GID=$(id -g)   # 出力のファイルを自分の所有にする
C="docker compose -f docker/compose.yaml -f docker/compose.wsl.yaml"   # WSL2 の場合
# C="docker compose -f docker/compose.yaml"                            # ネイティブの Linux（未検証）
$C build                                   # 初回は torch などのダウンロードに時間がかかる。イメージは約10 GB
$C run --rm coaria                         # pytest
$C run --rm coaria python scripts/run_dig.py --field river --quality fast --cameras side
```

| ファイル | 役割 |
|---|---|
| `docker/Dockerfile` | Ubuntu 24.04、Python 3.12、torch 2.11.0+cu128、`pyproject.toml` の `[sim]`・`[dev]`、Mesa の EGL / OSMesa |
| `docker/compose.yaml` | `gpus: all`、リポジトリと `assets/`（読み取り専用）のマウント、キャッシュの volume、ネットワークなし |
| `docker/compose.wsl.yaml` | WSL2 用。`/usr/lib/wsl` と `/dev/dxg` を渡し、`GALLIUM_DRIVER=d3d12` で OpenGL を GPU で描く |
| `.dockerignore` | ビルドコンテキストを `pyproject.toml` だけにする |

注意:

- WSL2 で `compose.wsl.yaml` を付けないと、OpenGL は llvmpipe（CPU のソフトウェア描画）になり、遅くなります（`run_dig.py` fast で RTF 0.70。付けると 1.19）。
- NVIDIA のドライバのライブラリはイメージに入れていません。実行時に NVIDIA Container Runtime がホストのドライバを渡します。
- レイトレーサ（`--renderer raytracer`）はイメージに入っていません。LuisaRender のビルドに約 1 時間かかり、OptiX はドライバの一部だからです。`COARIA_OPTIX_DIR` は通すだけです（§5.5）。
- ROS 2 は別のイメージで動かします（[ros2.ja.md](ros2.ja.md) §2）。
- 機械モデルをマウントしたコンテナを `docker commit` などで外に出さないこと。

### 2.6 Docker で Nyx を使う（実験的）

`--renderer nyx`（[architecture.ja.md §8.5](architecture.ja.md#85-nyx実験的)）用の小さめのイメージです。素の Linux、レイトレーシングの Vulkan 拡張を持つ NVIDIA の GPU、NVIDIA Container Toolkit が要ります。WSL2 では使えません。ソースと `outputs/` の扱いは §2.5 と同じです。

```bash
export COARIA_UID=$(id -u) COARIA_GID=$(id -g)
C="docker compose -f docker/compose.nyx.yaml"
$C build
$C run --rm coaria-nyx python scripts/run_dig.py --machine cad_wl --renderer nyx --cameras ego
$C run --rm coaria-nyx python scripts/run_site.py --machine cad_backhoe --renderer nyx --cameras ego,chase
$C run --rm coaria-nyx python scripts/run_fleet.py --renderer nyx --cameras overview
```

- **容量**: イメージは約 12.3 GB（展開後 8.2 GB と圧縮された層 4.1 GB。Docker 29 の containerd のストレージ）。ビルドの直後は、ビルドキャッシュを合わせて約 19 GB を使います。作り直さないなら、ビルドキャッシュは消せます（`docker buildx du --verbose` で ID を見て `docker buildx prune -a --filter id=<ID>`。フィルタなしの `prune` は、ほかのプロジェクトのキャッシュも消します）。
- **入れていないもの**: コンパイラ、`triton`（`torch.compile` 用）、cuDNN の本体（GPU での畳み込み・RNN 用）。シミュレーションと Nyx は使いません。cuDNN が要るときは `build --build-arg KEEP_CUDNN=1`（展開後で約 1 GB 増える見込み。未検証）。ROS 2 とレイトレーサ（LuisaRender）も入っていません。
- **初回**: カーネルのコンパイルで、構築に約 100 s かかります（2 回目から約 23 s。`cad_wl`、RTX 2080 Ti）。コンパイルの結果は volume に残ります。
- **確認**（2026-12-26、Ubuntu 24.04、ドライバ 580.196.07、Docker 29.10.2）: `run_dig.py` 8 s、`run_site.py`（`cad_backhoe`、動力学的な型）12 s の記録は、時間の計測を除いて venv と一致しました。`run_fleet.py` は 16 s 動くことを確認しました。`cad_wl` の RTF は 1.12（ego カメラ 1 台、640x360、`balanced`、14 s、1 回）です。

---

## 3. 共通の約束事（周期・時刻・契約）

### 3.1 周期（初期目標）

| 対象 | 周期 | 備考 |
|---|---|---|
| 物理 | 100 Hz（substeps 2） | `physics_hz` |
| 操作（上位の制御の Action） | 20 Hz | スクリプトでは `physics_hz // 20` ティックごとに `step` |
| 地形の更新 | 20 Hz | `terrain_hz` |
| カメラ | 20 Hz（`--camera-hz` で変更） | 間のフレームは前のものを保持 |

### 3.2 Observation / Action（`coaria.core.contracts`）

連携先（実機側）との合意前の**暫定版**です。

| 型 | フィールド | 単位・符号 |
|---|---|---|
| `Stamp` | `ns`, `domain`（`SIM` など）, `epoch` | 取得時刻。epoch はリセットごとに変わる |
| `RobotState` | `vehicle_velocity` | m/s、前進が正 |
| | `articulation_angle` | rad、左が正 |
| | `boom_angle` | rad、上げが正 |
| | `bucket_angle` | rad、チルト（掬い込み）が正 |
| `Observation` | `stamp`, `state`, `sensors`（`SensorFrame` のタプル） | |
| `SensorFrame` | `name`（例 `camera_chase`）, `stamp`, `frame_id`, `encoding`（`rgb8`）, `shape`, `dtype`, `device`, `payload`（配列） | センサーの stamp は描画した時刻 |
| `Action` | `stamp`（観測の時計）, `valid_until_ns`（この時刻を含まない）, `sequence` | 有効期限を過ぎた Action は使われない |
| | `target_vehicle_velocity` | m/s |
| | `target_articulation_angle` | rad |
| | `target_boom_velocity`, `target_bucket_velocity` | rad/s |

### 3.3 Ground Truth の扱い

`backend.ground_truth()` は、シミュレーターだけが知る値（積載量、刃先の位置、地形の体積など）を返します。**評価・ログ専用で、上位の制御の入力には入れません**（実機で得られないため）。スクリプト上位の制御も、Observation の状態と推測航法だけで動いています。

---

## 4. シナリオとスクリプト

何ができるか（機種ごとに 1 つのコマンド。オプションは 4.1〜4.5節）:

| 機種 | コマンド | 作業 | 画面例 |
|---|---|---|---|
| ホイールローダー `cad_wl` | `scripts/run_dig.py` | 土山へ突っ込んで掘削 → 後退 → 放土（4.1節） | ![](images/wl_cad_wl_crowd.jpg) |
| バックホウ（油圧ショベル） `cad_backhoe` | `scripts/run_site.py --machine cad_backhoe` | 砕石の山を掘削 → 旋回 → 放土（3サイクル、4.3節） | ![](images/demo_motion/cad_backhoe_strip.jpg) |
| ブルドーザー `cad_dozer` | `scripts/run_site.py --machine cad_dozer` | 砕石の畝をブレードで押し出す（2回、4.3節） | ![](images/demo_motion/cad_dozer_berm.jpg) |
| ダンプトラック `cad_truck`（単独、コンベヤの場面） | `scripts/run_site.py --machine cad_truck` | ベルトコンベヤの下で積込み → 運搬 → ダンプ（4.3節） | ![](images/demo_motion/cad_truck_conveyor.jpg) |
| ホイールローダー → ダンプトラック | `scripts/run_truck_loading.py` | 砕石をすくってダンプトラックの荷台へ積込み（2杯、4.2節） | ![](images/truck_dump_cad_wl.jpg) |
| 複数台の連携（バックホウ＋ホイールローダー＋ダンプ2台） | `scripts/run_fleet.py` | ダンプ2台が到着し、バックホウとホイールローダーがそれぞれ積み込み、ダンプが出ていく（4.4節） | ![](images/demo_motion/fleet_cad_overview.jpg) |
| バックホウ → ダンプトラック（平らな地面の溝） | `scripts/simulate.py configs/sim/trench_loading.toml` | 溝を掘り、横に停まったダンプトラックに土を積む（5サイクル、6.7節） | – |
| ホイールローダー（平らな地面を削る） | `scripts/simulate.py configs/sim/loader_cut.toml` | 地面を 0.1 m ずつ 2 層削り、範囲の向こう側に土を落とす（6.7節） | – |
| ブルドーザーとホイールローダー（斜路のある穴） | `scripts/simulate.py configs/sim/pit_entry.toml` | どちらも斜路で穴に下り、底で少し待って、反対側へ上がる（6.7節） | – |
| 好きな機械を好きな場所に | `scripts/simulate.py configs/sim/free_scene.toml` | どの機械も、自分の名前あての指令を受ける。付属のサンプルは関節を往復させるだけ（4.5節） | – |

どのスクリプトも、材料は `--material` で選びます（既定は `run_dig.py` が `soil`、ほかは `crushed_stone`。6.2節）。剛体粒プールは既定で使います（6.3節）。`run_scene.py` だけは、`--grains` を付けたときだけ粒を使います。

機種ごとにできること（スクリプトのオプション、`adapters/ros2/backend.py`、`configs/demos/manifest.toml`、[ros2.ja.md](ros2.ja.md) 12章・16章から。MPM は実験で `--device gpu` が要る。[granular_entities.ja.md](granular_entities.ja.md)）:

| 機種 | 入口のスクリプト | 作業・場面 | 運動モデル | 指令のレベル | 土の扱い | ROS 2 ブリッジ |
|---|---|---|---|---|---|---|
| `cad_wl` | `run_dig.py`・`run_truck_loading.py`（`--machine` の既定）。`run_fleet.py` のホイールローダー | 掘削、トラック積込み、複数台 | `dynamic`（既定）、`kinematic` | 機械レベルの `MachineCommand`（ホイールローダーの駆動モデル）。変換を通した関節レベルの指令（`--joint-converter`）。どちらも `dynamic` だけ | T0、剛体粒プール、MPM（掘削。複数台は `--granular-config`） | あり（`--model cad_wl`）。機械レベルか関節レベル、`dynamic` だけ。シナリオ `pile`・`flat`・`truck_loading` |
| `cad_backhoe` | `run_site.py --machine cad_backhoe`（既定）。`run_fleet.py` のバックホウ | site の場面: 掘削 → 旋回 → 放土。複数台 | `dynamic`（既定）、`kinematic` | 変換を通した関節レベルの指令だけ（機械レベルの駆動モデルはない） | T0、剛体粒プール、MPM | あり。関節レベルだけ（`--joint-converter` が必須）。`--motion kinematic\|dynamic` |
| `cad_backhoe20` | `run_site.py --machine cad_backhoe20` | site の場面: 掘削 → 旋回 → 放土 | `dynamic`（既定）、`kinematic` | 関節レベルだけ | T0、剛体粒プール（MPM の場面はない） | あり。関節レベルだけ。`--motion kinematic\|dynamic` |
| `cad_dozer` | `run_site.py --machine cad_dozer` | site の場面: ブレードで畝を押す | `dynamic`（既定）、`kinematic` | 関節レベルだけ | T0、剛体粒プール、MPM | あり。関節レベルだけ。`--motion kinematic\|dynamic` |
| `cad_truck` | `run_site.py --machine cad_truck`。`run_truck_loading.py`（`--truck` の既定）。`run_fleet.py` のダンプ 2 台 | site の場面: コンベヤで積込み → 運搬 → ダンプ。トラック積込みの積み先。複数台 | site の場面: `dynamic`（既定）、`kinematic`。トラック積込み: 固定の障害物。複数台: どちらの運動モデルでも剛体 | 関節レベルだけ（荷台＋6 輪） | T0、剛体粒プール、MPM（site の場面の荷降ろしのパッチだけ。`cut` はない） | あり。関節レベルだけ。`--motion kinematic\|dynamic`。ホイールローダーの `truck_loading` シナリオの固定のトラックにもなる |
| `fleet_cad` | `run_fleet.py --models cad`（既定） | 複数台の積込み（cad_backhoe＋cad_wl＋cad_truck 2 台） | バックホウとホイールローダー: `dynamic`（既定）、`kinematic`。ダンプ: 剛体 | 外から指令を入れる経路はない（組み込みの `demo` / `idle` の上位の制御だけ） | T0、剛体粒プール、バックホウとホイールローダーの MPM（`--granular-config`） | なし（`run_fleet.py` だけ）。ROS 2 で複数台を動かすときは、複数台用のブリッジを使う（ros2.ja.md 20節） |

![粗い岩での cad_wl の放土](images/wl_cad_wl_coarse_dump.jpg)

*粗い岩（`coarse_rock`）での cad_wl の放土。左上: side、右上: front、左下: chase、右下: closeup。*

各スクリプトの物理:

| スクリプト | シナリオ | 物理 |
|---|---|---|
| `scripts/run_dig.py` | ホイールローダーが山を掘って放土する | Genesis 剛体（車輪と地面の接触）＋T0 地形 |
| `scripts/run_truck_loading.py` | ホイールローダーがダンプトラックの荷台に積む（Vシェイプ） | 同上。トラックは静止した障害物 |
| `scripts/run_site.py` | バックホウ・ブルドーザー・ダンプトラックの作業 | 機械は Genesis の剛体（`--motion kinematic` で運動学的な型）、地形は T0 |
| `scripts/run_fleet.py` | バックホウとホイールローダーが、到着したダンプ2台に積む | 4 台とも剛体（ダンプはサスペンション付き）。`--motion kinematic` では、ダンプのほかは運動学的な型 |

機械の**運動モデル**は、4.1〜4.5節のスクリプトでは `--motion dynamic|kinematic` で選ぶ。`dynamic`（動力学的）は Genesis が力・トルクから剛体として解き、`kinematic`（運動学的）は指令から姿勢を直接決める。既定は `dynamic`。`[dynamic]` の表がない機械パッケージ（油圧ショベル・ブルドーザー・種類 `custom`）だけは `kinematic`。
非推奨の別名（0.4.x の間）: `--dynamics physical|kinematic`（`physical` は `dynamic`）。

| | `dynamic` | `kinematic` |
|---|---|---|
| 機械の動き | Genesis の剛体（車輪と地面の接触、関節の PD、地形の反力をバケットに加える） | 同じ指令から姿勢（車体と関節）を直接決める（`backends/parts/loader_kinematics.py` の `KinematicLoader`、滑り・止まり・反力なし） |
| 地形の反力 | 機械に返す | 計算してログに残すが返さない（`report.json` の `terrain_reaction_fed_back: false`） |
| 剛体粒プール | 粒はバケット・車輪・車体に当たる | 粒はバケットの板の代理（MeshSet、fleet と同じ）にだけ当たる |
| 対応 | `run_dig.py`、`run_truck_loading.py`、`run_site.py --machine cad_truck`・`cad_backhoe`・`cad_backhoe20`・`cad_dozer`、`run_fleet.py --models cad`、`run_scene.py`（どれも既定） | 5 つとも |

`run_site.py --machine cad_truck --motion dynamic`: ダンプは複数台デモと同じ剛体のトラック（6 輪・サスペンション・車輪の速度で走る）で、荷台は後ろのヒンジの関節（`bed_tip`）を PD で傾けます。トルクの上限は仮の値 2.6e5 N·m（既定の場面の満載 6.8 t を傾けるのに測った 1.74e5 N·m の 1.5 倍。URDF の effort 1000 は使わない）。車輪は地面（z = 0）と、高さ場に合わせて動く車輪ごとの支持の箱に乗ります。CAD のモデルは描画だけ（Kinematic）で、シミュレーションのトラックの姿勢・車輪・荷台の角度から置き、シリンダーは表示のリンク機構で置きます。ダンプには道具がないので、地形の反力は 0 です（返す仕組みは、動きに逆らう向きだけ・機械の重さの 1.25 倍で切る `site_physical.dissipative_reaction`）。`report.json` の `dynamic_summary` に、荷台のトルクの最大・上限に当たった回数などを書きます。粒子モード（`--granular mpm`）との併用は下を参照。

`run_site.py --machine cad_backhoe|cad_dozer --motion dynamic`: 車体は箱と左右 5 個の転輪（速度制御、1 個のトルク上限 = 0.5·W·r/N）の剛体で、旋回はヨーレートの帰還で指令に合わせます。動く関節は指令のある関節だけ（バックホウ 旋回・ブーム・アーム・バケット、ドーザー ブレードの上げ下げ・チルト）で、ほかのリンクは載せるリンクにまとめます。関節は位置 PD と保持のトルク（重力と地形の反力）の先送りで、トルクの上限は仮の値（バックホウ 42 / 20 / 33 / 12.5 kN·m、ドーザー 260 / 20 kN·m。既定の場面で測った必要量の 1.5 倍）。地形の反力は道具のリンクに加え、動きに逆らう向きだけ・機械の重さの 1.25 倍で切ります。バックホウは履帯の下の土が 0.15 m より高いと支持板に乗り、ドーザーは支持板なし（地面 z = 0 だけ）。ドーザーは押す力が足りずに遅く進み（2 回の押しで約 115 s、運動学的な型は 60 s）、1.5 s 止まるとブレードを少し上げる規則があります。`--motion dynamic` の `--seconds` の既定は 180 s です。`report.json` の `dynamic_summary` に、関節ごとのトルクの最大・上限に当たった tick、上下加速度、縦・横揺れ、反力などを書き、`log.csv` に `tau_<関節>`・`reaction_N`・`roll` が増えます。未確認のことは [dynamics_scope.ja.md](dynamics_scope.ja.md) にあります。

`run_fleet.py --motion dynamic`: 4 台が 1 つの Genesis のシーンで剛体として動きます。バックホウ（cad_backhoe）は上の転輪のクローラー（`PhysicalSiteCrawler`、同じ値）、ホイールローダー（cad_wl）は `run_dig.py`・`run_truck_loading.py` の動力学的なホイールローダー（genesis_wl の action モード: 車輪の速度とトルクの上限、屈曲・ブーム・バケットの位置 PD、サスペンション、車輪ごとの支持の箱）をそのまま置いたもの（`fleet_physical.PhysicalLoader`）、ダンプ 2 台は剛体（4.4節）です。ホイールローダーの関節のトルクの上限は仮の値（屈曲 140 kN·m、ブーム 1.5 MN·m、バケット 550 kN·m。この場面を上限なしで走らせて測った必要量の 1.5 倍。genesis_wl の action モードは 1e7 N·m のまま）。地形の反力は両方とも道具のリンクに、動きに逆らう向きだけ・機械の重さの 1.25 倍で切って加えます。剛体粒プールの粒は、ホイールローダーでは薄板のバケットそのものに、バックホウではバケットの代理に当たります。推測航法のヨーレートの補正は動力学的な型の値（0.94、`run_truck_loading.py` と同じ）。`--granular-config` との併用は下を参照。`report.json` の `dynamic_summary` に、バックホウとホイールローダーの関節ごとのトルクの最大・上限に当たった tick、反力の最大などを書きます。ホイールローダーは山で押し返されるので、ダンプB に入る量は運動学的な型より少なくなります。

運動モデル × MPM の粒子: `run_site.py --motion dynamic` は `--granular mpm`・`--granular-config`（3 機種の `region`・`cut`・0.1 m）と、`run_dig.py --motion kinematic` は `--granular mpm`（`region`・`cut`・`coarse_0.1.yaml`）と、`run_fleet.py --motion dynamic` は `--granular-config`（`fleet_loader_cut.yaml`・`fleet_region.yaml`・`fleet_cut_0.1.yaml`）と併用できます。粒子に触れるのは運動学的な型と同じ道具の代理物体（cad_backhoe・cad_dozer・cad_truck、掘削の運動学的な型のバケット、複数台のバックホウ）で、動力学的な機械の本体・転輪・荷台は粒子に当たりません。代理は前の tick からの動きで次の姿勢へ外挿して置き、step の後の道具との差を `report.json` の `particle_mode.proxy_tool_err_max_m` に書きます。複数台の動力学的なホイールローダーは代理なしで、機体のバケットが粒子と連成します（`run_dig.py` の物理と同じく、粒子の力はバケットに掛かる）。代理を使う機械には粒子からの反力は返らず、`region` のパッチの中では T0 の反力も 0 です。運動学的な型 × PBD（`run_dig.py --motion kinematic --granular pbd`）はエラー（終了コード 2）。

運動学的な型のホイールローダーは、機械レベルの指令（`control_mode="machine"`）・PBD の粒子・車輪の支持板（車輪は地面に触れない）を持ちません。

どの場面の作業手順にも、段階ごとのタイムアウト（ホイールローダー 30 s、`run_site.py` の建機 60 s）があります。目標に届かない機械は、止まり続けずに次の段階へ進み、`report.json` の `phase_timeouts` に記録されます（組み込みのデモの段階は最長 16 s で、どれも発火しない）。

動きを決めるコード（上位の制御と段階）の場所と、段階が進む条件は [demo_motion.ja.md](demo_motion.ja.md) にあります。

### 設定ファイルから起動する（`scripts/simulate.py`）

場面の配置・機械・フィールド・材料・手法を 1 つの TOML ファイルに書きます。`scripts/simulate.py` がそれを読み、合うスクリプトを起動します。

```bash
# 起動
PYTHONPATH=src python scripts/simulate.py configs/sim/wheel_loader.toml
# 一部の値だけを、いつもの引数で変える
PYTHONPATH=src python scripts/simulate.py configs/sim/wheel_loader.toml --material coarse_rock --cameras side,ego
PYTHONPATH=src python scripts/simulate.py configs/sim/wheel_loader.toml --no-scenery --motion kinematic
# そのファイルで起動するスクリプトの引数の一覧
PYTHONPATH=src python scripts/simulate.py configs/sim/wheel_loader.toml --help
```

- `configs/sim/` に 12 個のファイルがあります: `wheel_loader.toml`、`backhoe.toml`、`firm_soil.toml`（6.6節）、`dig_area.toml`（6.7節）、`dozer.toml`、`dump_truck.toml`、`truck_loading.toml`、`fleet.toml`、`free_scene.toml`、`trench_loading.toml`（6.7節）、`pit_entry.toml`（6.7節）、`loader_cut.toml`（6.7節）。自分用のファイルは、どれかをコピーして書き換えて作ります。
- ファイルを最初に書きます。その後ろの引数は、すべて起動するスクリプトの引数です。
- 優先の順は、スクリプトの既定値 < ファイル < 打った引数です。打った引数は、既定値と同じ値でも優先されます。
- 書かなかったキーは、起動するスクリプトの既定値になります。`material`・`motion`・`cell` の既定値はスクリプトごとに違うので、同梱のファイルはこの 3 つを書いています。
- 知らないキー、型の違い、使えない値があると、起動せずに止まります。メッセージにファイル名とキーが出ます。

`layout` で場面（初期姿勢、山、地形の範囲、固定カメラ）を選びます。

| `layout` | ファイルに書く機械 | 起動するスクリプト |
|---|---|---|
| `single_machine` | 1 台。機種は問わない（機械パッケージも可） | ホイールローダーは `run_dig.py`、ほかの機械は `run_site.py` |
| `truck_loading` | ホイールローダー 1 台と、停まったままのダンプトラック 1 台 | `run_truck_loading.py` |
| `fleet` | `excavator` = `cad_backhoe`、`loader` = `cad_wl`、`truck_a` と `truck_b` = `cad_truck` の 4 台だけ | `run_fleet.py` |
| `free` | 1 台以上。機種は問わない。それぞれに `pose` を書く | `run_scene.py`（4.5節） |

ファイルのキー:

| 節 | キー | 意味 | 引数 |
|---|---|---|---|
| 最上位 | `format` | 必須。`"coaria.sim/0.1"` | – |
| | `machine_files` | 機械パッケージ（マニフェストかフォルダ）のリスト。`fleet` では使えない | `--machine-file` |
| | `args` | 起動するスクリプトのほかのオプションのリスト。例: `["--substeps", "4"]` | – |
| `[world]` | `layout` | 必須。上の表 | – |
| | `terrain_origin`、`terrain_size` | `free` だけ。地形の範囲（m）: x と y が最小の角と、`[x の長さ, y の長さ]`。既定は `[-10, -15]` と `[40, 30]` | – |
| | `field` | `pit`、`river` | `--field` |
| | `scenery` | `true`、`false` | `--scenery`、`--no-scenery` |
| | `plant` | `field`、`cad`。`run_dig.py` と `run_truck_loading.py` だけ | `--plant` |
| | `material` | `soil`、`crushed_stone`、`coarse_rock` | `--material` |
| | `dig_area` | 平らな地面のうち、掘れる範囲（6.7節）: `[x, y, 長さ, 幅, 深さ]`（m）。`run_site.py`、`run_scene.py`、ROS ブリッジの、バックホウがいる場面か、`pit_entry` を付けた場面だけ | `--dig-area` |
| | `dig_ramp` | `pit_entry` と一緒に使う。`dig_area` を、始めから底まで掘った穴にする。x 方向の両端は斜路で、値は深さ 1 m あたりの長さ（3 以上。6.7節）。書かなければ、まだ掘っていない地面。`run_site.py`、`run_scene.py`、ROS ブリッジだけで使える | `--dig-ramp` |
| `[[machines]]` | `name` | 必須。英字・数字・`_`。同じ名前は使えない | – |
| | `model` | 必須。組み込みのモデルか機械パッケージ | `--machine`、`--truck` |
| | `actuators` | 指令への応答（4.6節）: モデルの名前か `{ model = ..., channels = { ... } }`。書かなければ機械パッケージの値、それもなければ遅れなし。`truck_loading` の停まったままのトラックには書けない | `--actuators` |
| | `pose` | `free` だけ、そこでは必須。`{ x = 0.0, y = 8.0, yaw_deg = 90.0 }`（m、度。0 は +x の向き）。履帯や車輪の真ん中の点。ホイールローダーは後軸の中心 | – |
| | `motion` | `free` だけ。`dynamic`、`kinematic`。書かなければ `method.motion` | – |
| | `lidars` | `free` だけ。モデルにある LiDAR の取付位置のリスト。例: `["roof"]`（4.5節） | – |
| | `sensor_suite` | `free` だけ。センサーセット。`cad_wl_basic/0.1` のような ID か、`.yaml` ファイルのパス（[machine_io.ja.md](machine_io.ja.md) §5） | – |
| | `joint_converter` | `free` だけ。ROS ブリッジ用（[ros2.ja.md](ros2.ja.md) §20.4）で、`run_scene.py` は 1 行表示して読み飛ばす。指令の変換器: `identity`、`sample_wl_drive`、`sample_skid_drive`、`package`、`package.module:Factory`、`file.py:Factory` | – |
| | `demo` | バックホウと、`dig_area` と `pit_entry` を付けたブルドーザーは `{ cycles = 3 }`、トラックに積むホイールローダーは `{ passes = 2 }`。`free` では使えない | `--cycles`、`--passes` |
| `[[piles]]` | `name`、`x`、`y`、`radius`、`height`、`top_radius`、`length` | `free` だけ。山（m）: 地面での半径が `radius` の円錐。`top_radius` で上を平らにし、`length` で y の向きに伸ばす。この 2 つは省ける（0） | – |
| | `soil` | `free` だけ。この山の土: `loose`、`firm`。書かなければ `method.pile_soil` | – |
| `[method]` | `motion` | `dynamic`（動力学的な型）、`kinematic`（運動学的な型） | `--motion` |
| | `resistance` | 掘削抵抗のモデル: `auto`（既定）、`simple`、`wedge`。`auto` は、`wedge` の力が機械に加わる設定なら `wedge`、それ以外なら `simple`。`wedge` の力は、運動学的な型では記録するだけ。動力学的な型では `cad_wl`、`cad_backhoe`、`cad_backhoe20`、`cad_dozer` で使え、力を機械に加える | `--resistance` |
| | `relaxation` | 安息角より急な斜面の崩れ方: `isotropic`（どの向きでも同じ角度）、`axis` | `--relaxation` |
| | `pile_soil` | 掘る前の山の土: `loose`（ゆるい土。既定）、`firm`（固い土。6.6節）。`firm` は `material = "soil"` だけ | `--pile-soil` |
| | `ground_soil` | `dig_area` の地面の土: `firm`（既定）、`loose`（6.7節） | `--ground-soil` |
| | `pit_entry` | `true`: 機械が `dig_area` の中へ下りる（6.7節）。既定は `false`。`run_site.py`、`run_scene.py`、ROS ブリッジだけで使える | `--pit-entry` |
| | `track_support` | `pit_entry` と一緒に使う。履帯を支えるもの: `surface`（既定）、`firm`（ゆるい土を踏み込む。6.7節）。`run_site.py`、`run_scene.py`、ROS ブリッジだけで使える | `--track-support` |
| | `ground_grip` | 車輪と履帯の摩擦: `fixed`（既定）、`soil`（その下の土で決まる。6.8節） | `--ground-grip` |
| | `swell`、`firm_cohesion`、`firm_angle` | 固い土の値: 掘った後の体積 / 掘る前の体積（1 以上）、粘着力（kPa）、面の最大の角度（度）。書かなければ材料の値。固い山も、`dig_area` の固い地面もなければエラー | `--swell`、`--firm-cohesion`、`--firm-angle` |
| | `cell` | 地形の格子（m） | `--cell` |
| | `grains` | 剛体粒の数。0 は高さ場だけ。書かなければ自動（`free` では粒なし） | `--grains` |
| | `particles` | 粒子のプロファイルのパス（実験、6.4節）。`truck_loading` と `free` では使えない | `--granular-config` |
| `[render]` | `cameras`、`resolution` | カメラ名のリスト、`[幅, 高さ]`（px） | `--cameras`、`--res` |
| | `camera_hz` | 描画の周期（Hz）。`fleet` では使えない | `--camera-hz` |
| | `renderer`、`quality` | 5.4節。`free` ではラスタライザだけ | `--renderer`、`--quality` |
| `[lidar]` | `hz`、`pattern` | `free` だけ。場面のすべての LiDAR に効く。1 秒あたりのスキャン数（10 まで）。`generic16`、`generic32` | `--lidar-hz`、`--lidar-pattern` |
| | `fields`、`objects` | `xyzi`、`xyzirt`。`off`、`scene`、`all`（4.5節） | `--lidar-fields`、`--lidar-objects` |
| `[run]` | `policy`、`seconds` | `demo` か `idle`（`free` では `sample`、`trench`、`pit`、`strip`、`idle` のどれか）、長さ（s） | `--policy`、`--seconds` |
| | `device` | `cpu`、`gpu`。`truck_loading` と `free` では使えない | `--device` |

- ROS のブリッジも `--config` で同じファイルを読みます（[ros2.ja.md](ros2.ja.md) §12.1）。`layout` が `free` のファイルは、場面のブリッジ（[ros2.ja.md](ros2.ja.md) §20）で使います。`fleet` は使えません。
- 出力先・カメラ名・ほかのオプションは、起動するスクリプトと同じです（4.1〜4.5節）。`cameras` を書かなければ動画は出ません。
- ファイルの中のパスは、そのファイルからの相対パスです。打った引数のパスは、今いるフォルダからの相対パスです。
- `args` には、専用のキーがないオプションを書きます。`--out` と `--tag` は引数でだけ指定できます。
- ファイルに書けるのは今の名前だけです。オプションと値の古い名前は、打った引数でだけ使えます。
- `--machine` と `--truck` は、その機械のモデルを変えます。`name` は変わりません。スクリプトは、変えたあとの機械で選びます。変えたあとの機械が使わないキー（`demo` など）がファイルにあると、起動せずに止まります。そのキーを消してください。
- 打った `--renderer` とファイルの `quality`（またはその逆）が組み合わせられないときは、ファイルの値を使わず、そのことを 1 行で表示します。
- `--pile-soil loose` か `--ground-soil loose` を打って、場面に固い土がなくなると、ファイルにある固い土の値は使わず、1 行表示します。`soil` を書いた山は、そのままです。
- `particles` があるときに `--granular` や `--granular-psize` などを打つとエラーになります。その値はプロファイルが決めるためです。`--particle-budget` は、プロファイルに `budget` がなければ使えます。`--granular-config ""` でプロファイルを外せます。
- `grains` と `seconds` は、引数で自動に戻せません。`args` に書いたオン・オフのオプションも、引数では切れません。ファイルを書き換えてください。

#### 実行をもう一度行う（`config.toml`）

どのスクリプトも、実行のたびに出力フォルダに `config.toml` を書きます。ファイルなしで起動したときも書きます。そこから同じ実行を起動できます。

```bash
PYTHONPATH=src python scripts/simulate.py outputs/dig/cad_wl_soil/config.toml --tag repeat
```

- 中身は、入力のファイルと打った引数で決めた値です。配置・機械・`material`・`motion` はいつも書きます。書かれていないキーは、決めなかったものです。自動の値は、起動のたびに選び直します。引数で一部を変えたときも同じです。
- 専用のキーがないオプションは `args` に入ります。`--out` と `--tag` は書きません。打たなければ、既定の出力先に出て、そこにある前の結果を上書きします。
- オプションと値の古い名前は、今の名前で書きます。パスは絶対パスです。使った機械パッケージのマニフェストは `machine_files` に入ります。`COARIA_MACHINE_PATH` で渡したものも入ります。
- 入力のファイルが出力フォルダの中にあると、何も書かずに止まります。`--tag` か `--out` で別のフォルダにしてください。それ以外の実行では、ほかの結果と同じように `config.toml` を上書きします。
- ファイルに書けない値（例: `--seconds inf`）は書かず、そのことを 1 行で表示します。
- もう一度行うときは、同じコミットを使ってください。機械パッケージと粒子のプロファイルは、パスだけを書きます。中身はコピーしません。`motion = "dynamic"` の実行は、毎回まったく同じ数値にはなりません。

### 何もしないモード（`--policy idle`）

4.1〜4.4節のスクリプトでは、`--policy idle` で機械がフィールドに出てきて何もしない場面になります（既定は `--policy demo` で、デモの動き）。場面の配置（山・機械の初期姿勢・カメラ）はデモと同じで（`run_fleet.py` のダンプの位置だけは違う、下記）、上位の制御だけが `coaria.policies.idle` に替わります。

- 走行は 0、作業機の関節は初期姿勢のまま（指令の角速度 0）。ホイールローダーの屈曲は最初の観測の角度を保つ。
- `kinematic` は姿勢がそのまま変わらない。`dynamic` は関節の PD の目標が初期姿勢のまま残るので、機械自身の制御で姿勢を保つ（腕は落ちない。PD の定常偏差の分だけ少し下がりうる）。車体は接地して落ち着くだけで、走らない。`--no-scenery` で 10 s ずつ 1 回測った値（`log.csv` の最初の行からの最大の変化）: 作業機の関節は 5 機種とも 0.0011 rad 以下。車体の水平の位置は、`cad_wl` だけが出現の直後の接地で約 2 cm 後ろへ動いて 2 s ほどで止まり、ほかの機種は 0.3 mm 以下。動力学的なダンプはサスペンションが縮んで約 1.3 cm 沈む。
- 段階は常に `idle` で、`done` にならないので `--seconds` の間ずっと動く。`--seconds` の既定は 30 s。
- `run_truck_loading.py` のローダーはトラックの脇のスタート位置に止まり、`run_fleet.py` ではダンプ 2 台が最初から積込み位置に停まっていて、出発しない。
- カメラ（`--cameras`）、`--viewer`、`--realtime` はデモと同じように使える（`run_fleet.py` には `--viewer` と `--realtime` がない。センサーは上位の制御に関係しないので、そのまま描画される）。`report.json`・`log.csv` も書き、`report.json` の `policy` が `idle` になる。デモの量（積んだ量など）は 0 のまま。

```bash
# バックホウを出して眺める（対話ウィンドウ、実時間）
PYTHONPATH=src python scripts/run_site.py --machine cad_backhoe --policy idle --viewer --realtime
# 剛体のバックホウが姿勢を保つか（60 s、カメラ 2 つ）
PYTHONPATH=src python scripts/run_site.py --machine cad_backhoe --motion dynamic --policy idle --seconds 60 --cameras side,ego
# ホイールローダー（掘削の場面）、ダンプ積込みの場面
PYTHONPATH=src python scripts/run_dig.py --machine cad_wl --policy idle --viewer --realtime
PYTHONPATH=src python scripts/run_truck_loading.py --policy idle --cameras truck_side,overview
# 複数台（4 台とも止まったまま）
PYTHONPATH=src python scripts/run_fleet.py --policy idle --cameras overview,aerial
```

外から指令を与えたいときは ROS 2 のブリッジ（外部の指令を待つ、[ros2.ja.md](ros2.ja.md)）を使います。`--policy idle` は ROS 2 なしで場面だけを出すためのものです。

### 4.1 `run_dig.py`（ホイールローダーの掘削）

```bash
# 画面なし（最速）
PYTHONPATH=src python scripts/run_dig.py --machine cad_wl --material soil
# 4視点の動画、実物に近い見た目
PYTHONPATH=src python scripts/run_dig.py --cameras side,front,chase,closeup --quality balanced
```

- 結果は `outputs/dig/<machine>_<material>[_<tag>]/` に出ます（9.1節）。最後に `report.json` の一部（`rtf`、`step_wall_ms`、`overrun_fraction`、`max_load_kg` など。9.2節）を表示します。
- カメラを付けると、`dig_grid.mp4` が並べた動画、`dig_<視点>.mp4` がカメラごとの動画です。カメラが多いほど遅くなります（実測値は [rtf_matrix.ja.md](rtf_matrix.ja.md)）。
- `--viewer` は Genesis のウィンドウを開きます（WSL2 では WSLg が要る）。ウィンドウは眺めるためのもので、RTF は下がります。`--realtime` は、シミュレーションが壁時計より速く進まないように待ちを入れます。

| オプション | 既定 | 説明 |
|---|---|---|
| `--machine` | `cad_wl` | `cad_wl`（assets/models）。ローカルマニフェストに登録した手元の機械モデル（2.4）と、`COARIA_MACHINE_PATH` / `--machine-file` のホイールローダーの機械パッケージ（[extending/tutorial_own_machine.ja.md](extending/tutorial_own_machine.ja.md)）も |
| `--machine-file` | なし | 機械パッケージ（`coaria_machine.toml` かそのフォルダ）を `COARIA_MACHINE_PATH` より先に登録する（くり返し可） |
| `--material` | `soil` | `soil`、`crushed_stone`、`coarse_rock`（6章） |
| `--policy` | `demo` | `demo`（掘削のデモ）、`idle`（何もしない、4章の「何もしないモード」） |
| `--seconds` | 40（`--policy idle` では 30） | シミュレーション時間 |
| `--cameras` | なし | カンマ区切り: `side,front,chase,closeup,overview,cab,ego`（`ego` は機械に固定した前向きのカメラ、5.1節） |
| `--res` | `640x360` | カメラの解像度（出力画像の大きさ） |
| `--camera-hz` | 20 | 描画の周期 |
| `--render` | `deferred`（`--viewer` では `sync`） | `deferred`（読み戻しを遅らせる: `step()` の呼び出し（制御ステップ）の中で描画し、読み戻しは次のカメラ周期）、`sync`（`step()` の呼び出しの中で描画して読む）、`async`（別プロセス、前のフレームを待つ）、`async-drop`（別プロセス、忙しければ飛ばす）。5.3節 |
| `--renderer` | `rasterizer` | 描画の方式: `rasterizer`（実時間、5.4節）/ `raytracer`（レイトレーサー、オフライン、5.5節）/ `nyx`（実験的、[architecture.ja.md §8.5](architecture.ja.md#85-nyx実験的)） |
| `--quality` | `fast`（rasterizer）、`camera`（raytracer）、`balanced`（nyx） | 見た目: `fast` / `balanced` / `camera`（5.4節）。レイトレーサーは `camera` だけ、nyx は `balanced` と `camera` |
| `--quality-set` | なし | 描画の設定の個別の上書き（例 `supersample=1,sky_haze=0`） |
| `--randomize-camera` | なし | 画像の後処理のパラメータを、カメラごとに範囲から引く（シードで再現）。画像の見た目だけを変え、カメラの姿勢と画角は変えない |
| `--no-shadow` | なし | 影の描画を切る（どのプリセットでも） |
| `--no-scenery` | なし | 採石場などの背景を出さない |
| `--plant` | `cad` | 床の脇の設備: `cad`（assets/models のベルトコンベヤ＋ホッパー）、`field`（フィールドの設備） |
| `--field` | `pit` | 背景のフィールド: `pit`（鉱山タイプの採石場、段々の壁）、`river`（河川跡の砂利採取場）。6.5節 |
| `--viewer` | なし | 対話ウィンドウで見る |
| `--realtime` | なし | 実時間に合わせて待つ |
| `--no-dump` | なし | 放土しない（掘るだけ） |
| `--no-wheel-support` | なし | 車輪の下の地形の支持（T0 の高さに合わせた支持板）を切る |
| `--grains` | 自動 | 剛体粒プールの数。自動 = `GrainSpec` を持つ全材料で 60（`--granular` のときは 0）。`--grains 0` で高さ場（T0）だけ |
| `--grain-cohesion` | 1.0 | 材料の粒の結合（粘着と粘性減衰）の倍率（soil だけが 0 でない）。0 で乾いた粒 |
| `--show-parked-grains` | なし | 待機中の粒も描画する（計測用） |
| `--device` | `cpu` | Genesis のバックエンド（`gpu` は 2.3節） |
| `--substeps` | 2 | 物理の 1 刻みの substeps |
| `--log-contacts` | なし | 剛体の接触数を記録する（計測用） |
| `--motion` | `dynamic` | 機械の運動モデル: `dynamic`（Genesis の剛体）、`kinematic`（同じ指令から姿勢を直接決める、地形の反力は返さない）。4章の表 |
| `--resistance` | `auto` | 掘削抵抗のモデル: `auto`、`simple`、`wedge`（道具の前の土のくさび。土の値は未校正）。`auto` は、`wedge` の力が機械に加わる設定なら `wedge`、それ以外なら `simple`。`wedge` の力は、運動学的な型では記録するだけ。動力学的な型では `cad_wl`、`cad_backhoe`、`cad_backhoe20`、`cad_dozer` で使え、力を機械に加える。`wedge` では、`log.csv` に力の内訳が加わる（9.6節） |
| `--relaxation` | `isotropic` | 安息角より急な斜面の崩れ方: `isotropic`、`axis`。`isotropic` では、どの向きでも同じ角度になる。`axis` では、格子に対して斜めの斜面が急なまま残ることがある（[algorithms.ja.md](algorithms.ja.md) §1.8）。荷台の荷にも効く |
| `--pile-soil`、`--swell`、`--firm-cohesion`、`--firm-angle` | `loose`、材料の値 | `--pile-soil firm`: 山を、まだ掘られていない固い土にする。ほかの 3 つはその値（6.6節） |
| `--ground-grip` | `fixed` | `soil`: 車輪と履帯の摩擦を、その下の土で決める。ゆるい土では小さい（6.8節） |
| `--actuators` | なし | 指令への応答: `none`、`むだ時間,時定数`（s）、`.toml` ファイルのどれか（4.6節） |
| `--cell` | 場面の既定 | T0 の高さ場の格子（m）。既定は 0.1 m。粗いほど掘る・崩す・描く格子が減って速くなり、地形の見た目と掘り跡は粗くなる（GALLERY.md の「T0 の格子の大きさ」）。試したのは 0.1・0.2・0.3 m |
| `--no-plots` | なし | グラフを作らない |
| `--out`, `--tag` | `outputs/dig`、なし | 出力先は `<out>/<machine>_<material>[_<tag>]/` |

非推奨の別名（0.4.x の間）: `--model`（= `--machine`。`run_truck_loading.py`、`measure_machine_response.py`、`granular_probe_wl.py` も同じ）。

粒子（実験）のオプション（`--granular`、`--granular-*`、`--particle-budget`）は [granular_entities.ja.md](granular_entities.ja.md) にあります。

### 4.2 `run_truck_loading.py`（ダンプトラックへの積込み）

ホイールローダーが砕石の山を掬い、ダンプトラックの荷台へ横から積み込みます（Vシェイプ積込み、2杯）。トラックの既定は CAD モデルの `cad_truck` です。

```bash
PYTHONPATH=src python scripts/run_truck_loading.py --machine cad_wl \
    --cameras truck_side,bed,chase,overview
# 粗い岩（剛体粒プールは既定で60個。120個なら --grains 120、なしなら --grains 0）
PYTHONPATH=src python scripts/run_truck_loading.py --material coarse_rock
```

`run_dig.py` との違い:

| オプション | 既定 | 説明 |
|---|---|---|
| `--truck` | `cad_truck` | `cad_truck`（assets/models）。`COARIA_MACHINE_PATH` / `--machine-file` のダンプトラックの機械パッケージも |
| `--material` | `crushed_stone` | |
| `--passes` | 2 | 荷台に入れる回数 |
| `--policy` | `demo` | `demo`（積込みのデモ）、`idle`（スタート位置で何もしない） |
| `--seconds` | 160（`--policy idle` では 30） | 上限 |
| `--cameras` | なし | 固定の `truck_side`、`bed`、`overview` と、`side,front,chase,closeup,cab,ego` |
| `--motion` | `dynamic` | `run_dig.py` と同じ。`kinematic` では推測航法のヨーレートの補正 `yaw_rate_scale` を 1.0（滑りなし、fleet と同じ）にする |
| `--resistance` | `auto` | `run_dig.py` と同じ。このスクリプトは掘削の力を記録しない |
| `--relaxation` | `isotropic` | 安息角より急な斜面の崩れ方: `isotropic`、`axis`。`isotropic` では、どの向きでも同じ角度になる。`axis` では、格子に対して斜めの斜面が急なまま残ることがある（[algorithms.ja.md](algorithms.ja.md) §1.8）。荷台の荷にも効く |
| `--pile-soil`、`--swell`、`--firm-cohesion`、`--firm-angle` | `loose`、材料の値 | `--pile-soil firm`: 山を、まだ掘られていない固い土にする。ほかの 3 つはその値（6.6節） |
| `--ground-grip` | `fixed` | `soil`: 車輪と履帯の摩擦を、その下の土で決める。ゆるい土では小さい（6.8節） |
| `--actuators` | なし | 指令への応答: `none`、`むだ時間,時定数`（s）、`.toml` ファイルのどれか（4.6節） |
| `--cell` | 場面の既定 | T0 の高さ場の格子（m）。既定は 0.1 m。粗いほど掘る・崩す・描く格子が減って速くなり、地形の見た目と掘り跡は粗くなる（GALLERY.md の「T0 の格子の大きさ」）。試したのは 0.1・0.2・0.3 m |
| `--no-truck-walls` | なし | 荷台の 4 枚の壁を衝突形状として置かない（9.2節の `truck_wall_colliders`、[contacts.ja.md](contacts.ja.md)） |
| `--out` | `outputs/truck` | |

`--no-dump`、`--no-wheel-support`、`--device`、`--substeps`、`--log-contacts`、`--show-parked-grains`、`--no-plots`、粒子（実験）のオプションはありません。描画の設定（`--renderer`、`--quality` など）と描画（`--render`、`--camera-hz`）のオプションは同じです。

作業の流れ（各段階のコードと、次の段階へ進む条件は [demo_motion.ja.md](demo_motion.ja.md)）:

```text
approach（山へ前進）→ crowd → curl（巻き込み）→ reverse_turn（後退しながら屈折）
   → to_truck（トラックへ前進、ブーム上げ）→ dump（荷台へ放出）→ back_off（後退）
   → return_turn → prepare_dig → ……を2回 → park → done
```

| トラックへ向かう | 荷台へダンプ |
|---|---|
| ![](images/truck_to_truck_cad_wl.jpg) | ![](images/truck_dump_cad_wl.jpg) |

- 出力は `outputs/truck/<machine>_<material>[_<tag>]/` に出ます。中身は `load_grid.mp4`、`load_<視点>.mp4`、`frame_<工程>.png`、`plot_truck.png`、`config.toml`、`report.json`、`log.csv`、`truck_bed_final.npy`（荷台の積荷の高さ）です。
- `report.json` のトラック用の主な項目（ほかの項目は 9.2節）:
  - `truck_load_m3` / `truck_load_kg`: 荷台の積載量。
  - `truck_load_fraction_of_nominal`: 公称積載量に対する割合。
  - `side_spill_m3`: トラックの横にこぼれた量。
  - `min_bucket_clearance_over_bed_m`: 荷台の上でのバケット下端と縁の最小のすき間。
  - `dumps`: 各回の推測航法の誤差と、刃先の位置（トラック座標）。
- トラックは動きません（固定した衝突形状）。ホイールローダーは自分の位置を、車速と屈折角からの推測航法で求めます（真値は使いません）。トラックの位置は既知としています。積載量は未校正の値です。

### 4.3 `run_site.py`（cad_backhoe・cad_backhoe20・cad_dozer・cad_truck）

```bash
# バックホウ: 砕石の山を3回掘って横に放土する
PYTHONPATH=src python scripts/run_site.py --machine cad_backhoe --cameras side,chase,closeup,front
# ブルドーザー: 砕石の畝を2回押し出す
PYTHONPATH=src python scripts/run_site.py --machine cad_dozer --cameras side,chase,closeup,front
# ダンプトラック: コンベヤの下で積込み → 運搬 → ダンプ
PYTHONPATH=src python scripts/run_site.py --machine cad_truck --cameras side,front,chase,overview
```

出力は `outputs/site/<machine>[_<tag>]/` に出ます。中身は `site_grid.mp4`、`site_<視点>.mp4`、`frame_<工程>.png`、`plot_site.png`、`config.toml`、`report.json`、`log.csv` です。

| オプション | 既定 | 説明 |
|---|---|---|
| `--machine` | `cad_backhoe` | `cad_backhoe`（バックホウ）、`cad_backhoe20`（20 t 級のバックホウ）、`cad_dozer`（ブルドーザー）、`cad_truck`（ダンプ）。assets/models の CAD モデル。`COARIA_MACHINE_PATH` / `--machine-file` の機械パッケージの名前も |
| `--material` | `crushed_stone` | `soil`、`crushed_stone`、`coarse_rock`（6章）。`coarse_rock` は `--granular mpm` と組み合わせられない |
| `--cycles` | 3 | バックホウの掘削回数。ブルドーザーで地面を削るときは層の数（6.7節。2 まで） |
| `--policy` | `demo` | `demo`（作業のデモ）、`idle`（何もしない、4章の「何もしないモード」） |
| `--seconds` | 180（`--motion kinematic` では 90、`--policy idle` では 30） | |
| `--cameras` | なし | `side,front,chase,closeup,overview,cab,orbit,ego` |
| `--motion` | `dynamic` | 機械の運動モデル。`dynamic`、`kinematic`（4章の表の下）。`--granular mpm`・`--granular-config` と併用できる（4章の表の下） |
| `--resistance` | `auto` | 掘削抵抗のモデル: `auto`、`simple`、`wedge`（道具の前の土のくさび。土の値は未校正）。`auto` は、`wedge` の力が機械に加わる設定なら `wedge`、それ以外なら `simple`。`wedge` の力は、運動学的な型では記録するだけ。動力学的な型では `cad_wl`、`cad_backhoe`、`cad_backhoe20`、`cad_dozer` で使え、力を機械に加える。`cad_dozer` の動力学的な型の `wedge` は、GPU では遅い。`--device cpu`（既定）を使う。`wedge` では、`log.csv` に力の内訳が加わる（9.6節） |
| `--relaxation` | `isotropic` | 安息角より急な斜面の崩れ方: `isotropic`、`axis`。`isotropic` では、どの向きでも同じ角度になる。`axis` では、格子に対して斜めの斜面が急なまま残ることがある（[algorithms.ja.md](algorithms.ja.md) §1.8）。荷台の荷にも効く（傾けている間を除く） |
| `--pile-soil`、`--swell`、`--firm-cohesion`、`--firm-angle` | `loose`、材料の値 | `--pile-soil firm`: 山を、まだ掘られていない固い土にする。ほかの 3 つはその値（6.6節） |
| `--ground-grip` | `fixed` | `soil`: 車輪と履帯の摩擦を、その下の土で決める。ゆるい土では小さい（6.8節） |
| `--dig-area`、`--ground-soil` | なし、`firm` | `--dig-area X Y LENGTH WIDTH DEPTH`: 平らな地面のうち、バックホウが掘れる範囲（m）。山の代わりに、そこに溝を掘る。`--ground-soil` は `firm` か `loose`（6.7節） |
| `--pit-entry`、`--dig-ramp` | なし | 機械が `--dig-area` の中へ下りる。`--dig-ramp RATIO` を付けると、始めから斜路のある穴になる（6.7節） |
| `--track-support` | `surface` | `--pit-entry` と一緒に使う。`firm` にすると、履帯がゆるい土を固い土まで踏み込む（6.7節） |
| `--actuators` | なし | 指令への応答: `none`、`むだ時間,時定数`（s）、`.toml` ファイルのどれか（4.6節） |
| `--grains`, `--grain-cohesion` | 自動、1.0 | 剛体粒プール。自動 = 材料に粒の設定があり `--granular` が `t0` のとき 60、ほかは 0。`--grains 0` で高さ場（T0）だけ |
| `--cell` | 場面の既定 | T0 の高さ場の格子（m）。既定は 0.1 m。粗いほど掘る・崩す・描く格子が減って速くなり、地形の見た目と掘り跡は粗くなる（GALLERY.md の「T0 の格子の大きさ」）。試したのは 0.1・0.2・0.3 m |
| `--device` | `cpu` | Genesis のバックエンド。粒子（`--granular mpm`）には `gpu` が要る |
| `--render` | `deferred`（`--viewer` では `sync`） | `sync`・`deferred`（5.3節） |
| `--res`, `--camera-hz`, `--realtime`, `--viewer`, `--no-scenery`, `--field`, `--no-shadow`, `--machine-file`, `--out`, `--tag` | | `run_dig.py` と同じ |

描画の設定のオプション（`--renderer`、`--quality`、`--quality-set`、`--randomize-camera`）も使えます。粒子（実験）のオプション（`--granular`、`--granular-*`、`--particle-budget`）は [granular_entities.ja.md](granular_entities.ja.md) §2.2 にあります（MPM の場面があるのは `cad_backhoe`・`cad_dozer`・`cad_truck` だけで、`cad_backhoe20` にはありません）。

機械ごとの作業の流れ（各段階のコードと、次の段階へ進む条件は [demo_motion.ja.md](demo_motion.ja.md)）:

```text
バックホウ:     to_dig → penetrate → dig（引き寄せ）→ curl → swing_dump → dump → ……を3回 → home → done
ブルドーザー:   lower（ブレード）→ push → raise → reverse → ……を2回 → done
ダンプトラック: approach（コンベヤへ）→ load（コンベヤON、ゆっくり前進）→ settle → haul → tip → lower → drive_off → done
```

ドーザーのブレードの前の砕石は、地形（高さ場）のまま進行方向へ押し出されます。安息角の押土（ブレードの前に押される土）になり、押土が大きくなるとブレードの両端から左右にこぼれて畝になります。

### 4.4 `run_fleet.py`（複数台の連携）

```bash
# 画面なし
PYTHONPATH=src python scripts/run_fleet.py
# 4視点
PYTHONPATH=src python scripts/run_fleet.py --cameras overview,excavator,loader,follow_b
```

| オプション | 既定 | 説明 |
|---|---|---|
| `--models` | `cad` | `cad`（assets/models のバックホウ・ホイールローダー・ダンプ 2 台・ベルトコンベヤ）だけ |
| `--cameras` | なし | 固定 `overview,excavator,loader,aerial,top`、ダンプ追従 `follow_a,follow_b`、機械に固定した前向きのカメラ `ego_excavator,ego_loader,ego_truck_a,ego_truck_b`（5.1節） |
| `--policy` | `demo` | `demo`（積込みのデモ）、`idle`（4 台とも何もしない。ダンプは最初から積込み位置に停まる） |
| `--seconds` | 150（`--policy idle` では 30） | 上限。両方のダンプが去ったら終わる（`idle` では最後まで動く） |
| `--cycles` | 6 | バックホウがダンプAに入れる回数 |
| `--passes` | 2 | ホイールローダーがダンプBに入れる回数 |
| `--motion` | `dynamic` | バックホウとホイールローダーの運動モデル。4章の表の下。`--granular-config` と併用できる |
| `--resistance` | `auto` | バックホウとホイールローダーの掘削抵抗のモデル: `auto`、`simple`、`wedge`。`auto` は、`wedge` の力が機械に加わる設定なら `wedge`、それ以外なら `simple`。`wedge` の力は、運動学的な型では記録するだけ。動力学的な型では 2 台に加える。粒子の道具 `region` とは組み合わせられない（`auto` は `simple` になる）。`--telemetry` を付けると、`telemetry.csv` に力の内訳（`exc_R_*`、`wl_R_*`）も入る |
| `--relaxation` | `isotropic` | 安息角より急な斜面の崩れ方: `isotropic`、`axis`。`isotropic` では、どの向きでも同じ角度になる。`axis` では、格子に対して斜めの斜面が急なまま残ることがある（[algorithms.ja.md](algorithms.ja.md) §1.8）。荷台の荷にも効く |
| `--pile-soil`、`--swell`、`--firm-cohesion`、`--firm-angle` | `loose`、材料の値 | `--pile-soil firm`: 山を、まだ掘られていない固い土にする。ほかの 3 つはその値（6.6節） |
| `--ground-grip` | `fixed` | `soil`: 車輪と履帯の摩擦を、その下の土で決める。ゆるい土では小さい（6.8節） |
| `--actuators` | なし | 指令への応答: `none`、`むだ時間,時定数`（s）、`.toml` ファイルのどれか（4.6節） |
| `--cell` | 場面の既定 | T0 の高さ場の格子（m）。既定は 0.2 m（`FleetConfig.cell`）。粗いほど掘る・崩す・描く格子が減って速くなり、地形の見た目と掘り跡は粗くなる（GALLERY.md の「T0 の格子の大きさ」）。試したのは 0.1・0.2・0.3 m |
| `--material` | `crushed_stone` | 地形の材料（6章） |
| `--grains`, `--grain-cohesion` | 自動、1.0 | `run_dig.py` と同じ（剛体粒プール） |
| `--device` | `cpu` | Genesis のバックエンド。`--granular-config` には `gpu` が要る |
| `--granular-config`, `--granular-substeps` | なし、5 | 粒子（実験）の機械ごとの設定（[granular_entities.ja.md](granular_entities.ja.md) §2.2、§2.3） |
| `--telemetry` | なし | `telemetry.csv` に制御周期ごとの値を書く（`coaria.backends.fleet_telemetry`）: 関節角、バケットの反力（T0 地形で計算した値。運動学的な型の機械には加えない）、積載量、ダンプの状態、1ステップの時間の内訳。`scripts/make_fleet_telemetry_video.py <出力ディレクトリ> --view excavator` で動画に重ねる（`telemetry_<視点>.mp4`、[demo_motion.ja.md](demo_motion.ja.md) §6.1） |
| `--no-truck-genesis` | なし | `--telemetry` で、ダンプの値を Genesis から読まない（その列は NaN） |
| `--stream-video` | なし | カメラの画像をメモリに溜めず、実行中に動画へ書く。`fleet_grid.mp4` は作らない |
| `--render` | `deferred` | `sync`・`deferred`（5.3節） |
| `--renderer`, `--quality`, `--quality-set`, `--randomize-camera`, `--res`, `--no-scenery`, `--field`, `--no-shadow`, `--out`, `--tag` | | 上と同じ |

連携のルール（配車の合図）:

- バックホウは、ダンプAが停まるまで、すくった土をバケットに保持して待つ。
- ホイールローダーは、ダンプBが停まるまで、トラックの手前で止まって待つ。
- 最後の積込みが終わると、ダンプが出発する。

ダンプトラックは剛体です。

- 6輪それぞれに上下のばね・ダンパーがある（`dump_truck.Suspension`）。
- 荷台の積荷の重さを車体に加える。
- 採石場の床・法面と衝突する。
- 積荷の重心は、荷台の積荷の形から求める。
- 法面などで3秒に0.5 m 進めなければ、「blocked」として止まる。

バックホウとホイールローダーも、既定では剛体として動きます（`--models cad` だけ。4章の表の下）。`--motion kinematic` では運動学的な型で、衝突しません。

出力は `outputs/fleet/`（`--tag` があればその下のフォルダ）に出ます。中身は `fleet_grid.mp4`、`fleet_<視点>.mp4`、`frame_<時刻>s.png`、`config.toml`、`report.json`（ダンプごとの積載量、出発時刻、体積の収支）、`log.csv` です。

### 4.5 `run_scene.py`（好きな機械を好きな場所に置く）

機械、初期の位置と向き、山は、`layout = "free"` の設定ファイルに書きます。

```bash
PYTHONPATH=src python scripts/simulate.py configs/sim/free_scene.toml
# カメラ 2 台: ある機械の後ろからと、別の機械の車載カメラ
PYTHONPATH=src python scripts/simulate.py configs/sim/free_scene.toml --cameras follow_loader_1,ego_digger_1
# 対話ウィンドウ
PYTHONPATH=src python scripts/simulate.py configs/sim/free_scene.toml --viewer --realtime
```

同じモデルを何台でも置けます。機械の名前が宛先になります。指令、フィードバック、カメラ名、レポートは、この名前を使います。

`--policy sample`（既定）は、すべての関節と走行をゆっくり往復させるだけで、作業はしません。`--policy trench` は、溝を掘ってダンプトラックに積みます。`--policy pit` は、穴の中を通り抜けます。`--policy strip` は、ホイールローダーで平らな地面を薄く削ります（どれも 6.7節）。ほかの作業をさせるには、自分のプログラムから指令を送ります。Python の例:

```python
from coaria.backends.genesis_site import Pile
from coaria.backends.machine_scene import MachineEntry, MachineScene, MachineSceneConfig

scene = MachineScene(MachineSceneConfig(
    machines=(MachineEntry("loader_1", "cad_wl", (0.0, 0.0, 0.0)),       # x, y [m]、ヨー [rad]
              MachineEntry("digger_1", "cad_backhoe", (2.0, 8.0, 0.0))),
    piles=(Pile((8.0, 0.0), radius=2.0, height=1.1),)))
scene.connect()
obs = scene.reset()                              # {名前: Observation}
digger = scene.machines["digger_1"]
for k in range(100):
    st = obs["digger_1"].stamp
    digger.send_command(digger.schema.command(   # 書かなかった入力は 0
        st, st.ns + 100_000_000, k, boom_joint=-0.2))
    obs = scene.step(5)                          # 10 ms の tick を 5 回
print(digger.schema.named(obs["digger_1"].machine.values, outputs=True))
```

- どの機械も、関節ごとの指令を受けます。作業機の各関節と、左右の履帯または各車輪の速さです。名前と上限は `schema.inputs` にあります。ホイールローダーも同じで、ここでは 4 つの値の `Action` は受けません。
- 機械は、既定では動力学的な型（Genesis の剛体）で動きます。駆動する力には上限があり、土の反力も受けます。動力学的な型の機械どうしは、ぶつかると押し合います。
- `--motion kinematic` か、ファイルの機械ごとの `motion` で、運動学的な型も選べます。1 つの場面に両方を混ぜられます。運動学的な型の機械は衝突の形を持たないので、どの機械ともすり抜けます。
- 0.15 m より近づいた組は、レポートの `machine_contacts` に出ます。ぶつからないように動かすのは、上位の制御の仕事です。
- ホイールローダーに返す土の反力は、動きを妨げる向きの成分だけです。`wedge` では、どのスクリプトでも同じです。`simple` では、`run_dig.py` と `run_truck_loading.py` だけが、押し戻す向きの成分も返します。
- 動力学的な型の `cad_dozer` がいる場面で `wedge` を使うと、場面全体が Genesis の楕円の摩擦円錐を使います。
- カメラやビューアを付けても、機械の動きは変わりません。
- すべての機械が同じ地形で作業します。
- どの機械の道具からこぼれた土も、ダンプトラックの荷台の上なら荷台に載ります。荷は荷台と一緒に動き、一緒に傾きます。荷台を傾けると後ろへ滑り、後ろの縁から流れ出します。滑り始める傾きは、材料と鋼の摩擦角くらいです（22〜28 度。後ろ端まで届いている荷や高い山は、一部がもっと早く出始めます）。あおりより高く盛れた分は横の地面に落ちます。動力学的な型のトラックには、荷の質量がかかります。道具は荷台の荷をすり抜けます。`ground_truth()` とレポートでは、荷台の土量がトラックの積荷として出ます。
- `--grains N` か、ファイルの `grains` で、すべての機械が共有する剛体粒を足せます（6.3節）。粒は、バケットとブレードが削った分、バケットがこぼした分、傾けた荷台が流した分から出ます。止まると、地形、バケット、荷台のどれかに戻ります。既定は 0 個です。作業中の 4 台では、60 個で RTF が 1.3 から 0.95 に下がりました（動力学的な型、カメラなし、10 s、2 回の平均、2026-12-27）。
- 運動学的な型の機械で粒が当たるのは、バケットとブレードだけです。車体と荷台はすり抜けます。種類 `custom` の機械からは粒が出ません。
- 山か機械の一部が地形の外にある、機械が山の上に立っている、機械どうしが重なっている、のどれかなら、理由を表示して、始める前に止まります。
- 機械ごとに LiDAR とセンサーセットを付けられます（下の「機械のセンサー」）。
- ここでは使えないもの: 粒子、深度画像。ROS 2 では場面のブリッジ（[ros2.ja.md](ros2.ja.md) §20）を使います。

| オプション | 既定 | 説明 |
|---|---|---|
| `--policy` | `sample` | `sample`、`trench`（溝を掘って、横のダンプトラックに積む。6.7節）、`pit`（穴の中を通り抜ける。6.7節）、`strip`（ホイールローダーで平らな地面を薄く削る。6.7節）、`idle`（どの機械も動かない） |
| `--motion` | `dynamic` | ファイルに `motion` を書いていない機械の運動モデル: `dynamic`、`kinematic` |
| `--seconds` | 20（`--policy idle` では 30、`--policy trench`、`pit`、`strip` では 200） | 実行の長さ。`trench`、`pit`、`strip` は、済めばそこで終わる |
| `--grains` | 0 | すべての機械が共有する剛体粒の数（6.3節） |
| `--cameras` | なし | `overview`・`top`（固定）、`follow_<名前>`（機械の後ろから）、`ego_<名前>`（機械に固定、5.1節） |
| `--lidar-hz` | 10 | LiDAR の 1 秒あたりのスキャン数。10 まで |
| `--lidar-pattern` | `generic16` | `generic16`、`generic32` |
| `--lidar-fields` | `xyzi` | `xyzi`。`xyzirt` は ring と time も付ける |
| `--lidar-objects` | `off` | 地形のほかに LiDAR に写すもの: `off`、`scene`（ほかの機械、荷台の荷、粒）、`all`（自分の機械も） |
| `--resistance`, `--relaxation` | `auto`、`isotropic` | `run_site.py` と同じ（4.3節）。`auto` は、動力学的な型で道具のある機械がすべて `wedge` に対応していれば `wedge`、それ以外なら `simple`。`--resistance wedge` は、道具のあるすべての機械に効く。対応しないモデルがあれば、理由を表示して止まる |
| `--pile-soil`、`--swell`、`--firm-cohesion`、`--firm-angle` | `loose`、材料の値 | ファイルに `soil` を書いていない山の土と、固い土の値（6.6節） |
| `--ground-grip` | `fixed` | `soil`: 車輪と履帯の摩擦を、その下の土で決める。ゆるい土では小さい（6.8節） |
| `--dig-area`、`--ground-soil` | なし、`firm` | 平らな地面のうち、掘れる範囲と、その土（6.7節） |
| `--pit-entry`、`--dig-ramp` | なし | 機械が `--dig-area` の中へ下りる。`--dig-ramp RATIO` を付けると、始めから斜路のある穴になる（6.7節） |
| `--track-support` | `surface` | `--pit-entry` と一緒に使う。`firm` にすると、履帯がゆるい土を固い土まで踏み込む（6.7節） |
| `--actuators` | なし | 指令への応答。すべての機械に効く（4.6節）。機械ごとの値は、ファイルの `actuators` に書く |
| `--viewer`, `--realtime` | なし | 対話ウィンドウ。実時間より速く進めない |
| `--render` | `deferred`（`--viewer` では `sync`） | `sync`・`deferred`（5.3節） |
| `--material`, `--cell`, `--field`, `--no-scenery`, `--res`, `--camera-hz`, `--renderer`, `--quality`, `--quality-set`, `--randomize-camera`, `--machine-file`, `--out`, `--tag` | | 上と同じ。`--cell` は 0.2 m。`--camera-hz` は 20 を割り切る値だけ。`--machine` と `--truck` は使えない（機械はファイルに書く） |

1〜4 台（`cad_wl`、`cad_backhoe`、`cad_dozer`、`cad_backhoe`）のすべての関節と走行を動かしたときの RTF です。山は 3 つ、長さは 20 s、計測は各 1 回です（動力学的な型は 2026-12-27、運動学的な型は 2026-12-26。カメラは 640x360、`fast`、`deferred`。計算機は [rtf_matrix.ja.md](rtf_matrix.ja.md)）。

| 台数 | 動力学的、カメラなし | 動力学的、`overview` | 運動学的、カメラなし | 運動学的、`overview` |
|---|---|---|---|---|
| 1 | 3.55 | 2.07 | 20.6 | 5.0 |
| 2 | 2.42 | 1.56 | 10.3 | 3.1 |
| 3 | 1.96 | 1.29 | 7.5 | 2.7 |
| 4 | 1.57 | 1.10 | 5.0 | 2.1 |

出力は `outputs/scene/`（`--tag` があればその下のフォルダ）に出ます。中身は `scene_<カメラ>.mp4`、`frame_last_<カメラ>.png`、`config.toml`、`report.json`（機械の名前ごとに、初めと終わりの位置と向き、走った距離、道具の中の量、フィードバック。ほかに体積の収支、`machine_contacts`、`sensors` にセンサーごとの出力の数）、`log.csv` です。

**機械のセンサー。** ファイルの機械ごとに書きます。

```toml
[[machines]]
name = "loader_1"
model = "cad_wl"
pose = { x = 0.0, y = 0.0 }
lidars = ["roof", "rear"]
sensor_suite = "cad_wl_basic/0.1"   # GNSS、IMU、エンコーダ

[lidar]                             # 場面のすべての LiDAR に効く
hz = 10
objects = "scene"
```

Python では、`MachineEntry(lidars=..., sensor_suite=...)` と `MachineSceneConfig(lidar_hz=..., lidar_objects=...)` が同じ設定です。値は `obs["loader_1"].sensors` に `SensorFrame` で入ります。

```python
obs = scene.step(5)
for f in obs["loader_1"].sensors:
    print(f.name, f.stamp.ns, f.encoding)    # camera_ego, imu_rear, lidar_roof, ...
```

- 取付位置 `roof` はどのモデルにもあります。`cad_wl` には `rear` もあります。機械パッケージでは、`[lidars.<名前>]` に書いたものが使えます。
- 1 回の観測には、前の観測のあとにその機械のセンサーが出した値が入ります。次の `step` や `observe` には、もう入りません。
- `stamp` は測った時刻です。GNSS のように遅れのあるセンサーの値は、`stamp` より後に届きます。
- センサーセットを付けた機械では、`Observation.state` は空です。上位の制御に渡るのはセンサーの値とフィードバックで、正確な位置と姿勢は渡りません。
- 機械のカメラは、カメラに `ego_<名前>` を足すと付きます。観測に入るのは最新の画像です。設定で `all_images=True` にすると、前の観測のあとの画像がすべて入ります。

### 4.6 指令への応答（`actuators`）

`actuators` は、指令から動き出すまでに遅れを入れます。作業の関節ごとと走行に、むだ時間、一次遅れ、指令が変わる速さの上限を付けられます。どの機械でも、どちらの運動モデルでも使えます。指定しなければ、指令は届いた tick で効きます（`none`、既定）。`configs/actuators/` に、同梱の機械ごとに、文献の値か仮の値を書いたファイルがあります。

```bash
# すべての関節と走行に、むだ時間 0.1 s と時定数 0.1 s の遅れ
PYTHONPATH=src .venv/bin/python scripts/run_dig.py --actuators 0.1,0.1
# 関節ごとの値をファイルから読む
PYTHONPATH=src .venv/bin/python scripts/run_site.py --machine cad_backhoe \
    --actuators configs/actuators/cad_backhoe.toml
```

```toml
# 自分で書くファイル（例の値）
model = "per_joint"        # 省ける
[channels]
default = { deadtime_s = 0.1, tau_s = 0.1 }
swing   = { deadtime_s = 0.2, tau_s = 0.1, rate_limit_per_s = 1.0 }
travel  = { deadtime_s = 0.1, tau_s = 0.3 }
```

`configs/actuators/` のファイルの値です（むだ時間 + 時定数、秒。運動モデルによらず同じ）。

| ファイル | 作業の関節 | 走行 |
|---|---|---|
| `cad_backhoe.toml` | boom・bucket 0.2 + 0.1、arm 0.35 + 0.1、swing 0.3 + 0.05 | 0.2 + 0.2 |
| `cad_backhoe20.toml` | boom・bucket 0.2、arm 0.35、swing 0.3（むだ時間だけ） | 0.2 + 0.2 |
| `cad_dozer.toml` | lift・tilt 0.1 + 0.1 | 0.2 + 0.3 |
| `cad_truck.toml` | vessel 0.2 + 0.1 | 0.2 + 0.3 |
| `cad_wl.toml` | boom・bucket 0.125 + 0.1、steer 0.2 + 0.1 | 0.2 + 0.3 |

- どの値にも、文献の値か仮の値かをファイルの中に書いてあります。これらの機械で測った値はありません。
- 1 つのファイルは 1 台分です。複数台の場面では、`channels` の中身を、設定ファイルのその機械の `actuators` に書きます。
- 付属のデモの動きは、この値に合わせて調整していません。使うと、バックホウは放土する場所までにこぼす土が増え、ダンプトラックでは荷台の縁からあふれる土が増えます。

設定を書く場所は 3 つあります。上にあるものが優先です。

1. `--actuators`: `none`、`むだ時間,時定数`（秒）、`.toml` ファイルのどれか。場面のすべての機械に効きます。
2. 設定ファイルの機械の `actuators`（4章）。キーは同じです: `actuators = { channels = { default = { tau_s = 0.1 } } }`
3. 機械パッケージの `[actuators]`（[machine_package_format.ja.md](extending/machine_package_format.ja.md) §11）。

| キー | 意味 |
|---|---|
| `model` | `per_joint`（1 つずつ独立に計算）、`none`、自作のクラス（`package.module:Class` か `file.py:Class`。パスはファイルからの相対） |
| `channels` | 値。関節の名前、役割（`swing`、`boom`、`arm`、`bucket`、`lift`、`tilt`、`vessel`、`steer`）、`travel`（走行）、`default` のどれかで書く。関節の名前、役割、`default` の順に探し、最初に見つかったものを使う。機械にない名前はエラー |
| `deadtime_s` | むだ時間（s）。物理の tick に丸める |
| `tau_s` | 一次遅れの時定数（s） |
| `rate_limit_per_s` | 速度やトルクの指令が 1 秒に変わる量の上限（rad/s²、N m/s）。位置の指令と走行には使えない。走り出しをなめらかにするには `travel` の `tau_s` を使う |
| `params` | 自作のクラスに渡す値 |

- **止まるときも同じだけ遅れます。** 0 の指令も期限切れも、この応答を通ります。むだ時間 0.1 s、時定数 0.1 s の関節が 0.5 rad/s で動いていると、止まるまでに約 0.1 rad 動きます。位置とトルクの指令を受ける関節は、期限が切れるとすぐにその場で止まります。
- フィードバックの `applied_inputs` は受け付けた指令で、遅れた後の値ではありません。
- ホイールローダーのレバーの指令（`control_mode="machine"`。ROS ブリッジの `cad_wl` の既定）には、応答を含む駆動モデルが別にあります。`actuators` と一緒に使うとエラーです。機械パッケージの値は、このときは使いません。
- 使った応答は、`report.json` と LeRobot 用の記録に残ります。
- 自作のクラスは、[`joint_response.py`](../src/coaria/core/joint_response.py) の `JointResponse` を継承します。`step` は物理の tick ごとに、全チャンネルの指令・位置・速度を受け取り、その tick で効く指令を返します。まとめて受け取るので、関節どうしが影響し合うモデル（1 台のポンプを分け合うなど）も書けます。手順とサンプル: [extending/actuator_models.ja.md](extending/actuator_models.ja.md)。

---

## 5. カメラと描画

### 5.1 カメラの一覧

| シナリオ | 固定 | 機械に追従 |
|---|---|---|
| ホイールローダー | `side`, `front`, `overview` | `chase`（後方）、`closeup`（バケット）、`cab`（運転席）、`ego`（機械に固定） |
| トラック積込み | 上に加えて `truck_side`, `bed` | 同上 |
| `run_site.py`（cad_backhoe・cad_backhoe20・cad_dozer・cad_truck） | `side`, `front`, `overview`, `orbit` | `chase`, `closeup`, `cab`, `ego` |
| 複数台 | `overview`, `excavator`, `loader`, `aerial`, `top` | `follow_a`, `follow_b`（ダンプの後方）、`ego_excavator`, `ego_loader`, `ego_truck_a`, `ego_truck_b` |

`ego`（複数台では `ego_*`）は、機械のフレームに固定した前向きのカメラです。実機に取り付けたカメラが見るものに相当し、上位の制御（VLA など）の入力に使う想定です。`cab` と `chase` は作業機や機械を追う視点で、機械に固定したカメラではありません。取付の位置・向きは暫定の値で、実機とは合わせていません。取付がない機械（手元の機械モデル）で指定するとエラーになります。詳しくは [algorithms.ja.md](algorithms.ja.md) の「ロボット正面カメラ」と、[interface_contract.ja.md](interface_contract.ja.md) の「ポリシー用カメラ」を見てください。

固定の視点は、`camera_fixed={"name": ((x, y, z), (lookx, looky, lookz))}` で設定から足せます（8章）。

![カメラの配置](images/cameras_topview.svg)

*上から見たカメラの配置（概略）。*

| 名前 | 動き | 向いている用途 |
|---|---|---|
| `side` | 固定 | 作業全体の流れ |
| `front` | 固定 | 斜め前からの見栄え（世界に固定した視点。ego カメラではない） |
| `chase` | 機械を後ろから追う | 運転の様子。1台だけならこれがよい |
| `closeup` | 道具を追う | バケット・ブレードと材料の様子 |
| `overview` | 固定（高所） | 現場全体 |
| `cab` | 運転席 | オペレーターの視点 |
| `orbit` | 周回 | デモ映像（`run_site.py` だけ） |
| `ego` | 機械に固定 | 上位の制御の入力（上記） |

カメラ1台ごとに描画の時間が増えます。実時間で使うなら、カメラなしか1台（640x360、`fast`）にします。4台は録画（オフライン）向けです。カメラの台数ごとの実測値は [rtf_matrix.ja.md](rtf_matrix.ja.md) にあります。

### 5.2 解像度と周期

- `--res WxH` は、上位の制御に渡る画像と動画の大きさです。`--quality camera`（ラスタライザー）では内部で2倍の解像度で描いて縮小します。出力の大きさは変わりません。
- `--camera-hz` は描画の周期です。描画しない制御周期では、前のフレームがそのまま Observation に入ります。stamp は描画した時刻です。

### 5.3 同期描画と非同期描画

| `--render` | 動き | 向いている用途 |
|---|---|---|
| `deferred`（既定） | `step()` の呼び出し（制御ステップ）の中でカメラ周期ごとに描画し、画像の読み戻しは次のカメラ周期に行う。フレームは落ちない | 既定（RTF を優先）。`run_dig.py`・`run_truck_loading.py`・`run_site.py`・`run_fleet.py`・`run_scene.py` |
| `sync` | `step()` の呼び出しの中で描画して、その場で読む | ビューアー（`--viewer` の既定）、デバッグ |
| `async` | 別プロセス（描画ワーカー）で描画する。次のカメラ周期で前のフレームを待つので、フレームは落ちない | 学習データの記録（lockstep） |
| `async-drop` | 別プロセスで描画する。ワーカーが忙しければ、そのカメラ周期は飛ばす（最新優先） | 実時間で動かす |

- `deferred` と非同期では、画像は1回分遅れて届き、取得時刻（描画を指示した時刻）が付きます。
- `deferred` は読み戻しを遅らせること（描いた画像を 1 カメラ周期あとに読み戻す）で、deferred shading（遅延シェーディング）ではありません。
- ROS ブリッジには別の `--render-mode` があり、既定は `auto` です（`async` は `auto` の非推奨の別名。[ros2.ja.md](ros2.ja.md)）。
- 既定が `deferred` なのはスクリプトだけです。API の `render_mode`（`GenesisWLConfig`・`SiteConfig`・`FleetConfig`）の既定は `sync` のままです。
- 画像の後処理も、ワーカー側で行います。

#### 実時間で動かす

1. カメラなし、または1台（640x360）にする。
2. `--realtime` を付ける（シミュレーションが壁時計より速いときに待ちを入れる）。ホイールローダー（`run_dig.py`、`run_truck_loading.py`）では `--render async-drop` も付ける（別プロセスで描画、最新優先）。`run_site.py` と `run_scene.py` は `sync` と `deferred` だけ。`run_fleet.py` に `--realtime` はないので、`report.json` の `rtf` を見る。
3. `report.json` の `overrun_fraction` と `max_behind_wall_s` を確かめる（9.2節。`run_scene.py` では `rtf_steps` と `step_ms`）。

カメラ台数・解像度ごとの実測値は [rtf_matrix.ja.md](rtf_matrix.ja.md)、遅れの原因は [realtime_performance.ja.md](realtime_performance.ja.md) にあります。

### 5.4 描画の設定: 描画の方式と見た目

描画は 2 つのオプションで決めます。`--renderer` は描画の方式で、`rasterizer`（既定、Genesis のラスタライザー、実時間）、`raytracer`（5.5節、オフライン）、`nyx`（実験的）のどれかです。`--quality` は見た目で、実物に近い見た目（カメラ風の後処理）とリアルタイム性を `fast`・`balanced`・`camera` で切り替えます。物理に基づいて光を計算するのはレイトレーサーと nyx だけで、ラスタライザーはどの見た目でも写実的（photorealistic）ではありません。物理・地形・センサーの時刻・契約は変わらず、画素と描画時間だけが変わります。

レイトレーサーの見た目は `camera` だけです。`--renderer raytracer` に `--quality fast`・`balanced` を付けると誤りで、`--quality` を省くと `camera` になります。設定ファイルとブリッジも同じ組（`renderer`、`render_quality`）を使います。非推奨の別名（契約 0.4.x の間、使うと表示が出る）: 1 語のプリセット。`--quality photo` は `--quality camera`、`--quality raytrace` は `--renderer raytracer --quality camera` です（設定の値は同じ）。

用語（ラスタライザ、レイトレーサ、OptiX、Nyx、後処理）を初めから説明したものは [rendering_basics.ja.md](rendering_basics.ja.md) にあります。

| 描画の方式 / 見た目 | 光 | 地形の色 | 内部解像度 | 画像の後処理 | 用途 |
|---|---|---|---|---|---|
| `rasterizer` / `fast`（既定） | Genesis 既定の平行光 | 詳細なし | 等倍 | なし | 大量の学習、試験、実時間 |
| `rasterizer` / `balanced` | 太陽（仰角42°、暖色）＋青みの環境光 | 詳細 | 等倍 | 露出・ホワイトバランス・周辺減光・弱いぼけ・ノイズ | 実物に近い見た目が要る学習データ |
| `rasterizer` / `camera`（非推奨の別名 `photo`） | 同上 | 詳細 | 2倍（アンチエイリアス） | 上に加えて、深度からの空とかすみ、レンズ歪み、色収差、JPEG | 見た目重視、評価用データ |
| `raytracer` / `camera`（非推奨の別名 `raytrace`） | 太陽と空を光源にする（レイトレーサー） | 詳細 | 等倍、画素ごとに `spp` 本 | `rasterizer` / `camera` と同じ（深度からの空とかすみは除く） | オフラインの画像（実時間よりずっと遅い、5.5節） |
| `nyx` / `balanced`・`camera`（実験的） | 太陽と空を光源にする（Nyx） | 詳細 | 等倍、画素ごとに 16・64 本 | 同じ品質のラスタライザと同じ（深度からの空とかすみは除く） | 実時間に近い写実的な画像。別の venv が要る（[architecture.ja.md §8.5](architecture.ja.md#85-nyx実験的)） |

「地形の詳細」は次のとおりです（表示のみ、物理・台帳は変えない）。

- 濃淡のむら。
- 斜面の色。
- くぼみの暗さ。
- 掘った・積んだ場所を暗く湿った色にする。

描画の設定・カメラの台数・解像度・描画の方式ごとの RTF は [rtf_matrix.ja.md](rtf_matrix.ja.md) §4.1 にあります（表では 2 つの `camera` の設定をセル名 `photo`・`raytrace` で呼びます）。20 Hz の予算は 50 ms です（[realtime_performance.ja.md](realtime_performance.ja.md) §2）。品質を上げるほど、収まる組み合わせは減ります。

![ラスタライザーの見た目の比較](images/render_quality_presets.jpg)

*cad_wl・土の掘削（`scripts/run_dig.py`、`--motion dynamic`（動力学的な型）、物理は CPU、剛体粒プールあり）、`side` と `chase` カメラ。上から `rasterizer / fast`、`rasterizer / balanced`、`rasterizer / camera`。作り方: `scripts/docs_figures/render_compare.py quality`。*

#### 個別の上書き（`--quality-set`）

カンマ区切りの `項目=値` で、選んだ描画の設定の一部を変えます。

| 項目 | 値 | 意味 |
|---|---|---|
| `shadow` | `0` / `1` | 影 |
| `terrain_detail` | `0` / `1` | 地形の詳細な色 |
| `supersample` | 整数（1, 2, …） | 内部解像度の倍率 |
| `sky_haze` | `0` / `1` | 深度から空とかすみを描く（深度の描画が増える） |
| `haze_distance` | m | 色の63%がかすみになる距離（既定 450） |
| `randomize` | `0` / `1` | `--randomize-camera` と同じ |
| `camera_model` | `none` / `mild` / `full` | 画像の後処理の範囲（なし／balanced 相当／camera 相当） |
| `sun` | `none` / `default` | 太陽の光（`none` は Genesis 既定の光） |

例:

```bash
# camera の見た目で、2倍描画だけやめる（速くなる）
--quality camera --quality-set supersample=1
# balanced の光と地形で、画像の後処理なし
--quality balanced --quality-set camera_model=none
# fast に太陽だけ足す
--quality fast --quality-set sun=default,terrain_detail=1
```

#### 画像の後処理とランダム化

カメラ画像の後処理（`CameraModel`、`camera_model`）は、描画の後にカメラの撮像と画像処理（ISP）をまねるものです。投影モデルではありません（内部パラメータはカメラの画角と解像度で決まります）。空とかすみはシーン側、JPEG は符号化の処理ですが、便宜上同じ流れに入れています。処理の順は次のとおりです。

1. 空・かすみ（深度を使う）
2. 縮小
3. レンズ歪み・色収差
4. ぼけ
5. 露出・ホワイトバランス・周辺減光
6. ノイズ
7. コントラストと彩度
8. 8ビット化
9. JPEG

- `--randomize-camera` を付けると、各パラメータをカメラごとに範囲から引きます（見た目だけ。カメラの姿勢と画角は変わりません）。範囲は `CameraModelRanges.mild()` / `.full()` です。
- シード（設定の `seed`）が同じなら、同じ値になります。値は `report.json` の `camera_model` に記録されます（`run_dig.py`）。
- 深度は画像に空とかすみを描くためだけに使い、Observation には入れません。
- 値はすべて仮のもので、実カメラには合わせていません。

Python からは `coaria.rendering` を直接使えます。

```python
from coaria.rendering import render_quality
from coaria.rendering.camera_model import make_camera_models
q = render_quality("balanced", randomize=True)     # 既定は renderer="rasterizer"
models = make_camera_models(q, ["front"], seed=0)
img = models["front"].process(rgb_uint8)            # (H, W, 3) uint8
# レイトレーサー: render_quality("camera", renderer="raytracer")
```

### 5.5 レイトレーサ（`--renderer raytracer`）

Genesis の RayTracer（LuisaRender によるパストレーシング、CUDA + OptiX）で描画します。柔らかい影と間接光が出ます。**オフライン用**で、実時間より遅くなります。

![レイトレーサの比較](images/raytrace_compare.jpg)

*cad_wl・土の掘削（`scripts/run_dig.py`、`--motion dynamic`（動力学的な型）、物理は CPU、剛体粒プールあり）、`side` カメラ。`rasterizer / camera`、`raytracer / camera` の spp 16 / 64 / 256、`raytracer / camera` の spp 64 のノイズ除去なし。作り方: `scripts/docs_figures/render_compare.py raytrace`。*

```bash
export COARIA_OPTIX_DIR=$THIRD_PARTY/nvidia-linux-<版>/optix   # WSL2 のとき（下の「導入」）
PYTHONPATH=src python scripts/run_dig.py --machine cad_wl --cameras side --seconds 10 --renderer raytracer
PYTHONPATH=src python scripts/run_dig.py --machine cad_wl --cameras side --renderer raytracer --quality-set spp=256
```

- 太陽は遠方の球光源、空は発光する環境球です。光の強さは暫定値です。
- `spp`（1画素あたりのサンプル数、既定64）と、OptiX のノイズ除去（`denoise`、既定で有効）を使います。
- 見た目は `camera` です（レイトレーサーにあるのはこれだけで、`--quality fast`・`balanced` は誤り）。画像の後処理はラスタライザーの `camera` と同じものを使います。ただし深度から作る空・かすみは使いません。レイトレーサの深度出力は未確認です。
- 地形・積荷・背景などの表示メッシュは、レイトレーサ側の変形メッシュに写して描きます（`coaria.backends.raytrace_mirror`）。
  - 面の色は、各チャンネル64段階に丸めた色をパレット画像で表します。
  - 更新では頂点と uv だけを差し替え、scene は作り直しません。
- `--quality-set spp=256,denoise=0,sky_intensity=1.2` のように変えられます。

**時間**: レイトレーサー（セル名 `raytrace`）の RTF は [rtf_matrix.ja.md](rtf_matrix.ja.md) §4.1 (c) にあります。実時間よりずっと遅いです。

- OptiX のシェーダのコンパイルは、初回だけ約3.5分かかります。2回目以降はキャッシュが効き、約2〜3秒です。

#### 導入（1回だけ、約1時間）

LuisaRender は pip では入らず、ソースからビルドします。Genesis は LuisaRender を非推奨とし、Nyx を後継としています（[rendering_basics.ja.md](rendering_basics.ja.md) 6節）。

```bash
# 0. 置き場所（例）。リポジトリの外にする
COARIA_REPO=$PWD                 # リポジトリのルートで実行する
THIRD_PARTY=~/third_party        # 例。好きな場所でよい

# 1. Genesis 1.5.0 のサブモジュールと同じコミットを、リポジトリの外に取得（約1.8 GB）
mkdir -p $THIRD_PARTY && cd $THIRD_PARTY
git clone https://github.com/Alif-01/LuisaRender.git
cd LuisaRender
git checkout ac034080af1f537f4243bfa4914dd27adbca3589
git submodule update --init --recursive

# 2. 同梱の pybind11 を手元にインストール（システムの古い pybind11 は Python 3.12 に非対応）
cmake -S src/compute/src/ext/pybind11 -B ../pybind11-build -D PYBIND11_TEST=OFF \
    -D CMAKE_INSTALL_PREFIX=$THIRD_PARTY/pybind11-2.11
cmake --install ../pybind11-build

# 3. ビルド（CUDA 12.3、venv の Python 3.12）
export PATH=/usr/local/cuda-12.3/bin:$PATH CUDACXX=/usr/local/cuda-12.3/bin/nvcc
PY=$COARIA_REPO/.venv/bin/python
cmake -S . -B build -D CMAKE_BUILD_TYPE=Release -D PYTHON_VERSIONS=3.12 \
    -D Python_EXECUTABLE=$PY -D PYTHON_EXECUTABLE=$PY -D PYBIND11_FINDPYTHON=ON \
    -D LUISA_COMPUTE_DOWNLOAD_NVCOMP=ON -D LUISA_COMPUTE_ENABLE_GUI=OFF \
    -D LUISA_RENDER_BUILD_TESTS=OFF -D CMAKE_POLICY_VERSION_MINIMUM=3.5 \
    -D pybind11_DIR=$THIRD_PARTY/pybind11-2.11/share/cmake/pybind11
cmake --build build -j 8

# 4. Genesis が探す場所（genesis/ext/LuisaRender）にリンクを張る
ln -s $THIRD_PARTY/LuisaRender $COARIA_REPO/.venv/lib/python3.12/site-packages/genesis/ext/LuisaRender
```

#### OptiX（WSL2 のときだけ）

WSL2 の NVIDIA ドライバには、Linux 用の OptiX（`libnvoptix.so.1` の本体）がありません。そのため、同じ系列の NVIDIA Linux ドライバから必要なファイルだけを取り出し、手元に置きます。インストールはせず、sudo も使いません。

```bash
nvidia-smi | head -3          # 「NVIDIA-SMI <版>」: ユーザーモードドライバの版
# 同じ系列で公開されている Linux 版を選ぶ（同じ版が公開されていなければ、同じ系列の近い版）
V=<版>; D=$THIRD_PARTY/nvidia-linux-$V   # THIRD_PARTY は上の「導入」と同じ
mkdir -p $D/dl && cd $D
curl -fL -o dl/NVIDIA-Linux-x86_64-$V.run https://download.nvidia.com/XFree86/Linux-x86_64/$V/NVIDIA-Linux-x86_64-$V.run
curl -fsL https://download.nvidia.com/XFree86/Linux-x86_64/$V/NVIDIA-Linux-x86_64-$V.run.sha256sum; sha256sum dl/*.run  # 一致を確認
sh dl/NVIDIA-Linux-x86_64-$V.run -x --target extracted     # 展開だけ（インストールしない）
mkdir -p optix && cp extracted/{libnvoptix.so.$V,libnvidia-rtcore.so.$V,libnvidia-gpucomp.so.$V,nvoptix.bin} optix/
ln -s libnvoptix.so.$V optix/libnvoptix.so.1
rm -rf dl extracted                  # 使うのは optix/ の4ファイルだけ（約300 MB）
export COARIA_OPTIX_DIR=$D/optix      # ~/.bashrc などに書いておく
```

- `COARIA_OPTIX_DIR` があると、COARIA は描画の前にこれらのファイルを読み込みます（`render_setup.preload_optix`）。`LD_LIBRARY_PATH` は要りません。
- `libnvidia-gpucomp` がないと、OptiX のコンパイルが `OPTIX_ERROR_UNKNOWN` で失敗します。
- Windows のドライバを更新したら、同じ系列の Linux 版で置き直してください。この組み合わせは NVIDIA が支援している構成ではありません。描画がおかしいときは、まずこれを疑ってください。
- NVIDIA ドライバのライセンス: 自分の NVIDIA GPU で、ファイルを変更せずに使う範囲で使います。リポジトリには入れず、再配布もしないでください。
- ネイティブ Linux では、ドライバに `libnvoptix.so.1` があるので不要の見込みです（未確認）。

- 必要なもの:
  - CUDA ツールキット 12.x。
  - gcc ≥ 11、CMake ≥ 3.26。
  - Vulkan / X11 / UUID / zlib の開発用ヘッダ。
- `-D PYTHON_EXECUTABLE=...` と `PYBIND11_FINDPYTHON=ON` を付ける。付けないと、システムの pybind11 がシステムの Python 3.10 を見つけ、別のバージョン向けにビルドされる。
- `CMAKE_POLICY_VERSION_MINIMUM=3.5` は CMake 4 向け。古い `cmake_minimum_required` を持つサブモジュールがあるため。
- 確認:

  ```bash
  PYTHONPATH=src python -c "from coaria.backends.render_setup import raytracer_available as f; print(f())"
  ```

  `True` になるのは、LuisaRenderPy が import でき、かつ OptiX が読み込めるときだけ。WSL2 では `COARIA_OPTIX_DIR` が必要（上の「OptiX」）。
- 物理を CPU で動かしていても、LuisaRender は CUDA で起動する（`render_setup._luisa_on_cuda`）。Genesis 1.5.0 は物理のバックエンド名（`cpu`）をそのまま LuisaRender に渡すが、このビルドに `cpu` バックエンドはないため。
- ライセンス: LuisaRender・LuisaCompute は BSD-3-Clause（同梱の LICENSE）。リポジトリには取り込まず、手元でビルドして使う。

### 5.6 動画を GIF にする

```bash
python scripts/make_gif.py outputs/fleet/fleet_overview.mp4 out.gif \
    --start 0 --end 90 --fps 2 --speed 6 --width 640
```

`--speed` は再生速度の倍率、`--colors` はパレットの色数（既定 128）です。

---

## 6. 地形と材料

### 6.1 T0 地形

- 高さ場（既定 0.1 m の格子）と、体積の台帳です（`coaria.terrain.heightfield`）。
- 掘削・こぼれ・荷台への積込みで、土砂の体積を保存します（相対誤差 1e-15 程度）。
- 道具の扱い:
  - バケット・ブレードとの干渉で地形を切り取り、道具の中に入れる。
  - あふれた分は前方に盛る。
  - 安息角で崩す。
- 表示用のメッシュは、変わったタイルだけを作り直します（毎フレームのシーンの作り直しはしない）。

### 6.2 材料

| 名前 | かさ密度（kg/m³） | 安息角 | 表示 |
|---|---|---|---|
| `soil` | 1600 | 34° | 高さ場＋剛体の土塊（直径 6〜12 cm、粘着・粘性減衰つき） |
| `crushed_stone` | 1700 | 40° | 高さ場＋剛体の粒（直径 6〜10 cm） |
| `coarse_rock` | 1750 | 42° | 高さ場＋剛体の岩（直径 0.1〜0.2 m）＋表示用の石 |

値は仮のもので、校正していません。

### 6.3 剛体粒プール

ホイールローダー（`run_dig.py`、`run_truck_loading.py`）では、どの材料でも、切り取った量・こぼれた量の一部を剛体の粒として出します（既定）。

- 粒は、最大 `--grains` 個（既定60）の使い回しのプールから出します。`--grains 0` で出しません（高さ場だけ）。
- 止まった粒は、高さ場（トラックの荷台の中なら荷台の積荷）に戻してプールに返します。
- soil の土塊どうしは、粘着・粘性減衰の力で小さな塊を保ちます（見た目で決めた値、`--grain-cohesion 0` で切る）。
- 待機中の粒は描画しません（`--show-parked-grains` で描く）。
- `run_site.py`、`run_fleet.py` も既定でプールを使います（`--grains`、既定は上と同じ 60。`run_fleet.py` では 2 つの道具で 1 つのプールを共有）。`SiteSimulator` を直接使うときは、`SiteConfig.grain_pool` の既定が 0（プールなし）です。
- `run_scene.py` は、既定では粒を使いません。`--grains N` を付けると、すべての機械で 1 つのプールを共有します（4.5節）。レポートの `grains` に粒の数の集計が出ます。
- 非推奨の別名（0.4.x の間、使うと警告が出る）: `--rocks` / `--show-parked-rocks`、設定の `rock_*`。report のキーは `grain_pool_size` / `grain_stats` です。

### 6.4 土の扱い方の選び方

地面はいつも T0（6.1節: 高さ場と体積の台帳）です。その上に、2 つの層を選んで足せます。剛体粒プール（6.3節）と、局所の MPM の粒子（実験、GPU のみ。[granular_entities.ja.md](granular_entities.ja.md)）です。全山の MPM は提供しません。プールと MPM は一緒に使いません。粒子を使うとプールは自動で 0 になり、`--grains N` を明示すると起動時にエラーです（`run_fleet.py` では材料によらない）。`coarse_rock` は MPM と併用できません。

| 方法（オプション） | 何を動かすか | 粒子・粒の大きさ | GPU | 重さ | 見た目 | 機種 | 選ぶとき |
|---|---|---|---|---|---|---|---|
| T0 だけ（`--grains 0`） | 高さ場と台帳だけ。道具が地形を切り取り、あふれた分は前に盛り、斜面は安息角で崩す（6.1節） | 粒なし。高さ場のセル 0.1 m（既定） | 不要 | いちばん軽い。カメラなしの `run_site.py` の機種は Genesis の scene を作らない（[rtf_matrix.ja.md](rtf_matrix.ja.md) §4.6） | 地形の面だけ。ばらけた粒はない | すべて: `cad_wl`（掘削、トラック積込み）、`cad_backhoe`、`cad_backhoe20`、`cad_dozer`、`cad_truck`、`fleet_cad` | いちばん速く回したいとき。比較の基準 |
| 剛体粒プール（既定。`--grains N`、自動 60） | T0 に加えて、切り取った量・こぼれた量の一部を剛体の粒として出す。止まった粒は T0 に戻す（6.3節） | 材料ごと（6.2節）: `soil` 6〜12 cm、`crushed_stone` 6〜10 cm、`coarse_rock` 0.1〜0.2 m | 不要 | 待機中の粒の固定の負担があり、運動学的な型の場面で大きい（[rtf_matrix.ja.md](rtf_matrix.ja.md) §4.3）。既定の設定では、計測した全場面で `fast`・カメラ 1 台で RTF ≥ 1（同 §1、§3） | 地形の面に加えて、道具からこぼれて転がる粒・土塊 | すべて（上と同じ） | 既定。ばらけた土をカメラに写しつつ RTF ≥ 1。`coarse_rock` で使える唯一の層 |
| MPM region（`--granular mpm --device gpu`、`--granular-scene`。`run_dig.py` は `--granular-region` も。`run_fleet.py`: `--granular-config configs/granular/fleet_region.yaml`） | 箱（パッチ）の中の土を全部 MPM の粒子（`MPM.Sand`、未校正）にし、あとで T0 に戻す（[granular_entities.ja.md](granular_entities.ja.md) §1〜§3、§6、§9.2） | 0.05 m（`--granular-psize`） | 必要 | MPM を選ぶと scene 全体が GPU になる。T0 より遅く、`run_site.py` の機種はカメラ 1 台で RTF 1 未満（[rtf_matrix.ja.md](rtf_matrix.ja.md) §4.6） | パッチ全体が粒子として崩れて流れる。`run_fleet.py` では解放の後、パッチの縁に T0 の垂直な壁が残る（granular_entities.ja.md §9.2） | `cad_wl`（`run_dig.py`）、`cad_backhoe`（`small_pile`）、`cad_dozer`（`small_windrow`）、`cad_truck`（`dump`: 荷降ろしだけ）、`fleet_cad`。`cad_backhoe20` と `run_truck_loading.py` はなし | 小さな山や畝がひとかたまりの粒体として動く様子。ダンプの荷降ろし |
| MPM cut（ハイブリッド。`--granular-config configs/granular/hybrid_dig.yaml --device gpu`、または `--granular mpm --granular-scheme cut`。`cad_dozer`: `dozer_cut.yaml`。`run_fleet.py`: `fleet_loader_cut.yaml`） | 地面は T0 のまま。道具が削った分だけを粒子にし、T0 に触れた粒子は 1 個ずつ T0 に戻す（granular_entities.ja.md §7、§9.1） | 0.05 m | 必要 | region より粒子が少ない（granular_entities.ja.md §7.1）。[rtf_matrix.ja.md](rtf_matrix.ja.md) §4.6 | 地面は高さ場のまま。バケットの中とそこからこぼれる粒子、またはブレードの前の粒子 | `cad_wl`（`run_dig.py`）、`cad_backhoe`、`cad_dozer`、`fleet_cad`（ホイールローダーとバックホウ）。`cad_truck`（削る道具がない）と `cad_backhoe20` はなし | 道具が働くところだけを粒子にし、山の残りは T0 のままにしたいとき（パッチの箱を大きくできる） |
| MPM coarse（`--granular-config configs/granular/coarse_0.1.yaml --device gpu`。`run_fleet.py`: `fleet_cut_0.1.yaml`。`cad_dozer`: `dozer_cut_0.1.yaml`） | cut と同じで、粒子が大きい（granular_entities.ja.md §8） | 0.1 m（T0 のセル 1 つ。格子 5 /m、4096 個）。0.2・0.3 m もある（`coarse_0.2.yaml`、`coarse_0.3.yaml`）が `cad_backhoe` は不可 | 必要 | 粒子がいちばん少ない。[rtf_matrix.ja.md](rtf_matrix.ja.md) §4.6 でほかの MPM の行と同じかそれより速い | 少なく大きな球 | `cad_wl`、`cad_backhoe`、`cad_dozer`、`fleet_cad`。`cad_dozer` と `cad_truck` のデモのセルは 0.1 m の region（`--granular-psize 0.1 --granular-grid-density 5`）。`cad_backhoe20` はなし | 粒子の見た目を軽く出したいとき |

region・cut・coarse の意味:

- **region**: 固定の箱の中の土を全部粒子にします。粒子にするのは、始めに（`small_pile`、`small_windrow`）、道具が箱に入ったとき（`face`、`run_fleet.py`）、荷台を傾け始めたとき（`cad_truck`）で、道具が出ると T0 に戻します（[granular_entities.ja.md](granular_entities.ja.md) §1〜§3、§6、§9.2）。`run_fleet.py` ではバックホウのバケットにほとんど入らないので、運んだ量は T0 で評価します（§9.2）。
- **cut**: 道具が削った分だけを粒子にし、残りは T0 のままです。既定では粒子をバケットの中に置きます（`spawn: bucket`）。`spawn: cut` は削った位置に置きますが、粒子がバケットの口から流れ出て、ほとんど運べませんでした（granular_entities.ja.md §7）。`cad_dozer` では、ブレードの前の帯をその場で粒子にします（§9.1）。
- **coarse**: 0.05 m の代わりに 0.1 m の粒子を使う cut です。粒子の上限は同じ体積（約 4.1 m³）です（`configs/granular/coarse_0.1.yaml`、granular_entities.ja.md §8）。

デモのセルの土の扱い（`configs/demos/manifest.toml` の `[methods.*]`）は、この表の行にあたります: `t0`、`pool`、`mpm_region`、`mpm_cut`、`mpm_coarse`。トラック積込みの場面には MPM の方法はありません（`t0` と `pool` だけ）。

### 6.5 背景のフィールド（`--field`）

背景（採石場の地形・作業床・ストックパイル・プラント）は2種類から選べます（`coaria.backends.scene_assets.field_scenery`）。どちらも見た目だけのものです。ただし複数台デモでは、同じ高さ場をダンプとの衝突（静的な高さ場）にも使います。

| `--field` | 内容 |
|---|---|
| `pit`（既定） | 鉱山タイプの採石場。半径約38 m の作業床を、段々の壁（ベンチ: 高さ7 m、幅10 m、6段）が囲む。壁は灰色、ベンチの上面は黄土色で、酸化した縞が入る。破砕プラント |
| `river` | 河川跡の砂利採取場。平らな氾濫原（+5 m）を楕円形（64×50 m）に掘り下げた作業床で、法面は緩く、砂と砂利の層が見える。+y 側に堤防と川（水面 +3 m）と対岸の山、-x 側に地下水がたまった旧採掘池。草地と樹木。床は灰色の丸い河床砂利。ストックパイルは砂・細かい砂利・玉石。洗浄・ふるい分けプラント |

- `river` の作業床は、`pit` の作業床を含む広さにしてある。そのため、機械とダンプの経路はどちらでも同じ。
- 例:

  ```bash
  PYTHONPATH=src python scripts/run_fleet.py --field river --cameras overview
  ```

### 6.6 固い土（`--pile-soil firm`）

既定では、山はどれもゆるい土です。一度掘って盛った土と同じ扱いです。`--pile-soil firm` は、山を固い土（まだ掘られていない土。地山）にします。

```bash
PYTHONPATH=src python scripts/simulate.py configs/sim/firm_soil.toml
# 同じ形の、ゆるい土の山
PYTHONPATH=src python scripts/simulate.py configs/sim/firm_soil.toml --pile-soil loose
```

| | ゆるい土 | 固い土（`soil` の値） | オプション |
|---|---|---|---|
| 掘ったときの体積 | 変わらない | 1.25 倍になる | `--swell` |
| 斜面の最大の角度 | 安息角の 34° | 60°。それより急な面は崩れる | `--firm-angle` |
| 掘削の力に使う粘着力 | 3 kPa | 6 kPa | `--firm-cohesion` |

- 1.25 は、便覧にある土の代表的な値です。角度と粘着力は仮定した値です。どれも校正していません。
- 掘った土と崩れた土は、ゆるい土です。固い土には戻りません。
- レポートの体積は、どれもゆるい土の体積です。固い山は、占める空間の 1.25 倍に数えます。レポートの `firm_soil` だけは、掘る前の体積です。
- 大きい粘着力は、掘削抵抗 `wedge` だけに効きます。`wedge` は、力が機械に加わる設定での既定です。`simple` では、固い土はふくらみ、急な面を保ちますが、掘りにくくはなりません。
- 固い土があるのは `soil` だけです。ほかの材料や、粒子（6.4節）と一緒に指定すると、始める前にメッセージを出して止まります。剛体粒は一緒に使えます。
- 平らな地面を掘れるのは、`--dig-area` の範囲だけです（6.7節）。そこは、既定で固い土です。
- 付属の動作は、ゆるい山に合わせて作っています。固い土では、`cad_backhoe20` が 6〜7° 傾きます（`--material soil --cycles 3`、剛体粒ありとなしで 1 回ずつ、2026-12-30）。10 kPa 以上にすると、`cad_backhoe` も最大で約 15° 傾きます。
- Python では、どのシミュレータの設定でも `pile_soil="firm"` と `firm_soil={"swell": 1.3}` を使います。山 1 つだけなら `Pile(..., soil="firm")` です。

### 6.7 地面を掘る（`--dig-area`）

既定で掘れるのは山の土だけで、その下の平らな地面は掘れません。`--dig-area X Y LENGTH WIDTH DEPTH` を付けると、地面の長方形の範囲が掘れるようになります。バックホウの付属の動作は、山の代わりに、そこに溝を掘ります。

```bash
PYTHONPATH=src python scripts/simulate.py configs/sim/dig_area.toml
# ファイルなしで同じ場面
PYTHONPATH=src python scripts/run_site.py --machine cad_backhoe --material soil --dig-area 3 0 5 3 2 --cycles 5 --cameras side,front
# 20 t 級のバックホウは、もっと遠くまで届く
PYTHONPATH=src python scripts/run_site.py --machine cad_backhoe20 --material soil --dig-area 6 0 9 4 3 --cycles 5 --cameras side,front
```

`X`、`Y` は長方形の中心、`LENGTH` は x 方向の長さ、`WIDTH` は y 方向の幅、`DEPTH` は掘れる深さです（どれも m）。`run_site.py` のバックホウは (0, 0) に立ち、+x を向きます。

| `--ground-soil` | 溝の壁 | 掘ったときの体積 |
|---|---|---|
| `firm`（既定） | 約 1.5 m までまっすぐ立つ。それより高い壁は、斜面になるまで崩れる | 1.25 倍になる（6.6節） |
| `loose` | 材料の安息角（`soil` は 34°）まで崩れる | 変わらない |

- 1.5 m は仮定した値で、校正していません。
- `firm` には `--material soil` が必要です。ほかの材料は `--ground-soil loose` で使えます。
- 使えるのは、バックホウとダンプトラックだけの場面です。バックホウは 1 台以上必要です。`--pit-entry`（後述）を付けると、`run_scene.py` ではどの機械でも、`run_site.py` ではブルドーザーでも使えます。剛体粒や粒子とは一緒に使えません。粒の数は、自動なら 0 になります。`--grains 60` や `--granular mpm` を付けると、始める前にメッセージを出して止まります。
- 1 サイクルで 1 層ずつ掘ります。`cad_backhoe` は 0.2 m ずつ 1.0 m まで、`cad_backhoe20` は 0.25 m ずつ 1.5 m までです。`DEPTH` より深くは掘りません。
- 長方形にこの溝が入らないときは、始める前にメッセージを出して止まります。`--policy idle` なら、地形の中のどの長方形でも使えます。
- 既定では、機械は溝の中に下りません。車輪と履帯は、地面の高さのままです。0.1 m より深い穴の上に来ると、警告を出し、その時間をレポートの `over_pit_s` に書きます。壁に衝突の形状はありません。道具に加わるのは、掘削の力だけです。
- この設定は、`run_site.py`、`run_scene.py`、2 つの ROS ブリッジ（[ros2.ja.md](ros2.ja.md) §12.1 と §20）で使えます。`run_fleet.py` とホイールローダーのスクリプトでは使えません。
- `run_scene.py` の `cell` の既定は 0.2 m です。0.1 m にすると、溝の壁がよりはっきり出ます。
- Python では、`SiteConfig`、`MachineSceneConfig`、`build_scenario(...)` で `dig_area=(3, 0, 5, 3, 2)` と `ground_soil="firm"` を使います。

**溝の土をダンプトラックに積む**: `run_scene.py` の `--policy trench` は、同じ溝を掘り、バックホウの横に停まったダンプトラックに土を落とします。

```bash
PYTHONPATH=src python scripts/simulate.py configs/sim/trench_loading.toml
```

- 場面には、`cad_backhoe20` と `cad_truck` がちょうど 1 台ずつ必要です。ほかのバックホウがいてもかまいませんが、動きません。
- ダンプトラックは、バックホウの左か右へ 5.4〜6 m の所に、平行に置きます。前後のずれは 1 m までです。バックホウの場所と向きは自由ですが、正面の溝が `dig_area` に入る必要があります。合わないときは、始める前にメッセージを出して止まります。
- 5 サイクルで終わります。ダンプトラックは走り去りません。
- この動作が使うのは、ファイルに書いた位置と、バックホウが報告する関節の角度です。溝の深さや荷台の土の量は読みません。

**機械が穴の中へ下りる**: `--pit-entry` を付けると、機械は地面の高さにとどまらず、掘った所の上を走ります。`--dig-ramp 4` を付けると、範囲は始めから底まで掘った穴になり、x 方向の両端に、4 m 進むと 1 m 下がる斜路ができます。

```bash
PYTHONPATH=src python scripts/simulate.py configs/sim/pit_entry.toml
```

- どちらの運動モデルでも使えます。`run_scene.py` ではどの機械でも、`run_site.py` ではバックホウとブルドーザーで使えます。ROS ブリッジでも使えます。複数台用ではどの機械でも、1 台用ではバックホウとブルドーザーで使えます（[ros2.ja.md](ros2.ja.md) §16.6 と §20.1）。
- `--dig-ramp` は 3 以上で、斜路 2 本が範囲の長さに入る必要があります。`run_site.py` では `--policy idle` のときだけ使えます（組み込みの動きには、そこで掘る溝がないため）。穴は始めからあり、レポートの `pit_m3` にも入ります。
- 壁は障害物になりません。壁に向かって走るか、縁を越えると、機械は 24° の斜面と同じように壁を通ります（24° は仮定した値）。このとき警告を出し、その時間を、レポートの `over_pit_s` の代わりに `over_wall_s` に書きます。横にある壁は、機械がごく近くまで寄ったときに、機械を傾けるだけです。
- 斜路の手前で、ブレードやバケットを上げてください。ホイールローダーは、バケットが低いままだと、前の斜路や壁の土に食い込んで止まります。
- 穴の中からは始められません。始める前にメッセージを出して止まります。
- `run_scene.py` の `--policy pit` はサンプルです。範囲の端の外にいて、x 方向に範囲の側を向いている機械が、穴を通り抜けます。かじ取りはしません。ほかの機械は動きません。
- 穴の近くでは、実行が約 8〜13 % 遅くなります（動力学的な型、機械 1 台、カメラ 1 台、RTX 4060 Ti、2026-12-31）。
- Python では、`SiteConfig` と `MachineSceneConfig` で `pit_entry=True` と `dig_ramp=4.0` を使います。

**ブルドーザーで地面を削る**: `--pit-entry` を付け、`--dig-ramp` を付けないと、ブルドーザーの付属の動作は、範囲の平らな地面を 0.1 m ずつ削り、土を向こうの端の外へ押し出します。

```bash
PYTHONPATH=src python scripts/run_site.py --machine cad_dozer --material soil --dig-area 9 0 12 5 1 --pit-entry --track-support firm --cycles 2 --cameras side,front
```

| `--track-support` | 履帯を支えるもの |
|---|---|
| `surface`（既定） | 土の表面。固い土でもゆるい土でも同じ。動力学的な型のブルドーザーは、自分の履帯の下にこぼした土に乗り上げ、動けなくなることがある |
| `firm` | 固い土。履帯は、その上のゆるい土を 0.3 m の深さまで踏み込む |

- `firm` は近似です。履帯はゆるい土に沈んで見え、その土は動かず、締め固まりもしません。0.3 m は仮定した値で、校正していません。`--pit-entry` と固い地面が必要で、履帯のある機械すべてに、範囲の外のゆるい土でも効きます。車輪は、いつも表面に立ちます。`--ground-grip soil`（6.8節）の摩擦は、このゆるい土も数えます。
- 1 サイクルで 1 層ずつ、2 層まで削ります。ブレードの横や後ろにこぼれた土は、削った所に残ります。そのため、2 層目は 1 層目ほど平らになりません。
- ブルドーザーが進めなくなると、この動作はブレードを 0.02 m ずつ上げます。
- この動作は、車体の姿勢とリフトの関節の角度から、刃先の高さを制御します。土の状態は読みません。
- 範囲は、2 層なら長さ 3.6 m 以上、幅は y = 0 を中心にブレードの幅以上で、ブレードより前から始まる必要があります。合わないときは、始める前にメッセージを出して止まります。
- Python では、`SiteConfig` と `MachineSceneConfig` で `track_support="firm"` を使います。

**ホイールローダーで地面を削る**: `run_scene.py` の `--policy strip` は、平らな地面を 0.1 m ずつ 2 層削ります。1 層ごとに、土をバケットに入れて運び、範囲の向こう側に落としてから、後ろへ戻ります。

```bash
PYTHONPATH=src python scripts/simulate.py configs/sim/loader_cut.toml
```

- `--pit-entry` が必要で、`--dig-ramp` とは一緒に使えません。どちらの運動モデルでも使えます。
- 削るのは、範囲の端の外にいて、x 方向に範囲の側を向いている（ずれは 1° まで）ホイールローダーです。何台でも、反対側からでも始められます。機械どうしの間隔は調整しないので、通り道が重ならないように置いてください。ほかの機械は動きません。
- 1 回に削る長さは、7 m までです。バケットに入りきらない土は、削った所の横と先に残ります。
- 刃先を下げるのは、バケットの底がすべて範囲に入ってからです。そのため、範囲の手前の約 1.4 m は削りません。
- ホイールローダーが進めなくなると、この動作は刃先を 0.02 m ずつ上げます。
- この動作は、車体の姿勢（理想の値）と、アームの関節の角度から、刃先の高さを制御します。土の状態は読みません。
- `cad_wl` では、2 層なら範囲の長さは 5.4 m 以上、幅は機械の通り道を中心に 2.95 m 以上です。機械は範囲の 6.4 m 以上手前に置き、範囲の向こう側には 6.5 m 以上の地形を用意します。合わないときは、始める前にメッセージを出して止まります。
- `cad_wl` は、1 層ごとに範囲の約 8.6 m 手前まで下がります（車体の基準点の位置）。機械の後ろを空けておいてください。ここは確かめません。

### 6.8 車輪と履帯の摩擦（`--ground-grip soil`）

既定では、機械の足元の摩擦は、どの土でも同じです。`--ground-grip soil` を付けると、車輪と履帯の転輪の摩擦が、その下の土で 1 つずつ決まります。機械は、今より小さい力で空転するようになります。ゆるい土の上では、とくにそうなります。

```bash
PYTHONPATH=src python scripts/run_dig.py --material soil --ground-grip soil
PYTHONPATH=src python scripts/run_site.py --machine cad_dozer --material soil --ground-grip soil
```

| 摩擦（最大のけん引力 ÷ 車輪にかかる重さ） | タイヤ・固い地面 | タイヤ・ゆるい土 | 履帯・固い地面 | 履帯・ゆるい土 |
|---|---|---|---|---|
| `fixed`（どの材料でも） | 1.0 | 1.0 | 1.0 | 0.8（`cad_dozer` は 1.0） |
| `soil` | 0.6 | 0.45 | 0.9 | 0.6 |
| `crushed_stone` | 0.6 | 0.35 | 0.9 | 0.35 |

- 値は、公開されている表の代表的な値です（[references.ja.md](references.ja.md) [18]）。`soil` のゆるい土の値は、その表の 2 つの行の間で仮定しました。どれも校正していません。
- ゆるい土とは、掘った土、こぼれた土、盛った土で、厚さが 3 cm を超えるものです。平らな地面と、まだ掘っていない土（6.6節、6.7節）は固い地面です。`--ground-soil loose` の地面は、ゆるい土です。車輪の一部だけがゆるい土に乗っているときは、間の値になります。
- 変わるのは摩擦だけです。剛体粒の摩擦（`soil` は 0.8、`crushed_stone` は 0.9）は、車輪の下でも変わりません。車輪は沈みません。ゆるい土で走りが重くなることも、走った所が固まることもありません。
- 動力学的な型の機械と、材料 `soil` か `crushed_stone` が必要です。合わないときは、始める前にメッセージを出して止まります。`run_fleet.py` では、ダンプトラックをいつも剛体として計算するので、`--motion kinematic` でも使えます。同じ場面にいる運動学的な型の機械は、変わりません。
- 付属の動作では、機械はほとんど固い地面の上を走ります。そのため、違いの多くは固い地面の値から来ます。`--material soil` で測った結果です（2026-12-31）。`cad_wl` がすくう量は、ゆるい山で約 6%、固い山（`--pile-soil firm`）で約 14% 減りました（4 回ずつの平均。各回の値は、平均から最大で約 7% ずれる）。`cad_dozer` の作業は、68.8 秒から 75.5 秒に延びました（1 回ずつ）。
- Python では、どのシミュレータの設定でも `ground_grip="soil"` を使います。レポートと同じ記録は、シミュレータの `grip_report()` で得られます。設定を変えるときは、シミュレータを作り直します。
- 自分で足した材料には、値を決める必要があります（[extending/materials.ja.md](extending/materials.ja.md) の `grip`）。

---

## 7. 機械のモデル

> 同梱の機械のモデル（7.1〜7.4 の `assets/models` の CAD モデル）は、シミュレーションのデモのために作った架空の機械です。実在の製品を表すものではありません。寸法・質量・慣性・関節の範囲などのパラメータは、おおよその値か仮に決めた値です（[README の「建機のモデルについて」](../README.ja.md#建機のモデルについて)）。

### 7.1 ホイールローダー（`coaria.robots.wheel_loader`）

| 名前 | 大きさ | タイヤ半径 | 元 |
|---|---|---|---|
| `cad_wl` | 約20 t | 0.8 m | `assets/models` の CAD モデル（7.4） |

手元の機械モデル（2.4）は同じ登録表に加わります。

- 関節は屈折、ブーム、バケット、4輪です（名前は機種で共通）。
- アクチュエータの上限（速度 3 m/s、ブーム 0.35 rad/s、バケット 0.8 rad/s、屈折 0.5 rad/s、駆動力 200 kN）は仮の値です。`GenesisWLConfig` で変えられます。

### 7.2 ダンプトラック（`coaria.robots.dump_truck`）

`cad_truck`（7.4、10 t 級、3軸）の寸法です。

- `DumpTruckSpec`: 荷台の内寸、床の高さ（1.15 m）、あおりの高さ、車輪半径（0.525 m）、軸の位置、輪距。
- `truck_urdf(spec, suspension=Suspension())`: 物理モデルの URDF。`suspension=None` で剛体の車輪に戻る。
- `Suspension`（すべて仮の値）:

  | 項目 | 既定 | 意味 |
  |---|---|---|
  | `sag_full` | 0.10 m | 公称積載（10 t）での沈み込み（ばね定数を決める） |
  | `ref_payload_fraction` | 0.5 | 設計の車高（ばねの原点）を決める積載の割合 |
  | `zeta` | 0.4 | 減衰比 |
  | `bump` / `droop` | 0.15 / 0.06 m | 縮み側・伸び側のストローク |
  | `hub_mass` | 150 kg | ばね下の質量（1輪あたり、車輪とは別） |

- `suspension_params(spec, susp)` で、軸ごとのばね定数・減衰・制限を確かめられます。
  - `cad_truck`: 前輪 3.33e5 N/m、後輪 3.00e5 N/m。
- 段差での効果は `cad_truck` では測っていません（コマンド: `scripts/bench_truck_step.py`）。

### 7.3 `run_site.py` の `cad_backhoe`・`cad_backhoe20`・`cad_dozer`・`cad_truck`

- `run_site.py`（site の場面）は 7.4節の CAD モデル `cad_backhoe`・`cad_backhoe20`・`cad_dozer`・`cad_truck` を動かします。
- 既定は動力学的な型（剛体）です。`--motion kinematic` で運動学的な型にもできます（4章の表の下）。

### 7.4 同梱の CAD モデル（`assets/models`）

COARIA のために CAD で作った自作のモデルです。6 つのパッケージ（`assets/models/*_description`）を git で管理し、Apache-2.0 で同梱しています（[NOTICE](../NOTICE)）。


| 名前 | 機械 | 使い方 |
|---|---|---|
| `cad_wl` | ホイールローダー（約 20 t） | `run_dig.py --machine cad_wl`、`run_truck_loading.py --machine cad_wl` |
| `cad_backhoe` | バックホウ（ミニショベル、約 3.9 t） | `run_site.py --machine cad_backhoe` |
| `cad_backhoe20` | バックホウ（20 t 級、MJCF の書き出しを URDF に変換） | `run_site.py --machine cad_backhoe20`（MPM の粒子の場面はない。`run_fleet.py` では選べない） |
| `cad_dozer` | ブルドーザー | `run_site.py --machine cad_dozer` |
| `cad_truck` | ダンプトラック（3 軸、10 t 級） | `run_truck_loading.py --truck cad_truck`。`run_site.py --machine cad_truck` ではコンベヤで積んで降ろす |
| `cad_conveyor` | ベルトコンベヤ＋ホッパー | `--plant cad`（床の脇の設備）、`cad_truck` の現場デモの供給 |

```bash
python scripts/preview_cad_models.py                       # 6 モデルの姿勢の一覧画像
python scripts/run_dig.py --machine cad_wl --plant cad --material soil --cameras side,front
python scripts/run_truck_loading.py --machine cad_wl --truck cad_truck --plant cad --cameras truck_side,overview
python scripts/run_site.py --machine cad_backhoe --cameras side,front
python scripts/run_fleet.py --models cad --cameras overview,excavator,loader,follow_b
bash scripts/run_cad_matrix.sh all                                   # デモと比較をまとめて
```

- `run_cad_matrix.sh` について:
  - `COARIA_OPTIX_DIR` が未設定で、`COARIA_THIRD_PARTY` が設定されていて、その下に `nvidia-linux-<版>/optix`（版はスクリプトに書いたもの）があれば、それを `COARIA_OPTIX_DIR` に設定します。ほかの場所なら `COARIA_OPTIX_DIR` を設定してから実行します。
  - `SKIP_OK=1 bash scripts/run_cad_matrix.sh all` とすると、`matrix.log` で ok になっている項目を飛ばします（失敗した分だけ再実行）。
  - CAD モデルの正規化は [algorithms.ja.md §10](algorithms.ja.md#10-cad-モデルの正規化) にあります。動画は `outputs/videos/cad_models/` に出ます。

- `coaria.robots.cad_models` が、シミュレータ用の写しを作ります。
  - リンク座標系を COARIA の約束（x 前方、z 上）にそろえる。
  - メッシュを間引く。
  - 車輪の当たり判定を円柱にする。
  - 結果は `outputs/cache/cad_models/` に保存されます。元のファイルは変えません。
- ホイールローダーのバケットの可動範囲は、ダンプ側を −100° に広げています（書き出しの値では、ブームを上げてダンプできないため）。
- 値（寸法・質量・可動範囲）は書き出しのもので、暫定です。

---

## 8. Python から使う

### 8.1 最小の制御ループ（ホイールローダー）

```python
from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
from coaria.policies.wheel_loader_dig import DigParams, WheelLoaderDigPolicy

cfg = GenesisWLConfig(model="cad_wl", material="soil", cameras=("chase",),
                      camera_res=(320, 180), render_quality="balanced")
be = GenesisWheelLoaderBackend(cfg)
be.connect()
try:
    obs = be.reset()
    ticks = cfg.physics_hz // 20                      # 20 Hz の制御
    pol = WheelLoaderDigPolicy(ticks * be.tick_ns, DigParams(dig_boom=be.spec.dig_boom))
    pol.reset()
    for _ in range(40):                               # 2 秒
        act = pol.act(obs)
        be.send_action(act)
        obs = be.step(ticks)
    for f in obs.sensors:                             # camera_chase rgb8 (180, 320, 3)
        print(f.name, f.encoding, f.shape, f.stamp.ns / 1e9)
    gt = be.ground_truth()                            # 評価専用。上位の制御には入れない
finally:
    be.disconnect()
```

この例を `cad_wl` で実行した出力は `camera_chase rgb8 (180, 320, 3) 2.0` です。

### 8.2 `GenesisWLConfig` の主な項目

| 分類 | 項目（既定） |
|---|---|
| 機械・材料 | `model="cad_wl"`, `material="soil"`, `actuators=None`（指令への応答: `"none"` か `ActuatorConfig`。`None` は機械パッケージの値、4.6節） |
| 周期 | `physics_hz=100`, `substeps=2`, `terrain_hz=20`, `camera_hz=20` |
| 地形 | `terrain_origin=(-4,-10)`, `terrain_size=(24,20)`, `cell=0.1`、山の形 `pile_center`, `pile_radius`, `pile_height`, `pile_top_radius`, `pile_length`、`resistance="auto"`\|`"simple"`\|`"wedge"`（掘削抵抗のモデル。`"auto"` は、`"wedge"` の力が機械に加わる設定なら `"wedge"`、それ以外なら `"simple"`。作ったあとの `cfg.resistance` は、選ばれたモデルの名前になる。`motion="dynamic"` の `"wedge"` は `cad_wl`、`cad_backhoe`、`cad_backhoe20`、`cad_dozer` だけ。それ以外は、作成時と reset のたびに ValueError。動力学的な型の `cad_backhoe20` と `cad_dozer` は、場面を作ったあとに `resistance` を変えて reset しても ValueError。シミュレータを作り直す。動力学的な型の `cad_wl` では、`max_terrain_force` は `"wedge"` の抵抗だけを制限し、積荷の重さは制限しない。粒子の方式 `region` と `"wedge"` の組み合わせは ValueError）、`relaxation="isotropic"`\|`"axis"`（斜面の崩れ方）、`pile_soil="loose"`\|`"firm"` と `firm_soil=None`（固い土とその値、6.6節）、`ground_grip="fixed"`\|`"soil"`（車輪と履帯の摩擦、6.8節） |
| 粒 | `grain_pool=None`（自動: 60 / 0）, `grain_cohesion=1.0`, `hide_parked_grains=True`, `grain_spawn_rate=60`, `grain_cut_fraction=0.5`, `grain_settle_time=0.8`, `grain_bucket_max=12` |
| カメラ | `cameras=()`, `camera_res=(640,360)`, `camera_fixed={}` |
| 描画 | `render_mode="sync"\|"async"\|"deferred"`, `render_wait=True`（False で async-drop）, `shadow=True`, `scenery=True` |
| 品質 | `renderer="rasterizer"`, `render_quality="fast"`, `render_randomize=False`, `render_overrides=""` |
| トラック | `truck=None`（`DumpTruckSpec` を渡すと荷台への積込みが有効）, `truck_pose=(x,y,yaw)` |
| アクチュエータ | `max_speed`, `tractive_force`, `boom_rate`, `bucket_rate`, `steer_rate`, `max_terrain_force` |
| 指令の層 | `control_mode="action"`（4値の `Action`）\|`"machine"`（`MachineCommand`）, `drive_params=None`（駆動モデルの値。None なら既定値＋URDF の質量） |
| 運動モデル | `motion="dynamic"`\|`"kinematic"`（kinematic は `control_mode="action"` だけ、粒子は MPM だけ（PBD はエラー）、`wheel_support` は False に置き換わる） |
| その他 | `device="cpu"`, `wheel_support=True`, `log_contacts=False`, `out_dir="outputs"`, `seed=0` |

トラック積込みの設定は、`coaria.backends.truck_scenario.truck_loading_config(model, material, passes, **kw)` が `(cfg, LoadingParams)` を返します。

### 8.3 複数台デモ

```python
from coaria.backends.genesis_fleet import FleetConfig, FleetSimulator
sim = FleetSimulator(FleetConfig(cameras=("aerial",), render_quality="balanced"))
while not sim.finished() and sim.t < 400.0:   # 両方のダンプが去ったら finished()
    sim.step()                                 # 1 制御周期（20 Hz）
    img = sim.frames.get("aerial")             # 描画した周期だけ更新される
ta, tb = sim.trucks                            # FleetTruck: phase, load.volume, T（姿勢）
```

`scripts/run_fleet.py` は、終わってから3秒余分に回して、ログと動画を書きます。

### 8.4 学習データを集めるときの目安

- 記録（フレームを落とさない）: `render_mode="async"`, `render_wait=True`。
- 実物に近い見た目: `render_quality="balanced"` か `"camera"`（`renderer="rasterizer"`、既定）。見た目の多様性が要るなら `render_randomize=True`、シードはエピソードごとに変える。
- 上位の制御の入力は `obs.state` と `obs.sensors` だけにする（`ground_truth()` は入れない）。
- 画像の stamp（取得時刻）と、Observation の stamp は別物です。非同期描画では、画像の方が1回分古くなります。

---

## 9. 出力ファイル

### 9.1 1回の実行で出るもの（`run_dig.py` の例: `outputs/dig/<machine>_<material>[_<tag>]/`）

| ファイル | 内容 |
|---|---|
| `config.toml` | この実行で決めた設定。`scripts/simulate.py` で、そこから同じ実行を起動できる（4章） |
| `report.json` | 設定、RTF、時間の内訳、積載量、体積の収支、バージョン、品質プリセット、画像の後処理の値 |
| `log.csv` | 制御周期ごとの状態・指令・目標・積載・力・時間の内訳（列名は1行目） |
| `dig_<視点>.mp4`, `dig_grid.mp4` | カメラごとの動画と、並べた動画 |
| `frame_<工程>.png` | 工程の切り替わりの画像（approach、crowd、curl など） |
| `plot_motion.png`, `plot_terrain.png`, `plot_realtime.png` | 動き、地形、リアルタイム性のグラフ（`--no-plots` で省略） |
| `height_initial.npy`, `height_final.npy` | 地形の高さ（開始・終了） |

`run_truck_loading.py` は `load_*.mp4`、`plot_truck.png`、`truck_bed_final.npy`（荷台の積荷の高さ）を出します。`run_fleet.py` は `fleet_*.mp4`、`frame_<時刻>s.png` を出します。

### 9.2 `report.json` の主な項目

| 項目 | 意味 |
|---|---|
| `scene` | 実行したデモの場面: `dig`（`run_dig.py`）、`truck_loading`（`run_truck_loading.py`）、`site`（`run_site.py`）、`fleet`（`run_fleet.py`）、`free`（`run_scene.py`） |
| `machine` | 実行した機械（`--machine`。`run_dig.py`、`run_truck_loading.py`、`run_site.py`）。`run_dig.py`・`run_truck_loading.py` は `model` にも同じ値を書く |
| `rtf` | シミュレーション時間 ÷ 実時間（1以上で実時間より速い）。ビルド時間は含まない。`run_scene.py` にはなく、代わりに `rtf_steps`（シミュレーション時間 ÷ 制御ステップの時間）を書く |
| `build_s` | シーンの構築・コンパイルの時間 |
| `step_wall_ms` | 50 ms の制御1ステップの処理時間の `mean` / `p50` / `p99` / `max`（`run_dig.py`、`run_truck_loading.py`、`run_site.py`）。`run_scene.py` は `step_ms`（`p50` / `p95` / `max`）を書く |
| `overrun_fraction` | 50 ms を超えた制御ステップの割合。0 に近いほど実時間で使える（`run_dig.py`、`run_truck_loading.py`、`run_site.py`） |
| `max_behind_wall_s` | 壁時計に対する最大の遅れ（秒。`run_dig.py`、`run_truck_loading.py`、`run_site.py`。`--realtime` のときに大事） |
| `phases` | 各作業工程の開始時刻（`run_dig.py`、`run_truck_loading.py`、`run_site.py`）。`run_fleet.py` は `excavator_phases` と `loader_phases` を書く |
| `timing_s` | 処理の内訳。`run_dig.py`、`run_truck_loading.py` は physics、terrain、support、grains、granular、vis、render。ほかのスクリプトは項目が違い、`machine`（`run_fleet.py` は `machines` と `trucks`）があり、support がない |
| `render_stats` | 非同期描画のワーカーの時間・遅れ・飛ばした回数 |
| `quality`, `quality_set`, `randomize_camera`, `camera_model`, `camera_post_s` | 品質プリセットと画像の後処理（`camera_post_s` は同期描画の後処理の累計） |
| `volume_rel_error` | 体積の収支の相対誤差。`run_scene.py` は、代わりに `volume_error_max_m3`（誤差の最大、m³）を書く |
| `motion`, `terrain_reaction_fed_back` | 機械の運動モデル（`dynamic` か `kinematic`）と、地形の反力を機械に返したか。運動学的な型の genesis_wl は `proxy`（バケットの代理の追従誤差、姿勢の飛び）も書く |
| `resistance` | 使った掘削抵抗のモデル（`simple` か `wedge`） |
| `relaxation` | 斜面の崩れ方（`isotropic` か `axis`） |
| `firm_soil` | 固い土（6.6節）。なければ `null`。`swell`、`cohesion_kPa`、`angle_deg`、最初の体積 `start_m3`、掘られたか崩れた量 `loosened_m3`（どちらも掘る前の体積） |
| `ground_grip` | 車輪と履帯の摩擦（6.8節）。`fixed` なら `null`。材料の値 `tire`、`track` と、機械ごとの記録（車輪か転輪の平均）: ゆるい土の上にいた時間の割合 `on_loose`、地面の上をすべった距離 `slid_m`、進んだ距離 `travelled_m` |
| `dig_area` | `run_site.py`、`run_scene.py`: 掘れる地面（6.7節）。なければ `null`。`area`、`soil`、壁がまっすぐ立つ高さ `wall_m`、いちばん深いセルの深さ `deepest_m`、地面より下の空間 `pit_m3`、機械が穴の上にいた時間（秒）`over_pit_s`。`--pit-entry` では、代わりに壁の上にいた時間 `over_wall_s` |
| `strip` | `run_scene.py --policy strip`（6.7節）: 機械の名前ごとに、終わりの段階 `phase` と層の数 `passes`、各段階の始まり `phases`、`phase_timeouts`、刃先を上げた時刻と高さ `stall_retries` |
| `trench` | `run_scene.py --policy trench`（6.7節）: バックホウの名前 `excavator`、終わりの段階 `phase` とサイクル数 `cycles`、各段階の始まり `phases`、`phase_timeouts`、ダンプトラックを避けた回数 `clearance` |
| `actuators` | 使った、指令への応答（4.6節）。`run_fleet.py` では機械の名前ごと、`run_scene.py` では各機械の項目の中 |
| `phase_timeouts` | 作業手順の段階のうち、タイムアウトで終わったもの（時刻と段階）。空なら発火していない |
| `machine_contacts` | `run_fleet.py`・`run_truck_loading.py`: 機械の作業具とダンプの接触の監視（報告だけ、[contacts.ja.md](contacts.ja.md) §3）。組ごとの `contact_ticks`・`max_depth_m`（作業具の衝突形状の点がダンプの部品の箱に入った深さ）・`worst`・`box_overlap_ticks`（保守的な箱の重なり。接触ではない）。複数台の動力学的な型は `physics`（ショベルの作業具の衝突形状に物理エンジンが出した接触力の tick 数・最大の力）。`run_scene.py`: 近づいた機械の組と、いちばん近い距離（10 Hz で調べる） |
| `truck_wall_colliders` | `run_truck_loading.py`: 荷台の 4 枚の壁を固定の衝突形状として置いたか（`GenesisWLConfig.truck_walls`、`--no-truck-walls` で外す）。運動学的な型のローダーは壁に当たらない（当たるのは粒と動力学的なローダー） |
| `timing_s.clash` | 接触の監視にかかった時間（`timing_s` の内訳の 1 つ） |
| `dynamic_summary.excavator.base_drift_max_m` など | 複数台・現場の動力学的なショベル: 開始の姿勢からの車体のずれの最大（m、`base_yaw_drift_max_deg`）と作業具の物理の接触（`work_contacts`） |
| `max_load_kg`（`run_dig.py`）、`max_payload_m3` / `max_vessel_m3`（`run_site.py`）、`truck_load_m3` など（`run_truck_loading.py`、4.2節） | 積載量（未校正） |
| `config` | `file` と `sha256`: 入力のファイル（なければ null）。`particles_sha256`: 粒子のプロファイル（なければ null）。`settings`: `config.toml` の中身 |
| `versions` | パッケージのバージョン（`run_dig.py`、`run_truck_loading.py`、`run_site.py`） |

### 9.3 動画の整理

今の実装の動画は `outputs/videos/current/` にあります（一覧は `outputs/videos/README.md`）。

動画をまとめて眺めるには、ギャラリーのページを作ります。

```bash
python scripts/make_video_gallery.py            # outputs/videos/GALLERY.md を作る
python scripts/make_video_gallery.py --animate all --columns 3
python scripts/make_video_gallery.py --video    # <video> プレーヤーで埋め込む
```

- 実行ディレクトリごとに節を分け、report.json の要約（機種、品質、RTF、積荷）とプレビューを並べます。プレビューは、`current/` が全体を早送りした GIF です（`legacy/` があれば静止画）。プレビューか「▶ 再生」を押すと、動画そのものが開きます。
- VS Code の Markdown プレビュー（`Ctrl+Shift+V`）で開いてください。
- プレビュー画像は `outputs/videos/.thumbs/` にキャッシュします。動画を足したら、もう一度実行してください。
- `outputs/videos/` に手元の機械モデルの動画があると、ギャラリーにも入ります。外部に出さないでください。

### 9.4 グラフの見方

ホイールローダーの `plot_motion.png`（`run_dig.py`。`scripts/plot_dig.py <出力フォルダ>` で作り直せる）:

![](images/cad_wl_plot_motion.jpg)

| 段 | 左 | 右 |
|---|---|---|
| 1 | 走行軌跡と土山の等高線（灰 = 初期、赤 = 最終） | 車速（指令・目標・実際） |
| 2 | 屈折角 | ブーム角 |
| 3 | バケット角 | 刃先の位置 |
| 4 | バケットの積載量 [kg] | 地形からバケットへの力 |

背景の色は作業工程（prepare、approach、crowd、curl、reverse、dump_raise、dump、done）を表します。

`run_site.py`（cad_backhoe・cad_backhoe20・cad_dozer・cad_truck）の `plot_site.png`（6パネル）:

| 位置 | 内容 |
|---|---|
| 左上 | 地形の変化（青 = 削った、赤 = 盛った）と、機械・道具の軌跡 |
| 上中 | 関節角 |
| 右上 | 車体の位置・速度、道具の高さ |
| 左下 | 材料の量: 道具の積載、荷台の積載、コンベヤの供給量 |
| 下中 | 地形からの抵抗（運動学的な型では計算だけで、機械には返さない） |
| 右下 | リアルタイム性: 制御1ステップの処理時間と、50 ms の予算の線 |

ダンプ積込みの `plot_truck.png`（`run_truck_loading.py`）:

![](images/plot_truck_cad_wl.jpg)

### 9.5 リアルタイム性のグラフ

`plot_realtime.png`（`run_dig.py`）は3段です。

- 上段: 制御1ステップの処理時間。赤い破線（50 ms）より下なら、そのステップは実時間に間に合っています。
- 中段: 1秒ごとの RTF。
- 下段: 処理時間の内訳。

| 内訳 | 意味 |
|---|---|
| physics | Genesis の物理ステップ |
| terrain | T0 地形の切削・緩和 |
| support | 車輪の支持パッチ |
| grains | 剛体粒プール |
| vis | 表示メッシュの更新 |
| render | カメラの描画 |
| policy/log/other | 上位の制御、ログ、そのほか |

### 9.6 `log.csv` の見方

`log.csv` は制御周期（50 ms）ごとに1行で、時刻、工程、位置、関節角、指令、積載、力、時間の内訳が入ります。列名は1行目です。表計算ソフトで開けます。pandas は `sim` extra に入っていないので、次は標準の `csv` を使う例です。

```python
import csv
rows = list(csv.DictReader(open("outputs/site/cad_backhoe/log.csv")))
print(rows[100]["t"], rows[100]["phase"], rows[100]["q_boom"], rows[100]["payload_m3"])
```

掘削抵抗のモデルが `wedge` のとき、`run_dig.py` と `run_site.py` は掘削の力の内訳を加えます（どれも最後の物理 tick の値）: `R_wedge_kN`（土のくさび）、`R_speed_kN`（土の加速）、`R_edge_kN`（刃先か歯の貫入）、`R_fill_kN`（バケットに滑り込む土）、`R_breakout_kN`（上に動く刃先がせん断する土）。最初の 4 つは水平に、`R_breakout_kN` は下向きに働きます。掘削の力は、この 2 つのベクトルの和に `R_low_speed`（停止の近くの係数）を掛けた値です。`R_vertical_kN` はくさびの力の鉛直の成分で、掘削の力には入りません。`R_depth_m`、`R_edge_depth_m`、`R_rake_deg`、`R_failure_deg` は計算に使った形です。動力学的な型で機械に加わる力は、上限と変化の速さの制限のため、この値と違うことがあります。土の値は未校正です。

---

## 10. 計測・補助スクリプト

表の所要時間は、確認済みの PC でのおおよその目安です。

| スクリプト | 用途 |
|---|---|
| `bench_realtime.sh`, `bench_summary.py` | カメラ台数・解像度ごとのリアルタイム性の計測と集計（約40分） |
| `bench_async_render.sh`, `bench_async_summary.py` | 同期・非同期描画の比較（約25分） |
| `bench_render_parallel.sh`, `bench_parallel_summary.py` | 描画10 Hz とプロセス並列（約45分） |
| `bench_rock_pool.sh`, `bench_rock_vla.sh`, `bench_rock_summary.py` | 剛体粒プールの大きさとコスト（約55分）と、粗い岩・カメラ付きの描画10 Hz とプロセス並列（約20分） |
| `bench_breakdown_svg.py` | 時間の内訳の図 |
| `bench_truck_step.py` | ダンプトラックの段差乗り越え（剛体とサスペンションの比較）。`--heights`, `--speed`, `--length`, `--payload`, `--out` |
| `run_matrix.sh` | ホイールローダー `cad_wl` ×材料を一括で実行（数十分。cad_backhoe・cad_backhoe20・cad_dozer・cad_truck は含まない） |
| `plot_dig.py <出力フォルダ>` | `log.csv` と `report.json` から `run_dig.py` のグラフを作り直す |
| `calibrate_dig_boom.py`, `calibrate_bucket_kinematics.py` | 掘削時のブーム角（例: `calibrate_dig_boom.py cad_wl -0.04,0,0.02,0.04`）、バケットの運動学の校正 |
| `make_gif.py` | 動画から GIF（5.6節） |
| `make_gallery.py` | デモ動画集 [gallery.ja.md](gallery.ja.md) を作る（`--gifs` で GIF の切り出し、`--check` で古くないかの確認） |
| `make_youtube_reel.py` | gallery.md の代表を 1 本につないだ YouTube 用の動画（隅に題目・条件・RTF）、チャプター、概要欄、`youtube.toml` の開始時刻（`--dry-run`、`--update-toml`。[demo_videos.ja.md](demo_videos.ja.md#youtube-の動画)） |
| `measure_machine_response.py` | 機械レベルの指令の段階応答（アクセル、ブレーキ、ブーム、バケット、ステアリング）。SIM 時間、平地。`--machine`、`--out` |
| `ros2_docker.sh`, `bench_ros2_bridge.py` | ROS 2 のイメージのビルド・テスト・遅れの計測（[ros2.ja.md](ros2.ja.md)） |
| `benchmarks/bench_numba_*.py`, `benchmarks/bench_camera_postprocess.py`, `benchmarks/bench_kinematics_fk.py` | numba のカーネルと NumPy の関数ごとの時間（Genesis なし。`benchmarks/` にある。使い方は [benchmarks/README.ja.md](../benchmarks/README.ja.md)） |

計測は1本ずつ順番に実行してください（重い処理を重ねると値が変わります）。結果は `docs/rtf_matrix.ja.md` に、バージョン・コマンドと一緒に記録します。

---

## 11. テスト

```bash
env -u PYTHONPATH PYTHONPATH=src python -m pytest -q
ruff check src tests scripts
```

スキップは、Genesis・GPU・ROS 2（rclpy）・OptiX・手元の機械モデルなどが無いときに飛ばす項目です。下の表は主なテストだけで、全部ではありません（`tests/` を見てください）。

| テスト | 内容 |
|---|---|
| `test_contract.py`, `test_cli.py` | 契約・実行ループ・Mock・CLI |
| `test_terrain_t0.py`, `test_terrain_modes.py` | T0 地形、道具モード、体積の保存 |
| `test_scene_assets.py`, `test_atomic_write.py` | 表示用メッシュ、ファイルの書き込み |
| `test_genesis_wl.py` | ホイールローダーのバックエンド（岩の非表示、`--quality camera` の解像度など） |
| `test_async_render.py` | 非同期描画 |
| `test_truck_loading.py` | トラック積込み |
| `test_site_machines.py` | `run_site.py` の建機（cad_backhoe の順運動学・逆運動学、assets/models がなければスキップ） |
| `test_fleet.py` | 複数台デモ（CAD の組、運動学的な型） |
| `test_dump_truck_physics.py` | ダンプの剛体（法面で止まる、荷重のつり合い、段差での揺れ） |
| `test_rendering.py` | 品質プリセット、画像の後処理、地形の色、レイトレーサ用パレット |
| `test_genesis_machine.py` | Genesis の WL を `MachineCommand` で動かす（加速・停止、ブームの保持、期限切れ、拒否） |
| `test_target_tracking.py` | 目標値の追従（`coaria.control`）。Mock と、Genesis の cad_wl の1つの試験 |
| `test_ros2_config.py` | ROS 2 の domain の確認、受け渡しの枠（ROS なしで動く） |
| `test_ros2_bridge.py`, `test_ros2_tracking.py` | ROS 2 のブリッジ・追従のノード。rclpy がないとスキップ（Docker の中で実行、[ros2_internals.ja.md](ros2_internals.ja.md) §10） |
| `test_extension_points.py` | 地形の拡張点（`terrain/protocol.py`） |
| `test_numba_*.py` | numba のカーネルと NumPy の実装の一致（地形はビット単位）、numba がない・`COARIA_*_KERNEL=numpy` のときの NumPy への切り替え |
| `test_raytracer.py` | レイトレーサに写したメッシュ（色・位置・更新・非表示）。OptiX がなければスキップ。WSL2 では `COARIA_OPTIX_DIR` を付けて実行 |
| `test_nyx_mirror.py`, `test_nyx_urdf.py`, `test_nyx_scene.py` | `--renderer nyx` のメッシュの変換、面の数の枠、2 つのソルバーの連結、場面から Nyx へ渡すもの、使えない組み合わせの拒否（Nyx なしで動く。画像は自動では試験していない） |

---

## 12. 上位の制御・バックエンドを追加する

### 12.1 上位の制御

`coaria.core.interfaces.Policy` を満たすクラスを作ります。

```python
from coaria.core.contracts import Action, Observation

class MyPolicy:
    def __init__(self, period_ns: int) -> None:
        self.period_ns, self.seq = period_ns, 0

    def reset(self) -> None:
        self.seq = 0

    def act(self, obs: Observation) -> Action:
        self.seq += 1
        return Action(stamp=obs.stamp, valid_until_ns=obs.stamp.ns + 2 * self.period_ns,
                      sequence=self.seq, target_vehicle_velocity=1.0)
```

- 入力は `obs.state` と `obs.sensors` だけにする。
- `valid_until_ns` は観測の時計で決める。
- 学習済みモデル（torch など）は上位の制御の中に閉じ込め、`core` に依存させない。

### 12.2 バックエンド

- 実機・別のシミュレーター: `RobotBackend`（`capabilities`、`connect`、`disconnect`、`observe`、`send_action`）を満たす。
- シミュレーター: さらに `SimulationBackend`（`reset`、`step`）を満たす。実機に `step` / `reset` を求めない。
- 例: `coaria.backends.mock.MockBackend`（最小）、`genesis_wl.GenesisWheelLoaderBackend`。

### 12.3 カメラを足す

- 固定の視点は、設定の `camera_fixed` に名前と `(位置, 注視点)` を入れ、`cameras` にその名前を入れる。
- 機械に追従する視点は、`wl_visuals.camera_poses`（ホイールローダー）か、`genesis_fleet.FOLLOW_CAMERAS`（複数台）に足す。

---

## 13. 困ったとき

| 症状 | 対処 |
|---|---|
| `ModuleNotFoundError: coaria` | `PYTHONPATH=src` を付ける |
| `tomllib` がないと言われる | システムの Python 3.10 で実行している。venv（Python 3.12）を有効にする（`source .venv/bin/activate`） |
| `.dae` のメッシュが出ない | `.dae` は pycollada で読む。pycollada は `sim` extra に入っているので、`uv pip install --python .venv/bin/python -e '.[dev,sim]'` をやり直す |
| 手元だけのモデル（`--machine <name>`。ROS ブリッジは `--model <name>`）が選べない、関連するテストがスキップされる | 機械モデルが手元にない（2.4節）。`cad_wl` を使う |
| GPU バックエンドで CUDA が見つからない | `export LD_LIBRARY_PATH=/usr/lib/wsl/lib`（WSL） |
| RTF が低い、動画が遅い・カクカクする | カメラを減らす、`--res 320x180`、`--quality fast`、`--render async-drop`、`--camera-hz 10`、`--no-shadow`、`--no-scenery`、`--grains` を減らす（`--grains 0` で高さ場だけ） |
| `--quality camera` で実時間に間に合わない | 想定どおり（5.4節）。データ収集は `--render async` で lockstep にする |
| 複数台デモで `Neutral robot position (qpos0) exceeds joint limits` | 運動学的な型の機械（バックホウ・ホイールローダー）の機械モデルが出す警告。動作には影響しない（確かめた範囲） |
| 動画の色・明るさがカメラごとに違う | `--randomize-camera` の効果。揃えたいときは外す |
| ダンプが「blocked」で止まる | 法面などに当たって、3秒で0.5 m 進めなかった。経路（`TruckRoute`）を見直す |

---

## 14. 制限と未対応

- LeRobot は、データセットの記録と変換だけです。学習したモデルで動かす経路は未実装です。ROS 2 のアダプタは Docker の中だけで確認しています（[ros2.ja.md](ros2.ja.md)、`src/coaria/adapters/README.ja.md`）。
- 契約（Action の意味・符号・正規化・周期、センサー、時刻）は、連携先（実機側）と合意するまで暫定版です。
- 性能の数値は、記載の条件での各1回の計測です。RTF ≥ 1（センサー・ROS 込み）は目標で、未達の条件があります。
- 土砂は T0（高さ場）で、既定ではその上に剛体粒プール（局所の剛体の粒。`--grains 0` で T0 だけ）が載ります。局所の MPM の粒子（`--granular mpm`、GPU）は実験的です（[granular_entities.ja.md](granular_entities.ja.md)）。地形全体の MPM は使っていません。
- 描画:
  - レイトレーサ（`--renderer raytracer`）はオフライン用です（[rtf_matrix.ja.md](rtf_matrix.ja.md) §4.1 (c)）。WSL2 では、Linux 版 OptiX を手元に置く必要があります（5.5節）。バッチ描画（Madrona）は未検証です。
  - 画像の後処理の値は、実カメラに合わせていません。
- 複数台デモ:
  - バックホウ・ホイールローダーは、運動学的な型（`--motion kinematic`）ではトラックと衝突しません。
  - ダンプの後ろ2軸は独立のばねで、ボギーではありません。
- 積載量・力・材料の値は未校正です。

関連: [README](../README.ja.md)、[demo_motion.ja.md](demo_motion.ja.md)、[rtf_matrix.ja.md](rtf_matrix.ja.md)、[realtime_performance.ja.md](realtime_performance.ja.md)、[interface_contract.ja.md](interface_contract.ja.md)。
