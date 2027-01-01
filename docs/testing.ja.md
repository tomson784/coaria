# テスト

[English](testing.md) | 日本語

この文書は COARIA のテストをまとめます。何を確かめているか、どの環境が要るか、どう実行するか、何を確かめていないかを書きます。テストの書き方と変更のルールは [CONTRIBUTING.ja.md](../CONTRIBUTING.ja.md) にあります。

## 目次

<!-- toc:start -->
- [1. 概要](#1-概要)
- [2. 環境と実行方法](#2-環境と実行方法)
- [3. テストがスキップされるとき](#3-テストがスキップされるとき)
- [4. 何をテストしているか](#4-何をテストしているか)
- [5. 確かめ方の種類](#5-確かめ方の種類)
- [6. pytest 以外の確認](#6-pytest-以外の確認)
- [7. 結果](#7-結果)
- [8. 確かめていないこと](#8-確かめていないこと)
<!-- toc:end -->

## 1. 概要

- テストは `tests/` にある pytest のテストです。テスト項目の数は環境で変わります。今の数は `pytest --collect-only -q` で分かります。
- 環境に無いものが要るテストは、失敗ではなくスキップになります（§3）。`[dev]` だけの環境でも、すべてのテストモジュールを収集できます。
- pytest のほかに、ruff（lint）といくつかの確認コマンドを使います（§6）。
- ベンチマーク（`scripts/bench_*`、`scripts/rtf_sweep.py`）は性能を測るものです。合否は無く、テストには含めません。結果は [rtf_matrix.ja.md](rtf_matrix.ja.md) にあります。

全体を実行した結果は §7 にあります。

## 2. 環境と実行方法

| 環境 | インストール | 実行されるもの |
|---|---|---|
| Core | `pip install -e '.[dev]'`（Python 3.11 以上） | 標準ライブラリだけで動くテスト。契約、CLI、Mock、スキーマ、文書の確認。CI の `core` ジョブがこの一覧を実行します |
| GPU なし | `pip install -e '.[dev,test]'`（Python 3.12 以上） | GPU、Genesis、ROS 2 が要らないもの全部（NumPy、trimesh など）。numba は入らないので、numba のテストはスキップされます。CI の `test` ジョブです |
| シミュレーター | GPU のある `[sim]` 環境（[manual.ja.md](manual.ja.md) §2） | ROS 2 以外の全部。Genesis のバックエンド、描画、センサー、シミュレーターの中の地形と粒 |
| ROS 2（Docker） | Docker イメージ（[ros2_internals.ja.md](ros2_internals.ja.md) §10） | ROS 2 のブリッジ、ノード、E2E のテスト（下のコマンド） |

シミュレーターの環境では次のように実行します。

```bash
env -u PYTHONPATH PYTHONPATH=src python -m pytest -q
ruff check src tests scripts
```

- `env -u PYTHONPATH` は、source した ROS 2 環境の pytest プラグインを読み込まないためです（[CONTRIBUTING.ja.md](../CONTRIBUTING.ja.md#テストと-lint)）。
- `-rs` を付けると、スキップの理由をすべて表示します。
- レイトレーサーのテストには OptiX が要ります。WSL2 では `COARIA_OPTIX_DIR` を設定します（[manual.ja.md §5.5](manual.ja.md#55-レイトレーサ--renderer-raytracer)）。

ROS 2 のテストはコンテナの中で実行します。引数にテストファイルが無いとき（引数なし、または `-rs` などのオプションだけ）は、それぞれ既定のファイルを実行します。`tests/…` の形でテストファイルを渡すと、既定のファイルを使いません。

| コマンド | イメージ | 既定のファイル |
|---|---|---|
| `scripts/ros2_docker.sh test` | Mock の ROS 2 | `test_ros2_config.py`、`test_ros2_bridge.py` |
| `scripts/ros2_docker.sh test-genesis` | Genesis の ROS 2 | `test_ros2_config.py`、`test_ros2_genesis.py` |
| `scripts/ros2_machine_io.sh test` | 機械 I/O | `test_ros2_machine_io_bridge.py`、`test_ros2_machine_io_nodes.py` |
| `scripts/ros2_machine_io.sh test-genesis` | 機械 I/O | `test_ros2_machine_io_genesis.py` |
| `scripts/ros2_ext_topics.sh test` | 外部トピックブリッジ | `test_ext_topics_mapping.py`、`test_ros2_ext_topics_bridge.py` |
| `scripts/ros2_simple_teleop.sh test` | Genesis の ROS 2（`coaria:ros2-genesis`） | `test_simple_teleop_mapping.py`、`test_ros2_simple_teleop.py`（[ros2_internals.ja.md](ros2_internals.ja.md) §19.4） |

- 機械 I/O のイメージ（`coaria:ros2-mio`）には、Genesis、`coaria_msgs`、`coaria_io_msgs` が入っています。ROS 2 のテストのほとんどは、ここで `scripts/ros2_machine_io.sh test-genesis <ファイル>` として実行します。Genesis のイメージ（`coaria:ros2-genesis`）には `coaria_io_msgs` が無いので、センサー、LiDAR、機械 I/O のテストはスキップされます。
- カメラ転送のテストには、イメージ `coaria:ros2-camcomp` が要ります（[ros2_sensors.ja.md](ros2_sensors.ja.md) §15.8）。`docker compose -f docker/compose.ros2-mio.yaml -f docker/compose.ros2-camcomp.yaml run --rm mio python3 -m pytest -q tests/test_ros2_camera_transport.py` で実行します。
- （任意の拡張）外部トピックブリッジのテストにはそのメッセージのパッケージが要り、`scripts/ros2_ext_topics.sh test` だけで実行します。ほかのイメージに渡さないでください。そこではモジュール単位のスキップが、セッション全体をスキップさせます（`tests/conftest.py` を参照）。

## 3. テストがスキップされるとき

| 条件 | 方法 |
|---|---|
| パッケージが無い（NumPy、trimesh、PyYAML、numba、Genesis、torch、rclpy、PyAV、matplotlib など） | テストの中の `pytest.importorskip` |
| GPU が無い、OptiX が無い | デバイスや `raytracer_available()` による `skipif` |
| 機械の記述が無い | モデルによる `skipif`（たとえば `assets/models` を取得していないとき） |
| ROS 2 の CLI や画像転送のプラグインが無い | カメラ転送のテストの `skipif` |
| メッセージのパッケージ（`coaria_io_msgs`、外部トピックブリッジのもの）が無い | import の失敗によるモジュール単位の `skipif`（機械 I/O、外部トピックブリッジのテスト） |
| X11 の画面が無い（`/tmp/.X11-unix` が無い。コンテナの中など） | `test_simple_teleop_viewer_script.py` の `skipif` |
| 決まったコンテナの中ではない | コンテナのエントリーポイント（`test_ros2_config.py`）、環境変数 `COARIA_MIO_CONTAINER`（`test_ros2_machine_io_bridge.py`）、`COARIA_EXT_TOPICS_CONTAINER`（`test_ros2_ext_topics_bridge.py`）による `skipif` |

- 手元の機械モデル（配布しないモデル、[machine_io.ja.md](machine_io.ja.md) §11）は使いません。`tests/conftest.py` のフィクスチャーが、テストごとにオプトインの変数 `COARIA_ALLOW_PRIVATE_MODELS` を消します。この変数を設定するのは、オプトインそのもののテストだけです。
- スキップは失敗ではありません。GPU や ROS 2 の無い実行では、その部分は確かめていません（§8）。

## 4. 何をテストしているか

| 分野 | 確かめていること | 例 |
|---|---|---|
| 契約と Core | Action / Observation の契約、実行ループ、Mock、CLI、契約 0.4.0 の非推奨の名前、時間の内訳、フェーズのタイムアウト、ファイルの書き込み、Backend の共通部品の import のルールと import のパス | `test_contract.py`、`test_cli.py`、`test_naming_compat.py` |
| 機械と運動 | 組み込みの機械の表、駆動モデル、関節指令（期限切れ、拒否、保持）、各 CAD 機の運動学的な型と動力学的な型、ダンプトラック、車輪の支持、サスペンション、経路追従、目標値の追従、トラック積み込み、接触、何もしない上位の制御（`--policy idle`） | `test_machine_contract.py`、`test_genesis_machine.py`、`test_site_dynamic.py`、`test_dump_truck_physics.py` |
| 地形 | T0 の高さ場、体積台帳（保存）、作業具のモード、高速経路、道具 1 つの地形の 1 ステップ、荷台の材料の出入り、荷台の縁、隙間 | `test_terrain_t0.py`、`test_terrain_modes.py` |
| 粒と粒子 | 剛体粒プール、シーンの中の粒プールと道具の代理、粗い粒、MPM の設定、再利用とリセット、積荷の山、バケットの中の岩 | `test_rigid_grain_pool.py`、`test_granular_coarse.py`、`test_payload_heap.py` |
| センサー | カメラ（フレーム、内部パラメーター、符号化）、深度、LiDAR（高さ場への光線計算、機械とトラックのメッシュへの光線計算、ラベル、ワーカー）、IMU、センサー構成 | `test_lidar_mesh.py`、`test_depth_camera.py`、`test_sensor_suite.py` |
| 描画 | 描画の軸（`--renderer`、`--quality`）、非同期と遅延の読み出し、レイトレーサーのメッシュ、表示用メッシュ、作業具の板と外形、描画の分割と再利用 | `test_render_axes.py`、`test_async_render.py`、`test_raytracer.py` |
| numba のカーネル | numba のカーネルが NumPy の実装と同じ結果になること（地形はビット単位で一致）、NumPy への切り替え、スレッド、キャッシュ | `test_numba_terrain_heightfield.py`、`test_numba_kinematics_fk.py` |
| 機械パッケージ | パッケージの形式 1 と 2（custom の種類）、確認ツール、パッケージの読み込み、拡張点、手元の機械モデルのルール | `test_machine_package.py`、`test_machine_package_custom.py`、`test_private_models_optin.py` |
| 機械 I/O | RAW 指令のプロファイルとスキーマ、アクチュエーター、エンコーダー、較正、閉ループ、CAN の符号化 | `test_machine_io_profile.py`、`test_machine_io_closed_loop.py`、`test_can_codec.py` |
| ROS 2 | ドメインの確認、ブリッジ、メッセージの変換、センサーのバッファ、C++ のフロントエンド、機械 I/O のノード、外部トピックブリッジ、簡単な遠隔操作、上位の制御の側に Ground Truth を渡さないこと | `test_ros2_config.py`、`test_ros2_bridge.py`、`test_gt_isolation.py` |
| デモと開発用のツール | デモの一覧と自動確認、動画集、YouTube のリールとシリーズ、動画の網羅、RTF 計測ツール、岩のベンチマークの集計、動きの記録、実行の記録 | `test_demo_manifest.py`、`test_gallery.py`、`test_youtube_series.py` |
| リポジトリのルール | 利用者向けの文書が両方の言語で同じ見出しを持つこと、相対リンクの先が追跡されたファイルであること、目次が最新であること、追跡されたファイルにコミット ID が無いこと、文が今の状態だけを書いていること、文書サイトのページの準備とリンク | `test_docs_pairing.py`、`test_docs_toc.py`、`test_no_commit_ids.py`、`test_current_state_text.py` |

## 5. 確かめ方の種類

- **単体テスト**: 一つの関数やクラスを、決まった入力で確かめます（スキーマ、変換、カーネル）。
- **基準と同じ結果**: numba のカーネルを NumPy と比べます。C++ のフロントエンドを rclpy のブリッジと比べます。
- **許容幅つきの物理的な妥当さ**: 短いシミュレーションを動かし、範囲に入るかを見ます。たとえば体積台帳が保存されること、指令の無い機械が流れないこと、トラックが斜面で止まること、指令の期限が切れた後に保持した関節が範囲内に留まることです。許容幅は壊れたことを見つけるためのもので、実機に合わせて較正したものではありません。
- **設計のルール**: Core と駆動モデルが Genesis、ROS 2、torch、numba なしで import できること。上位の制御の側のモジュールが Ground Truth を読まないこと（`test_gt_isolation.py`、`test_machine_contract.py`）。
- **E2E**: ノードやブリッジをコンテナの中で動かし、トピックを確かめます（ROS 2 のテスト、外部トピックブリッジ、遠隔操作）。
- **文書とリポジトリ**: §4 の最後の行です。

## 6. pytest 以外の確認

| 確認 | コマンド | 確かめること |
|---|---|---|
| Lint | `ruff check src tests scripts` | 書き方と単純な誤り（CI の `lint` ジョブ） |
| 目次 | `python scripts/update_doc_toc.py --check` | 目次が最新であること（`--check` は何も変更しません） |
| 動画集 | `python scripts/make_gallery.py --check` | 動画集のページが設定と一致すること |
| 機械パッケージ | `python -m coaria.machines.check <パッケージ> [--run N]` | パッケージが読み込めること、関節と符号、`--run` を付けると短い実行（[extending/tutorial_own_machine.ja.md](extending/tutorial_own_machine.ja.md)） |
| 動きの記録（開発用） | `scripts/dev_golden.py capture --label <名前>`、`scripts/dev_golden.py diff <a> <b>` | リファクタリングの前と後で比べます。短い決まった実行（CPU、固定の種、LiDAR の点群は記録しない）を制御の 1 ステップごとに記録し、項目ごとに比べます（違いがあると `diff` は 1 で終わります） |
| ROS 2 の出力の記録（開発用） | `scripts/dev_ros2_wire.py capture --label <名前>`、`scripts/dev_ros2_wire.py diff <a> <b>` | ROS 2 ブリッジのリファクタリングの前と後で比べます。短い実行で送ったトピック、サービス、QoS、lockstep のメッセージを記録し、比べます（違いがあると `diff` は 1 で終わります）。`coaria_io_msgs` の入ったコンテナで動かします（[ros2_sensors.ja.md](ros2_sensors.ja.md) §15.8） |
| デモの実行 | `scripts/demo_checks.py`（`scripts/demos.py` から呼ばれます） | 録画したデモの、荷こぼれ、作業具をすり抜けた粒、体積台帳。結果は NG か 注意（見て確かめる）です |

## 7. 結果

- [manual.ja.md](manual.ja.md) §2.1 のシミュレーターの環境（GPU あり、OptiX なし、ホストに ROS 2 なし）で、テストのファイルごとに別のプロセスで、3 つずつ同時に実行（描画のワーカーのプロセスを使うファイルは 1 つずつ）: 成功 3588、スキップ 245、失敗 0、約 19 分。スキップのほとんどは rclpy が要る ROS 2 のテストです。これらは Docker イメージで実行します（§2）。
- CI（`.github/workflows/ci.yml`）は、`main` への push と `main` への pull request のたびに、`lint`、`core`、`test` のジョブを実行します。CI には GPU、Genesis、ROS 2 がありません。
- Docker イメージの中の ROS 2 のテスト（WSL2、Docker Desktop。ソースはマウント）。「ROS 2 の一式」は、外部トピックブリッジのファイルを除くすべての `tests/test_ros2_*.py` と、`test_target_tracking.py`、`test_truck_loading.py`、`test_camera_info_pinhole.py`、`test_ego_camera.py`、`test_gt_isolation.py`、`test_machine_contract.py` です。

| コマンド | ファイル | 結果 | 時間 |
|---|---|---|---|
| `scripts/ros2_docker.sh test`（Mock） | `test_ros2_config`、`_bridge`、`_tracking`、`_convert`、`_cpp_frontend`、`test_target_tracking` | 成功 163、スキップ 18 | 59 秒 |
| `scripts/ros2_machine_io.sh test` | 既定 | 成功 35 | 29 秒 |
| `scripts/ros2_machine_io.sh test-genesis` | 既定 | 成功 4 | 32 秒 |
| `scripts/ros2_machine_io.sh test-genesis` | ROS 2 の一式 | 成功 571、スキップ 15、xfail 1 | 13 分 37 秒 |
| camcomp のイメージ（§2） | `test_ros2_camera_transport.py` | 成功 13 | 10 秒 |
| `scripts/ros2_ext_topics.sh test` | 既定 | 成功 56 | 64 秒 |
| `scripts/ros2_ext_topics.sh test` | `test_ext_topics_mapping`、`test_ros2_ext_topics_bridge`、`_samples`、`_e2e` | 成功 75 | 6 分 25 秒 |
| `scripts/ros2_simple_teleop.sh test` | 既定 | 成功 28 | 86 秒 |
| `scripts/ros2_docker.sh test-genesis` | ROS 2 の一式 | 成功 451、スキップ 135、xfail 1 | 4 分 58 秒 |

- Mock のイメージのスキップ 18 件は、このイメージに Genesis が無い（5 件）、trimesh が無い（2 件）、`assets/models` をマウントしていない（10 件）ためと、手元の機械モデルを入れたコンテナだけのテスト 1 件です。この 1 件以外の 17 件は、機械 I/O のイメージ（ROS 2 の一式）で実行しています。
- 機械 I/O のイメージのスキップ 15 件は、カメラ転送のテスト 13 件と圧縮した画像のテスト 1 件（`test_ros2_scene_options.py`）（どちらも camcomp のイメージで実行）と、手元の機械モデルを入れたコンテナだけのテスト 1 件（実行していません）です。xfail の 1 件は失敗が期待どおりのものです。調整していないトラック積み込みのサンプルが荷台を外します（`test_ros2_truck_loading_genesis.py`）。
- Genesis のイメージのスキップ 135 件は、ほとんどが `coaria_io_msgs` が無いためです。

## 8. 確かめていないこと

- CI は Genesis のバックエンド、GPU での描画、ROS 2 のブリッジを実行しません。これらはローカルと Docker イメージで実行します（§7）。
- 全体を実行したのは、[manual.ja.md](manual.ja.md) §2.1 の環境だけです。
- 性能はベンチマークで測ります。テストでは確かめません。
- 実機に接続するテストはありません。
- テストしていない場合があります。たとえば、ネイティブの Linux の X11 での Genesis のビューアーと、ビューアーを使った lockstep です（[ros2.ja.md](ros2.ja.md) §19.5）。
