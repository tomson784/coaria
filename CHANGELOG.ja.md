# 変更履歴

[English](CHANGELOG.md) | 日本語

このプロジェクトの主な変更をこのファイルに記録します。形式は [Keep a Changelog](https://keepachangelog.com/ja/1.1.0/) に従います。版の番号は [Semantic Versioning](https://semver.org/lang/ja/) に従います。1.0 より前は、どの版でも API と契約が変わることがあります。

詳しい開発の経過（コマンド、計測、未解決のこと）は、メンテナーの手元の作業記録として、リポジトリの外に置いています。

## [Unreleased]

- ホイールローダー、1 台の現場の機械（`run_site.py`）、複数台（`run_fleet.py`）の実験的な描画 `--renderer nyx`（Nyx のパストレーシング、素の Linux、別の venv か Docker のイメージ `docker/Dockerfile.nyx`）。

## [0.1.0] - 未リリース

この最初の公開版には、まだタグを付けていません。0.1.0 の項目には、タグを付けたときに日付を入れます。

最初の公開版（まだリリースしていません）。リポジトリに含むものの要約です。

- フレームワークに依存しない Core: 時刻の領域・epoch・sequence・有効期限を持つ観測と機械レベルの指令の契約、Mock のバックエンド、CLI（`coaria`）。契約は、連携先（実機側）と合意するまで暫定です。
- Genesis のバックエンド（ホイールローダー、cad_backhoe・cad_backhoe20・cad_dozer・cad_truck、複数台）。T0 地形（高さ場、体積の台帳、簡易反力）、剛体粒のプール、任意の局所の粒子法のソルバーを持ちます。
- T0 のバケット: バケットの外側（底板・背板・側板）が押す材料は、積まずに脇へ押しのけます。積むのは開口部が掃引した分だけです。
- T0 のブレード: おもに下向き、または長さの方向に動くブレードは、材料を脇へ押しのけます。これは低域通過した刃先の速度で判定します（時定数 0.2 s、暫定）。
- カメラ（描画の品質プリセット、非同期と遅延の読み戻し）、深度カメラ、LiDAR、IMU、GNSS のモデル。
- ROS 2 のアダプタ: SIM ブリッジ、POSIX 共有メモリを使う C++ の前段、機械の入出力のプロファイル、外部トピックブリッジ（com3_msgs は含みません）。
- `assets/models/` の CAD の機械のモデル（ホイールローダー、バックホウ、ブルドーザー、ダンプトラック、ベルトコンベア）。
- MJCF の書き出しから変換した 20t クラスのバックホウ（`cad_backhoe20`。`scripts/mjcf_to_urdf.py`）。物理と運動学の型を持ち、`run_site.py` で動きます（関節レベルの指令、センサーセット）。
- Apache License 2.0（`LICENSE`、`NOTICE`、`REUSE.toml`）。ライセンスの情報は `pyproject.toml` と ROS 2 の `package.xml` にも書いています。
- コミュニティのファイル: `CONTRIBUTING.md`、`CODE_OF_CONDUCT.md`、`SECURITY.md`、`CITATION.cff`、issue と pull request のテンプレート。
- `test` の extra（GPU を使わないテストの依存）と、`lint`、`core`（標準ライブラリだけ）、`test`（GPU・Genesis・ROS 2 なし）のジョブを持つ CI。numpy・trimesh・PyYAML を使うテストは、それらがない環境ではきれいにスキップするので、`dev` の extra だけの venv でもすべてのテストのモジュールを収集できます。
- 手元だけの機械の記述は、git の管理外のマニフェスト（`configs/local/local_models.toml`、例は `configs/local_models.example.toml`）で場所を示します。名前（`local_` で始めます）と COARIA がそれらに使う数値もマニフェストに書き、追跡するコードはどれの名前も持ちません。マニフェストの項目はどれも配布しないモデルとして扱います（`COARIA_ALLOW_PRIVATE_MODELS=1` のときだけ扱います。Docker では置き場所を `COARIA_LOCAL_ASSETS` で指します）。
- `sim` の extra は numba 0.68.1 に固定しています。LiDAR のメッシュのレイキャストのカーネルと、CPU のカーネル（地形、車輪の支持、運動学、カメラのセンサーモデル、積荷の山の表示）に使います。CPU のカーネルには NumPy の代わりの実装があり、`COARIA_*_KERNEL=numpy` で NumPy を使わせられます。
- デモのスクリプトは、カメラの遅延の読み戻しを既定にしています（RTF を優先。`--viewer` のときは、`run_dig.py`、`run_site.py`、`run_truck_loading.py` は同期を使います）。Python の API の既定は同期のままです。
- `run_dig.py`、`run_site.py`、`run_truck_loading.py`、`run_fleet.py` の `--policy idle`: 機械はフィールドで止まったままです。
- YouTube のリールとシリーズの動画、ギャラリーのツール（`scripts/make_youtube_reel.py`、`scripts/make_youtube_series.py`、`scripts/make_gallery.py`）。
- デモとテストは CAD の機械を使います。
- 機械パッケージ: ソースツリーの外のディレクトリから、自分の機械（URDF と `coaria_machine.toml`）を入れます。`COARIA_MACHINE_PATH` か `--machine-file` で見つけます。確認ツールは `python -m coaria.machines.check <package> [--run S]` です。サンプルは `examples/machine_package/` にあります。[チュートリアル](docs/extending/tutorial_own_machine.ja.md)、[書式](docs/extending/machine_package_format.ja.md)。
- 独自の機構の機械: 機械パッケージの format 2 と種類 `custom` です。関節ごとに `position`・`velocity`・`torque` のどれかで直接駆動します（油圧シリンダーは描くだけです）。サンプルは、横に捨てるバケットのずり出しローダー（`examples/machine_package/sample_mucking_loader`）です。
- 標準のメッセージで動かすサンプル: `geometry_msgs/Twist` と `sensor_msgs/JointState` を、ブリッジの `MachineCommand` に変える中継ノードと、それを Docker で起動する `scripts/ros2_simple_teleop.sh` です。`up --viewer` で、Genesis のビューアの窓で見ながら動かせます（確かめたのは WSL2 だけ）。[docs/ros2.ja.md §19](docs/ros2.ja.md#19-標準のメッセージで動かすサンプル)。
- 機械の入出力の例のプロファイル `wl_ecu_example` は、公開資料の信号の形式（Danfoss PVE の PWM のデューティ比、SAE J1939 の EEC2）を使います。例は特定の機械に対応しません。[docs/machine_io.ja.md §4.1](docs/machine_io.ja.md)。
- 文書: すべての文書に目次があり、利用者向けの文書は英語と日本語の対です。テストの説明（[docs/testing.ja.md](docs/testing.ja.md)）があります。

既知の制限: 文書の性能の値は、書いてある条件での 1 台の環境の計測です。

### 契約 0.4.0 の名前

契約 0.4.0（名前の変更。古い名前も受け付けます）:

- `Capabilities.state_source` の値 `privileged` を `ideal` にしました。`privileged` もいまは受け付け、`DeprecationWarning` を出して `ideal` に置き換えます。
- 機種の種類 `carrier` を `dump_truck` にしました（`SiteMachineSpec.kind`、粒のプロファイルの `machines:` のキー）。`CarrierScenario`・`CarrierLoadPolicy` も `DumpTruckScenario`・`DumpTruckLoadPolicy` にしました。古い名前もいまは受け付け、`DeprecationWarning` を出します。粒のプロファイルに `carrier` と `dump_truck` の両方があると誤りです。
- 剛体粒プールの名前を、どこでも grain にそろえました。`--rocks`・`--show-parked-rocks` は `--grains`・`--show-parked-grains` に、設定の `rock_pool`・`rock_spawn_rate`・`rock_cut_fraction`・`rock_settle_time`・`rock_bucket_max`・`hide_parked_rocks` は `grain_*`・`hide_parked_grains` にしました（`GenesisWLConfig`、`SiteConfig`、`FleetConfig`、`BridgeConfig`、ブリッジの `config_from_mapping`）。`RockPool` は `GrainPool`、`Material.rock_diameter` は `display_stone_diameter` です。report.json は `grain_pool_size`（以前の `rock_pool`）、`grain_stats`（以前の `rock_stats`）、`timing_s.grains`・`log.csv` の `grains_s`（以前の `rocks`）を書きます。rtf_sweep の CSV の列は `grains`、`grains_req`、`grains_ms`、`grain_stats` です。古い名前もいまは受け付け（非推奨の警告）、読む側は新旧の両方を読みます。記録済みの CSV と report は名前を変えません。
- 機械の軸を運動モデルと呼ぶことにしました。`--dynamics {kinematic,physical}` は `--motion {kinematic,dynamic}` に、ブリッジの `--site-dynamics` は `--site-motion` に、設定の `dynamics`・`site_dynamics` は `motion`・`site_motion` にしました（`GenesisWLConfig`、`SiteConfig`、`FleetConfig`、`BridgeConfig`、`build_scenario`、`make_backend`）。report.json は `motion`（値 `dynamic`。以前は `dynamics`・`physical`）と `dynamic_summary`（以前の `physical`）を書きます。rtf_sweep の CSV の列は `motion`、デモのマニフェストは `[motion.*]`・`[[unsupported_motion]]` です。古い名前と値 `physical` もいまは受け付け（非推奨の警告）、`dynamic` に読み替えます。セル id・実行 id・`physics` の値は変えません。
- 機械の入出力の意図 → RAW の部品を低レベル制御器（controller）と呼ぶことにしました（単に「エンコーダ」と言えば `joint_encoder` などのセンサーです）。`coaria.machine_io.controllers`（`TrackerCalibratedController`、`RatePassthroughController`、`ControllerState`、`make_controller`）、`ControllerSpec`、`CommandController`、`CONTROLLER_TYPES`、`ActuationProfile.controller`、`calibration.controller_limits` です。プロファイルのファイルは形式 `coaria.machine_io.profile/0.2` で、節は `controller:` です。形式 0.1 とキー `encoder:` もいまは読めます（両方のキーがあると誤り）。ROS のノードは `controller_node`（`ControllerNode`、ノード名 `coaria_controller_<machine>`、状態は `<ns>/controller_status`）です。0.4.x の間は同じ状態を `<ns>/encoder_status` にも出し、`python -m coaria.adapters.ros2.machine_io.encoder_node` でも起動します。E2E のまとめは `controller_counts`（以前の `encoder_counts`）を書きます。メソッド `encode()` と `EncodeInfo` は名前を変えません。古い Python の名前は非推奨の別名です。
- ROS ブリッジの `--render-mode` の値 `async` を `auto` にしました（既定。`BridgeConfig.render_mode`、`config_from_mapping`、`make_backend`、ROS のベンチマーク）。ホイールローダーは描画のワーカーのプロセスで描き、cad_backhoe・cad_backhoe20・cad_dozer・cad_truck は realtime なら `split`、lockstep・直接なら遅らせた読み戻し（deferred）を使います。`async` もいまは受け付けます（非推奨の警告）。ホイールローダーの `GenesisWLConfig.render_mode` とスクリプトの `--render` は値を変えません（そこでの `async` は描画のワーカーです）。
- 描画のプリセットを 2 つのオプションに分けました（0.4.x の間の変更）。`--renderer rasterizer|raytracer`（描画の方式、既定 `rasterizer`）と `--quality fast|balanced|camera`（見た目）です。`camera` は、ラスタライザーでは以前の `photo`、レイトレーサーでは以前の `raytrace` で、値は変えていません。レイトレーサーの見た目は `camera` だけです（`--renderer raytracer --quality fast|balanced` は誤り。`--quality` を省くと `camera`）。設定には `render_quality` の隣に `renderer` のフィールドを足しました（`GenesisWLConfig`、`SiteConfig`、`FleetConfig`、`BridgeConfig`、`make_backend`）。ROS ブリッジには `--render-quality` の隣に `--renderer` があります（Genesis のカメラでは、いまもラスタライザーの `fast`・`balanced` だけ）。`coaria.rendering.render_quality(quality, renderer)` と `PRESETS` は（描画の方式、見た目）の組で引きます。report.json は `renderer` と `quality` を書きます。`--quality photo`・`--quality raytrace`（`render_quality`・`--render-quality`・`PRESETS` の同じ値も）はいまも受け付け、非推奨の警告を出します。デモのセル ID と RTF の表は名前 `photo`・`raytrace` のままです。

契約 0.4.0 の名前の変更の一覧（用語集は docs/interface_contract.ja.md）:

| 古い名前（非推奨の別名） | 新しい名前 |
|---|---|
| `state_source` の `privileged` | `ideal` |
| 種類 `carrier`、`CarrierScenario`、`CarrierLoadPolicy` | `dump_truck`、`DumpTruckScenario`、`DumpTruckLoadPolicy` |
| `--rocks`、`--show-parked-rocks` | `--grains`、`--show-parked-grains` |
| `rock_pool`、`rock_spawn_rate`、`rock_cut_fraction`、`rock_settle_time`、`rock_bucket_max`、`hide_parked_rocks` | `grain_pool`、`grain_spawn_rate`、`grain_cut_fraction`、`grain_settle_time`、`grain_bucket_max`、`hide_parked_grains` |
| `RockPool`、`resolve_rock_pool`、`DEFAULT_ROCK_POOL`、`rock_settle_mask`、`be.rocks` | `GrainPool`、`resolve_grain_pool`、`DEFAULT_GRAIN_POOL`、`grain_settle_mask`、`be.grains` |
| `Material.rock_diameter` | `Material.display_stone_diameter` |
| report の `rock_pool`、`rock_stats`、`timing_s.rocks`、`log.csv` の `rocks_s` | `grain_pool_size`、`grain_stats`、`timing_s.grains`、`grains_s` |
| rtf_sweep の CSV の `rocks`、`rocks_req`、`rocks_ms`、`rock_stats`、`dynamics` | `grains`、`grains_req`、`grains_ms`、`grain_stats`、`motion` |
| `--dynamics {kinematic,physical}`、`--site-dynamics` | `--motion {kinematic,dynamic}`、`--site-motion` |
| 設定の `dynamics`・`site_dynamics`。report の `dynamics`・`physical`。`dynamics_summary()`・`physical_summary()` | `motion`・`site_motion`。`motion`・`dynamic_summary`。`motion_summary()`・`dynamic_summary()` |
| マニフェストの `[dynamics.*]`、`[[unsupported_dynamics]]` | `[motion.*]`、`[[unsupported_motion]]` |
| `EncoderSpec`、`CommandEncoder`、`ENCODER_TYPES`、`ActuationProfile.encoder`、`calibration.encoder_limits` | `ControllerSpec`、`CommandController`、`CONTROLLER_TYPES`、`ActuationProfile.controller`、`calibration.controller_limits` |
| `coaria.machine_io.encoders`（`TrackerCalibratedEncoder` など）、`make_encoder` | `coaria.machine_io.controllers`（`TrackerCalibratedController` など）、`make_controller` |
| プロファイルの形式 0.1、キー `encoder:` | 形式 0.2、キー `controller:` |
| ROS の `encoder_node`、`EncoderNode`、`<ns>/encoder_status` | `controller_node`、`ControllerNode`、`<ns>/controller_status` |
| E2E のまとめの `encoder_counts` | `controller_counts` |
| ブリッジの `--render-mode async`、`BridgeConfig.render_mode="async"` | `auto` |
| `--quality photo`、`render_quality="photo"`、ブリッジの `--render-quality photo` | `--quality camera`（renderer は `rasterizer`） |
| `--quality raytrace`、`render_quality="raytrace"`、ブリッジの `--render-quality raytrace` | `--renderer raytracer --quality camera`（`renderer="raytracer"`、`render_quality="camera"`） |
| `PRESETS["photo"]`、`PRESETS["raytrace"]`（文字列のキー） | `PRESETS[("rasterizer", "camera")]`、`PRESETS[("raytracer", "camera")]` |

外す時期: 古い名前は、契約 0.4.x の間は非推奨の警告を出して使えます。0.4 の次の契約の版で外します（重複して出している `<ns>/encoder_status` のトピックと `encoder_node` のモジュールも含みます）。記録済みのデータ（report.json、rtf_sweep の CSV、デモのマニフェストの記録済みの引数）を読む側は、その後も古い名前を読みます。記録済みのデータは書き換えないためです。
