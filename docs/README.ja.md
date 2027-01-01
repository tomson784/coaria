# ドキュメントの一覧

[English](README.md) | 日本語

COARIA の文書は英語と日本語の両方があります。英語版が `foo.md`、日本語版が `foo.ja.md` です。この一覧の文書は、どれも両方の言語であります。日本語の紹介は [README.ja.md](../README.ja.md)、英語の概要は [README.md](../README.md) にあります。

文書の図の多くは `scripts/docs_figures/` のスクリプトで作り直せます（一覧と実行の仕方は [scripts/docs_figures/README.ja.md](../scripts/docs_figures/README.ja.md)）。

リポジトリの最上位のほかのファイル: [CHANGELOG.ja.md](../CHANGELOG.ja.md)（版ごとの変更）、[SECURITY.ja.md](../SECURITY.ja.md)（脆弱性の報告）、[CODE_OF_CONDUCT.ja.md](../CODE_OF_CONDUCT.ja.md)、[assets/README.ja.md](../assets/README.ja.md)（`assets/models` に同梱する機械のモデル）。

## 目次

<!-- toc:start -->
- [どこから読むか](#どこから読むか)
- [使い方](#使い方)
- [設計](#設計)
- [拡張](#拡張)
- [記録（計測）](#記録計測)
- [参考](#参考)
<!-- toc:end -->

## どこから読むか

目的ごとのおすすめの順序です。

- **デモを動かす**: [../README.ja.md](../README.ja.md#クイックスタート) の Quick start → [manual.ja.md](manual.ja.md) の §2（環境とインストール）・§4（シナリオとスクリプト）・§5（カメラと描画）・§9（出力ファイルと見方）→ [demo_videos.ja.md](demo_videos.ja.md) → [terrain_materials.ja.md](terrain_materials.ja.md)
- **運動学的な型と動力学的な型のどちらを使うか決める**: [dynamics_scope.ja.md](dynamics_scope.ja.md) → [contacts.ja.md](contacts.ja.md)
- **地形やバックエンドを拡張する**: [architecture.ja.md](architecture.ja.md) → [interface_contract.ja.md](interface_contract.ja.md) → [algorithms.ja.md](algorithms.ja.md) → [extending/README.ja.md](extending/README.ja.md)
- **ROS 2 でつなぐ**: [interface_contract.ja.md](interface_contract.ja.md) → [machine_io.ja.md](machine_io.ja.md) → [ros2.ja.md](ros2.ja.md)（最初のクイックスタートのあと、§1〜§3 と、realtime / lockstep の §6 を読む。§12 以降は機能ごとの説明。§19 は標準メッセージのトピックで機械を動かす）。画像、深度、LiDAR を使うなら [ros2_sensors.ja.md](ros2_sensors.ja.md)
- **自分の機械を入れる**: [extending/tutorial_own_machine.ja.md](extending/tutorial_own_machine.ja.md)（機械パッケージ。サンプルは `examples/machine_package`）→ [extending/machine_package_format.ja.md](extending/machine_package_format.ja.md)
- **自分の機械の制御の入出力を書く**: [interface_contract.ja.md](interface_contract.ja.md) → [extending/control_io.ja.md](extending/control_io.ja.md) → [ros2.ja.md](ros2.ja.md) の §16 → [machine_io.ja.md](machine_io.ja.md)

## 使い方

| 文書 | 内容 |
|---|---|
| [manual.ja.md](manual.ja.md) | マニュアル。デモの動かし方と結果の見方（スクリーンショット付き）、環境構築、全オプション、Python API、出力、レイトレーサの導入 |
| [ros2.ja.md](ros2.ja.md) | ROS 2 アダプタの使い方 |
| [ros2_sensors.ja.md](ros2_sensors.ja.md) | ROS 2 のカメラの画像、深度画像、LiDAR の点群の出し方 |
| [ros2_internals.ja.md](ros2_internals.ja.md) | ROS 2 ブリッジの内部の仕組み、C++ の前段、テストの内容（直す人、調べる人向け） |
| [ext_topics_bridge.ja.md](ext_topics_bridge.ja.md) | 任意の拡張: 1 つの外部のトピックの組のための外部トピックブリッジ（SIM 専用）とサンプル、E2E の結果 |
| [machine_io.ja.md](machine_io.ja.md) | 機械の入出力の契約（RAW の指令とセンサーセット、低レベル制御器（controller）、サンプル、暫定） |
| [lidar_viz.ja.md](lidar_viz.ja.md) | LiDAR 点群の可視化（当たった物体ごとの色分け、単体の機械と積込み、自機による遮蔽などの所見、メッシュへの当て方とスキャン時間） |
| [granular_entities.ja.md](granular_entities.ja.md) | 実験: Genesis の MPM / PBD の entity 版（opt-in、局所のパッチ） |
| [gallery.ja.md](gallery.ja.md) | デモ動画集。場面と建機ごとの代表の GIF と YouTube へのリンク（`scripts/make_gallery.py` が作る） |
| [testing.ja.md](testing.ja.md) | テスト。何を確かめているか、環境、実行方法、確かめていないこと |

## 設計

| 文書 | 内容 |
|---|---|
| [architecture.ja.md](architecture.ja.md) | コードの構成と動き方 |
| [rendering_basics.ja.md](rendering_basics.ja.md) | グラフィックスに詳しくない人のための描画の基礎: ラスタライザ、レイトレーサ、パストレーシング、OptiX／Vulkan／Nyx、カメラ風の後処理と、それらが COARIA の描画の設定（`--renderer`、`--quality`）のどれに当たるか（参考文献付き） |
| [genesis_vs_original.ja.md](genesis_vs_original.ja.md) | どこまでが Genesis の標準の機能で、どこからが COARIA のオリジナルか |
| [algorithms.ja.md](algorithms.ja.md) | 地形・駆動モデル・上位の制御などのアルゴリズム |
| [terrain_materials.ja.md](terrain_materials.ja.md) | 土砂・砕石・岩のシミュレーションの仕組み（高さ場・剛体粒・コンベヤ・荷台・表示だけの部分、スクリーンショット付き） |
| [dynamics_scope.ja.md](dynamics_scope.ja.md) | 運動学的な型と動力学的な型の範囲（場面ごとに何をシミュレーションするか）、実機との違い（制約）、どちらを使うか |
| [contacts.ja.md](contacts.ja.md) | 何と何が接触するか（運動学的 / 動力学的な型ごとの接触の表）、ショベルのダンプ回避、接触の監視（`machine_contacts`） |
| [demo_motion.ja.md](demo_motion.ja.md) | デモの動きを作っているコードの場所（上位の制御・段階・走り方） |
| [interface_contract.ja.md](interface_contract.ja.md) | 観測・指令の契約（暫定）と、名前と用語の[用語集](interface_contract.ja.md#用語集) |
| [../DEVELOPMENT_ROADMAP.ja.md](../DEVELOPMENT_ROADMAP.ja.md) | 計画（M1〜M5）と、ヒューマノイド・小型のロボットとの共同作業と分散計算に向けた将来の方針（[方針のみ](../DEVELOPMENT_ROADMAP.ja.md#将来-ヒューマノイド小型ロボットと分散計算方針のみ)） |

## 拡張

| 文書 | 内容 |
|---|---|
| [extending/README.ja.md](extending/README.ja.md) | 拡張の入口。機械・材料・地形のアルゴリズム・上位の制御・Backend の追加 |
| [extending/tutorial_own_machine.ja.md](extending/tutorial_own_machine.ja.md) | チュートリアル: 自分の機械を機械パッケージで入れる |
| [extending/machine_package_format.ja.md](extending/machine_package_format.ja.md) | 機械パッケージの書式（`coaria_machine.toml`） |
| [extending/own_machine_models.ja.md](extending/own_machine_models.ja.md) | ソースツリーの中の建機モデル（CAD の URDF） |
| [extending/machines.ja.md](extending/machines.ja.md) | 新しい機械を足す |
| [extending/materials.ja.md](extending/materials.ja.md) | 土砂・砕石の材料を足す |
| [extending/terrain_algorithms.ja.md](extending/terrain_algorithms.ja.md) | 地形のアルゴリズムを足す |
| [extending/policies_and_backends.ja.md](extending/policies_and_backends.ja.md) | 上位の制御とバックエンドを足す |
| [extending/control_io.ja.md](extending/control_io.ja.md) | 自分の機械の制御の入出力を書く |
| [extending/actuator_models.ja.md](extending/actuator_models.ja.md) | 油圧・アクチュエータのモデルを書く |
| [../src/coaria/adapters/README.ja.md](../src/coaria/adapters/README.ja.md)、[../src/coaria/terrain/README.ja.md](../src/coaria/terrain/README.ja.md) | アダプタと地形のパッケージのモジュールの一覧 |
| [../CONTRIBUTING.ja.md](../CONTRIBUTING.ja.md) | 開発の参加の仕方（テスト、ruff、設計の判断、守ること） |

## 記録（計測）

| 文書 | 内容 |
|---|---|
| [realtime_performance.ja.md](realtime_performance.ja.md) | リアルタイム性の考え方。判定の基準、測り方、描画の方式、用途ごとの設定（数値は持たない） |
| [rtf_matrix.ja.md](rtf_matrix.ja.md) | 条件の組み合わせ（カメラ・解像度・同期 / 非同期・描画の品質・場面）と手法（運動モデル・プール・土質・セル・MPM・バックエンド・numba）の組み合わせごとの RTF の一覧と、ROS 2 ブリッジの今の値（§9） |
| [ros2_measurements.ja.md](ros2_measurements.ja.md) | ROS 2 ブリッジの遅れと RTF の計測の記録（条件、コマンド、表）。節の番号は ros2.ja.md、ros2_sensors.ja.md、ros2_internals.ja.md と共通 |
| [demo_videos.ja.md](demo_videos.ja.md) | デモ動画の撮影計画（マニフェスト）。何を撮るか・いつ撮り直すか（動画は git に入れない） |
| [bench/](bench/) | ベンチマークの生の表（CSV）。計測の方針は [../benchmarks/README.ja.md](../benchmarks/README.ja.md) |
| [media/gallery/README.ja.md](media/gallery/README.ja.md) | 動画集の GIF を置く場所 |
| [../scripts/docs_figures/README.ja.md](../scripts/docs_figures/README.ja.md) | 文書の図を作るスクリプト |

## 参考

| 文書 | 内容 |
|---|---|
| [references.ja.md](references.ja.md) | 参考文献（AGX Terrain、OPERA、標準の方法）。アルゴリズムの文書は `[n]` の番号で引く。出典ごとの関係は [algorithms.ja.md §12](algorithms.ja.md#12-出典) |
