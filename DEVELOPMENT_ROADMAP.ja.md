# COARIA 開発ロードマップ

[English](DEVELOPMENT_ROADMAP.md) | 日本語

現行の優先順位をまとめる。ここに示す性能・周期・形状は暫定目標で実測ではない。

## 目次

<!-- toc:start -->
- [方針](#方針)
- [ゴール](#ゴール)
- [フェーズと完了条件](#フェーズと完了条件)
- [P0 詳細](#p0-詳細)
- [TerrainCore](#terraincore)
- [ROS 2・学習実行モード](#ros-2学習実行モード)
- [性能ゲート（暫定）](#性能ゲート暫定)
- [研究](#研究)
- [今後の方針](#今後の方針)
- [将来: ヒューマノイド・小型ロボットと分散計算（方針のみ）](#将来-ヒューマノイド小型ロボットと分散計算方針のみ)
- [参考文献](#参考文献)
<!-- toc:end -->

## 方針

COARIA は、実機の前に試すためのシミュレーションと、ルールベースのアルゴリズムの土台にする。役割の分担は次のとおり。

- **シミュレータ（COARIA）**: 実機の前に試す場になる。機械レベルの指令（アクセル・ブレーキ・前後進・ステアリング・作業機レバー＝ECU（電子制御ユニット）が受け取るものと同じ意味）を受け取る。駆動系と油圧のモデルを通して、走行と作業装置を動かす。実機で得られる量（関節角、車速、エンジン回転、油圧の推定など）を返す。
- **ROS 2 側**: 計画、ルールベースのアルゴリズム、目標値への追従制御を置く。シミュレータには同じ指令の契約のトピックで指令を出す。同じ契約で、実機にもつなげられる設計にする。
- 4値の `Action`（目標車速・操舵角・ブーム/バケット角速度）は、上位の目標値として使う。学習やスクリプトで使う。機械レベルの指令とは別の層にする。

**優先順位**（上から着手する）

| # | 内容 | 完了条件 | 状況 |
|---|---|---|---|
| M1 | 機械レベルの指令契約（`MachineCommand` / `MachineFeedback`） | Core の型と検証、契約テスト、Mock での往復。連携先（実機側）と合意するまでは暫定 | 完了（暫定のまま。連携先（実機側）と未合意） |
| M2 | ホイールローダーの駆動モデル（エンジン・油圧の流量の取り合い・リリーフ・走行駆動力・ブレーキ） | Genesis に依存しない単体のモデルとテスト。Genesis の WL を、トルク・力の上限付き駆動に切り替える。応答の計測 | 単体のモデルとテストは済み。Genesis の WL は `control_mode="machine"` で駆動できる。cad_wl の段階応答を SIM 時間で計測した（[docs/algorithms.ja.md §11.1](docs/algorithms.ja.md#111-genesis-のホイールローダーの機械レベル駆動)）。残り: レバーの同時操作・坂・積荷、RTF への影響、実機データでの校正（P8） |
| M3 | ROS 2 アダプタ（別プロセス、非同期・最新優先、lockstep も） | 指令と状態のトピック、時刻・epoch・期限、通信性能（P0-07 の B05〜B10） | SIM ブリッジ（realtime / lockstep）が Docker（Jazzy）で動く。Mock と Genesis（ホイールローダー、cad_backhoe・cad_backhoe20・cad_dozer・cad_truck）を載せる。カメラとリセット、LiDAR と関節の状態、深度画像（opt-in）、GNSS の方位と速度、機械の入出力のプロファイルとセンサーセット、`/wl` のトピック名への付け替え（opt-in、暫定）。標準メッセージ（`Twist` / `JointState`）で CAD の全機種を動かす遠隔操作のサンプルと、そのときの Genesis のビューアー（docs/ros2.md §19）。実験的な C++ の前段と共有メモリ（cad_backhoe・cad_backhoe20・cad_dozer・cad_truck にも。既定は rclpy）。Bridge による低下は機種・前段・センサーで変わり、目標の 10% 以下を満たしたのは一部の条件だけ（docs/ros2.md §12〜§17）。残り: B10（Zenoh）、Fast DDS と multi の悪い結果の原因、cad_backhoe・cad_backhoe20・cad_dozer・cad_truck のカメラ付きの lockstep の費用、実機のトピック名・型・QoS への合わせ込み |
| M4 | ルールベースのアルゴリズムを ROS 2 側へ（掘削・積込みの手順、目標値追従） | 既存の `coaria.policies` と同じ作業が ROS 2 経由で成立する | 目標値の追従（`coaria.control.TargetTracker`）と、planner / tracker のノードがある。Mock（地形なし）で、掘削の手順の全段階が ROS 2 経由で進む（lockstep は直接経路とビット単位で同じ指令）。Genesis の cad_wl でも、ROS 2 経由の掘削が進む（lockstep は直接経路とビット単位で同じ指令。`tests/test_ros2_genesis.py`）。トラックへの積込みの手順は、ROS 2 経由で Genesis の cad_wl・cad_truck で done まで進む（サンプル。機械のモードでは荷台の横に多くこぼれる）。残り: 機械のモードでの積込みの精度、積荷・坂での追従、複数回の積込み。cad_backhoe・cad_backhoe20・cad_dozer・cad_truck の関節レベルの指令も ROS 2 経由で受ける |
| M5 | ほかの機械の動力学化（バックホウ（油圧ショベル）、ブルドーザー、ダンプトラック） | 機種ごとの指令契約と駆動モデル。必要な機種から | 一部: CAD の全機種に動力学的な型（Genesis の剛体）、cad_backhoe・cad_backhoe20・cad_dozer・cad_truck の関節レベルの指令とセンサーセット。自分の機械を持ち込む機械パッケージと、独自の機構を持つ機械（関節を位置・速度・トルクで直接駆動する）。機種ごとの指令契約と駆動モデル（エンジン・油圧）は未着手 |

- 描画の追加強化（P7、Nyx の評価: [docs/rendering_basics.ja.md §6.4](docs/rendering_basics.ja.md#64-nyx-と-madrona)）と、LeRobot / VLA（P5、P6）は M1〜M3 の後に回す。
- M2 の駆動モデルのパラメータは、実機データ（P8）で合わせられる形にする。実機の応答を推測で固定しない。
- 将来（時期は未定、未着手）: 建機とヒューマノイド・小型のロボット（車輪型、4 足歩行）の共同作業と、そのための分散計算。方針だけで、実装はない（シミュレーションのみ）。規約の案は[将来: ヒューマノイド・小型ロボットと分散計算](#将来-ヒューマノイド小型ロボットと分散計算方針のみ)（推奨）。
- 今後の機能（ヒューマノイド・小型のロボットとの共同作業、分散計算による負荷分散、地形モデルの圧縮など）は[今後の方針](#今後の方針)に挙げる。

## ゴール

建機（ホイールローダー、バックホウ、ブルドーザー、ダンプトラック）による掘削・運搬・放土・整地などの作業の繰り返しを、シミュレーションで成立させる。リアルタイム性、同じ指令の契約で実機にもつなげられる設計、写実的な観測、フレームワーク非依存を重視する。土砂内部応力や個別砕石接触の厳密性は対象外。質量保存と観測/物理整合は必須。

## フェーズと完了条件

| Phase | タスク | 完了条件 |
|---|---|---|
| P0 | 環境・技術スパイク・通信性能 | GPU/ソフトの固定候補、下記の検証結果、検討した代替案、共通契約の暫定承認 |
| P1 | Core契約・Mock・既存実機ROS仕様の調査 | contract test、座標/単位/時刻/Action合意、記録データでI/O検証 |
| P2 | Genesis最小機体・Terrain T0単体 | 閉リンク/操舵のテスト、掘削/積載/放土の質量保存、負体積なし |
| P3 | Terrainと機体/描画/センサー統合 | 動的地形のRGB・LiDAR・接触整合、作業サイクル、RTF計測 |
| P4 | ROS 2 Bridge、非同期バッファ、Replay | 標準メッセージ互換、clock/epoch/TF、キュー上限、B01–B13 |
| P5 | LeRobot/Gymnasium Adapter | 連携先（実機側）の固定バージョンで観測/指令往復、実機なしでデータセット書込/読込、依存なしCore維持 |
| P6 | scripted expert・模倣学習/VLA | 観測と行動の同期、評価シード分離、閉ループ作業成功率、推論期限/枯渇テスト |
| P7 | 写実性・性能・局所粒子 | PBR/HDRI・カメラ設定、T1/T2の必要性検証、速度と画質の比較 |
| P8 | 実機データ同定・HIL/SIL | 実測データによる応答校正 |
| P9 | 再現性・研究成果 | 環境固定、性能表、比較試験、制限と失敗例の整理 |

## P0 詳細

- P0-01: OS、GPU/VRAM、ドライバ、CUDA、Python、ROS 2、既存資産を読み取り調査。変更は承認後。
- P0-02: Genesis候補版の最小シーン、GPU/CPU、固定tick、warm-up、計測。
- P0-03: 動的高さ場の表示・衝突・LiDARを独立に検証。不可なら固定地形＋独立高さ場、簡易反力と明示的ray/mesh経路を試す。全scene再構築は禁止。
- P0-04: バケット/機体外力、力点/座標系、解除、上限。閉リンクの安定性も確認。
- P0-05: 粒子pool再利用、内部状態リセット、上限/overflow、非活性時の計算負荷。
- P0-06: Raster/NyxでRGB 640x480、1台→複数台、動的mesh、VRAM。高品質は必要ならoffline。
- P0-07: ROS 2 B01–B13のうち通信ミニベンチを前倒し。rclpy同期/非同期、C++/SHM、Fast DDS/CycloneDDS/Zenohを比較。rclcppの採用は実測判断。
- P0-08: LeRobotの連携先（実機側）バージョン/データ/Action合意。Eden/Gymnasiumは任意。最小dataset round tripを試す。
- P0-09: バージョン固定、実施・未実施を記録し、後続フェーズへのGo/No-Goを判断。

## TerrainCore

T0：高さ場を唯一の堆積量台帳とし、バケット掃引体積を引く。取り出した質量をpayloadに移し、容量上限、こぼれ、放土先、安息角緩和、簡易反力を扱う。体積/密度の変換を明記し、二重計上しない。T1：固定長の局所粒子プールを導入。視覚専用粒子は台帳の質量を二重計上しない。T2：局所MPM等は速度と妥当性で判断。詳しい規則は [docs/algorithms.ja.md](docs/algorithms.ja.md) §1 と [docs/extending/terrain_algorithms.ja.md](docs/extending/terrain_algorithms.ja.md) §3〜§4。

## ROS 2・学習実行モード

HEADLESS（物理のみ）、LEARNING（直接API）、ROS2_REALTIME（非同期・最新優先）、ROS2_LOCKSTEP（明示的同期）、RECORDING（欠損なし・必要な待機）を区別する。このうち ROS2_REALTIME と ROS2_LOCKSTEP は、ROS 2 のブリッジで Mock と Genesis の両方に実装済み。高容量センサーは必要なときだけ生成する。別プロセスの C++ の前段と共有メモリは実験的に実装済みで、既定は rclpy。通常のPython Tensor参照はプロセス間共有ではない。SHM/CUDA IPCの所有権、同期、終了時解放を定義する。LeRobotのRobot AdapterとGymnasiumの環境は別責務。実機はstep/resetを提供しない。

## 性能ゲート（暫定）

100 Hz物理、20 Hz操作・Terrain・RGB、10 Hz LiDAR、100 Hz IMU、5 Hz GNSS。初期ターゲット Ubuntu 24.04、ROS 2 Jazzy、RTX 4060 Ti 8GB（ホストで確かめたのは Ubuntu 22.04.5 の WSL2 だけ。Ubuntu 24.04 は Docker のイメージ（`docker/Dockerfile`、ROS 2 のイメージ）の中だけ）。センサーとROS込みRTF>=1、描画なしRTF>=5（努力目標）、等しいセンサー負荷でBridge追加時RTF低下<=10%。P99のBridge内処理/指令伝達5 ms以内を暫定目標にする。計測は速度制限を解除し、リアルタイム運転の周期超過は別計測。処理ステージごとにGPU同期、コピー、シリアライズ、drop、queue、VRAMを記録。遅い場合はまずプロファイルし、既定機能を黙って無効化しない。

B01 Genesis、B02 +Terrain、B03 +LiDAR、B04 +RGB、B05 同期rclpy、B06 非同期rclpy、B07 C++/SHM、B08 Fast DDS、B09 CycloneDDS、B10 Zenoh、B11 RViz、B12 MCAP、B13 上位の制御を直接。比較は同一のシーン・指令・解像度・周波数・GPU条件で行う。

## 研究

実機寸法・動特性・センサーノイズは実測で校正、土砂の不確実性は妥当範囲内のランダム化。比較指標は成功率、積載量、作業時間、軌跡、質量保存、RTF、観測整合。

## 今後の方針

一部はもうある。作る前に必要性と速度を測って決める。T0 の台帳（質量保存）と RTF ≥ 1 の目標は変えない。

- **ヒューマノイド・小型のロボットとの共同作業のシミュレーション**: 建機・ヒューマノイド・小型のロボット（車輪型、4 足歩行）・模擬の人を、同じ形のエージェントとして同じ世界で動かす。規約は[将来: ヒューマノイド・小型ロボットと分散計算](#将来-ヒューマノイド小型ロボットと分散計算方針のみ)（[2][3]）。
- **分散計算による負荷分散**: シミュレーションの仕事を複数のプロセス・計算機に分ける。物理と台帳の権威は 1 つのプロセスに置き、描画・センサー、ROS 2 の入出力、上位の制御を別のプロセスへ出す。地形の変化は revision 付きで配る。プロセスの中では独立な仕事を並列にする。空間の分割は最後の手段。通信の方式は測ってから決める（[1][4][5][6][11]）。
- **地形モデルの圧縮とページング**: 地形をタイルに分け、機械の周りのタイルだけを細かい格子で持つ。離れたタイルは圧縮して保存し、機械が近づいたら読み込む。変化は revision に対する差分で保存・転送する。台帳（かさ体積）は可逆な形でだけ圧縮し、値を丸める圧縮は表示と LiDAR の写しだけに使う（[1]）。
- **現場の地形の読み込み**: 測量の点群や DEM（GeoTIFF）から高さ場を作り、タイルに分けて読み込む（[1][9]）。
- **土のモデル**: 掘削抵抗の較正（土のくさびの計算はある。土の値は未校正）、締固め、切った土を粒子にして地形へ戻す動的な土、複数の土質、材料の較正の手順、3D の土（オーバーハング・崩落）（[1][11]）。
- **走行と地形**: 車輪・履帯による沈下・わだち・滑り。操舵の機構、履帯の張力、方向ごとの摩擦、履帯の機械のサスペンション（[1][11]）。
- **機械の動力**: エンジン・トルクコンバーター・変速機・差動・ブレーキ、油圧の回路（ポンプ・バルブ・シリンダー）、タイヤ（[1][11]）。
- **機械パッケージの幅**: 機械パッケージの機械を複数台のデモ（`run_fleet.py`）に出す。屈折式の物理の操舵輪、動力学的な型の直動の関節を扱う。規約どおりの URDF をそのまま読み込む（[10]）。
- **センサーの多様性**: 雨・霧・粉じん・夜間・逆光でのカメラの見た目と、雨・霧・粉じんでの LiDAR の点の欠け・偽の点（[7][8]）。
- **速さを保つ工夫**: 接触の削減・再利用、動かない物体のまとめ、モデルの簡略化（[1]）。
- **状態の保存と再生**: 地形を含む状態を保存して同じ状態から再開する。記録した実行の再生（[1]）。

項目ごとに、今あるもの（[docs/dynamics_scope.ja.md](docs/dynamics_scope.ja.md)、[docs/terrain_materials.ja.md](docs/terrain_materials.ja.md)）との差、完了条件、計測の方法を決めてから作る。Core は Genesis・ROS 2 などに依存させず、分散と圧縮の形式は Core の型（標準ライブラリだけ）で表せるようにする。

## 将来: ヒューマノイド・小型ロボットと分散計算（方針のみ）

未実装。シミュレーションのみ。

- 方針: 建機・ヒューマノイド・小型のロボット（車輪型、4 足歩行）・模擬の人を、同じ形のエージェントとして扱う。エージェントは `agent_id`、能力、`schema_id` と名前付きチャネルの指令・観測、自分の周期を持つ。`RobotState` には足さない。1 つの世界に権威を 1 つ置く（模擬時刻、epoch、T0 の台帳と revision、物理のシーン）。ほかのプロセスは複製を持ち、書き込みは権威への指令で行う。まず I/O と上位の制御を物理のプロセスの外へ出す。空間の分割は最後の手段。通信の方式は測ってから決める。
- 新しいコードで今から守ること（推奨）:
  1. 1 台前提の API を増やさない。引数・名前にエージェントを持たせる。
  2. 新しいメッセージ・記録に、エージェント（または名前空間）・時刻領域・epoch・sequence を入れる。
  3. 壁時計と模擬時刻を混ぜない。
  4. 新しい指令・観測は `RobotState` に足さず、`schema_id` と名前付きチャネルで足す。
  5. 地形の変化を revision 付きで外へ出せる形を保つ。毎フレームのシーンの作り直しはしない。
  6. 物理のループから I/O（publish、変換、ディスク、ネットワーク）を外す。待つのは lockstep の明示的な待ちだけ。
  7. 設定はエージェントごとに持つ（周期、スキーマ、センサー、期限）。グローバルな定数を足さない。
  8. キューは有界にし、あふれの扱い（最新優先か拒否）と数を記録する。
  9. GT は `ground_truth()` と評価のトピックだけ。
  10. ドメインの守りと `network_mode: none` を緩めない。
  11. 新しい Core の型は標準ライブラリだけで書く（平らで、シリアライズしやすい型）。

## 参考文献

**[1]** Algoryx Simulation AB, *AGX Dynamics User Manual*, AGX Dynamics 2.50.0.0. https://www.algoryx.se/documentation/complete/agx/tags/latest/doc/UserManual/source/index.html

**[2]** X. Gu, Y.-J. Wang, J. Chen, "Humanoid-Gym: Reinforcement Learning for Humanoid Robot with Zero-Shot Sim2Real Transfer", ICRA 2024 Workshop on Agile Robotics, arXiv:2404.05695. https://arxiv.org/abs/2404.05695

**[3]** K. Zakka et al., "MuJoCo Playground", arXiv:2502.08844, 2025. https://arxiv.org/abs/2502.08844

**[4]** P. Moritz et al., "Ray: A Distributed Framework for Emerging AI Applications", 13th USENIX Symposium on Operating Systems Design and Implementation (OSDI), 2018, arXiv:1712.05889. https://arxiv.org/abs/1712.05889

**[5]** Eclipse Foundation, Zenoh (pub/sub/query protocol). https://zenoh.io

**[6]** Modelica Association, Functional Mock-up Interface (FMI) 3.0.2. https://fmi-standard.org/docs/3.0.2/

**[7]** A. Dosovitskiy, G. Ros, F. Codevilla, A. López, V. Koltun, "CARLA: An Open Urban Driving Simulator", Proceedings of the 1st Annual Conference on Robot Learning (CoRL), PMLR 78:1–16, 2017, arXiv:1711.03938. https://arxiv.org/abs/1711.03938

**[8]** M. Hahner, C. Sakaridis, D. Dai, L. Van Gool, "Fog Simulation on Real LiDAR Point Clouds for 3D Object Detection in Adverse Weather", ICCV 2021, arXiv:2108.05249. https://arxiv.org/abs/2108.05249

**[9]** Open Geospatial Consortium, *OGC GeoTIFF Standard*, version 1.1, OGC 19-008r4. https://docs.ogc.org/is/19-008r4/19-008r4.html

**[10]** ROS, URDF XML specification. https://wiki.ros.org/urdf/XML

**[11]** A. Tasora, R. Serban, H. Mazhar, A. Pazouki, D. Melanz, J. Fleischmann, M. Taylor, H. Sugiyama, D. Negrut, "Chrono: An Open Source Multi-physics Dynamics Engine", High Performance Computing in Science and Engineering (HPCSE 2015), LNCS 9611, Springer, 2016, pp. 19–49, doi:10.1007/978-3-319-40361-8_2. https://projectchrono.org
