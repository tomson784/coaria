# COARIA — Claude Code instructions

## Mission

COARIA = Construction Operations Architecture for Robotics Integration and Autonomy.
高速な建機シミュレーションと実機制御の共通基盤。土砂の物理厳密性より作業成立性、リアルタイム性、カメラの写実性と多様性を優先する。

必ず `DEVELOPMENT_ROADMAP.ja.md` と `docs/interface_contract.ja.md` を読む。手元に `outputs/notes/`（git の管理外のメモ。作業の記録 `status.md`、TODO、以前の ADR・開発メモ）があれば、それも読む。docs と食い違うときは docs を優先する。

## Non-negotiable

- CoreはGenesis、ROS 2、LeRobot、Eden、Torch等に依存させない。BackendとPolicyは独立して交換可能にする。SimulationBackendのstep/resetを実機に要求しない。
- 同一Action/Observation契約を直接Tensor経路、ROS 2、LeRobotで使う。連携先（実機側）とActionの意味、符号、正規化、周期、センサー、時刻を合意するまでは暫定版とする。
- ROS 2は外部Adapter。物理ループでpublish/spin/画像変換を待たない。学習はROSなしの直接経路を優先。必要なら非同期バッファ・rclcpp・POSIX SHM。GPU→CPU同期/コピーを計測し、ゼロコピーを断定しない。
- Realtimeモードは最新優先で有界キュー、lockstep/学習記録は明示的な待機で欠損を防ぐ。制御指令と観測には時刻領域・epoch・sequence・有効期限を持たせる。バッファの寿命、所有権、CUDA eventを明示する。
- TerrainはT0（高さ場・体積台帳（かさ体積 m³）・簡易反力）先行。T1剛体粒プール（grain pool）、T2局所MPMは必要性と速度で判断。全山MPMを既定にせず、毎フレームscene再構築を禁止する。表示・衝突・LiDARの更新を別々に検証する。
- 物理100 Hz、操作/Terrain/RGB 20 Hz、LiDAR 10 Hz、IMU 100 Hzは初期目標。RTF>=1（センサー・ROS込み）とBridgeによる低下<=10%は目標であり未実測。Nyxが重ければ高速描画を既定にする。
- 実機で得られないGround TruthをPolicy入力に混ぜない。センサー時刻は取得時刻。描画・地形revisionの整合性を守る。
- 実機接続・駆動は禁止（別途承認と独立安全系、実機試験計画を要する）。Mockの停止動作を実機安全機能と誤認しない。実機ROS domainとSIM domainを分離。
- 公開APIとソースを確認しバージョン固定。未確認API、未実測の性能、未実行テストを事実扱いしない。機密CAD・rosbagの外部送信、sudo、ドライバ変更、git push、ライセンス決定は承認なしに行わない。

## Workflow

1. Git/環境とdocsを確認し、タスクID、変更予定、完了条件を示す。
2. 最小限の実装を行い、既存のMock/contractテストを維持する。
3. 実行可能なテストとベンチマークを実行する。バージョン、コマンド、結果、未確認事項を記録。
4. 関係する docs（日英）を更新し、残課題を報告する。手元に `outputs/notes/status.md` があれば作業の記録も足す。作業の記録や開発の経緯は git に入れない。

公開の名前は契約 0.4.0（docs/interface_contract.ja.md）: 運動モデル `--motion kinematic|dynamic`（運動学的な型 / 動力学的な型）、低レベル制御器 controller（「エンコーダ」はセンサー）、state_source `ideal`、`dump_truck`、`grain`（`--grains`）。旧名は 0.4.x の間だけ非推奨の別名。

## Initial task

既存スターターのテストを再実行し、P0のみを進める。GenesisのGPU最小シーン、動的Terrainの衝突/表示/LiDAR、外力、Nyx、粒子再利用、ROS通信性能、連携先（実機側）のLeRobot契約を個別に確認する。P0の結果を踏まえて実装を進める。実機は接続しない。
