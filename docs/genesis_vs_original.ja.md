# Genesis 標準と COARIA オリジナルの区分け

[English](genesis_vs_original.md) | 日本語

「現在の実装は、どこまでが Genesis の標準の機能で、どこからが COARIA で作ったものか」をまとめます。

- 対象: Genesis は `genesis-world==1.5.0`（`pyproject.toml` の `[sim]`、`docker/ros2-genesis-constraints.txt`）。
- 確かめ方: 表は `src/`・`scripts/` の Genesis の呼び出しと、genesis-world 1.5.0 のソースに基づきます。
- 表の場所の書き方: `backends/scene_physics.py::ScenePhysics.step` は `src/coaria/backends/scene_physics.py` の中のクラスとメソッドです。`scripts/`・`ros2/` で始まるものはリポジトリの根からの場所です。
- 前提: 組み込みのデモの動き（上位の制御・サンプルのノード）は、物理と描画の確認と、COARIA の紹介のためのものです。実際のタスクプランナーや制御は、利用する開発者が ROS 2 か Genesis の API で作ります（[demo_motion.ja.md](demo_motion.ja.md)、[extending/README.ja.md](extending/README.ja.md)）。

## 目次

<!-- toc:start -->
- [1. 全体の図](#1-全体の図)
- [2. Genesis をそのまま使う部分](#2-genesis-をそのまま使う部分)
  - [2.1 初期化・シーン・形状](#21-初期化シーン形状)
  - [2.2 剛体の操作と読み取り](#22-剛体の操作と読み取り)
  - [2.3 描画](#23-描画)
- [3. COARIA のオリジナル](#3-coaria-のオリジナル)
- [4. 境界と依存](#4-境界と依存)
  - [4.1 版の固定](#41-版の固定)
  - [4.2 公開の API ではないもの・Genesis の振る舞いに頼っているもの](#42-公開の-api-ではないものgenesis-の振る舞いに頼っているもの)
  - [4.3 版を上げるときに起きうること](#43-版を上げるときに起きうること)
- [5. 使っていない Genesis の機能](#5-使っていない-genesis-の機能)
- [6. どちらの側を差し替える・広げるか](#6-どちらの側を差し替える広げるか)
<!-- toc:end -->

## 1. 全体の図

```mermaid
flowchart TB
  classDef user fill:#eeeeee,stroke:#888,color:#222
  classDef coaria fill:#ffe3b3,stroke:#c77700,color:#222
  classDef glue fill:#d9f2d0,stroke:#3a8a2a,color:#222
  classDef genesis fill:#cfe3ff,stroke:#2a5ea8,color:#222

  U["利用者のアルゴリズム<br/>ROS 2 ノード / Python の上位の制御 / Genesis API を直接"]:::user

  subgraph AD["アダプタ（COARIA）"]
    R1["ROS 2 SIM ブリッジ（rclpy）<br/>machine_io の RAW・センサーのトピック"]:::coaria
    R2["C++ フロントエンド + POSIX SHM<br/>ros2/coaria_bridge_cpp"]:::coaria
    R3["外部トピックブリッジ<br/>（任意の拡張）"]:::coaria
  end

  subgraph CORE["Core の契約（COARIA、Genesis・ROS・torch なし）"]
    C1["Action / Observation / Stamp<br/>MachineCommand / MachineFeedback"]:::coaria
    C2["機械の入出力プロファイル・センサーセット"]:::coaria
  end

  subgraph MID["シミュレーションの部品（COARIA、Genesis なし）"]
    M1["アクチュエータのモデル・低レベル制御器<br/>センサーのモデル（GNSS・IMU・関節・車輪速）"]:::coaria
    M2["駆動モデル（エンジン・油圧・ブレーキ）"]:::coaria
    M3["T0 地形: 高さ場 = 体積の台帳<br/>道具のモード・安息角の緩和・荷台の積荷"]:::coaria
    M4["機体モデルの生成: CAD の正規化<br/>サスペンションの注入"]:::coaria
    M5["描画の設定・カメラ画像の後処理"]:::coaria
    M6["Mock backend（物理なし）"]:::coaria
  end

  subgraph GLUE["Genesis をつなぐ層（COARIA のコードが Genesis を呼ぶ）"]
    G1["genesis_wl / loader_dynamics / site_physical / fleet_physical:<br/>外力の結合・車輪支持の箱<br/>剛体粒プール・作業具の代わりの剛体・sensor_taps"]:::glue
    G2["genesis_site / genesis_fleet:<br/>運動学的な型: 機械の姿勢を書き込む<br/>動力学的な型: 剛体の機械（site_physical / fleet_physical）"]:::glue
    G3["表示メッシュ（debug メッシュ、その場で書き換え）・非同期描画ワーカー<br/>読み出しを後にする描画・split の描画・RayTraceMirror・表示/非表示"]:::glue
  end

  subgraph GS["Genesis 1.5.0（標準の機能）"]
    S1["剛体ソルバー: URDF・接触・摩擦<br/>PD 制御・外力・バネ"]:::genesis
    S2["形状: Plane / Box / Mesh / 静的 Terrain"]:::genesis
    S3["ラスタライザ（pyrender）・カメラ・ビューア"]:::genesis
    S4["レイトレーサ（LuisaRender）"]:::genesis
  end

  U --> AD
  U -. "Python で直接" .-> CORE
  AD --> CORE
  CORE --> MID
  MID --> GLUE
  M6 -.- CORE
  GLUE --> GS
```

色: 橙 = COARIA のオリジナル（Genesis を import しない）、緑 = COARIA のコードで Genesis を呼ぶ層、青 = Genesis の標準の機能、灰 = 利用者が作るもの。

要点:

- Genesis に任せているのは **剛体の物理（動力学的な型の機械の車体・車輪・履帯のローラー・作業機、剛体の粒、ダンプトラック）** と **描画（ラスタライザ・レイトレーサ・カメラ）** です。どの機械にも運動学的な型と動力学的な型があります（`--motion kinematic|dynamic`。`genesis_wl`、`genesis_site` と `site_physical`、`genesis_fleet` と `fleet_physical`）。運動学的な型の機械は、Genesis では描くだけです。
- **土砂（T0 地形）、体積の台帳、駆動モデル、センサーのモデル、契約、ROS 2** はすべて COARIA のオリジナルで、Genesis を import しません。
- Genesis の粒子・連続体のうち、MPM（ホイールローダーは PBD も）を実験の opt-in で使えます。SPH・FEM は Genesis の機能で、COARIA では使いません。Genesis のセンサー（IMU・Raycaster/LiDAR など）は使っていません。Nyx は実験の opt-in です（§5）。

## 2. Genesis をそのまま使う部分

Genesis の公開されているクラス・メソッドを、引数を選んで呼んでいるだけのものです。物理の計算そのもの（接触、摩擦、拘束、PD 制御の積分）と描画は Genesis が行います。

### 2.1 初期化・シーン・形状

| API | 使う場所 | 何のため |
|---|---|---|
| `gs.init(backend=gs.cpu / gs.gpu, seed=...)` | `backends/parts/genesis_start.py::start_genesis`（`ScenePhysics` と `SceneView` が呼ぶ）、`backends/wl_own_scene.py::OwnSceneLoader._build_scene`、`backends/site_own_scene.py::OwnSceneSite._build`、`backends/fleet_own_scene.py::OwnSceneFleet._build`、`backends/wl_render_worker.py::_worker_main` | Genesis の初期化。`genesis_wl` と `genesis_site` は `device` で CPU / GPU を選ぶ。`genesis_fleet` は粒子のとき GPU、ほかは CPU。描画ワーカーは CPU |
| `gs.Scene(sim_options=gs.options.SimOptions(dt, substeps), rigid_options=gs.options.RigidOptions(...), viewer_options=gs.options.ViewerOptions(...), show_viewer=...)` | 同上（ワーカーは `vis_options` と `renderer` だけ） | 物理 100 Hz（`dt = 1/physics_hz`）、substeps、自己衝突なし、`max_collision_pairs`・`multiplier_collision_broad_phase`（岩の数に合わせる）。`genesis_wl`、`genesis_site`、`machine_scene` のシーンは最大 2 つ。`ScenePhysics`（動力学的な型の機械、粒プール、粒子のどれかがあるとき）は重力ありで毎 tick `step` する。描画のシーン（`SceneView`）は重力 0 で `step` しない。`OwnSceneLoader` と `OwnSceneSite`（レイトレーサ、Nyx）はシーンが 1 つ。運動学的な型で粒プールがないときは `step` しない（`OwnSceneSite` は重力も 0） |
| `gs.options.VisOptions`、`gs.options.vis.DirectionalLight` | `backends/render_setup.py::vis_options` | 描画の設定の太陽光・環境光・背景色・影 |
| `gs.morphs.Plane` | シーンを作る各クラス、`_worker_main` | 地面の衝突平面（土山は衝突体ではない。§3 の車輪支持を参照）。描画のシーン（`SceneView`）は `collision=False`（または平面なし）で、衝突する平面は `ScenePhysics` にある。`OwnSceneSite` が `collision=False` にするのは、運動学的な型で粒プールがないときだけ |
| `gs.morphs.URDF(file, pos, fixed, collision)` | `SceneView`（すべての機械。描くだけで、`Kinematic` で置く）、`ScenePhysics`（動力学的な型の機械の剛体。`wl_scene.py::LoaderMember.add_body`、`site_physical.py::PhysicalSiteTruck.add_entities`／`PhysicalSiteCrawler.add_entities`／`fleet_physical.py::PhysicalLoader.add_entities` で読む）、`OwnSceneLoader._build_scene`、`OwnSceneSite._build`（両方。運動学的な型は固定で `collision=False`）、`OwnSceneFleet._build`（機械とダンプトラック）、`_worker_main` | COARIA が書き出した URDF（§3 の robots）を読む |
| `gs.morphs.Box(fixed=True, visualization=False)` | `wl_scene.py::LoaderMember.add_body`（車輪支持）、`ScenePhysics`（ダンプトラック。箱は `wl_scene.py::truck_boxes`）、`OwnSceneLoader._build_scene`、`PhysicalLoader.add_entities`、`PhysicalSiteTruck.add_entities` | 車輪ごとの支持の箱、ダンプトラックの車体・運転台の衝突用の箱 |
| `gs.morphs.Mesh(convexify=True)`、`gs.materials.Rigid(rho, friction)`、`gs.surfaces.Rough(color)` | `backends/parts/grain_pool.py::GrainPool.__init__` | 剛体の粒（全材料の既定。形は COARIA の `scene_assets.grain_mesh`（`rock_mesh` / `clod_mesh`）で作った OBJ、ρ・摩擦は材料の `GrainSpec`） |
| `gs.morphs.Terrain(height_field, horizontal_scale, vertical_scale, visualization=False)` | `backends/genesis_fleet.py::add_quarry_collision`（`fleet_scene.py::FleetPhysics` と `OwnSceneFleet._build` が呼ぶ） | 採石場の壁と底の **静的な** 衝突用高さ場（ダンプトラックが壁を抜けないように）。動的には変えない |
| `gs.materials.Kinematic()` | `SceneView`（すべての機械）、`OwnSceneLoader._build_scene`（`--motion kinematic`）、`OwnSceneSite._build`（動力学的な型の表示用の URDF）、`OwnSceneFleet._build` | COARIA が姿勢を書き、描くだけのもの（運動学的な型の機械、動力学的な型の表示用の URDF、CAD のトラックの表示） |
| `gs.materials.Rigid(friction=1.0)` | `PhysicalSiteTruck.add_entities`、`OwnSceneFleet._build` | ダンプトラック（剛体） |
| `gs.materials.Rigid(coup_friction=...)`、`gs.materials.Rigid(gravity_compensation=1.0)` | `ScenePhysics`、`wl_scene.py::LoaderMember.add_body`、`OwnSceneSite._build`、`OwnSceneFleet._build`、`PhysicalLoader.add_entities`、`backends/genesis_tool_proxy.py::ToolProxy` | 地面・機械・作業具の代わりの剛体を粒子のソルバーと結合する（`--granular mpm`）。姿勢を書く間に落ちてはいけない作業具の代わりの剛体と表示用の URDF |
| `gs.morphs.MJCF`、`gs.morphs.MeshSet` | `ToolProxy` | 自由関節の作業具の代わりの剛体（作業具の板） |
| `scene.build()`、`scene.step()`、`scene.reset()` | シーンを作る各クラス、`ScenePhysics.step`、`GenesisWheelLoaderBackend._warmup` | build は 1 回だけ。毎フレームの scene の作り直しはしない |

### 2.2 剛体の操作と読み取り

| API | 使う場所 | 何のため |
|---|---|---|
| `entity.get_joint(name).dofs_idx_local`、`.link.idx`、`entity.get_link(name).idx / .idx_local`、`entity.joints`、`entity.links`、`entity.base_link`、`entity.dof_start` | `backends/parts/loader_dynamics.py::bind_loader`、`DynamicLoader.measure_taps`、`GrainPool.post_build`、`backends/parts/truck_body.py::DumpTruck.attach` | 関節名・リンク名から自由度とリンクの番号を引く |
| `entity.get_dofs_limit`、`entity.get_mass` | `bind_loader`、`DynamicLoader.post_build` | 作業機の可動範囲、駆動モデルに渡す質量 |
| `entity.set_dofs_kp / set_dofs_kv / set_dofs_force_range` | `parts/loader_dynamics.py::DynamicLoader.configure`、`configure_action_actuators`、`DynamicLoader._apply_wheels`、`DumpTruck.attach` | PD のゲインと力の上限（油圧のリリーフ圧の代わり、ブレーキの保持トルク） |
| `entity.set_dofs_stiffness` | `bind_loader`、`DumpTruck.attach` | サスペンションのバネ（減衰は URDF の `<dynamics damping>`） |
| `entity.control_dofs_position / control_dofs_velocity / control_dofs_force / control_dofs_position_velocity` | `parts/loader_dynamics.py::apply_action_targets`、`DynamicLoader.apply_machine`、`_apply_wheels`、`DumpTruck.spin` | 作業機の目標角、車輪の速度・トルク |
| `entity.get_dofs_position / get_dofs_velocity / get_dofs_control_force` | `parts/loader_dynamics.py::apply_action_targets`、`DynamicLoader.apply_action`、`apply_machine`、`taps` | 関節角・角速度、ポンプ圧の推定に使う制御力 |
| `entity.get_links_pos / get_links_quat / get_links_vel / get_links_ang` | `parts/loader_dynamics.py::DynamicLoader.taps`、`measure_taps` | センサーのモデルに渡すリンクの状態（§3 のセンサーのモデルの行） |
| `entity.get_links_acc / get_links_acc_ang` | `scripts/measure_imu_accel.py`、`tests/test_imu_genesis.py` | 比較・計測用のみ（センサーモデルの入力ではない）。IMU の差分の加速度を Genesis 自身のリンクの加速度と比べる |
| `entity.get_pos / get_quat`、`link.get_pos / get_quat` | `parts/loader_dynamics.py::DynamicLoader.base_pose`、`tool_pose` | 車体とバケットの姿勢 |
| `entity.get_qpos`、`entity.set_qpos` | `GenesisWheelLoaderBackend._machine_state`、`wl_scene.py::LoaderView._pose_machines`、`_worker_main` | ホイールローダーの描画（どの描画モードでも）: 物理側の機械の状態を描画側のシーンに写す |
| `entity.set_dofs_position`、`entity.set_pos / set_quat` | `SceneView.pose_scene`、`OwnSceneFleet._pose_robot`、`OwnSceneFleet._pose_cad_truck`、`DumpTruck._place_at_start` | 運動学的な型の機械の姿勢を書き込む |
| `entity.set_links_mass / set_links_COM / set_links_inertia` | `DumpTruck.update_payload`、`site_physical.py::PhysicalSiteTruck.update_payload` | 荷台の積荷の質量をトラックの `payload` リンクに載せる |
| `entity.control_dofs_position_velocity`、`control_dofs_velocity`、`control_dofs_force`、`set_dofs_kp / kv / force_range`、`get_dofs_control_force`、`get_links_net_contact_force` | `site_physical.py`（`PhysicalSiteTruck`、`PhysicalSiteCrawler`）、`fleet_physical.py::PhysicalLoader` | 動力学的な型の現場・複数台の機械: 作業機はトルクの上限つきの PD、車輪と履帯のローラーは速度、report 用の接触力 |
| `entity.set_qpos(..., zero_velocity=False)`、`entity.set_dofs_velocity` | `ToolProxy.drive`。`set_qpos` は `PhysicalLoader.reset` も | 作業具の代わりの剛体の姿勢を書き、次の姿勢までの速度を与える（粒子との結合はリンクの速度を読む） |
| `scene.sim.rigid_solver.set_base_links_pos / set_base_links_quat` | `parts/loader_dynamics.py::LoaderBody.support`、`GenesisWheelLoaderBackend._warmup`、`GrainPool._set`、`SceneView.pose_scene`、`_worker_main` | 車輪支持の箱・粒・運動学的な型の機械を毎 tick 瞬間移動させる（全体の番号で一括） |
| `scene.sim.rigid_solver.set_dofs_velocity`、`get_links_pos / get_links_quat / get_links_vel` | `GrainPool._set`、`GrainPool.update`、`GrainPool.apply_cohesion`、`LoaderBody.support`、`GenesisWheelLoaderBackend._snapshot` | 粒の初速、粒と車輪の位置（一括の読み取り） |
| `scene.sim.rigid_solver.apply_links_external_wrench(force, torque, links_idx)` | `DynamicLoader.apply_tool_wrench`（バケット）、`GrainPool.apply_cohesion`（粒）、`backends/site_physical.py::PhysicalSiteCrawler.reaction`、`backends/fleet_physical.py::PhysicalLoader._reaction` | T0 地形の切削抵抗と積荷の重さを、作業具のリンクに外力として 1 つ与える（動力学的な型の現場・複数台の機械では動きを妨げる向きだけ）。soil の粒どうしの粘着・粘性減衰の力（COARIA が計算。Genesis 1.5.0 の剛体には粘着のパラメータがない） |

### 2.3 描画

| API | 使う場所 | 何のため |
|---|---|---|
| `scene.add_camera(res, pos, lookat, fov, far, debug / spp / denoise)` | `backends/wl_visuals.py::WLVisuals.add_cameras`、`SceneView.build`、`OwnSceneFleet._build` | オフスクリーンのカメラ。引数は `backends/render_setup.py::camera_kwargs` が描画の設定から決める |
| `camera.set_pose(pos, lookat, up)`、`camera.render(rgb, depth, force_render)` | `WLVisuals.render`、`backends/camera_ticks.py::CameraTicks`、`OwnSceneFleet._render`、`backends/render_setup.py::CameraPipeline.render` | カメラを動かして RGB（必要なら深度）を得る。後に COARIA のセンサーモデルをかける |
| `scene.draw_debug_mesh(mesh, T)`、`scene.clear_debug_object` | `WLVisuals._replace`、`SceneView._replace`、`OwnSceneFleet._replace` | 地形・積荷・背景・コンベヤを Genesis の debug メッシュとして描く（地形の revision が変わったときだけ描き直す。描いたメッシュに収まるときはその場で書き換え（`backends/marker_inplace.py::rewrite`）、収まらなければ置き換える） |
| `gs.renderers.RayTracer(lights, env_surface, ...)`、`gs.renderers.SphereLight`、`gs.surfaces.Emission` | `backends/render_setup.py::scene_renderer` | `--renderer raytracer` のレイトレーサ（LuisaRender） |
| `gs.surfaces.Plastic`、`gs.textures.ImageTexture` | `backends/raytrace_mirror.py::RayTraceMirror._create` | レイトレーサ用の表示メッシュの面とパレットのテクスチャ |
| `gs.renderers.Rasterizer` | `scripts/preview_cad_models.py` | CAD モデルのプレビュー（スクリプトだけ） |
| ビューア（`show_viewer=True`）、`scene.visualizer.update()` | シーンを作る各クラス、`backends/camera_ticks.py::CameraTicks` | 対話の画面（任意。既定はなし） |

## 3. COARIA のオリジナル

| 分野 | ファイル | 何をするか | Genesis との関わり |
|---|---|---|---|
| Core の契約 | `core/contracts.py`、`core/interfaces.py`、`core/machine.py`、`core/machine_io.py`、`core/sensors.py`、`core/runtime.py` | `Action` / `Observation` / `Stamp`（時刻領域・epoch・sequence・期限）、`MachineCommand` / `MachineFeedback`、プロファイルとセンサーセットのデータ型、`RobotBackend` / `SimulationBackend` / `Policy` などの Protocol | なし（Genesis・ROS・torch を import しない。`tests/test_machine_contract.py::test_core_and_drive_model_import_no_heavy_frameworks` で確かめる） |
| T0 地形と体積の台帳 | `terrain/heightfield.py`（`HeightfieldTerrain.interact`、`relax`、`relax_local`、`deposit`）、`terrain/protocol.py` | 高さ場を土砂の唯一の台帳にする。バケットの包絡で切削し、積荷・押し出し・こぼれ・`dynamic_volume`・`outside_volume` で体積を保つ。安息角の緩和（局所は毎 tick、全体は terrain_hz） | なし（NumPy だけ）。結果は外力（§2.2）と debug メッシュ（§2.3）で Genesis に渡る |
| 道具のモード | `terrain/heightfield.py::BucketGeometry`（`mode`: `attitude` / `drive` / `push`） | ホイールローダー・バックホウ・ドーザーの土砂の扱いの違い | なし |
| 荷台の積荷 | `terrain/vessel.py::VesselLoad` | ダンプトラックの荷台の中の小さな高さ場 | なし。トラックの質量は `PhysicalSiteTruck.update_payload` が Genesis に書く（粒子・レイトレーサ・Nyx を使う複数台では `DumpTruck.update_payload`） |
| 外力による結合 | `backends/genesis_wl.py::GenesisWheelLoaderBackend._terrain_tick` | 切削抵抗と積荷の重さを 1 つのレンチにまとめ、上限 250 kN で切る | `apply_links_external_wrench` |
| 車輪支持の箱 | `backends/parts/loader_dynamics.py::LoaderBody.support` | 車輪ごとに高さ場の支持面を最小二乗で求め、固定の箱の上面をそこへ瞬間移動させる。土山は Genesis の衝突体ではない | `set_base_links_pos / quat`。接触と摩擦は Genesis が解く |
| 剛体粒プール（T1） | `backends/parts/grain_pool.py::GrainPool`（`genesis_wl`・`genesis_site`・`genesis_fleet` が使う）、`terrain/grain_cohesion.py` | 上限つきの剛体の粒（全材料の既定）を、切削・こぼれの体積から出し、着地・静止・バケット内・荷台で台帳に戻す。soil は粒どうしの粘着・粘性 | 粒は Genesis の剛体。出し入れは `set_base_links_pos` と `set_dofs_velocity`（scene は作り直さない） |
| 駆動モデル | `machines/wheel_loader.py::WheelLoaderDrive` | ペダル・レバー → エンジン・油圧ポンプ・スプール・ブレーキ・転がり抵抗 → 車輪トルクと関節の速度要求（値は暫定） | なし。結果を `DynamicLoader.apply_machine` / `_apply_wheels` が PD 制御とトルクで Genesis に渡す |
| バックホウ・ドーザー・ダンプトラック（運動学的な型／動力学的な型） | `backends/genesis_site.py::SiteSimulator`、`backends/site_unit.py`、`backends/site_physical.py`（`PhysicalSiteTruck`、`PhysicalSiteCrawler`）、`backends/genesis_tool_proxy.py::ToolProxy`、`backends/site_joint.py::SiteJointBackend`、`robots/site_machines.py` | 運動学的な型: 走行と関節を上限の中で積分する。動力学的な型: トラックは車輪で走り、バックホウ・ドーザーはローラーの履帯とトルクの上限つきの作業機。地形との作用は T0。剛体粒プールと、実験の MPM の粒子モード（`granular="mpm"`）を選べる | 運動学的な型で粒プール・粒子なし: Genesis は描画だけ（`step` しない。カメラがないときは Genesis を build しない）。動力学的な型・粒プール・粒子: Genesis の剛体（と MPM）を毎 tick `step` する |
| 複数台の連携 | `backends/genesis_fleet.py::FleetSimulator`、`backends/fleet_scene.py::FleetScene`、`policies/fleet_demo.py::FleetDirector`、`policies/truck_route.py::RouteDriver`、`backends/parts/loader_kinematics.py::KinematicLoader`、`backends/parts/truck_body.py::DumpTruck`、`backends/parts/tool.py::_ToolSlot`、`backends/fleet_physical.py::PhysicalLoader` | 1 つの地形を複数の道具で共有し、積込みの段取りを回す | ダンプトラックは Genesis の剛体（車輪の速度で走る）。運動学的な型では機械は `Kinematic`。`motion="dynamic"` ではホイールローダーが動力学的な型（`PhysicalLoader`）、ショベルが `CrawlerUnit`（`backends/site_unit.py`。車体は `PhysicalSiteCrawler`） |
| 上位の制御・制御（デモとサンプル） | `policies/*.py`、`control/target_tracking.py::TargetTracker`、`control/path_following.py::PurePursuit`、`control/front_sequence.py` | 掘削・積込みのスクリプト、目標値 → 機械レベルの指令の追従、経路追従 | なし（実機でも得られる量だけを入力にする） |
| Mock backend | `backends/mock.py`、`backends/mock_machine.py::MockMachineBackend` | 物理エンジンなしの決定的な状態遷移。契約とテスト用 | なし |
| 機械の入出力 | `machine_io/files.py`（YAML の検査）、`machine_io/actuators.py`（`CalibratedActuator`、`ServoRateActuator`）、`machine_io/controllers.py`（低レベル制御器（controller）。意図 → RAW）、`machine_io/backend.py::MachineIoBackend`、`machine_io/can_codec.py` | RAW（PWM・電圧・CAN の例・関節の角速度・レバー）↔ 正規化の入力、むだ時間・遅れ・レート制限、期限切れの fallback | なし。内側の backend（Mock か Genesis）を 1 tick ずつ進める |
| センサーのモデル | `machine_io/sensors/models.py`（`GnssModel`、`ImuModel`、`JointEncoderModel`、`WheelSpeedModel`）、`machine_io/sensors/sampler.py::SensorSampler` | 取得時刻・周期・遅れ・雑音（種は epoch ごと）・欠損 | Genesis のセンサーは使わない。`GenesisWheelLoaderBackend.sensor_taps` が読む Genesis の状態は次のとおり: リンクの位置・姿勢・速度・角速度（`get_links_pos / quat / vel / ang`。論理リンク rear_body / front_body / boom / bucket は関節からたどる）、関節角と角速度（`get_dofs_position / velocity`）、車輪の周速（車輪の自由度の角速度の平均 × 半径、`DynamicLoader._measure_wheels` で計算）。IMU の加速度は Genesis の加速度ではなく、取付点の速度の差分（`ImuModel.sample`） |
| ROS 2 SIM ブリッジ | `adapters/ros2/bridge.py::SimBridge`、`adapters/ros2/backend.py::make_backend`、`adapters/ros2/machine_io/` | 指令・フィードバック・`/clock`・lockstep の step サービス・機械の入出力のトピック | `make_backend("genesis")` は `GenesisWheelLoaderBackend`（`control_mode` は `machine` か `joint`）か、`genesis_site` の機械なら `SiteJointBackend`（`joint` だけ）を作る。カメラ・深度画像・LiDAR は任意。ROS のコールバックが Genesis を直接さわることはない |
| 関節レベルの指令 | `joint_io/converter.py`（ブリッジの `--joint-converter`）、`backends/site_joint.py::SiteJointBackend` | 開発者の指令の信号を、駆動する関節ごとの角速度に変える。`genesis_site` の機械を関節の指令の契約（スキーマ・epoch・期限・fallback）の後ろに置く | `joint_io` はなし。`SiteJointBackend` は `SiteSimulator` を動かす |
| C++ フロントエンド | `ros2/coaria_bridge_cpp/src/frontend.cpp`、`adapters/ros2/shm_host.py::ShmHost`、`adapters/ros2/shm.py` | ROS の処理を C++ に出し、物理のプロセスとは POSIX 共有メモリでつなぐ（実験的） | なし（物理のプロセスの中身は上と同じ backend） |
| 外部トピックブリッジ（任意の拡張） | `adapters/ros2/ext_topics/bridge.py::ExtTopicsBridge`、`adapters/ros2/ext_topics/machines.py`（`ExcavatorAdapter`、`WheelLoaderAdapter`） | 外部の ROS 2 トピックを COARIA の simulator に変換する任意の拡張（[ext_topics_bridge.ja.md](ext_topics_bridge.ja.md)） | バックホウは `SiteSimulator`（カメラなしなら Genesis なし）、ホイールローダーは `make_backend` 経由 |
| 機体モデルの生成 | `robots/wheel_loader.py::WheelLoaderSpec`、`robots/dump_truck.py::truck_urdf` | CAD のローダーのシミュレーター用の写し（中空のバケットの板、センサー台の衝突の削除）、ダンプトラックの簡略な物理の体（箱と円柱） | 出力の URDF を `gs.morphs.URDF` が読む |
| CAD の正規化と塗り分け | `robots/cad_models.py`（`urdf_text`、`write_urdf`、`Paint`、`LinkageSolver`） | `assets/models` の CAD の書き出しの座標系を COARIA の規約（x 前、z 上、正の向き）にそろえ、メッシュの間引きと部位ごとの色を付ける | 出力の URDF を Genesis が読む |
| サスペンションの注入 | `robots/wheel_suspension.py::add_wheel_suspension`、`spring` | 車輪と親リンクの間に直動のバネ・ダンパの関節を足した URDF を書く | バネ定数は build の後に `set_dofs_stiffness` で入れる |
| 描画の設定 | `rendering/quality.py::render_quality`、`backends/render_setup.py::vis_options`・`scene_renderer` | `--renderer` (`rasterizer` / `raytracer`) × `--quality` (`fast` / `balanced` / `camera`) | Genesis の光源・レンダラの引数に変換する |
| カメラ画像の後処理 | `rendering/camera_model.py::CameraModel`、`backends/render_setup.py::CameraPipeline` | 描画した RGB に露出・ホワイトバランス・レンズのゆがみ・ノイズ・JPEG をかける | Genesis の `camera.render` の出力を後で加工する |
| 地形の色 | `rendering/shading.py`、`backends/scene_assets.py::TerrainTiles`、`grid_mesh` | 高さ場の頂点の色、変わったタイルだけの描き直し | debug メッシュで Genesis に渡す |
| 背景の素材 | `backends/scene_assets.py`（`field_scenery`、`quarry_pit`、`river_pit`、`rock_mesh`、`RockInstancer`） | 採石場・河川跡・プラント・木・岩（trimesh で作る） | debug メッシュ。`rock_mesh` だけは岩の衝突形状にもなる |
| 非同期描画ワーカー | `backends/wl_render_worker.py::AsyncRenderer`、`_worker_main` | 描画だけのシーンを別のプロセスに持ち、状態のスナップショットから描く。高さ場と画像は共有メモリ | ワーカーは自分の Genesis のシーンを持ち、`step` しない |
| 読み出しを後にする描画、split の描画 | `backends/deferred_readback.py`、`backends/split_render.py` | `--render deferred`: カメラの画像を次のカメラの周期で読む。現場の `split`: 更新・描画・読み出しを 3 つの step に分ける | Genesis 1.5.0 の内部に頼る（§4.2） |
| ラスタライザを速くする部品 | `backends/marker_inplace.py`、`backends/prim_cull.py`、`backends/context_sync.py`、`backends/gl_context.py`、`backends/gl_release.py`、`backends/render_setup.py` | debug メッシュをその場で書き換える。表を作り直さずに描く物を隠す。変わらない GL コンテキストの処理を飛ばす。GL コンテキストを複数の描画の間持つ。捨てたシーンの GL コンテキストを放す | Genesis 1.5.0 の内部に頼る（§4.2） |
| LiDAR | `rendering/lidar_mesh.py`、`rendering/lidar_objects.py`、`backends/lidar_producer.py` | レイキャスト: 地形は高さ場へ、物体は表示メッシュへ（numba の BVH、NumPy の代わりの経路あり）、粒は球 | Genesis のセンサーは使わない。姿勢とメッシュを backend から読む |
| 機械のパッケージ | `machines/package.py`（`$COARIA_MACHINE_PATH`） | ソースの外のディレクトリ（URDF + `coaria_machine.toml`）から機械を読む | URDF は `gs.morphs.URDF` が読む |
| RayTraceMirror | `backends/raytrace_mirror.py::RayTraceMirror` | レイトレーサは debug メッシュと頂点の色を描かないので、表示メッシュをパレットのテクスチャつきの変形メッシュとして LuisaRender に写す | Genesis の内部クラスのメソッドを使う（§4） |
| 表示/非表示 | `backends/parts/grain_pool.py::EntityVisibility` | 待機中の粒をカメラの画像から隠す（物理はそのまま。`prim_cull`、`mesh.is_visible` は代わりの経路だけ） | Genesis の内部を使う（§4） |
| 真値の分離 | `backends/genesis_wl.py::GroundTruth`、`tests/test_gt_isolation.py` | 評価用の真値を上位の制御・アルゴリズムの入力に混ぜない | なし |

## 4. 境界と依存

### 4.1 版の固定

- `pyproject.toml` の `[sim]` で `genesis-world==1.5.0`、Docker は `docker/ros2-genesis-constraints.txt` で `genesis-world==1.5.0`。
- LuisaRender は Genesis のサブモジュールと同じコミットを手元でビルドしたもの（[architecture.ja.md §8.1](architecture.ja.md#81-版)）。Python の依存には入っていません。

### 4.2 公開の API ではないもの・Genesis の振る舞いに頼っているもの

| 何に頼っているか | COARIA の場所 | 中身 | 合わないときの動き |
|---|---|---|---|
| `genesis.ext.pyrender.renderer.Renderer._marker_xray_pass`（非公開のメソッド）を差し替える | `backends/parts/util.py::_disable_marker_xray` | debug メッシュが機体の前に透けて見える描画を止める（表示だけ） | `ImportError` / `AttributeError` なら何もしない（Genesis の既定の見え方に戻る） |
| `scene.visualizer.context._shapes_nodes`、`StaticMeshBatch`、`invalidated_by`、`context._scene._meshes_updated`、`bump_revision()`。隠すのは `prim_cull`、pyrender のノードの `mesh.is_visible` は代わりの経路だけ | `backends/parts/grain_pool.py::EntityVisibility` | 待機中の粒を画像から隠す | 例外なら `disabled` になり、全部描く |
| `JITRenderer.set_primitive` を包み、各プリミティブの頂点の範囲を 1 回だけ計算する（`_cache_primitive_bounds`）。`genesis.utils.particle.particles_to_mesh` を包み、空の粒子の面を遠くの三角形 1 つに替える（`_park_empty_particle_surfaces`） | `backends/render_setup.py` | 表を作り直すたびの、変わらない CAD のメッシュの計算を減らす。空の粒子の面で LuisaRender が止まるのを防ぐ | 包んだ関数が変わると合わなくなる |
| `JITRenderer.set_primitive / update`、その配列 `n_indices`、`render_flags`、`bounds_geom`、`translation_bounds(_grid)`、`pose`、`scene_bounds`、`_primitive_index`、`primitive_list`、`_scene`、`JITRenderer.update` の範囲の計算 | `backends/prim_cull.py` | 描く数を 0 にして隠す。プリミティブの表を作り直さない | `ImportError` なら入れない。ほかの変更では壊れる |
| `pyrender.Scene.add_node / _remove_node / clear`、`JITRenderer.update_context` とその `_context_revision` | `backends/context_sync.py` | ノードの追加・削除がない間は GL コンテキストの処理を飛ばす | `ImportError` なら入れない。ほかの変更では壊れる |
| `Camera._rasterizer` の `_offscreen` と `_renderer`、`OffscreenRenderer.make_current / make_uncurrent` | `backends/gl_context.py` | 複数のカメラの描画の間、オフスクリーンの GL コンテキストを持ち続ける | 属性が変わると壊れる |
| `genesis.ext.pyrender.offscreen.OffscreenRenderer`（`__init__` がコンテキストを作る） | `backends/gl_release.py` | 新しいシーンの前に、捨てたシーンの GL コンテキストを放す | クラスが変わると壊れる |
| `Visualizer.context` の `_shapes_nodes[marker].nodes` と `jit`（`_primitive_index`、`update_buffer`、`bounds_geom`、`centroid_geom`）、pyrender の `Primitive` の属性と `Primitive._add_to_context` のバッファ | `backends/marker_inplace.py` | 描いた debug メッシュをその場で書き換える | 収まらないときは False を返し、メッシュを置き換える。構造が変わると壊れる |
| `Renderer._read_main_framebuffer`、`Renderer.render`（`_latest_znear / _latest_zfar`）、`Camera._rasterizer`（`_offscreen`、`_camera_targets`、`_renderer`）。`prefetch_depth` は `_read_main_framebuffer` の中身（`_main_fb_ms`、`_main_fb`、`_main_fb_dims`、`jit.read_depth_buf / read_color_buf`、`_resize_image`）も | `backends/deferred_readback.py` | カメラの画像を後で読む（`--render deferred`、現場の `split`） | メソッドや属性が変わると壊れる |
| `genesis.vis.rasterizer_context.RasterizerContext.update` と `Visualizer.context` | `backends/split_render.py` | カメラの周期でノードを合わせ、1 step 後に合わせ直さずに描く（現場の `split`） | 更新の経路が変わると壊れる |
| `genesis.vis.raytracer.LuisaRenderPy.init(backend=...)` を包んで `cpu` を `cuda` に変える | `backends/render_setup.py::_luisa_on_cuda` | 物理は CPU のまま、レイトレーサを CUDA で動かす。Genesis 1.5.0 はレイトレーサを物理の backend で起動する（`genesis/vis/raytracer.py` の `LuisaRenderPy.init(... backend=backend)` をソースで確認） | 版が変わると起動のしかたが変わるかもしれない（未確認） |
| `genesis/ext/LuisaRender/build/bin` を `sys.path` に足す | `backends/render_setup.py::raytracer_available` | Genesis 1.5.0 と同じやり方で `LuisaRenderPy` を探す | 見つからなければ `--renderer raytracer` はエラー |
| `scene.visualizer.raytracer` の `add_surface`、`add_deformable`、`update_deformable` | `backends/raytrace_mirror.py::RayTraceMirror` | Genesis の内部クラスの公開メソッド。拡張用の API として文書化はされていない | 署名が変わると壊れる |
| `camera.render(force_render=True)` | `WLVisuals.render`（`sync_scene`）、`backends/camera_ticks.py::CameraTicks`、`OwnSceneFleet._render` | `step` しないシーンでは、Genesis が姿勢を読み直さない（シミュレーションの step の番号が進まないため）。各フレームの最初のカメラで強制する | 振る舞いが変わると、古い姿勢の画像になる |
| `camera.set_pose(..., up=(0, 0, 1))` | `WLVisuals.render` | `up` を渡さないと Genesis は前のカメラの y 軸を使い、ロールが姿勢の履歴で変わった | — |
| `gs._initialized`（モジュールの非公開の旗） | シーンを作る各クラス | 同じプロセスで `gs.init` を 2 回呼ばない | 名前が変わると 2 回目の `gs.init` で失敗する |
| `scene.sim.rigid_solver.collider.collider_state.n_contacts` | `backends/genesis_wl.py::_n_contacts`（`log_contacts` のときだけ） | 接触の数を記録する | 計測の機能だけが壊れる |
| `scene.sim.rigid_solver` の全体の番号（`link.idx`、`dof_start`）での一括の読み書き | `GrainPool`、`LoaderBody.support`、`_worker_main` | entity ごとに呼ぶより呼び出しの数が少ない | 番号の付け方が変わると、別のリンクを動かす |
| Genesis が固定の関節でつながったリンクを 1 つにまとめる | `DynamicLoader.measure_taps` | 生成モデルの `rear_body_link` は `base_link` にまとめられるので、屈曲の関節の親リンク（`parent_idx`）からたどる | 名前で引いていないので、まとめ方が変わっても動く見込み（未確認） |
| URDF の mimic 関節を Genesis が等式の拘束にする | `DynamicLoader.configure`（docstring） | mimic の関節は駆動しない | — |
| `gs.morphs.Nowhere(n_particles=...)`（docstring は「emitter 用。内部用」）で粒子の上限を確保し、`set_particles_pos` → `set_particles_vel` → `set_particles_active` で有効化する | `backends/genesis_granular.py::GenesisParticlePatch`（実験） | 実行中に scene を作り直さずに、局所の粒子のパッチを出し入れする。3 つの関数は MPM / PBD が共通に使う `ParticleSolver` にある（ソースで確認） | 内部用の morph なので、版が変わると使えなくなるかもしれない |
| `get_mass()` が待機中の粒子も数える | `GenesisParticlePatch`（台帳） | 台帳は COARIA が有効にした粒子の数 × psize³ で数え、`get_mass()` を使わない | — |
| PBD.Liquid は `rho` を粒子 1 個の質量として使う（`pbd_entity.py` の `mass=self.material.rho`） | `GenesisParticlePatch`（`--granular pbd`） | ρ × psize³ を渡して、かさ密度を合わせる | 版が変わって ρ の意味が直ると、粒子が psize³ 倍軽くなる。版を上げるときに確かめ直す |
| `surface.vis_mode="particle"`（1.5.0 では非推奨の警告が出る） | `GenesisParticlePatch`（`--granular-vis particle`） | 粒子を球で描く | 非推奨の機能が消えると、描き方を `EntityVisOptions` に移す必要がある |
| 最初の岩の接触でカーネルがその場でコンパイルされる（1 回の制御周期が長く止まる） | `GenesisWheelLoaderBackend._warmup` | build のときに岩と箱を接触させて 40 step 回し、`reset` する | 版によってはいらなくなる |

### 4.3 版を上げるときに起きうること

- 上の表の非公開のものは、名前や構造が変わると黙って効かなくなるもの（`_disable_marker_xray`、`EntityVisibility`、`render_setup` の包み、`ImportError` のときの `prim_cull`・`context_sync`）と、例外で止まるもの（`RayTraceMirror`、`_luisa_on_cuda`、全体の番号での一括操作、`gl_context`、`gl_release`、`marker_inplace`、`deferred_readback`、`split_render`）があります。
- 物理の結果（接触・摩擦・PD 制御）が変わると、駆動モデルの値（暫定）、作業機の force range、車輪のブレーキの保持（`WHEEL_HOLD_KV`）、`docs/bench/` の計測値の比べ方が変わります。
- 確かめ方: Genesis の入った環境で、skip されないテスト（`tests/test_genesis_wl.py`、`tests/test_genesis_machine.py`、`tests/test_async_render.py`、`tests/test_raytracer.py`、`tests/test_fleet.py`、`tests/test_site_machines.py`、`tests/test_site_split_render.py`、Docker の `test_ros2_genesis` など）を流し、`scripts/bench_*.py` の値を前の版と比べます。1.5.0 以外では確かめていません。

## 5. 使っていない Genesis の機能

| 機能 | Genesis 1.5.0 にあるか | 使わない理由 | 記録 |
|---|---|---|---|
| 粒子・連続体（MPM / SPH / PBD / FEM の entity） | ある（`genesis/engine/entities/` に `mpm_entity.py`、`sph_entity.py`、`pbd_entity.py`、`fem_entity.py`） | 既定では使わない。T0 の高さ場を台帳にし、全山の MPM を既定にしない。MPM（ホイールローダーは PBD も）を実験の opt-in で使える（`--granular mpm / pbd`。局所の範囲だけ。[granular_entities.ja.md](granular_entities.ja.md)）。SPH・FEM は Genesis の機能で、COARIA では使わない | [algorithms.ja.md §1](algorithms.ja.md#1-t0-高さ場の地形)、[granular_entities.ja.md §4](granular_entities.ja.md#4-計測)、`src/coaria/terrain/README.ja.md` |
| 実行中に形の変わる衝突用の高さ場 | `gs.morphs.Terrain` はあるが、実行中に変える API は確かめていない | 土山は衝突体にせず、車輪支持の箱で代える。`gs.morphs.Terrain` は静的な壁（`add_quarry_collision`）にだけ使う | [terrain_materials.ja.md §3](terrain_materials.ja.md#3-genesis-との結合何が衝突物か)、[algorithms.ja.md §3](algorithms.ja.md#3-車輪の支持) |
| Genesis のセンサー（`scene.add_sensor` と `IMU`、`Raycaster`（`Lidar` という別名）、`DepthCamera`、`ContactForce`、`JointTorque` など） | ある（`genesis/options/sensors/`、`Scene.add_sensor` をソースで確認） | 評価していません（未確認）。COARIA のセンサーは backend に依らない契約（取得時刻、周期、遅れ、epoch ごとの種、論理リンクへの取付）で、Mock・Genesis・実機で同じ形にするため、backend の `sensor_taps` から COARIA のモデルで作る。ソースでは、`Raycaster` は剛体の衝突形状と `use_visual_raycasting` のメッシュにだけ当たり、毎 step 撃ち、`min_range` を使わない。T0 の地形（debug メッシュ）には当たらない。COARIA の LiDAR は、地形は高さ場へのレイキャスト、物体は表示メッシュへのレイキャスト（`lidar_mesh`） | [machine_io.ja.md](machine_io.ja.md)、[architecture.ja.md §12](architecture.ja.md#12-未確認制約) |
| Nyx（`gs-nyx-plugin`、Vulkan のパストレーサ） | Genesis 本体ではなくプラグイン | 実験の opt-in（`--renderer nyx`、素の Linux、別の venv か Docker。[architecture.ja.md §8.5](architecture.ja.md#85-nyx実験的)）。WSL2 では使えない（Vulkan の GPU デバイス／RT 拡張がない） | [rendering_basics.ja.md §6.4](rendering_basics.ja.md#64-nyx-と-madrona) |
| 複数環境の並列（`n_envs` のバッチ） | ある | 使っていない（1 シーン 1 環境（n_envs=1）。並列はプロセスを分ける。`scripts/bench_render_parallel.sh`） | [realtime_performance.ja.md](realtime_performance.ja.md) |
| Genesis の記録（recorders）、動画の録画 | ある（`genesis/recorders/`） | 使っていない。画像は COARIA の `Observation` の `SensorFrame` で出し、動画はスクリプト（`scripts/make_gif.py` など）で作る | — |

## 6. どちらの側を差し替える・広げるか

| やりたいこと | 入口 | 守ること |
|---|---|---|
| 自分の制御・プランナーを使う（Genesis に触れない） | ROS 2: [ros2.ja.md](ros2.ja.md)、[machine_io.ja.md](machine_io.ja.md)、[ext_topics_bridge.ja.md](ext_topics_bridge.ja.md)（任意の拡張）。Python: `core/interfaces.py` の `Policy`、`machine_io/episode.py` の `IntentPolicy` | 入力は観測とセンサーだけ（真値は入れない）。指令には時刻・期限・sequence |
| Genesis の API で直接作る | `GenesisWheelLoaderBackend` の `scene`・`robot`（最初の `connect()` の後の属性）。`scene` は剛体のシーンで、なければ描画のシーン、どちらもなければ `None`。カメラと表示のメッシュは `vis.scene` にある。ぶつかる物は `ScenePhysics` に、見える物は `SceneView.build` に、`scene.build()` の前に足す | 毎フレームの scene の作り直しはしない。外力・瞬間移動は `scene.step()` の前に。体積は `HeightfieldTerrain` の台帳を通す（`terrain/protocol.py::ledger_errors` で確かめる） |
| 別のシミュレータ・記録の再生をつなぐ | `SimulationBackend`、機械レベルなら `CommandSimBackend`（どちらも `core/interfaces.py`）。センサーを使うなら `sensor_taps()` で `SensorTaps` を返す | [extending/policies_and_backends.ja.md](extending/policies_and_backends.ja.md)。Core に Genesis を入れない |
| 地形のアルゴリズムを替える（粒子・MPM など） | `terrain/protocol.py::TerrainModel` | [extending/terrain_algorithms.ja.md](extending/terrain_algorithms.ja.md)、[extending/materials.ja.md](extending/materials.ja.md)。全山の MPM を既定にしない |
| 機械を足す | `robots/`（URDF の生成・CAD の正規化）、`machines/`（駆動モデル） | [extending/machines.ja.md](extending/machines.ja.md)。ソースの外の機械のパッケージ: [extending/machine_package_format.ja.md](extending/machine_package_format.ja.md)、[extending/own_machine_models.ja.md](extending/own_machine_models.ja.md) |
| 実機に合わせたアクチュエータ・センサー | `configs/machine_io/*.yaml`、`core/machine_io.py` の `ActuatorModel` / `CommandController` | 値はすべて暫定 |
| 描画を替える | `rendering/quality.py`（プリセット）、`backends/render_setup.py`（Genesis への変換） | 物理・時刻・契約は描画で変えない。非公開の API に頼る部分（§4.2）は版を固定して確かめる |
| Genesis の版を上げる | `pyproject.toml`、`docker/ros2-genesis-constraints.txt` | §4.2 の表を 1 行ずつ確かめ、§4.3 のテストと計測をやり直す |
