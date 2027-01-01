# Genesis built-ins versus COARIA originals

English | [日本語](genesis_vs_original.ja.md)

This document summarizes "in the current implementation, what is a built-in Genesis feature and what was made in COARIA".

- Scope: Genesis is `genesis-world==1.5.0` (`[sim]` in `pyproject.toml`, `docker/ros2-genesis-constraints.txt`).
- Basis: the tables are based on the Genesis calls in `src/` and `scripts/` and on the genesis-world 1.5.0 source.
- How locations in the tables are written: `backends/scene_physics.py::ScenePhysics.step` is the class and method in `src/coaria/backends/scene_physics.py`. Entries starting with `scripts/` or `ros2/` are paths from the repository root.
- Premise: the built-in demo motions (policies, sample nodes) are for checking physics and rendering and for introducing COARIA. Actual task planners and control are built by users with ROS 2 or the Genesis API ([demo_motion.md](demo_motion.md), [extending/README.md](extending/README.md)).

## Contents

<!-- toc:start -->
- [1. Overall diagram](#1-overall-diagram)
- [2. Parts that use Genesis as is](#2-parts-that-use-genesis-as-is)
  - [2.1 Initialization, scene and shapes](#21-initialization-scene-and-shapes)
  - [2.2 Operating and reading rigid bodies](#22-operating-and-reading-rigid-bodies)
  - [2.3 Rendering](#23-rendering)
- [3. COARIA originals](#3-coaria-originals)
- [4. Boundaries and dependencies](#4-boundaries-and-dependencies)
  - [4.1 Version pinning](#41-version-pinning)
  - [4.2 Non-public APIs and reliance on Genesis behavior](#42-non-public-apis-and-reliance-on-genesis-behavior)
  - [4.3 What can happen when upgrading](#43-what-can-happen-when-upgrading)
- [5. Genesis features not used](#5-genesis-features-not-used)
- [6. Which side to replace or extend](#6-which-side-to-replace-or-extend)
<!-- toc:end -->

## 1. Overall diagram

```mermaid
flowchart TB
  classDef user fill:#eeeeee,stroke:#888,color:#222
  classDef coaria fill:#ffe3b3,stroke:#c77700,color:#222
  classDef glue fill:#d9f2d0,stroke:#3a8a2a,color:#222
  classDef genesis fill:#cfe3ff,stroke:#2a5ea8,color:#222

  U["User algorithms<br/>ROS 2 nodes / Python policies / Genesis API directly"]:::user

  subgraph AD["Adapters (COARIA)"]
    R1["ROS 2 SIM bridge (rclpy)<br/>machine_io RAW and sensor topics"]:::coaria
    R2["C++ frontend + POSIX SHM<br/>ros2/coaria_bridge_cpp"]:::coaria
    R3["External topic bridge<br/>(optional extension)"]:::coaria
  end

  subgraph CORE["Core contract (COARIA, no Genesis, ROS or torch)"]
    C1["Action / Observation / Stamp<br/>MachineCommand / MachineFeedback"]:::coaria
    C2["Machine I/O profiles and sensor suites"]:::coaria
  end

  subgraph MID["Simulation components (COARIA, no Genesis)"]
    M1["Actuator models and low-level controllers<br/>Sensor models (GNSS, IMU, joint, wheel speed)"]:::coaria
    M2["Drive model (engine, hydraulics, brakes)"]:::coaria
    M3["T0 terrain: height field = volume ledger<br/>Tool modes, angle-of-repose relaxation, bed payload"]:::coaria
    M4["Machine model generation: CAD normalization<br/>Suspension injection"]:::coaria
    M5["Render settings, camera image post-processing"]:::coaria
    M6["Mock backend (no physics)"]:::coaria
  end

  subgraph GLUE["Genesis glue layer (COARIA code calls Genesis)"]
    G1["genesis_wl / loader_dynamics / site_physical / fleet_physical:<br/>external-force coupling, wheel support boxes<br/>grain pool, tool proxies, sensor_taps"]:::glue
    G2["genesis_site / genesis_fleet:<br/>kinematic: write machine poses<br/>dynamic: rigid machines (site_physical / fleet_physical)"]:::glue
    G3["Display meshes (debug meshes, rewritten in place), async render worker<br/>deferred readback, split render, RayTraceMirror, show/hide"]:::glue
  end

  subgraph GS["Genesis 1.5.0 (built-in features)"]
    S1["Rigid solver: URDF, contact, friction<br/>PD control, external forces, springs"]:::genesis
    S2["Shapes: Plane / Box / Mesh / static Terrain"]:::genesis
    S3["Rasterizer (pyrender), cameras, viewer"]:::genesis
    S4["Ray tracer (LuisaRender)"]:::genesis
  end

  U --> AD
  U -. "directly in Python" .-> CORE
  AD --> CORE
  CORE --> MID
  MID --> GLUE
  M6 -.- CORE
  GLUE --> GS
```

Colors: orange = COARIA originals (do not import Genesis), green = layer where COARIA code calls Genesis, blue = built-in Genesis features, gray = what users build.

Summary:

- What is left to Genesis is **rigid-body physics (the dynamic machines: bodies, wheels, crawler rollers, work equipment; rigid grains; dump trucks)** and **rendering (rasterizer, ray tracer, cameras)**. Every machine family has a kinematic and a dynamic variant (`--motion kinematic|dynamic`; `genesis_wl`, `genesis_site` with `site_physical`, `genesis_fleet` with `fleet_physical`). A kinematic machine is only drawn by Genesis.
- **Soil (T0 terrain), the volume ledger, the drive model, sensor models, the contract and ROS 2** are all COARIA originals and do not import Genesis.
- Of the Genesis particle and continuum solvers, MPM (and PBD for the wheel loader) can be used as experimental opt-ins. SPH and FEM are Genesis features that COARIA does not use. Genesis sensors (IMU, Raycaster/LiDAR and so on) are not used. Nyx is an experimental opt-in (§5).

## 2. Parts that use Genesis as is

These only call public Genesis classes and methods with chosen arguments. The physics computation itself (contact, friction, constraints, integration of PD control) and rendering are done by Genesis.

### 2.1 Initialization, scene and shapes

| API | Where used | Purpose |
|---|---|---|
| `gs.init(backend=gs.cpu / gs.gpu, seed=...)` | `backends/parts/genesis_start.py::start_genesis` (called by `ScenePhysics` and `SceneView`), `backends/wl_render_worker.py::_worker_main` | Genesis initialization. `genesis_wl` and `genesis_site` choose CPU / GPU with `device`; `genesis_fleet` uses the GPU with particles, else the CPU; the render worker uses the CPU |
| `gs.Scene(sim_options=gs.options.SimOptions(dt, substeps), rigid_options=gs.options.RigidOptions(...), viewer_options=gs.options.ViewerOptions(...), show_viewer=...)` | The places above (the worker uses only `vis_options` and `renderer`) | Physics 100 Hz (`dt = 1/physics_hz`), substeps, no self-collision, `max_collision_pairs` and `multiplier_collision_broad_phase` (matched to the number of rocks). `genesis_wl`, `genesis_site` and `machine_scene` use up to two scenes: `ScenePhysics` (with a dynamic machine, the grain pool or particles) has gravity and steps every tick; the drawn scene (`SceneView`) has gravity 0 and never steps. |
| `gs.options.VisOptions`, `gs.options.vis.DirectionalLight` | `backends/render_setup.py::vis_options` | Sunlight, ambient light, background color and shadows of the render settings |
| `gs.morphs.Plane` | Every class that builds a scene, `_worker_main` | Collision plane of the ground (the pile is not a collider; see wheel support in §3). The drawn scene (`SceneView`) uses `collision=False` (or no plane), the colliding plane is in `ScenePhysics` (with `--pit-entry` at the bottom of the pit, with four fixed `Box` around the pit as the floor) |
| `gs.morphs.URDF(file, pos, fixed, collision)` | `SceneView` (every machine, only drawn, as a `Kinematic` entity), `ScenePhysics` (rigid bodies of the dynamic machines, through `wl_scene.py::LoaderMember.add_body` and `site_physical.py::PhysicalSiteTruck.add_entities` / `PhysicalSiteCrawler.add_entities` / `fleet_physical.py::PhysicalLoader.add_entities`), `_worker_main` | Loads the URDF written by COARIA (robots in §3) |
| `gs.morphs.Box(fixed=True, visualization=False)` | `wl_scene.py::LoaderMember.add_body` (wheel supports), `ScenePhysics` (dump truck; the boxes come from `wl_scene.py::truck_boxes`), `PhysicalLoader.add_entities`, `PhysicalSiteTruck.add_entities`, `PhysicalSiteCrawler.add_entities` | One support box per wheel, support plates of the tracks, collision boxes for the body, cab and bed walls of the parked dump truck |
| `gs.morphs.Mesh(convexify=True)`, `gs.materials.Rigid(rho, friction)`, `gs.surfaces.Rough(color)` | `backends/parts/grain_pool.py::GrainPool.__init__` | Rigid grains (default for all materials. The shape is an OBJ made with COARIA's `scene_assets.grain_mesh` (`rock_mesh` / `clod_mesh`); ρ and friction come from the material's `GrainSpec`) |
| `gs.morphs.Terrain(height_field, horizontal_scale, vertical_scale, visualization=False)` | `backends/genesis_fleet.py::add_quarry_collision` (called by `fleet_scene.py::FleetPhysics`) | **Static** collision height field for the quarry walls and floor (so that dump trucks do not pass through the walls). Not changed dynamically |
| `gs.materials.Kinematic()` | `SceneView` (all machines) | Entities posed by COARIA and only drawn (kinematic machines, display URDFs of the dynamic machines, display of the CAD truck) |
| `gs.materials.Rigid(friction=1.0)` | `PhysicalSiteTruck.add_entities` | Dump trucks (rigid bodies) |
| `gs.materials.Rigid(coup_friction=...)`, `gs.materials.Rigid(gravity_compensation=1.0)` | `ScenePhysics`, `wl_scene.py::LoaderMember.add_body`, `PhysicalLoader.add_entities`, `backends/genesis_tool_proxy.py::ToolProxy` | Coupling of the ground plane, the machine and the tool proxies with the particle solver (`--granular mpm`); tool proxies that must not fall between re-poses |
| `gs.morphs.MJCF`, `gs.morphs.MeshSet` | `ToolProxy` | Free-joint tool proxies (plates of the tool) |
| `scene.build()`, `scene.step()`, `scene.reset()` | Every class that builds a scene, `ScenePhysics.step`, `GenesisWheelLoaderBackend._warmup` | build only once. No scene rebuild every frame |

### 2.2 Operating and reading rigid bodies

| API | Where used | Purpose |
|---|---|---|
| `entity.get_joint(name).dofs_idx_local`, `.link.idx`, `entity.get_link(name).idx / .idx_local`, `entity.joints`, `entity.links`, `entity.base_link`, `entity.dof_start` | `backends/parts/loader_dynamics.py::bind_loader`, `DynamicLoader.measure_taps`, `GrainPool.post_build`, `backends/parts/truck_body.py::DumpTruck.attach` | Look up DOF and link indices from joint and link names |
| `entity.get_dofs_limit`, `entity.get_mass` | `bind_loader`, `DynamicLoader.post_build` | Range of motion of the work equipment, mass passed to the drive model |
| `entity.set_dofs_kp / set_dofs_kv / set_dofs_force_range` | `parts/loader_dynamics.py::DynamicLoader.configure`, `configure_action_actuators`, `DynamicLoader._apply_wheels`, `DumpTruck.attach` | PD gains and force limits (in place of hydraulic relief pressure; brake holding torque) |
| `entity.set_dofs_stiffness` | `bind_loader`, `DumpTruck.attach` | Suspension springs (damping is the URDF `<dynamics damping>`) |
| `entity.control_dofs_position / control_dofs_velocity / control_dofs_force / control_dofs_position_velocity` | `parts/loader_dynamics.py::apply_action_targets`, `DynamicLoader.apply_machine`, `_apply_wheels`, `DumpTruck.spin` | Target angles of the work equipment, wheel velocity and torque |
| `entity.get_dofs_position / get_dofs_velocity / get_dofs_control_force` | `parts/loader_dynamics.py::apply_action_targets`, `DynamicLoader.apply_action`, `apply_machine`, `taps` | Joint angles and angular velocities, control force used to estimate pump pressure |
| `entity.get_links_pos / get_links_quat / get_links_vel / get_links_ang` | `parts/loader_dynamics.py::DynamicLoader.taps`, `measure_taps` | Link states passed to the sensor models (the sensor model row in §3) |
| `entity.get_links_acc / get_links_acc_ang` | `scripts/measure_imu_accel.py`, `tests/test_imu_genesis.py` | For comparison and measurement only (not an input of the sensor models). Compares the IMU's difference-based acceleration with Genesis's own link acceleration |
| `entity.get_pos / get_quat`, `link.get_pos / get_quat` | `parts/loader_dynamics.py::DynamicLoader.base_pose`, `tool_pose` | Poses of the body and bucket |
| `entity.get_qpos`, `entity.set_qpos` | `GenesisWheelLoaderBackend._machine_state`, `wl_scene.py::LoaderView._pose_machines`, `_worker_main` | Pictures of the wheel loader in every render mode: copies the state of the simulated machine to the drawn scene |
| `entity.set_dofs_position`, `entity.set_pos / set_quat` | `SceneView.pose_scene`, `DumpTruck._place_at_start` | Write poses of kinematic machines |
| `entity.set_links_mass / set_links_COM / set_links_inertia` | `site_physical.py::PhysicalSiteTruck.update_payload` | Put the mass of the bed payload on the truck's `payload` link |
| `entity.control_dofs_position_velocity`, `control_dofs_velocity`, `control_dofs_force`, `set_dofs_kp / kv / force_range`, `get_dofs_control_force`, `get_links_net_contact_force` | `site_physical.py` (`PhysicalSiteTruck`, `PhysicalSiteCrawler`), `fleet_physical.py::PhysicalLoader` | Dynamic site and fleet machines: work joints by PD with torque limits, wheels and crawler rollers by velocity, contact forces for the report |
| `entity.set_qpos(..., zero_velocity=False)`, `entity.set_dofs_velocity` | `ToolProxy.drive`; `set_qpos` also `PhysicalLoader.reset` | Re-pose a tool proxy and give it the twist to the next pose (the particle coupling reads the link velocity) |
| `scene.sim.rigid_solver.set_base_links_pos / set_base_links_quat` | `parts/loader_dynamics.py::LoaderBody.support`, `GenesisWheelLoaderBackend._warmup`, `carry_grains`, `SceneView.pose_scene`, `_worker_main` | Teleport wheel support boxes, grains and kinematic machines every tick (in batch with global indices) |
| `scene.sim.rigid_solver.set_qpos(qpos, qs_idx)`, `set_dofs_velocity`, `check_errno` | `GrainPool._set` | Place and park grains, in batch with global indices. `set_qpos` clears the errors of the last step, so they are checked before it |
| `scene.sim.rigid_solver.set_dofs_velocity`, `get_links_pos / get_links_quat / get_links_vel` | `GrainPool._set`, `GrainPool.update`, `GrainPool.apply_cohesion`, `LoaderBody.support`, `GenesisWheelLoaderBackend._snapshot` | Initial velocity of grains, positions of grains and wheels (batch reads) |
| `scene.sim.rigid_solver.changelog.track` | `parts/scene_reads.py` | Tells whether the state was written. The link and dof reads of the machines, wheels and grains take their part of one copy of the whole scene per quantity, which is dropped when the state changes |
| `scene.sim.rigid_solver.apply_links_external_wrench(force, torque, links_idx)` | `parts/link_wrenches.py` (collects the tool reactions of all machines and hands them over together when every tool has met the terrain; the forces of the grains are a call of their own). Used by `DynamicLoader.apply_tool_wrench` (bucket), `GrainPool.apply_cohesion` (grains), `backends/site_physical.py::PhysicalSiteCrawler.reaction`, `backends/fleet_physical.py::PhysicalLoader._reaction` | T0 cutting resistance and payload weight on the tool link as one external force (dynamic site / fleet machines: resisting only), cohesion and viscous damping between soil grains (computed by COARIA; Genesis 1.5.0 rigid bodies have no cohesion parameter) |

### 2.3 Rendering

| API | Where used | Purpose |
|---|---|---|
| `scene.add_camera(res, pos, lookat, fov, far, debug / spp / denoise)` | `backends/wl_visuals.py::WLVisuals.add_cameras`, `SceneView.build` | Off-screen cameras. The arguments are set from the render settings by `backends/render_setup.py::camera_kwargs` |
| `camera.set_pose(pos, lookat, up)`, `camera.render(rgb, depth, force_render)` | `WLVisuals.render`, `backends/camera_ticks.py::CameraTicks`, `backends/render_setup.py::CameraPipeline.render` | Move the camera and get RGB (and depth if needed). COARIA's sensor model is applied afterward |
| `scene.draw_debug_mesh(mesh, T)`, `scene.clear_debug_object` | `WLVisuals._replace`, `SceneView._replace` | Draw the terrain, payload, background and conveyor as Genesis debug meshes (redrawn only when the terrain revision changes; a drawn mesh is rewritten in place when it fits, `backends/marker_inplace.py::rewrite`, else replaced) |
| `gs.renderers.RayTracer(lights, env_surface, ...)`, `gs.renderers.SphereLight`, `gs.surfaces.Emission` | `backends/render_setup.py::scene_renderer` | Ray tracer of `--renderer raytracer` (LuisaRender) |
| `gs.surfaces.Plastic`, `gs.textures.ImageTexture` | `backends/raytrace_mirror.py::RayTraceMirror._create` | Surfaces of display meshes and palette textures for the ray tracer |
| `gs.renderers.Rasterizer` | `scripts/preview_cad_models.py` | Preview of CAD models (script only) |
| Viewer (`show_viewer=True`), `scene.visualizer.update()` | Every class that builds a scene, `backends/camera_ticks.py::CameraTicks` | Interactive window (optional; none by default) |

## 3. COARIA originals

| Area | Files | What it does | Relation to Genesis |
|---|---|---|---|
| Core contract | `core/contracts.py`, `core/interfaces.py`, `core/machine.py`, `core/machine_io.py`, `core/sensors.py`, `core/runtime.py` | `Action` / `Observation` / `Stamp` (time domain, epoch, sequence, expiry), `MachineCommand` / `MachineFeedback`, data types for profiles and sensor suites, Protocols such as `RobotBackend` / `SimulationBackend` / `Policy` | None (does not import Genesis, ROS or torch; checked by `tests/test_machine_contract.py::test_core_and_drive_model_import_no_heavy_frameworks`) |
| T0 terrain and volume ledger | `terrain/heightfield.py` (`HeightfieldTerrain.interact`, `relax`, `relax_local`, `deposit`), `terrain/protocol.py` | Makes the height field the single ledger of soil. Cuts with the bucket envelope and conserves volume through payload, pushing, spill, `dynamic_volume` and `outside_volume`. Angle-of-repose relaxation (local every tick, global at terrain_hz) | None (NumPy only). Results reach Genesis through external forces (§2.2) and debug meshes (§2.3) |
| Tool modes | `terrain/heightfield.py::BucketGeometry` (`mode`: `attitude` / `drive` / `push`) | Differences in soil handling between wheel loader, excavator and dozer | None |
| Bed payload | `terrain/vessel.py::VesselLoad` | A small height field inside the dump truck bed | None. The truck mass is written to Genesis by `PhysicalSiteTruck.update_payload` |
| Coupling through external forces | `backends/genesis_wl.py::GenesisWheelLoaderBackend._terrain_tick`, `backends/parts/tool_wrench.py` | Combines cutting resistance and payload weight into one wrench. The limit of 250 kN holds for the resistance only with `wedge` (default), for the total with `simple` | `apply_links_external_wrench` |
| Wheel support boxes | `backends/parts/loader_dynamics.py::LoaderBody.support` | For each wheel, fits the height-field support surface by least squares and teleports the top of a fixed box there. The pile is not a Genesis collider | `set_base_links_pos / quat`. Contact and friction are solved by Genesis |
| Rigid grain pool (T1) | `backends/parts/grain_pool.py::GrainPool` (used by `genesis_wl`, `genesis_site` and `genesis_fleet`), `terrain/grain_cohesion.py` | Emits a capped set of rigid grains (default for all materials) from the cut and spilled volume, and returns them to the ledger on landing, at rest, in the bucket and in the bed. soil has cohesion and viscosity between grains | Grains are Genesis rigid bodies. In and out with `set_qpos` and `set_dofs_velocity`; `EntityWeight` switches their weight (the scene is not rebuilt) |
| Drive model | `machines/wheel_loader.py::WheelLoaderDrive` | Pedals and levers → engine, hydraulic pump, spools, brakes, rolling resistance → wheel torques and joint velocity requests (values are provisional) | None. `DynamicLoader.apply_machine` / `_apply_wheels` pass the results to Genesis through PD control and torques |
| Excavator, bulldozer and dump truck (kinematic / dynamic) | `backends/genesis_site.py::SiteSimulator`, `backends/site_unit.py`, `backends/site_physical.py` (`PhysicalSiteTruck`, `PhysicalSiteCrawler`), `backends/genesis_tool_proxy.py::ToolProxy`, `backends/site_joint.py::SiteJointBackend`, `robots/site_machines.py` | Kinematic: travel and joints integrated under limits. Dynamic: the truck on its wheels, the backhoe and dozer as roller crawlers with torque-limited work joints. Interaction with terrain is T0; the grain pool and an experimental MPM particle mode (`granular="mpm"`) are options | Kinematic without grain pool or particles: Genesis only renders (does not `step`; without cameras Genesis is not built). Dynamic, grain pool, particles: Genesis rigid bodies (and MPM) stepped every tick |
| Multi-machine coordination | `backends/genesis_fleet.py::FleetSimulator`, `backends/fleet_scene.py::FleetScene`, `policies/fleet_demo.py::FleetDirector`, `policies/truck_route.py::RouteDriver`, `backends/parts/loader_kinematics.py::KinematicLoader`, `backends/parts/truck_body.py::DumpTruck`, `backends/parts/tool.py::_ToolSlot`, `backends/fleet_physical.py::PhysicalLoader` | Several tools share one terrain and run the loading sequence | The dump trucks are Genesis rigid bodies (driven by wheel velocity). Kinematic: the machines are `Kinematic`. `motion="dynamic"`: the physical wheel loader (`PhysicalLoader`) and the excavator as a `CrawlerUnit` (`backends/site_unit.py`; body `PhysicalSiteCrawler`) |
| Policies and control (demos and samples) | `policies/*.py`, `control/target_tracking.py::TargetTracker`, `control/path_following.py::PurePursuit`, `control/front_sequence.py` | Digging and loading scripts, tracking from setpoints to machine-level commands, path following | None (inputs only quantities also available on a real machine) |
| Mock backend | `backends/mock.py`, `backends/mock_machine.py::MockMachineBackend` | Deterministic state transitions without a physics engine. For the contract and tests | None |
| Machine I/O | `machine_io/files.py` (YAML validation), `machine_io/actuators.py` (`CalibratedActuator`, `ServoRateActuator`), `machine_io/controllers.py` (low-level controllers INTENT → RAW), `machine_io/backend.py::MachineIoBackend`, `machine_io/can_codec.py` | RAW (PWM, voltage, CAN examples, joint angular velocity, levers) ↔ normalized input, dead time, delay, rate limits, fallback on expiry | None. Advances the inner backend (Mock or Genesis) one tick at a time |
| Sensor models | `machine_io/sensors/models.py` (`GnssModel`, `ImuModel`, `JointEncoderModel`, `WheelSpeedModel`), `machine_io/sensors/sampler.py::SensorSampler` | Acquisition time, rate, delay, noise (seeded per epoch), dropouts | Genesis sensors are not used. The Genesis state read by `GenesisWheelLoaderBackend.sensor_taps` is as follows: link position, orientation, velocity and angular velocity (`get_links_pos / quat / vel / ang`; the logical links rear_body / front_body / boom / bucket are traced from the joints), joint angles and angular velocities (`get_dofs_position / velocity`), wheel circumferential speed (mean angular velocity of the wheel DOFs × radius, computed in `DynamicLoader._measure_wheels`). The IMU acceleration is not Genesis's acceleration but the difference of the mount-point velocity (`ImuModel.sample`) |
| ROS 2 SIM bridge | `adapters/ros2/bridge.py::SimBridge`, `adapters/ros2/backend.py::make_backend`, `adapters/ros2/machine_io/` | Commands, feedback, `/clock`, the lockstep step service, machine I/O topics | `make_backend("genesis")` builds a `GenesisWheelLoaderBackend` (`control_mode` `machine` or `joint`) or, for a machine of `genesis_site`, a `SiteJointBackend` (joint only), with optional cameras, depth images and LiDAR. ROS callbacks never touch Genesis directly |
| Joint-level commands | `joint_io/converter.py` (bridge `--joint-converter`), `backends/site_joint.py::SiteJointBackend` | Converts the developer's command signal into one angular velocity per driven joint; puts a machine of `genesis_site` behind the joint command contract (schema, epoch, expiry, fallback) | None in `joint_io`. `SiteJointBackend` drives `SiteSimulator` |
| C++ frontend | `ros2/coaria_bridge_cpp/src/frontend.cpp`, `adapters/ros2/shm_host.py::ShmHost`, `adapters/ros2/shm.py` | Moves ROS processing to C++ and connects to the physics process through POSIX shared memory (experimental) | None (the physics process contains the same backend as above) |
| External topic bridge (optional extension) | `adapters/ros2/ext_topics/bridge.py::ExtTopicsBridge`, `adapters/ros2/ext_topics/machines.py` (`ExcavatorAdapter`, `WheelLoaderAdapter`) | An optional extension that converts external ROS 2 topics to the COARIA simulator ([ext_topics_bridge.md](ext_topics_bridge.md)) | The excavator uses `SiteSimulator` (no Genesis without cameras); the wheel loader goes through `make_backend` |
| Machine model generation | `robots/wheel_loader.py::WheelLoaderSpec`, `robots/dump_truck.py::truck_urdf` | Simulator copy of the CAD loader with hollow bucket plates and without the sensor-mount collision; simplified physics body of the dump truck (boxes and cylinders) | `gs.morphs.URDF` loads the output URDF |
| CAD normalization and painting | `robots/cad_models.py` (`urdf_text`, `write_urdf`, `Paint`, `LinkageSolver`) | Aligns the coordinate frames of the CAD exports in `assets/models` to COARIA's convention (x forward, z up, positive directions), decimates meshes and colors each part | Genesis loads the output URDF |
| Suspension injection | `robots/wheel_suspension.py::add_wheel_suspension`, `spring` | Writes a URDF that adds a prismatic spring-damper joint between each wheel and its parent link | The spring constant is set with `set_dofs_stiffness` after build |
| Render settings | `rendering/quality.py::render_quality`, `backends/render_setup.py::vis_options` and `scene_renderer` | `--renderer` (`rasterizer` / `raytracer` / `nyx`, experimental) × `--quality` (`fast` / `balanced` / `camera`) | Converted into Genesis light and renderer arguments |
| Camera image post-processing | `rendering/camera_model.py::CameraModel`, `backends/render_setup.py::CameraPipeline` | Applies exposure, white balance, lens distortion, noise and JPEG to the rendered RGB | Post-processes the output of Genesis's `camera.render` |
| Terrain colors | `rendering/shading.py`, `backends/scene_assets.py::TerrainTiles`, `grid_mesh` | Vertex colors of the height field, redrawing only changed tiles | Passed to Genesis as debug meshes |
| Background assets | `backends/scene_assets.py` (`field_scenery`, `quarry_pit`, `river_pit`, `rock_mesh`, `RockInstancer`) | Quarry, former riverbed, plant, trees and rocks (made with trimesh) | Debug meshes. Only `rock_mesh` is also the collision shape of rocks |
| Asynchronous render worker | `backends/wl_render_worker.py::AsyncRenderer`, `_worker_main` | Holds a render-only scene in a separate process and draws from state snapshots. The height field and images are in shared memory | The worker has its own Genesis scene and does not `step` |
| Deferred readback, split render | `backends/deferred_readback.py`, `backends/split_render.py` | `--render deferred`: read the camera image at the next camera tick; site `split`: update / draw / read back on three steps | Relies on Genesis 1.5.0 internals (§4.2) |
| Rasterizer speed-ups | `backends/marker_inplace.py`, `backends/prim_cull.py`, `backends/context_sync.py`, `backends/gl_context.py`, `backends/gl_release.py`, `backends/render_setup.py` | Rewrite debug meshes in place, hide primitives without a table rebuild, skip unchanged GL context bookkeeping, hold the GL context over several renders, release the GL contexts of dropped scenes | Relies on Genesis 1.5.0 internals (§4.2) |
| LiDAR | `rendering/lidar_mesh.py`, `rendering/lidar_objects.py`, `backends/lidar_producer.py` | Ray casting: terrain onto the height field, objects onto the visual meshes (numba BVH, NumPy fallback), grains as spheres | No Genesis sensor; poses and meshes are read from the backend |
| Machine packages | `machines/package.py` (`$COARIA_MACHINE_PATH`) | Loads a machine from a directory outside the source tree (URDF + `coaria_machine.toml`) | The URDF is loaded by `gs.morphs.URDF` |
| RayTraceMirror | `backends/raytrace_mirror.py::RayTraceMirror` | The ray tracer does not draw debug meshes and vertex colors, so display meshes are mirrored into LuisaRender as deformable meshes with palette textures | Uses methods of Genesis internal classes (§4) |
| Show/hide | `backends/parts/grain_pool.py::EntityVisibility` | Hides parked grains from camera images (physics unchanged; `prim_cull`, `mesh.is_visible` only as a fallback) | Uses Genesis internals (§4) |
| Ground-truth separation | `backends/genesis_wl.py::GroundTruth`, `tests/test_gt_isolation.py` | Keeps ground truth for evaluation out of the inputs of policies and algorithms | None |

## 4. Boundaries and dependencies

### 4.1 Version pinning

- `genesis-world==1.5.0` in `[sim]` of `pyproject.toml`; Docker uses `genesis-world==1.5.0` through `docker/ros2-genesis-constraints.txt`.
- LuisaRender is a local build of the same commit as the Genesis submodule ([architecture.md §8.1](architecture.md#81-versions)). It is not included in the Python dependencies.

### 4.2 Non-public APIs and reliance on Genesis behavior

| What it relies on | Where in COARIA | Content | Behavior when it does not hold |
|---|---|---|---|
| Replaces `genesis.ext.pyrender.renderer.Renderer._marker_xray_pass` (a private method) | `backends/parts/util.py::_disable_marker_xray` | Stops rendering where debug meshes show through in front of the machine (display only) | On `ImportError` / `AttributeError`, does nothing (falls back to Genesis's default look) |
| `scene.visualizer.context._shapes_nodes`, `StaticMeshBatch`, `invalidated_by`, `context._scene._meshes_updated`, `bump_revision()`; hiding through `prim_cull`, `mesh.is_visible` of pyrender nodes only as the fallback | `backends/parts/grain_pool.py::EntityVisibility` | Hides parked grains from images | On an exception it becomes `disabled` and draws everything |
| `rigid_solver.dyn_info.entities.gravity_compensation`, written while the scene runs | `backends/parts/grain_pool.py::EntityWeight` | Parked grains have no weight; a grain gets its weight when it is used | Building the scene fails if the array is missing. If Genesis no longer reads it at every step, parked grains fall to the ground: slower, and `tests/test_scene_grains.py` fails |
| `JITRenderer.set_primitive` wrapped to compute each primitive's vertex bounds once (`_cache_primitive_bounds`); `genesis.utils.particle.particles_to_mesh` wrapped to replace an empty particle surface with a parked triangle (`_park_empty_particle_surfaces`) | `backends/render_setup.py` | Fewer reductions over unchanged CAD meshes per table rebuild; avoids a hang of LuisaRender on empty particle surfaces | The wrappers stop matching if the wrapped functions change |
| `JITRenderer.set_primitive / update`, its arrays `n_indices`, `render_flags`, `bounds_geom`, `translation_bounds(_grid)`, `pose`, `scene_bounds`, `_primitive_index`, `primitive_list`, `_scene`, and the bounds block of `JITRenderer.update` | `backends/prim_cull.py` | Hides primitives by a draw count of zero, without rebuilding the primitive table | Not installed on `ImportError`; other changes break it |
| `pyrender.Scene.add_node / _remove_node / clear`, `JITRenderer.update_context` and its `_context_revision` | `backends/context_sync.py` | Skips the GL context bookkeeping while no node was added or removed | Not installed on `ImportError`; other changes break it |
| `Camera._rasterizer` with `_offscreen` and `_renderer`, `OffscreenRenderer.make_current / make_uncurrent` | `backends/gl_context.py` | Keeps the offscreen GL context current over several camera renders | Breaks if the attributes change |
| `genesis.ext.pyrender.offscreen.OffscreenRenderer` (`__init__` creates the context) | `backends/gl_release.py` | Releases the GL contexts of dropped scenes before a new scene | Breaks if the class changes |
| `Visualizer.context` with `_shapes_nodes[marker].nodes` and `jit` (`_primitive_index`, `update_buffer`, `bounds_geom`, `centroid_geom`), the pyrender `Primitive` attributes and buffers of `Primitive._add_to_context` | `backends/marker_inplace.py` | Rewrites a drawn debug mesh in place | When the drawn primitive does not fit, it returns False and the mesh is replaced; structural changes break it |
| `Renderer._read_main_framebuffer`, `Renderer.render` (`_latest_znear / _latest_zfar`), `Camera._rasterizer` (`_offscreen`, `_camera_targets`, `_renderer`); for `prefetch_depth` the body of `_read_main_framebuffer` (`_main_fb_ms`, `_main_fb`, `_main_fb_dims`, `jit.read_depth_buf / read_color_buf`, `_resize_image`) | `backends/deferred_readback.py` | Reads the camera image later (`--render deferred`, site `split`) | Breaks if the methods or attributes change |
| `genesis.vis.rasterizer_context.RasterizerContext.update` and `Visualizer.context` | `backends/split_render.py` | Syncs the renderer nodes at the camera tick and draws without re-syncing one step later (site `split`) | Breaks if the update path changes |
| Wraps `genesis.vis.raytracer.LuisaRenderPy.init(backend=...)` to change `cpu` to `cuda` | `backends/render_setup.py::_luisa_on_cuda` | Keeps physics on CPU and runs the ray tracer on CUDA. Genesis 1.5.0 starts the ray tracer with the physics backend (confirmed in the source: `LuisaRenderPy.init(... backend=backend)` in `genesis/vis/raytracer.py`) | The way it starts may change with the version (not verified) |
| Adds `genesis/ext/LuisaRender/build/bin` to `sys.path` | `backends/render_setup.py::raytracer_available` | Finds `LuisaRenderPy` the same way Genesis 1.5.0 does | If not found, `--renderer raytracer` is an error |
| `add_surface`, `add_deformable`, `update_deformable` of `scene.visualizer.raytracer` | `backends/raytrace_mirror.py::RayTraceMirror` | Public methods of Genesis internal classes. Not documented as an extension API | Breaks if the signatures change |
| `camera.render(force_render=True)` | `WLVisuals.render`, `backends/camera_ticks.py::CameraTicks` | In a scene that does not `step`, Genesis does not re-read poses (because the simulation step counter does not advance). Forced on the first camera of each frame | If the behavior changes, images show stale poses |
| `camera.set_pose(..., up=(0, 0, 1))` | `WLVisuals.render` | Without `up`, Genesis used the previous camera's y axis, and the roll changed with the pose history | — |
| `gs._initialized` (a private module flag) | Every class that builds a scene | Do not call `gs.init` twice in the same process | If the name changes, the second `gs.init` fails |
| `scene.sim.rigid_solver.collider.collider_state.n_contacts` | `backends/genesis_wl.py::_n_contacts` (only with `log_contacts`) | Records the number of contacts | Only the measurement feature breaks |
| Batch reads and writes with global indices of `scene.sim.rigid_solver` (`link.idx`, `dof_start`) | `GrainPool`, `LoaderBody.support`, `_worker_main` | Fewer calls than calling per entity | If the indexing changes, other links are moved |
| Genesis merges links connected by fixed joints into one | `DynamicLoader.measure_taps` | The generated model's `rear_body_link` is merged into `base_link`, so it is traced from the parent link (`parent_idx`) of the articulation joint | Not looked up by name, so it is expected to work even if the merging changes (not verified) |
| Genesis turns URDF mimic joints into equality constraints | `DynamicLoader.configure` (docstring) | Mimic joints are not actuated | — |
| Reserves the particle cap with `gs.morphs.Nowhere(n_particles=...)` (docstring: "for emitters; internal use") and activates with `set_particles_pos` → `set_particles_vel` → `set_particles_active` | `backends/genesis_granular.py::GenesisParticlePatch` (experimental) | Brings local particle patches in and out without rebuilding the scene during a run. The three functions are in `ParticleSolver`, shared by MPM / PBD (confirmed in the source) | It is an internal morph, so it may become unusable when the version changes |
| `get_mass()` also counts parked particles | `GenesisParticlePatch` (ledger) | The ledger is counted as the number of particles COARIA activated × psize³, and `get_mass()` is not used | — |
| PBD.Liquid uses `rho` as the mass of one particle (`mass=self.material.rho` in `pbd_entity.py`) | `GenesisParticlePatch` (`--granular pbd`) | Passes ρ × psize³ to match the bulk density | If a version fixes the meaning of ρ, particles become psize³ times lighter. Re-check when upgrading |
| `surface.vis_mode="particle"` (1.5.0 prints a deprecation warning) | `GenesisParticlePatch` (`--granular-vis particle`) | Draws particles as spheres | If the deprecated feature is removed, drawing must move to `EntityVisOptions` |
| Kernels are compiled on the spot at the first rock contact (one control period stalls for a long time) | `GenesisWheelLoaderBackend._warmup` | At build time, rocks and boxes are brought into contact, 40 steps are run, and then `reset` | May become unnecessary in some versions |

### 4.3 What can happen when upgrading

- Of the non-public items in the table above, some silently stop working when names or structures change (`_disable_marker_xray`, `EntityVisibility`, the wrappers of `render_setup`, `prim_cull` and `context_sync` on `ImportError`), and some stop with an exception (`RayTraceMirror`, `_luisa_on_cuda`, batch operations with global indices, `gl_context`, `gl_release`, `marker_inplace`, `deferred_readback`, `split_render`).
- If the physics results (contact, friction, PD control) change, the drive model values (provisional), the force range of the work equipment, the wheel brake holding (`WHEEL_HOLD_KV`), and how the measured values in `docs/bench/` are compared will change.
- How to check: in an environment with Genesis, run the tests that are not skipped (`tests/test_genesis_wl.py`, `tests/test_genesis_machine.py`, `tests/test_async_render.py`, `tests/test_raytracer.py`, `tests/test_fleet.py`, `tests/test_site_machines.py`, `tests/test_site_split_render.py`, Docker's `test_ros2_genesis`, and so on), and compare the values of `scripts/bench_*.py` with the previous version. Only 1.5.0 has been checked.

## 5. Genesis features not used

| Feature | In Genesis 1.5.0? | Reason not used | Record |
|---|---|---|---|
| Particles and continua (MPM / SPH / PBD / FEM entities) | Yes (`mpm_entity.py`, `sph_entity.py`, `pbd_entity.py`, `fem_entity.py` in `genesis/engine/entities/`) | Not used by default: the T0 height field is the ledger, and whole-pile MPM is not the default. MPM (and PBD for the wheel loader) can be used as experimental opt-ins (`--granular mpm / pbd`; only in a local region; [granular_entities.md](granular_entities.md)). SPH and FEM are Genesis features that COARIA does not use | [algorithms.md §1](algorithms.md#1-t0-height-field-terrain), [granular_entities.md §4](granular_entities.md#4-measurements), `src/coaria/terrain/README.md` |
| Collision height field whose shape changes during a run | `gs.morphs.Terrain` exists, but an API to change it during a run was not checked | The pile is not made a collider; wheel support boxes are used instead. `gs.morphs.Terrain` is used only for static walls (`add_quarry_collision`) | [terrain_materials.md §3](terrain_materials.md#3-coupling-with-genesis-what-is-a-collider), [algorithms.md §3](algorithms.md#3-wheel-support) |
| Genesis sensors (`scene.add_sensor` and `IMU`, `Raycaster` (alias `Lidar`), `DepthCamera`, `ContactForce`, `JointTorque`, and so on) | Yes (`genesis/options/sensors/`, `Scene.add_sensor` confirmed in the source) | Not evaluated (not verified). COARIA sensors follow a backend-independent contract (acquisition time, rate, delay, per-epoch seeds, mounting on logical links) and are built by COARIA models from the backend's `sensor_taps` so that they have the same form in Mock, Genesis and on a real machine. In the source, `Raycaster` hits only rigid collision shapes and `use_visual_raycasting` meshes, fires every step and does not use `min_range`; it does not hit the T0 terrain (debug meshes). COARIA's LiDAR: the terrain by ray casting onto the height field, objects by ray casting onto the visual meshes (`lidar_mesh`) | [machine_io.md](machine_io.md), [architecture.md §12](architecture.md#12-not-verified-and-limitations) |
| Nyx (`gs-nyx-plugin`, Vulkan path tracer) | A plugin, not Genesis itself | Experimental opt-in (`--renderer nyx`, native Linux, separate venv or Docker; [architecture.md §8.5](architecture.md#85-nyx-experimental)). Cannot be used on WSL2 (no Vulkan GPU device / no ray tracing extensions) | [rendering_basics.md §6.4](rendering_basics.md#64-nyx-and-madrona) |
| Parallel environments (`n_envs` batches) | Yes | Not used (one environment per scene (`n_envs=1`); parallelism uses separate processes; `scripts/bench_render_parallel.sh`) | [realtime_performance.md](realtime_performance.md) |
| Genesis recorders, video recording | Yes (`genesis/recorders/`) | Not used. Images are published as `SensorFrame` in COARIA's `Observation`, and videos are made by scripts (`scripts/make_gif.py` and so on) | — |

## 6. Which side to replace or extend

| Goal | Entry point | Rules |
|---|---|---|
| Use your own control or planner (without touching Genesis) | ROS 2: [ros2.md](ros2.md), [machine_io.md](machine_io.md), [ext_topics_bridge.md](ext_topics_bridge.md) (optional extension). Python: `Policy` in `core/interfaces.py`, `IntentPolicy` in `machine_io/episode.py` | Inputs are only observations and sensors (no ground truth). Commands carry time, expiry and sequence |
| Build directly with the Genesis API | `scene` and `robot` of `GenesisWheelLoaderBackend` (attributes after the first `connect()`). `scene` is that of the simulated bodies, without them the drawn one, else `None`. The cameras and display meshes are in `vis.scene`. Add an object that collides in `ScenePhysics` and one that is seen in `SceneView.build`, before `scene.build()` | No scene rebuild every frame. External forces and teleports go before `scene.step()`. Volume goes through the `HeightfieldTerrain` ledger (check with `terrain/protocol.py::ledger_errors`) |
| Connect another simulator or log replay | `SimulationBackend`; at machine level, `CommandSimBackend` (both in `core/interfaces.py`). To use sensors, return `SensorTaps` from `sensor_taps()` | [extending/policies_and_backends.md](extending/policies_and_backends.md). Do not put Genesis into the core |
| Replace the terrain algorithm (particles, MPM, and so on) | `terrain/protocol.py::TerrainModel` | [extending/terrain_algorithms.md](extending/terrain_algorithms.md), [extending/materials.md](extending/materials.md). Whole-pile MPM is not the default |
| Add a machine | `robots/` (URDF generation, CAD normalization), `machines/` (drive model) | [extending/machines.md](extending/machines.md), machine packages outside the tree: [extending/machine_package_format.md](extending/machine_package_format.md), [extending/own_machine_models.md](extending/own_machine_models.md) |
| Actuators and sensors matched to a real machine | `configs/machine_io/*.yaml`, `ActuatorModel` / `CommandController` in `core/machine_io.py` | All values are provisional |
| Change rendering | `rendering/quality.py` (presets), `backends/render_setup.py` (conversion to Genesis) | Rendering does not change physics, time or the contract. Parts that rely on non-public APIs (§4.2) are checked with a pinned version |
| Upgrade the Genesis version | `pyproject.toml`, `docker/ros2-genesis-constraints.txt` | Check the §4.2 table row by row, and redo the tests and measurements in §4.3 |
