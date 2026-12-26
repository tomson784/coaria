# Changelog

English | [日本語](CHANGELOG.ja.md)

All notable changes to this project are documented in this file. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/). Version numbers follow
[Semantic Versioning](https://semver.org/); before 1.0 the API and the contracts may change in any
release.

The detailed development history (commands, measurements, open items) is kept as the maintainer's
local work log, outside the repository.

## [Unreleased]

- Experimental renderer `--renderer nyx` for the wheel loader, the single site machines (`run_site.py`) and the fleet (`run_fleet.py`) (Nyx path tracing, native Linux, separate venv or the Docker image `docker/Dockerfile.nyx`).

## [0.1.0] - unreleased

This first public version has not been tagged yet. The 0.1.0 entry gets its date when it is
tagged.

First public version (not yet released). Summary of what the repository contains:

- Framework-independent core: observation and machine-level command contracts with time domain,
  epoch, sequence and expiry; Mock backend; CLI (`coaria`). Contracts are provisional until they
  are agreed with the real-machine integrator.
- Genesis backends (wheel loader; cad_backhoe, cad_backhoe20, cad_dozer and cad_truck; fleet) with the T0 terrain (height field, volume
  ledger, simple reaction force), the rigid grain pool and optional local granular solvers.
- T0 buckets: material that the outer shell of a bucket (floor, back and side plates) pushes is
  shoved aside, not loaded; only what the opening sweeps is loaded.
- T0 blades: a blade moving mostly downward or along its length shoves material aside; this is
  judged on a low-passed edge velocity (time constant 0.2 s, provisional).
- Cameras (render quality presets, asynchronous and deferred read back), depth cameras, LiDAR,
  IMU and GNSS models.
- ROS 2 adapter: SIM bridge, C++ front-end over POSIX shared memory, machine I/O profiles,
  external topic bridge (com3_msgs is not included).
- CAD machine models under `assets/models/` (wheel loader, backhoe, bulldozer, dump truck, belt
  conveyor).
- 20 t class backhoe (`cad_backhoe20`) converted from an MJCF export
  (`scripts/mjcf_to_urdf.py`): runs in `run_site.py` (joint-level commands, sensor
  suites) with physical and kinematic variants.
- Apache License 2.0 (`LICENSE`, `NOTICE`, `REUSE.toml`); license metadata in `pyproject.toml`
  and in the ROS 2 `package.xml` files.
- Community files: `CONTRIBUTING.md`, `CODE_OF_CONDUCT.md`, `SECURITY.md`, `CITATION.cff`,
  issue and pull request templates.
- `test` extra (GPU-free test dependencies) and a CI with `lint`, `core` (standard library only)
  and `test` (no GPU, Genesis or ROS 2) jobs. Tests that need numpy, trimesh or PyYAML skip
  cleanly where those are missing, so a venv with only the `dev` extra collects every test
  module.
- Local-only machine descriptions are located through a gitignored manifest
  (`configs/local/local_models.toml`, example `configs/local_models.example.toml`), which also
  holds their names (prefix `local_`) and the numbers COARIA uses for them; tracked code names
  none of them. Every manifest entry is treated as not distributed (hosted only with
  `COARIA_ALLOW_PRIVATE_MODELS=1`; in Docker, `COARIA_LOCAL_ASSETS` names their folder).
- The `sim` extra pins numba 0.68.1: the LiDAR mesh ray-cast kernel and the CPU kernels
  (terrain, wheel support, kinematics, camera sensor model, payload heap display). The CPU kernels
  have NumPy fallbacks; `COARIA_*_KERNEL=numpy` forces them.
- Deferred camera read back is the default of the demo scripts (RTF first; with `--viewer`,
  `run_dig.py`, `run_site.py` and `run_truck_loading.py` use sync). The Python API default stays
  sync.
- `--policy idle` in `run_dig.py`, `run_site.py`, `run_truck_loading.py` and `run_fleet.py`: the
  machines stand still in the field.
- YouTube reel, series video and gallery tools (`scripts/make_youtube_reel.py`,
  `scripts/make_youtube_series.py`, `scripts/make_gallery.py`).
- The demos and tests use the CAD machines.
- Machine packages: bring your own machine (a URDF and `coaria_machine.toml`) from a
  directory outside the source tree, found through `COARIA_MACHINE_PATH` or `--machine-file`. The
  check tool is `python -m coaria.machines.check <package> [--run S]`; samples are in
  `examples/machine_package/`. [Tutorial](docs/extending/tutorial_own_machine.md),
  [format](docs/extending/machine_package_format.md).
- Machines with their own mechanism: machine package format 2 with kind `custom`. Each
  joint is driven directly by `position`, `velocity` or `torque` (hydraulic cylinders are drawn
  only). The sample is a mucking loader with a side-dumping bucket
  (`examples/machine_package/sample_mucking_loader`).
- Standard-message teleop sample: a relay node that turns `geometry_msgs/Twist` and
  `sensor_msgs/JointState` into the bridge's `MachineCommand`, and `scripts/ros2_simple_teleop.sh`
  that starts it in Docker. With `up --viewer`, drive while watching the Genesis viewer window
  (verified on WSL2 only). [docs/ros2.md §19](docs/ros2.md#19-standard-message-teleop-sample).
- The example machine I/O profile `wl_ecu_example` uses raw signal formats from public documents
  (Danfoss PVE PWM duty cycle, SAE J1939 EEC2). The example does not match any specific machine.
  [docs/machine_io.md §4.1](docs/machine_io.md).
- Documentation: every document has a table of contents, and the user documents come in English
  and Japanese pairs. There is a description of the tests ([docs/testing.md](docs/testing.md)).

Known limits: performance figures in the documentation are single-machine measurements under the
stated conditions.

### Contract 0.4.0 names

Contract 0.4.0 (renames, old names accepted):

- `Capabilities.state_source` value `privileged` is now `ideal`. `privileged` is still accepted
  and mapped to `ideal` with a `DeprecationWarning`.
- Machine kind `carrier` is now `dump_truck` (`SiteMachineSpec.kind`, the `machines:` keys of a
  granular profile), and `CarrierScenario` / `CarrierLoadPolicy` are now `DumpTruckScenario` /
  `DumpTruckLoadPolicy`. The old names are still accepted with a `DeprecationWarning`; a granular
  profile with both `carrier` and `dump_truck` is an error.
- The rigid grain pool is named "grain" everywhere: `--rocks` / `--show-parked-rocks` are now
  `--grains` / `--show-parked-grains`; the config fields `rock_pool`, `rock_spawn_rate`,
  `rock_cut_fraction`, `rock_settle_time`, `rock_bucket_max`, `hide_parked_rocks` are now
  `grain_*` / `hide_parked_grains` (`GenesisWLConfig`, `SiteConfig`, `FleetConfig`, `BridgeConfig`
  and the bridge's `config_from_mapping`); `RockPool` is `GrainPool`; `Material.rock_diameter`
  is `display_stone_diameter`. report.json writes `grain_pool_size` (was `rock_pool`),
  `grain_stats` (was `rock_stats`) and `timing_s.grains` / `log.csv` `grains_s` (was `rocks`);
  the rtf_sweep CSV columns are `grains`, `grains_req`, `grains_ms`, `grain_stats`. The old names
  are still accepted (deprecation warning) and the readers read both; recorded CSVs and reports
  keep their names.
- The machine axis is the motion model: `--dynamics {kinematic,physical}` is now
  `--motion {kinematic,dynamic}` and the bridge's `--site-dynamics` is `--site-motion`; the config
  fields `dynamics` / `site_dynamics` are `motion` / `site_motion` (`GenesisWLConfig`,
  `SiteConfig`, `FleetConfig`, `BridgeConfig`, `build_scenario`, `make_backend`). report.json
  writes `motion` (value `dynamic`, was `dynamics` / `physical`) and `dynamic_summary` (was
  `physical`); the rtf_sweep CSV column is `motion`; the demo manifest uses `[motion.*]` and
  `[[unsupported_motion]]`. The old names and the value `physical` are still accepted
  (deprecation warning) and mapped to `dynamic`; cell ids, run ids and the `physics` labels do not
  change.
- The machine I/O INTENT -> RAW component is the low-level controller ("encoder" alone now means
  a sensor such as `joint_encoder`): `coaria.machine_io.controllers` (`TrackerCalibratedController`,
  `RatePassthroughController`, `ControllerState`, `make_controller`), `ControllerSpec`,
  `CommandController`, `CONTROLLER_TYPES`, `ActuationProfile.controller`,
  `calibration.controller_limits`. Profile files are format `coaria.machine_io.profile/0.2` with
  the section `controller:`; format 0.1 and the key `encoder:` still load (both keys = error).
  The ROS node is `controller_node` (`ControllerNode`, node `coaria_controller_<machine>`, status
  `<ns>/controller_status`); during 0.4.x the same status also goes to `<ns>/encoder_status`, and
  `python -m coaria.adapters.ros2.machine_io.encoder_node` still runs it. The E2E summary writes
  `controller_counts` (was `encoder_counts`). The method `encode()` and `EncodeInfo` keep their
  names. The old Python names are deprecated aliases.
- The ROS bridge's `--render-mode` value `async` is now `auto` (the default; `BridgeConfig.render_mode`,
  `config_from_mapping`, `make_backend` and the ROS benchmarks): the wheel loader renders in its
  render worker process, cad_backhoe, cad_backhoe20, cad_dozer and cad_truck use `split` in realtime and the deferred read-back in
  lockstep / direct. `async` is still accepted (deprecation warning). The wheel loader's
  `GenesisWLConfig.render_mode` and the scripts' `--render` keep their values (`async` there is
  the render worker).
- The render presets are split into two options (during 0.4.x): `--renderer
  rasterizer|raytracer` (the rendering method, default `rasterizer`) and `--quality
  fast|balanced|camera` (the look). `camera` is the old `photo` with the rasterizer and the old
  `raytrace` with the ray tracer; the values are unchanged. The ray tracer offers only `camera`
  (`--renderer raytracer --quality fast|balanced` is an error; without `--quality` it uses
  `camera`). Configs have the field `renderer` next to `render_quality` (`GenesisWLConfig`,
  `SiteConfig`, `FleetConfig`, `BridgeConfig`, `make_backend`), the ROS bridge has `--renderer`
  next to `--render-quality` (with Genesis cameras still only the rasterizer with `fast` /
  `balanced`), `coaria.rendering.render_quality(quality, renderer)` and `PRESETS` are keyed by
  (renderer, quality), and report.json writes `renderer` and `quality`. `--quality photo` and
  `--quality raytrace` (and the same values of `render_quality` / `--render-quality` /
  `PRESETS`) are still accepted with a deprecation warning. Demo cell ids and the RTF tables keep
  the names `photo` / `raytrace`.

Rename table of contract 0.4.0 (the glossary is in docs/interface_contract.md):

| Old name (deprecated alias) | New name |
|---|---|
| `state_source` `privileged` | `ideal` |
| kind `carrier`, `CarrierScenario`, `CarrierLoadPolicy` | `dump_truck`, `DumpTruckScenario`, `DumpTruckLoadPolicy` |
| `--rocks`, `--show-parked-rocks` | `--grains`, `--show-parked-grains` |
| `rock_pool`, `rock_spawn_rate`, `rock_cut_fraction`, `rock_settle_time`, `rock_bucket_max`, `hide_parked_rocks` | `grain_pool`, `grain_spawn_rate`, `grain_cut_fraction`, `grain_settle_time`, `grain_bucket_max`, `hide_parked_grains` |
| `RockPool`, `resolve_rock_pool`, `DEFAULT_ROCK_POOL`, `rock_settle_mask`, `be.rocks` | `GrainPool`, `resolve_grain_pool`, `DEFAULT_GRAIN_POOL`, `grain_settle_mask`, `be.grains` |
| `Material.rock_diameter` | `Material.display_stone_diameter` |
| report `rock_pool`, `rock_stats`, `timing_s.rocks`, `log.csv` `rocks_s` | `grain_pool_size`, `grain_stats`, `timing_s.grains`, `grains_s` |
| rtf_sweep CSV `rocks`, `rocks_req`, `rocks_ms`, `rock_stats`, `dynamics` | `grains`, `grains_req`, `grains_ms`, `grain_stats`, `motion` |
| `--dynamics {kinematic,physical}`, `--site-dynamics` | `--motion {kinematic,dynamic}`, `--site-motion` |
| config `dynamics`, `site_dynamics`; report `dynamics`, `physical`; `dynamics_summary()`, `physical_summary()` | `motion`, `site_motion`; `motion`, `dynamic_summary`; `motion_summary()`, `dynamic_summary()` |
| manifest `[dynamics.*]`, `[[unsupported_dynamics]]` | `[motion.*]`, `[[unsupported_motion]]` |
| `EncoderSpec`, `CommandEncoder`, `ENCODER_TYPES`, `ActuationProfile.encoder`, `calibration.encoder_limits` | `ControllerSpec`, `CommandController`, `CONTROLLER_TYPES`, `ActuationProfile.controller`, `calibration.controller_limits` |
| `coaria.machine_io.encoders` (`TrackerCalibratedEncoder`, ...), `make_encoder` | `coaria.machine_io.controllers` (`TrackerCalibratedController`, ...), `make_controller` |
| profile format 0.1, key `encoder:` | format 0.2, key `controller:` |
| ROS `encoder_node`, `EncoderNode`, `<ns>/encoder_status` | `controller_node`, `ControllerNode`, `<ns>/controller_status` |
| E2E summary `encoder_counts` | `controller_counts` |
| bridge `--render-mode async`, `BridgeConfig.render_mode="async"` | `auto` |
| `--quality photo`, `render_quality="photo"`, bridge `--render-quality photo` | `--quality camera` (renderer `rasterizer`) |
| `--quality raytrace`, `render_quality="raytrace"`, bridge `--render-quality raytrace` | `--renderer raytracer --quality camera` (`renderer="raytracer"`, `render_quality="camera"`) |
| `PRESETS["photo"]`, `PRESETS["raytrace"]` (string keys) | `PRESETS[("rasterizer", "camera")]`, `PRESETS[("raytracer", "camera")]` |

Removal plan: the old names keep working, with a deprecation warning, for all of contract 0.4.x.
They are removed in the contract revision after 0.4 (including the duplicate `<ns>/encoder_status`
topic and the `encoder_node` module). Readers of recorded data (report.json, the rtf_sweep CSV, the
demo manifest's recorded arguments) keep reading the old names after that, because recorded data
are not rewritten.
