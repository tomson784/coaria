# Scripts that make the documentation figures

English | [日本語](README.ja.md)

These scripts remake the figures in `docs/images/<document>/`. Run them from the repository root.

```bash
env -u PYTHONPATH PYTHONPATH=src python scripts/docs_figures/<script>.py [name ...]
```

- If you omit the names, the script makes all of its figures (`genesis_shots.py` and `terrain_materials_shots.py` require a name; `all` makes all of them).
- The text inside the figures is in English (the figures do not assume a Japanese font). The explanations are in the captions of the documents.
- Working files go to `outputs/docs_figures/` and `outputs/docs_shots/` (not tracked in git).
- The values are results with provisional parameters. The document captions state which figures are Mock and which are schematic diagrams.

## Contents

<!-- toc:start -->
- [List](#list)
- [List of names](#list-of-names)
- [Figures of terrain_materials.md](#figures-of-terrain_materialsmd)
- [One run or not](#one-run-or-not)
- [Note](#note)
<!-- toc:end -->

## List

| Script | Figures made (output) | Type | Run time |
|---|---|---|---|
| `algorithms.py` | `docs/images/algorithms/*.png`, `camera_model_variants.jpg` (algorithms.md) | CPU (does not import Genesis) | about 7 s |
| `ros2.py` | `docs/images/ros2/*.png` (ros2.md, ros2_measurements.md), `docs/images/interface/*.png` (interface_contract.md) | CPU. Only `capture` uses Docker (Mock) | about 2.5 s (without `capture`) |
| `architecture.py` | `docs/images/architecture/*.png` (architecture.md) | CPU | about 0.8 s |
| `demo_motion.py` | `dig_phases_mock.png`, `truck_loading_path.png`, `backhoe_phases.png`, `dozer_push.png` in `docs/images/demo_motion/` (demo_motion.md) | CPU (kinematics; does not build a Genesis scene) | about 16 s |
| `extending.py` | `materials_effect.png`, `terrain_calls_hooks.png`, `two_layer_commands.png` in `docs/images/extending/` (extending/) | CPU | about 2.6 s |
| `terrain_materials.py` | `docs/images/terrain_materials/*.png` (terrain_materials.md) | CPU (does not import Genesis) | about 10.6 s |
| `terrain_materials_shots.py` | `docs/images/terrain_materials/*.jpg` (terrain_materials.md) | Genesis 1.5 (CPU backend, rasterizer, one at a time) | not measured |
| `genesis_shots.py` | JPEGs of the Genesis view (algorithms/, demo_motion/, extending/ and `fleet_gantt.png`) | GPU (Genesis 1.5, rasterizer) | not measured (includes Genesis initialization) |
| `render_compare.py` | `docs/images/render_quality_presets.jpg`, `raytrace_compare.jpg` (manual.md 5.4 and 5.5) | GPU (Genesis; runs `run_dig.py` with cad_wl 3 times + 5 times, one at a time. The ray tracer (`--renderer raytracer`) needs OptiX. `--compose-only` only arranges saved frames) | not measured |
| `granular.py` | `docs/images/granular/granular_*.png/jpg`, `docs/bench/granular_compare.csv` (granular_entities.md §4.1), and with `coarse_sheet`, `docs/images/granular/coarse_cad_wl_closeup_p*.jpg` | CPU (only reads the run results in `outputs/videos/granular/` and `outputs/docs_shots/granular_coarse_p*/`) | not measured |
| `site_granular.py` | `docs/images/granular/site_*.png/jpg`, `docs/bench/site_granular_compare.csv` (granular_entities.md §6) | CPU (only reads the run results in `outputs/videos/site_granular/`. `csv` makes the table; no argument makes the figures) | not measured |
| `rtf_matrix.py` | `docs/images/rtf_matrix/*.png` (rtf_matrix.md) | CPU (only reads `docs/bench/rtf_matrix.csv`) | not measured |
| `ext_topics.py` | `docs/images/ext_topics/*.png` (ext_topics_bridge.md) | CPU (no ROS, Genesis or Docker) | not measured |
| `ego_demo_frames.py` | `ego_demo_views.jpg`, `ego_fleet_grid.jpg` in `docs/images/algorithms/` (algorithms.md) | CPU (only picks frames from the ego demo videos in `outputs/videos/ego/<run>/`; `--videos <folder>`) | not measured |
| `_style.py` | Shared look (color order, PNG color reduction, phase bands) | — | — |

The graphviz schematic diagrams use `/usr/bin/dot`. Run times are from one run each.

## List of names

- `algorithms.py`: `ledger`, `cut_section`, `bucket_profiles`, `capacity`, `tool_modes`, `relax`, `vessel`, `wheel_support`, `valve`, `traction`, `camera_model`, `excavator_ik`, `tracker_step`, `machine_response`, `tracker_overshoot`, `dig_stall`
- `ros2.py`: `bridge_graph`, `m4_graph`, `latest_slot`, `fifo_lockstep`, `expiry`, `domain`, `signs`, `validation`, `terminal`, `latency`. `capture` captures the terminal output in the Mock container (`docker/compose.ros2.yaml`), and `terminal` turns it into an image.
- `demo_motion.py`: `dig`, `truck`, `backhoe`, `dozer`
- `terrain_materials.py`: `layers`, `ledger_flow`, `params`, `column_cut`, `relax`, `reaction`, `grain_pool` (`rock_pool` is a deprecated alias), `conveyor` (also makes `vessel_heap.png`), `tiles`, `rates`
- `terrain_materials_shots.py`: `materials`, `rocks`, `grid`, `conveyor`, `vessel`, `scenery`, `all` (`--compose-only` remakes them from saved frames)
- `genesis_shots.py`: `dig_crowd`, `support_boxes`, `camera_presets`, `ego_cameras`, `truck_bed`, `backhoe_strip`, `dozer_berm`, `truck_conveyor`, `fleet`, `fleet_gantt`, `cad_lineup`, `all`
  - `fleet_gantt` reads `outputs/docs_shots/fleet/report.json`, which `fleet` leaves. Run `fleet` first.
  - With `--compose-only`, only the images are remade from saved candidate frames, without running Genesis.
- `ext_topics.py`: `fig_topics`, `fig_joint_map`, `fig_steering`, `fig_ttl`, `fig_odom`

## Figures of terrain_materials.md

The CPU figures do not import Genesis; the script checks this at the end. For the Genesis screens, first check that no other Genesis job is running.

| Figure | Command name | Kind | What it shows |
|---|---|---|---|
| material_layers.png | `layers` | Schematic | Decision flow |
| ledger_flow.png | `ledger_flow` | Schematic | Ledger flow |
| materials_params.png | `params` | CPU | Parameters |
| column_cut.png | `column_cut` | CPU (one `interact` call) | COARIA model |
| relax_materials.png | `relax` | CPU (`relax`) | COARIA model |
| reaction_terms.png | `reaction` | CPU (`_reaction`) | COARIA model |
| rock_pool_sizes.png | `grain_pool` | CPU (formulas) | Rigid grain size, mass and soil bonding (no Genesis) |
| conveyor_ballistics.png, vessel_heap.png | `conveyor` | CPU (`SiteSimulator` headless, about 67 s of simulation) | COARIA model + positions of display rocks |
| tiles_dirty.png | `tiles` | CPU | Display only |
| rates_timeline.png | `rates` | Schematic (from defaults) | Rates |
| materials_side_by_side.jpg | `materials` | Genesis (3 runs) | Display and ledger |
| coarse_rock_closeup.jpg, rocks_marked.jpg | `rocks` | Genesis (1 run) | Distinguishing rigid bodies from display |
| heightfield_grid.jpg | `grid` | Genesis (1 run) | Height-field cells |
| conveyor_closeup.jpg | `conveyor` | Genesis (1 run) | Display-only rocks |
| vessel_heap.jpg | `vessel` | Genesis (1 run) | Bed payload |
| scenery_vs_ledger.jpg | `scenery` | Genesis (2 runs) | Display-only background |

- All Genesis screens use the rasterizer, synchronous rendering and the Genesis CPU backend, and only public models (cad_wl, cad_truck and the CAD plant, from `assets/models`).
- Overlaid marks (magenta spheres, cell columns, outline prisms) are debug meshes: they are drawn, the camera is rendered again for the same tick, and they are removed immediately (`terrain_materials_shots.py:rerender`). They are not colliders and do not change the simulation.
- Candidate frames are saved in `outputs/docs_shots/tm_*/` (not tracked by git), and `--compose-only` remakes only the images without running Genesis.
- All times are simulation times. Performance was not measured.

## One run or not

- **Figures from one run (one simulation)**:
  - `ledger`, `cut_section`, `tool_modes`, `vessel`, `excavator_ik`, `tracker_step` of `algorithms.py` (Mock)
  - `expiry` of `ros2.py` (Mock, no ROS), `terminal` (one output in the Mock container)
  - All four of `demo_motion.py` (`dig` is Mock)
  - All of `genesis_shots.py` (each shot is one Genesis run; `fleet_gantt` uses the same run as `fleet`)
  - `ego_demo_frames.py` (frames of one recorded demo run per machine)
- **Figures from measured data in `docs/bench/`**: `machine_response`, `tracker_overshoot`, `dig_stall` of `algorithms.py`, `latency` of `ros2.py`, and all of `rtf_matrix.py`
- **Figures from calculations without random numbers** (the same on every run): `bucket_profiles`, `capacity`, `relax`, `wheel_support`, `valve`, `traction`, `camera_model` (fixed seed) of `algorithms.py`, and `materials_effect.png` of `extending.py`
- **Schematic diagrams**: `bridge_graph`, `m4_graph`, `domain`, `validation`, `signs` and the lower part of `fifo_lockstep` of `ros2.py`; `layers.png`, `rates.png`, `async_render_timeline.png` of `architecture.py` (bar lengths are illustrative values); `terrain_calls_hooks.png`, `two_layer_commands.png` of `extending.py`; `fig_topics` of `ext_topics.py`. The arrival times in `latest_slot` and `fifo_lockstep` are a fixed sequence chosen by hand; the classes are the real ones.

## Note

- `genesis_shots.py` uses the GPU. Before running it, check with `docker ps` that no benchmark container is running (the script also checks). Run Genesis one at a time.
- Only public models are used (cad_* in `assets/models`).
- `algorithms.py`, `demo_motion.py` and `genesis_shots.py` use only the cad_* machine types. Local-only models (those listed in the manifest of `coaria.local_models`) are not used in figures.
