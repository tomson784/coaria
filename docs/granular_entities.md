# Genesis MPM / PBD entity variants (experimental)

English | [日本語](granular_entities.ja.md)

- Status: **experimental** (opt-in). The default is the T0 height field with the rigid grain pool. Measurements are in §4.
- Material parameters (Sand E, ν and friction angle, liquid viscosity, etc.) are **not calibrated**. They are not values checked against a real machine or experiments.
- Genesis also has SPH (`SPH.Liquid`) and FEM (`FEM.Elastic`) solvers, but COARIA does not use them.
- T0 and MPM were checked with `cad_wl` (§4, §4.1). PBD is not measured with cad_wl (it is not recorded or shown in the demos; the code path is kept).
- cad_dozer, cad_backhoe and cad_truck (`scripts/run_site.py`) also have an MPM variant (§6, one measurement each).
- **The hybrid that turns only the dug soil into particles (`cut`)**, per-machine config files and use with multiple machines (`scripts/run_fleet.py`) are in §7 (one measurement each).
- How T0, the rigid grain pool and the MPM variants (`region`, `cut`, 0.1 m particles) compare, and which machines have each: [manual.md](manual.md) §6.4.

## Contents

<!-- toc:start -->
- [1. What it does](#1-what-it-does)
- [2. How to run](#2-how-to-run)
- [3. How it works](#3-how-it-works)
  - [3.1 Ledger (exchange between T0 and particles)](#31-ledger-exchange-between-t0-and-particles)
  - [3.2 Patch lifetime](#32-patch-lifetime)
  - [3.3 Collision](#33-collision)
  - [3.4 Display and sensors](#34-display-and-sensors)
- [4. Measurements](#4-measurements)
  - [4.1 Comparison with the same cameras (T0 and MPM, cad_wl)](#41-comparison-with-the-same-cameras-t0-and-mpm-cad_wl)
- [5. Limitations and what is not verified](#5-limitations-and-what-is-not-verified)
- [6. Particle variants for cad_dozer, cad_backhoe and cad_truck (`run_site.py`; experimental)](#6-particle-variants-for-cad_dozer-cad_backhoe-and-cad_truck-run_sitepy-experimental)
  - [6.1 What it does](#61-what-it-does)
  - [6.2 Comparison with the same cameras (T0 and MPM)](#62-comparison-with-the-same-cameras-t0-and-mpm)
- [7. Hybrid: particles only for the dug soil, height field once it falls (experimental)](#7-hybrid-particles-only-for-the-dug-soil-height-field-once-it-falls-experimental)
  - [7.1 What it does](#71-what-it-does)
  - [7.2 Per-machine config files](#72-per-machine-config-files)
  - [7.3 How it works with multiple machines (fleet)](#73-how-it-works-with-multiple-machines-fleet)
  - [7.4 Measurements (one run each, genesis-world 1.5.0, psize 0.05 m)](#74-measurements-one-run-each-genesis-world-150-psize-005-m)
  - [7.5 Resetting CPIC normals when reusing slots](#75-resetting-cpic-normals-when-reusing-slots)
- [8. Large particles (psize 0.2 and 0.3 m, experimental)](#8-large-particles-psize-02-and-03-m-experimental)
  - [8.1 What changes](#81-what-changes)
  - [8.2 Measurements (one run each, genesis-world 1.5.0)](#82-measurements-one-run-each-genesis-world-150)
- [9. Bulldozer `cut` and fleet `region` (experimental)](#9-bulldozer-cut-and-fleet-region-experimental)
  - [9.1 Bulldozer (cad_dozer) `cut`](#91-bulldozer-cad_dozer-cut)
  - [9.2 fleet `region`](#92-fleet-region)
<!-- toc:end -->

## 1. What it does

In wheel loader digging (`scripts/run_dig.py`), part of the soil can be moved by a Genesis particle solver. The whole pile is not turned into particles. The T0 columns inside a **fixed local box (patch)** are turned into particles and returned to T0 after digging.

| Variant | Flag | What it represents | Device | Role |
|---|---|---|---|---|
| T0 | `--granular t0` (default) | Height field and rigid grain pool (`--grains 0`: no grains) | CPU / GPU | Default |
| MPM | `--granular mpm` | Local soil around the dig (Drucker-Prager sand, `MPM.Sand`, not calibrated) | GPU only | Main experiment |
| PBD | `--granular pbd` | **A material that behaves as a liquid** (look and behavior of muddy water / slurry, `PBD.Liquid`). Not soil | GPU only | For comparison (not shown in the demos; only the code path) |

Not provided: whole-pile MPM, MPM as the default, MPM on CPU, using particles and the rigid grain pool at the same time (in particle mode the pool is set to 0 automatically; an explicit `--grains N` and `coarse_rock` are errors at startup; in fleet, if either tool is `cut` the pool is 0 overall, and an explicit `--grains N` is an error regardless of material), PBD.Particle and PBD.Elastic, particles in the truck bed with multiple machines (`genesis_fleet`, `bed: unload`; tool particles: `cut` in §7.3, `region` in §9.2), PBD for cad_dozer, cad_backhoe and cad_truck, and a ROS 2 topic for the particle point cloud. Reasons: whole-pile MPM and MPM on CPU are far from real time. Particles and the grain pool would share ledger fields and coupling settings. PBD.Particle has no particle–particle collision, so it cannot form a pile, and PBD.Elastic has no friction against rigid bodies. The MPM variants of cad_dozer, cad_backhoe and cad_truck are in §6.

## 2. How to run

All of these use Genesis. Run Genesis one run at a time (on WSL2, `LD_LIBRARY_PATH=/usr/lib/wsl/lib` is required).

```bash
# Baseline for comparison: the same small pile with T0 (CPU)
PYTHONPATH=src python scripts/run_dig.py --granular-scene small_pile --grains 0 --device cpu

# MPM (GPU required). The whole small pile becomes particles
LD_LIBRARY_PATH=/usr/lib/wsl/lib PYTHONPATH=src python scripts/run_dig.py \
    --granular mpm --device gpu --cameras side,closeup

# PBD liquid
... scripts/run_dig.py --granular pbd --device gpu --cameras side,closeup

# Place an MPM patch on the dig face of the standard pile (the seam is not evaluated)
... scripts/run_dig.py --granular mpm --device gpu --granular-scene face
```

| Flag | Default | Meaning |
|---|---|---|
| `--granular {t0,mpm,pbd}` | `t0` | Solver that moves the patch |
| `--granular-scene {small_pile,face}` | `small_pile` for particles | `small_pile`: a small pile that fits within the particle limit (2.6 m ahead of the cutting edge, about 3.2 m³). Combined with `--granular t0`, it gives the T0 baseline for the same pile. `face`: places the region on the near dig face of the standard pile (the depth is reduced in 0.1 m steps until it fits within the limit) |
| `--granular-region x0,y0,x1,y1` | From the scene | Patch region (m) |
| `--particle-budget N` | 0 (auto) | Number of particles allocated at build. 0 means 32768 (about 4.1 m³) for psize 0.05 or smaller, and for larger particles the count that gives the same volume (512 at 0.2 m, 152 at 0.3 m). If the region volume exceeds this, it is an error at startup (it is not truncated silently) |
| `--granular-psize` | 0.05 | Particle spacing (m). An integer fraction of the T0 cell (0.1 m), or an integer multiple (0.2, 0.3 m, §8) |
| `--granular-grid-density` | 0 (auto) | MPM grid (cells per meter). 0 means 10 for psize 0.1 or smaller, and 0.5 / psize for larger particles (2.5 at 0.2 m, 1.67 at 0.3 m) |
| `--granular-vis {particle,levelset}` | `particle` | How particles are drawn in synchronous and deferred rendering. Spheres (fast) or surface reconstruction (levelset, slow) |
| `--substeps` | 2 | Physics substeps. For MPM this is larger than the Genesis recommendation (substep dt 0.002 s at grid density 10). Set it to 3 if fast motion is unstable |

From Python, `GenesisWLConfig(granular="mpm", device="gpu", ...)` does the same (the field names match the flags above: `granular_region`, `particle_budget`, `granular_psize`, `granular_grid_density`, `granular_vis`, `granular_z_hi`).

Output: `report.json` gets `experimental: true`, `particle_patch` (activation and release counts and times, volumes exchanged with T0), `ledger_max_rel_err` (the maximum ledger error per control period) and `ledger_errors`. `log.csv` gets the columns `patch_state`, `particles_active`, `particles_in_bucket_kg`, `particle_m3`, `ledger_rel_err` and `granular_s`. All of these are privileged values (`GroundTruth`) and are not in the policy `Observation`.

## 3. How it works

### 3.1 Ledger (exchange between T0 and particles)

- One particle = T0 loose bulk volume psize³ (1.25e-4 m³ at 0.05 m). Its mass is `Material.density` × psize³.
- **T0 → particles (activation)**: from the volume V of each column in the region, N = floor(V / psize³) particles are placed on a lattice, and exactly N·psize³ is subtracted from T0. The remainder (less than psize³ per column) stays in T0. The volume of the active particles is put in `terrain.dynamic_volume`.
- **Particles → T0 (release)**: particles held by the bucket are counted to `payload_volume`, others to the cell directly below, and particles outside the region, NaN, or 2·psize or more below the floor are counted to `outside_volume` (the count is reported). Hauling and tipping after that use the existing T0 path.
- **Deciding which particles the bucket holds** (`bucket_hold_mask`): particles inside the outline of the collision plates (`BucketGeometry.plate_profile_xz`, §3.3; neither expanded nor shrunk; the collision plates are inside the outline, so the center of a particle touching the outside of a plate is outside the outline and is not counted), or **particles heaped above the opening**. The heap range is a triangular mound above the opening (cutting edge → upper rim) (height = heap_factor × min(s, L − s) × tan(angle of repose) + psize, where s is the position along the opening and L is the opening length). It is counted only when the outward direction of the opening points up (world-up component > 0.3, after the curl). This is an approximation that measures the T0 pile shape from the opening line instead of a horizontal free surface.
- The ledger counts the particles that COARIA activated. Genesis `get_mass()` also counts parked particles, so it is not used.
- Every control period, `ledger_errors` (relative 1e-9) and "`dynamic_volume` = number of active particles × psize³" are checked.
- **The visible height does not match the ledger**. Collapsed particles look larger than the counted volume (about +33% in one estimate from a preliminary measurement). The display is not shrunk to match the ledger.

The code is `src/coaria/terrain/granular.py` (NumPy only, does not import Genesis); the tests are `tests/test_granular_core.py`.

### 3.2 Patch lifetime

- `small_pile`: the whole pile is turned into particles at reset.
- `face`: activated when the cutting edge enters the region and the T0 payload is 0.
- Release: when the cutting edge, after having entered the region, leaves it, or when the cutting edge goes above 0.3 m below the ceiling of the particle domain (default 2.6 m). The walls of the MPM domain are frictionless walls, so the bucket cannot leave the domain while holding particles. For that reason the particle domain is taken 1.5 m wider than the region, and release happens before the bucket leaves. After a release, the patch is not activated again for 2 seconds.
- Activation and release only write positions, velocities and the active flag; the scene is not rebuilt. The particle kernels are compiled at build by running 40 steps with 64 particles.

### 3.3 Collision

- Particles couple with the bucket, wheels and ground through Genesis coupling (MPM enables CPIC; without CPIC, particles do not get into the hollow bucket). The bucket uses a hollow collision shape.
- The bucket collision plates (the hollow bucket of the dynamic wheel loader, `wheel_loader.bucket_plates_xml`; the tool proxies of the kinematic wheel loader, the backhoe and the multi-machine demo, `tool_plates.bucket_plates`) are 5 cm thick (`tool_plates.PLATE_THICKNESS`), with the outer face on `BucketGeometry.plate_profile_xz` and the thickness inwards. That outline is `plate_outline_xz` when the geometry has one, else the visible shell (`shell_profile_xz`), else the T0 outline `profile_xz`. cad_wl: the inner faces of the plates lie on the inner outline at mid-width (`inner_profile_xz`, about 1 cm inside the drawn inner faces); the outline is that inner outline pushed out by the plate thickness and clipped to the convex hull of the mesh vertices near the side plates (|y| > 1 m) (`bucket_outline.plate_outline_on_inner`). Neither the T0 outline, which reaches about 0.3 m behind the back wall over the brackets, nor the hull of the side plates is used: between the side plates the curved back wall and heel lie 5–9 cm inside that hull. cad_backhoe and cad_backhoe20: the same, built by `bucket_outline.plate_outline_with_mouth`. Points of the inner outline where no plate was hit (between the teeth, past the top plate's front edge) are left out. The plates' opening runs from the tooth tips (the cutting edge, a corner of the plates, so the teeth still cut) to the front edge of the top plate (`plate_lip_xz`), not to `lip_xz`, which lies on the hull above the top plate. The outline is clipped to the hull of the side plates (cad_backhoe, |y| > 0.15 m) or to the T0 outline (cad_backhoe20). The T0 outline closes over the pin bosses (cad_backhoe up to z 0.29 m above the top plate at z ≈ 0), and the hull of the cad_backhoe side plates lies about 0.1 m below the drawn floor. Near the cutting edge, the 5 cm floor plate starts at the drawn base edge between the teeth (`tooth_base_xz`). In front of it, from the tooth tips to the base edge, there is a plate on the same line that is only as thick as the teeth reach above that line (cad_backhoe 2.3 cm, cad_backhoe20 5 cm), and one plate per drawn tooth (`tooth_plates_xz`, `bucket_outline.tooth_row`). The outline, its opening and the hold test start at the tooth tips. The rigid grain pool of the dynamic wheel loader uses the same hollow bucket. The hold test (§3.1) and the bucket spawn lattice (§7.1) use the same outline, and the heap band of the hold test starts on the plates' opening (`plate_mouth_xz`; for the backhoe buckets the tooth tips to `plate_lip_xz`). In the "cut" scheme the backhoe buckets (plates with their own lip, `plate_lip_xz`) take no more particles than the plate outline encloses (`granular.plate_hold_volume`: its area × the width; cad_backhoe 0.096 m³); cad_wl and the other tools take up to the T0 capacity. The T0 ledger and the bucket capacity use `profile_xz`.
- The wheel support boxes and the truck bed collision boxes do not couple with particles (`needs_coup=False`). In a URDF, all links couple (the default coupler has no per-link setting).
- T0 is not Genesis geometry, so particles cannot see it. The particle floor is the ground `Plane`.

### 3.4 Display and sensors

- Synchronous rendering (`--render sync`) and deferred rendering (`--render deferred`, the `run_dig.py` default): the positions of the particles are copied into a separate scene for the pictures, which is never stepped (spheres or levelset). Deferred rendering also draws in the `step()` call and only reads the images back at the next camera tick. Inside the region, the T0 terrain mesh holds only the remainder (almost flat).
- Asynchronous rendering (`--render async`): the render process has no particle solver. A **proxy height field** built from particle positions is overlaid on T0 and sent. For each cell, the top of the **particle stack connected to the ground** + psize/2 is taken and smoothed over 3×3. A stack is one whose lowest particle is within 3·psize of the T0 surface and whose consecutive particles are within 3·psize of each other. Anything above that (particles that are falling, flying, or riding in the bucket but not included by the hold test) is not counted. This avoids airborne particles lifting a whole cell so that it looks like a vertical wall. **Particles in the bucket do not appear in asynchronous images** (a known limitation).
- The proxy height field is built only when there is a reader (`GenesisParticlePatch.want_overlay`): asynchronous rendering (genesis_wl) or a configured LiDAR (genesis_wl, genesis_site). With synchronous or deferred rendering and no LiDAR the particles themselves are drawn, so it is not built, and `surface_heights()` returns None. The multi-machine demo never builds it. If depth images read `display_height` in the future, this flag must be set.
- The rule is that sensors and displays that read the ground surface read the surface with the proxy height field overlaid (`display_height`), not the T0 `height`. The LiDAR (`backends/lidar_producer.py`) follows it: it scans `_display_terrain()` of genesis_wl and genesis_site (`OverlayTerrainView`, T0 only when there is no patch).
- Particle positions are copied once from GPU to CPU at every rendering / ground-truth update (20 Hz). This is not zero-copy.

## 4. Measurements

All are **one measurement only** (variation not measured), cad_wl, material `soil`, physics 100 Hz with substeps 2, control 20 Hz, one dig cycle (approach → crowd → curl → reverse → dump). Cameras are 640×360 at 20 Hz with synchronous rendering (`--render sync`) unless the row says async. RTF is sim time / wall clock over the whole run (no ROS). The T0 rows use the current default rigid grain pool (60 grains); in the particle rows the pool is set to 0 automatically. GPU memory is the per-second maximum from `nvidia-smi` (including about 1.3 to 1.6 GB used by other processes; the per-run minimum is in the CSV). Summary [docs/bench/granular_cad_wl.csv](bench/granular_cad_wl.csv) (one row per run, from each run's report.json).

| # | Condition | Device | Cameras | RTF | Control-period wall clock mean / p99 (ms, 5 ticks) | Amount in bucket | Max ledger relative error | Max GPU memory |
|---|---|---|---|---|---|---|---|---|
| a | T0, small_pile | CPU | none | 3.67 | 13.5 / 23.0 | 2471 kg (max; 2401 kg at t = 8 s) | 5.5e-16 | — |
| b | T0, small_pile | GPU | none | 1.50 | 33.2 / 65.3 | Same as a | 5.5e-16 | 1.88 GB |
| c | MPM, small_pile | GPU | none | 1.49 | 33.3 / 46.5 | Particles 1.33 m³ (max), 1.208 m³ to the payload at release; max 2132 kg, 1932 kg at t = 8 s | 1.4e-16 | 2.28 GB |
| d | MPM, sync, spheres | GPU | side, closeup | 0.97 | 51.1 / 64.2 | Same as c | 1.4e-16 | 2.41 GB |
| e | MPM, async (proxy height field) | GPU | side, closeup | 1.19 | 41.8 / 58.5 | Same as c | 1.4e-16 | 2.68 GB |
| f | MPM, sync, levelset | GPU | side | 0.74 | 67.1 / 122.6 | Same as c | 1.4e-16 | 2.71 GB |
| g | MPM, face (standard pile) | GPU | side, closeup | 0.86 | 58.0 / 82.8 | Particles 1.68 m³ (max) → 1.70 m³ to the payload at release, then T0 up to 6906 kg | 3.1e-16 | 2.56 GB |
| h | T0, standard pile (reference) | CPU | none | 2.06 | 24.1 / 67.8 | 7053 kg | 3.1e-16 | — |

How to read:

- **Ledger**: in all runs, `ledger_errors` was empty, particle loss to the outside (`outside_m3`) was 0, and Genesis changing the active flag of particles on its own (`active_mismatch`) was 0.
- **MPM small_pile** (c): the patch converted 3.15 m³ (a remainder of 0.052 m³ stays in T0). Release happened during the reverse: 1.208 m³ went to the payload and 1.942 m³ back to the ground cells. Reading particle positions took 0.14 ms per call. c, d, e and f exchanged the same volumes.
  - Comparing like with like against T0 on the same pile (a): the maximum is 2471 kg for T0 versus 2132 kg for MPM, and the amount at t = 8 s (reverse) is 2401 kg versus 1932 kg. **MPM is lower** (neither the material nor the reaction force is calibrated, so it cannot be said which is correct; the T0 rows include the rigid grain pool).
- **RTF**: without cameras, T0 on the same scene is 3.67 on CPU and 1.50 on GPU, and MPM (GPU) is 1.49. Two synchronous cameras give 0.97, one levelset camera 0.74, and asynchronous rendering 1.19. **RTF including ROS is not measured**.
- **face** (g): with the particle limit of 32768 the patch converted 3.79 m³; the particle payload of 1.70 m³ moved to T0 at release, and T0 continued the dig after that. Collapse at the seam is not measured. **small_pile is recommended; face is for checking the exchange**.
- The images of the §4 runs were not checked.

Commands (a to h; Genesis one run at a time):

```bash
run_dig.py --no-plots --granular t0 --granular-scene small_pile --device cpu        # a: T0 (or --device gpu)
run_dig.py --no-plots --granular mpm --device gpu                                   # c: MPM, no cameras
run_dig.py --no-plots --granular mpm --device gpu --cameras side,closeup --render sync   # d: MPM, sync spheres (or --render async)
run_dig.py --no-plots --granular mpm --device gpu --cameras side --granular-vis levelset --render sync   # f: MPM, levelset
run_dig.py --no-plots --granular mpm --device gpu --granular-scene face --cameras side,closeup --render sync   # g: MPM, face
run_dig.py --no-plots --granular t0 --device cpu                                    # h: T0, standard pile, CPU
```

Tests: `tests/test_granular_core.py` (no Genesis, 11 tests; including the heaped-lattice test, the backend selection function, checks of the patch lifetime (activation, release, ceiling, 2-second wait, suppression when there is a payload) with a fake patch, and the proxy height field that ignores airborne particles), `tests/test_granular_genesis.py` (only when Genesis and CUDA are available).

Small measurements (probes) that check only the Genesis particle solvers are in `scripts/granular_probe/`. They do not use COARIA's terrain, rocks or reaction-force model.

- `granular_probe_box.py`: a velocity-driven rigid blade pushes a pile on a floor box. For each solver (MPM, PBD) it prints timing, rigid coupling and particle counts as one JSON line.
- `granular_probe_wl.py`: the cad_wl bucket digs a local pile (MPM, PBD) placed in front of it. With `--solver none` it also times the machine alone.
- `raytrace_particles_probe.py`: checks that the ray tracer can draw an MPM entity whose number of active particles changes.
- Run them with `run_probe.sh <probe.py> [args]`; each run appends a row to `docs/bench/granular_probe.csv`. Every result is one run; values depend on the PC and the load.

### 4.1 Comparison with the same cameras (T0 and MPM, cad_wl)

To make comparison easier, **every run uses two cameras (side and closeup, 640×360, 20 Hz, synchronous rendering)** and the same small pile (`small_pile`, material `soil`). **One run each**, no ROS. The MPM.Sand and T0 GPU rows are runs from before the cad_wl bucket plates were put on the inner outline. The T0 CPU row is a run with the current bucket plates. Every row is from before `isotropic` was the default of `--relaxation` and `auto` the default of `--resistance`. The table is [docs/bench/granular_compare.csv](bench/granular_compare.csv), and the figures are made by `scripts/docs_figures/granular.py` (`csv` builds the table from the outputs; with no argument it draws the figures; it does not import Genesis). Videos are in `outputs/videos/granular/<variant>/<machine>_soil/` (`dig_side.mp4`, `dig_closeup.mp4`, `dig_grid.mp4`; not committed).

| Variant | Machine | Device | RTF | Control-period wall clock mean / p99 (ms) | Physics (ms/tick) | Particles | Contents while hauling (t = 8 s) | Max | Max ledger relative error | Max GPU memory / baseline | Max process RSS |
|---|---|---|---|---|---|---|---|---|---|---|---|
| T0 | cad_wl | CPU | 1.55 | 32.0 / 66.2 | 1.40 | — | 2401 kg | 2471 kg | 5.5e-16 | 1.63 / 1.28 GB | not measured |
| T0 | cad_wl | GPU | 0.75 | 66.2 / 104.0 | 2.56 | — | 2264 kg | 2380 kg | 4.2e-16 | 1.92 / 1.28 GB | 3.1 GB |
| MPM.Sand | cad_wl | GPU | 0.82 | 60.6 / 100.7 | 3.21 | 25198 | 2018 kg | 2152 kg | 1.4e-16 | 2.34 / 1.28 GB | 3.4 GB |

- "Contents while hauling" and "Max" are the sum of the T0 payload ledger and the mass of the particles held by the bucket (inside the outline and heaped above the opening, §3.1) (privileged `GroundTruth`, not a policy input). Compare max with max and hauling with hauling. MPM moves to the T0 payload after release (during the reverse), so the value at t = 8 s is the T0 payload.
- GPU memory is the per-second maximum from `nvidia-smi` and includes about 1.28 GB used by other processes (baseline). RSS is the largest of the processes named `python` sampled every second, and may have picked up another Python process (rough guide).
- Ledger: in every run the per-control-period check passed, and particle loss (`outside_volume`) was 0.
- The CSV (`docs/bench/granular_compare.csv`) and figures 1 to 3 are runs from before the cad_wl bucket plates were put on the inner outline. The T0 CPU row is a run with the current bucket plates (including the rigid grain pool; `t0_cpu_2cam` in [docs/bench/granular_cad_wl.csv](bench/granular_cad_wl.csv)) and is not in the CSV or the figures.
- `converted_cum_m3` in the CSV is the sum of two activations (`connect` and `reset`); one activation is `converted_last_m3` (3.15 m³). The count is in `activations`.

![RTF and time per tick](images/granular/granular_rtf.png)

*Figure 1: RTF per variant (left, sim time / wall clock over the whole run) and the breakdown of wall clock per physics tick (10 ms) (right; from darkest: physics, T0 terrain, particle patch management, rendering, other). One measurement each (runs from before the cad_wl bucket plates were put on the inner outline). It includes synchronous rendering for two cameras.*

![Bucket contents over time](images/granular/granular_bucket.png)

*Figure 2: Bucket contents (kg) over time. T0 payload ledger + mass of particles inside the bucket outline (cad_wl). One run each (runs from before the cad_wl bucket plates were put on the inner outline). Neither the material nor the reaction force is calibrated, so it cannot be said which variant is correct. MPM is at its maximum during the crowd, then particles spill little by little, and the value is constant from partway through the reverse (the value does not change across the release).*

![Comparison with the cad_wl closeup camera](images/granular/granular_frames_cad_wl_closeup.jpg)

*Figure 3: Images from the closeup camera of cad_wl (the public CAD wheel loader). Rows are variants (T0, MPM); columns are 0.5 s after the start of each phase (approach, crowd, curl, reverse). One run each (runs from before the cad_wl bucket plates were put on the inner outline). **What is shown**: the pile in the T0 row is the T0 height-field mesh (display), and the reaction force is the T0 simple reaction-force model. The brown spheres in the MPM row are the Genesis particles themselves (the physics state drawn as is). With MPM, particles are visible in the bucket, and a pile of particles remains below the bucket during the curl and reverse. The brown surface in the bucket in the T0 row is the payload display (drawn from the T0 ledger, not particles).*

How to read (what this comparison does and does not show):

- Including synchronous rendering for two cameras, **the MPM RTF was 0.82 and did not reach 1**. T0 on the same GPU is 0.75. Physics is 2.56 ms/tick for T0 and 3.21 ms/tick for MPM.
- With cad_wl, MPM digging, release and dumping worked (at release 1.261 m³ to the payload, 1.888 m³ to the ground, loss 0). While hauling, MPM is 2018 kg versus T0 2264 kg; at the maximum, 2152 kg versus 2380 kg. In both cases MPM is lower (not calibrated).
- The cad_wl contents were constant at 2018 kg during the reverse (the hold test does not change when the bucket rotates).
- Not verified: variation over multiple runs, with ROS, comparison with asynchronous rendering (only synchronous was compared), PBD with cad_wl, material calibration, other materials (such as `gravel`; particles use only the material density, angle of repose (MPM) and color, so the comparison was limited to `soil`; `coarse_rock` cannot be combined with particles).

## 5. Limitations and what is not verified

- Materials are not calibrated (Sand E, ν, friction angle = angle of repose; liquid viscosity). The bucket reaction force has not been compared with the T0 simple reaction force.
- Even before release, T0 `interact` runs every tick against the T0 inside the patch (an almost flat surface of only the remainder), so the bucket gets both the coupling force from the particles and the T0 simple reaction force. The T0 side is only a remainder of less than psize³ per column, so it is **assumed to be small, but not measured**.
- The heap test (§3.1) is a triangular-mound approximation and has not been checked against how high the Genesis particles actually heap.
- MPM requires the GPU. Choosing MPM puts the whole scene on the GPU, and rigid bodies and T0 also get slower.
- Substeps 2 is larger than the Genesis recommendation. At the measured speed (approach 1.5 m/s) there was no NaN or loss, but the margin for a faster bucket is not verified.
- Particles and the rigid grain pool cannot be used at the same time. In particle mode the pool is set to 0 automatically (an explicit `--grains N` and `coarse_rock` are errors at startup).
- With asynchronous rendering, particles in the bucket are not visible. The proxy height field is not the ledger.
- The ray tracer (`--renderer raytracer`) draws the particles as one surface reconstructed from them, not as spheres, whatever `--granular-vis` says (`patch.vis` in the report is then `levelset`).
- Particles do not see the T0 pile (T0 is not a Genesis collider).
- Collapse at the `face` seam, RTF including ROS, the effect of stalled activation in realtime mode (`--realtime`, `--render async-drop`) and variation (multiple measurements) are not verified.
- Activation happens at every reset. The counts in the report (`activations` and others) start at the last reset.
- It relies on internal / deprecated features of Genesis 1.5.0 (`gs.morphs.Nowhere`, `surface.vis_mode="particle"`) and on how PBD handles ρ ([genesis_vs_original.md §4.2](genesis_vs_original.md)). Check these again when upgrading the version.

## 6. Particle variants for cad_dozer, cad_backhoe and cad_truck (`run_site.py`; experimental)

- Status: **experimental** (opt-in). The default stays T0.
- The particles are **MPM (`MPM.Sand`) only**. PBD is not offered for these machines (`--granular pbd` is an error at startup, because PBD.Liquid kept nothing in the bucket and 34% spilled from the truck bed; preliminary measurement, one run each). The wheel loader PBD variant (§1 to §4) stays as is. SPH and FEM are not added.
- Multiple machines (`genesis_fleet`) are in §7.3 (`cut`) and §9 (`region`). The bulldozer `cut` (hybrid) is in §9.
- Measurements and recordings used only the public CAD machines (cad_*).

### 6.1 What it does

| Machine | Scene (`--granular-scene`) | What becomes particles | Proxy body that touches particles |
|---|---|---|---|
| cad_dozer | `small_windrow` | A small soil windrow in front of the blade (2.52 m³, 20170 particles). It is turned into particles at reset, and when the blade is raised and leaves the region, everything goes back to the ground cells | Blade (moldboard plate and end plates) |
| cad_backhoe | `small_pile` | A small pile (1.93 m³, 15452 particles). Particles through digging, swing and dumping onto the ground. The region covers the whole work range, so it is returned at the end of the run (`release_patch`) | Bucket (contour plate and both side plates, mouth left open) |
| cad_truck | `dump` | **Dumping (unloading) only**. When tipping starts, the bed `VesselLoad` is replaced by particles with the bed velocity; when the bed is lowered, what is in the bed goes back to `VesselLoad` and the rest to the ground cells. Loading (conveyor) and hauling are T0 | Bed (floor, front, both sides) and tailgate (plate hung from the top) |

How it works:

- Only in particle mode, the physics scene is built with `gs.gpu` and gravity on, and `scene.step()` is called every tick (`physics_hz`, a multiple of 20; 100 Hz by default). The proxies have no rigid contact because of their contact masks. The scene is not rebuilt every frame.
- The display URDF is fixed and has no collision. Only a separate **tool proxy body** (MeshSet, free joint, `gravity_compensation=1`, no rigid contact) touches the particles; every tick it is given the kinematic pose and velocity with `set_qpos(zero_velocity=False)` and `set_dofs_velocity([v_world, Rᵀ ω_world])`. The reaction force from the particles is not returned to the machine.
- Dynamic variant (`--motion dynamic`): the machine, track rollers, support plates and truck bed do not interact with particles (`needs_coup=False`). The same proxy body touches the particles; it is placed by extrapolating the next pose from the twist since the previous tick, and the difference from the simulated tool after the step is written to `proxy_tool_err_max_m`. For machines that use a proxy, the reaction force from the particles is not returned even in the dynamic variant (inside the region the T0 reaction force is also 0). The kinematic cad_wl for digging (`run_dig.py --motion kinematic --granular mpm`) can also use MPM with the same bucket proxy (PBD is an error). The dynamic wheel loader in the multi-machine setup has no proxy; the machine's bucket couples with the particles (particle forces act on the bucket).
- The ledger uses the same parts as §3.1. It is checked every control period.
- The plate dimensions of the proxy bodies (blade, tailgate) are provisional and have not been checked against a real machine. The cad_dozer blade proxy lies on the drawn moldboard face: `BucketGeometry.blade_face_xz` is the front-most point of the visual mesh sections (median of 9 sections across the blade) every 1 cm from the cutting edge to the top, simplified to 8 segments within 5 mm (`bucket_outline.blade_face_outline`). For the plates the face is simplified again to within 3 cm (3 segments; their joints are concave, so the chords lie up to 2.3 cm in front of the drawn face, CPU) and covered by 3 plates, 5 cm thick behind the face and lengthened by 5 cm so that they overlap at the joints (the lowest reaches 2.5 cm below the cutting edge); the end plates are the face's convex hull, inside the drawn end plates (`tool_plates.blade_face_plates`). While pushing, the particle surface lies 0.03 m behind the drawn face to 0.00 m, so the particles overlap the drawn face by up to about one radius (GPU, one run each). The T0 side (outline, cutting edge, lip, push mode) is separate from the proxy and uses the T0 outline. In the `cut` scheme (§9.1), particles count as pushed up to 0.37 m behind the cutting edge, under the whole blade (0.05 m + the 0.32 m depth of the blade's T0 outline behind the edge; the face lies up to 0.185 m behind it) (`BladeFeeder.hold_behind`, `blade_hold_behind`).

```bash
# Baseline for comparison: the same scene with T0
PYTHONPATH=src python scripts/run_site.py --machine cad_dozer --motion kinematic --granular-scene small_windrow \
    --grains 0 --cameras side,closeup
# MPM (GPU required)
LD_LIBRARY_PATH=/usr/lib/wsl/lib PYTHONPATH=src python scripts/run_site.py --machine cad_dozer --motion kinematic \
    --granular mpm --granular-scene small_windrow --device gpu --cameras side,closeup
# Backhoe: --machine cad_backhoe --granular-scene small_pile; dump truck: --machine cad_truck --granular-scene dump
```

Flags: `--granular {t0,mpm}`, `--granular-scene`, `--particle-budget`, `--granular-psize` (0.05; 0.2 and 0.3 are also allowed, §8), `--granular-grid-density` (0 = auto), `--granular-substeps` (5), `--granular-vis {particle,levelset}`, `--granular-show-proxy` (draw the proxy bodies), `--device {cpu,gpu}`. `run_site.py` renders synchronously or deferred (`--render deferred`, the default); Genesis draws the particles in both. There is no asynchronous rendering.

### 6.2 Comparison with the same cameras (T0 and MPM)

**One run each** (variation not measured), no ROS. All rows of the table and figures 4 to 9 are one set of runs, and the values are those of the CSV. The excavator and cad_dozer MPM rows are runs from before the excavator collision plates and the cad_dozer moldboard proxy had their current shapes (the contents with the current excavator plates are in its row; the current cad_dozer proxy is in §6.1). genesis-world 1.5.0. Physics 100 Hz, control 20 Hz. Cameras: **two, side and closeup, 640×360, 20 Hz, synchronous rendering** (only the "no cameras" rows have no rendering). MPM uses psize 0.05, grid density 10, substeps 5. RTF is sim time / wall clock over the whole run. GPU memory is the per-second maximum from `nvidia-smi` and includes other processes (baseline 1247 MB). The T0 rows have no rigid grain pool (`--grains 0`) and are not in particle mode, so `scene.step()` is not called and physics is 0.

The table is [docs/bench/site_granular_compare.csv](bench/site_granular_compare.csv), and the figures are made by `scripts/docs_figures/site_granular.py` (`csv` for the table, no argument for the figures; it does not import Genesis). Videos are in `outputs/videos/site_granular/<machine>/<machine>_<variant>/` (`site_grid.mp4`, `site_side.mp4`, `site_closeup.mp4`; not committed).

| Machine | Variant | RTF | Control-period wall clock mean / p99 (ms) | Physics / proxy body / T0 / rendering (ms/tick) | Particles | Amount hauled / moved | Max tracking error | Max ledger relative error (checks, error count) | NaN | Max GPU memory |
|---|---|---|---|---|---|---|---|---|---|---|
| cad_dozer | T0 (CPU) | 1.30 | 38.3 / 67.3 | 0 / — / 0.73 / 5.68 | — | Center-of-mass shift 4.55 m | — | 1.7e-14 (start and end of run) | — | 1423 MB |
| cad_dozer | T0 (GPU) | 1.27 | 39.2 / 69.3 | 0 / — / 0.69 / 5.27 | — | 4.55 m | — | 1.7e-14 | — | 1818 MB |
| cad_dozer | MPM | 0.76 | 65.8 / 81.1 | 7.63 / 0.96 / 0.26 / 2.82 | 20170 | Center-of-mass shift 5.83 m. At release 2.52 m³ to the ground, 0 outside the domain | 0.25 mm / 0.017° | 3.5e-16 (389 checks, 0 errors) | 0 | 1892 MB |
| cad_dozer | MPM, no cameras | 1.06 | 47.2 / 54.4 | 7.57 / 0.94 / 0.24 / 0 | 20170 | Same as above | Same as above | Same as above | 0 | 1732 MB |
| cad_backhoe | T0 (CPU) | 1.11 | 45.1 / 66.6 | 0 / — / 0.60 / 7.12 | — | Contents at the start of swing 0.156 / 0.166 / 0.201 m³ | — | 0 (start and end of run) | — | 1425 MB |
| cad_backhoe | T0 (GPU) | 1.11 | 45.0 / 71.0 | 0 / — / 0.58 / 6.47 | — | Same as above | — | 0 | — | 1826 MB |
| cad_backhoe | MPM | 0.70 | 71.2 / 76.7 | 9.07 / 1.11 / 0.07 / 2.29 | 15452 | Contents at the start of the swing 0.036 / 0.046 / 0.047 m³, at the end 1.93 m³ to the ground, 0 outside the domain. With the current teeth plates the contents are 0.030 / 0.041 / 0.025 m³ (a separate single run) | 0.47 mm / 0.047° | 2.3e-16 (865 checks, 0 errors) | 0 | 1893 MB |
| cad_backhoe | MPM, no cameras | 0.91 | 55.0 / 59.7 | 8.93 / 1.08 / 0.07 / 0 | 15452 | Same as the MPM row (values before the plates had their current shape) | Same as above | Same as above | 0 | 1737 MB |
| cad_truck | T0 (CPU) | 0.90 | 55.6 / 84.2 | 0 / — / 0.60 / 9.31 | — | Amount left in the bed 0 m³ | — | 1.5e-14 (start and end of run) | — | 1441 MB |
| cad_truck | T0 (GPU) | 0.87 | 57.2 / 93.8 | 0 / — / 0.57 / 8.86 | — | 0 m³ | — | 1.5e-14 | — | 1834 MB |
| cad_truck | MPM | 0.48 | 104.1 / 129.4 | 7.28 / 1.74 / 0.50 / 9.35 | 31678 | 3.96 m³ turned into particles → 0.72 m³ to the bed, 3.24 m³ to the ground, 0 outside the domain. Amount left in the bed 0.76 m³ (including the T0 remainder) | Bed 0.06 mm, tailgate 0.82 mm / 0.17° | 1.7e-14 (1369 checks, 0 errors) | 0 | 2025 MB |
| cad_truck | MPM, no cameras | 1.12 | 44.6 / 76.2 | 6.30 / 1.62 / 0.49 / 0 | 31678 | Same as above | Same as above | Same as above | 0 | 1863 MB |

- The table values are taken from the CSV (`docs/bench/site_granular_compare.csv`). RTF variation is not measured.
- `genesis_site` raises the MPM substeps with `mpm_substeps` to the lower limit that matches the grid (5 for grid 10). Even if `--granular-substeps 2` or `3` is given, it runs with 5. The raise is for safety, and it is **not raised silently**: if the given value is below the grid's lower limit, `SubstepsRaisedWarning` (`coaria.terrain.granular_profile.resolve_mpm_substeps`, once per run) reports the given value and the value used, and `mpm_substeps_requested` and `mpm_substeps_used` are kept in `particle_mode` of report.json (`run_dig.py` has the same two at the top level; the wheel loader raises it only for large particles). To really compare substeps 2 and 3, the grid density must be lowered (so that the lower limit becomes 2 or 3 or less) (not measured).
- "Physics" is the wall clock of `scene.step()` **averaged over all ticks** (including ticks where no particles are active; for the dump truck, particles are active only at t = 46.8 to 59.5 s, but in particle mode every tick is stepped). "Proxy body" is the time to give the pose and velocity (`ToolProxy.drive`). Particle patch management (reading, tests, ledger) is 0.31 to 0.58 ms/tick and is in `patch_ms_tick` in the CSV.
- "Center-of-mass shift" is how far the x center of mass of the whole ground height moved between before and after the run (from `height_initial.npy` and `height_final.npy`). It is a rough guide to the amount of pushed soil, not a calibrated metric.
- The excavator (backhoe) "contents" are the maximum during the swing (`swing_dump`) of each cycle: the T0 payload ledger + particles held by the bucket (privileged `GroundTruth`; not a policy input).
- The tracking error is the difference between the actual pose and the target pose of the proxy body (checked at 20 Hz). The count of values over 5 mm was 0 in every run.
- Ledger: in particle mode it is checked every control period, and errors (relative over 1e-9) were 0. The T0 rows compare the total amount at the start and end of the run (`volume_rel_error`).
- Comparison with asynchronous rendering: not done, because `run_site.py` has no asynchronous rendering.

![RTF and time per tick for cad_dozer, cad_backhoe and cad_truck](images/granular/site_granular_rtf.png)

*Figure 4: RTF per machine and variant (left) and the breakdown of wall clock per physics tick (10 ms) (right; from darkest: physics, proxy body, T0 terrain, patch management, rendering, other). One run each (the same runs as the table). With synchronous rendering for two cameras in the figure, the MPM RTF was 0.76 for the bulldozer, 0.70 for the excavator and 0.48 for the dump truck, and none reached 1. Without cameras, the bulldozer at 1.06 and the dump truck at 1.12 exceeded 1, and the excavator was 0.91. The excavator substeps 2 and 3 bars in the figure are runs with settings that the current code raises to substeps 5 (note above). The figure uses short names without `cad_` (dozer = cad_dozer, backhoe = cad_backhoe, truck = cad_truck).*

![Excavator bucket and dump truck bed contents](images/granular/site_granular_contents.png)

*Figure 5: Left: excavator bucket contents (m³) over time (T0 payload + particles held by the bucket). This is a run from before the excavator collision plates had their current shape. In it T0 is 0.156 to 0.201 m³ at the start of the swing and MPM 0.036 to 0.047 m³. With the current teeth plates MPM is 0.025 to 0.041 m³ (the table row). Right: dump truck bed contents. With T0 the bed is empty at about 53.5 s. With MPM it drops to 0.7 m³ by about 51 s, but almost nothing comes out after that. One run each; materials not calibrated.*

![Comparison with the bulldozer side camera](images/granular/site_frames_cad_dozer_side.jpg)

*Figure 6: cad_dozer side camera. Top T0, bottom MPM. Columns: during pushing (4.0 s, 7.0 s), blade raised (9.5 s), end (18.5 s). One run each (runs from before the cad_dozer moldboard proxy had its current shape). The windrow in the T0 row is the T0 height-field mesh (display). The grain pattern in the MPM row is the Genesis particles themselves; at 9.5 s a few particles remain behind the blade. The MPM pile at 18.5 s is the T0 height field after release, and it was pushed further than T0 (center-of-mass shift 5.83 m versus 4.55 m).*

![Comparison with the excavator closeup camera](images/granular/site_frames_cad_backhoe_closeup.jpg)

*Figure 7: cad_backhoe closeup camera. Digging (4.0 s), curl (6.5 s), swing (8.5 s) and dump (11.0 s) of the first cycle. One run each (runs from before the excavator collision plates had their current shape). At 4.0 s, the MPM pile is lower and wider than the T0 pile (it collapsed after being turned into particles). Little gets into the bucket, so the inside of the bucket is barely visible during the swing.*

![Comparison with the dump truck side camera](images/granular/site_frames_cad_truck_side.jpg)

*Figure 8: cad_truck side camera. During tipping (48, 51, 55 s) and after the bed is lowered and the truck starts driving (62 s). One run each. With MPM, particles flow out behind the bed and form a pile (the pile at 62 s is the T0 height field after release). It is smaller than the T0 pile because 0.76 m³ remained in the bed.*

![Comparison with the dump truck closeup camera](images/granular/site_frames_cad_truck_closeup.jpg)

*Figure 9: closeup camera at the same times as Figure 8. With MPM at 51 and 55 s, a pile of particles builds up at the rear end of the bed, and soil can be seen remaining in the bed even at 62 s. The gray surface in the bed in the T0 image at 48 s is the T0 payload display (drawn from the ledger, not particles).*

How to read (what can and cannot be said):

- **Speed**: with the same cameras, MPM did not reach RTF 1 for any machine (0.48 to 0.76). Most of the difference from T0 is MPM physics (6.3 to 9.1 ms/tick, substeps 5) and driving the proxy body (0.9 to 1.7 ms/tick). Rendering was shorter with MPM for the bulldozer and excavator (5.68 → 2.82, 7.12 → 2.29 ms/tick). The reason is not verified (estimated to be because the T0 surface inside the patch becomes almost flat and mesh updates decrease). The dump truck is heavy in rendering even with T0, at around 9 ms/tick. The project target RTF ≥ 1 is not a target in particle mode.
- **With the current teeth plates the excavator MPM holds 0.12 to 0.25 times T0** (contents at the start of the swing 0.030 / 0.041 / 0.025 m³ versus T0 0.156 / 0.166 / 0.201 m³, one run each). It is accepted as a showcase. Use T0 to evaluate work feasibility (how many m³ can be hauled). The cause is estimated to be the plate thickness (5 cm) and the coarse grid, but this has not been verified.
- **Dump truck**: with T0 the bed becomes empty, but with MPM 0.76 m³ (about 19% of the amount turned into particles) remained in the bed. In the images, the particle pile formed on the ground behind the bed seems to reach the rear end of the bed and block the outflow. The cause is not verified.
- **Bulldozer** (runs from before the moldboard proxy had its current shape): with MPM the windrow was also pushed, and at release the full amount (2.52 m³) went back to the ground cells. It was pushed further than with T0 (center-of-mass shift 5.83 m versus 4.55 m). It cannot be said which is correct (neither the material nor the reaction force is calibrated).
- **GPU memory**: the MPM maximum with cameras is 1.89 to 2.03 GB and T0 (GPU) is 1.82 to 1.83 GB (both including a baseline of 1.25 GB).
- The machine legs, tracks and body do not touch the particles, so they appear to pass through the particles (only the tool has a proxy body).
- The seam between particles and T0 (region edge), reproducibility (multiple measurements), RTF including ROS, material calibration, and checking the blade and tailgate dimensions against a real machine are not verified.

Reproduce (one run each; Genesis one run at a time):

```bash
CAM="--cameras side,closeup --res 640x360 --camera-hz 20 --render sync"
OUT=outputs/videos/site_granular/<machine>
run_site.py --machine <machine> --motion kinematic --granular-scene <scene> --grains 0 --device cpu $CAM --out $OUT --tag t0_cpu     # T0 (GPU: --device gpu --tag t0_gpu)
run_site.py --machine <machine> --motion kinematic --granular mpm --granular-scene <scene> --device gpu $CAM --out $OUT --tag mpm
run_site.py --machine <machine> --motion kinematic --granular mpm --granular-scene <scene> --device gpu --out $OUT --tag mpm_nocam
scripts/docs_figures/site_granular.py csv && scripts/docs_figures/site_granular.py
```

GPU memory and RSS were taken during the run with `nvidia-smi` (every second) and `/usr/bin/time -f %M` (not an output of `run_site.py`).

## 7. Hybrid: particles only for the dug soil, height field once it falls (experimental)

### 7.1 What it does

- The natural ground stays the T0 height field. **Only the amount cut by the tool (bucket)** is turned into MPM particles. The cut amount is subtracted from T0, and the same amount of particles is placed in the bucket, deepest first, with the tool velocity (`spawn: bucket`, default). The slots are a psize lattice inside the outline of the collision plates (§3.3), kept the plate thickness + psize/4 from every edge and side wall (`bucket_fill_lattice`), so no particle starts inside a plate; past the last slot, particles are placed at the cut position; for the backhoe buckets it is moved to the nearest point of that interior (`clamp_into_plates`: the T0 cut covers `profile_xz`, which on those buckets reaches over the pin bosses above the top plate). The amount is bounded by the bucket capacity, and for the backhoe buckets also by the volume the plate outline encloses (§3.3); the rest of the cut stays in T0 and is pushed ahead. There is also `spawn: cut`, which places them at the cut position, but the particles flowed out of the bucket mouth and almost nothing could be hauled (table below).
- When particles touch the T0 surface, they return one by one to the column below (20 Hz). Spilled soil becomes the ground height field.
- When the bucket leaves the region or gets near the ceiling, the particles in the bucket become the T0 payload. Dumping into the truck bed is the existing T0 loading.
- The `region` scheme (§1 to §6) turns **all** columns in the patch into particles. `cut` only turns the cut amount into particles, so there are fewer particles and the patch box can be larger.
- The ledger (T0 + payload + particles + bed) is checked every control period.

### 7.2 Per-machine config files

`configs/granular/*.yaml` (JSON when PyYAML is not available) sets how each machine uses particles.

| Key | Value | Meaning |
|---|---|---|
| `tool` | `t0` / `region` / `cut` | How the tool is handled. Stay T0, the whole patch as particles (§1 to §6), only the cut amount as particles (§7) |
| `spawn` | `bucket` / `cut` | Where `cut` places the particles |
| `bed` | `t0` / `unload` | Truck bed. Stay a height field, or particles only while dumping (the dump truck in §6) |

The lookup order is machine name (`loader`, `excavator`, `truck_a`, etc.) → type (`wheel_loader`, `excavator`, `dozer`, `dump_truck`) / alias → `default` → T0. Provided examples:

- `hybrid_dig.yaml`: wheel loader and excavator use `cut`, bulldozer T0, bed T0.
- `truck_unload.yaml`: only the dump truck bed uses `unload`.
- `region_first_version.json`: settings for the `region` scheme (§1 to §6).
- `fleet_loader_cut.yaml`: multiple machines with only the wheel loader on `cut` (the combination with the highest RTF, §7.4 and §7.5 below).
- `dozer_cut.yaml`, `dozer_cut_0.1.yaml`: bulldozer `cut` (§9).
- `fleet_region.yaml`, `fleet_region_0.1.yaml`: multi-machine `region` (§9).

```bash
scripts/run_dig.py  --device gpu --granular-scene small_pile --granular-config configs/granular/hybrid_dig.yaml
scripts/run_site.py --device gpu --machine cad_backhoe --motion kinematic --granular-config configs/granular/hybrid_dig.yaml
scripts/run_fleet.py --models cad --motion kinematic --device gpu --granular-config configs/granular/fleet_loader_cut.yaml
```

`run_dig.py` and `run_site.py` also have the flags `--granular-scheme cut --granular-spawn bucket`.

### 7.3 How it works with multiple machines (fleet)

- Machines with `tool: cut` share **one MPM box** (a Genesis scene has one MPM solver). The box is the smallest cuboid that encloses each region. By default, the excavator region covers the pile and the bed of truck A, and the loader region is around the dig face of the pile. With both machines on `cut`, the box is about 14 × 33 × 5.3 m.
- The truck bed stays a height field (only `bed: t0` in fleet). Particles that fall into a bed become that bed's payload.
- `scene_particles.SceneParticles` runs them, as for a single machine. Each tool has its own region, and starts and stops on its own. The particles that one tool holds, or that lie in its active `region` patch, stay when another tool stops.
- The tool proxy body is `gs.morphs.MeshSet` (a convex shape per plate) and has no rigid contact with the trucks, the ground or other proxy bodies.
- MPM substeps are increased automatically to match the grid (5 for grid 10, 10 for grid 20). When raised above the given value, `SubstepsRaisedWarning` is issued and `mpm_substeps_requested` / `mpm_substeps_used` are kept in `particle_mode` of report.json.
- Particles are GPU only. `bed: unload` is an error at startup. `tool: region` can also be used (§9).

### 7.4 Measurements (one run each, genesis-world 1.5.0, psize 0.05 m)

The two cameras of the cad_wl rows are side and closeup (synchronous rendering). The site excavator row is explained in the notes below the fleet table.

Wheel loader alone (`run_dig.py`, cad_wl, rows from [docs/bench/granular_cad_wl.csv](bench/granular_cad_wl.csv)) and the site excavator (`run_site.py`):

| Scene | Scheme | Max particles in bucket | Amount hauled | RTF |
|---|---|---|---|---|
| cad_wl, small_pile | `region` | 1.33 m³ | 1.208 m³ | 0.97 (two cameras), 1.49 (no cameras) |
| cad_wl, small_pile | `cut`, spawn cut | 1.12 m³ | **0.79 m³** (1.97 m³ back to the ground) | 0.89 (two cameras) |
| cad_wl, small_pile | `cut`, spawn bucket | 1.345 m³ | 1.345 m³, 2151 kg at t = 8 s | 0.97 (two cameras), 1.49 (no cameras) |
| cad_wl, face | `cut`, spawn bucket | 4.06 m³ | **4.03 m³** | 0.76 (two cameras) |
| cad_backhoe, small_pile (site) | `cut`, spawn bucket | 0.097 m³ (the plate outline volume 0.096 m³; T0 0.156 m³) | 0.093 / 0.096 / 0.094 m³ in the 3 cycles at the end of the swing, to the ground (no truck bed at the dump point) | 0.996 (two cameras, ego and side, rendering the default `deferred`) |

fleet (`run_fleet.py --models cad --motion kinematic`, excavator 2 cycles, loader 2 loading passes, truck payload from report.json. Rows with cameras use synchronous rendering. The "T0 only" rows have no rigid grain pool; to get the same condition with the current default, add `--grains 0`):

| Settings | Grid / substeps | Cameras | Truck A (excavator) | Truck B (loader) | Max proxy body tracking error | RTF |
|---|---|---|---|---|---|---|
| T0 only (equivalent to `--grains 0`) | — | none | 0.0632 m³ | 9.479 m³ | — | 2.79 |
| Loader only `cut` | 10 / 5 | none | (T0) | 9.456 m³ | 0.048 mm | 0.97 (§7.5) |
| Loader only `cut` | 20 / 10 | loader, ego_loader | (T0) | 9.426 m³ | 1.90 mm | 0.25 (T0 only with the same cameras 0.29, a separate run) |
| Excavator only `cut` | 10 / 5 | excavator, ego_excavator | **0.0180 m³** | (T0) | 0.019 mm | 0.26 |
| Excavator only `cut` | 20 / 10 | excavator, ego_excavator | **0.0336 m³** | (T0) | 0.019 mm | 0.27 |
| Both machines `cut` | 10 / 5 | none | 0.0180 m³ | 9.456 m³ | 0.048 mm | 0.89 (§7.5) |
| Both machines `cut` | 20 / 10 | none | 0.0336 m³ | 9.374 m³ | 0.87 mm | 0.38 (§7.5) |

- Fleet excavator-only `cut` was run 2 times; the payload amounts were the same both times (the same result on the GPU).
- `cut` reuses slots even with one machine. The CPIC normals of reused slots are reset to 0 (§7.5).
- Ledger errors were 0 in every run (max relative error 3.7e-15 or less), NaN 0, and `proxy_jumps` empty. The fleet GPU memory (nvidia-smi, including other processes) was 2.3 to 2.5 GB.
- Loader: during digging the particles in the bucket reached a maximum of 3.95 to 3.99 m³, turned into the T0 payload when the bucket left the pile, and the truck B payload was almost the same as T0 (99.4 to 99.8%).
- The cad_backhoe row of the first table uses the current teeth plates (`run_site.py --machine cad_backhoe --motion kinematic --granular mpm --granular-scene small_pile --granular-scheme cut --quality fast --cameras ego,side`, one run). The fleet "Excavator only `cut`" and "Both machines `cut`" rows are runs from before the excavator collision plates had their current shape.
- The rows of the fleet table are runs from before the loader's bucket plates had their present shape. All runs of this section are from before `isotropic` was the default of the slope relaxation (`--relaxation`).
- Excavator: from the end of digging to the start of the curl (t≈5.6 to 6.4 s), particles flow out of the bucket mouth (confirmed in the ego camera video of a separate run; the video of the table's runs is not checked). What reached truck A was 28 to 53% of T0. The demo motion is a showcase and is not tuned for particles. **Evaluate the fleet excavator hauled amount with T0.**
- The CPIC normal reset that keeps the proxy bodies from drifting with both machines on `cut` is in §7.5.
- Most of the time is MPM physics. Without cameras, the RTF with only the loader on `cut` was 0.97 (T0 only 2.79).

Not checked: reproducibility (RTF variation; the amounts were the same over 2 runs), how the seam between particles and T0 looks, material calibration, RTF including ROS, the effect of the initial velocity when placing particles (the tool velocity is given), and video of how the excavator spills in the table's runs.

### 7.5 Resetting CPIC normals when reusing slots

**Cause (Genesis 1.5.0 behavior)**: with CPIC, each particle keeps, per rigid geometry, the normal of "the side the particle last saw" (`MPMState.particles_cpic.rigid_normal`). It is updated only while the particle stays on the same side (`kernel_mpm_surface_to_particle` in `legacy_coupler.py`), and it is reset to 0 only at scene build. `set_particles_pos` only resets the deformation (F, C, Jp). The `cut` scheme reuses free slots, so when a slot that was earlier inside the excavator bucket is placed again in the loader bucket about 24 m away, the normal of the excavator plate remains. Then in p2g all surrounding cells are judged to be "on the other side of the excavator plate", and in g2p a collision with the excavator plate is registered with no distance limit (influence 1.0), and the reaction force acts on the excavator proxy body with an arm of about 24 m. This happens in fleet with both machines on `cut` when the loader holds many particles and uses slots that the excavator had used. It can be confirmed with a minimal reproduction (a GPU test) in which a slot placed on a free box is placed again 8 m away and the box starts to rotate.

**Fix**: when `GenesisParticlePatch` starts using a slot (`spawn`, `activate_from`, `warmup_begin`; only for MPM with CPIC), it sets the normals of that slot to 0 for all geometries and environments (`reset_cpic_normals`). A zero normal is treated like a slot that has never been used, and in the next substep it takes the normal of the side it is currently on. The fleet, site (`genesis_site`) and wheel loader backends use the same patch, so it applies to all of them. Because it depends on the shape of Genesis internal arrays, `tests/test_granular_cpic_reset_genesis.py` (GPU) also checks, with a control without the reset, that the phenomenon still occurs.

**Measurements (one run each, no cameras, `run_fleet.py --models cad --motion kinematic --device gpu --granular-config <config> --cycles 2 --passes 2 --seconds 60`)**:

| Settings | Grid / substeps | Truck A | Truck B | Max proxy body tracking error (both machines) | RTF |
|---|---|---|---|---|---|
| Both machines `cut` | 10 / 5 | 0.0180 m³ | 9.456 m³ | 0.048 mm | 0.89 |
| Both machines `cut` | 20 / 10 | 0.0336 m³ | 9.374 m³ | 0.87 mm | 0.38 |
| Loader only `cut` | 10 / 5 | (T0) 0.0632 m³ | 9.456 m³ | 0.048 mm | 0.97 |

- The rows of the table are runs from before the loader's bucket plates had their present shape. The "Both machines `cut`" rows are also from before the excavator collision plates had their present shape (§7.4). All runs of this section are from before `isotropic` was the default of the slope relaxation (`--relaxation`).
- In a diagnostic up to 5.4 s (same scene, every tick), the proxy body tracking error was 0.02 mm for the excavator and 0.05 mm (grid 10) / 0.87 mm (grid 20) for the loader.
- Ledger errors were 0 in every run, and `proxy_jumps` was empty.
- Both machines on `cut` can also be used with grid 20. Loader-only `cut` is the combination with the highest RTF.

Not checked: the excavator truck A amount is about 28 to 53% of T0, and the cause is unknown. Particles that pass through a thin plate within one substep also keep an old normal (this is by Genesis design and outside the scope of this reset).

## 8. Large particles (psize 0.2 and 0.3 m, experimental)

### 8.1 What changes

- `psize` can be not only an integer fraction of the T0 cell (0.1 m) but also **an integer multiple (0.2, 0.3 m)**. The default cell of the fleet is 0.2 m, so psize 0.3 needs `--cell 0.1` there. Odd values such as 0.15 or 0.25 are errors at startup (`lattice_ratio`).
- One particle covers k×k cells (k = psize / cell size). T0 → particles places floor(V / psize³) particles per k×k block (aligned with the grid), and particles → T0 distributes each particle over the cells it covers by area overlap (so a single cell does not get a 0.8 to 2.7 m column).
- The amount cut in one tick may not reach one particle (0.008 m³ at 0.2 m). That remainder is returned to the cut cell and cut again in the next tick. It is not pushed forward and lost, and the ledger is exact every tick. The cut amount and the cutting force in the telemetry are net values with the returned amount subtracted.
- Automatic values (for psize 0.1 or smaller, the same as before):

| psize | MPM grid (per meter) | Particle limit (same, about 4.1 m³) | Hold test tolerance |
|---|---|---|---|
| 0.05 | 10 | 32768 | 0.05 m |
| 0.2 | 2.5 | 512 | 0.05 m |
| 0.3 | 1.67 | 152 | 0.05 m |

- Settings where one grid cell is smaller than a particle (psize × grid density > 1) are errors for large particles. MPM substeps are increased to match the grid only for large particles (the wheel loader with psize 0.05 stays at 2 as before).
- **The excavator (cad_backhoe, bucket inner width 0.36 m) cannot use particles of 0.2 m or larger**. Specifying particles for a tool where three particles do not fit side by side is an error at startup, with guidance to use `tool: t0` (it does not silently switch to T0).

Config files: `configs/granular/coarse_0.2.yaml`, `coarse_0.3.yaml` (only the wheel loader on `cut`), `fleet_loader_cut_coarse.yaml` (fleet, 0.2 m, only the loader on `cut`).

```bash
scripts/run_dig.py   --device gpu --granular-scene small_pile --granular-config configs/granular/coarse_0.2.yaml
scripts/run_fleet.py --models cad --motion kinematic --device gpu --granular-config configs/granular/fleet_loader_cut_coarse.yaml
```

### 8.2 Measurements (one run each, genesis-world 1.5.0)

The particle rows are values with the CPIC normal reset (§7.5). The T0-only rows have no particles, so the reset does not apply.

Wheel loader alone (`run_dig.py`, cad_wl, small_pile, `cut`, spawn bucket, cameras side and closeup, synchronous rendering, 15 s; rows `psize*_15s` in [docs/bench/granular_cad_wl.csv](bench/granular_cad_wl.csv)):

| psize | Grid | Particles created | Max particles in bucket | To payload | To ground | RTF |
|---|---|---|---|---|---|---|
| 0.05 | 10 | 10756 | 1.345 m³ | 1.345 m³ | 0 | 0.98 |
| 0.2 | 2.5 | 170 | 1.360 m³ | 1.360 m³ | 0 | 1.11 |
| 0.3 | 1.67 | 49 | 1.323 m³ | 1.323 m³ | 0 | 1.15 |

The cad_wl runs behind the images (rendering `deferred`) are in the note below.

fleet (`run_fleet.py --models cad --motion kinematic`, the default 6 cycles and 2 loading passes, cameras loader and ego_loader (synchronous rendering), 96 s, particles for the loader only). The "T0 only" row has no rigid grain pool; to get the same condition with the current default, add `--grains 0`. In the particle rows the pool is set to 0 automatically:

| Settings | Grid / substeps | Particles created | Max particles in bucket | Truck B | Max proxy body tracking error | RTF |
|---|---|---|---|---|---|---|
| T0 only (equivalent to `--grains 0`) | — | — | — | 8.470 m³ | — | 0.30 |
| psize 0.05 | 10 / 5 | 67422 | 3.99 m³ | 8.456 m³ | 0.048 mm | 0.25 |
| psize 0.2 | 2.5 / 5 | 968 | 3.98 m³ | 8.464 m³ | 0.15 mm | 0.26 |
| psize 0.3 | 1.67 / 5 | 286 | 3.97 m³ | 8.463 m³ | 0.065 mm | 0.26 |

- The rows of the fleet table are runs from before the loader's bucket plates had their present shape. The cell size of their terrain is not in the record. All runs of this section are from before `isotropic` was the default of the slope relaxation (`--relaxation`).
- Ledger errors were 0 in all runs (max relative error 1.3e-15). The proxy body tracking error was 0.15 mm or less, and `proxy_jumps` was empty. GPU memory 2.1 to 2.2 GB (`gpu_mem_mb` in report.json; the per-second maximum from nvidia-smi was 2.4 to 2.5 GB).
- Alone (cad_wl, table above: 170 and 49; note below: 169 and 49), the particle count is below the limit and slots are not reused. In fleet they are reused (968 and 286 particles created, limits 512 and 152).
- With large particles the particle count drops to 1/70 to 1/230, but the fleet RTF does not change (most of the time is rendering and the rigid bodies of the machines and trucks).
- Large particles spill little from the bucket (cad_wl: to the ground 0 at both 0.2 and 0.3 m in the table above; 0 and 0.081 m³ in the image runs of the note below). One particle is 8 to 27 L, so the fine detail of how soil spills and flows is lost.

- **Images (cad_wl, one run each, runs from before the cad_wl bucket plates were put on the inner outline)**: the two images below were run with cad_wl (`--plant cad`, both the current defaults) with the settings (small_pile, `coarse_0.2.yaml` / `coarse_0.3.yaml`, cameras side and closeup, 15 s) (genesis-world 1.5.0). Values from report.json: 169 particles created (0.2 m, limit 512) and 49 (0.3 m, limit 152), max particles in bucket 1.352 m³ and 1.323 m³, to payload 1.352 m³ and 1.242 m³, to ground 0 and 0.081 m³, loss 0, max ledger relative error 6.9e-16. RTF is 1.00 and 1.12 (rendering is the current default `deferred`). The tiles are made by `scripts/docs_figures/granular.py coarse_sheet` and show 6 frames from t = 2 to 12 s of the closeup video (output in `outputs/docs_shots/granular_coarse_p<psize>/`, not committed). The spheres in the bucket at t = 4 and 6 s are particles; the surface in the bucket after release (t = 8 s and later) is the T0 payload display.

![Large particles 0.2 m (cad_wl, closeup, t = 2 to 12 s)](images/granular/coarse_cad_wl_closeup_p0.2.jpg)
![Large particles 0.3 m (cad_wl, closeup, t = 2 to 12 s)](images/granular/coarse_cad_wl_closeup_p0.3.jpg)

Not checked: reproducibility (one run each), the accuracy of tool coupling on coarse grids (0.4, 0.6 m), material calibration, and large particles for cad_dozer and the cad_truck bed (CPU tests only; with the `region` scheme the remainder smaller than one block stays in T0, so only about 69% of the bulldozer windrow becomes particles at 0.2 m and about 50% at 0.3 m).

## 9. Bulldozer `cut` and fleet `region` (experimental)

### 9.1 Bulldozer (cad_dozer) `cut`

- The ground stays T0. While the cutting edge is in the small_windrow region, the T0 in **a strip in front of the blade** (up to 1.5 m ahead of the cutting edge, blade width + 0.1 m, above the cutting-edge height) is turned into particles in place (`BladeFeeder`). Particles that the blade is pushing stay particles; particles left behind (the pile after the blade is raised, spill from the ends) return to T0 one by one when they touch T0.
- Unlike the bucket `cut` (§7), the amount T0 cuts is not turned directly into particles. The T0 outline of the blade is behind the front face of the moldboard, and particles placed there would remain behind the blade.
- The ledger is exact every tick (`dynamic_volume` = active particles × psize³).

```bash
scripts/run_site.py --machine cad_dozer --motion kinematic --granular-config configs/granular/dozer_cut.yaml --device gpu --cameras ego,side --render sync
scripts/run_site.py --machine cad_dozer --motion kinematic --granular-config configs/granular/dozer_cut_0.1.yaml --device gpu --cameras ego,side --render sync   # 0.1 m
```

Measurements (one run each, genesis-world 1.5.0, cameras ego and side 640×360 at 20 Hz with synchronous rendering, `--seconds 40`, the scene ends at 19.45 s):

| psize | Amount turned into particles (count) | Max in front of the blade | Amount returned to the ground | Center-of-mass shift | Ledger errors | Max tracking error | RTF | Physics ms/tick | GPU memory |
|---|---|---|---|---|---|---|---|---|---|
| 0.05 | 2.613 m³ (20,903) | 2.54 m³ | 2.613 m³ (0 outside the domain) | 5.82 m | 0 (390 checks, 6.9e-16) | 0.22 mm / 0.020° | 0.61 | 6.9 | 1591 MB |
| 0.1 (grid 5, limit 4096) | 2.564 m³ (2,564) | 2.56 m³ | 2.564 m³ (0 outside the domain) | 5.87 m | 0 (390 checks, 1.0e-15) | 0.26 mm / 0.022° | 0.79 | 5.6 | 1533 MB |

- The center-of-mass shift (how far the x center of mass of the whole ground height moved between before and after, §6.2) is almost the same as the 5.83 m of `region`; T0 is 4.55 m. Both particle runs are from before the moldboard proxy had its current shape.
- Images (ego, side): the windrow turns into particles from the front, a pile of particles forms in front of the blade and is pushed, and when the blade is raised and backs off, the pile returns to a T0 pile. Thin T0 streaks (spilled particles that returned) remain outside the blade ends.
- For 0.05 m the same command was run twice and gave the same amounts. RTF variation is not measured. At 0.1 m, the total remainder that did not become particles (returned to the cut cells) is 0.040 m³ (0.005 m³ at 0.05 m).
- GPU memory is `gpu_mem_mb` in report.json (nvidia-smi after build, including other processes).
- The table is from runs before the moldboard proxy had its current shape. With the current proxy (§6.1; the same config files and cameras with `--quality fast`, rendering the default `deferred`, one run each): 0.05 m, 2.594 m³ turned into particles (20,748, on 73 terrain ticks), at most 2.56 m³ in front of the blade, ledger 0 errors, RTF 0.887 with the ego and side cameras; 0.1 m, 2.564 m³ (same as the table). The pile in front of the blade stays particles while the blade is raised and turns back into T0 while the blade backs off (from about 12.65 s). The band of pushed particles reaches under the whole blade (§6.1). The center-of-mass shift is not measured.

### 9.2 fleet `region`

- With `tool: region`, when the cutting edge of the loader or excavator enters its own patch, the T0 columns in the patch are turned into particles at rest. When the cutting edge leaves, the particles in the bucket go to that machine's T0 payload and the other particles in the patch go to the cells below (the same as `region` for the wheel loader alone). It can share one MPM box with the `cut` machines.
- Patches (`genesis_fleet.default_region_patch`): for the loader, the dig face of the pile (width covering the 3 dig lines, depth reduced to fit the limit); for the excavator, the dig range. They fit within the particle limit divided equally by the number of `region` machines, and end at the edges of terrain cells. Inside the patch the excavator stops the T0 bucket (the same as in `run_site.py`).
- `particle_mode.scheme` in report.json is `region` (per machine in `schemes`).

```bash
scripts/run_fleet.py --models cad --motion kinematic --device gpu --granular-config configs/granular/fleet_region.yaml \
    --cameras overview,ego_excavator,ego_loader,ego_truck_b --stream-video --render sync
```

Measurements (one run, genesis-world 1.5.0, the command above, four cameras 640×360 at 20 Hz with synchronous rendering, the default 6 cycles and 2 loading passes, 106.75 s):

| Item | Loader | Excavator |
|---|---|---|
| Patch | x 8.2 to 10.0, y −26.8 to −21.2 | x 1.0 to 5.0, y ±1.2 |
| Activations | 2 (28,478 and 17,901 particles) | 7 (28,966 to 30,181 particles each) |
| To bucket payload at release | 1.101 / 0.215 m³ | 0 to 0.010 m³ (at most 0.058 m³ in the bucket before release) |
| Truck payload | B 8.132 m³ (1.870 m³ more went over the bed walls) | A 0.031 m³ |

- Ledger errors 0 (2135 checks, max relative error 3.5e-16), NaN and outside the domain 0, max proxy body tracking error 0.23 mm. RTF 0.35 (four cameras, `--stream-video`), GPU memory 2411 MB (report.json). Of the 31.8 m³ total turned into particles, 28.7 m³ went back to the ground.
- Loader: when the cutting edge enters the patch, the dig face turns into particles and particles enter in front of the bucket. Beyond a depth of 1.5 m it is released and digging continues with T0 (the same as face for the loader alone). After release, a vertical T0 wall remains at the patch edge (checked in images).
- Excavator: the particles in the patch collapse and the dig face spreads out flat, and almost nothing gets into the bucket. **Use T0 to evaluate the fleet excavator hauled amount** (same as §7.4).

- The truck payload is sensitive to small differences: in the dynamic motion model, ten runs with the loader starting up to 5 mm away put 4.8 to 7.4 m³ in truck B (mean 5.6).

Not checked: material calibration, RTF including ROS.
