# Adding soil and crushed-stone materials

English | [日本語](materials.ja.md)

Audience: people who add materials such as soil, sand, crushed stone, or blasted rock to COARIA.

All current material values are assumed. They are not values measured on real material.

## Contents

<!-- toc:start -->
- [1. Material definition (`Material` in `terrain/heightfield.py`)](#1-material-definition-material-in-terrainheightfieldpy)
- [2. How to add one](#2-how-to-add-one)
  - [2.1 Materials for permanent use](#21-materials-for-permanent-use)
  - [2.2 Materials for experiments only](#22-materials-for-experiments-only)
- [3. How it affects the T0 terrain](#3-how-it-affects-the-t0-terrain)
  - [3.1 What T0 cannot represent](#31-what-t0-cannot-represent)
- [4. Rigid grain pool (default for all materials)](#4-rigid-grain-pool-default-for-all-materials)
- [5. How to check](#5-how-to-check)
  - [5.1 NumPy-only tests (no Genesis needed)](#51-numpy-only-tests-no-genesis-needed)
  - [5.2 Checking in Genesis](#52-checking-in-genesis)
  - [5.3 What to measure when comparing with real material](#53-what-to-measure-when-comparing-with-real-material)
<!-- toc:end -->

---

## 1. Material definition (`Material` in `terrain/heightfield.py`)

| Field | Unit | Meaning | Default |
|---|---|---|---|
| `name` | — | Name. Backends look it up by this name (`MATERIALS[cfg.material]`) | — |
| `density` | kg/m³ | Bulk density in the loosened state | — |
| `repose_angle_deg` | deg | Angle of repose | — |
| `cut_resistance` | N/m² | Cutting resistance (per blade width × cutting depth) | — |
| `fill_resistance` | N/m³ | Resistance per amount held in the bucket | — |
| `color` | RGB 0–1 | Display color | (0.55, 0.42, 0.3) |
| `display_stone_diameter` | m | (min, max). **Display-only stones** on the surface and in the payload (unrelated to the rigid pool) | `None` |
| `porosity` | — | Packing porosity. Only its range is checked; it does not affect the motion. The volume of a rigid grain comes from the `porosity` of `grain` (chapter 4) | 0.4 |
| `grain` | — | `GrainSpec` of the rigid grain pool (chapter 4). `None` means no pool (T0 only) | `None` |
| `firm` | — | `FirmSoil`: the soil before it is dug (`swell`, `angle_deg`, `cohesion`; [algorithms.md](../algorithms.md) §1.12). `None` means piles are always loose. Only `soil` has it | `None` |
| `strength` | — | `SoilStrength`: friction angles and cohesion for the digging resistance `wedge` and the load of a tipped bed (chapter 3). `None`: derived from the angle of repose | `None` |
| `grip` | — | `GripValues`: friction of tires and tracks for `--ground-grip soil` (chapter 3). `None`: the option is refused for this material | `None` |

Current materials:

| Name | Density | Angle of repose | Cutting resistance | Fill resistance | Display-only stones | Rigid grains (`grain`) |
|---|---|---|---|---|---|---|
| `soil` | 1600 | 34° | 40e3 | 8e3 | None | Soil clods 6–12 cm, cohesion 4000 Pa, bond damping rate 10 1/s |
| `crushed_stone` | 1700 | 40° | 70e3 | 12e3 | None | Angular grains 6–10 cm, dry grains |
| `coarse_rock` | 1750 | 42° | 110e3 | 15e3 | Diameter 0.10–0.20 m | Rocks 10–20 cm (ρ 2650) |

---

## 2. How to add one

### 2.1 Materials for permanent use

Add it to `MATERIALS` in `terrain/heightfield.py`.

```python
MATERIALS: dict[str, Material] = {
    ...
    # 20-40 mm crushed stone (illustrative values, not measured)
    "gravel_20_40": Material("gravel_20_40", 1650.0, 38.0, 60e3, 10e3, (0.50, 0.50, 0.48),
                             grain=GrainSpec((0.06, 0.10), porosity=0.4, friction=0.9)),
}
```

- Without `grain`, no rigid grain pool is created for that material (T0 only, chapter 4).

- It can be used with `--material` in every script (`run_dig.py`, `run_truck_loading.py`, `run_site.py`, `run_fleet.py`).
- Write the basis of the values (measurement, literature, assumed) in a comment.

### 2.2 Materials for experiments only

Use `coaria.terrain.protocol.register_material`. After checking the value ranges, add the material to `MATERIALS`.

```python
from coaria.terrain.heightfield import Material
from coaria.terrain.protocol import register_material

register_material(Material("wet_soil", 1800.0, 30.0, 50e3, 9e3, (0.35, 0.27, 0.2)))
```

- If the same name already exists, a `ValueError` is raised (to override, use `replace=True`).
- **It is valid only within the same process.** The worker for asynchronous rendering (`render_mode="async"` of `GenesisWLConfig`; in the scripts, `--render async` of `run_dig.py` and `run_truck_loading.py`) is a separate process and looks the name up again, so it does not find it. Use it without rendering, or with synchronous rendering.
- `validate_material` checks only the ranges the code can handle (density > 0, angle of repose 0 to 80°, resistance ≥ 0, porosity 0 to 1, color 0 to 1, order of rock diameters, ranges of `grain` (diameter ≥ 0.06 m, cohesion and viscosity ≥ 0, and so on)). It does not check whether the values are correct.

---

## 3. How it affects the T0 terrain

The T0 terrain turns the height field into a volume ledger. The unit of the ledger is bulk volume (m³). Mass is obtained by multiplying the volume by `density`.

| Field | Where it is used | Effect |
|---|---|---|
| `density` | `payload_mass`, reaction force (payload weight, passive earth pressure), reporting of the truck's loaded mass | The volume does not change. Weight and forces change |
| `repose_angle_deg` | `relax` / `relax_local` (upper limit of the height difference to a neighboring cell = tan(angle of repose) × cell width), `_push_ahead` (slope of soil pushed forward), `bucket_capacity` and `fill_polygon` (height of the heaped load), passive earth pressure coefficient Kp = (1 + sinφ) / (1 − sinφ) | Changes the shape of piles, the amount the bucket holds, and the resistance when pushing in |
| `cut_resistance` | `_reaction` | Cutting force = `cut_resistance` × width × cutting depth (0.1 s low-pass filter) |
| `fill_resistance` | `_reaction` | During cutting, payload amount × `fill_resistance` is added |
| `color` | Display of terrain, payload, and rocks (`rendering.shading.terrain_colors` and so on) | Appearance only |
| `display_stone_diameter` | `backends/wl_visuals.py` (display-only stones on the surface and in the payload, roughness of the payload surface) | Appearance only |
| `strength` | Digging resistance `wedge`, sliding of the load of a tipped bed (`terrain/bed_flow.py`) | Size of the resistance; tilt at which the load starts to slide, and its speed. `None`: derived from the angle of repose |
| `firm` | Firm soil: piles (`--pile-soil firm`), ground (`--dig-area`) | Swell when dug, steepest face, cohesion for the resistance `wedge` |
| `grip` | `--ground-grip soil` (`terrain/grip.py`) | Friction of tires and tracks on firm ground and on loose soil (`GripValues`). `None`: the option is refused for this material |
| `grain` | `GrainPool` in `backends/parts/grain_pool.py` (chapter 4) | Whether a rigid grain pool is created; grain shape, size, density, friction, cohesion; volume of one grain |

- The passive earth pressure uses the angle of repose in place of the internal friction angle. The model `simple` contains no cohesion. The model `wedge` uses the friction angles and the cohesion of `strength`, and in firm soil the cohesion of `firm`. The bonds between rigid grains are separate (chapter 4).
- The backend caps the reaction force (`GenesisWLConfig.max_terrain_force`, default 250 kN, assumed).
- The tool-side settings (`heap_factor`, `side_spill_cost`, `mode` of `BucketGeometry`) also affect how a material appears. There is no mechanism to change tool values per material.

We compared, for three materials, how the difference in angle of repose affects the pile shape and the amount the bucket holds.

![Cross-section of the relaxed pile and bucket capacity, per material](../images/extending/materials_effect.png)

*Computed with NumPy only (not a simulation). Top: cross-sections of a steep cone of the same volume, collapsed with `relax` until it stops, per material. The larger the angle of repose, the higher the pile remains. Bottom: `bucket_capacity` of the cad_wl bucket in the carry pose (boom 0.35 rad, boom + bucket 0.8 rad). The gray part (struck) is the same for all materials; only the heaped part changes with the angle of repose. How it was made: `scripts/docs_figures/extending.py` (`fig_materials`).*

### 3.1 What T0 cannot represent

- Slopes held by cohesion, water content, compaction. The ledger uses only one bulk density, that of loose soil; firm soil counts as more of it (`FirmSoil.swell`).
- Only one material per terrain (`HeightfieldTerrain.material`). Mixing and layering of materials are not handled.
- The truck-bed payload (`VesselLoad`) also uses the same material as the terrain.
- Overhangs, cavities, interlocking of grains (the height field is 2.5-dimensional).

---

## 4. Rigid grain pool (default for all materials)

For materials that have `Material.grain` (`GrainSpec`), the wheel-loader backend (`backends/genesis_wl.py`) creates a rigid grain pool by default. Multi-machine (`genesis_fleet`, `FleetConfig.grain_pool=None`) also creates one by default, shared by the two tools. The site scene (`genesis_site`: cad_backhoe, cad_backhoe20, cad_dozer, cad_truck) creates one when the pool size is given: `run_site.py --grains` defaults to auto (60), while the library default `SiteConfig.grain_pool` is 0. **Materials registered without `grain` have no pool** (setting `grain_pool` to a positive number raises a `ValueError`).

`GrainSpec` (`terrain/heightfield.py`; checked by `terrain/protocol.validate_grain`):

| Field | Unit | Meaning | Default |
|---|---|---|---|
| `diameter` | m | (min, max). The radius is uniform in this range. The minimum is at least 0.06 (to keep grains from slipping through the 5 cm bucket plates) | — |
| `porosity` | — | Packing porosity of the bulk material a grain stands for (the voids between particles, not inside the grain). Ledger bulk volume of one grain = convex-hull volume / (1 − porosity). Soil clods use 0, because a clod already is bulk soil | 0.0 |
| `friction` | — | Friction coefficient of the Genesis rigid body | 0.9 |
| `shape` | — | `angular` (angular grains, rocks) or `clod` (round soil clods) | `angular` |
| `rho` | kg/m³ | Rigid-body density. `None` means bulk density / (1 − porosity) (rigid-body mass = ledger mass) | `None` |
| `legacy_shape_factor` | — | Solid volume = f × sphere volume (used by coarse_rock with f = 0.55) | `None` |
| `cohesion` | Pa | Cohesion between grains (bond strength / equivalent contact area π R*²). 0 means dry grains | 0.0 |
| `cohesion_range` | m | Gap at which the bond decreases to 0 (0 < range ≤ minimum diameter) | 0.02 |
| `viscous_damping` | 1/s | Damping rate of the relative velocity and relative angular velocity of bonded grains (viscosity) | 0.0 |

- Genesis rigid bodies have no cohesion or grain-grain viscous damping, so `terrain/grain_cohesion.py:cohesion_forces` computes the forces and they are applied as external forces on every physics tick (the equations are in [terrain_materials.md §4](../terrain_materials.md#4-rigid-grain-pool-t1-default-for-all-materials)). The soil values were chosen by appearance and are not calibrated.
- Genesis 1.5.0 rigid bodies have no restitution coefficient between rigid bodies, and rolling friction is a switch for the whole scene (it also affects the wheels), so neither is a field.

| Setting (`GenesisWLConfig`) | Default | Meaning |
|---|---|---|
| `grain_pool` | `None` | `None` = 60 if `grain` exists (0 in particle mode), 0 = T0 only (opt-out), N = N grains |
| `grain_cohesion` | 1.0 | Scale factor for the grain bonds of `GrainSpec` (cohesion and viscous damping). 0 means dry grains |
| `grain_spawn_rate` | 60 grains/s | Maximum rate of grains spawned from cutting |
| `grain_cut_fraction` | 0.5 | Maximum fraction of the cut volume turned into grains |
| `grain_settle_time` | 0.8 s | Grains that stay in the bucket for this time are returned to the payload |
| `grain_bucket_max` | 12 | When this many rigid grains are in the bucket, no grains are spawned from cutting |
| `hide_parked_grains` | True | Do not render parked grains (display only) |

Deprecated aliases: `rock_pool` / `rock_*` / `hide_parked_rocks` and `--rocks` (accepted with a warning). The same fields are in `SiteConfig` and `FleetConfig`. Deprecated alias of `Material.display_stone_diameter`: `rock_diameter` (accepted with a warning).

- The shapes are six kinds of convex meshes (`scene_assets.grain_mesh`).
- The volume is put on the ledger through `terrain.dynamic_volume`.
  - Spawn from cutting: `cut_sink` turns part of the cut volume into grains.
  - Spawn from spillage: `spill_sink`, up to four per tick.
  - Return: grains that touched the ground, stopped, fell, or exceeded 12 seconds go to the height field (to the bed payload if inside a truck bed); grains that stayed in the bucket for `grain_settle_time` (or settled grains) go to the payload.
- When the pool has no free grains, T0 handles the part that did not become grains as it is (it does not disappear).
- Grains are "representatives for appearance and physics". Most of the payload comes from the ledger.
- Materials registered with `register_material` are not visible from the process of the asynchronous rendering worker (`--render async` of `run_dig.py` and `run_truck_loading.py`) (limitation).
- For the relation between grain count and speed, see the measurements in [realtime_performance.md](../realtime_performance.md) (measurements under specific conditions). If you change the number or size of grains, measure again.

---

## 5. How to check

### 5.1 NumPy-only tests (no Genesis needed)

`tests/test_extension_points.py::test_registered_material_conserves_volume_and_relaxes_to_its_repose_angle` is the model to follow.

1. Volume conservation: build a pile, dig with the bucket and dump, `ledger_errors(t, v0) == []`.
2. No negative volume: the same function checks `height >= base`.
3. Angle of repose: put a column on one cell and repeat `relax`; the height difference to the neighbors becomes at most tan(angle of repose) × cell width × 1.6 (tolerance that allows for grid error).
4. Pushing: adding the name to the `parametrize` of `tests/test_terrain_t0.py::test_pushing_into_pile_does_not_grow_columns` checks that columns do not grow when a full bucket pushes into a pile.

```bash
PYTHONPATH=src python -m pytest -q tests/test_extension_points.py tests/test_terrain_t0.py
```

### 5.2 Checking in Genesis

```bash
PYTHONPATH=src python scripts/run_dig.py --machine cad_wl --material gravel_20_40 --cameras side
```

- In `outputs/dig/<machine>_<material>/report.json`, look at `max_load_kg` (maximum payload), `volume_rel_error` (volume conservation error), and `rtf`. The time series is in `log.csv` (`payload_kg`, `capacity_m3`, `terrain_force_N`, and so on).
- For materials that use the grain pool, also look at `grain_stats` and `active_rocks` in `log.csv`.

### 5.3 What to measure when comparing with real material

| Item | Example measurement method | Value to fit |
|---|---|---|
| Bulk density in the loosened state | Fill a container and weigh it (for example, the method of the unit-weight test for aggregates) | `density` |
| Angle of repose | Measure the slope of a stockpile, or build a pile by pouring from a funnel | `repose_angle_deg` |
| Grain size distribution | Sieving | `grain.diameter`, `display_stone_diameter` (display-only stones) |
| Porosity | From solid density and bulk density | `grain.porosity` |
| Load per pass | Truck scale, wheel-loader payload scale | Compare with the bucket capacity and the heaped-load results |
| Digging resistance | Logs of real-machine cylinder pressure and blade position and depth (P8) | `cut_resistance`, `fill_resistance` |
| Water content | Mass before and after drying | Not part of the current model. Only record it |

- Record measured values together with the date, location, and method.
- Keeping a range rather than a single value lets you use it for domain randomization (roadmap "Research").
- Do not send real-machine data or site data outside (CLAUDE.md).
