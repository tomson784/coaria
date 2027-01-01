# How soil, crushed stone and rock are simulated (with screenshots)

English | [日本語](terrain_materials.ja.md)

This document explains how digging, hauling and loading of stockpiled material (soil, crushed stone, rock) are computed behind the screen. It shows, with screenshots and code locations, which parts of what you see are physics, which parts are COARIA's own simple models, and which parts are display only.

- Scope: all explanations were written by reading the code (`file:function`). Existing documents ([algorithms.md](algorithms.md), [architecture.md](architecture.md)) were consulted, but where they disagree the code takes priority.
- Unless stated otherwise, numbers are code defaults. Many values are **provisional** (not checked against a real machine or experiments).
- Performance numbers were not measured for this document. When existing measurements ([realtime_performance.md](realtime_performance.md)) are quoted, the conditions are given and they are marked as "measured values".
- Text in the figures is in English.
- Each figure caption states **what it shows** (Genesis physics / COARIA model / display only) and how it was made (command, one run). How to remake them is in [§11](#11-how-the-figures-are-made).

Symbols: $\Delta$ is the cell edge (default 0.1 m), $A=\Delta^2$ is the cell area, $\varphi$ is the angle of repose, $\rho$ is the loose bulk density, $W$ is the tool (bucket, blade) width, $g = 9.81\ \mathrm{m/s^2}$.

## Contents

<!-- toc:start -->
- [0. Summary: representation by grain size](#0-summary-representation-by-grain-size)
- [1. Materials and grain size](#1-materials-and-grain-size)
- [2. Height field (T0)](#2-height-field-t0)
  - [2.1 Grid](#21-grid)
  - [2.2 Volume ledger](#22-volume-ledger)
  - [2.3 Cutting (`HeightfieldTerrain.interact`)](#23-cutting-heightfieldterraininteract)
  - [2.4 Capacity and tool modes (`bucket_capacity`, `_driving_into_opening`)](#24-capacity-and-tool-modes-bucket_capacity-_driving_into_opening)
  - [2.5 Pushing (`_push_ahead`)](#25-pushing-_push_ahead)
  - [2.6 Spilling (second half of `interact`)](#26-spilling-second-half-of-interact)
  - [2.7 Angle-of-repose relaxation (`relax`, `relax_local`)](#27-angle-of-repose-relaxation-relax-relax_local)
  - [2.8 Reaction force (`_reaction`)](#28-reaction-force-_reaction)
- [3. Coupling with Genesis (what is a collider)](#3-coupling-with-genesis-what-is-a-collider)
- [4. Rigid grain pool (T1, default for all materials)](#4-rigid-grain-pool-t1-default-for-all-materials)
- [5. Belt conveyor](#5-belt-conveyor)
- [6. Dump truck beds](#6-dump-truck-beds)
- [7. Rendering](#7-rendering)
- [8. Rates and cost](#8-rates-and-cost)
- [9. What is not computed, and limits](#9-what-is-not-computed-and-limits)
- [10. Code locations](#10-code-locations)
- [11. How the figures are made](#11-how-the-figures-are-made)
<!-- toc:end -->

---

## 0. Summary: representation by grain size

The material is not computed as "a collection of grains". Its representation is split into the following three layers plus a small height field for truck beds.

| Layer | What it is | What it computes | Physics engine | Ledger (volume conservation) | Code |
|---|---|---|---|---|---|
| **T0 height field** | One height per cell of a 0.1 m grid | Cutting, loading, pushing, spilling, angle-of-repose relaxation, simple reaction force | Not used (NumPy only) | **The single owner** | `terrain/heightfield.py:HeightfieldTerrain` |
| **T1 rigid grain pool** (default for genesis_wl, fleet and run_site.py) | Convex-polyhedron rigid bodies (up to 60). Soil clods for soil, angular grains for crushed stone, rocks for coarse rock | Falling, rolling, contact between grains / with the bucket / with the ground. For soil, cohesion and viscosity between grains (applied by COARIA as forces) | **Genesis rigid bodies** | Holds volume in `dynamic_volume` only while airborne | `backends/parts/grain_pool.py:GrainPool`, `terrain/grain_cohesion.py` |
| **Display only** | Rocks on the ground surface and in the load, rocks on the conveyor and in the falling stream, background piles, quarry walls (in fleet, a separate height field of the walls and floor becomes the ground for collision, see below) | None (appearance only) | Not used (debug mesh) | Not involved | `backends/wl_visuals.py`, `backends/parts/conveyor.py:ConveyorFlow`, `backends/scene_assets.py` |
| Bed payload | A small T0 height field in the bed frame | Loading, relaxation, tipping | Not used (in fleet it is reflected in the truck mass) | A ledger separate from the ground | `terrain/vessel.py:VesselLoad` |

**The rigid grain pool is the default for all materials that have `Material.grain` (`GrainSpec`) (soil, crushed_stone, coarse_rock)** (`GenesisWLConfig.grain_pool=None` → 60, `grain_pool=0` / `--grains 0` for T0 only; automatically 0 in particle mode `--granular mpm|pbd`). When there is a pool, the bucket is made hollow (plates) so that grains can get in. **The display stones on the ground surface and in the load are separate, and only for materials with `display_stone_diameter` (coarse_rock)** (`wl_visuals.py:WLVisuals.rocky`). Rigid grains are created by the wheel loader Genesis backend (`genesis_wl`) and by the multi-machine `genesis_fleet.py` (`FleetConfig.grain_pool`, `run_fleet.py --grains`; the two tools share one pool). The excavator (also called backhoe), dozer and dump truck of `genesis_site.py` also have a pool: `run_site.py --grains` defaults to auto (60), while the library default `SiteConfig.grain_pool` is 0 (§4). `MachineScene` (`run_scene.py`) has a pool only when asked for: `--grains` and `MachineSceneConfig.grain_pool` default to 0 (§4).

The larger grains flowing on the belt conveyor are **display-only** rocks unrelated to the material. On the ledger, a "scalar flow of 0.25 m³/s" is simply added at the landing point (§5).

The meshes of the background quarry walls and floor (`scene_assets.quarry_pit_field`; for the river field, `river_pit_field`) are display only, but **in fleet a hidden `gs.morphs.Terrain` that copies the same height field onto a 1.5 m grid becomes the ground for truck collision** (`genesis_fleet.py:add_quarry_collision`, when `scenery=True`; §3). The T0 pile that holds the ledger is separate from this and is not a collider; the wheels and tracks stand on it through support boxes and plates that follow its height.

![How the material representation is chosen](images/terrain_materials/material_layers.png)

*Figure 0-1 (schematic, made from the code): how the material representation is chosen. In genesis_wl and fleet, the Genesis rigid grain pool (up to 60; in fleet shared by the two tools) is added by default for all materials. With `grain_pool=0` (`--grains 0`) or in particle mode, T0 only. Display stones only for coarse_rock, which has display_stone_diameter. site (`run_site.py`) follows the same rule (the library default `SiteConfig.grain_pool` is 0). The conveyor rocks are display-only and unrelated to the material. Colors: blue = COARIA ledger model, orange = Genesis rigid-body physics, gray dashed = display only.*

![Magenta marks show rigid grains](images/terrain_materials/rocks_marked.jpg)

*Figure 0-2 (Genesis screen, cad_wl, coarse_rock, CAD plant, one run): left is the normal image; right is the same tick rendered again with semi-transparent magenta spheres (radius r + 0.03 m) on the active GrainPool rocks. Top: start of dump (t = 14.05 s, 60 active rocks in the tilted bucket); bottom: middle of dump (t = 14.85 s, 60 falling rocks). In this run there were 14 or fewer active rocks from crowd to reverse, hidden by the bucket and the pile, so two times during dump were chosen. **Only the rocks with magenta marks are Genesis rigid bodies** (up to 60, ρ 2650). All unmarked rocks on the ground and pile are display instances and are involved in neither physics nor the ledger. Rigid rocks disappear when they land or come to rest, and their volume goes back to the height field. The marks are debug meshes for rendering only; they are not colliders and do not change the simulation (`terrain_materials_shots.py rocks`).*

---

## 1. Materials and grain size

A material is `terrain/heightfield.py:Material` (frozen dataclass), with the fields `name`, `density` (kg/m³, loose bulk density, provisional), `repose_angle_deg`, `cut_resistance` (N/m²), `fill_resistance` (N/m³), `color`, `display_stone_diameter` ((min, max) m of display stones, or None), `porosity` (default 0.4), `grain` (`GrainSpec` of the rigid grain pool, or None), `strength` (`SoilStrength`: friction angles and cohesion for the digging resistance `wedge`, or None), `firm` (`FirmSoil`: the soil before it is dug, or None) and `grip` (`GripValues`: friction of wheels and tracks for `--ground-grip soil`, or None). **There are no fields for moisture content or grain size distribution.** The slopes of the height field have no cohesion. The bonding between rigid grains has its own value (`GrainSpec.cohesion`, §4).

The three default materials (`heightfield.py:MATERIALS`; the comment says "illustrative values"):

| name | density [kg/m³] | Angle of repose φ | cut_resistance [N/m²] | fill_resistance [N/m³] | display_stone_diameter [m] | porosity | Height step limit tan φ·Δ | Kp = (1+sinφ)/(1−sinφ) |
|---|---|---|---|---|---|---|---|---|
| soil | 1600 | 34° | 40e3 | 8e3 | None | 0.4 | 0.0675 m | 3.54 |
| crushed_stone | 1700 | 40° | 70e3 | 12e3 | None | 0.4 | 0.0839 m | 4.60 |
| coarse_rock | 1750 | 42° | 110e3 | 15e3 | (0.10, 0.20) | 0.42 | 0.0900 m | 5.04 |

- There is no material such as "river gravel". The sand, pea gravel and cobbles in the fleet river field (`scene_assets._RIVER_PILES`) differ only in the **color** of the background piles.
- Materials are checked by `terrain/protocol.py:validate_material` (angle of repose 0 to 80°, porosity in [0, 1), 0 < d_min ≤ d_max) and added with `register_material`. Registration is valid only within the same process and is not visible from the process of the asynchronous render worker.
- `Material.porosity` is used only for the check (`validate_material`) and for saving (`terrain/protocol.py`). The conversion of how many m³ of the ledger one rigid grain corresponds to uses `GrainSpec.porosity` (§4; both are 0.42 for coarse_rock). Changing `Material.porosity` does not change the behavior.

`GrainSpec` of the rigid grains (`heightfield.py`, checked by `protocol.validate_grain`; values provisional, not calibrated):

| material | Diameter [m] | Shape | Grain rigid-body density [kg/m³] | Ledger bulk volume per grain | Friction | Cohesion [Pa] / range [m] / bond damping rate [1/s] |
|---|---|---|---|---|---|---|
| soil | 0.06–0.12 | Soil clod (`clod`, round and slightly flat) | 1600 (= bulk density; a clod is bulk soil) | Convex hull volume V_hull | 0.8 | 4000 / 0.02 / 10 (values chosen by appearance) |
| crushed_stone | 0.06–0.10 | Angular grain (`angular`) | 2833 = 1700 / (1 − 0.4) | V_hull / (1 − 0.4) | 0.9 | 0 / – / 0 (dry grains) |
| coarse_rock | 0.10–0.20 | Rock (`angular`) | 2650 | 0.55 · 4/3 π r³ / (1 − 0.42) (an approximation for coarse_rock only) | 0.9 | 0 / – / 0 |

- The lower limit of the diameter is 6 cm (`MIN_GRAIN_DIAMETER`). Given the bucket plate thickness of 5 cm and the substep of 5 ms, smaller grains may pass through the plates.
- For soil and crushed_stone, the rigid-body mass = the ledger mass (bulk volume × bulk density). coarse_rock uses the rigid-body density ρ 2650 and the 0.55 approximation, so the ratio is 0.66 (Figure 4-1).

![Parameters of the three materials](images/terrain_materials/materials_params.png)

*Figure 1-1 (COARIA model parameters, plotted by reading `MATERIALS`): parameters of the three materials (provisional values, not calibrated). Kp is computed by treating the angle of repose as the internal friction angle (the same as `_reaction`). `strength` and `firm` are not shown (`terrain_materials.py params`).*

![The three materials seen with the same camera](images/terrain_materials/materials_side_by_side.jpg)

*Figure 1-2 (Genesis screen, cad_wl, CAD plant, closeup camera, balanced, three runs): from the top, soil (t = 6.95 s), crushed_stone (t = 7.15 s), coarse_rock (t = 7.05 s). Each is 0.6 s after the start of the crowd phase (resistance differs by material, so the crowd start time differs slightly; this is a comparison of "almost the same scene"). The only differences are the material color, the display parameters (strength of color noise) and the pile slope from the angle of repose. **Ground-surface rocks are drawn only for coarse_rock, and they are display instances** (§7). Soil and crushed stone are drawn only as the height-field surface (`terrain_materials_shots.py materials`).*

---

## 2. Height field (T0)

### 2.1 Grid

`HeightfieldTerrain.__init__` holds `height[i, j]` (current surface) and `base[i, j]` (bottom that cannot be dug) as float64 (nx, ny) arrays. The cell center is $x = x_0 + (i + 0.5)\Delta$. There is one height per column, so **overhangs (undercuts) cannot be represented**.

| Backend | Size | Cell | Grid | Pile |
|---|---|---|---|---|
| genesis_wl (`GenesisWLConfig`) | 24 × 20 m, origin (−4, −10) | 0.1 m | 240 × 200 = 48,000 | Center (13, 0), radius 4.5, height 2.2, top radius 0.8, ridge length 3.0 |
| fleet (`FleetConfig`) | 36 × 54 m, origin (−12, −44) | 0.2 m | 180 × 270 = 48,600 | Excavator and loader piles (layout per machine type) |
| site (`site_scenarios.build_scenario`) | Per scenario (example: 10 × 10 m for cad_backhoe) | 0.1 m | — | Per scenario |

Piles are made with `add_pile` (a truncated cone, or a ridge stretched in y; `height = max(height, base + h)`). Height lookup `heights_at` uses the nearest cell, and outside the grid it returns the height of the flat ground (`ground_level`: the mean of `base`, unless `open_ground` lowered a part of it). `base` is a read-only array; to change it, assign a new array (in-place modification raises `ValueError`).

`open_ground` makes a rectangle of the flat ground diggable: it lowers `base` there and leaves `height` as it is ([manual.md](manual.md) §6.7). The ground plane of Genesis stays at z = 0 and machines stand on it, also over a pit. After `enter_pits` (`--pit-entry`) they go down into it ([algorithms.md](algorithms.md) §1.13).

![Height-field cells and the bucket outline](images/terrain_materials/heightfield_grid.jpg)

*Figure 2-1 (Genesis screen + debug display, cad_wl, soil, CAD plant, fixed camera, one run, t = 7.30 s = crowd + 1.0 s): the same time is compared top and bottom, not left and right. Top is the normal display; bottom is the same tick redrawn with each height-field cell (0.1 m) in a 3.2 × 3.6 m area around the cutting edge as a column (top = h + 0.05 m). Gray = unchanged, orange = lower than at the start, green = higher, red = columns cut in the previous control period (color legend at the bottom left of the figure). The semi-transparent prism is the bucket outline used by `interact()` (profile_xz extruded by the width W). **The material is held only as one height per column**. Columns that overlap the outline are cut, and what cannot be loaded is pushed forward and heaps up (green). The columns and prism are debug meshes for rendering only (`terrain_materials_shots.py grid`).*

### 2.2 Volume ledger

The ledger is kept as volume (the module docstring of `heightfield.py`, `total_volume`).

$$
V_\text{total} = A\sum_{i,j}(h_{ij}-b_{ij}) + V_\text{payload} + V_\text{dynamic} + V_\text{outside}
$$

- The ground term (`ground_volume`) also counts the swell of firm soil, if there is any ([algorithms.md](algorithms.md) §1.12).
- `payload_volume`: the volume in the tool (bucket). **A single scalar**; the shape inside the bucket is not held (the shape is made at display time by `fill_polygon`, §7).
- `dynamic_volume`: the volume held by airborne rigid grains (§4).
- `outside_volume`: the volume `_deposit`ed outside the grid (so that it does not disappear silently).
- Invariants (`terrain/protocol.py:ledger_errors`): conservation within a relative error of 1e-9, h ≥ base, finite values, payload and outside ≥ 0, dynamic ≥ −1e-9.
- Mass is volume × `density` (`payload_mass`). It is not made to match the mass of the coarse_rock rigid rocks (it matches for the soil and crushed_stone rigid grains, §4).
- The bed payload (§6) is a separate ledger. Conveyor feed is counted in `fed_volume` as an inflow from outside the ledger (§5).

![Flow of the volume ledger](images/terrain_materials/ledger_flow.png)

*Figure 2-2 (schematic, made from the code): flow of the volume ledger. The sum of ground, bucket load, airborne rigid grains and outside-grid volume is conserved by `HeightfieldTerrain.total_volume()` (relative error 1e-9). The arrows show the function that moves the volume and the per-call limit (cut_sink up to 0.5 times the cut amount and 0.6 grains/tick, spilling up to 4 m³/s·dt, spill_sink up to 4 grains per call, etc.). The bed is a separate ledger; conveyor feed is an inflow from outside the ledger (`terrain_materials.py ledger_flow`).*

### 2.3 Cutting (`HeightfieldTerrain.interact`)

Called once per physics tick (10 ms) for each tool.

1. The tool outline is a prism made by extruding the convex polygon `profile_xz` by the width $W$ (`BucketGeometry`). The columns inside the AABB of the points made by placing each profile vertex at both ends of the width (±W/2) (2 × vertex count; 38 points for cad_wl, which has 19 vertices) are scanned.
2. For each column, the interval $[t_\text{lo}, t_\text{hi}]$ where the vertical line crosses the outline is found by clipping with the half-plane of each polygon edge. The width test is $|y_b| \le W/2$, and **roll is assumed to be small**.
3. Columns with `hit = inside_w & (t_hi > t_lo) & (h > t_lo)` are lowered to `new_h = max(t_lo, base)`. **Material above the top of the outline $t_\text{hi}$ is also removed with the whole column** (everything above the bottom face of the outline is taken).
4. Removed volume $dV = A\sum \text{removed}$. For buckets (`drive` / `attitude`), `_opening_share` first splits it into the part that entered through the opening and the part pushed by the outer faces (`displaced`); the latter is taken out of $dV$. A full bucket (98 % or more) is not split, so nothing is taken out here ([algorithms.md](algorithms.md) §1.5). If there is a `cut_sink` (rigid grain pool, §4), its share is subtracted next.
5. Of the rest, $\min(dV, \text{capacity} - V_\text{payload})$ goes to the load, and what still remains goes to `_push_ahead` (§2.5). The part pushed by the outer faces (`displaced`) is pushed aside by `_shove`. When the blade moves mainly downward or along its length (`_blade_off_axis`), the remainder is placed by `_shove` instead of `_push_ahead` ([algorithms.md §1.5](algorithms.md)).
6. If the load is 98 % of capacity or more, while the outer faces are pushing material aside (`displaced`), and while the bucket then stays below 0.05 m/s (`shove_hold`), the footprint columns are marked `blocked`, and no relaxation flux flows into them (this prevents a cycle where soil flows into the space occupied by a full bucket and is cut and pushed every tick). When the bucket is not full, the part caused by pushing is also put in `shove_blocked`, which the global `relax()` excludes too.

The tool velocity is the difference of the cutting-edge position ÷ dt (`parts/tool.py:tool_pose`, called by `genesis_wl.py:_update_bucket_state`, `site_unit.py:SiteUnit.track_tool`, `parts/loader_kinematics.py:KinematicLoader.tick` and `fleet_physical.py:PhysicalLoader.tick`).

![What happens in one interact call](images/terrain_materials/column_cut.png)

*Figure 2-3 (COARIA model, result of one actual `interact()` call): an **illustrative placement** with the cad_wl bucket put into the default genesis_wl pile in one step (curl −0.05 rad). In real digging the cutting edge advances little by little, so this much does not move in one call. (a) Empty bucket: removed 6.77 m³ → load 3.99 m³ (= capacity), pushed 2.78 m³. (b) Bucket holding 3 m³: load +0.99 m³, pushed 5.78 m³. In the y = 0 cross-section, everything above the bottom face of the outline is removed with the whole column, including material higher than the top of the outline. (c) is the plan view of (b) (0.1 m cells); the pushed material is piled ahead and to the sides (`terrain_materials.py column_cut`).*

### 2.4 Capacity and tool modes (`bucket_capacity`, `_driving_into_opening`)

- **struck**: the outline projected onto the world vertical, cut off below the lower of the cutting edge and lip heights; that area × $W$.
- **heap**: $W \cdot \text{span}^2/4 \cdot \tan\varphi \cdot \text{heap\_factor}$ (span is the length of the free surface). free = struck + heap.
- **confined**: the area cut off below the terrain height 0.25 m in front of the opening (median of 5 points across the width, `front_level`) × $W$. When buried in the pile, max(free, confined) is used and nothing spills (`buried`).
- Tool modes (`BucketGeometry.mode`):
  - `attitude` (wheel loader): as in the formulas above.
  - `drive` (excavator): when moving toward the opening at 0.05 m/s or more and within 60° of the opening normal, the capacity is at least struck.
  - `push` (dozer): capacity 0. Everything cut is pushed.
  - Common to `drive` / `attitude`: only what enters through the opening goes into the bucket; what the outer faces (bottom, back, top plate, side plates) push is pushed aside (`displaced`, [algorithms.md §1.5](algorithms.md)).

| Tool | W | struck capacity (profile area × W) | mode |
|---|---|---|---|
| cad_wl | 2.75 m | 3.99 m³ | attitude |
| cad_backhoe | 0.36 m | 0.149 m³ | drive |
| cad_dozer | 3.36 m | 1.27 m³ | push (side_spill_cost 10) |

The tool definitions are in `robots/wheel_loader.py:MODELS` and `robots/site_machines.py:_cad_specs`. For plots of capacity versus attitude, see [capacity_vs_pitch.png and tool_modes.png in algorithms.md](algorithms.md) (they are not remade here to avoid duplication).

### 2.5 Pushing (`_push_ahead`)

Volume $V$ cut beyond capacity is piled in front of the cutting edge in the shape of the angle of repose.

- Using the distance $d$ from the cutting-edge line segment (multiplied by `side_spill_cost` in the lateral direction), $c = h + \tan\varphi \cdot d$ is formed.
- The "water level" $L$ is solved exactly so that $\sum \max(L - c, 0)\,A = V$, and the new height is $\max(h, L - \tan\varphi \cdot d)$.
- The reach is 3 m (+ W/2), and nothing is placed inside the footprint. Besides ahead of the cutting edge (s > 0), material is also placed to the sides of the tool (outside the width, w > 0) up to 0.3 m behind the cutting edge (`(s_ > -0.3) & ((s_ > 0) | (w_ > 0))`). In push mode, $0.25\,W u^2$ is added to $d$ to make a crescent that is higher in the middle. Except in attitude mode, the push direction is set to the travel direction only when the horizontal speed exceeds 0.05 m/s.
- Rounding error is corrected by the need/tot ratio to keep the ledger exact.

The "pushed" cells in the plan view of Figure 2-3 are this result.

### 2.6 Spilling (second half of `interact`)

When not buried and $V_\text{payload} > \text{capacity}$, $\min(\text{excess}, 4\ \mathrm{m^3/s}\cdot dt)$ is let out. It is first passed to `spill_sink` (truck bed, rigid grains), and the rest is placed on the terrain as a heap at the angle of repose (`_deposit_heap`). The source segment runs along the cutting edge, $\max(W/2 - 0.2, 0)$ to each side of the center. When a bucket with `side_pour` is tilted sideways (vertical component of the bucket y axis above 0.1), the segment runs along the lower side plate instead. Dumping uses the same mechanism: tilting the load lowers the capacity, and that amount spills.

### 2.7 Angle-of-repose relaxation (`relax`, `relax_local`)

The part of the height step between 4-neighbor cells that exceeds $\tan\varphi\cdot\Delta$ is moved gradually to the lower side. This is `--relaxation axis`. The default `isotropic` compares the length of the whole gradient instead, so the slope is the same in every direction ([algorithms.md](algorithms.md) §1.8).

$$
\text{flux} = \operatorname{sign}(\Delta h)\cdot\max(|\Delta h| - \tan\varphi\,\Delta,\ 0)\cdot\text{rate}
$$

- The x direction is processed, then the y direction. The flux is limited to half of $(h - b)$ on the outflow side, and nothing is dug below base. Mass is conserved.
- When `window` is given, flux moves only inside it, and `blocked` columns do not exchange.
- How it is called:
  - **Local** (`relax_local`): in ticks with cutting, pushing or spilling, within ±3 m of the cutting edge, up to 12 iterations, rate 0.4, stopping when the height-step excess is below 5 mm (`parts/tool.py:tool_step`, called in the tick of every machine with a tool).
  - **Global** (`relax`): 2 iterations over the whole grid, rate 0.25. At 20 Hz (genesis_wl at `terrain_hz`, site and fleet every `physics_hz // 20` ticks). The result is the same as computing all grid cells, but only the range that can move is computed (grids of 2048 cells or more). It finds pairs of neighboring cells whose height step exceeds the angle of repose, or cells lower than `base` (including NaN), and relaxes only non-overlapping windows grown from them by the number of sweeps (2 iterations × 2 axes = 4). One sweep spreads the effect by only one cell, so outside the windows the result is the same as the all-cell computation. Heights are bit for bit the same as the all-cell computation; only the returned moved amount may differ in the last digit because the summation order changes (relative about 1e-16).

![Converged shape of angle-of-repose relaxation](images/terrain_materials/relax_materials.png)

*Figure 2-4 (COARIA model, `axis`, result of repeating the actual `relax()` until convergence): a 0.8 × 0.8 m column 1.5 m high relaxed for the three materials (converged in 152 to 177 calls). The slope along the axes becomes tan φ (0.675, 0.840, 0.901), but **the diagonal is about √2 times steeper** (0.95, 1.19, 1.27), and the plan shape becomes a diamond (|x|+|y| = constant). This is because only the x and y height steps of the 4 neighbors are limited. The relative volume change is 1.2e-16 or less (`terrain_materials.py relax`).*

### 2.8 Reaction force (`_reaction`)

A provisional force is produced from the cutting-edge velocity $\mathbf v$ and the cutting depth $d_f$ after a low-pass filter (τ = 0.1 s, depth limit 1.5 m). These are the formulas of the model `simple`; the model `wedge` is in [algorithms.md](algorithms.md) §1.9.

- Cutting resistance (when $d_f > 10^{-4}$):
  $\mathbf F_\text{cut} = -(c_\text{cut} W d_f + c_\text{fill} V_\text{payload})\,\mathbf v/\sqrt{|\mathbf v|^2 + 0.05^2}$
- Passive earth pressure (Rankine; when a full, buried bucket is pushed into the pile, and every tick in push mode (dozer)): $0.5\,K_p\,\rho g H_s^2 W$, opposite to the horizontal motion. $H_s$ is the front height − the cutting-edge height, limited to 0 to the opening height and filtered with τ 0.1 s. $K_p$ treats the angle of repose as the internal friction angle.
- Load weight: $F_z \mathrel{-}= V_\text{payload}\rho g$.

Where this force goes is in §3 (**only the dynamic motion model applies it to the machine**).

![Terms of the simple reaction force](images/terrain_materials/reaction_terms.png)

*Figure 2-5 (COARIA model, result of calling the actual `_reaction()` in steady state (dt = 0.1 s, so the filter reaches the input in one call), cad_wl W = 2.75 m): left: cutting resistance versus cutting depth (dashed line with load = struck capacity; the fill term only acts when d_f > 1e-4). Middle: passive earth pressure versus Hs (up to the opening height of 1.73 m). Right: load weight. The 250 kN line is the genesis_wl limit `max_terrain_force`. **Values are provisional and not calibrated** (`terrain_materials.py reaction`).*

---

## 3. Coupling with Genesis (what is a collider)

The T0 height field is a NumPy array and **not a Genesis collider**. The mechanisms that let Genesis rigid bodies (machine, truck, rocks) touch the pile are as follows for each backend. The genesis_wl column is its default, the dynamic motion model.

| | genesis_wl (wheel loader) | site (excavator, dozer, dump truck) | fleet (multiple machines) |
|---|---|---|---|
| Machine motion | Genesis rigid body (drive and hydraulics models) | Dynamic motion model (default): Genesis rigid bodies (`site_physical`). Kinematic motion model: the pose is set from the command (`collision=False`) | Dynamic motion model (default): excavator and loader are Genesis rigid bodies too. Kinematic motion model: excavator and loader moved kinematically. **The dump trucks are Genesis rigid bodies in both motion models** |
| Ground | `gs.morphs.Plane` (z = 0) in the scene of the simulated bodies: **always collides**, never drawn. With scenery=False the drawn scene has a visible `Plane` of its own | Machine in the kinematic motion model: none (placed on the height field with `SiteUnit.place_base`). Machine in the dynamic motion model, rigid grains, particles: `gs.morphs.Plane` (z = 0) | scenery=True (default): a static `gs.morphs.Terrain` of the same field as the background via `add_quarry_collision` (horizontal 1.5 m grid, vertical 0.01 m, ±75 m, hidden). scenery=False: `gs.morphs.Plane()` |
| Contact with the T0 pile | **Only the wheel support boxes** (below) | Kinematic motion model: none (the pose is only fitted to the height field). Dynamic motion model: only one support box per wheel (dump truck) or one support plate per track (excavator). cad_dozer has no support plates; its rollers stand on the ground Plane | Kinematic motion model: none for the excavator and the loader (fitted to the height field with `place_base` and `place`). Dynamic motion model: the excavator's support plates under the tracks and the loader's support boxes under the wheels. In both motion models each wheel of the dump trucks has a support box |
| Reaction force applied to the machine | **Yes** (`apply_links_external_wrench`) | Kinematic motion model: no (computed and logged only). Dynamic motion model: **yes** (the cutting part only against the motion, `site_physical.py:tool_reaction`; none for the dump truck, which has no tool) | Kinematic motion model: no (computed and logged only). Dynamic motion model: **yes**, on the excavator and the loader (the same `tool_reaction` as site) |
| Rigid grains | Default for all materials, up to 60 (none with `grain_pool=0`) | Default in `run_site.py` for all materials, up to 60 (the library default `SiteConfig.grain_pool` is 0). Grains hit the ground Plane and the tool proxies (§4) | Default for all materials, up to 60 shared by the two tools (none with `grain_pool=0`, 0 with particles). The tools hit the grains through hidden proxies (`ToolProxy`). In the dynamic motion model the loader has no proxy; its own hollow bucket hits them |

- **Wheel support** (`parts/loader_dynamics.py:LoaderBody.support`, called by `genesis_wl.py:_update_support` every physics tick): there are 4 hidden fixed boxes (2.0 × 0.8 × 1.0 m) (`wl_scene.py:LoaderMember.add_body`). For each wheel, heights are sampled at ±0.9 m fore-aft (9 points) × ±0.25 m lateral (3 points); the lateral maximum is taken, a least-squares line is fitted, and it is raised until the highest column fits below it (the slope is limited by arctan(±0.9)). That plane becomes the top face of the box; when there is no pile (h_max ≤ `ground_level` + 0.03 m), the box is moved away to (−120 − 3k, 30, −2). Ground contact and friction are solved by Genesis. All 4 wheels are computed together in `parts/wheel_support.py:wheel_support_poses` ([algorithms.md](algorithms.md) §3).
- **Applying the reaction force** (`simple`, `genesis_wl.py:_terrain_tick`): if |F| exceeds 250 kN, the whole force is scaled down by the same ratio; the cutting part is placed at the cutting edge and the weight at the mean of the profile vertices (not the area centroid), and the force and torque are applied to the bucket link.
- **Shared terrain** (fleet): one height field is shared by the excavator and the loader, and `_ToolSlot` swaps the payload, filters, blocked and pushing state (sweep_dir, shove_hold, shove_blocked, blade_v) per tool (the shove_blocked of the other tool is excluded by the global relax as `other_blocked`) (`parts/tool.py:_ToolSlot.swap_in/swap_out`).

![Support boxes under the wheels](images/algorithms/wheel_support_boxes.jpg)

*Figure 3-1 (existing Genesis screen, reproduced from [algorithms.md](algorithms.md)): hidden boxes moved under each wheel to fit the height field (4 boxes, shown for the screenshot). **In genesis_wl, these boxes are the only way the pile acts as a Genesis collider**.*

![Display-only background and the pile that holds the ledger](images/terrain_materials/scenery_vs_ledger.jpg)

*Figure 3-2 (Genesis screen, cad_wl, soil, CAD plant, overview camera, balanced, two runs, both at t = 6.25 s): top is scenery=True, bottom is scenery=False. The quarry walls, background piles and plant are **display-only meshes**; removing them leaves only the Genesis checkered Plane and the T0 pile in front. In both runs the ground collider is another Plane, which is never drawn. Only the T0 pile in front holds a ledger as the digging target. The inset at the bottom right is the red-framed part magnified 2.2 times (`terrain_materials_shots.py scenery`). In genesis_wl the background field is not a collider (only fleet's `add_quarry_collision` makes it the ground for collision).*

---

## 4. Rigid grain pool (T1, default for all materials)

`backends/parts/grain_pool.py:GrainPool`. It is created **by default in genesis_wl for all materials that have `Material.grain`** (`resolve_grain_pool`). `grain_pool=0` (`--grains 0`) gives T0 only, particle mode sets it to 0 automatically, and combining particle mode with an explicit pool is an error. The asynchronous render worker also creates the same pool for display (`wl_render_worker.py`; it receives the resolved cfg).

**Shape and size** (per-material values in the table in §1)
- `scene_assets.grain_mesh(shape, 100 + k)` makes 6 kinds of convex hulls. `angular` is `rock_mesh` (a distorted icosphere), `clod` is `clod_mesh` (a round soil clod with little distortion and flatness).
- Radius $r \sim U(d_{\min}/2, d_{\max}/2)$ (random seed `cfg.seed + 11`, `grain_pool_draws`). The count is `grain_pool` (default 60).
- In Genesis: `gs.morphs.Mesh(convexify=True)`, `gs.materials.Rigid(rho=GrainSpec.rigid_density, friction=GrainSpec.friction)`. The coefficient of restitution (rigid-rigid) is not in Genesis 1.5.0 `Rigid`, so it is not a parameter.

**Volume on the ledger** (`GrainSpec.bulk_volume`)
$$
V_\text{grain} = \frac{V_\text{hull}(\text{shape})\, r^3}{1 - \text{porosity}_\text{grain}}
\qquad(\text{coarse\_rock: } \tfrac{\tfrac43\pi r^3\cdot 0.55}{1-0.42})
$$
For soil and crushed_stone the rigid-body density is bulk density / (1 − porosity), so **rigid-body mass = ledger mass**. coarse_rock uses ρ 2650 and the 0.55 approximation, so they do not match (median 0.66). In both cases `vol` is always used when moving volume, so the ledger is exact.

**Cohesion and viscous damping** (`terrain/grain_cohesion.py:cohesion_forces`, `GrainPool.apply_cohesion`, every physics tick)
- Genesis 1.5.0 rigid bodies have no parameters for cohesion, adhesion or viscosity between rigid bodies. So COARIA computes the bonding forces between active grains and applies them to each grain with `apply_links_external_wrench` (constant during the substeps of that tick).
- With center distance d between grains i and j and the radius a of a sphere of the same volume (`equivalent_radius`): gap = d − (a_i + a_j), weight w = clip(1 − gap / range, 0, 1) (1 at contact or closer, 0 at range).
  - Cohesion: attractive force w · min(cohesion · π R*², 5 g · m*) (R* = a_i a_j /(a_i + a_j), m* is the reduced mass).
  - Viscous damping (c is the bond damping rate [1/s]): w · c · m* · (relative velocity), and a damping torque on relative rotation w · c · I* · (relative angular velocity) (I = 0.4 m a²). Each pair is scaled down so that, for each grain, the sum of damping rates × dt ≤ 0.5 (so it does not overshoot even with many nearby grains).
  - Every term is equal and opposite within a pair, so the sum of forces and torques is 0.
- The soil defaults (cohesion 4000 Pa, range 0.02 m, bond damping rate 10 1/s) are **values chosen by appearance** so that clods stay as small lumps and do not roll like marbles; they have not been checked against soil tests. For the median clod (diameter 9 cm), the maximum attraction of one bond is about the same as the clod's weight (Figure 4-1 right). crushed_stone and coarse_rock are 0 (dry grains). `GenesisWLConfig.grain_cohesion` (`--grain-cohesion`) is a multiplier; 0 turns it off. With `grain_pool=0` there is no pool at all.
- Adhesion between grains and the tool or ground is not included, because grains that touch the ground return to the height field immediately and grains in the bucket merge into the load after 0.8 s.

**How grains are created** (`_spawn`; free grains are used, as many as fit within the volume limit, and their volume is moved to `dynamic_volume`)
- `cut_sink`: each cutting tick accumulates `grain_spawn_rate / physics_hz` = 60/100 = 0.6 grains, and only whole grains are created. The volume limit is cut amount × `grain_cut_fraction` (0.5). Up to `grain_bucket_max` (12) rigid grains in the bucket. They are placed slightly inside the opening at 5 to 35 % from the cutting edge, with velocity 0.8·v_bucket + 0.8 m/s inward and angular velocity N(0, 2) rad/s. Soil and crushed stone grains are about 0.1 to 1 L each, much smaller than the cut amount (about 0.5 to 1 m³/s), so **most of the cut amount stays as load in the height-field ledger** (the grains are representatives of motion and contact).
- `spill_sink`: up to 4 grains per spill, released from the low side of the opening with the bucket velocity + 0.8 m/s outward. When there is a truck, `_spill_sink` sends the part above the bed to VesselLoad, and no grains are created near the truck (near).

**How grains disappear** (`update`, terrain_hz = 20 Hz)
- **Back to the ground**: `landed` (center z − 0.3r below the height field, a pile there, outside the bucket, vz < 0.5), `rest` (speed below 0.2 m/s for 0.6 s or more, outside the bucket), `lost` (z < −1 or over 12 s). **The grain disappears in place**, and its volume is `deposit`ed into the height field with radius 0.25 m.
- **Back to the bed**: when there is a truck, grains that stopped or landed inside the bed box (above the floor) go to `VesselLoad.add` (`_grain_to_bed`; grains that passed through and grains still moving after 12 s go to the ground). Rigid grains are not left in the bed.
- **Back to the load**: `settle` (in the bucket, relative speed < 0.5 m/s, "over 4 s or fewer than 10 free slots", and over 1 s; or in the bucket for `grain_settle_time` 0.8 s or more).
- Returned grains are moved to the parking position (x = −130 to −116.7 m, y = −8 to −6.6 m (for 60 grains)), and while parked they are not drawn in camera images through `EntityVisibility` (a workaround that uses Genesis 1.5 internal API).
- `stats`: `spawned`, `to_ground`, `to_vessel`, `to_payload`, plus `lost_fell` (z < −1) and `lost_age` (over 12 s) for detecting grains that pass through or get stuck.

**Collision**: Genesis solves contact between grains, with the hollow bucket (a plate per outline edge + side plates, thickness 0.05 m, `wheel_loader.bucket_plates_xml`), the body, the support boxes, the ground Plane and the truck boxes. **There is no collision with the height field**. Grains that fall on the pile are absorbed into the height field by the "landed" test.

**fleet (multiple machines, `genesis_fleet.py`)**
- Default, opt-out, per-material grains and cohesion are the same as genesis_wl (`resolve_pool_size`). If either tool uses particles (tool `cut`), the pool is 0 overall.
- One pool (60 grains) is shared by the excavator and the loader. Each grain remembers the tool that created it (`GrainPool.owner`), and the spawn remainder and the in-bucket limit (12) are per tool. Grains that settle in the owner's bucket go to that tool's load (`_ToolSlot.payload_volume`), grains that stop in a bed go to that truck's VesselLoad, and the rest go back to the height field.
- The URDF of a tool does not collide with grains, so the same hidden proxy as in particle mode (`ToolProxy`, `tool_plates.bucket_plates`) is created for it and moved to the tool pose every physics tick (not for the wheel loader in the dynamic motion model: its own bucket hits the grains). The proxy has contype `PROXY_MASK` (1<<16) and conaffinity 0; the grains have conaffinity 0xFFFF | `PROXY_MASK`, and hit the proxies, the quarry collision height field (§3) and the trucks.
- The spawn position follows a rule that does not depend on the tool orientation (`generic_opening`: inward along the inward normal of the opening chord). Spills become grains only after the truck beds had their share, and only when not near any truck.
- When the loader pose jumps by more than the equivalent of 4 m/s in one tick (height steps in pitch), the grains in that bucket are moved with it (`SceneGrains._carry`), and the jump velocity is not used for grains created in that tick (`_calm_pose`).

**site (`genesis_site.py`, `run_site.py`)**
- Only cad_backhoe, cad_backhoe20, cad_dozer and cad_truck. The default of `run_site.py --grains` is auto (60); `--grains 0` gives T0 only; with `--granular mpm` it is 0 automatically. The library default of `SiteConfig.grain_pool` is 0 (for headless use in the external topic bridge, etc.).
- Only when there is a pool, the scene is built with gravity and substeps 2 and stepped every tick (CPU by default). Grains hit the ground Plane and the tool proxies (excavator bucket, dozer blade; the same MeshSet proxy as fleet), and do not hit the T0 pile.
- Sources: the excavator from cutting, spilling and dumping (same as fleet); the dozer puts part of what the blade cuts in front of the blade (`parts/grain_sources.py:blade_grains`); the dump truck puts part of what flows out of the rear end when the bed is tilted behind the lip (`pour_grains`). In all cases at most 0.5 (`grain_cut_fraction`) of the amount becomes grains, and the rest stays in the height field. Dozer and dump truck grains do not become load; they only go back to the ground or pile.

**scene of named machines (`machine_scene.py`, `run_scene.py`)**
- `scene_grains.py:SceneGrains`. The default is 0 grains (`--grains`, `MachineSceneConfig.grain_pool`; `None` gives 60).
- One pool is shared by all machines. The spawn remainder and the in-bucket limit are per machine. Sources are the same as above: buckets from cutting, spilling and dumping, blades from cutting, tipped beds from pouring (`parts/grain_sources.py`). A machine of kind `custom` gives none.
- A grain that settles in the bucket it came from goes to that load, one that stops over any truck bed to the load of that bed, and the rest to the height field.
- The grains hit the ground Plane, the bodies of dynamic machines, and the tools: proxies for excavator buckets, dozer blades and the buckets of kinematic wheel loaders; a dynamic wheel loader has its own hollow bucket. They do not hit the bodies and beds of kinematic machines or the piles.
- A tool of a kinematic machine can press a grain through the ground. It is counted as `lost_fell` and its volume goes back to the height field.

![Size of the rigid grain pool](images/terrain_materials/rock_pool_sizes.png)

*Figure 4-1 (computed from the formulas; Genesis not run): left: distribution of the diameters of 60 grains drawn with seed 0 + 11 (per material). Middle: ledger mass per grain (bulk volume × bulk density) and rigid-body mass (ρ × mesh volume; assumes Genesis sets the mass to ρ × mesh volume, not read back). soil and crushed_stone match (ratio 1.00), coarse_rock has ratio 0.66 (ρ 2650 and the 0.55 approximation). Right: the bonding attraction between two soil clods versus gap (`cohesion_forces`) and the clod weight (`terrain_materials.py grain_pool`).*

![Digging and dumping coarse_rock](images/terrain_materials/coarse_rock_closeup.jpg)

*Figure 4-2 (Genesis screen, cad_wl, coarse_rock, CAD plant, closeup camera, balanced, one run; the same run as Figure 0-2): top is crowd (t = 7.05 s), bottom is dump (t = 14.55 s). Rocks on the ground and pile are for display; the rocks falling during the dump are GrainPool Genesis rigid bodies (distinguished in Figure 0-2). Saved at 1100 px wide to fit the size limit (350 KB) at q85 (`terrain_materials_shots.py rocks`).*

---

## 5. Belt conveyor

The conveyor (`backends/parts/conveyor.py`) is in the cad_truck scenario (`site_scenarios.build_scenario` provides a `ConveyorConfig`) and can be placed in a scene of named machines (`MachineSceneConfig.conveyor`; it runs while `MachineScene.conveyor.on` is set). The figures were also made with cad_truck. **fleet has no conveyor flow**; `plant="cad"` only displays the plant mesh (`scene_assets.field_scenery`).

**Settings** (`ConveyorConfig`): belt_speed 2.0 m/s, flow 0.25 m³/s (provisional), width 0.9 m. For cad_truck, tail/head are set from the pose of the CAD conveyor.

**Ledger** (`backends/parts/conveyor.py:Conveyor.tick`, every tick)
- While it runs (`conveyor_on` of the command), `vol = flow · dt` is counted in `fed_volume` as an inflow (feed from outside the ledger).
- Landing point `landing_point`: a parabola with $p_0 = \text{head} + 0.25u$, $v_0 = \text{belt\_speed}\cdot u$ (no air drag). The height of the landing surface (the bed payload surface, or the terrain) is updated 3 times by fixed-point iteration.
- If the landing point is inside the bed and above floor − 0.5 m, `VesselLoad.add` (radius 0.25 m); otherwise it is `deposit`ed onto the terrain (radius 0.4 m) and counted in `spilled_feed`.
- **No stock of material on the belt is held**. From the moment the switch is turned on, a constant flow reaches the landing point.

**Display** (`ConveyorFlow`, all appearance only)
- 260 rocks on the belt: position $s = (kL/260 + \text{belt\_speed}\cdot t) \bmod L$, lateral N(0,1)·0.18 m, 0.08 m above the belt.
- 160 rocks in the falling stream: `stream_points` (same parabola, phase t·3.1) with added disturbance.
- Radii are fixed random values of 0.05 to 0.09 m (`ConveyorFlow`), **unrelated to the material's display_stone_diameter** (only the color is the material color).
- All are one debug mesh of `RockInstancer`, **neither rigid bodies nor part of the ledger**. They are drawn only when `conveyor_on`.
- The conveyor body and the tail pile (`stockpile`, radius 4 m, height 2.4 m) are also display only, and the pile does not shrink.

**Tipping from the tilted bed**: the payload of a tipped bed slides to the rear on the floor and leaves under the tailgate, which hangs plumb (`terrain/bed_flow.py`, [algorithms.md](algorithms.md) §1.11). The tilt at which it starts and its speed depend on the friction angles of the material. What leaves flies off the rear edge at the speed it slides at, is deposited where it lands, spread over the bed width, and `relax_local` (±3 m, 6 iterations) is applied.

![Conveyor close-up](images/terrain_materials/conveyor_closeup.jpg)

*Figure 5-1 (Genesis screen, cad_truck, fast, one run): top is a camera looking at the belt (load + 3 s, t = 18 s); bottom is a camera looking at the landing point and the bed (load + 12 s, t ≈ 27 s, bed 3.0 m³). **Rocks on the belt and in the falling stream are display only** (`ConveyorFlow`, neither rigid bodies nor part of the ledger). On the ledger, a scalar flow of 0.25 m³/s is simply added to the bed (VesselLoad) at the parabola's landing point. The conical heap in the bed is the VesselLoad height field (`terrain_materials_shots.py conveyor`).*

![Conveyor ballistics and ledger time series](images/terrain_materials/conveyor_ballistics.png)

*Figure 5-2 (COARIA model, `SiteSimulator` run headless for about 67 s, one run; no cameras, so no Genesis scene is built): top: side view (y–z) at t = 23.4 s. Belt, display rocks (260 on the belt, 160 in the falling stream, actual size), the no-drag parabola, `landing_point`, the bed cross-section and the VesselLoad height. Middle: phase bands (colors are in the legend of the bottom panel: approach, load, settle, haul, tip, lower, drive_off, done). Bottom: fed_volume, bed volume, spilled_feed, bed tilt. Feed 4.00 m³ (load 15.4 to 31.4 s), spilled_feed 0, landing point (2.0, −0.11, 2.00). The bed tips from 46.6 s; the payload starts to leave at about 49.0 s and 99 % of it is out at about 51.0 s (`terrain_materials.py conveyor`).*

---

## 6. Dump truck beds

`terrain/vessel.py:VesselLoad` is a `HeightfieldTerrain` held in the bed frame (cell 0.1 m, base = floor height).

- **The walls are represented only by the grid boundary**. Relaxation flows only inside the grid, so relaxation does not move payload outside (when wall heights are given, only the part capped at the rim goes outside; see "Rim handling" below).
- Adding: `add` (radius 0.25 m), `add_segment` (12 points on a line segment, radius 0.15 m).
- Centroid `centroid`: height-weighted x, y, and z = floor + 0.5·Σd²/Σd.
- Relaxation: genesis_wl 3 iterations at rate 0.3 every terrain_hz; fleet 2 iterations at rate 0.3 every 5 ticks; site dump truck and `MachineScene` 2 iterations at rate 0.3 every tick. All of these are for a level bed (tilt of at most 0.02 rad); in a tipped bed the flow under "Tipping" below also handles the slopes.
- How material enters the bed: the spill hooks (`genesis_wl._spill_sink`, `FleetScene._spill`, `MachineScene._spill`; all call `parts/truck_bed.py:spill_into_beds`) divide the cutting-edge line into 16 points across the width and send the fraction of points above the bed directly to the bed. What misses near the bed is counted in `side_spill` (falls to the ground; `MachineScene` does not count it).
- Tipping (site dump truck and `MachineScene`, `parts/truck_bed.py:pour_tipped`, `terrain/bed_flow.py:BedFlow`): the load slides to the rear on the floor and falls onto the terrain through the gap under the tailgate. The equations are in [algorithms.md](algorithms.md) §1.11.
- Coupling to physics:
  - dynamic trucks of the fleet, `run_site.py` and `MachineScene`: `PhysicalSiteTruck.update_payload` sets the payload mass, center of mass and inertia on the Genesis `payload` link of the tipping bed (when the mass changes by 50 kg or more or the center of mass moves by 5 cm or more).
  - genesis_wl truck: fixed boxes (the bed side walls are not colliders). The payload mass has no effect.
- Rendering: a **top-surface-only mesh** `grid_mesh(h + 0.02, mask dh > 0.01)` placed at the bed pose (no side faces).

**Rim handling (note)**: for the trucks of genesis_wl, the fleet, `genesis_site` and `MachineScene`, wall heights are passed to `VesselLoad` (`DumpTruckSpec.wall_heights`; side walls `side_height` (0.72 m for cad_truck)). After relaxation, rim cells are capped at "top of the wall + distance to the inner wall face × angle-of-repose slope", and the excess is placed as a cone on the ground outside the wall (`VesselLoad.spill_over_rim`, `genesis_wl._settle_truck_load`; the ledger is exact from bed → terrain, and the amount is `truck_rim_overflow`). Inner cells away from the rim have no cap, so the top may remain higher than the side walls.

![Shape of the bed payload](images/terrain_materials/vessel_heap.png)

*Figure 6-1 (COARIA model, the same headless run as Figure 5-2, t = 33.0 s, 4.00 m³): plan view of the VesselLoad depth (contour at the side wall height 0.72 m) and longitudinal and lateral cross-sections (rim and wall lines). The top is 1.30 m above the floor, 0.58 m higher than the side walls; 221 cells exceed the side wall height. The cells at the walls stay below the cap of "Rim handling" above, so nothing falls over the rim in this loading (`terrain_materials.py conveyor`).*

![Bed after two loading passes](images/terrain_materials/vessel_heap.jpg)

*Figure 6-2 (Genesis screen, cad_wl, crushed_stone, two loading passes into cad_truck, CAD plant, balanced, one run, second back_off + 3 s, t = 71.55 s): top is the bed camera, bottom is a low side camera. Bed 6.85 m³; the highest cell is 0.61 m higher than the rim (floor + 0.72 m, CAD_TRUCK `side_height`) (from `truck_load.hf.height` of this run). The amount capped at the rim is 2.02 m³ in total over the two passes (`truck_rim_overflow`), placed as a cone on the ground beside the truck (bottom left of the bed in the upper image). The payload is a small height field in the bed frame, and only its top surface is drawn. Only rim cells are capped, so the inner top remains higher than the side walls (`terrain_materials_shots.py vessel`).*

The bed shape for each number of loading passes is also in [truck_bed_passes.jpg and vessel_load.png in algorithms.md](algorithms.md).

---

## 7. Rendering

Rendering affects neither the ledger nor physics. However, `scene_assets.py` has two functions that are used by physics: `rock_mesh` / `clod_mesh` (`grain_mesh`), which make the rigid grain shapes, and `field_heights` (which uses `quarry_pit_field` / `river_pit_field`, the same field as the display mesh), which returns the heights of the fleet collision ground (the static `gs.morphs.Terrain` of `genesis_fleet.add_quarry_collision`, 1.5 m grid). The scene is not rebuilt; the meshes of `scene.draw_debug_mesh` are replaced.

**Terrain mesh** (`wl_visuals._terrain_meshes`, `scene_view.SceneView.pose_scene`)
- `scene_assets.TerrainTiles`: divided into tiles of 32 × 32 cells (3.2 m), and only tiles whose heights changed by more than 1e-4 m are rebuilt. Edge vertices are shared with neighboring tiles (no gaps). There is no LOD.
- `scene_assets.grid_mesh`: each quad is split into two triangles, and only quads touching a `mask` vertex are kept. The caller (`parts/scene_draw.py:terrain_tile_meshes`, used by `wl_visuals._terrain_meshes`, `SceneView` and `genesis_fleet._render`) gives mask = dh > 0.005 m and z + 0.02 m (to avoid z-fighting with the floor). Ground that can be dug (`--dig-area`) is always drawn, at the height of the floor while it is not dug, and the floor has a hole there (`scene_assets.floor_hole`).
- Vertex color `rendering/shading.py:terrain_colors`: material color × (0.78 + 0.3·dh/pile_height + noise·amp). With `terrain_detail` (quality `balanced` or `camera`, either renderer), fractal noise, darkening by slope, shading in hollows and a color for change from the initial height (dig marks) are added. Where dh < 0.05 m, it blends into the floor color.

**Display stones** (only for coarse_rock, which has `display_stone_diameter`; `wl_visuals.py`; display only; separate from whether there is a rigid grain pool)
- Ground-surface rocks `_terrain_rocks`: among candidate points on a 0.2 m grid with jitter, 12-vertex rocks are placed at points with h − base mean > 0.06 m. Redrawn at most once every 0.2 s. They only follow the pile shape; digging does not "take" rocks.
- Load rocks `_draw_payload`: up to 300 rocks (at most 30 per m² of free top) on the free top of the load heap. The heap is built from the load cross-section (`HeightfieldTerrain.fill_polygon`; the free surface perpendicular to gravity is found by bisection, and overflow forms a rounded heap). The load itself is displayed as the mesh of this heap (`parts/scene_draw.py:payload_heap`, `scene_assets.heap_mesh`), shrunk to 0.96 times.
- Rigid grains (GrainPool) are drawn as Genesis entities as they are. soil and crushed_stone have no display stones, so soil-clod and crushed-stone rigid grains seem to vanish suddenly into the smooth surface when they land and return to the height field. The 6 to 10 cm crushed_stone grains are representative grains larger than real C-40 aggregate.

**Update frequency**: genesis_wl updates when the revision changes and on a camera tick (camera_hz 20) (terrain_hz when there is no viewer or camera). site updates at camera_hz. With asynchronous rendering, heights are sent over SHM, and only when the revision changes (`genesis_wl._snapshot`).

**Ray tracer** (`backends/raytrace_mirror.py:RayTraceMirror`, created by `render_setup.make_mirror` for `--renderer raytracer`): one LuisaRender deformable per debug mesh; colors use a palette texture (512²) of 64³ colors, one color per face; updates rewrite only vertices and uv. Hiding uses degenerate triangles at z = −5000. Ray-traced screens are slow, so no new ones were taken (see the existing [raytrace_compare.jpg](images/raytrace_compare.jpg)).

![Display update range and colors](images/terrain_materials/tiles_dirty.png)

*Figure 7-1 (display only, computed on CPU, one run): after cad_wl digs the default genesis_wl pile of crushed_stone once. Left: height change and the 13/56 tiles (3.2 m) that are rebuilt. Middle and right: magnified `terrain_colors` colors (detail=False and detail=True). Colors are vertex colors and are not involved in physics. Ledger error 0 (`terrain_materials.py tiles`).*

---

## 8. Rates and cost

The genesis_wl column is its default, the dynamic motion model. The site and fleet columns apply to both motion models unless one is named.

| Process | genesis_wl | site | fleet |
|---|---|---|---|
| Genesis step | 100 Hz (substeps 2) | 100 Hz with rigid grains (default of `run_site.py`), with particles or in the dynamic motion model; otherwise not stepped | 100 Hz (trucks, rigid grains, tool proxies; in the dynamic motion model also the excavator and the loader) |
| `interact` (cutting) | 100 Hz | 100 Hz | 100 Hz (per tool) |
| `relax_local` | Ticks with changes | Same | Same |
| Global `relax` | 20 Hz (terrain_hz) | 20 Hz | 20 Hz (in `MachineScene.advance`, after all machines and the truck beds) |
| Wheel / track support | 100 Hz | Dynamic motion model: 100 Hz (not cad_dozer) | 100 Hz (dump trucks; in the dynamic motion model also the excavator and the loader) |
| `GrainPool.update` | 20 Hz | 20 Hz (`update_tools`, with a pool) | 20 Hz (`update_tools`, two tools) |
| `GrainPool.apply_cohesion` (soil cohesion and viscous damping) | 100 Hz (when 2 or more grains are active) | 100 Hz (same) | 100 Hz (same) |
| Tool proxy (`ToolProxy`) | — | 100 Hz (with a pool or particles; dump truck: only with particles, a proxy of the bed) | 100 Hz (with a pool or particles; in the dynamic motion model only the excavator) |
| Bed relaxation | 20 Hz | 100 Hz | 20 Hz |
| Display mesh and rendering | camera_hz 20 Hz | camera_hz 20 Hz | Control period 20 Hz |

Source: `genesis_wl.py:GenesisWheelLoaderBackend.step`, `machine_scene.py:MachineScene.advance`, `genesis_fleet.py:FleetSimulator.step`.

![Assignment of processes per tick](images/terrain_materials/rates_timeline.png)

*Figure 8-1 (schematic, made from code defaults, not a measurement): in which of 10 ticks at 100 Hz (100 ms) each process runs. site and fleet are shown in the kinematic motion model without rigid grains (`--grains 0`). Rows are in code execution order (interact, relax_local, global relax and bed relax, wheel support, GrainPool.update, scene.step, display and rendering). The purple `_update_support` and `GrainPool.update` are not Genesis physics; they are COARIA code that writes and reads Genesis state (`terrain_materials.py rates`).*

**Cost (quoted from existing measurements; not measured for this document)**
- The time breakdown of one control step (dynamic motion model, T0 terrain, display mesh update, camera rendering) is in [rtf_matrix.md](rtf_matrix.md) §6 (Genesis CPU backend, 640×360).
- The comparison of material (soil type) × cell is in [rtf_matrix.md](rtf_matrix.md) §4.5 (default pool of 60).
- The cost of the rigid grain pool (with / without pool, pool limit) is in [rtf_matrix.md](rtf_matrix.md) §4.3 and §4.4 (one comparison each).

---

## 9. What is not computed, and limits

**Methods it does not have**
- There is no MPM / DEM in the default path. MPM (and PBD) are only experimental opt-in local patches (`docs/granular_entities.md`). The only thing used by default as T1 (local particles) is the rigid grain pool (all materials; genesis_wl, fleet and `run_site.py`) (`src/coaria/terrain/README.md`). Genesis has SPH, but COARIA does not use it.
- There is no granular flow between particles. There is only contact between Genesis rigid grains (up to 60) and the cohesion and viscous damping forces between soil grains (applied by COARIA, values chosen by appearance).
- There is no grain size distribution, segregation or crushing. Rigid grain size is a uniform distribution over the per-material `GrainSpec.diameter`, and display stones depend only on whether `display_stone_diameter` is set.
- The height field has no cohesion in its slopes, no moisture content and no compaction. Cohesion exists as bonding between rigid grains and in the digging resistance `wedge`. Soil swells when it is dug only if it is firm soil: a firm pile (`--pile-soil firm`, [algorithms.md](algorithms.md) §1.12) or firm ground (`--dig-area`, §1.13 there). The volume conversion of rigid grains uses `GrainSpec.porosity` (`Material.porosity` is not used for behavior).

**Limits from the height-field structure**
- One height per column, so overhangs and tunnels cannot be represented. Material above the top of the outline is also removed with the whole column (Figure 2-3).
- Roll is assumed to be small.
- `--relaxation axis` processes the 4 neighbors per axis, so the diagonal is about √2 times steeper and the plan shape of a pile becomes a diamond (Figure 2-4). The default `isotropic` does not have this limit.
- The load is a single scalar, and the distribution inside the bucket is not held.

**Coupling limits**
- The height field is not a collider for rigid grains, trucks or buckets (only the support boxes / plates under machines in the dynamic motion model are, §3).
- The reaction force uses provisional, uncalibrated coefficients and is not returned to machines in the kinematic motion model (site, fleet). In the dynamic motion model it is applied to the tool only in the direction that opposes motion.
- Rigid grains disappear when they land and merge into the height field, so all stones visible on the ground surface are for display. The mass of the coarse_rock rigid rocks (ρ 2650) is not made to match the ledger bulk density (soil and crushed_stone match).
- Rigid grains appear in genesis_wl, fleet and site (all materials, default; site through `run_site.py`). They do not appear on the conveyor. Dozer and dump truck grains in site do not become load. Grains that enter a bed go back to VesselLoad immediately. In fleet, grains that enter the other tool's bucket do not become that tool's load (decided only by the owner's bucket).
- The conveyor is a constant scalar flow; there is no stock on the belt, and the tail pile does not shrink.
- The rim cells of a bed load are capped and the excess is placed outside, but the inner top may remain higher than the side walls ("Rim handling" in §6, Figures 6-1 and 6-2).

**Not verified**
- All performance figures are quotes of existing measurements (§8).
- Reaction force, angle of repose, density, etc. have not been checked against experiments or a real machine.

![Cross-section of one interact call (reproduced)](images/terrain_materials/column_cut.png)

*Figure 9-1 (Figure 2-3 reproduced, COARIA model): a figure that shows clearly the limit of representing one height per column. Material above the outline is also removed with the whole column, and no overhang remains.*

---

## 10. Code locations

| Mechanism | file:function |
|---|---|
| Materials and defaults | `src/coaria/terrain/heightfield.py:Material`, `MATERIALS`; check `terrain/protocol.py:validate_material`, `register_material` |
| Ledger | `heightfield.py:HeightfieldTerrain.total_volume`, `terrain/protocol.py:ledger_errors` |
| Cutting, loading, spilling | `heightfield.py:HeightfieldTerrain.interact` |
| Capacity | `heightfield.py:bucket_capacity`, `front_level`, `_driving_into_opening`, `BucketGeometry.struck_capacity` |
| Pushing | `heightfield.py:_push_ahead` |
| Angle-of-repose relaxation | `heightfield.py:relax`, `relax_local` |
| Reaction force | `heightfield.py:_reaction`; applied in `backends/genesis_wl.py:_terrain_tick` |
| Wheel support | `parts/loader_dynamics.py:LoaderBody.support` (`heightfield.py:support_plane` is an equivalent standalone version) |
| Rigid grains | `parts/grain_pool.py:GrainPool` (`cut_sink`, `spill_sink`, `update`, `_spawn`, `apply_cohesion`), `resolve_grain_pool`, `terrain/heightfield.py:GrainSpec`, `terrain/grain_cohesion.py`, `scene_assets.py:grain_mesh` / `rock_mesh` / `clod_mesh` |
| Bed | `terrain/vessel.py:VesselLoad`; hooks `genesis_wl.py:_spill_sink`, `fleet_scene.py:FleetScene._spill`, `machine_scene.py:MachineScene._spill`, `parts/truck_bed.py:spill_into_beds`; tipping `parts/truck_bed.py:pour_tipped`; mass `site_physical.py:PhysicalSiteTruck.update_payload` |
| Conveyor | `backends/parts/conveyor.py`: `ConveyorConfig`, `Conveyor` (`tick`, `landing_point`, `stream_points`), `ConveyorFlow` |
| Machines in the kinematic motion model | `site_unit.py:KinematicSiteUnit.tick`, `SiteUnit.place_base`, `SiteUnit.track_tool`; `parts/loader_kinematics.py:KinematicLoader.tick`, `place` |
| Shared terrain | `parts/tool.py:_ToolSlot`, `machine_scene.py:MachineScene.advance` |
| Ground for collision | `genesis_fleet.py:add_quarry_collision` (fleet), `gs.morphs.Plane` (genesis_wl: `scene_physics.py:ScenePhysics`) |
| Terrain display | `scene_assets.py:TerrainTiles`, `grid_mesh`; `rendering/shading.py:terrain_colors`; `parts/scene_draw.py:terrain_tile_meshes` |
| Rock display | `wl_visuals.py:_terrain_rocks`, `_draw_payload`; `scene_assets.py:RockInstancer`; `heightfield.py:fill_polygon` |
| Background (display only) | `scene_assets.py:field_scenery`, `stockpile` |
| Background field (display + fleet collision ground) | `scene_assets.py:quarry_pit_field`, `river_pit_field`, `field_heights`; `genesis_fleet.py:add_quarry_collision` |
| Ray tracer | `backends/raytrace_mirror.py:RayTraceMirror`, `render_setup.py:make_mirror` |
| Rates | `genesis_wl.py:GenesisWheelLoaderBackend.step`, `genesis_site.py:SiteSimulator.step`, `genesis_fleet.py:FleetSimulator.step` |

![How the material representation is chosen (reproduced)](images/terrain_materials/material_layers.png)

*Figure 10-1 (Figure 0-1 reproduced, schematic): which layer each function in the table above belongs to.*

---

## 11. How the figures are made

Run from the repository root.

```bash
# CPU figures (does not import Genesis; this is checked at the end)
env -u PYTHONPATH PYTHONPATH=src python scripts/docs_figures/terrain_materials.py \
    [layers ledger_flow params column_cut relax reaction grain_pool conveyor tiles rates]
# conveyor makes both conveyor_ballistics.png and vessel_heap.png

# Genesis screens (Genesis CPU backend, one at a time; first check that no other Genesis job is running)
env -u PYTHONPATH PYTHONPATH=src python scripts/docs_figures/terrain_materials_shots.py \
    {materials|rocks|grid|conveyor|vessel|scenery|all} [--compose-only]
```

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

![Example of overlaying marks on the same tick](images/terrain_materials/rocks_marked.jpg)

*Figure 11-1 (Figure 0-2 reproduced): the overlaid marks are debug meshes placed only when the same tick is rendered again. You can check that the left and right images are the same except for the marks.*
