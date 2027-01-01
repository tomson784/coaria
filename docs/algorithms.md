# COARIA algorithms

English | [日本語](algorithms.ja.md)

This document summarizes the simulation and policy algorithms of COARIA, with equations and file locations. The structure and data flow are in [architecture.md](architecture.md).

The document that explains, with screenshots, how soil, crushed stone and rock are computed and rendered (what is physics, what is a COARIA model, and what is display only) is [terrain_materials.md](terrain_materials.md).

- How this was checked: written by reading the source.
- Sources are cited by their number `[n]` in [references.md](references.md) (§1, §2 and §12). §12 summarizes the relation to each source and the simplifications.
- Values marked **provisional** have not been checked against a real machine, a product or experiments. Most were chosen so that "the task can be completed" or "it looks plausible".
- Symbols: $A$ is the cell area ($\Delta^2$, where $\Delta$ is the cell edge), $\varphi$ is the angle of repose, $\rho$ is the bulk density, $g = 9.81\ \mathrm{m/s^2}$, and $W$ is the tool width.
- Figures: the figures in `images/algorithms/` can be regenerated with `env -u PYTHONPATH PYTHONPATH=src python scripts/docs_figures/algorithms.py [figure name]` (this does not use Genesis; it runs the NumPy part of COARIA once. All values are results of provisional parameters).

## Contents

<!-- toc:start -->
- [1. T0 height-field terrain](#1-t0-height-field-terrain)
- [2. Rigid grain pool (T1)](#2-rigid-grain-pool-t1)
- [3. Wheel support](#3-wheel-support)
- [4. Wheel suspension](#4-wheel-suspension)
- [5. Dump truck physics](#5-dump-truck-physics)
- [6. Excavator, bulldozer and dump truck (kinematic and dynamic motion models)](#6-excavator-bulldozer-and-dump-truck-kinematic-and-dynamic-motion-models)
- [7. Drive model (wheel loader)](#7-drive-model-wheel-loader)
- [8. Rendering pipeline](#8-rendering-pipeline)
- [9. Scripted policies](#9-scripted-policies)
- [10. CAD model normalization](#10-cad-model-normalization)
- [11. Machine-level drive and setpoint tracking](#11-machine-level-drive-and-setpoint-tracking)
- [12. References](#12-references)
<!-- toc:end -->

## 1. T0 height-field terrain

Location: `src/coaria/terrain/heightfield.py` (NumPy. The inner loops of relaxation, the column cut of cutting, capacity and `fill_polygon` also run as numba kernels; they use the same operation order as NumPy, so heights and volumes match bit for bit. `COARIA_TERRAIN_KERNEL=numpy` selects NumPy).

T0 is a model for "the task can be completed". It represents scooping, carrying and dumping while conserving volume exactly. It does not handle internal soil stress or particle contacts. T1 (local particles) exists only as the rigid grain pool (§2); T2 (local MPM) is an experimental opt-in ([granular_entities.md](granular_entities.md)).

- Sources: the structure that uses the height field as the soil ledger and turns only the soil that a tool moves into dynamic soil (the grains of §2, the particle mode of [granular_entities.md](granular_entities.md)) is based on AGX Terrain [1][2] and OPERA's OperaSim-PhysX [3][5][6]. The COARIA height field is 2D only, and it does not have the voxels, compaction, active-zone failure wedge or aggregate-body reaction force of [1] (§12). The cutting in §1.3 is a simplification based on [1][2]. The ledger equation and the capacity, pushing and spill of §1.4 to §1.7 are COARIA's own approximations. The list of references is in [references.md](references.md).

### 1.1 Ledger

The height field $h_{ij}$ is the only ledger of material. Digging below the base height $b_{ij}$ is not possible.

$$
V_\text{total} = A\sum_{ij}(h_{ij} - b_{ij}) + V_\text{payload} + V_\text{dynamic} + V_\text{outside}
$$

| Term | Meaning |
|---|---|
| $A\sum(h-b)$ | Material on the ground (`ground_volume`). With firm soil, its swell is added (§1.12) |
| $V_\text{payload}$ | Load in the tool (scalar, `payload_volume`) |
| $V_\text{dynamic}$ | Amount held by the particle layer (rigid grains) (`dynamic_volume`) |
| $V_\text{outside}$ | Amount placed outside the grid (`outside_volume`; not silently deleted) |

- The payload in a truck bed (`VesselLoad`) is a separate small height field (§1.11). The backend ground truth adds it to the total. What a belt conveyor feeds enters from outside the ledger and is counted in `fed_volume`.
- Mass is volume × `density` (`payload_mass`).
- The hooks `cut_sink` / `spill_sink` can pass part of the cut or spilled amount to another layer (grain pool, truck bed). The part not passed is handled by the height field, so nothing is counted twice.
- `ledger_errors` (`terrain/protocol.py`) checks a ledger: the total is conserved within a relative error of 1e-9, $h \ge b$ (with firm soil $b \le f \le h$), all heights are finite, and the load, the amount outside the grid and the amount held by grains are not negative.
- Tests check that the relative volume error stays within floating-point range (1e-9 or less, often about 1e-15) (`tests/test_terrain_t0.py` and others).
- Materials (`MATERIALS`, all provisional):

  | Name | $\rho$ [kg/m³] | $\varphi$ [°] | Cutting resistance [N/m²] | Fill resistance [N/m³] | Rock diameter |
  |---|---|---|---|---|---|
  | `soil` | 1600 | 34 | 40e3 | 8e3 | — |
  | `crushed_stone` | 1700 | 40 | 70e3 | 12e3 | — |
  | `coarse_rock` | 1750 | 42 | 110e3 | 15e3 | 0.10–0.20 m (porosity 0.42) |

![Time series of load, capacity, spill, volume error and reaction force when the cad_wl bucket passes through a pile](images/algorithms/ledger_pass.png)

Figure: the cad_wl bucket passed through a pile with scripted poses (approach → crowd → curl → raise and reverse → dump). Top: the load (blue) and "amount taken from the ground" (dotted) overlap, so the ledger balances. When the capacity $C$ falls below the load, material spills (less than 0.1 m³ during curl, the rest during dump; peak load 3.99 m³). Middle: the relative error of the total volume is 4e-16 or less. Bottom: reaction force $\lvert F\rvert$ (§1.9, max about 198 kN). The 250 kN clamp is applied only in the Genesis WL and is not applied in this computation. The poses are scripted and are not machine kinematics (`scripts/docs_figures/algorithms.py ledger`, one run).

### 1.2 Tool shape

`BucketGeometry` is a convex polygon in the x-z plane of the tool link frame (`profile_xz`, counterclockwise), extruded by the width $W$ in the y direction.

- x points outward through the opening, z points up. It has the cutting edge `edge_xz` and the upper lip `lip_xz`.
- Wheel loader buckets: `cad_wl` and local machine types build it from the convex hull of the side of the bucket mesh (excluding the pin bosses; `robots/wheel_loader.py`).
- Inner volume (struck): $V_\text{struck} = |\text{area}(\text{profile})|\,W$. It is 3.99 m³ for cad_wl ($W$ = 2.75 m), 0.149 m³ for cad_backhoe (0.36 m) and 1.27 m³ for cad_dozer (3.36 m). The tools are defined in `robots/wheel_loader.py:MODELS` and `robots/site_machines.py:_cad_specs`.
- Source: defining a tool by its cutting edge and upper edge is based on the tool definition of AGX Terrain [1][2] (cutting edge, top edge, cutting direction; called digging tool in [1] and shovel in [2]). COARIA has no separate cutting direction; the x axis of the tool frame points outward through the opening. The convex hull of the cross-section uses Andrew's algorithm [10].

![Cross-sections of the cad_wl, cad_backhoe and cad_backhoe20 buckets and the cad_dozer blade](images/algorithms/bucket_profiles.png)

Figure: tool cross-sections `profile_xz` (link frame). The red circle is the cutting edge `edge_xz`, the square is the upper lip `lip_xz`, and the dashed line is the opening. The titles show $V_\text{struck}$, the width $W$ and `mode`. cad_backhoe and cad_dozer are built from the convex hulls of the meshes in assets/models; the scale differs per plot (`scripts/docs_figures/algorithms.py bucket_profiles`).

### 1.3 Cutting (bucket sweep)

`HeightfieldTerrain.interact` is called on every physics tick (10 ms), once per tool. The velocity of the tool is the change of the position of the cutting edge in one tick (`parts/tool.py:tool_pose`).

Removing the soil that overlaps the tool from the terrain is the same as in [1][2]. However, [1] computes the failure wedge (active zone) in front of the cutting edge with soil mechanics equations and turns it into particles, while COARIA removes only the columns that overlap the tool outline (there is no wedge). This is a simplification based on [1][2].

1. The target cells are found from the bounding box of the tool envelope.
2. The vertical line of each cell $p(t) = p_b + t\,\hat z$ (expressed in the tool frame) is clipped by the half-plane of each edge of the convex polygon. For an edge with inward normal $n_k$, $s_0 + t\,(\hat z\cdot n_k) \ge 0$ gives the interval $[t_\text{lo}, t_\text{hi}]$.
3. A cell is a "hit" when $|y| \le W/2$, the interval is not empty and $h > t_\text{lo}$. The new height is $h' = \max(t_\text{lo}, b)$, and the cut amount is

$$
\Delta V_\text{cut} = A \sum_\text{hits} (h - h')
$$

4. For a bucket, the part that the outer faces pushed is taken out of the cut amount first (§1.5; not when the bucket is full). The rest is distributed in this order: `cut_sink` (rocks) → free space in the load → pushing (§1.6).

$$
V_\text{take} = \min\!\big(\Delta V_\text{cut},\ \max(C - V_\text{payload}, 0)\big)
$$

$C$ is the capacity at that tick (§1.4).

A hit column is cut down to $t_\text{lo}$, so the soil above the top $t_\text{hi}$ of the outline is taken as well. There is one height per column, so no overhang can remain. As in §1.4, roll is assumed to be small.

![y=0 cross-section of the bucket cutting a pile, at three times](images/algorithms/cut_section.png)

Figure: the y = 0 cross-section of the same computation as the figure in §1.1. The blue polygon is the bucket at that time, red marks the cells cut in the previous 0.2 s, and the dashed line is the pile before the pass. Cell heights drop to the lower line of the bucket polygon (`scripts/docs_figures/algorithms.py cut_section`, one run).

When the same cutting is rendered in Genesis, it looks like this.

![The cad_wl bucket crowding into a pile (close-up) and during curl (side)](images/algorithms/cad_wl_crowd_closeup.jpg)

Figure: top, the bucket during crowd seen from the closeup camera (t = 7.0 s). Look at the bucket inside the pile and the soil inside the bucket. Bottom, during curl seen from the fixed side camera (t = 8.0 s, cropped around the machine). In this run, curl ends in about 0.35 s (from t = 7.7 s to 8.05 s). cad_wl, plant cad, soil, balanced quality, Genesis 1.5.0 rasterizer, one run (`scripts/docs_figures/genesis_shots.py dig_crowd`).

### 1.4 Capacity

`bucket_capacity` is the amount that can be held in the current pose. It is computed by mapping the tool cross-section onto the vertical plane in the world (roll is assumed to be small).

- **Free capacity**: the area of the polygon clipped below the overflow height $z_o = \min(z_\text{edge}, z_\text{lip})$, multiplied by $W$, plus an angle-of-repose heap on top. $L$ is the length of the cut line (free surface), and $k_h$ is `heap_factor`.

$$
C_\text{free} = W\,|\text{area}(\text{profile} \cap \{z \le z_o\})| + k_h\,W\,\frac{L^2}{4}\tan\varphi
$$

- **Confined capacity**: while the pile surface in front of the opening, `front_level` (0.25 m ahead of the cutting edge, median of 5 points across the width), is higher than the overflow height, the inside below that surface can be held.

$$
C = \max\!\big(C_\text{free},\ W\,|\text{area}(\text{profile} \cap \{z \le z_\text{front}\})|\big)
$$

- While the confined capacity is larger than the free capacity, the bucket is treated as "buried" and does not spill forward. Spilling forward put material back on the cutting face, where it was cut again and the pile grew like a column.
- A bucket with `side_pour` (optional, for side-dump buckets) also loses capacity when it tilts sideways: the overflow height falls to the top edge of the lower side plate, and the heap shrinks to 0 within 0.1 rad.

![Capacity of the cad_wl bucket versus bucket pose](images/algorithms/capacity_vs_pitch.png)

Figure: the capacity of the cad_wl bucket computed with `bucket_capacity` while changing the pose (angle about the y axis; 0 means the floor is horizontal). Black is $C_\text{free}$, and the dashed lines are $C$ for two ground heights in front of the opening. The range between black and dashed is "buried", where the bucket does not spill forward. When the bucket is tilted back (negative angle), $C_\text{free}$ becomes almost 0; this is dumping (`scripts/docs_figures/algorithms.py capacity`).

### 1.5 Tool modes

| `mode` | Tool | Capacity | Behavior |
|---|---|---|---|
| `attitude` (default) | Wheel loader | §1.4 | Takes material up to the amount the current pose can hold and pushes the rest forward |
| `drive` | Excavator (backhoe) | $\max(C, V_\text{struck})$ while the cutting edge moves toward the opening | Feeds material up to the inner volume while cutting and does not spill |
| `push` | Bulldozer blade | 0 | Carries nothing. All cut material is placed in front as the blade load (a berm pushed ahead of the blade) |

`drive` condition: the cutting-edge velocity $v$ is within 60° of the outward normal $n$ of the opening ($n\cdot v > 0.5\,|n|\,|v|$), and $|v| \ge 0.05$ m/s. 60° is provisional.

**Which face the material entered through (`_opening_share`)**: for buckets (`drive` and `attitude`), the volume of a cut column is split into "the part that entered through the opening" and "the part pushed by an outer face (bottom, back, top plate, side plates)". Only the former enters the bucket (goes to `cut_sink` and the load). The latter is pushed out by `_shove` as `StepReport.displaced` (included in `pushed`). It is placed ahead of and beside the frontmost point of the bucket in the horizontal direction of motion (`sweep_dir` when slow). When the bucket moves mainly vertically (horizontal component less than 0.3 of the speed), it is placed around the bucket. The shape uses the same angle-of-repose water-filling computation as `_push_ahead`. The surplus when the bucket is full is placed in front of the cutting edge (`_push_ahead`). If the pushed part were also placed in front of the cutting edge, a wheel loader pulling backward would place it on its own track and take it in again on the next forward run.

A full bucket takes nothing in, so no split is made (everything that goes neither to the rigid grain pool nor into the remaining room goes to `_push_ahead`). A bucket is full when it holds 98 % of the larger of the capacity in the current pose and the capacity of the full outline (`struck_capacity`). This keeps a bucket with only a few liters left in the tilted pose after dumping from being treated as full. If a full bucket were split, the outer-face part would spread sideways while the wheel loader of the dynamic motion model stops in the pile and sways sideways; the approach path of the next dig would become higher and the load would decrease.

- Part inside the outline: the material is at rest, so seen from the bucket it moves at $-v$. A ray is cast from the midpoint of that part in the $+v$ direction (bucket frame); the first face through which it leaves the outline is the face through which the material entered (each edge of the outline, and the side plates at width $\pm W/2$).
- Part above the outline (because T0 takes whole columns): it rests on the face that closes that column from above. If that face is the opening, it falls inside; if it is the top plate or the back, it is pushed out.
- Each column is split by a ratio weighted by the lengths of the two parts. Opening face: edges whose both ends are within $\max(0.02\ \text{m},\ 3\%)$ of the segment from the cutting edge to the lip.
- When $|v| < 0.05$ m/s, the direction from the last time the speed was at least that (`sweep_dir`, per-tool state, also updated on ticks without cutting) is used (a pull that is about to stop is still a pull). On the first tick, when there is no direction, no split is made. Rotation (crowd) is not considered (only the cutting-edge velocity is known).
- While pushing out, and while the bucket then stays below 0.05 m/s (`shove_hold`), the cells under the bucket are excluded from `relax_local` (`blocked`), as when the bucket is full (here 98 % of the capacity in the current pose). Without this, the pushed berm collapses back under the bucket and "cut and push out" repeats. The global `relax()` (called at 20 Hz by site, the wheel loader and genesis_fleet) excludes only the part caused by pushing (`shove_blocked`) and the part from other tools on the same terrain (`other_blocked`, set by machine_scene). It does not exclude the `blocked` cells of a full bucket, because the pile collapsing onto the bucket makes a heaped load when scooping (excluding them reduces the load). A full bucket does not push out (above), so `shove_blocked` is not set either.
- The blade (`push`) does not split (material hits it from outside the front face). However, when it moves at 0.05 m/s or more mainly downward (horizontal component less than 0.3 of the speed, while descending), or when it moves more than 60° away from the front-face normal (lengthwise), material is placed by `_shove` instead of `_push_ahead` (`_blade_off_axis`). This is because `_push_ahead` assumes that the cutting edge is perpendicular to the motion. At the end of a pass, when the blade leaves while rising, material is placed in front. The check uses the cutting-edge velocity smoothed with a time constant of 0.2 s (`BLADE_V_TAU`, provisional) (`blade_v`, per-tool state). With the raw velocity, sideways sway from contact of the cad_dozer in the dynamic motion model would enter the check and place the pushed soil sideways.

### 1.6 Pushing (blade load)

`_push_ahead` places the amount $V$ that did not fit in front of and beside the tool, as "material at rest at the angle of repose".

In [1][2], the soil of the failure wedge in front of a full tool becomes particles and moves. COARIA does not use particles and approximates this by redistributing the height field. This is COARIA's own approximation.

- Push direction $f$: for `attitude`, the horizontal component of the tool x axis. For `drive` / `push`, if the horizontal speed is above 0.05 m/s, the direction of motion.
- Distance from the cutting-edge segment ($s$ is forward, $w$ is the lateral distance outward from the tool end, $k_s$ is `side_spill_cost`):

$$
d = \sqrt{\max(s,0)^2 + (k_s\,w)^2}
$$

- For `push`, distance is added toward the ends to form a crescent whose crest is highest at the center ($u$ is lateral position / half width, capped at 1): $d \mathrel{+}= 0.25\,W\,u^2$.
- The new surface is $h' = \max(h,\ L - d\tan\varphi)$. The level $L$ is solved so that the added amount is exactly $V$ (water-filling computation). Sort $c_i = h_i + d_i\tan\varphi$ in ascending order;

$$
A \sum_i \max(L - c_i, 0) = V,\qquad L_k = \frac{V/A + \sum_{i\le k} c_i}{k}
$$

  choose the smallest $k$ with $L_k \le c_{k+1}$. The rounding error is corrected by a ratio at the end.
- Where nothing is placed: cells occupied by the tool, 0.3 m or more behind the cutting edge, and distances of `reach` (3 m) or more. From the cutting edge to 0.3 m behind it, material is placed only outside the tool width.
- The coefficients (0.25 for the crescent, $k_s = 10$ for the blade) are provisional values chosen by appearance.

![Result of the same straight cut with the attitude, drive and push modes](images/algorithms/tool_modes.png)

Figure: with the same cad_wl bucket and only `mode` changed, a 0.4 m thick layer was cut at 0.3 m depth and 1 m/s for 6 s. Top: height change (red is cut, blue is filled). `attitude` takes what the pose can hold (3.1 m³), `drive` takes up to the inner volume (4.0 m³), and both push the rest forward. `push` carries nothing and turns everything into a crescent berm that is highest at the center. Bottom: y = 0 cross-section for `push`. The front slope of the berm is at the angle of repose (dotted). The blade's `side_spill_cost` is not used in this figure (`scripts/docs_figures/algorithms.py tool_modes`, one run).

- A Genesis rendering of the crescent berm from `push` is in the cad_dozer figure in [demo_motion.md §5.2](demo_motion.md#52-bulldozer-dozerpushpolicy).

### 1.7 Spill and dump

When the bucket is not buried, the load that exceeds the capacity spills.

$$
V_\text{spill} = \min\!\big(V_\text{payload} - C,\ r_\text{spill}\,\Delta t\big),\qquad r_\text{spill} = 4\ \mathrm{m^3/s}
$$

- Dumping uses the same mechanism (tilting the bucket back lowers $C$).
- The part not taken by `spill_sink` (rocks, truck bed) falls from the cutting-edge segment ($\pm\max(W/2 - 0.2, 0)$ m across the width; for a `side_pour` bucket that tilts sideways by more than about 0.1 rad, a segment along the lower side plate) and accumulates on the ground as an angle-of-repose heap (`_deposit_heap`). The new surface is $\max(h,\ L - d\tan\varphi)$, where $d$ is the horizontal distance from the segment (up to 3 m) and $L$ is solved so that the added volume is exactly the spilled amount (the same water-filling solution as the pushing in §1.6). Small amounts per tick add up to a ridge-shaped or cone-shaped heap under the cutting edge.
  - Dropping 2 m³ in 0.04 m³ steps on flat ground (coarse_rock, with local relaxation) gives a flat top (within 2 cm) of 0.48 m² and a height of 0.70 m (one computation). `tests/test_payload_heap.py` checks that the flat part is less than 1 m² and that the slope does not exceed the angle of repose. The ledger is exact.

- The time series of spill and dump is in the top panel (purple line) of the figure in §1.1.

### 1.8 Angle-of-repose relaxation

`relax`: the part of the height difference between 4-neighbors that exceeds $\Delta h_\text{max} = \Delta\tan\varphi$ flows to the lower side at rate $r$. `--relaxation` selects what is compared with $\Delta h_\text{max}$: `isotropic` (default, end of this section) or `axis` (the equations that follow).

Source: moving part of the height difference above the angle of repose to the lower side follows the thermal erosion method [8]. The avalanche of AGX Terrain (the cellular automaton of [1]) and the slope collapse of OperaSim-PhysX ([6], thermal erosion of Unity Terrain Tools, 8-neighbor) are methods of the same kind. The COARIA implementation is its own 4-neighbor version, and the rate, iteration count and window are provisional values.

$$
q = \operatorname{sign}(\Delta h)\,\max(|\Delta h| - \Delta h_\text{max}, 0)\,r
$$

- The flow is limited to half of the amount above the base on the giving side (no digging below the base). The x and y directions are processed alternately. Flows come in pairs, so the ledger is conserved exactly.
- Global relaxation: two iterations at 20 Hz, $r = 0.25$ (`genesis_wl` at `terrain_hz`, the other scenes every `physics_hz // 20` ticks).
  - On grids of 2048 cells or more, only the windows in which soil can move are computed (`_active_windows`): around neighbor pairs that are too steep, widened by the number of sweeps (2 iterations × 2 axes = 4 cells). One sweep spreads the effect by one cell, so the heights are bit for bit those of the computation over all cells. Only the returned moved volume can differ in the last digits.
- Local relaxation (`relax_local`): after every tick in which a tool cut, pushed or spilled (`parts/tool.py:tool_step`), up to 12 iterations in a ±3 m window around the cutting edge, $r = 0.4$. It stops when the excess is less than 5 mm. Flow stays inside the window.
- Cells occupied by a full tool (`blocked`) do not exchange material.
- The loads of truck beds are relaxed with other settings (§1.11).

**`isotropic`**: `axis` compares the height difference along x and along y, each on its own, so a slope at 45° to the grid can stay up to √2 times steeper. `isotropic` compares the whole gradient. For a pair along x, $\Delta h_\perp$ is the mean height difference per cell along y at the two cells (up to 4 differences; those to a blocked cell or beyond the edge of the grid do not count):

$$
g = \sqrt{\Delta h^2 + \Delta h_\perp^2}, \qquad
q = \Delta h\,\max(1 - \Delta h_\text{max}/g,\ 0)\,r
$$

On a slope along an axis ($\Delta h_\perp = 0$) this is the equation above. The limits, the order, the rates and the windows are the same, and so is the exact ledger.

Slope from the top to the toe of a heap of 12 m³, poured at one point (NumPy/numba, no Genesis; 13 directions from 0° to 90°; one run each, 2026-12-27):

| Material (angle of repose), grid | `axis`: 0° / 22.5° / 45° | Largest / smallest radius | `isotropic`: 0° / 22.5° / 45° | Largest / smallest radius |
|---|---|---|---|---|
| soil (34°), 0.2 m | 33.9 / 41.0 / 43.5° | 1.41 | 32.4 / 32.4 / 32.9° | 1.06 |
| soil, 0.1 m | 33.8 / 40.4 / 43.4° | 1.42 | 33.7 / 33.7 / 34.3° | 1.03 |
| crushed_stone (40°), 0.2 m | 39.8 / 46.0 / 47.5° | 1.32 | 38.4 / 38.6 / 40.0° | 1.07 |
| crushed_stone, 0.1 m | 39.7 / 47.0 / 49.5° | 1.41 | 39.9 / 40.1 / 39.8° | 1.04 |

![Cross-section of a 1 m column collapsing by angle-of-repose relaxation, and convergence of the maximum slope](images/algorithms/relax.png)

Figure: relaxation of a soil column of 1 m × 1 m and 1 m height. Top: y = 0 cross-section after calling `relax()` 1, 5 and 50 times, and `relax_local()` once. Bottom: the maximum slope between cells approaching $\tan\varphi$ (0.67). `relax_local()` runs up to 12 iterations per call, so it converges quickly. The relative change of the total volume was 3e-16 (`scripts/docs_figures/algorithms.py relax`, one run).

### 1.9 Simple reaction force

This section describes the model `simple`. The default `auto` selects `wedge` where its force acts on the machine, else `simple`. `wedge` replaces the cutting and passive terms with a soil wedge in front of the tool (weight, surcharge, cohesion, speed, edge penetration). In the Genesis wheel loader `max_terrain_force` (250 kN) then limits this resistance, without the weight of the load. This part of the force is horizontal and acts against the digging direction. An edge that moves up also gets a downward force from the soil it shears off. In the kinematic motion model the force is only logged. In the dynamic motion model it is available for `cad_wl`, `cad_backhoe`, `cad_backhoe20` and `cad_dozer`, and acts on the machine. Soil values are uncalibrated.

`_reaction` (provisional, not calibrated). Let $v$ be the velocity of the tool's cutting edge.

Source: the passive earth pressure uses the Rankine equation [9] as is (treating the angle of repose as the internal friction angle and applying it to the height in front of the bucket is COARIA's approximation). The cutting and filling resistances are COARIA's provisional equations, not FEE [13]. COARIA also does not derive the reaction force from an aggregate body as [1][2] do.

- Cutting resistance ($\bar d$ is the per-tick cutting depth, up to 1.5 m, low-passed with a time constant of 0.1 s; $\alpha = \min(\Delta t/0.1, 1)$):

$$
F_\text{cut} = -\big(c_\text{cut}\,W\,\bar d + c_\text{fill}\,V_\text{payload}\big)\frac{v}{\sqrt{|v|^2 + 0.05^2}}
$$

  The whole term, with the part of the load, is 0 when $\bar d$ is at most $10^{-4}$ m.

- Passive earth pressure (a full, buried tool; for a `push` tool, every tick). $\bar H$ is how far the material in front of the opening stands above the cutting edge (0 up to the height of the opening, low-passed with the same time constant of 0.1 s):

$$
F_p = \tfrac12 K_p\,\rho\,g\,\bar H^2 W,\qquad K_p = \frac{1+\sin\varphi}{1-\sin\varphi}
$$

  It is applied opposite to the horizontal velocity, with the same smoothing.
- Weight of the load: $-V_\text{payload}\,\rho\,g\,\hat z$.
- In the Genesis wheel loader, the resultant is clamped to $|F| \le 250$ kN and applied to `bucket_link` as one wrench (`genesis_wl._terrain_tick`). Above the limit, the cutting part and the weight are scaled down by the same ratio. The cutting force acts at the cutting edge, and the weight acts at the mean of the outline vertices of the cross-section (`profile_xz.mean(0)`). This generally does not match the area centroid (an approximation that depends on the vertex order). $p_\text{centroid}$ in the equation below is this point.

- Example magnitudes of the reaction force are in the bottom panel of the figure in §1.1 (scripted poses, without Genesis).

$$
\tau = (p_\text{edge} - o)\times(F - F_w) + (p_\text{centroid} - o)\times F_w
$$

- For the excavator, bulldozer and dump truck in the kinematic motion model (§6) and the multi-machine demo in the kinematic motion model, the reaction force is computed and only logged; it is not fed back to the machine. In the dynamic motion model it is applied to the tool link only as a force that opposes motion, and cut at 1.25 times the machine weight (`REACTION_CLAMP_W`) (`site_physical.tool_reaction`; the excavator and wheel loader of the multi-machine demo use the same function).

### 1.10 Payload cross-section (display)

`fill_polygon` builds the cross-section of the load for display.

- The cross-section is cut with a free surface perpendicular to gravity. The height at which the area becomes $V/W$ is found by bisection (30 iterations).
- The part above the overflow height becomes a rounded heap on the longest edge of the free surface (`rounded_heap_points`; edges on the free surface in a row count as one edge). Its nominal height is $h = 2(V/W - A_\text{full})/L$, with an upper limit of $h_\text{max} = \tfrac{L}{2}\tan\varphi \times 1.5$. Its ends rise at most 1.5 times the repose slope, and it holds at most 0.95 times what that steepest shape holds; the rest is not drawn.
- When there is no free-surface edge to carry the heap, or it is short (less than 5 % of the sum of the width and height of the cross-section), or $h > h_\text{max}$ and the heap cannot represent $V/W$, the state is treated as the pile in front holding the load (confined in `bucket_capacity`). The surface is a plane that descends toward the opening at the angle of repose $\varphi$, and its position where the area becomes $V/W$ is found by bisection (material leaning on the pile in front). Poses in which the cutting edge is the lowest point of the opening (for example cad_wl while digging) fall into this case. Above $h_\text{max}$ the larger of the two cross-sections is drawn.
- A bucket narrower than its opening (an excavator's) can show less heap across its width: the shoulders from the side plates (§8.1) hold a mean height of $\tfrac{W}{4}\cdot 1.5\tan\varphi$. When this $h_\text{sw}$ is below $h_\text{max}$ (a free-surface edge longer than $W/2$), the heap changes into the confined (or overfull) cross-section gradually over $h_\text{sw} \le h \le \min(2h_\text{sw}, h_\text{max})$ (`blend_fill`: both cross-sections are cut into columns along gravity and the tops are blended with a smoothstep weight; both hold $V/W$ there). The drawn shape changes continuously with the pose and the volume, with no hysteresis. For cad_wl ($W$ = 2.75 m) this applies only to free-surface edges longer than 1.375 m; with shorter ones it keeps the switch at $h_\text{max}$.
- When $V/W$ is at least the area of the cross-section and the opening faces up, a heap with a vertex added above the midpoint of the opening edge is placed on the whole cross-section (with the same height limit $\tfrac{L}{2}\tan\varphi \times 1.5$). When the opening faces down, it is the whole cross-section.
- For rendering, this cross-section is not extruded across the width; it becomes a heap-shaped mesh (§8.1).

### 1.11 Payload in the truck bed

Location: `src/coaria/terrain/vessel.py`.

- A small height field in the bed frame (10 cm cells, base = the floor of the bed). The grid border acts as a wall, so relaxation does not move material out.
- Relaxation of a level bed (tilt of at most 0.02 rad), $r = 0.3$: `genesis_wl` 3 iterations at `terrain_hz`; the multi-machine demo 2 iterations every 5 ticks; `genesis_site` and `MachineScene` 2 iterations on every tick.
- **Wall heights (`wall_heights`)**: without wall heights, the grid border is equivalent to an infinitely high wall, and material dropped near the wall leans on it and piles up without limit (in practice, a vertical face of stones would stand above the plate, which is impossible). When `wall_heights=(x0, x1, y0, y1)` (height above the floor) is given, `spill_over_rim()` cuts the height of the border cells at "top of the wall $+\tan\varphi \times$ distance from the cell center to the inner face of the wall" (corner cells use the lower wall). The excess is treated as having fallen over the wall and is returned as pairs of a point `offset` m outside the inner face of the wall and a volume (bed frame). The total returned volume equals the amount removed from the bed. `settle()` calls this after relaxation. When the two walls at a corner cell have the same height (tailgate and side plate), the material goes outside the side plate (loading comes from the side).
  - Dump truck (`DumpTruckSpec.wall_heights`): the tailgate and side plates use `side_height`, and the front guard uses `guard_height`. `genesis_wl` (the 20 Hz terrain rate) and `genesis_fleet` (every 5 ticks, also 20 Hz) transform the returned points to the world with the current truck pose and place them on the terrain as cones (`HeightfieldTerrain.deposit_cone`; base radius `RIM_SPILL_RADIUS` = 0.5 m; the center is 0.5 m outside the outer plate and the handrail, so the foot of the cone starts at the outer face of the plate; the weight is 1 − r/radius at the cell center and is normalized by the weights inside the grid, so the volume is exact). Placing them as a uniform square (`deposit`) would make small amounts into flat plates gentler than the angle of repose, which terrain relaxation would not round. The amount is counted in `truck_rim_overflow` (`rim_overflow_m3` of `run_truck_loading.py`) and in `truck_rim_overflow_m3` of the fleet. In the volume accounts, the amount only moves from the bed to the terrain, so they stay closed.
  - **The spilled heap is display and accounting only**: it is only placed on the T0 terrain; it is not a rigid rock or a collider, so the body of a dump truck passes through it. In the fleet the wheels do not: each stands on a support box that follows the terrain under it (`parts/wheel_support.py`), so a truck drives over what it spilled. The foot of the heap also spreads under the body and wheels by terrain relaxation. In `genesis_wl` loading, the terrain outside the bed is not a collider of the truck.
  - The dump-truck beds of `genesis_site` and `MachineScene` use the same wall heights.
  - The border height can exceed the top of the wall only by the slope of one step (the distance from the center to the wall), and the inner heap may be higher than the rim (heaped load).
- Loading from the bucket (`spill_into_beds` in `backends/parts/truck_bed.py`, called by `genesis_wl._spill_sink`, `FleetScene._spill` and `MachineScene._spill`): the cutting-edge line is divided into 16 points across the width, and only the fraction of points that are inside the bed (5 cm margin) and above the floor goes into the bed. The amount put in is placed at 12 points (radius 0.15 m) along the segment that joins the first and last inside points (`add_segment`; a single point, such as the conveyor or a grain, uses `add` with a radius of 0.25 m). The fraction that misses near the bed is counted as "side spill".
- Centroid (`centroid`): weighted by the height $d_{ij}$ above the floor. $z$ is floor $+\tfrac12\sum d^2/\sum d$.
- **A tipped bed** (`BedFlow` in `src/coaria/terrain/bed_flow.py`, called by `HingedBed.tick` every physics tick while the tilt $\theta$ exceeds 0.02 rad; below that only the relaxation above applies):
  - **Sliding on the floor**: each row of cells across the bed has one speed $u$ (the form of the depth-averaged flow equations [16]). $h$ is the mean height of the row and $x$ points forward.

$$
\frac{\partial u}{\partial t} + u\frac{\partial u}{\partial x} = -g\sin\theta - K_a\,g\cos\theta\,\frac{\partial h}{\partial x} - \operatorname{sgn}(u)\,\tan\delta\; g\cos\theta,\qquad K_a = \tan^2\!\big(45^\circ - \tfrac{\varphi}{2}\big)
$$

  $\delta$ is the friction angle between soil and steel and $\varphi$ the internal friction angle, both from the strength of the material (`Material.strength`). Friction only stops the soil, it does not push it back. Nothing holds the soil outside the rear edge, so the height drops to 0 there. Soil that has just reached a place moves as fast as the soil behind it. A nearly level load starts to slide when the tilt exceeds $\delta$ (soil 22°, crushed_stone 26°, coarse_rock 28°). A load that reaches the rear edge, and a high heap whose slopes fall to the rear, lose a part at a smaller tilt.
  - **Falling slopes**: in a tipped bed the angle of repose is measured from the horizontal. The slope along the bed, in the bed frame, is kept between $-\tan(\varphi_r + \theta)$ and $\tan(\max(\varphi_r - \theta, 0))$ ($\varphi_r$: angle of repose; $\varphi_r + \theta$ is at most 1.4 rad). Across the bed it is as in a level bed. Beyond the angle of repose the sliding alone decides how fast the soil goes.
  - **Outlet**: the tailgate is hinged at its top edge and hangs plumb, so its gap to the floor is $2H\sin(\theta/2)$ ($H$: height of the tailgate). Soil thicker than the gap does not leave.
  - **Landing** (`truck_bed.pour_tipped`): the soil leaves the rear edge at the speed it slides at, falls along a parabola and is placed where it lands, spread over the bed width. `relax_local` (±3 m, up to 6 iterations) then runs around that point. The total volume is exact.
  - Simplifications: a heap on the ground higher than the rear edge does not block the flow. The velocity of the truck body is not part of the landing point. The friction angles are not calibrated.

![Height distribution and centroid of the payload after two passes into the dump truck bed](images/algorithms/vessel_load.png)

Figure: height above the floor after loading one pass of 3 m³ at x = +0.9 m (first pass) and −0.9 m (second pass) of the `cad_truck` bed (`DumpTruckSpec.bed_box`). As in `genesis_wl._spill_sink`, material is placed along the cutting-edge segment and relaxed at 20 Hz. × is the centroid; after the second pass it returns to the center. The bed volume stays at 6 m³ (`scripts/docs_figures/algorithms.py vessel`, one run).

![Payload in the bed seen from the bed camera (after the first and second passes), and the side view of the second dump](images/algorithms/truck_bed_passes.jpg)

Figure: payload in the bed in Genesis. The top row is the bed seen from the bed camera: 3.7 m³ after the first pass (t = 30.55 s) and 6.9 m³ after the second pass (t = 71.55 s) (each 3 s after entering back_off). Note how the load placed at two spots spreads to the front and rear of the bed. The bottom row is the second dump seen from the truck_side camera (t ≈ 67 s). cad_wl, crushed_stone, cad_truck, CAD plant, two passes, one run of about 77 s of simulation (`scripts/docs_figures/genesis_shots.py truck_bed`).

### 1.12 Firm soil

A pile can be firm soil, which has not been dug yet (`add_pile(..., firm=True)`, `--pile-soil firm`; [manual.md](manual.md) §6.6). Each cell then has a second height $f_{ij}$, the top of the firm soil, with $b_{ij} \le f_{ij} \le h_{ij}$. Loose soil lies between $f$ and $h$. Without firm soil there is no $f$, and the computation is that of the other sections.

- **Ledger**: all volumes stay loose soil. 1 m³ of firm soil counts as $s$ m³ ($s$: swell, 1.25 for `soil`):

$$
V_\text{ground} = A\sum_{ij}(h_{ij} - b_{ij}) + (s - 1)\,A\sum_{ij}(f_{ij} - b_{ij})
$$

- **Cutting**: a tool that takes away the depth $d$ of firm soil gets $s\,d$ of loose soil per unit area. Loose soil that is dug again does not swell again. Pushed soil (§1.6) swells in the same way.
- **Slopes**: the relaxation of §1.8 moves only the loose soil, at most what lies on $f$. A firm wall counts for the slope of the soil at its foot only with the loose soil that lies on the wall.
- **Faces that break off**: at 20 Hz, a firm cell whose slope down to the surface of its neighbours exceeds the angle of the firm soil (60°) turns a part of the excess into loose soil in place. A face that is covered by loose soil stays.
- **Digging force** (`wedge`, §1.9): the profile ahead of the edge is also read on $f$. The share of firm soil in the first 0.9 m, for a bucket up to its lip, weights the cohesion and the density of the wedge between the loose and the firm values. The density of firm soil is $s$ times the loose one. The term of the cutting edge takes the firm values once the firm soil reaches 0.1 m above the edge. The friction angles stay those of loose soil, a simplification.

Source: the swell of `soil` is a typical handbook value for earth [17]. The two heights per cell, the angle and the cohesion are COARIA's own choices and are not calibrated.

### 1.13 Ground that can be dug

By default $b_{ij}$ is the flat ground, so only piles can be dug. `open_ground(x, y, depth)` lowers $b_{ij}$ by the depth in a rectangle and leaves $h_{ij}$ at the height of the ground $z_g$ ([manual.md](manual.md) §6.7). The ledger, the cutting and the relaxation are those of the sections above. In addition:

- **Walls of firm ground**: a wall stands upright up to 1.5 m, plus the rise of one cell at the angle of the firm soil (60°). What is higher breaks off until it slopes at that angle. The height of the wall counts from the surface at its foot, so soil that fills a trench supports its walls. Ground of loose soil slumps to the angle of repose.
- **Soil beside a pit**: soil that is pushed or spilled stays in the pit that is connected to the tool, or goes onto the ground. It does not pass through standing ground into another pit.
- **Digging force** (`wedge`, §1.9): the ground around the rectangle counts as the same soil while the cutting edge is inside, so the force does not drop at its border or below its bottom.
- **Machines**: wheels and tracks read $\max(h_{ij}, z_g)$, so machines stay at the height of the ground, unless `enter_pits` lets them go down (`--pit-entry`, `terrain/pit_entry.py`). Then they stand on $h_{ij}$, with two limits below $z_g$: along the way of a wheel or track the ground that carries it is nowhere steeper than 0.45 (24°), and in any direction nowhere steeper than 2. So a wall carries like a slope instead of throwing the machine up. Soil above $z_g$ keeps its shape. In the dynamic motion model the floor is open in the rectangle: a plane lies below its bottom, four fixed slabs surround it, and the wheel boxes and track plates (§3) carry the machines there. A box is moved only when its top face would change or the machine comes near its end. With `--track-support firm` tracks read $\max(\min(f_{ij}, h_{ij}), h_{ij} - 0.3\,\mathrm{m})$ instead of $h_{ij}$, where $f_{ij}$ is the top of the firm soil: they press through up to 0.3 m of loose soil, which is not moved. The two plates of a machine then have the same slope.

Source: COARIA's own approximation. 1.5 m, 0.45, 2 and 0.3 m are assumed values and not calibrated.

## 2. Rigid grain pool (T1)

Location: `GrainPool` in `src/coaria/backends/parts/grain_pool.py`. **Default for all materials that have `Material.grain` (`GrainSpec`)**. `grain_pool=0` (`--grains 0`) gives T0 only; in particle mode it is automatically 0. Below, "rock" means a rigid grain (soil clods for soil, angular grains for crushed_stone, rocks for coarse_rock).

- Sources: the flow of turning part of the soil cut near the cutting edge into grains and returning them to the height field once they land or come to rest is based on the dynamic mass method of AGX Terrain [1][2] and the rigid grains of OperaSim-PhysX [6] (rigid grains are created when the bucket touches the terrain, and grains that have stopped are returned to the height field; [4][5]). Differences: COARIA's grains are representative grains, and most of the cut amount stays in the height-field ledger. The number of grains, spawn rate, return thresholds and cohesion equation are COARIA's own values. There is no active zone or aggregate body as in [1].
- A fixed number of rigid convex grains (default 60) are held as Genesis rigid bodies. Diameter, density, friction and shape come from the material's `GrainSpec` (soil 6–12 cm, 1600 kg/m³, 0.8, clod; crushed_stone 6–10 cm, 2833 kg/m³, 0.9; coarse_rock 10–20 cm, 2650 kg/m³, 0.9). Unused grains are parked: they float off screen without weight and touch nothing, so the contact solver has no work with them.
- Bulk volume represented by one grain: for soil and crushed_stone, the convex hull volume $V_\text{hull} r^3 / (1 - n_g)$ (rigid body mass = ledger mass). For coarse_rock, the following approximation:

$$
V_\text{rock} = \frac{\tfrac43\pi r^3 \times 0.55}{1 - n}
$$

  $n$ is the porosity. The amount held by grains is added to $V_\text{dynamic}$, so the ledger is conserved.
- Cohesive forces and viscous damping are added between soil grains (`terrain/grain_cohesion.py`, every physics tick, because Genesis rigid bodies have no cohesion parameter). With gap $g$ = center distance − sum of the radii of equal-volume spheres and weight $w = \mathrm{clip}(1 - g/\ell, 0, 1)$: attraction $w \min(c\,\pi R^{*2}, 5 g m^*)$, damping of relative velocity $w\,\gamma\,m^*\,\Delta v$, and damping of relative angular velocity $w\,\gamma\,I^*\,\Delta\omega$ (scaled per grain so that the sum of damping rates × dt ≤ 0.5). The forces come in opposite pairs, so momentum is conserved. The values ($c$ = 4000 Pa, $\ell$ = 0.02 m, $\gamma$ = 10 1/s) were chosen by appearance and are not calibrated.
- When there is a truck, grains that stopped or landed inside the bed box go into the bed payload (`VesselLoad`) (grains that passed through, and grains still moving after 12 s, go to the ground).
- Where grains are created:
  - Cutting (`cut_sink`): per tick, up to the integer count accumulated from `grain_spawn_rate / physics_hz` (default 60 grains/s), and up to `grain_cut_fraction` (50 %) of the cut amount. When the bucket already holds `grain_bucket_max` (default 12) rigid grains, none are created (that amount stays in the height-field load). They are created behind the cutting edge, inside the opening, with a velocity that rolls them into the bucket.
  - Spill and dump (`spill_sink`): up to 4 per tick, outward from the low side of the opening.
- Return conditions (checked at `terrain_hz`):

  | Condition | Returned to |
  |---|---|
  | Landed on the height field ($z - 0.3r < h$, on soil, moving down), at rest for 0.6 s or more, fell below the ground, or older than 12 s | Height field (placed within a radius of 0.25 m) |
  | Stayed in the bucket continuously for `grain_settle_time` (default 0.8 s). Or, in the bucket with relative speed below 0.5 m/s, and (older than 4 s or fewer than 10 free slots in the pool), and older than 1 s (`grain_settle_mask`) | Load |

  The `grain_settle_time` condition exists because rocks in a moving bucket push each other and rarely fall below 0.5 m/s relative speed; with only the latter condition they would not return to the load until the pool filled up. A rock returned to the load disappears at that moment and is included in the payload display.

- So that rocks can enter, the bucket collision shape is a set of plate boxes along the cross-section (`bucket_plates_xml`). If the simulator used a convex hull, the opening would be closed.
- The contact kernel between rocks and the wheel support boxes is warmed up at build time. Without this, the first contact stalled the control step for a long time.
- Parked rocks are not drawn in images (`hide_parked_grains`, display only).
- Most of the rocks visible on the pile surface and in the bucket are display-only instances without physics (12 vertices, `RockInstancer`). Most of the load comes from the ledger (height field and scalar load).
  - The rocks on the pile surface (`terrain_rocks` of `WLVisuals`) are re-placed when the terrain revision changes (at most once per 0.2 s). The last cut within the 0.2 s is also re-placed on the next render (`_rocks_due`).

## 3. Wheel support

Location: `LoaderBody.support` in `backends/parts/loader_dynamics.py` (computed by `wheel_support_poses` in `backends/parts/wheel_support.py`; also runs as a numba kernel; `active` and the sample heights match NumPy, and the poses match within rounding; `COARIA_WHEEL_SUPPORT_KERNEL=numpy` selects NumPy).

The pile is not a Genesis collider. Instead, one hidden fixed box (2.0 × 0.8 × 1.0 m for `cad_wl`) is placed per wheel and moved on every physics tick so that its top face matches the support surface under the wheel.

1. Heights are sampled at 9 points $s \in [-0.9, 0.9]$ m along the wheel heading $f$ (axle × up), in 3 lateral rows $\{-0.25, 0, 0.25\}$ m, and the maximum $h_s$ of each row is used.
2. The least-squares line $h \approx a + m\,s$ is computed and raised until it covers all points.

$$
m = \frac{\sum (h_s - \bar h)(s - \bar s)}{\sum (s - \bar s)^2},\qquad a = \bar h + \max_s\big(h_s - \bar h - m(s-\bar s)\big)
$$

3. The box is placed with its top face at height $a$, pitch $\theta = \arctan(\operatorname{clip}(m, \pm 0.9))$, and yaw along the heading.
4. If the maximum below is at most floor + 0.03 m, the box returns to its parked position (the flat floor is supported by the Genesis plane).

- Wheel contact and friction are solved by Genesis. With `--ground-grip soil` ([manual.md](manual.md) §6.8) the friction of each wheel or roller is that of the soil under it: 9 points of a 0.3 m square are read 20 times per second, and the value lies between the firm and the loose one by the share of points with more than 3 cm of loose soil. Genesis takes the larger friction of two bodies in contact, so the ground, the boxes and the plates then have the smallest one (0.01).
- There is no lateral tilt, sinkage or rutting. The wheels do not deform the height field.
- The body placement of the machines in §6 and of the kinematic loader in the multi-machine demo (§9.4) use other, simpler methods.

![Height samples under the wheel, least-squares line, raised line and top face of the support box](images/algorithms/wheel_support.png)

Figure: cross-section along the wheel heading (schematic layout; Genesis is not used). Black dots are the 9 samples (maximum of 3 lateral rows), the blue dashed line is the least-squares line, the orange dotted line is the line raised to cover all points, and purple is the top face of the box. Top: the foot of a pile. Bottom: on a steep 1.5 m face the slope becomes 1.11, and the pitch stops at $\arctan 0.9$ (42°). In this case the top face of the box is lower than some samples. The dashed circle is a rough position of a wheel with a radius of 0.65 m. The equation is the same as `genesis_wl._update_support`, and it is checked to match `HeightfieldTerrain.support_plane` (`scripts/docs_figures/algorithms.py wheel_support`).

![Wheel support boxes at the end of crowd (magenta)](images/algorithms/wheel_support_boxes.jpg)

Figure: wheel support boxes in Genesis right after crowd ends and curl starts. In this run the wheels are on almost flat ground, and the support height is at most about 0.20 m (on pushed soil), so the top faces of the boxes are almost flat. The collision boxes, which are normally not displayed, are drawn in translucent magenta only for this figure. The top face of each box is the support surface computed from the height field under the wheel. Most of each box is buried in the terrain and not visible. cad_wl, plant cad, soil, one run. A low fixed camera was added, and the frame with the highest support (t = 7.75 s; curl starts at t = 7.7 s) was chosen (`scripts/docs_figures/genesis_shots.py support_boxes`).

## 4. Wheel suspension

Location: `src/coaria/robots/wheel_suspension.py`.

Above each wheel of the wheel loader URDF, a vertical prismatic joint `<wheel joint>_susp` and a hub link (mass only) are inserted.

A real wheel loader has no axle springs: on the wheel loader this spring and damper stand in for the elasticity of the tires (and axles). On the dump truck it is the suspension itself.

- $q = 0$ is the shape of the original URDF (spring at free length). $q > 0$ is compression.
- From the mass per wheel $m_c = M/n$ ($M$ is the total URDF mass, $n$ the number of wheels), the spring and damping are set.

$$
k = \frac{m_c\,g}{s_\text{sag}},\qquad c = 2\zeta\sqrt{k\,m_c}
$$

| Parameter | Value (provisional) |
|---|---|
| Static compression $s_\text{sag}$ | 0.04 m |
| Damping ratio $\zeta$ | 0.3 |
| Compression / extension travel | 0.10 m / 0.03 m |
| Hub mass | 60 kg |

- The spring constant is set with `set_dofs_stiffness` after the Genesis scene is built. The damping is the URDF `<dynamics damping>`.
- A real wheel loader has no springs on its axles. This spring is an assumed value that lumps tire and axle deflection together.
- At rest, the front wheels compress by about 4.7 cm (the front is heavier because of the bucket).

## 5. Dump truck physics

Location: `src/coaria/robots/dump_truck.py`, `DumpTruck` in `src/coaria/backends/parts/truck_body.py`.

### 5.1 Two uses

| Scene | Truck |
|---|---|
| Loading demo (`run_truck_loading.py`) | Does not move. Fixed boxes for the chassis and cab, and boxes for the 4 walls of the bed (`truck_walls`, default) (collision only). The bed payload is `VesselLoad` |
| Multi-machine demo (`run_fleet.py`) | Rigid multibody (body box + 6 cylinder wheels). Collides with the terrain slopes. The collision boxes are the chassis and cab, plus the bed floor plate, tailgate, front wall (from the floor to the top) and left and right side plates (`truck_collision_boxes`). The inside of the bed is empty; the payload is not a collision shape but `VesselLoad` |

The `cad_truck` dimensions (bed inner size 5.30 × 2.34 m, floor height 1.15 m, etc.) are assumed values and not a specific product.

### 5.2 Driving

- Route: approach → stop at the loading position → drive away on the departure signal.
- Approach speed target ($s$ is the distance along the route to the parking position; negative before it):

$$
v_t = \min\!\big(v_\text{max},\ \sqrt{2\,a_\text{dec}\max(-s, 0)}\big)
$$

  Acceleration 1.0 m/s², deceleration 0.8 m/s², max 4 m/s (provisional).
- Heading is held by skid steering (speed difference between left and right wheels). There is no steered-wheel mechanism.

$$
\omega = \operatorname{clip}\!\Big(-1.2\,\Delta\psi - \frac{0.6\,e_\text{lat}}{\max(|v|, 1)},\ \pm 0.3\Big),\qquad
\omega_{L,R} = \frac{v \mp \omega\,T/2}{r}
$$

  $T$ is the track width and $r$ the tire radius. The wheels use Genesis velocity control (kv 2e4, torque ±1.6e4 N·m, provisional).
- Stop detection: if the truck does not advance 0.5 m along the route in 3 s, it stops as `blocked` (small body vibrations when pressed against a slope made a speed-based check unreliable).

### 5.3 Suspension and payload mass

- Each wheel has a vertical prismatic joint `susp_<axle>_<left/right>` with a spring and damper.
- Static loads are found by the lever rule, between the front axle and the center $x_r$ of the two rear axles ($L = x_f - x_r$):

$$
F_f = \frac{m\,g\,(x - x_r)}{L},\qquad F_r = m\,g - F_f
$$

  The front axle is split equally between left and right, and the rear between 4 wheels.
- Spring: the value at which each wheel sinks $s_\text{full} = 0.10$ m at the nominal load (10 t). The design ride height is at 50 % load ($F_\text{ref}$).

$$
k = \frac{F_\text{full}}{s_\text{full}},\qquad \text{offset} = \frac{F_\text{ref}}{k},\qquad c = 2\zeta\sqrt{k\,F_\text{ref}/g},\ \ \zeta = 0.4
$$

- Payload mass: the bed payload volume × density is set as the mass, center of mass (`VesselLoad.centroid`) and inertia (bed box) of the `payload` link. They are set again when the mass changes by 50 kg or more or the center of mass moves by 5 cm or more.
- All values are provisional. There is no bogie (oscillation of the two rear axles) and no tire deformation.

## 6. Excavator, bulldozer and dump truck (kinematic and dynamic motion models)

Location: `src/coaria/backends/site_unit.py` (the machine), `src/coaria/backends/site_config.py` (configuration), `src/coaria/backends/genesis_site.py` (commands), `src/coaria/backends/machine_scene.py` (terrain, bed payload, scene), `src/coaria/backends/parts/conveyor.py`.

The default is the dynamic motion model, described at the end of this section. The kinematic motion model (`motion="kinematic"`) comes first: the machines are moved kinematically instead of being solved by physics. Genesis is used only for rendering, and physics is not stepped for the machines. When the rigid grain pool (§2) or the particle mode ([granular_entities.md](granular_entities.md)) is used, the scene is stepped for the grains or particles (the machines stay kinematic).

- Travel: speed and yaw-rate commands are clamped to their limits, ramped with an acceleration of 0.8 m/s² and an angular acceleration of 0.6 rad/s², and then integrated.

$$
x \mathrel{+}= v\cos\psi\,\Delta t,\quad y \mathrel{+}= v\sin\psi\,\Delta t,\quad \psi \mathrel{+}= \omega\,\Delta t
$$

- Joints: angular velocity commands are clamped to per-machine limits (provisional), integrated, and clamped to the URDF joint range.
- Body placement: a plane $h = a + b\,s + c\,l$ is fitted by least squares to the heights under the left and right crawlers (7 points along the length × 2 rows) and raised to the highest point. Pitch $= \arctan b$, roll $= \arctan c$ (both clipped to $\pm 0.6$).
- Tools and material use T0 `interact` (`drive` for the excavator, `push` for the blade). The reaction force is only logged and not fed back to the machine.
- Dump truck (`kind="dump_truck"`, cad_truck):
  - The bed payload is `VesselLoad`.
  - The conveyor flow (default 0.25 m³/s, provisional) falls from the head pulley along a parabola. The landing time is $t_f = \big(v_z + \sqrt{v_z^2 + 2g\,\Delta z}\big)/g$, found by updating the landing height 3 times. Inside the bed, material goes into the bed; outside, onto the terrain.
  - When the bed tips, the payload slides on the floor and falls onto the terrain from under the tailgate (§1.11).
- There is no slip, sinkage, traction limit or tipping over. Work times and pushed volumes are scenario outputs, not predictions for a real machine.

### Dynamic motion model

Location: `src/coaria/backends/site_physical.py`. The default of `run_site.py` (`--motion dynamic`). The targets are `cad_truck`, `cad_backhoe`, `cad_backhoe20` and `cad_dozer`. Equations are not given here. Only the main points that can be read from the source are written here.

- Crawlers (`cad_backhoe` / `cad_backhoe20` / `cad_dozer`): a rigid body is built from the CAD URDF, keeping only the driven joints. The masses of display-only links are merged into the links that carry them. Cylinder rollers are lined up on the left and right (default 5, 7 for `cad_backhoe20`) and driven with velocity control and torque limits.
- Swing (turning): a PI on the yaw-rate error is added to the speed difference between the left and right rollers (because slip prevents turning as commanded).
- Work joints: a holding torque determined by gravity and the tool reaction force is added to a position PD, and the result is cut by provisional torque limits. The limits of `cad_backhoe20` are provisional values matched to the current URDF masses (`BH20_TORQUE`).
- `cad_backhoe20`: 7 rollers per side of radius 0.2 m, track width 0.6 m, drawbar 2.5. Torque limits `BH20_TORQUE`: swing 200, boom 320, arm 260, bucket 130 kN·m. With `wedge` the arm is 390 and the bucket 195 kN·m (`BH20_TORQUE_RESISTANCE`, provisional), because the soil turns the bucket back at the lower limits. Rate-command slew `BH20_RATE_ACCEL`: swing 1.0, boom 1.0, arm 1.5, bucket 3.0 rad/s²; it also applies to joint-level commands. Without the slew, steps in the rate command saturate the stiff PD and lift one track. The values were tuned by repeating the default dig until the machine stayed stable; they were not measured.
- Dump truck (`cad_truck`): the rigid dump truck of §5 with a bed that rotates on a hinge. The bed is moved by a PD with provisional torque limits.
- T0 tool reaction force: applied to the tool link only as a force that opposes motion, and cut at 1.25 times the machine weight. It never pushes the machine away.
- The CAD model is a display-only object placed to follow the pose of the physical rigid body.
- All values are provisional. They are not real-machine data.

## 7. Drive model (wheel loader)

Location: `src/coaria/machines/wheel_loader.py` (standard library only).

It converts the machine-level input (`wheel_loader/0.1`) into the quantities that physics uses (traction force, brake force, joint angular velocity requests and force limits). It is a simple first-order-lag model, and **all values are provisional** (assumed values for a generic 20 t class loader, used for cad_wl too). It is not matched with real-machine data.

```mermaid
flowchart LR
  acc[accelerator] --> eng[Engine speed<br/>first-order lag, droop]
  eng --> pump[Pump flow<br/>Q = D n]
  lev[steering / boom / bucket levers] --> spool[Spool<br/>first-order lag, dead band, power]
  spool --> share[Flow sharing<br/>steering priority → proportional]
  pump --> share
  share --> rate[Joint angular velocity]
  load[Joint load from physics] --> pres[Pump pressure estimate<br/>up to relief]
  pres --> eng
  eng --> trac[Traction force<br/>torque-converter-like]
  dir[direction] --> trac
  brk[service / parking brake] --> brake[Brake force]
```

### 7.1 Engine

$$
n^* = n_\text{idle} + a\,(n_\text{max} - n_\text{idle}) - n_\text{droop}\,f_\text{hyd},\qquad
n \mathrel{+}= (n^* - n)\big(1 - e^{-\Delta t/\tau_e}\big)
$$

$a$ is the accelerator, and $f_\text{hyd}$ is the hydraulic load fraction (§7.3).

### 7.2 Hydraulic flow

- Spool: $u_s \mathrel{+}= (u - u_s)(1 - e^{-\Delta t/\tau_v})$.
- Flow fraction (dead band $\delta$, power $\gamma$):

$$
\phi(u) = \operatorname{sign}(u)\left(\frac{|u| - \delta}{1 - \delta}\right)^{\gamma}\quad(|u| > \delta),\qquad 0\ \ (\text{otherwise})
$$

- Pump flow $Q_p = D\,n$. Demand $Q_c^d = \phi(u_{s,c})\,Q_{\text{full},c}$.
- Steering has priority (priority valve), and the rest is shared between boom and bucket in proportion to their demands.

$$
Q_s = \min(|Q_s^d|, Q_p),\qquad
\sigma = \min\!\Big(1, \frac{Q_p - Q_s}{|Q_\text{boom}^d| + |Q_\text{bucket}^d|}\Big),\qquad Q_c = \sigma\,Q_c^d
$$

- Joint angular velocity: $\dot q_c = \dfrac{Q_c}{Q_{\text{full},c}}\,\omega_{\text{full},c}^{\pm}$ (separate values for raise and lower).

![Valve characteristic, spool lag, and flow with all three levers fully open](images/algorithms/drive_valve_flow.png)

Figure: hydraulics of the drive model `WheelLoaderDrive` (values are provisional). Top left: flow fraction $\phi(u)$ (dead band 0.08, $\gamma$ = 1.5). Top right: spool lag when the boom lever is moved in steps ($\tau_v$ = 0.08 s). Bottom: flow with all three levers fully open. Steering takes 60 L/min first, and the rest (28 at idle, 171 L/min at max engine speed) is shared between boom and bucket in proportion to demand. The dashed lines are the demands at full opening (`scripts/docs_figures/algorithms.py valve`).

### 7.3 Pressure and relief

- From physics, the load of each joint receiving flow, $\ell_c = |\tau_c| / \tau_{\text{lim},c} \in [0, 1]$, is received. $\ell = \max_c \ell_c$.

$$
p = p_\text{standby} + (p_\text{relief} - p_\text{standby})\,\ell,\qquad
f_\text{hyd} = \min\!\Big(1, \frac{\sum|Q_c|}{Q_p}\Big)\,\ell
$$

- The pressure is capped at the relief pressure. The joint force limit $\tau_{\text{lim},c}$ (the value at relief pressure) is used as the joint force limit in the Genesis WL (`control_mode="machine"`) (§11.1). The Mock treats the load as 0.

### 7.4 Travel and brakes

- Throttle $\theta = (n - n_\text{idle})/(n_\text{max} - n_\text{idle})$. Forward/reverse lever $d \in \{-1, 0, 1\}$.

$$
F_t = d\,F_\text{stall}\,\big(c + (1 - c)\max(\theta, 0)\big)\,\operatorname{clip}\!\Big(1 - \frac{d\,v}{v_\text{top}},\ 0,\ 1.2\Big)
$$

  $c$ is the creep fraction. In neutral or with the parking brake, $F_t = 0$. This approximates the torque converter and automatic transmission together.
- Brake force $F_b = b\,F_\text{brake} + F_\text{park}\,[\text{parking}]$, rolling resistance $F_r = C_{rr}\,m\,g$.
- Point-mass speed update (for the Mock and tests, `longitudinal_step`). Brakes and rolling resistance oppose motion and can hold a stopped machine.

$$
v_1 = v + \frac{F_t}{m}\Delta t,\qquad
v' = \begin{cases} 0 & |v_1| \le \dfrac{F_b + F_r}{m}\Delta t \\ v_1 - \operatorname{sign}(v_1)\dfrac{F_b + F_r}{m}\Delta t & \text{otherwise}\end{cases}
$$

![Traction force versus vehicle speed, and engine speed response when the accelerator is pressed](images/algorithms/drive_traction_engine.png)

Figure: travel and engine of the drive model (all values are provisional and not compared with a real machine). Left: forward traction force $F_t$ versus vehicle speed, for accelerator 0 (creep), 0.5 and 1; it becomes 0 at $v_\text{top}$ = 10 m/s. The red dashed line is full braking and the dotted line is rolling resistance. Right: engine speed when the accelerator goes 0 → 1 in 0.5 s. When the boom and bucket are driven at relief pressure, droop lowers the speed by about 250 rpm (even at idle, it drops below idle speed) (`scripts/docs_figures/algorithms.py traction`).

### 7.5 Parameters (all provisional)

| Name | Value | Name | Value |
|---|---|---|---|
| Mass | 21900 kg | Idle / max engine speed | 800 / 2100 rpm |
| $\tau_e$ | 0.5 s | Droop | 250 rpm |
| Pump displacement $D$ | 0.11 L/rev (231 L/min at 2100 rpm) | $\tau_v$ | 0.08 s |
| Dead band $\delta$, power $\gamma$ | 0.08, 1.5 | Full flow (steering / boom / bucket) | 60 / 180 / 140 L/min |
| Angular velocity at full flow (up / down) | steering 0.5 / 0.5, boom 0.35 / 0.45, bucket 0.8 / 0.9 rad/s | Standby / relief pressure | 25 / 280 bar |
| Force limit (at relief) | steering 4e5, boom 1e6, bucket 4e5 N·m | Stall traction force | 160 kN |
| Creep | 0.12 | $v_\text{top}$ | 10 m/s |
| Brake / parking | 180 / 120 kN | $C_{rr}$ | 0.03 |

`MockMachineBackend` (`backends/mock_machine.py`) advances the output of this model with point-mass speed and joint-angle integration (fixed joint ranges). It does not use a physics engine.

### 7.6 Does the machine stall when digging in with angular velocity commands? (cad_wl)

Question: when joints are commanded by angular velocity (`joint_rate`), do the bucket or boom stop because they lose against the digging resistance?

- Path: RAW `wl_joint_rate_example` (rad/s, m/s) → `MachineIoBackend` (direct path without ROS, [machine_io.md](machine_io.md) §8) → `servo_rate` (model of the machine's low-level controller) → levers → `WheelLoaderDrive` (flow, relief) → Genesis joints. The force range is ±`effort_limit` (§11.1). The T0 reaction force (§1.9) acts on the bucket as a wrench every tick, and contacts with the rigid grain pool are added.
- Command (one run per case, Genesis CPU, no cameras, SIM time):
  `PYTHONPATH=src python scripts/measure_dig_stall.py --case <case> [--penetration 2.5] [--curl-time 0] --out docs/bench/dig_stall_cad_wl/<case>.csv`
- Test script (not a policy; it uses the ground-truth cutting-edge position for switching): (1) boom to digging height, bucket floor to 0.06 rad edge-down. (2) Forward at 1.5 m/s until the cutting edge is `--penetration` m into the pile from its foot. (3) curl: `bucket_rate` +0.5 rad/s for 3 s while pushing forward at 0.5 m/s. (4) raise: `boom_rate` +0.25 rad/s for 4 s while pushing forward at 0.5 m/s.
- Stall criterion: while the command is held, the actual angular velocity stays below 10% of the command for 0.2 s (from 0.5 s after the start of the segment). If the joint is within 0.02 rad of its stop, it is "stopped at the stop" and not counted as a stall from digging. The cad_wl stops are bucket −1.745 / 0.698 rad and boom 0 / 1.484 rad (URDF).
- Results: [bench/dig_stall_cad_wl/](bench/dig_stall_cad_wl/) (`*.json` are summaries; `soil.csv` and `soil_high.csv` are 100 Hz time series).

| Case | Condition | Bucket curl (command 0.5) | Boom raise (command 0.25) | Max T0 resistance (before clamp) | Load (T0, end of curl; for soil_high_raise, end of raise) |
|---|---|---|---|---|---|
| soil | Default pile 2.2 m, cutting edge 1.0 m, with rigid grains | Min 0.488 rad/s until the stop. 193 bar at the stop (0.705 rad, 1.67 s after the start of curl) | Does not stall. Min 0.198, mean 0.248 rad/s. Max 197 bar (load 0.29) | 81 kN | 2.63 m³ |
| crushed_stone | Same, crushed stone | Min 0.436 until the stop. 197 bar at the stop | Does not stall. Min 0.200, mean 0.248 | 93 kN | 2.24 m³ |
| soil_t0 | soil with `grain_pool` 0 (T0 only) | Min 0.486 until the stop. 191 bar at the stop | Does not stall. Min 0.198, mean 0.248 | 88 kN | 2.81 m³ |
| soil_high | Pile 3.5 m (radius 5.5 m), cutting edge 2.5 m | Min 0.328 until the stop, max 159 bar outside the stop. 227 bar at the stop, max 259 bar in curl | Does not stall. Min 0.209, mean 0.249 | 403 kN | 4.92 m³ |
| soil_high_raise | soil_high without curl (boom raised with the bucket flat) | — | Does not stall. Min 0.150, mean 0.251. Max 222 bar (load 0.77) | 394 kN | 3.61 m³ |
| air | No pile | Min 0.488 until the stop. 186 bar at the stop | Does not stall. Min 0.242 | 0 | 0 |
| ground | No pile; instead of curl, dump −0.5 rad/s to push the cutting edge into the ground | Does not stall (mean −0.495). The cutting edge stayed at z = −0.002 to 0.016 m, and the front body pitch changes by 0.27 rad (most likely the front lifting because the cutting edge is supported by the ground) | Does not stall | 0 | 0 |

- **No case stalls from digging resistance.** Every curl stop happens only when the bucket hits its stop (0.698 rad), in all 5 cases with curl 1.67–1.71 s after the start of curl. The pressure at the stop is 186–227 bar at the time of the check. ground moves to −1.53 rad on the dump side and does not reach the stop (−1.745 rad).
- What slows down under high resistance is **travel**. In the soil_high approach, the passive earth pressure is about 225 kN and the T0 resistance before clamp about 323 kN (means over the last 2 s), and the vehicle speed is 0.99 m/s against a command of 1.5 m/s.
- During the approach (levers in neutral), the bucket load reaches 0.78–0.91 in every case, including air (0.81), so on cad_wl this is not caused by the soil. The figure also shows short bucket-rate spikes during the approach. The estimated pump pressure in the approach was 25 bar (median; up to 48–93 bar during the first 0.2 s, until the preparation levers returned). The estimate only looks at joints receiving flow (§7.3; joints held by check valves are not counted).
- Why the machine did not stall (judged from the equations and data):
  1. The force limits are larger than the resistance torque. In the soil_high curl, the bucket load (control force ÷ limit) was at most 0.52 outside the stop, 0.50 at the 95th percentile. The boom in soil_high_raise was at most 0.77, 0.68 at the 95th percentile.
  2. The T0 resistance is clamped at 250 kN (in soil_high it reached 403 kN before the clamp, and the clamp was applied).
  3. The cutting and passive earth pressure terms get their direction by multiplying the cutting-edge velocity by $v/\sqrt{|v|^2 + 0.05^2}$, and the cutting depth is built from the per-tick cut amount (§1.9). When the cutting edge stops, these two terms become small. The resistance does not keep holding a bucket that is not moving; only the weight of the load remains. However, while the machine pushes forward, the cutting-edge velocity does not become 0.
- How large the resistance would need to be to stall (computation only; coefficients were not changed): from the load in air $\ell_\text{air}$ and the load while digging $\ell$, the factor $k$ by which the resistance must be multiplied to bring the load to 1 is $k = (1 - \ell_\text{air})/(\ell - \ell_\text{air})$. This is a rough estimate that assumes linearity and ignores the clamp and the speed dependence.
  - Bucket (soil_high curl): $k \approx 2.0$ (from the max) to 2.1 (from the 95th percentile).
  - Boom (soil_high_raise): $k \approx 1.3$ (from the max) to 1.5 (from the 95th percentile).
  - Since the resistance is already at the 250 kN clamp in soil_high, neither is reachable without raising the clamp.
- Notes:
  - **All values are provisional.** The force limits (bucket 4e5, boom 1e6 N·m), flows, relief pressure 280 bar, `servo_rate` gains, and T0 coefficients (soil cutting 40 kN/m², filling 8 kN/m³) are not matched to a real machine. The conclusion of stalling or not stalling is also a result of these values.
  - The T0 resistance is the provisional equation `cut_resistance × width × depth + fill_resistance × load + passive earth pressure`, not a well-founded equation such as FEE (Fundamental Earthmoving Equation).
  - One run per case. Only one pile shape, one penetration depth and one pushing speed were tried.
  - In the kinematic motion model, the machines of §6 (excavator etc.) only record the resistance and never stall. In the dynamic motion model, the resistance is applied to the tool only in the direction that opposes motion, and cut at 1.25 times the machine weight (`REACTION_CLAMP_W`).

![Joint angular velocity, pump pressure, T0 resistance, angles, vehicle speed and load when digging into a pile with angular velocity commands](images/algorithms/joint_rate_dig_stall.png)

Figure: results of driving the Genesis cad_wl (CPU) with RAW commands of `wl_joint_rate_example`. Left: default pile (soil); right: going deep into a high pile (soil_high). From the top: joint angular velocity (dashed is the command), estimated pump pressure, T0 resistance (before clamp), joint angles (dotted is the bucket stop), and vehicle speed (dashed is the command) and T0 load. In curl and raise, from 0.5 s after the start of each segment, there is no interval in which digging resistance made the angular velocity drop below 10% of the command. The angular velocity became 0 in the second half of curl because the bucket hit its stop (`scripts/docs_figures/algorithms.py dig_stall`, data in `docs/bench/dig_stall_cad_wl/`).

## 8. Rendering pipeline

Location: `src/coaria/backends/wl_visuals.py`, `render_setup.py`, `raytrace_mirror.py`, `src/coaria/rendering/`. The renderers themselves are described in [architecture.md §8](architecture.md#8-renderers).

### 8.1 Display meshes (no scene rebuild)

- Terrain: split into tiles of 32 × 32 cells (`TerrainTiles`), and only tiles whose height changed by more than 1e-4 m are rebuilt as debug meshes. If the terrain revision does not change, nothing is done. To avoid z-fighting with the floor, the display alone is raised by +2 cm.
- Payload: a heap-shaped mesh built from the cross-section of `fill_polygon` (§1.10) (`coaria.rendering.payload_heap.heap_surface`, `scene_assets.heap_mesh`). It is shared by the wheel loader (`WLVisuals`), the multi-machine demo (`genesis_fleet`) and the site scene (`genesis_site`) (`payload_heap` in `backends/parts/scene_draw.py`). It is display only and does not change the ledger or physics. The per-column part (column range, distance to the walls, bisection for the heap height) also runs as a numba kernel (matches within rounding; `COARIA_PAYLOAD_HEAP_KERNEL=numpy` selects NumPy).
  - The cross-section is split into columns along gravity (32 columns), and the bottom and top of each column are found. The part of the top above the bucket outline (the heap, mean height $e$ of a column) becomes a loaf across the width under shoulders from the side plates: the smooth minimum of $c\,(1 - (y/w)^4)$ and $1.5\tan\varphi\,(w - |y|)$, where $w$ is the drawn half width and $c$ is chosen so that the mean across the width (trapezoid rule, as the mesh) is $e$. A column with more than 0.95 times what the shoulders hold ($0.95 \cdot 1.5\tan\varphi\,w/2$) is clipped to that: in such frames the drawn volume is below the ledger (display only). At the side plates it stays inside the outline, and no flat face stands outside the side plates.
  - The cross-section to draw is computed from `BucketGeometry.inner_profile_xz` (the inner faces of the plates) if present, else `shell_profile_xz` (the visible shell). For cad_wl, the ledger outline (convex hull of the mesh vertices with $x \ge -0.12$, cross-section area 1.45 m²) includes the bracket behind the back plate and extends about 0.3 m behind the back plate. When there is no inner outline, the convex hull of vertices near the side plates ($|y| > 1$ m) (1.23 m²) is used for display so that the load is not drawn behind the back of the bucket. The ledger and capacity keep the ledger outline (the part that does not fit in the display outline is drawn as a heap above the opening). The particle collision plates of cad_wl, cad_backhoe and cad_backhoe20 lie inside the shell (or the ledger outline), with their inner faces on the inner outline at mid-width ([granular_entities.md §3.3](granular_entities.md#33-collision)).
  - On the free surface (tops that do not follow the outline walls; the opening edge is a free surface), a bulge with zero mean across the width (0.1 times the angle-of-repose rise measured over the half width, max 0.12 m; about 0.1 m for cad_wl, with the center 0.3 m higher than at the side plates) and smooth noise (sum of plane waves, fixed seed; standard deviation up to 0.35 times the max diameter for coarse rock, 3 cm for soil and crushed stone, and up to 5 % of the width for small buckets) are added. They are 0 where the surface follows the side plates and walls. The volume of each column is matched back to the original cross-section.
  - The color is the material color multiplied by separate noise (±9 %, ±5 % for soil and crushed stone).
  - For coarse rock, display rocks are placed only on the top surface of the heap (`payload_rock_select`). 1500 candidates are fixed in top-surface coordinates (fraction along the column direction, fraction across the width). Those on the free surface with material of at least the rock radius below are chosen in order, up to 30 per 1 m² of free-surface area (max 300). Centers are sunk 0.3 times the radius below the top surface.
- Material dropped on the ground by dumping: drawn with the terrain mesh. The dropped amount accumulates in the height field as the angle-of-repose heap of §1.7, so it looks like a heap.
- Rocks on the terrain: display instances on the soil (updated at 5 Hz or less).
- Bed payload: rebuilt only when the revision of the bed height field changes. In `scene_assets.vessel_load_mesh`, a ring of vertices on the inner faces of the walls (`bed_box`) is added outside the grid of cell centers (at the height of the border cells), and vertical faces (a skirt) go down from that ring to the floor. With the grid faces alone, the surface ends 5 cm from the walls (9 cm on the +y side), there is nothing under the border above the rim, and the heap looks hollow. The skirt below the rim is hidden by the walls.
- Background (quarry pit, former riverbed gravel pit, stockpiles, plant): static meshes placed only once at the start (`scene_assets.py`).

### 8.2 Cameras

- The presets (`side`, `front`, `chase`, `closeup`, `overview`, `cab`) set the position and look-at point from the rear body pose and the bucket position. Field of view 55°, far plane 600 m.
- `up=(0, 0, 1)` is set explicitly, because when it is omitted Genesis uses the y axis of the previous pose and the roll depends on the pose history. Sync and async images with the same acquisition time match pixel for pixel (`tests/test_async_render.py`).

![Images of the same time from the six wheel loader camera presets](images/algorithms/camera_presets.jpg)

Figure: the same time during crowd captured with the six presets (side / front / chase / closeup / overview / cab). cad_wl, plant cad, fast quality, 640×360, one run (`scripts/docs_figures/genesis_shots.py camera_presets`).

#### Ego camera (`ego`, for policies such as VLA)

`cab` looks at the bucket, so it follows the work equipment. `front` is a fixed view from outside the machine. Neither is a camera fixed to the machine. `ego` is a forward-facing camera fixed to the machine frame; it corresponds to what a camera mounted on a real machine sees (the contract is "Policy cameras" in [interface_contract.md](interface_contract.md)).

- Mount (`coaria.robots.camera_mounts.EGO_MOUNTS`): xyz and rpy in the parent frame (positive pitch is downward) and the vertical field of view. The parent is the rear body (the side with the cab) for the wheel loader, the upper swing structure for the hydraulic excavator, and the body for the bulldozer and dump truck. The values are provisional.
- Pose (`coaria.rendering.ego_camera.ego_pose`, NumPy only): $T_\text{cam} = T_\text{parent}\,T_\text{mount}$. The position is the translation of $T_\text{cam}$, the look-at point is position + x axis, and up is the z axis. Because up is the camera z axis and not world up, the image tilts when the body tilts. Moving the work equipment does not change the position or direction (`tests/test_ego_camera.py`).
- The parent is the main body pose of `genesis_wl` (center of the rear axle) for the wheel loader; `SiteSimulator.base_T()` (including pitch and roll fitted to the ground) and the NumPy forward kinematics `link_T` for the machines of the site scene; and each machine's `base_T` / `link_T` / truck pose for the multi-machine demo. No extra queries to Genesis are made. The camera is created only once before build, and only `set_pose` is called every frame.
- The site scene and the multi-machine demo also set `up` explicitly.

| Machine | Parent | xyz [m] | Pitch [°] | Vertical field of view [°] |
|---|---|---|---|---|
| cad_wl | Rear body | (1.78, 0, 2.60) | 12 | 62 |
| cad_backhoe | swing_link | (0.85, 0.40, 1.70) | 22 | 72 |
| cad_backhoe20 | swing_link | (1.85, 0.90, 1.55) | 22 | 72 |
| cad_dozer | Body | (1.95, 0, 2.30) | 42 | 75 |
| cad_truck | Body | (5.05, 0, 2.70) | 10 | 55 |

The cad_dozer camera is at the front edge of the hood, not on the roof, because from the roof most of the blade during pushing is hidden behind the precleaner, exhaust pipe and lift cylinders. Pitch 42° and field of view 75° keep the top of the blade in the image during pushing.

![ego camera: cad_wl crowd and reverse (after scooping), cad_backhoe digging and dumping, cad_dozer pushing, cad_truck loading](images/algorithms/ego_cameras.jpg)

Figure: `ego` images. fast quality, 640×360, one run per machine (`scripts/docs_figures/genesis_shots.py ego_cameras`).

![ego and chase of cad_backhoe at the same time](images/algorithms/ego_vs_chase.jpg)

Figure: the same moment of cad_backhoe digging captured with `ego` (left) and `chase` (right). The boom appears on the right because the camera is on the cab side (left).

#### ego in the demo videos

Each demo of the public models was recorded with 4 views, one of which is `ego` (fast quality, 640×360). The two figures below were made from those videos. The wheel loader and multi-machine runs include the rigid grain pool default. `*_ego.mp4` corresponds to the images a VLA policy sees (same resolution, 20 Hz).

![ego in the demo of each machine](images/algorithms/ego_demo_views.jpg)

Figure: `ego` in the demo videos. cad_wl digging (raise) and loading into the dump truck, cad_backhoe digging, cad_dozer pushing, cad_truck moving to the conveyor, and the excavator of the multi-machine demo (loading dump truck A). For the wheel loader, the linkage and bucket block the center of the image when the bucket is raised. This is the position seen from the cab, so it is left as is.

![Four views of the multi-machine demo](images/algorithms/ego_fleet_grid.jpg)

Figure: four images at the same time from the multi-machine demo (`run_fleet.py --models cad --cameras overview,ego_excavator,ego_loader,ego_truck_b`). Dump truck B stops in reverse, so the forward-facing `ego_truck_b` does not show the loading.

The figures were made with `scripts/docs_figures/ego_demo_frames.py` (it only selects frames from the videos and arranges them; Genesis is not used).

Usage: `run_dig.py --cameras ego`, `run_truck_loading.py --cameras ego`, `run_site.py --machine cad_backhoe --cameras ego`, `run_fleet.py --cameras ego_excavator,ego_loader,ego_truck_a,ego_truck_b`. The rendering time added by one camera has not been measured.

### 8.3 Terrain display color (`rendering/shading.py`)

`fast` uses the conventional colors (height shading + white noise). `balanced` and above (`terrain_detail`) apply the following.

| Effect | Equation (factor on the color) |
|---|---|
| Multi-scale noise | $1 + 0.10\,N_\text{fractal}$ (scales 1, 4, 16, 48 cells) |
| Slope | With gradient $g = \min(\lVert\nabla h\rVert/1.2, 1)$: $1 - 0.14g$, red $+5\%g$, blue $-5\%g$ |
| Hollows | With the Laplacian $\nabla^2 h$: $1 - 0.10\min(\nabla^2 h / 8, 1)$ |
| Dug and filled areas | Darker, wet color by the change from the start $\min(\lvert h - h_0\rvert/0.05, 1)$ |

Display only; physics and the ledger are not changed.

### 8.4 Camera image post-processing (`rendering/camera_model.py`)

Converts the rendered RGB into a camera-like 8-bit image. Processing order (in linear light):

1. Sky and haze (rasterizer with `--quality camera` only, uses depth): haze weight $a = 1 - e^{-d/d_h}$ ($d_h = 450$ m). The sky is a per-row gradient of the image.
2. Downscaling (when rendering at 2x, box filter).
3. Lens distortion $r' = r(1 + k_1 r^2 + k_2 r^4)$ (scaled up so that the corners stay inside the image) and lateral chromatic aberration (R and B shifted in opposite directions).
4. Defocus blur (Gaussian).
5. Exposure $2^{EV}$, white balance (R and B gains), vignetting $1 - v\,r^3$.
6. Saturation (scales the difference from luminance in linear light).
7. Shot noise and read noise: $\sigma = \sqrt{x\,k_\text{shot} + \sigma_\text{read}^2}$.
8. sRGB ($\gamma = 2.2$) and the contrast S-curve $(1 - c)\,y + c\,y^2(3 - 2y)$ in one table.
9. JPEG compression and decoding (quality 80–95).

- The ranges (`CameraModelRanges.mild` / `full`) are provisional and not matched to real cameras. With `randomize`, values are drawn from the ranges per camera (reproducible with a seed). Otherwise, the midpoints of the ranges are used.
- The acquisition time stays the render time. Post-processing time is not included in the sensor time model.
- Depth is used only to draw sky and haze in the image.
- Implementation: everything except the JPEG round trip (step 9, still PIL) also runs as numba parallel kernels (the same float32 operations in the same order; differences of at most 1 in the uint8 output). `COARIA_CAMERA_KERNEL=numpy` selects NumPy, and the thread count is `COARIA_CAMERA_THREADS`.

![Four results of applying the camera image post-processing to the same image](images/algorithms/camera_model_variants.jpg)

Figure: `CameraModel` applied to a cad_wl rendering (the chase camera at the bottom left of `images/wl_cad_wl_crowd.jpg`). Top left is the input, top right is the midpoint of `mild`, and the bottom shows two draws from the `full` ranges (exposure, distortion, white balance, vignetting, noise and JPEG change). Depth is not passed, so sky and haze are not drawn. The input is a saved JPEG (`scripts/docs_figures/algorithms.py camera_model`, fixed seed).

### 8.5 Asynchronous rendering

The render worker (`wl_render_worker.py`) performs all of the processing above. The protocol and timing are in [architecture.md §6](architecture.md#6-processes-and-threads).

### 8.6 Mirroring to the ray tracer (`raytrace_mirror.py`)

- Palette: colors with 64 levels per channel are laid out one texel each in a 512 × 512 image (8 × 8 tiles; within a tile, x is blue and y is green).
- Each face is assigned the uv of the texel closest to the mean of its vertex colors. Normals are copied from the original mesh.
- Per key, the surface and shape are created only the first time, and after that only vertices and uv are updated (`update_deformable`). Recreating with the same name crashed LuisaRender. To remove one, it is turned into degenerate triangles placed underground.

## 9. Scripted policies

The policies use only the `Observation` (joint angles, vehicle speed) and scenario values known before the work. They do not use ground truth of the terrain or the load. The parameters are provisional values for the scenarios.

### 9.1 Digging (`policies/wheel_loader_dig.py`)

State machine: `prepare` → `approach` → `crowd` → `curl` → `reverse` → `dump_raise` → `dump` → `done`.

- Joint tracking is proportional with saturation: $\dot q_\text{cmd} = \operatorname{clip}(k\,(q^* - q), \pm\ell)$.
- The angle of the bucket floor to the ground is approximated as $\beta = q_\text{boom} + q_\text{bucket}$ (curl is positive).
- `prepare`: the boom to the digging angle `dig_boom` (a per-machine calibration value, §9.5), and $\beta$ to $-$`attack` (cutting edge slightly down).
- `approach`: forward at 1.5 m/s. Goes to `crowd` when the travel distance (integral of vehicle speed) reaches `approach_distance` or when the machine stalls (below 0.25 m/s for 0.8 s).
- `crowd`: still moving forward at 0.8 m/s, the boom and bucket are raised at constant angular velocities. Goes to `curl` when $\beta \ge 0.7\,\beta_\text{curl}$ or after 4 s.
- `curl`, `reverse`, `dump`: curls into the carry pose, reverses, raises the boom and tilts the bucket back.
- `approach_distance` is determined from the foot of the pile, a penetration of 3 m and the cutting-edge x in the start pose (`run_dig.py`).

![Time series of the cad_wl dig cycle (phase, vehicle speed, articulation, boom, bucket, cutting edge, load, reaction force)](images/cad_wl_plot_motion.jpg)

Figure: a dig cycle of the Genesis cad_wl (soil, dynamic motion model) running `WheelLoaderDigPolicy`. The background color is the state machine phase; the panels show vehicle speed, articulation, boom, bucket, cutting-edge position, load and terrain reaction force (`scripts/plot_dig.py`, one run). There are 8 panels and they are small, so zoom in on a smartphone.

### 9.2 Truck loading (`policies/truck_loading.py`)

State machine for V-shaped loading:

`prepare` → `approach` → `crowd` → `curl` → `reverse_turn` → `to_truck` → `dump` → `back_off` → (next pass) `return_turn` → `prepare_dig` → `approach` … (last) `park` → `done`

**Dead reckoning (rear axle position)**. From the kinematics of an articulated vehicle, using vehicle speed $v$ and articulation angle $\gamma$. $L_r$ is the distance from the rear axle to the articulation joint, and $L_f$ from the articulation joint to the front axle (from the URDF, `LoaderGeometry`).

$$
\omega = \kappa\,\frac{v\sin\gamma - L_f\,\dot\gamma}{L_r\cos\gamma + L_f},\qquad
\psi_m = \psi + \tfrac12\omega\Delta t,\quad
x \mathrel{+}= v\cos\psi_m\,\Delta t,\quad y \mathrel{+}= v\sin\psi_m\,\Delta t
$$

- $\kappa$ = `yaw_rate_scale` = 0.94. A value specific to this simulator, determined by comparison with the simulator's ground truth (it includes tire slip and similar effects). A real machine needs its own calibration.
- Neither GNSS nor ground truth is used.

**Line following** (`_follow`): from the lateral offset $e$ of the front axle from the line and the look-ahead distance $L_a$ (2.5 m),

$$
\psi_d = \psi_\text{line} - \operatorname{atan2}(e, L_a),\qquad
\gamma_\text{cmd} = \operatorname{clip}\big(\gamma + 1.2\,\operatorname{wrap}(\psi_d - (\psi + \gamma)),\ \pm 0.698\big)
$$

$\pm 0.698$ rad is ±40° (`coaria.machines.wheel_loader.ARTICULATION_LIMIT_RAD`).

**Dump position** (`dump_goal`): the rear axle position, perpendicular to the side of the truck, at which the front wheels are `side_gap` (0.35 m) short of the side. Each pass targets the front or rear of the bed (±0.9 m).

Main measures:

- No articulation during the first 1 m of reversing (`breakout`). Articulating while the bucket was still stuck in the pile swung the rear body and made the dead reckoning drift a lot.
- The boom is not lowered until the cutting edge is clear of the truck side. After the last pass, the machine reverses until the lowered cutting edge is 1 m away from the side.
- In `to_truck`, if the boom is not raised by the time 3 m remain, the machine stops and waits.

### 9.3 Excavator, bulldozer and dump truck (`policies/site_scripts.py`)

The inputs are time, body pose (equivalent to GNSS), vehicle speed, joint angles and known scenario positions. The output is the provisional `SiteDriveCommand` (`robots/site_commands.py`; angular velocity commands).

- **Excavator** (`ExcavatorDigPolicy`): repeats swing → penetrate → pull in → curl and lift → swing and dump → return. With `--dig-area` it digs a trench (`ExcavatorTrenchPolicy`, [demo_motion.md](demo_motion.md) §5.1).
  - The bucket pin path $(r, z)$ is solved with the Gauss-Newton method on the URDF forward kinematics (numerical Jacobian, at most ±0.3 rad per update, up to 30 iterations) and used as the boom and arm targets. The bucket is commanded directly.
  - Tracking of targets: $\dot q = k\,(q^* - q)$ ($k$ = 2.5, 4.0 while pulling in).
  - The digging depth increases by `depth_step` every cycle. The pile surface is computed from its known truncated-cone shape.
  - Truck clearance (when `ExcavatorScenario.truck` is given; dump truck A of the multi-machine demo): the boxes of the own machine's CAD collision shapes are compared with the parking position and dimensions (with margin) of the dump truck in the work plan, and swing is stopped or a via pose is used. Details are in §2 of [contacts.md](contacts.md).
- **Bulldozer** (`DozerPushPolicy`): repeats lower blade → push → raise → reverse. Heading is held with $\omega = \operatorname{clip}(2\,\Delta\psi - 0.4\,e_y, \pm 0.3)$. `DozerCutPolicy` cuts the ground of §1.13 in thin layers instead.
- **Dump truck** (cad_truck, `DumpTruckLoadPolicy`): go under the conveyor → load while moving back and forth a little (to spread the load) → wait → carry → tilt the bed → lower it → drive away. Position tracking is $v = \operatorname{clip}(0.8\,e_x, \pm v_\text{max})$.

![Side view of the cad_backhoe arm fitted to five targets with ExcavatorIK](images/algorithms/excavator_ik.png)

Figure: five bucket pin targets (×) on the pull-in path of cad_backhoe (assets/models) solved with `ExcavatorIK.solve`, drawn with the boom, arm and bucket pin joint positions and the bucket cross-section. The targets are built from the first-cycle equations of the cad_backhoe scenario in `site_scenarios.py`, using the previous solution as the initial value. The error is 0.1 mm or less. The pile is the known shape (truncated cone) that the policy uses (`scripts/docs_figures/algorithms.py excavator_ik`).

### 9.4 Multi-machine coordination (`backends/genesis_fleet.py`)

- One terrain is shared by an excavator, a wheel loader and two dump trucks. The per-tool state is swapped with `_ToolSlot`.
- The wheel loader is a `KinematicLoader` and moves with the same articulated-vehicle equations as §9.2 ($\kappa = 1$, because there is no slip). It moves with the contract `Observation` / `Action`, so `TruckLoadingPolicy` runs as is. The body is placed on the highest ground under the rear and front axles (pitch only). This is the kinematic motion model (`--motion kinematic`); in the default dynamic motion model the loader is a rigid body (`fleet_physical.PhysicalLoader`).
- In the dynamic motion model (`FleetConfig.motion="dynamic"`, `--motion dynamic`), the excavator is a `site_unit.CrawlerUnit` with the body `site_physical.PhysicalSiteCrawler` (the cad_backhoe roller crawler of §6) and the wheel loader is `fleet_physical.PhysicalLoader` (the physical wheel loader of `genesis_wl`); both are solved by physics in the shared scene. The dump trucks (`site_unit.TruckUnit`) are rigid bodies in both motion models. In both, commands, terrain interaction and the tool reactions that oppose motion are set before the scene step, and the state is read after it ([architecture.md §5.3](architecture.md#53-genesis_site-and-genesis_fleet)).
- The dump trucks follow their routes with a `RouteDriver` each (`policies/truck_route.py`): from the pose of the truck it gives a forward speed (ramped from its own last command) and a yaw rate 20 times a second, and `wheel_command` turns them into wheel speeds.
- Dispatch signals, given by `FleetDirector` (`policies/fleet_demo.py`; assuming machine-to-machine communication; they do not feed ground truth to the policies):
  - `ExcavatorDigPolicy.dump_ready`: waits holding the scooped soil until dump truck A stops.
  - `TruckLoadingPolicy.truck_ready`: stops 6 m short of the truck until dump truck B stops.
  - When the last loading is done, the dump truck is told to depart.
- There is no collision detection between machines, or between the machines in the kinematic motion model and the trucks. Interference is avoided by routes and placement.

- Images and a phase-time plot from runs with the public CAD models are in [demo_motion.md §6](demo_motion.md#6-multi-machine-demo-run_fleetpy).

### 9.5 Calibration scripts

- `scripts/calibrate_dig_boom.py`: measures the minimum boom angle at which load is on the front wheels and the bucket leaves the ground (`dig_boom`), and the cutting-edge x at that time (`edge_x0`), and puts them into `WheelLoaderSpec`.
- `scripts/calibrate_bucket_kinematics.py`: with the bucket floor horizontal, shows the cutting-edge height for each boom angle.

## 10. CAD model normalization

Location: `src/coaria/robots/cad_models.py`.

The URDFs in assets/models (exported from CAD) are left unchanged, and a copy for the simulator is made.

1. **World transforms at the zero pose**: following the joint `origin` from the root link, the world transform $T_\ell^\text{CAD}$ of each link is found.
2. **New link frames**: the origin (joint position) is kept, and the orientation is aligned with the world axes (x forward, z up). Only wheels have z along the axle (+y). The root and the links fixed to the root at the same position are moved to `root_origin` (the center of the rear axle for the wheel loader, the ground at the center of the bed for the dump truck).

$$
T_\ell^\text{new} = \big(R_\ell,\ p_\ell\big),\qquad R_\ell = I\ \text{or}\ R_\text{wheel}
$$

3. **Baking**: the mesh and inertia origins are mapped into the new frames with $\big(T_\ell^\text{new}\big)^{-1} T_\ell^\text{CAD}$. Joint axes and origins are rewritten in the same way.
4. **Signs**: from the direction of the joint axis in the world, $a_w = R_\ell^\text{CAD} a$, a sign $\pm 1$ is chosen to match the COARIA convention (boom raise positive, bucket curl positive, articulation left positive, wheels positive when rolling forward). `flip` joints are reversed, and their joint ranges and `mimic` coefficients are reversed with them.
5. **Decimation**: faces are reduced with `fast_simplification`. For display, 12 % of the original (1,500–40,000 faces per mesh); for collision, 1,500 faces. Wheel collision uses cylinders, and display-only linkage parts have no collision. The result is created only once in `outputs/cache/cad_models/<name>_<hash>/`. The hash is built from the format version, the model definition, the URDF, and the mesh names, sizes and modification times.
6. **Coloring** (`Paint`): disconnected groups of faces in the STL (CAD parts) are selected by their bounding boxes (in the normalized frame, tolerance 0.01 m), split into separate `<visual>` elements and colored. If the number found does not match, it stops with an error.
7. **Linkage display** (`LinkageSolver`): cylinders that are not `mimic` are solved from the driven links.
   - Rotating rods: the angle at which the cylinder and rod keep pointing at each other's pins is found as the signed angle about the joint axis $\operatorname{atan2}\big(k\cdot(a\times b), a\cdot b\big)$ ($a, b$ are the components perpendicular to the axis).
   - Prismatic rods: the extension is found from the distance to the mounting point.

- Dimensions, masses and joint ranges are the exported values and are provisional. Only the dump-side limit of the wheel loader bucket was widened to −100° (−1.745 rad).
- The display linkage stays as linear `mimic`, so the geometry is not exact in extreme poses.

- A figure of the four normalized machine types displayed in Genesis is in [extending/machines.md §4](extending/machines.md#4-registering-your-own-cad-model-robotscad_modelspy).

## 11. Machine-level drive and setpoint tracking

### 11.1 Machine-level drive of the Genesis wheel loader

Location: `DynamicLoader.apply_machine` and `_apply_wheels` in `backends/parts/loader_dynamics.py`. Used only when `control_mode="machine"`.

- **Input selection** (`_take_command` in `backends/genesis_wl.py`): if there is a valid command, its value (`ACTIVE`). On expiry, the schema `fallback` (brake 1, forward/reverse lever neutral) and `EXPIRED`. This is a simulation convention.
- **Quantities passed to the drive model** (`WheelLoaderDrive.update` of §7):
  - Vehicle speed $v = r\,\bar\omega$ (mean of the 4 wheel rotation speeds × wheel radius).
  - Joint load $\ell_c = |\tau_c| / \tau_{\text{lim},c}$. $\tau_c$ is Genesis `get_dofs_control_force` (the control force of the previous tick).
  - The drive model mass is the URDF mass (`get_mass()`) when there are no `drive_params`.

#### Wheels

$n$ is the number of wheels (4).

$$
\tau_\text{drive} = \frac{F_t}{n}\,r,\qquad \tau_\text{res} = \frac{F_b + F_r}{n}\,r
$$

- The force range is set to $[\tau_\text{drive} - \tau_\text{res},\ \tau_\text{drive} + \tau_\text{res}]$.
- Hold condition: $\big(|\omega| < 0.2\ \text{rad/s}$ or the rotation reversed since the previous tick$\big)$ and $|\tau_\text{drive}| \le \tau_\text{res}$.
  - Held wheels: velocity control with target 0 (`kv` = 1e6). The force stays within the range above, so the wheel is not held beyond the brake force (holding similar to Coulomb friction).
  - Other wheels: force control with $\tau = \tau_\text{drive} - \tau_\text{res}\,\operatorname{sign}(\omega)$.
- Why force control is used: the default integrator of Genesis 1.5.0 (`approximate_implicitfast`) adds $k_v\,h$ as inertia to velocity-controlled joints. It adds this even when the force is pinned at the limit, so acceleration and deceleration become slow (judged from the source).

#### Articulation, boom and bucket

The angular velocity request $\dot q^d_c$ of the drive model is integrated into a position target $q^t_c$.

$$
q^t_c \leftarrow \operatorname{clip}\Big(q^t_c + \dot q^d_c\,\Delta t,\ q_{\min,c},\ q_{\max,c}\Big),\qquad
q^t_c \leftarrow \operatorname{clip}\Big(q^t_c,\ q_c - L_c,\ q_c + L_c\Big),\qquad
L_c = \frac{\tau_{\text{lim},c}}{k_{p,c}} + 0.01
$$

- On the first tick at which the flow becomes 0, the target is set to the current angle $q_c$ (the same as a check valve stopping the cylinder).
- $L_c$ prevents windup. The target does not go beyond "the error at which the force reaches its limit + 0.01 rad".
- Genesis receives the position $q^t_c$ and velocity $\dot q^d_c$ together via `control_dofs_position_velocity`. Gains are $k_p$ = 2e6 / 2e7 / 5e6 and $k_v$ = 2e5 / 2e6 / 5e5 (articulation / boom / bucket). The force range is $\pm\tau_{\text{lim},c}$ (§7.5).
- Why velocity control alone is not used: the Genesis velocity control force is $k_v(\dot q^t - \dot q)$, which does not hold position even with target 0. The boom sinks under gravity (judged from the equation; the amount was not measured).
- The suspension (`*_susp`) and URDF `mimic` joints are not driven.

#### Results

cad_wl, Genesis CPU, flat ground, SIM time (`scripts/measure_machine_response.py`; data [bench/machine_response_cad_wl.csv](bench/machine_response_cad_wl.csv)). The drive model is given the URDF mass of cad_wl (20,526 kg, the same mass is given to the point-mass Mock). The values are results of provisional parameters and are not compared with a real machine.

| Test | Result |
|---|---|
| Accelerator step input (full pedal) | 5.35 / 6.18 / 9.12 m/s after 1 / 2 / 5 s, 9.62 m/s top speed in 12 s (point-mass Mock 4.01 / 6.94 / 9.36 m/s, 9.62). Engine 800 → 2100 rpm, 63% rise time 0.50 s. Creep before the pedal 0.44 m/s |
| Braking from 5.20 m/s | Stops in 0.46 s, 0.60 m, mean deceleration 11.3 m/s² (Mock braking from 5.05 m/s: 0.80 s) |
| Boom raise / lower | 0.350 / −0.450 rad/s, 63% of the steady rate in 0.12 / 0.16 s |
| Bucket curl / dump | 0.800 / −0.900 rad/s, 63% in 0.12 s; stops at the limits 0.698 / −1.745 rad |
| Steering (while stopped) | 0.504 rad/s, stops at the limit 0.698 rad |

![Machine-level response of the Genesis cad_wl, and the response of the Mock given the same input](images/algorithms/machine_response_cad_wl.png)

Figure: blue is the measurement of the Genesis cad_wl (`docs/bench/machine_response_cad_wl.csv`, CPU), and the orange dashed line is the result of giving the same input sequence to the Mock (point mass, `MockMachineBackend`, mass 20,526 kg). Both use the same provisional drive model. The blue speed is the feedback `vehicle_speed` (wheel rotation × radius); the oscillation during acceleration is in this wheel speed. In the braking panel the Mock, replaying the same inputs, is slower when the brake is applied (3.47 m/s against 5.20 m/s for Genesis) because the run-up is short (`scripts/docs_figures/algorithms.py machine_response`).

### 11.2 ROS 2 adapter

Location: `adapters/ros2/` ([ros2.md](ros2.md)). The computational design is about not waiting and not dropping.

- **realtime**: the physics thread advances one tick at a time on the wall-clock period.
  - Commands are received in a `LatestSlot` (one slot). A new command replaces the old one, and the number of replaced commands is returned in feedback as `commands_overwritten`.
  - The state is also put in one slot, and a guard condition wakes the executor. Publishing happens on the executor thread. The physics thread does not wait for ROS calls.
- **lockstep**: advances only through the `step` service.
  - Topic commands go into a bounded FIFO (`CommandFifo`). When it is full, commands are rejected and counted. They are never silently discarded.
  - `step` passes the FIFO commands to the backend in arrival order, passes the command in the request, and advances the specified number of ticks. It can also wait until a specified sequence arrives.
- The validation rules (schema, epoch, expiry, sequence) are those of the backend's `send_command`. The bridge puts the reject count and the last reason in the feedback.

### 11.3 Setpoint tracking

Location: `control/target_tracking.py` (`TargetTracker`, standard library only). The input is `MachineFeedback` and a target `Action`, and the output is a `wheel_loader/0.1` input. The gains (`TrackerParams`) and the model (nominal `WheelLoaderDriveParams`) are provisional. They are tuned on the Mock, and on Genesis they are checked with cad_wl in the measurement below.

- **When there is no target**: if the target is expired or absent, the target vehicle speed is 0, articulation is the current angle, and boom and bucket are 0 (hold).
- **Travel**: the forward/reverse lever is chosen from the sign of the target vehicle speed $v^t$ (neutral if $|v^t| < 0.05$).
  - Neutral: brake $b = \min(1,\ 0.3 + 0.5\,|v|)$.
  - When still moving in the opposite direction faster than 0.2 m/s: neutral with $b = 0.6$ (stop first, then switch).
  - Otherwise: the error in the chosen direction $e = d\,(v^t - v)$ goes through a PI ($k_p = 1.5$, $k_i = 1.5$, integral limited to $[-1, 1]$ against windup), and the output $u \in [-1, 1]$ is the desired traction force (as a fraction of the nominal stall traction force $F_s$). The accelerator is the pedal position that gives that force once the engine speed has settled. The brake cancels the part of the traction force expected at the current engine speed that exceeds the desired force.

$$
u = \operatorname{clip}\Big(k_p\,e + k_i\!\int e\,dt,\ \pm 1\Big),\qquad
F_\text{req} = u\,F_s + F_\text{roll},\qquad
s = \operatorname{clip}\big(1 - d\,v / v_\text{top},\ 0,\ 1.2\big)
$$

$$
a_\text{travel} = \operatorname{clip}\Big(\frac{F_\text{req}/(F_s\,s) - c}{1 - c},\ 0,\ 1\Big),\qquad
b = \operatorname{clip}\Big(\frac{F_s\,\big(c + (1 - c)\,\hat\theta\big)\,s - F_\text{req}}{F_b},\ 0,\ 1\Big)
$$

  - $c$ is the creep fraction (0.12), $F_b$ the brake force, and $F_\text{roll}$ the rolling resistance (all from the nominal `WheelLoaderDriveParams`; the same form as the travel equation in §7.4).
  - $\hat\theta = (\hat n - n_\text{idle}) / (n_\text{max} - n_\text{idle})$ is the engine speed model inside the tracker. It follows the accelerator output of the previous period (including the increase for hydraulics) with a first-order lag of time constant `engine_tau` (0.5 s). The `engine_speed` of the feedback is not used (it cannot be read with a retrofitted sensor suite).
  - This uses the brake to cancel excess traction caused by the engine lag (the speed does not drop immediately when the accelerator is released) and by the engine speed raised for hydraulics. With only a PI that uses accelerator $u$ when $u \ge 0$ and brake $-u$ when $u < 0$, without looking at engine speed, commanding 0.8 m/s while raising the boom makes the vehicle speed overshoot a lot.

![Vehicle speed and inputs when 0.8 m/s is commanded while raising the boom](images/algorithms/tracker_overshoot_cad_wl.png)

Figure: on flat ground, the tracker was run at 20 Hz (the same as the external topic bridge); from t = 0.5 s, the target vehicle speed was 0.8 m/s and at the same time the boom was moved to its limit (position P control of the external topic bridge, kp 2 1/s, capped at 0.35 rad/s). This reproduces the E2E expiry scene of the external topic bridge without ROS. In the top panel, the solid line is the true forward speed of the base link of the Genesis cad_wl (CPU), the dash-dot line is the feedback `vehicle_speed` (wheel rotation × radius), and the dotted line is the Mock. The bottom panel is the inputs in Genesis. Max 0.94 m/s true (0.93 m/s from the wheels; Mock 0.88 m/s), and min 0.78 m/s after the boom stopped. Without moving the boom: max 0.93 m/s true (0.92 m/s from the wheels; Mock 0.86 m/s). The difference between the speed from the wheels and the true speed was at most 0.09 m/s, at the start of acceleration (`scripts/measure_tracker_overshoot.py` → rows with `label` = `after` in [bench/tracker_overshoot_cad_wl.csv](bench/tracker_overshoot_cad_wl.csv), `scripts/docs_figures/algorithms.py tracker_overshoot`, one run each).

- Source of the overshoot (from the measurement above): it is neither the wheel-ground contact (slip) in Genesis nor the measured quantity (wheel speed versus true speed). The Mock (a point mass without contact) gives the same shape of response, and the two Genesis speeds differ by at most 0.04 m/s from t = 1.0 s on. The external topic bridge only calls the same tracker at 20 Hz. The drive model (traction force rising with engine speed) has a reasonable shape for a torque-converter machine. What determines the overshoot is whether the tracker's travel equation looks at the engine lag and the engine speed for hydraulics ($\hat\theta$ above).

- **Articulation**: the target angle $\alpha^t$ is cut at ±40° (±0.698 rad, `ARTICULATION_LIMIT_RAD`), and the angle error becomes an angular velocity request: $\dot\alpha^d = \operatorname{clip}\big(3.0\,(\alpha^t - \alpha),\ \pm\omega_{\text{full}}\big)$ (0 if the error is less than 0.005 rad). This is converted into a lever position (next equation).
- **Boom and bucket**: the inverse of the nominal valve map (the inverse of $\phi$ in §7.2) is used as feedforward, corrected by the integral of the difference from the measured angular velocity.

$$
f = \min\Big(1,\ \frac{|\dot q^t|}{\omega_{\text{full}}^{\pm}}\Big),\qquad
u_\text{ff} = \operatorname{sign}(\dot q^t)\,\big(\delta + (1 - \delta)\,f^{1/\gamma}\big),\qquad
u = u_\text{ff} + \operatorname{clip}\Big(\int (\dot q^t - \hat{\dot q})\,dt,\ \pm 0.3\Big)
$$

  - $\hat{\dot q}$ is the difference of the feedback angles smoothed with a time constant of 0.05 s.
  - When the sign of $u$ is opposite to the target, it is set to 0. If $|\dot q^t| < 0.005$, the lever is returned and the integral is reset to 0.
- **Engine**: the accelerator is raised to the engine speed that supplies the required flow.

$$
Q_\text{req} = 1.2\sum_c f_c\,Q_{\text{full},c},\qquad
a_\text{hyd} = \operatorname{clip}\Big(\frac{Q_\text{req}/D - n_\text{idle}}{n_\text{max} - n_\text{idle}},\ 0,\ 1\Big),\qquad
a = \max(a_\text{travel}, a_\text{hyd})
$$

- **Command**: the feedback time is used as the stamp, the expiry is +100 ms, and the sequence increases by 1. When the feedback epoch changes, the estimates and integrals are reset.
- **Rules**: `RaiseLowerPolicy` (forward → stop → boom raise → lower → reverse) and the existing `WheelLoaderDigPolicy` (§9.1) are run with an `Observation` built from the feedback (`observation_from_feedback`).
- Checks: on the Mock, the dig-cycle commands through ROS 2 lockstep are bit for bit the same as on the direct path. On the Genesis cad_wl, the test checks that the tracker follows 1.5 m/s (±0.2) and a boom rate of 0.2 rad/s (±30 %) (`tests/test_target_tracking.py`).
- Limitations: checked only on flat ground without load. While the engine is raised for hydraulics, the traction force is canceled with the brake, so the brake stays applied. The inching pedal of a real machine (which cuts the drive) is not in the `wheel_loader/0.1` input, so it is not used. The gains and the nominal model are provisional and would need calibration on a real machine.

![TargetTracker targets, actual values and lever time series on the Mock](images/algorithms/tracker_step_mock.png)

Figure: `TargetTracker` run at 50 Hz on the Mock (`MockMachineBackend`). The targets (dashed) are vehicle speed 0 → 1.5 → −1.0 → 0 m/s, articulation 0.4 rad, and boom angular velocity ±0.2 rad/s. The bottom panel is the inputs produced by the tracker. Before reversing, the machine is stopped with the brake in neutral (red band). Under this condition the overshoot was +0.05 m/s for the step input and +0.02 m/s when the engine was raised for the boom. When articulation starts moving, steering has priority and the boom angular velocity drops slightly (`scripts/docs_figures/algorithms.py tracker_step`, one run).

## 12. References

Reference numbers are those of [references.md](references.md).

### 12.1 Relation to each source

| COARIA part | Location | Source | Relation |
|---|---|---|---|
| Height field + dynamic soil only where needed (T0 → T1 → T2) | §1 | [1][2], [6] ([3][5]) | Referred to |
| Cutting edge and top edge of the tool | §1.2 | [1][2], convex hull [10] | Referred to |
| Cutting (remove columns that overlap the outline) | §1.3 | [1][2] | Simplified (no failure wedge) |
| Capacity, tool modes, pushing, spill | §1.4–§1.7 | — | COARIA's approximation |
| Angle-of-repose relaxation | §1.8 | [8] (same kind: [1], [6]) | Follows [8] |
| Passive earth pressure | §1.9 | [9] | Uses the equation as is |
| Flow of the payload in a tipped bed | §1.11 | [16] | Simplified (only along the bed, one speed per row) |
| Swell of firm soil | §1.12 | [17] | A typical value; the method is COARIA's own |
| Cutting and filling resistance | §1.9 | — | COARIA's provisional equation. Not FEE [13] |
| Rigid grain pool | §2 | [1][2], [6] ([4][5]) | Referred to. Counts and thresholds are COARIA's values |
| Cohesion and viscous damping between grains | §2, `terrain/grain_cohesion.py` | — | COARIA's approximation (because Genesis 1.5.0 rigid bodies have no cohesion parameter). Values chosen by appearance |
| Particle modes `region` and `cut` (MPM, opt-in) | [granular_entities.md](granular_entities.md), `terrain/granular.py` | [1][2], solvers [11][12] | Simplified. The active zone is a fixed box or the cut volume |
| Wheel support boxes | §3 | — | COARIA's approximation |

### 12.2 Simplifications (not modelled)

1. Voxels, compaction and layers of different materials (these are in [1][2]). Firm soil, which swells when it is dug, is an option for piles (§1.12) and for ground that can be dug (§1.13). The slopes of the height field (T0) have no cohesion. Cohesion acts only in the digging resistance `wedge` (§1.9) and in the bonds between rigid grains.
2. The shape of the failure wedge (active zone), and penetration and cutting resistance and pushing reaction based on FEE [13] or aggregate bodies. The current coefficients are not calibrated.
3. Wheel sinkage and ruts, and vehicle contact against deformed terrain.
4. Amount of grains: COARIA's rigid grains are representative grains, and most of the cut amount stays in the height-field ledger. Particle mode and the rigid grain pool are not used at the same time.
5. Calibration of the soil grain cohesion and bond damping (currently values chosen by appearance).
6. Comparison with a real machine or other simulators on the same scenario.
