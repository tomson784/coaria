# Adding terrain algorithms

English | [日本語](terrain_algorithms.ja.md)

Audience: people who improve the T0 terrain, and people who build T1 (local particles) or T2 (local MPM).

## Contents

<!-- toc:start -->
- [1. Current structure](#1-current-structure)
- [2. What backends require of the terrain (`TerrainModel`)](#2-what-backends-require-of-the-terrain-terrainmodel)
  - [2.1 Grid and ledger](#21-grid-and-ledger)
  - [2.2 Calls](#22-calls)
  - [2.3 Conventions for the hooks (`cut_sink`, `spill_sink`)](#23-conventions-for-the-hooks-cut_sink-spill_sink)
- [3. Rules to keep](#3-rules-to-keep)
- [4. How to proceed with T1 / T2 (roadmap)](#4-how-to-proceed-with-t1--t2-roadmap)
  - [4.1 Building T1](#41-building-t1)
  - [4.2 When considering T2 (local MPM)](#42-when-considering-t2-local-mpm)
- [5. Connecting a new implementation](#5-connecting-a-new-implementation)
  - [5.1 How it is connected now](#51-how-it-is-connected-now)
  - [5.2 Example: changing the relaxation method](#52-example-changing-the-relaxation-method)
  - [5.3 Example: your own digging resistance](#53-example-your-own-digging-resistance)
- [6. Tests](#6-tests)
- [7. Checklist](#7-checklist)
<!-- toc:end -->

---

## 1. Current structure

| Layer | Implementation | Status |
|---|---|---|
| T0: height field + volume ledger | `HeightfieldTerrain` in `terrain/heightfield.py` (NumPy only) | Implemented. Used by all backends |
| Bed payload | `VesselLoad` in `terrain/vessel.py` (a small `HeightfieldTerrain`) | Implemented |
| T1: local particles | `GrainPool` in `backends/parts/grain_pool.py` (rigid grains, with a cap) | Default for every material with a `GrainSpec`, in genesis_wl and fleet (`grain_pool=0` turns it off). cad_backhoe, cad_backhoe20, cad_dozer, cad_truck: default in `run_site.py`, while `SiteConfig.grain_pool` defaults to 0 |
| T2: local MPM | `GenesisParticlePatch` in `backends/genesis_granular.py` (Genesis MPM, or PBD) | Experimental opt-in (`granular="mpm"`, GPU only). The default stays T0 |

- T0 is a model of "the task can be completed". It is not a model of soil mechanics.
- The height field is 2.5-dimensional. It cannot represent overhangs or cavities.

---

## 2. What backends require of the terrain (`TerrainModel`)

Backends use `HeightfieldTerrain` directly. The functions they use are collected in `TerrainModel` (a Protocol) in `terrain/protocol.py`. A new terrain must satisfy it with the same meaning.

```python
from coaria.terrain.protocol import TerrainModel
assert isinstance(my_terrain, TerrainModel)  # members exist (signatures are not checked)
```

`isinstance` checks only that the names exist. The meaning (units, signs, ledger) is checked by the tests in chapter 6.

### 2.1 Grid and ledger

| Name | Meaning |
|---|---|
| `cell`, `nx`, `ny`, `x0`, `y0`, `xs`, `ys` | Grid. `height[i, j]` is at x = x0 + (i + 0.5)·cell, y = y0 + (j + 0.5)·cell |
| `base` | Height of the ground that cannot be cut. Always `height >= base` |
| `height` | Surface height (m, world frame, z up) |
| `material` | `Material` (one per terrain) |
| `payload_volume` | Volume inside the tool (m³) |
| `dynamic_volume` | Volume held by the particle layer (T1; the owning layer increases and decreases it) |
| `outside_volume` | Volume that left the grid (recorded, not deleted) |
| `ground_volume()` | `cell² × Σ(height − base)`; with firm soil, its swell is added ([algorithms.md](../algorithms.md) §1.12) |
| `total_volume()` | `ground + payload + dynamic + outside` |
| `revision` | A number that increases every time `height` changes |

### 2.2 Calls

| Function | Called from | Rate |
|---|---|---|
| `interact(geom, pose, dt)` → `StepReport` | `genesis_wl._terrain_tick`, the `genesis_site` tick, each tool in `genesis_fleet` (all through `tool_step` in `backends/parts/tool.py`) | Every physics tick (default 100 Hz) |
| `relax_local(center, half=3.0)` | Same as above. Only on ticks with cutting, pushing, or spillage | Every physics tick |
| `relax(iterations=2)` | Global relaxation | `terrain_hz` (default 20 Hz) |
| `support_heights_at(x, y, way=None, tracks=False)`, `support_plane` | Wheel support (`wheel_support_poses` in `backends/parts/wheel_support.py`), crawler fitting (`site_unit.SiteUnit.place_base`). Not below the flat ground where that can be dug, unless after `enter_pits`; only then `way` (the heading) and `tracks` (stands on tracks, not wheels) are passed. A subclass of `HeightfieldTerrain` inherits `support_heights_at`, which reads its `heights_at`; any other terrain class must have it | Every physics tick |
| `heights_at(x, y)`, `height_at` | Rock landing, soil that falls | Every physics tick |
| `deposit(x, y, volume, radius)` | Rocks returning to the ground, pouring from a truck bed, conveyor flow falling off | When needed |
| `open_ground(x, y, depth, firm, wall)` | Ground that can be dug (`dig_area`, [manual.md](../manual.md) §6.7), before the piles | At `reset` |
| `enter_pits(tracks_press=False)`, `pit_box`, `carrying(tracks)` | Machines that go down into that ground (`pit_entry`), after `open_ground`. `tracks_press`: tracks press through loose soil (`track_support`). `pit_box` is `None` without it | At `reset`; every physics tick |
| `add_pile(...)` | Initial piles of a scenario | At `reset` |
| `fill_polygon` | Payload display (cross-section) | Display rate |
| `bucket_capacity` | Used inside `interact`. Backends do not call it directly (they receive the capacity in `StepReport.capacity`) | — |
| `cut_sink`, `spill_sink` | Hooks through which the T1 layer or a truck bed receives part of the cut and spilled volume | From inside `interact` |
| `blocked`, `depth_filtered`, `surcharge_filtered`, `payload_volume`, `sweep_dir`, `shove_hold`, `shove_blocked`, `blade_v` | Per-tool state. In multi-machine, it is swapped per tool (`_ToolSlot` in `backends/parts/tool.py`). On ticks where a tool is stopped (no pose, and so on), `blocked`, `shove_blocked`, `shove_hold`, and `blade_v` are cleared | Every tool tick |
| `other_blocked` | Cells that other tools using the same terrain are pushing. The global `relax()` excludes them. The backend sets the other tools' `shove_blocked` and resets it to None after the tick (`machine_scene`) | Every tool tick |

`StepReport` (return value of `interact`):

| Field | Meaning |
|---|---|
| `cut_volume` | Volume taken from the height field in this tick |
| `to_payload` | Of that, the volume that went into the tool |
| `pushed` | Volume pushed (the part that did not fit because the tool was full, and `displaced`) |
| `displaced` | The part pushed by the outer faces (bottom, back, top plate, side plates) of the bucket (`drive` / `attitude`). It is not taken in even if there is room; it is pushed in the direction of motion ([algorithms §1.5](../algorithms.md#15-tool-modes)). 0 for a full bucket and for the blade |
| `spilled` | Volume spilled from the tool |
| `capacity` | Volume the tool can hold in its current pose |
| `force` | Reaction force on the tool (world frame, N, assumed model) |
| `contact_depth`, `surcharge_height` | Cutting depth, height of soil in front of a full tool |

### 2.3 Conventions for the hooks (`cut_sink`, `spill_sink`)

```python
def sink(volume: float, geom: BucketGeometry, pose: BucketPose) -> float:
    taken = ...                    # 0 <= taken <= volume
    terrain.dynamic_volume += taken  # or add it to another ledger the caller tracks
    return taken
```

- The returned amount is subtracted from the amount the terrain handles. The amount not returned is handled by the terrain as T0.
- The received amount is added **on the hook's side** to some ledger (`dynamic_volume`, `VesselLoad`, and so on). If it is not added, the volume disappears.
- Out-of-range return values are clipped to 0 to `volume`.
- The bucket's `cut_sink` receives only the part that entered through the opening (it does not include `displaced`, the part pushed by the outer faces).

A schematic that combines the calls of §2.2 and the hook conventions of §2.3 in one figure.

![Calls per physics tick and per 20 Hz, and the hook conventions](../images/extending/terrain_calls_hooks.png)

*Schematic. `interact` is called every physics tick, and if any volume was cut, pushed, or spilled, `relax_local` is applied in that tick. The amount a hook returns (taken) moves to the ledger of the hook's owner; the rest is handled as T0. The global `relax` runs every `terrain_hz`. How it was made: `scripts/docs_figures/extending.py` (`fig_terrain_calls`).*

---

## 3. Rules to keep

1. **One ledger.** A given volume of soil is in exactly one term of `total_volume()`. When moving it, subtract and add within the same call.
2. **Do not count twice.** Volume turned into particles is first subtracted from the height field and then added to `dynamic_volume`. Display-only particles (such as instances of surface rocks) are not put in the ledger.
3. **Do not create negative volume.** Keep `height >= base`. The amount moved by relaxation does not exceed the soil thickness of the source cell (the current `relax` moves up to half).
   With firm soil (`terrain.firm`, `None` without), also keep `base <= firm <= height`: code that lowers `height` must lower `firm` with it.
4. **Do not delete.** Put volume that leaves the grid into `outside_volume`. Do not allow decreases with an unknown cause.
5. **Increase `revision`.** Always increase it when you rewrite `height`. The display (which rebuilds only changed tiles), the state snapshot for asynchronous rendering, and the rendering of the truck payload run only when `revision` changes.
6. **Check display, collision, and LiDAR separately.** The current state is as follows.
   - Display: `scene_assets.TerrainTiles` rebuilds debug meshes only for the tiles that changed (32×32 cells).
   - Collision: the pile is not a Genesis collider. A box per wheel is moved every tick so that its top face matches the support plane of the height field. Crawlers are placed by fitting a plane onto the height field.
   - LiDAR: at `lidar_hz`, `backends/lidar_producer.py` copies the display height field (`_display_terrain()`: T0, with the particle proxy overlaid when a particle patch exists) of genesis_wl or `SiteJointBackend` (cad_backhoe, cad_backhoe20, cad_dozer, cad_truck), and `rendering/lidar_model.scan_heightfield` marches the rays over it. The coarse max grid of the march is cached per terrain `revision`. It is tested separately from display and collision (`tests/test_lidar_raycast.py`, `tests/test_lidar_backends.py` and the other `tests/test_lidar_*.py`).
7. **Do not rebuild the scene every frame.** The Genesis scene is built only once. Moving things either change the positions of existing entities (the grain pool parks grains off screen) or rebuild only the meshes of changed tiles.
8. **Do not turn the whole pile into particles or MPM.** The default is T0. Particles are used only locally around the tool, in a pool with a cap.
9. **The ledger is float64.** In CPU-only tests, no error other than rounding is allowed (current tests: relative 1e-9 or less).
10. **Do not pass ground truth to policies.** Put `payload_volume` and the like into the backend's `ground_truth()`, not into the `Observation`.

---

## 4. How to proceed with T1 / T2 (roadmap)

The roadmap order is T0 → T1 → T2. T1 and T2 are decided after measuring the need and the speed (`DEVELOPMENT_ROADMAP.md` "TerrainCore").

| Stage | Contents | Condition for adoption |
|---|---|---|
| T0 | Height field + continuous payload + simple redeposition | Highest priority. Check mass conservation and RTF |
| T1 | Local particle pool with a cap (light packets or rigid bodies) | When you want better appearance or spillage. Measure the load compared with T0 |
| T2 | Local MPM and the like | Only when there are requirements T1 cannot represent, and speed and validity have been checked |

### 4.1 Building T1

`GrainPool` is the model to follow.

- **The pool size is fixed.** All particles are created when the scene is built, and unused ones are parked off screen.
- **Spawn:** receive volume through `cut_sink` / `spill_sink` and add it to `dynamic_volume`. When the pool has no free particles, do not accept it (T0 handles it).
- **Return:** particles that stopped, landed, or became old go to the height field with `deposit`, or to `payload_volume`. At the same time, subtract them from `dynamic_volume`.
- **Record counts:** number spawned, number returned to the height field, number returned to the payload (`GrainPool.stats`).
- Decide and record **how to handle a pool that is too small** (merge, return to T0, limit cutting).
- Do not treat the volume held by one particle and the grain size as the same thing.
- Measure speed while varying the allocated count and the active count separately.

The rigid grain layer (`GrainPool`) lives with the Genesis backends (`backends/parts/grain_pool.py`). `terrain/` holds only NumPy parts. If you separate the parts that do not depend on the physics engine (pool management, moving volume in and out of the ledger, return conditions) into `terrain/`, you can test them with NumPy only.

### 4.2 When considering T2 (local MPM)

- Genesis MPM is used as an experimental opt-in local patch. How it works and how fast it is are in [granular_entities.md](../granular_entities.md).
- Use MPM only for the region around the tool. Put the volume moved from the height field to MPM, and the volume returned from MPM to the height field, on the ledger with the same rules as §2.3.
- Merely holding inactive particles does not necessarily make things faster. Sweep the allocated count and the active count separately.
- When adopting it, describe it in the documents (the design and the measured speed).

---

## 5. Connecting a new implementation

### 5.1 How it is connected now

**Backends have no setting for choosing the terrain class.** Each backend creates `HeightfieldTerrain(...)` directly when an episode starts.

| Backend | Where it is created |
|---|---|
| `machine_scene.MachineScene._new_episode` (also `genesis_wl`, `genesis_site` and `genesis_fleet`) | `HeightfieldTerrain(c.terrain_size[0], ...)` (one shared by all machines) |
| Asynchronous rendering worker (`wl_render_worker`) | A copy for display. It only receives `height`, `revision`, and `payload_volume` |

Therefore there are two ways to connect.

1. **Subclass `HeightfieldTerrain` and replace part of it** (the relaxation method, the cutting computation, and so on). This is the simplest. Check it with NumPy tests, then change the place where the backend creates the terrain.
2. **Create a new class that satisfies `TerrainModel`.** Change the backend so that it creates that class.

The digging resistance alone can be exchanged without a new terrain class: the configuration field `resistance` names a model of `coaria.terrain.resistance` (`resolve_resistance` turns the default `auto` into `wedge` or `simple`) and every backend passes it to `HeightfieldTerrain(..., resistance=...)`. A new model needs an entry in `RESISTANCE_MODELS` and its name in `coaria.core.naming.DIGGING_RESISTANCES`. `check_resistance` refuses models other than `simple` with the dynamic motion model, except for the machines in `DYNAMIC_RESISTANCE_MACHINES`.

COARIA has two relaxation methods, `isotropic` (default) and `axis`. The configuration field `relaxation` selects one ([algorithms.md](../algorithms.md) §1.8). The next section shows how to write your own.

### 5.2 Example: changing the relaxation method

```python
from coaria.terrain.heightfield import HeightfieldTerrain


class EightNeighbourTerrain(HeightfieldTerrain):
    """Example only: relaxation including diagonal neighbours (not implemented in COARIA)."""

    def relax(self, iterations=2, rate=0.25, window=None, tol=None, blocked=None) -> float:
        moved = super().relax(iterations, rate, window, tol, blocked)
        # ... diagonal fluxes; keep height >= base, move volume only between cells ...
        # bump self.revision if the heights changed
        return moved
```

This is an example of how to write it. COARIA does not have this class.

### 5.3 Example: your own digging resistance

```python
import numpy as np

from coaria.terrain.resistance import V_SMOOTH, ResistanceParts, tool_shape


class PressureResistance:
    """Example only: a constant pressure on the cut (not in COARIA, invented value)."""

    name = "pressure"
    pressure = 100e3  # Pa

    def new_state(self):  # what one tool keeps from tick to tick
        return None

    def observe(self, terrain, geom, pose):  # before the cut
        return None

    def force(self, terrain, geom, pose, report, ahead, state, dt):  # after the cut
        size = self.pressure * geom.width * terrain.depth_filtered  # N
        v = np.array([*pose.velocity[:2], 0.0])
        into = pose.rotation[:, 0] * tool_shape(geom).forward  # horizontal, into the opening
        into = np.array([*into[:2], 0.0]) / max(np.hypot(*into[:2]), 1e-9)
        return ResistanceParts(cut=-size * v / np.sqrt(v @ v + V_SMOOTH**2),
                               push=size, forward=into)
```

What of the result is used depends on the motion model:

| Fields | Used by |
|---|---|
| `cut`, `passive` (N, world) | The kinematic motion model: logged as the reaction force, it does not act |
| `push`, `lift` (N), `forward` (unit vector) | The dynamic motion model: the force on the tool against the motion of the edge. The machine side adds the smoothing near standstill and the limit |

1. **Try it on the terrain alone.** An object can be handed over without registering it: `HeightfieldTerrain(..., resistance=PressureResistance())`. `terrain.last_resistance` has the result after each `interact`.
2. **Register the name** to choose it with `--resistance pressure`: an entry in `RESISTANCE_MODELS` (`terrain/resistance.py`), in the same order in `DIGGING_RESISTANCES` (`core/naming.py`). The options of the scripts, the configuration files and the ROS bridges take their choices from there.
3. **Run it in the kinematic motion model** (`--motion kinematic`) and look at the logged force.
4. **Run it in the dynamic motion model.** Every machine in `DYNAMIC_RESISTANCE_MACHINES` takes it. Compare the work times and look for steps that time out (`phases`, `phase_timeouts` in `report.json`). A resistance that is too large slows the work down.

- Do not change the terrain, the pose or the report in `observe` and `force`. Keep what you need from tick to tick in the object of `new_state`, not in the class: machines can share one model.
- `auto` goes on choosing between `wedge` and `simple`.

---

## 6. Tests

Write tests that run with NumPy only first (they run without Genesis).

| What to check | Model to follow |
|---|---|
| Volume is conserved through digging and dumping, no negative volume | `tests/test_terrain_t0.py::test_drive_bucket_through_pile_conserves_volume_and_fills`, `tests/test_extension_points.py` |
| The payload does not exceed capacity, spills on dump | `test_payload_never_exceeds_capacity_and_spills_on_dump` |
| Relaxation respects the angle of repose and conserves volume | `test_relaxation_respects_repose_and_conserves` |
| Deposits outside the grid are recorded | `test_deposit_outside_grid_is_ledgered` |
| The ledger matches when hooks (particle layer) are used | `test_particle_sinks_keep_ledger_exact` |
| Columns do not grow when pushing into a pile | `test_pushing_into_pile_does_not_grow_columns` |
| Tool modes (`push`, `drive`), continuity of capacity | `tests/test_terrain_modes.py` |
| Satisfies the Protocol | `tests/test_extension_points.py::test_heightfield_and_vessel_satisfy_the_terrain_protocol` |

`ledger_errors` checks the ledger conventions all at once.

```python
from coaria.terrain.protocol import ledger_errors

v0 = t.total_volume()
# ... interact / relax / deposit ...
assert ledger_errors(t, v0) == []                     # conservation, height >= base, finite
assert ledger_errors(t, v0, extra_volume=vessel.volume) == []  # material moved to a vessel
```

- For a new class, the simplest way is to run the tests above on that class as well with `pytest.mark.parametrize`.
- To check in Genesis, look at `report.json` of `scripts/run_dig.py` (`volume_rel_error`) and `total_volume` of `ground_truth()`.
- Look at speed with the backend's `timing["terrain"]` (total time spent on the terrain). Record the grid size, cell size, number of tools, and CPU. Do not write speeds you have not measured.

---

## 7. Checklist

- [ ] The `TerrainModel` names are all present (`isinstance`).
- [ ] `ledger_errors` is empty (after digging, carrying, dumping, and relaxing).
- [ ] `revision` increases when `height` is rewritten.
- [ ] Display, collision (wheel support, crawler fitting), and LiDAR (if built) were checked separately.
- [ ] The scene is not rebuilt every frame.
- [ ] Particles and MPM are local and capped. The handling of a pool that is too small is recorded.
- [ ] Measured speeds are written in the PR description together with the conditions (handed to the integration owner).
- [ ] Design decisions are written in the documents under `docs/`.
