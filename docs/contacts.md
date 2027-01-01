# Contact handling (what collides with what)

English | [日本語](contacts.ja.md)

This document summarizes, for each demo scene, "what is in contact with what". It covers both the kinematic motion model (`--motion kinematic`) and the dynamic motion model (`--motion dynamic`). The collision shape of the dump truck's bed in the dynamic motion model is boxes split into a floor plate and walls (§4, "Bed collision shape (boxes split into floor and walls)").

Terms:

- **Rigid contact**: Genesis' rigid-body solver resolves the contact.
- **Analytic**: handled by COARIA's NumPy computation. This means cutting, pushing and the reaction force against the T0 height field (`HeightfieldTerrain.interact`).
- **Proxy**: what touches the grains (rigid grain pool) and MPM particles is an invisible proxy body in the shape of the tool (`genesis_tool_proxy.ToolProxy`), not the machine itself.
- **Monitor**: the contact monitor (`coaria.robots.clearance.ClashMonitor`) only counts and reports the depth. It does not change the simulation.
- **None**: they pass through each other.

## Contents

<!-- toc:start -->
- [1. Contact tables](#1-contact-tables)
  - [1.1 Machines and trucks (work tool = bucket, arm, boom, and the dozer's blade)](#11-machines-and-trucks-work-tool--bucket-arm-boom-and-the-dozers-blade)
  - [1.2 Ground, soil and particles](#12-ground-soil-and-particles)
  - [1.3 Trucks, scenery and LiDAR](#13-trucks-scenery-and-lidar)
- [2. Excavator truck clearance (planning)](#2-excavator-truck-clearance-planning)
- [3. Contact monitor (`machine_contacts`)](#3-contact-monitor-machine_contacts)
- [4. Measured (one run each)](#4-measured-one-run-each)
  - [Loading (`run_truck_loading.py --machine cad_wl --truck cad_truck --quality fast --cameras truck_side`)](#loading-run_truck_loadingpy---machine-cad_wl---truck-cad_truck---quality-fast---cameras-truck_side)
  - [CPU replay (`tests/test_excavator_truck_clearance.py`)](#cpu-replay-teststest_excavator_truck_clearancepy)
  - [Genesis tests (`tests/test_contacts_genesis.py`, CPU backend)](#genesis-tests-teststest_contacts_genesispy-cpu-backend)
  - [Bed collision shape (boxes split into floor and walls)](#bed-collision-shape-boxes-split-into-floor-and-walls)
  - [Video frames](#video-frames)
  - [Whether to make the bed walls collision shapes (loading)](#whether-to-make-the-bed-walls-collision-shapes-loading)
- [5. How the masks of the dynamic motion model work](#5-how-the-masks-of-the-dynamic-motion-model-work)
<!-- toc:end -->

## 1. Contact tables

### 1.1 Machines and trucks (work tool = bucket, arm, boom, and the dozer's blade)

| Scene | Pair | Kinematic motion model | Dynamic motion model |
|---|---|---|---|
| Multi-machine (`run_fleet.py --models cad`) | Excavator (cad_backhoe) work tool ↔ trucks A and B | None (the excavator is in the kinematic motion model). **Avoided by planning** (§2) + **monitor** | **Rigid contact** (the work tool uses the convex hulls of the CAD collision meshes, contact bit `TOOL_CONTACT_BIT`; the cad_backhoe boom uses the visual mesh because only the top end of its collision mesh remains, §3) + avoided by planning + monitor (the physics engine's contact force is also reported) |
| Multi-machine | Wheel loader (cad_wl) ↔ truck B | None (the loader is in the kinematic motion model). Moves away by the policy's sequence + **monitor** (bucket, boom) | Rigid contact (the CAD collision shapes of cad_wl; the truck bed is the floor plate plus boxes for the tailgate, the front wall (headboard, from the floor to its top end) and the left and right side walls) + monitor |
| Multi-machine | Excavator work tool ↔ wheel loader | None | Rigid contact (contact bit on all of the loader's geometries; the work areas are 24 m apart, so it has never happened) |
| Loading (`run_truck_loading.py`) | Wheel loader ↔ truck | None (kinematic motion model). **Monitor** | Rigid contact. The truck is fixed boxes: chassis (ground to floor), cab, **the 4 walls of the bed** (tailgate, front wall, left and right side walls; `GenesisWLConfig.truck_walls`, default True) + monitor |
| Site (`run_site.py`), single machine | Excavator or dozer work tool ↔ other objects | None | The work tool has collision meshes, but nothing in the same scene has the contact bit (only one machine), so it hits nothing |

### 1.2 Ground, soil and particles

| Pair | Kinematic motion model | Dynamic motion model |
|---|---|---|
| Work tool ↔ T0 height field (pile, dug area) | Analytic (the reaction force is computed but not returned to the machine) | Analytic (the reaction force is returned only in the resisting direction). **The work tool's collision shapes do not hit the ground or the height field** (excluded by the mask) |
| Work tool ↔ ground plane, quarry collision height field, support plates | None | None (excluded by the mask) |
| Body, track rollers, wheels ↔ ground | Analytic (placed at the T0 height) | Rigid contact (the plane or the quarry collision height field, and support plates and support boxes that move with T0) |
| Work tool ↔ rigid grains (pool) | Proxy (MeshSet, `PROXY_MASK`) | Excavator and dozer: proxy (the work tool's collision shapes do not hit the grains). Wheel loader: the plates of the hollow bucket itself |
| Work tool ↔ MPM particles | Proxy | Excavator and dozer: proxy. Wheel loader: the machine itself is coupled |
| Rigid grains ↔ truck | Rigid contact (multi-machine: the bed floor plate and walls; loading: the floor and the 4 walls). Grains that come to rest in the bed move into the bed's payload (`VesselLoad`) | Same |
| MPM particles ↔ truck | None (`needs_coup=False`). Particles that come over the bed move into the bed's payload | Same |

### 1.3 Trucks, scenery and LiDAR

| Pair | Kinematic motion model | Dynamic motion model |
|---|---|---|
| Truck ↔ ground, quarry walls | Rigid contact (the multi-machine trucks are rigid bodies in both motion models) | Rigid contact |
| Truck ↔ truck | Rigid contact (the routes are apart, so it has never happened) | Same |
| Machines and trucks ↔ scenery, plant, conveyor | None (display only; only the quarry collision height field collides) | Same |
| Display-only CAD trucks and excavators | None (Kinematic; only drawn at the pose of the simulation's boxes and rigid bodies) | Same |
| LiDAR (single-machine scenes, `run_scene.py` and the ROS 2 bridge for several machines; the multi-machine demo `run_fleet.py` has none) | COARIA's ray casting. By default terrain only. When `lidar_objects` is "scene" / "all", it also sees trucks and machines. They are the same display triangle meshes as rendering (`LinkMeshes`; the ray casting uses numba) | Same (in the dynamic motion model too, built from the visual elements of the CAD URDF; the mesh of cad_truck in the dynamic motion model includes the suspension and wheel rotation) |

## 2. Excavator truck clearance (planning)

When a work-plan truck (parking position and `DumpTruckSpec`, `clearance.TruckSite`) is given in `ExcavatorScenario.truck`, `ExcavatorDigPolicy` avoids the truck in the swing phases (`swing_dump`, `dump`, `to_dig`, `home`). The truck position, like the dump point, is a planned value given at construction. The actual pose of the truck (ground truth) is not used.

- Own-machine model: oriented boxes fitted to the collision shapes of the bucket, arm and boom of the CAD URDF (`link_clash_boxes`; 1 to 3 per link). `clearance.link_geometry` chooses the collision shape: for links whose collision-mesh bounding box has less than half (`COVER_MIN`) the volume of the visual-mesh bounding box, the visual mesh is used. Only the top end of the collision mesh of cad_backhoe's `boom_link` remains (x 1.24 to 2.0 m, z 1.45 to 1.7 m), so the visual mesh (x −0.12 to 2.21 m, z −0.12 to 1.89 m) is used. The bucket collision mesh of cad_backhoe20 is 0.12 to 0.15 m smaller than the visual mesh (teeth), but it is more than half, so the collision mesh is kept.
- Truck: the boxes of the chassis, tailgate, front wall, left and right side walls and cab, enlarged by 0.35 m horizontally (for the parking error of ±0.3 m) and 0.15 m upward.
- Target gate: over the remaining swing range (in 0.08 rad steps), if the phase's target pose, or a pose halfway between it and the current pose, would enter the truck, the policy goes to a via pose (the bucket pin raised to at least the dump height, the reach pulled inward, and the bucket curled). When the target pose no longer enters the truck over the remaining range, it goes to the target.
- Swing gate: if swinging the current pose 0.25 rad further would enter the truck, the swing stops (the boom, arm and bucket keep moving).
- Low phases (`penetrate`, `dig`, `curl`): if the swing is within 0.05 rad (`CLEAR_NEAR`) of the dig heading, there is no gate (this is always so after a normal `to_dig`). When `to_dig` ends by timeout and the swing is still away, both gates stay in use (`clear_stats["late_gated_ticks"]`). Even with a placement that has no avoiding pose (yaw 0 orientation), the phases only time out repeatedly in the CPU replay, and the work tool does not enter the truck (`tests/test_excavator_truck_clearance.py`).
- Motion of the own machine's body: the planned truck is given in the body frame of the initial state. The crawler of the dynamic motion model shifts and turns slightly from the swing reaction (up to 0.21 m and 1.7° in the multi-machine run in the dynamic motion model, §4), so the policy moves the truck boxes into the current body frame following the change of the own machine's body pose (x, y, yaw of `SiteState`) (`ExcavatorClearance.set_base_motion`; not rebuilt for changes below 5 mm and 0.002 rad). It uses the own machine's pose, not the actual pose of the truck. The simulation's pose is the true value; on a real machine it would be the value from localization.
- Chosen per group: only groups with `"clearance": True` in `EXCAVATOR_GROUPS` (cad_backhoe) pass the planned truck. Currently the only group is cad_backhoe.
- `run_scene.py --policy trench` (cad_backhoe20, `ExcavatorTrenchPolicy`) passes the truck of the file as the planned truck. Its joint feedback has no body pose, so the body is taken to stay where it started.
- In scenes without a truck (the single machine on the site), the clearance gates do not act.

In the multi-machine demo, truck A is placed at yaw π (cab toward −x). If the cab faced the pile side (+x), the cab (top at 3.45 m) and the front wall (2.67 m) would be in the swing path, and cad_backhoe cannot raise the bucket above them there (at a reach of about 3.6 m, the bucket pin reaches up to a height of about 3.0 m). In the opposite orientation, the swing passes over the tailgate and the left side wall (rim 1.87 m).

Truck A **enters in reverse** from the −x side (`TruckRoute.reverse_in`, the same as loading on the site) and leaves forward toward −x. If it entered forward from +x, its inner wheels would drive over the edge of `EXC_PILE` (center (6.3, 0), radius 3.4 m; the T0 pile is up to about 0.9 m high there). The start point is (−25.7, 3.55), and it exits to x ≈ −19.7 (outside the T0 grid, on the quarry floor). For this group only, the `follow_a` camera uses the body-frame position (12, −7, 5.5) and look-at point (−3, 2, 1), to watch the parked truck (while driving, it views from the front of the truck).

Cost: the bucket is raised above the rim over the pile before swinging, so the soil that spills from the bucket while it is raised falls on the pile and does not enter truck A (§4). In the CPU replay, 6 cycles take 97.0 s.

## 3. Contact monitor (`machine_contacts`)

`run_fleet.py` and `run_truck_loading.py` compare, at every physics tick, the machines' work tools (excavator: bucket, arm, boom; wheel loader: bucket and boom) with the part boxes of each truck, and write the result to `machine_contacts` in report.json. There are 2 stages. (`run_scene.py` writes `machine_contacts` too, from another check: the pairs of machines that came close, at 10 Hz, with the smallest distance.)

1. Box stage (conservative): the depth on the separating axes (15 axes) between the same work-tool boxes as in §2 and the part boxes. The work-tool boxes are larger than the shapes (the volume of cad_backhoe's bucket box is 2.6 times its convex hull, and its corners are up to 0.385 m away from the collision mesh), so a box overlap is not a contact (it is only counted in `box_overlap_ticks` and `max_box_depth_m`).
2. Point stage: only for links whose boxes overlap, points on the surface of the collision shape (0.04 m spacing, one point per 0.02 m grid cell) are compared with the part boxes without enlargement. The depth of a point inside a box (distance to the nearest face) is the contact depth (`contact_ticks`, `max_depth_m`, `worst`).

- Part boxes: chassis (up to the floor), tailgate, front wall, left and right side walls, cab and the bed floor plate (`truck_part_boxes(floor=True)`). These are the same boxes as the collision boxes of the truck in the dynamic motion model (`truck_collision_boxes`). The planning (§2) does not use the floor plate (the top of the chassis is at the floor height). The loading truck in `run_truck_loading.py` is fixed boxes (chassis, cab, 4 walls, `truck_walls`), not `truck_urdf`, so the floor plate is not one of its physical boxes. However, the floor plate fits almost entirely inside the chassis box (for cad_truck it sticks out only about 5 mm to the left and right).
- Pairs that are far apart are skipped: if the gap (lower bound) between the boxes is g m, the pair is not checked for g / 12 m/s (the relative speed between a work tool and a truck does not exceed 12 m/s). In the multi-machine run in the kinematic motion model, 9130 pair checks in 10675 ticks.
- Bodies (`machine_contacts.bodies`): every link with a collision shape besides the work tool (excavator: lower and upper body; wheel loader: front and rear frames and the wheels) is compared through points on its surface at 0.08 m spacing (the wheel cylinders also get points on their surface) and boxes fitted to them. These are counted apart from the work-tool results (`pairs`) and timed apart (`ms_per_tick`).
  - Body and truck (`bodies.pairs`): the same 2 stages as the work tool. The depth of a point inside a part box is the contact depth.
  - Machine and machine (`bodies.machines`, work tool and body of both): only for pairs whose boxes overlap when enlarged by 0.08 m, the smallest distance between the points of the two machines. Closer than 0.08 m is a "suspected contact" (`near_ticks`, `min_gap_m`). Points on two surfaces do not give a depth, so no depth is reported.
  - Truck and truck (`bodies.trucks`): the depth on the separating axes between the part boxes. The part boxes are the collision boxes themselves, so this is the contact depth. The wheels are not among the part boxes.
  - In the multi-machine run in the kinematic motion model, the body monitor takes about 0.19 ms per tick (the work tool about 0.20 ms).
- In the multi-machine scene in the dynamic motion model, `machine_contacts.physics` records the contact force that the physics engine produced on the excavator's work-tool collision shapes (`get_links_net_contact_force`, every tick): the number of ticks and events above 1 N, the maximum force, the link and the time. The work-tool collision shapes only hit trucks and other machines (§5), so any force means contact between machines.
- `scripts/demo_checks.py`: a point depth above 0.05 m is NG, above 0 is a warning (`machine_contact_m` in `configs/demos/manifest.toml`). A box overlap alone does not trigger either. `physics.ticks` > 0 is NG. Body (`bodies`) contacts and suspected contacts are only warnings until a limit is set from measurements.

## 4. Measured (one run each)

The multi-machine runs use `--quality fast --cameras excavator,ego_excavator` (physics on the CPU). The dynamic motion model does not reproduce bit for bit between runs. The RTF values are reference values.

| Run | Result |
|---|---|
| Multi-machine, kinematic motion model (`--grains 0`) | A 0.349 m³, B 8.345 m³ (over-the-rim 2.043), side spill 0.015, **RTF 1.72**, `machine_contacts` 0 ticks (box overlap also 0) |
| Multi-machine, dynamic motion model (`--grains 0`) | A 0.336 m³, B 5.904 m³ (over-the-rim 0.862), side spill 0.013, **RTF 1.29**, `machine_contacts` 0 ticks (box overlap 0), physics contact force 0 ticks, monitor 0.20 ms/tick |
| Multi-machine, dynamic motion model, default grain pool (60 grains) | A 0.332 m³, B 5.987 m³ (over-the-rim 1.004), side spill 0.014, grains: created 601, to bed 1 (truck A), to bucket 278, to ground 322, RTF 0.84. Ledger error 0 (relative 1e-15), `machine_contacts` 0, physics contact force 0 |
| Site cad_truck, dynamic motion model (`--motion dynamic --quality fast --cameras side`, grain pool 60) | Payload 4.0 m³, phase times (load 15.25 s, haul 32.8 s, tip 46.35 s, lower 55.4 s, end 66.05 s), bed torque saturation 40 ticks, grains: created 143, to ground 143, RTF 2.83 |

- Why truck A's payload is small: the bucket is raised above the rim over the pile before swinging, so the soil that spills while it is raised falls on the pile (§2).
- Planning cost: about 2.2 ms per control step (20 Hz) (kinematic motion model; `timing_s.machines` is 0.368 s per 1 s of simulation). In the CPU replay, one depth query takes 0.26 to 0.6 ms (pruned first by heading and height; the pruning is a strict necessary condition, and the result matches the computation without pruning).
- Body shift: how much the standing excavator of the dynamic motion model moves from the swing reaction. The planning follows the own machine's pose (§2).
- In the multi-machine `--grains 0` runs, neither the excavator's work tool nor the payload touches the collision shapes inside the bed (the work tool stays above the bed by planning, and the payload is not a collision shape). In the run with the grain pool, 1 grain reached truck A's bed (one run).
- On the site cad_truck, the grains pushed out over the rear edge while tipping (`pour_grains`) touch the underside shape of the bed (the underside of the floor plate is 0.10 m below the floor height).
- Body monitor (`bodies`): default settings of `run_fleet.py` and `run_truck_loading.py` (no cameras, default grain pool), GPU. Body, machine-to-machine and truck-to-truck: 0 contact ticks, 0 suspected-contact ticks. Box overlap alone (not a contact): `loader/truck_b` 263 ticks (kinematic motion model) and 332 ticks (dynamic motion model).

| Run | RTF (with body monitor) | RTF (without) | Body monitor |
|---|---|---|---|
| Multi-machine, kinematic motion model | 1.91 / 2.04 / 2.04 (3 runs) | 2.08 / 2.03 / 2.10 (3 runs) | 0.18 to 0.19 ms/tick |
| Multi-machine, dynamic motion model | 1.44 | 1.49 | 0.23 ms/tick |
| Loading (cad_wl, dynamic motion model) | 3.62 | 3.66 | 0.11 ms/tick |

### Loading (`run_truck_loading.py --machine cad_wl --truck cad_truck --quality fast --cameras truck_side`)

Compared with `--no-truck-walls` (bed walls are not collision shapes). Same code; only the walls were changed.

| Run | Without walls | With walls (default) |
|---|---|---|
| Dynamic motion model, grain pool (default number of grains) | 6.840 m³, over-the-rim 2.037, side spill 0, RTF 1.82 | **Same values**, RTF 1.76 |
| Dynamic motion model, `--grains 0` | — | 5.652 m³, over-the-rim 2.774, RTF 2.21 |
| Kinematic motion model, grain pool | 8.352 m³, over-the-rim 2.444, side spill 0.008, RTF 1.88 | **Same values**, RTF 1.85 |

- In every run no grain reaches the truck (`grain_stats.to_vessel` 0), so the walls do not change the result. The bucket does not come lower than 1.10 to 1.12 m above the rim. `machine_contacts` is 0.
- The RTF difference (with walls −0.03 to −0.06) is within the run-to-run variation of single runs.

### CPU replay (`tests/test_excavator_truck_clearance.py`)

- Even with truck A placed ±0.3 m (x, y and 4 diagonal directions) and ±0.05 rad off the planned position, the points of the bucket, arm and boom collision shapes checked every 0.01 s (0.06 m spacing, one point per 0.03 m grid cell) do not enter the truck's part boxes, nor the collision boxes of the truck in the dynamic motion model (bed: floor plate and walls), nor even the boxes enlarged by 0.03 m. 6 cycles in 96.95 s, no phase cut-offs, 0 ticks with gates in the low phases.
- Placement with no avoiding pose (yaw 0): `swing_dump` times out repeatedly (67.2 s, 136.6 s, 206.55 s), but the work tool does not enter the truck.

### Genesis tests (`tests/test_contacts_genesis.py`, CPU backend)

- Masks: a masked URDF box passes through the plane, Terrain, a fixed Box and a Box with the grain mask, and comes to rest on a URDF box with TOOL added.
- 3 cases in which cad_backhoe in the dynamic motion model (with work-tool collision shapes) is driven into a parked truck in the dynamic motion model (at the same position as fleet truck A). In all of them the work-tool points do not go deeper than 0.03 m into the physical boxes, the physics contact force is reported, and the truck moves less than 5 cm (replays of the same scene with rendering, one run each).

| Case | Result |
|---|---|
| Lowering the boom over the bed | **The bucket goes down into the bed and stops on the floor** (the lowest point of the bucket is −0.4 mm from the floor top, below the rim and inside the walls). One side of the crawler lifts (roll up to 10.0°). Maximum contact force 37.4 kN, penetration 0.05 cm (floor plate), truck motion 1.7 cm |
| Swinging into a side wall in a low pose | At the swing torque limit, the bucket is pressed against the side wall and the lower body turns (undercarriage yaw up to 32.4°; the swing joint reaches its target). Maximum 53.5 kN, penetration 0.12 cm, truck motion 1.5 cm |
| Swinging into the front wall (0.075 m thick) at a height between the rim and the top of the front wall | Does not pass through. 16.8°, 125 kN, penetration 0.47 cm, 57 contacts |

- The test `boom_down_into_bed` checks that the bucket pin is below the rim and inside the bed (`bed_x` × `bed_y`), and that the lowest point of the bucket's collision shape is −0.03 to +0.05 m from the floor top (it went down to the floor) (penetration limit 0.03 m).
- In other words, in the dynamic motion model, when machines collide, the machine with the torque limit is the one that moves. The demo policies plan so that they do not collide (§2).

### Bed collision shape (boxes split into floor and walls)

The bed collision shape of the truck in the dynamic motion model (`truck_urdf`; trucks A and B of the multi-machine demo in the dynamic motion model, and the tipping bed of cad_truck on the site in the dynamic motion model) is the following 5 boxes (`dump_truck.bed_collision_boxes`). The inside of the bed (above the floor) is empty.

| Box | Size (cad_truck) | Placement |
|---|---|---|
| Floor plate (floor) | 5.30 × 2.34 × 0.10 m | The inner floor of the bed (`bed_x` × `bed_y`). The top is the visual floor top at 1.20 m (`DumpTruckSpec.floor_top_z`; the payload ledger floor `floor_z` is 1.15 m). Thickness `BED_FLOOR_THICKNESS` = 0.10 m |
| Tailgate (tailgate) | 0.075 × 2.63 × 0.72 m | Outside the rear edge of the floor. From the floor to the rim (1.87 m) |
| Front wall (front_guard) | 0.075 × 2.63 × 1.52 m | Outside the front edge of the floor. From the floor to the top of the front wall (2.67 m) |
| Left and right side walls (side_left, side_right) | 5.45 × 0.145 × 0.72 m | From the left and right edges of the floor to `outer_half_width` (1.315 m). From the floor to the rim |

- The lower part of the floor plate overlaps the chassis box (whose top is at the floor height) for a fixed bed; for a tipping bed it is attached to the bed link and tips with it (the chassis and cab stay on the chassis link).
- The wall boxes are the same boxes as the part boxes of the planning and the monitor (`truck_part_boxes`). The monitor also uses the floor plate as a part (`floor=True`).
- Comparison of the dimensions with the CAD visuals (the visual mesh of cad_truck's `bed`, cross-sections by a script): the visual floor plate is at z 1.15 to 1.20 m; the upward-facing face (top) is at 1.20 m, and 1.15 m is the downward-facing face (underside of the plate). The top of the collision floor plate is matched to the visual top at 1.20 m (`DumpTruckSpec.floor_top_z`, cad_truck only; the top of the CAD collision mesh is also 1.20 m). The bottom of `VesselLoad`, the test for moving grains into the bed and the wall height use `floor_z` 1.15 m (the 1.15 to 1.20 m part of the payload ledger is below the visual floor and not visible). The inner face of the side walls is at |y| = 1.14 m in the visuals and 1.17 m in the collision shape (the specification's `bed_y`; the visual plate is 3 cm further in), the outer face at |y| 1.2 to 1.245 m (the specification's `outer_half_width` 1.315 m is 7 to 11 cm outside the visuals), and the inner face of the tailgate at x −2.652 m (specification −2.65 m). The thickness of the front wall and the tailgate is the specification's `wall` (0.075 m). That is 4 times the tunneling guideline (the work tool moves at most about 1.75 cm per substep). To make it 0.08 m or more, the front wall box would also need to be made thicker.
- The mass and inertia of the tipping bed are the values of a "box from the floor to the rim".
- The payload is not a collision shape. The bed's payload is `VesselLoad` (height field and ledger). Rigid grains fall down to the floor plate. Grains in the bed move into the payload (`_grain_to_bed`) in practice only when they have "stopped" (speed below 0.2 m/s for 0.6 s). "Landed" is tested against the height field of the ground under the truck, so it never holds inside the bed (about 1.15 m above the ground). The rendered payload is not a collision shape, so grains falling to the floor pass through the rendered payload and are hidden in it until they stop. Grains that have not stopped after 12 s are placed on the ground under the truck (`lost_age`; 0 grains in the grain-pool run above).
- When the work tool enters a bed with payload, it passes through the rendered payload down to the floor plate (the payload is not a collision shape). The demo policies keep the work tool above the rim by planning (§2), so this does not happen in the demos. `tests/test_excavator_truck_clearance.py` also turns the inside of the bed (from the floor to the rim) into a box and checks that the work tool of the planned loading does not enter it.

### Video frames

In the multi-machine `excavator` camera view of the dump of the 2nd cycle and the return swing (dynamic motion model, 24 to 34 s), and in the `follow_a` view of the reverse entry, the dump and the exit (kinematic motion model), the bucket is above the bed and is not seen passing through the side walls or the cab (the camera is far, and differences of a few cm are not visible).

### Whether to make the bed walls collision shapes (loading)

`GenesisWLConfig.truck_walls` is True by default (it can be removed with `--no-truck-walls`). As the table above shows, with the current policy neither grains nor the bucket reach the walls, and the result does not change. It exists so that a bucket or grains do not pass through the bed walls when they get there because of a policy error; the cost is only 4 fixed boxes.

## 5. How the masks of the dynamic motion model work

Genesis 1.5.0's rigid-body solver makes two geometries a and b contact candidates only when `(contype_a & conaffinity_b) | (contype_b & conaffinity_a) != 0` (`genesis/engine/solvers/rigid/collider/collider.py`; the masks of MJCF and USD entities only act within that entity). URDF geometries get `contype = conaffinity = 1` on loading, and `gs.morphs.URDF` has no per-link mask setting. So the masks in the geometry descriptions (`geom.desc`) are rewritten before the scene is built (`site_physical.set_tool_masks`, `add_tool_affinity`).

| Geometry | contype | conaffinity |
|---|---|---|
| Excavator and dozer work tool (dynamic motion model) | `TOOL_CONTACT_BIT` (1 << 17) | `TOOL_CONTACT_BIT` |
| Excavator and dozer body and track rollers (dynamic motion model) | 1 | 1 \| `TOOL_CONTACT_BIT` |
| Multi-machine trucks, multi-machine wheel loader in the dynamic motion model | 1 | 1 \| `TOOL_CONTACT_BIT` |
| Plane, support plates, support boxes (default) | 0xFFFF | 0xFFFF |
| Quarry collision height field (fixed value in Genesis) | 1 | 1 |
| Rigid grains | 0xFFFF | 0xFFFF \| `PROXY_MASK` |
| Tool proxy (MeshSet) | `PROXY_MASK` (1 << 16) | 0 |

Verification: `tests/test_contacts_genesis.py` builds scenes in Genesis and checks this (§4). Rewriting `geom.desc` is not a public API (`gs.options.patches.Geom` has no masks either), so check with this test when Genesis is upgraded. `tests/test_clearance.py` checks by computation, without Genesis, that the mask combinations in this table hit or do not hit as intended.
