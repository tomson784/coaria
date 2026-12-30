"""Wheel loader loads crushed stone from a pile into a dump truck (V-pattern, several passes).

  PYTHONPATH=src .venv/bin/python scripts/run_truck_loading.py                      # headless
  PYTHONPATH=src .venv/bin/python scripts/run_truck_loading.py \
      --cameras truck_side,bed,chase,overview                                       # 4-view video
  PYTHONPATH=src .venv/bin/python scripts/run_truck_loading.py --motion kinematic   # no dynamics
  PYTHONPATH=src .venv/bin/python scripts/run_truck_loading.py --policy idle --viewer --realtime

Outputs in outputs/truck/<machine>_<material>[_tag]/: config.toml (settings of the
run, for scripts/simulate.py), report.json, log.csv, load_<view>.mp4, load_grid.mp4,
frame_<phase>.png, plot_truck.png. Machines: cad_wl and cad_truck (assets/models),
or a wheel-loader / dump-truck machine package for --machine / --truck (COARIA_MACHINE_PATH or
--machine-file; docs/extending/tutorial_own_machine.md). The layout (pile, truck spot, dump
point) is set for cad_wl and cad_truck; another size may need its own. Policy:
coaria.policies.truck_loading (dead reckoning).
"""
import argparse
import dataclasses
import json
import sys
import time
from pathlib import Path

import numpy as np

from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, dynamic_layer
from coaria.backends.truck_scenario import make_policy, truck_loading_config
from coaria.cli_compat import (
    add_actuators_option,
    add_firm_soil_options,
    add_relaxation_option,
    add_renamed_option,
    add_render_options,
    add_resistance_option,
    camera_resolution,
    check_renamed,
    firm_soil_values,
)
from coaria.core.actuator_table import actuators_table
from coaria.core.naming import LEGACY_MOTION
from coaria.machines.package import (
    add_machine_file_option,
    apply_machine_files,
    machine_actuators,
)
from coaria.provenance import run_provenance
from coaria.robots.dump_truck import TRUCKS
from coaria.robots.wheel_loader import MODELS
from coaria.sim_config import (
    add_config_options,
    check_method,
    file_errors,
    parse_with_config,
    save_config,
)
from coaria.terrain.protocol import ledger_errors

ap = argparse.ArgumentParser()
add_renamed_option(ap, "--machine", "--model", default="cad_wl",
                   help="wheel loader: cad_wl (default, assets/models) or a wheel-loader machine "
                        "package (COARIA_MACHINE_PATH / --machine-file; formerly --model)")
ap.add_argument("--material", default="crushed_stone")
ap.add_argument("--truck", default="cad_truck",
                help="dump truck: cad_truck (default, assets/models) or a dump-truck machine "
                     "package (COARIA_MACHINE_PATH / --machine-file)")
add_machine_file_option(ap)
ap.add_argument("--passes", type=int, default=2, help="bucket loads into the truck")
ap.add_argument("--policy", default="demo", choices=["demo", "idle"],
                help="demo: the loading cycle (default); idle: the loader stands at its start "
                     "beside the parked truck (speed 0, boom / bucket held; coaria.policies.idle)")
ap.add_argument("--seconds", type=float, default=None,
                help="episode length (default 160 s, ends when the passes are done; 30 s with "
                     "--policy idle)")
ap.add_argument("--cameras", default="", help="comma list: truck_side,bed,overview (fixed) and "
                                               "side,front,chase,closeup,cab,ego (body-fixed forward-facing camera)")
ap.add_argument("--res", default="640x360")
ap.add_argument("--realtime", action="store_true")
ap.add_argument("--viewer", action="store_true")
ap.add_argument("--no-scenery", action="store_true")
ap.add_argument("--plant", default="cad", choices=["field", "cad"],
                help="plant beside the floor: the assets/models conveyor (default, CAD models "
                     "only) or the field's own")
ap.add_argument("--field", default="pit", choices=["pit", "river"],
                help="background field: open-pit mine type or former-river gravel pit")
ap.add_argument("--no-shadow", action="store_true")
add_render_options(ap)  # --renderer, --quality (resolved by check_renamed)
ap.add_argument("--randomize-camera", action="store_true",
                help="sample the camera image post-processing per camera (seeded; appearance "
                     "only, not the camera pose or field of view)")
ap.add_argument("--quality-set", default="",
                help="override preset fields, e.g. supersample=1,sky_haze=0,camera_model=none")
ap.add_argument("--out", default="outputs/truck")
ap.add_argument("--camera-hz", type=int, default=20, help="rendering rate (frames held between)")
ap.add_argument("--render", default=None, choices=["sync", "async", "async-drop", "deferred"],
                help="default deferred (sync with --viewer). sync: render in the step() call; async: render in a worker process, "
                     "waiting for the previous frame (no frame lost); async-drop: skip camera "
                     "ticks while the worker is busy (realtime); deferred (deferred readback, not "
                     "deferred shading): draw in the step() call, read the images back at the next camera tick (frames one render "
                     "late with their acquisition stamp)")
add_renamed_option(ap, "--grains", "--rocks", type=int, default=None,
                help="rigid grain pool size; default: 60 for every material "
                     "with a GrainSpec; 0: T0 only")
ap.add_argument("--grain-cohesion", type=float, default=1.0,
                help="scale of the grain cohesion / viscous damping (GrainSpec); 0: dry grains")
ap.add_argument("--cell", type=float, default=None,
                help="T0 heightfield cell (m); default: the scene's (0.1, fleet 0.2). Coarser: fewer cells to dig / relax / draw, the terrain is drawn coarser")
ap.add_argument("--tag", default="")
ap.add_argument("--no-truck-walls", action="store_true",
                help="bed walls not as colliders (chassis + cab boxes only; docs/contacts.md)")
add_renamed_option(ap, "--motion", "--dynamics", LEGACY_MOTION, default="dynamic",
                   choices=["dynamic", "kinematic"],
                   help="motion model: dynamic = Genesis rigid-body wheel loader "
                        "(default); kinematic = pose set directly from the same commands, terrain "
                        "reaction not fed back (formerly --dynamics physical|kinematic)")
add_resistance_option(ap)
add_relaxation_option(ap)
add_firm_soil_options(ap)
add_actuators_option(ap)
add_config_options(ap)
args = parse_with_config(ap, "run_truck_loading.py")
check_renamed(ap, args)
check_method(ap, args)
apply_machine_files(ap, args)
if args.machine not in MODELS:
    ap.error(f"--machine {args.machine!r}: not a wheel loader (built in: {sorted(MODELS)}; or a "
             "wheel-loader machine package)")
if args.truck not in TRUCKS:
    ap.error(f"--truck {args.truck!r}: not a dump truck (built in: {sorted(TRUCKS)}; or a "
             "dump-truck machine package)")
# default: deferred (RTF first, frames one render late with their acquisition stamp);
# the interactive viewer needs sync
if args.render is None:
    args.render = "sync" if args.viewer else "deferred"
if args.seconds is None:
    args.seconds = 30.0 if args.policy == "idle" else 160.0

cams = tuple(c for c in args.cameras.split(",") if c)
w, h = camera_resolution(ap, args.res)
cfg, params = truck_loading_config(
    args.machine, args.material, args.passes, truck=args.truck, plant=args.plant, cameras=cams, camera_res=(w, h),
    show_viewer=args.viewer, scenery=not args.no_scenery, scenery_field=args.field, shadow=not args.no_shadow,
    render_quality=args.quality, renderer=args.renderer,
    render_randomize=args.randomize_camera,
    render_overrides=args.quality_set,
    grain_pool=args.grains, grain_cohesion=args.grain_cohesion, camera_hz=args.camera_hz,
    render_mode=(args.render if args.render in ("sync", "deferred") else "async"),
    render_wait=args.render != "async-drop", motion=args.motion,
    resistance=args.resistance, relaxation=args.relaxation, pile_soil=args.pile_soil,
    firm_soil=firm_soil_values(args),
    actuators=args.actuators,
    **({"cell": args.cell} if args.cell else {}))
if args.no_truck_walls:
    cfg = dataclasses.replace(cfg, truck_walls=False)
truck, truck_pose = cfg.truck, cfg.truck_pose
try:
    with file_errors(args):
        be = GenesisWheelLoaderBackend(cfg)
except ValueError as e:  # settings that do not fit: a CLI error, not a traceback
    ap.error(str(e))
control_hz = 20
ticks = cfg.physics_hz // control_hz
name = f"{args.machine}_{args.material}" + (f"_{args.tag}" if args.tag else "")
out = Path(args.out) / name
out.mkdir(parents=True, exist_ok=True)
run_config = save_config(ap, args, out)
spec = be.spec
pol = make_policy(be, params, control_hz)
geom = pol.g  # loader geometry (rear-axle offset for the log), also with --policy idle
idle = args.policy == "idle"
if idle:
    from coaria.policies.idle import IdleWheelLoaderPolicy
    pol = IdleWheelLoaderPolicy(ticks * be.tick_ns)

t_build = time.perf_counter()
with file_errors(args):
    be.connect()
t_build = time.perf_counter() - t_build
obs = be.reset()
pol.reset()
v0 = be.terrain.total_volume() + be.truck_load.volume
np.save(out / "height_initial.npy", be.terrain.height.copy())
frames: dict[str, list[np.ndarray]] = {c: [] for c in cams}
Tinv = np.linalg.inv(be.truck_T)
prof = np.asarray(spec.bucket.profile_xz)
cols = ["t", "phase", "pass", "x", "y", "yaw", "odom_x", "odom_y", "odom_yaw", "v", "steer",
        "boom", "bucket", "edge_x", "edge_y", "edge_z", "bucket_low_z", "over_bed",
        "payload_kg", "truck_m3", "truck_kg", "side_spill_m3", "total_m3", "active_rocks", "wall_step_s",
        "physics_s", "terrain_s", "support_s", "grains_s", "vis_s", "render_s"]
rows = []
dumps = []
min_clear = np.inf
prev_tm = dict(be.timing)
max_late = 0.0
start = time.perf_counter()
for k in range(int(args.seconds * control_hz)):
    t_step = time.perf_counter()
    act = pol.act(obs)
    be.send_action(act)
    obs = be.step(ticks)
    wall_step = time.perf_counter() - t_step
    g = be.ground_truth()
    tm = {kk: be.timing[kk] - prev_tm[kk] for kk in be.timing}
    prev_tm = dict(be.timing)
    s = obs.state
    # rear-axle ground truth (base link origin + offset) for the dead-reckoning check
    Rb = be.base_pose()[1]
    rear = g.base_pos + Rb[:, 0] * geom.base_to_rear_axle
    bp = be._bucket_pose()
    low = min(float((bp.origin + bp.rotation @ np.array([x, 0, z]))[2]) for x, z in prof)
    el = Tinv[:3, :3] @ g.edge_pos + Tinv[:3, 3]
    over = (abs(el[0]) < truck.bed_x[1] + 0.3) and (abs(el[1]) < truck.bed_y[1] + 0.3)
    if over:
        min_clear = min(min_clear, low - truck.rim_z)
    if not idle and pol.phase == "dump" and pol.phase_t < 1e-9:
        ox, oy, oth = pol.pose()
        dumps.append({"t": round(obs.stamp.ns / 1e9, 2), "pass": pol.pass_k,
                      "gt_rear_xy": [round(float(rear[0]), 3), round(float(rear[1]), 3)],
                      "odom_rear_xy": [round(ox, 3), round(oy, 3)],
                      "odom_error_m": round(float(np.hypot(rear[0] - ox, rear[1] - oy)), 3),
                      "yaw_error_deg": round(float(np.degrees(
                          (g.base_yaw - oth + np.pi) % (2 * np.pi) - np.pi)), 2),
                      "edge_in_truck_frame": [round(float(v), 3) for v in el],
                      "planned_edge_xy": [round(float(v), 3) for v in
                                          pol.edge_target_in_bed(pol.pass_k)],
                      "payload_kg": round(g.payload_mass, 1)})
    ox, oy, oth = (np.nan,) * 3 if idle else pol.pose()  # idle: no dead reckoning
    rows.append([obs.stamp.ns / 1e9, pol.phase, pol.pass_k, rear[0], rear[1], g.base_yaw,
                 ox, oy, oth, s.vehicle_velocity, s.articulation_angle, s.boom_angle,
                 s.bucket_angle, *g.edge_pos, low, int(over), g.payload_mass, g.truck_volume,
                 g.truck_mass, g.truck_side_spill, g.total_volume, g.active_rocks, wall_step, tm["physics"],
                 tm["terrain"], tm["support"], tm["grains"], tm["vis"], tm["render"]])
    for sf in obs.sensors:
        frames[sf.name.removeprefix("camera_")].append(sf.payload)
    late = (time.perf_counter() - start) - (k + 1) / control_hz
    max_late = max(max_late, late)
    if args.realtime and late < 0:
        time.sleep(-late)
    if pol.phase == "done":
        break
wall = time.perf_counter() - start
sim_t = obs.stamp.ns / 1e9
g = be.ground_truth()
v1 = g.total_volume
step_wall = np.array([r[cols.index("wall_step_s")] for r in rows])
report = {
    "scene": "truck_loading",  # demo scene (scripts/demo_manifest.py scene_of_report)
    "cell": cfg.cell,  # T0 heightfield cell (m)
    "resistance": be.cfg.resistance,  # digging resistance model
    "relaxation": cfg.relaxation, "firm_soil": be.firm_soil_report(),
    # response of the machine to its commands
    "actuators": actuators_table(machine_actuators(cfg.actuators, args.machine)),
    "renderer": args.renderer, "quality": args.quality, "quality_set": args.quality_set,
    "field": args.field,
    "plant": args.plant,
    # wheel spring-dampers: parameters, None when the wheels are fixed to the body
    "wheel_suspension": (dataclasses.asdict(be.spec.suspension)
                         if getattr(be, "susp_dofs", None) else None),
    "randomize_camera": args.randomize_camera,
    # machine (formerly "model", still written with the same value for old readers)
    "machine": args.machine, "model": args.machine, "material": args.material,
    "passes": args.passes,
    "policy": args.policy,
    "truck": {"spec": truck.name, "pose": truck_pose, "rim_z_m": truck.rim_z,
              "bed_struck_m3": round(truck.bed_volume, 2),
              "nominal_payload_kg": truck.nominal_payload_kg},
    "completed": pol.phase == "done", "phases": pol.log,
    "truck_load_m3": g.truck_volume, "truck_load_kg": g.truck_mass,
    "truck_load_fraction_of_nominal": g.truck_mass / truck.nominal_payload_kg,
    "side_spill_m3": g.truck_side_spill, "bed_max_height_above_rim_m":
        be.truck_load.max_height() - truck.rim_z,
    # fell over the bed walls (VesselLoad.spill_over_rim); highest border cell of the side-board
    # and tailgate rows against the rim, of the front-guard row against the guard top
    "rim_overflow_m3": g.truck_rim_overflow,
    "bed_max_border_height_above_rim_m": float(max(
        be.truck_load.hf.height[0, :].max(), be.truck_load.hf.height[:, [0, -1]].max())
        - truck.rim_z),
    "bed_max_guard_row_height_above_guard_m": float(
        be.truck_load.hf.height[-1, :].max() - (truck.floor_z + truck.guard_height)),
    "min_bucket_clearance_over_bed_m": None if not np.isfinite(min_clear) else min_clear,
    "dumps": dumps, "loader_geometry": geom.__dict__,
    "cameras": list(cams), "camera_res": [w, h], "camera_hz": args.camera_hz,
    "render": args.render, "render_stats": be.render_stats(), "realtime_throttle": args.realtime,
    "sim_s": sim_t, "wall_s": wall, "rtf": sim_t / wall, "build_s": t_build,
    "max_behind_wall_s": max_late,
    "step_wall_ms": {"mean": 1e3 * step_wall.mean(), "p50": 1e3 * np.percentile(step_wall, 50),
                     "p99": 1e3 * np.percentile(step_wall, 99), "max": 1e3 * step_wall.max()},
    "overrun_fraction": float(np.mean(step_wall > 1.0 / control_hz)),
    "volume_initial_m3": v0, "volume_final_m3": v1, "volume_rel_error": abs(v1 - v0) / v0,
    # resolved pool size, dynamic layer and where the grains went
    "grain_pool_size": be.cfg.grain_pool, "dynamic_layer": dynamic_layer(be.cfg),
    "grain_stats": be.grains.stats if be.grains else None,
    "grain_cohesion": ({"cohesion_pa": be.grains.cohesion, "viscous_damping": be.grains.viscous_damping,
                        "wall_s": be.grains.cohesion_wall_s} if be.grains else None),
    "ledger_errors": ledger_errors(be.terrain, v0, extra_volume=be.truck_load.volume),
    "versions": {"python": sys.version.split()[0]},
    # motion model (key `motion`), timeouts of the demo policy that fired
    **be.motion_summary(),
    "phase_timeouts": pol.timeouts,
    # clash monitor of the loader vs the truck (report only; docs/contacts.md)
    "machine_contacts": be.machine_contacts(),
    # the four bed walls exist as static collider boxes (GenesisWLConfig.truck_walls); the
    # kinematic loader never touches them, the grains and the dynamic loader do
    "truck_wall_colliders": be.cfg.truck_walls,
}
import importlib.metadata as md

for pkg in ("genesis-world", "numpy"):
    report["versions"][pkg] = md.version(pkg)
print(json.dumps({kk: report[kk] for kk in (
    "policy", "motion", "completed", "truck_load_m3", "truck_load_kg", "truck_load_fraction_of_nominal",
    "side_spill_m3", "min_bucket_clearance_over_bed_m", "dumps", "rtf", "sim_s",
    "overrun_fraction", "volume_rel_error", "grain_pool_size", "dynamic_layer", "grain_stats",
    "ledger_errors", "phase_timeouts", "machine_contacts")},
    indent=1))
report["provenance"] = run_provenance()  # commit and time, for GALLERY.md
report["config"] = run_config  # input file and settings (coaria.sim_config.save_config)
(out / "report.json").write_text(json.dumps(report, indent=1, default=float))
with open(out / "log.csv", "w") as f:
    f.write(",".join(cols) + "\n")
    f.writelines(",".join(str(x) for x in r) + "\n" for r in rows)
np.save(out / "height_final.npy", be.terrain.height)
np.save(out / "truck_bed_final.npy", be.truck_load.hf.height - be.truck_load.hf.base)
if any(frames.values()):
    import imageio
    for c, fr in frames.items():
        imageio.mimsave(out / f"load_{c}.mp4", fr, fps=20, macro_block_size=8)
    views = list(frames)
    n = min(len(fr) for fr in frames.values())
    if len(views) >= 2:
        blank = np.zeros_like(frames[views[0]][0])
        grid = []
        for i in range(n):
            tiles = [frames[c][i] for c in views] + [blank] * (-len(views) % 2)
            grid.append(np.concatenate([np.concatenate(tiles[j:j + 2], 1)
                                        for j in range(0, len(tiles), 2)], 0))
        imageio.mimsave(out / "load_grid.mp4", grid, fps=20, macro_block_size=8)
        src = grid
    else:
        src = frames[views[0]]
    phases = [r[1] for r in rows]
    for ph in ("crowd", "reverse_turn", "to_truck", "dump", "back_off", "return_turn", "done"):
        idx = [i for i, p_ in enumerate(phases) if p_ == ph]
        if idx:
            # last pass, a moment into the phase
            i = min(idx[-1] if ph == "done" else
                    [j for j in idx if j - 1 not in idx][-1] + 30, len(src) - 1)
            imageio.imwrite(out / f"frame_{ph}.png", src[i])
be.disconnect()

# ------------------------------------------------------------------ plots
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

d = {c: np.array([r[i] for r in rows], dtype=float) for i, c in enumerate(cols) if c != "phase"}
ph = [r[1] for r in rows]
fig, ax = plt.subplots(2, 3, figsize=(17, 9.5))
fig.suptitle(f"{args.machine} loads {args.material} into a {truck.name} dump truck "
             f"({args.passes} passes)")
a = ax[0, 0]
t0 = be.terrain
dh = np.load(out / "height_final.npy") - np.load(out / "height_initial.npy")
ext = (t0.x0, t0.x0 + t0.nx * t0.cell, t0.y0, t0.y0 + t0.ny * t0.cell)
lim = max(float(np.abs(dh).max()), 0.05)
a.imshow(dh.T, origin="lower", extent=ext, cmap="bwr", vmin=-lim, vmax=lim)
corners = np.array([[truck.bed_x[0], truck.bed_y[0]], [truck.bed_x[1], truck.bed_y[0]],
                    [truck.cab_x[1], truck.bed_y[0]], [truck.cab_x[1], truck.bed_y[1]],
                    [truck.bed_x[0], truck.bed_y[1]], [truck.bed_x[0], truck.bed_y[0]]])
cw = (be.truck_T[:2, :2] @ corners.T).T + be.truck_T[:2, 3]
a.plot(cw[:, 0], cw[:, 1], "k-", lw=1.5, label="truck")
a.plot(d["x"], d["y"], "g-", lw=1.2, label="rear axle (ground truth)")
a.plot(d["odom_x"], d["odom_y"], "m--", lw=1.0, label="rear axle (dead reckoning)")
a.plot(d["edge_x"], d["edge_y"], color="0.4", lw=0.6, label="bucket edge")
a.set_aspect("equal")
a.set_title("Top view: terrain change (blue cut / red deposit), paths")
a.legend(fontsize=7, loc="upper left")
a = ax[0, 1]
a.plot(d["t"], d["truck_kg"] / 1000, label="truck bed load [t]")
a.plot(d["t"], d["payload_kg"] / 1000, label="bucket payload [t]")
a.plot(d["t"], d["side_spill_m3"] * be.material.density / 1000, label="spilled beside truck [t]")
a.axhline(truck.nominal_payload_kg / 1000, color="r", ls="--", lw=1, label="nominal 10 t")
a.set_title(f"Material (bulk density {be.material.density:.0f} kg/m3)")
a.set_xlabel("sim time [s]")
a.legend(fontsize=8)
a = ax[0, 2]
a.plot(d["t"], d["edge_z"], label="edge z")
a.plot(d["t"], d["bucket_low_z"], label="bucket lowest point z")
a.fill_between(d["t"], 0, truck.rim_z * d["over_bed"], color="orange", alpha=0.25,
               label="edge over the bed (rim height)")
a.axhline(truck.rim_z, color="r", ls=":", lw=1)
a.set_title(f"Bucket height vs truck rim {truck.rim_z:.2f} m")
a.set_xlabel("sim time [s]")
a.legend(fontsize=8)
a = ax[1, 0]
a.plot(d["t"], d["boom"], label="boom")
a.plot(d["t"], d["bucket"], label="bucket")
a.plot(d["t"], d["steer"], label="articulation")
a.plot(d["t"], d["v"], label="speed [m/s]")
a.set_title("Joints / speed")
a.set_xlabel("sim time [s]")
a.legend(fontsize=8)
a = ax[1, 1]
err = np.hypot(d["x"] - d["odom_x"], d["y"] - d["odom_y"])
a.plot(d["t"], err, label="position error [m]")
a.plot(d["t"], np.degrees(np.abs((d["yaw"] - d["odom_yaw"] + np.pi) % (2 * np.pi) - np.pi)),
       label="yaw error [deg]")
a.set_title("Dead reckoning (speed + articulation) vs ground truth")
a.set_xlabel("sim time [s]")
a.legend(fontsize=8)
a = ax[1, 2]
ms = 1e3
base_ = np.zeros_like(d["t"])
for key, col in (("physics_s", "#4a78c2"), ("terrain_s", "#e08a2c"), ("support_s", "#3c8d40"),
                 ("vis_s", "#8a63c2"), ("render_s", "#8c5a46")):
    a.fill_between(d["t"], base_, base_ + ms * d[key], color=col, alpha=0.8,
                   label=key[:-2], lw=0)
    base_ = base_ + ms * d[key]
a.plot(d["t"], ms * d["wall_step_s"], "k-", lw=0.5, label="wall per step")
a.axhline(50, color="r", ls="--", lw=1)
a.set_title(f"Real time: RTF {report['rtf']:.2f}, overrun "
            f"{100 * report['overrun_fraction']:.0f}%\n(cameras: {','.join(cams) or 'none'})")
a.set_xlabel("sim time [s]")
a.set_ylabel("ms per 50 ms control step")
a.legend(fontsize=7, ncol=2)
for a in ax.flat[1:]:
    for i in range(1, len(ph)):
        if ph[i] == "dump" and ph[i - 1] != "dump":
            a.axvline(d["t"][i], color="0.7", lw=0.6)
fig.tight_layout()
fig.savefig(out / "plot_truck.png", dpi=100)
print("outputs:", out)
