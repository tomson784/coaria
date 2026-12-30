"""Run one scripted scoop cycle in Genesis + T0 terrain; log, video and plots.

  PYTHONPATH=src .venv/bin/python scripts/run_dig.py --machine cad_wl --material soil
  PYTHONPATH=src .venv/bin/python scripts/run_dig.py --material coarse_rock \
      --cameras side,front,chase,closeup        # 2x2 multi-view video (offline speed)
  PYTHONPATH=src .venv/bin/python scripts/run_dig.py --cameras ego,chase  # forward-facing ego camera
  PYTHONPATH=src .venv/bin/python scripts/run_dig.py --motion kinematic   # pose set directly, no machine dynamics
  PYTHONPATH=src .venv/bin/python scripts/run_dig.py --policy idle --viewer --realtime  # stand still

Outputs in outputs/dig/<machine>_<material>/: config.toml (settings of the run, for
scripts/simulate.py), report.json, log.csv, dig_<view>.mp4, dig_grid.mp4, frame_*.png and plots
(scripts/plot_dig.py is called at the end).
"""
import argparse
import dataclasses
import json
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig, dynamic_layer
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
from coaria.policies.wheel_loader_dig import DigParams, WheelLoaderDigPolicy
from coaria.provenance import run_provenance
from coaria.robots.wheel_loader import MODELS
from coaria.sim_config import (
    add_config_options,
    check_method,
    file_errors,
    parse_with_config,
    save_config,
)
from coaria.terrain.protocol import ledger_errors
from coaria.terrain.resistance import PART_COLUMNS, part_values

# Per model (WheelLoaderSpec.dig_boom / edge_x0, from scripts/calibrate_dig_boom.py): lowest boom
# angle at which the front wheels carry load and the bucket clears the ground, and the resulting
# edge x (m, from spawn). Scenario knowledge for the scripted expert, not live GT.
PENETRATION = 3.0  # m beyond the pile toe at which crowding starts (front wheels reach the toe)

ap = argparse.ArgumentParser()
add_renamed_option(ap, "--machine", "--model", default="cad_wl",
                   help="wheel loader: cad_wl (default, assets/models) or a wheel-loader machine "
                        "package on COARIA_MACHINE_PATH / --machine-file "
                        "(docs/extending/tutorial_own_machine.md; formerly --model)")
add_machine_file_option(ap)
ap.add_argument("--material", default="soil")
ap.add_argument("--policy", default="demo", choices=["demo", "idle"],
                help="demo: the scripted scoop cycle (default); idle: the loader stands still "
                     "(speed 0, boom / bucket held, articulation kept; coaria.policies.idle)")
ap.add_argument("--seconds", type=float, default=None,
                help="episode length (default 40 s; 30 s with --policy idle)")
ap.add_argument("--cameras", default="", help="comma list: side,front,chase,closeup,overview,cab,"
                                               "ego (body-fixed forward-facing camera, VLA policy view)")
ap.add_argument("--res", default="640x360")
ap.add_argument("--viewer", action="store_true")
ap.add_argument("--realtime", action="store_true", help="throttle to wall clock")
ap.add_argument("--no-dump", action="store_true")
ap.add_argument("--no-scenery", action="store_true")
ap.add_argument("--plant", default="cad", choices=["field", "cad"],
                help="plant beside the floor: the assets/models conveyor (default, CAD models "
                     "only) or the field's own")
ap.add_argument("--field", default="pit", choices=["pit", "river"],
                help="background field: open-pit mine type or former-river gravel pit")
ap.add_argument("--no-shadow", action="store_true", help="disable the shadow pass")
add_render_options(ap)  # --renderer, --quality (resolved by check_renamed)
ap.add_argument("--randomize-camera", action="store_true",
                help="sample the camera image post-processing per camera (seeded; appearance "
                     "only, not the camera pose or field of view)")
ap.add_argument("--quality-set", default="",
                help="override preset fields, e.g. supersample=1,sky_haze=0,camera_model=none")
ap.add_argument("--no-wheel-support", action="store_true")
add_renamed_option(ap, "--grains", "--rocks", type=int, default=None,
                help="rigid grain pool size; default: 60 for every material "
                     "with a GrainSpec (0 with --granular); 0: T0 only")
ap.add_argument("--grain-cohesion", type=float, default=1.0,
                help="scale of the grain cohesion / viscous damping of the material (GrainSpec); "
                     "0: dry grains")
add_renamed_option(ap, "--show-parked-grains", "--show-parked-rocks", action="store_true",
                help="also draw the parked pool grains (measurement: render cost)")
ap.add_argument("--no-plots", action="store_true")
ap.add_argument("--out", default="outputs/dig")
ap.add_argument("--camera-hz", type=int, default=20, help="rendering rate (frames held between)")
ap.add_argument("--render", default=None, choices=["sync", "async", "async-drop", "deferred"],
                help="default deferred (sync with --viewer). sync: render in the step() call; async: render in a worker process, "
                     "waiting for the previous frame (no frame lost); async-drop: skip camera "
                     "ticks while the worker is busy (realtime); deferred (deferred readback, not "
                     "deferred shading): draw in the step() call, read the images back at the next camera tick (frames one render "
                     "late with their acquisition stamp)")
ap.add_argument("--device", default="cpu", choices=["cpu", "gpu"], help="Genesis backend")
ap.add_argument("--log-contacts", action="store_true",
                help="log the rigid contact count per control step (measurement)")
ap.add_argument("--tag", default="")
# EXPERIMENTAL entity versions (docs/granular_entities.md); T0 stays the default
ap.add_argument("--granular", default="t0", choices=["t0", "mpm", "pbd"],
                help="EXPERIMENTAL: local patch simulated by Genesis particles (mpm = MPM.Sand, "
                     "pbd = PBD.Liquid; both need --device gpu)")
ap.add_argument("--granular-scene", default="", choices=["", "small_pile", "face"],
                help="small_pile: pile that fits the particle budget (default with a patch; "
                     "also usable with --granular t0 as baseline); face: patch at the dig face "
                     "of the standard pile")
ap.add_argument("--cell", type=float, default=None,
                help="T0 heightfield cell (m); default: the scene's (0.1, fleet 0.2). Coarser: fewer cells to dig / relax / draw, the terrain is drawn coarser")
ap.add_argument("--granular-region", default="", help="x0,y0,x1,y1 (m); default from the scene")
ap.add_argument("--particle-budget", type=int, default=0,
                help="0: auto, 32768 particles of 0.05 m scaled to the same volume at the psize")
ap.add_argument("--granular-psize", type=float, default=0.05,
                help="m; 0.1 / m or a multiple of the 0.1 m cell (0.2, 0.3: coarse)")
ap.add_argument("--granular-grid-density", type=float, default=0.0,
                help="MPM cells per m; 0: auto, 0.5 / psize (10 at 0.05)")
ap.add_argument("--granular-vis", default="particle", choices=["particle", "levelset"])
ap.add_argument("--granular-scheme", default="region", choices=["region", "cut"],
                help="region: the whole region becomes particles while the edge is in it; cut: "
                     "only what the bucket cuts becomes particles, particles that reach the "
                     "ground go back into the heightfield one by one (hybrid)")
ap.add_argument("--granular-config", default="",
                help="per-machine particle profile (JSON / YAML, coaria.terrain.granular_profile); "
                     "its wheel_loader entry overrides --granular / --granular-scheme / "
                     "--granular-spawn / psize / grid density / budget")
ap.add_argument("--granular-spawn", default="bucket", choices=["bucket", "cut"],
                help="cut scheme: put the cut material inside the bucket (filled from the back "
                     "wall) or where it was cut")
ap.add_argument("--substeps", type=int, default=2)
add_renamed_option(ap, "--motion", "--dynamics", LEGACY_MOTION, default="dynamic",
                   choices=["dynamic", "kinematic"],
                   help="motion model: dynamic = Genesis rigid-body machine (default); "
                        "kinematic = pose set directly from the same commands, terrain reaction "
                        "not fed back (formerly --dynamics physical|kinematic)")
add_resistance_option(ap)
add_relaxation_option(ap)
add_firm_soil_options(ap)
add_actuators_option(ap)
add_config_options(ap)
args = parse_with_config(ap, "run_dig.py")
check_renamed(ap, args)
check_method(ap, args)
apply_machine_files(ap, args)
if args.machine not in MODELS:
    ap.error(f"--machine {args.machine!r}: not a wheel loader (built in: {sorted(MODELS)}; or a "
             "wheel-loader machine package on COARIA_MACHINE_PATH / --machine-file)")
# default: deferred (RTF first, frames one render late with their acquisition stamp);
# the interactive viewer needs sync
if args.render is None:
    args.render = "sync" if args.viewer else "deferred"
if args.seconds is None:
    args.seconds = 30.0 if args.policy == "idle" else 40.0

cams = tuple(c for c in args.cameras.split(",") if c)
w, h = camera_resolution(ap, args.res)
with file_errors(args, "--granular-region: "):
    region = (tuple(float(v) for v in args.granular_region.split(","))
              if args.granular_region else None)
cfg = GenesisWLConfig(model=args.machine, material=args.material, cameras=cams,
                      camera_res=(w, h), show_viewer=args.viewer, scenery=not args.no_scenery, scenery_field=args.field, plant=args.plant,
                      wheel_support=not args.no_wheel_support, grain_pool=args.grains,
                      grain_cohesion=args.grain_cohesion, hide_parked_grains=not args.show_parked_grains,
                      shadow=not args.no_shadow, camera_hz=args.camera_hz,
                      renderer=args.renderer, render_quality=args.quality,
                      render_randomize=args.randomize_camera,
                      render_overrides=args.quality_set,
                      render_mode=(args.render if args.render in ("sync", "deferred")
                                   else "async"),
                      render_wait=args.render != "async-drop", device=args.device,
                      log_contacts=args.log_contacts, substeps=args.substeps,
                      granular=args.granular, granular_scene=args.granular_scene,
                      granular_region=region,
                      particle_budget=args.particle_budget, granular_psize=args.granular_psize,
                      granular_grid_density=args.granular_grid_density,
                      granular_vis=args.granular_vis, granular_scheme=args.granular_scheme,
                      granular_spawn=args.granular_spawn, motion=args.motion,
                      resistance=args.resistance, relaxation=args.relaxation, pile_soil=args.pile_soil,
    firm_soil=firm_soil_values(args),
                      actuators=args.actuators,
                      **({"cell": args.cell} if args.cell else {}))
if args.granular_config:
    from coaria.backends.genesis_wl import apply_granular_profile
    from coaria.terrain.granular_profile import load_profile
    try:
        with file_errors(args):
            cfg = apply_granular_profile(cfg, load_profile(args.granular_config))
    except (ValueError, TypeError, ImportError) as e:
        ap.error(f"--granular-config: {e}")
try:
    with file_errors(args):
        be = GenesisWheelLoaderBackend(cfg)
except ValueError as e:  # e.g. particles on the CPU: a CLI error, not a traceback
    ap.error(str(e))
cfg = be.cfg  # the granular scene may replace the pile (small_pile)
control_hz = 20
ticks = cfg.physics_hz // control_hz
# small pile: crowd starts 1 m into the pile (the standard 3 m would pass through it)
penetration = 1.0 if cfg.granular_scene == "small_pile" else PENETRATION
pol = WheelLoaderDigPolicy(ticks * be.tick_ns,
                           DigParams(dig_boom=MODELS[args.machine].dig_boom, dump=not args.no_dump,
                                     approach_distance=cfg.pile_center[0] - cfg.pile_radius
                                     + penetration - MODELS[args.machine].edge_x0))
if args.policy == "idle":
    from coaria.policies.idle import IdleWheelLoaderPolicy
    pol = IdleWheelLoaderPolicy(ticks * be.tick_ns)
experimental = cfg.granular != "t0"
name = f"{args.machine}_{args.material}" + (f"_{args.tag}" if args.tag else "")
out = Path(args.out) / name
out.mkdir(parents=True, exist_ok=True)
run_config = save_config(ap, args, out)

t_build = time.perf_counter()
with file_errors(args):
    be.connect()
t_build = time.perf_counter() - t_build
obs = be.reset()
pol.reset()
v0 = be.terrain.total_volume()
np.save(out / "height_initial.npy", be.terrain.height.copy())
frames: dict[str, list[np.ndarray]] = {c: [] for c in cams}
cols = ["t", "phase", "x", "y", "yaw", "v", "v_cmd", "v_target", "steer", "steer_cmd",
        "steer_target", "boom", "boom_rate_cmd", "boom_target", "bucket", "bucket_rate_cmd",
        "bucket_target", "edge_x", "edge_z", "payload_kg", "rocks_in_bucket_kg", "capacity_m3",
        "total_m3", "terrain_force_N", "cut_m3", "active_rocks", "contacts", "wheel_support_max_m",
        "wall_step_s", "physics_s", "terrain_s", "support_s", "grains_s", "vis_s", "render_s",
        "granular_s", "patch_state", "particles_active", "particles_in_bucket_kg",
        "particle_m3", "ledger_rel_err"]
parts = cfg.resistance != "simple"  # what the digging force is made of
if parts:
    cols += PART_COLUMNS
rows = []
max_payload = 0.0
max_ledger_err = 0.0
max_particle_load = 0.0
ledger_msgs: list[str] = []
prev_tm = dict(be.timing)
max_late = 0.0
start = time.perf_counter()
n_steps = int(args.seconds * control_hz)
for k in range(n_steps):
    t_step = time.perf_counter()
    act = pol.act(obs)
    be.send_action(act)
    obs = be.step(ticks)
    wall_step = time.perf_counter() - t_step
    gt = be.ground_truth()
    rho = be.material.density
    load = gt.payload_mass + (gt.rocks_in_bucket_volume + gt.particles_in_bucket_volume) * rho
    # ledger every control step (privileged measurement): total incl. the truck bed vs initial
    tot = be.terrain.total_volume() + (be.truck_load.volume if be.truck_load is not None else 0.0)
    ledger_err = abs(tot - v0) / v0
    max_ledger_err = max(max_ledger_err, ledger_err)
    errs = ledger_errors(be.terrain, v0, extra_volume=tot - be.terrain.total_volume()) \
        + be.granular_check()
    if errs and not ledger_msgs:
        ledger_msgs = [f"t={obs.stamp.ns / 1e9:.2f}: {e}" for e in errs]
    max_particle_load = max(max_particle_load, gt.particles_in_bucket_volume)
    max_payload = max(max_payload, load)
    tm = {kk: be.timing[kk] - prev_tm[kk] for kk in be.timing}
    prev_tm = dict(be.timing)
    tg = be.targets_log
    s = obs.state
    rows.append([obs.stamp.ns / 1e9, pol.phase, gt.base_pos[0], gt.base_pos[1], gt.base_yaw,
                 s.vehicle_velocity, act.target_vehicle_velocity, tg[0], s.articulation_angle,
                 act.target_articulation_angle, tg[1], s.boom_angle, act.target_boom_velocity,
                 tg[2], s.bucket_angle, act.target_bucket_velocity, tg[3], gt.edge_pos[0],
                 gt.edge_pos[2], gt.payload_mass, gt.rocks_in_bucket_volume * rho,
                 gt.capacity, gt.total_volume, float(np.linalg.norm(gt.last.force)),
                 gt.last.cut_volume, gt.active_rocks, gt.contacts, float(np.max(gt.wheel_support_h)),
                 wall_step, tm["physics"], tm["terrain"], tm["support"], tm["grains"], tm["vis"],
                 tm["render"], tm["granular"], gt.patch_state, gt.particles_active,
                 gt.particles_in_bucket_volume * rho, gt.particle_volume, ledger_err]
                + (part_values(be.terrain.last_resistance) if parts else []))
    for sf in obs.sensors:
        frames[sf.name.removeprefix("camera_")].append(sf.payload)
    late = (time.perf_counter() - start) - (k + 1) / control_hz  # >0: behind wall clock
    max_late = max(max_late, late)
    if args.realtime:
        lag = -late
        if lag > 0:
            time.sleep(lag)
    if pol.phase == "done" and pol.phase_t > 1.5:
        break
wall = time.perf_counter() - start
sim = obs.stamp.ns / 1e9
v1 = be.terrain.total_volume()
step_wall = np.array([r[cols.index("wall_step_s")] for r in rows])
period = 1.0 / control_hz
report = {
    "scene": "dig",  # demo scene (scripts/demo_manifest.py scene_of_report)
    # machine (formerly "model", still written with the same value for old readers)
    "machine": args.machine, "model": args.machine, "material": args.material,
    "cameras": list(cams),
    "policy": args.policy,
    "cell": cfg.cell,  # T0 heightfield cell (m)
    "resistance": cfg.resistance,  # digging resistance model
    "relaxation": cfg.relaxation, "firm_soil": be.firm_soil_report(),
    # response of the machine to its commands
    "actuators": actuators_table(machine_actuators(cfg.actuators, args.machine)),
    "camera_res": [w, h], "camera_hz": args.camera_hz, "render": args.render,
    "renderer": args.renderer, "quality": args.quality, "quality_set": args.quality_set,
    "field": args.field,
    "plant": args.plant,
    # wheel spring-dampers: parameters, None when the wheels are fixed to the body
    "wheel_suspension": (dataclasses.asdict(be.spec.suspension)
                         if getattr(be, "susp_dofs", None) else None),
    "randomize_camera": args.randomize_camera,
    # sync only (async: the worker does it): cumulative sensor-model post-processing time
    "camera_post_s": (be.vis.pipe.post_ms / 1e3
                      if be.vis is not None and be.vis.pipe is not None else None),
    "camera_model": (be.vis.pipe.params() if be.vis is not None and be.vis.pipe is not None
                     else None),
    "render_stats": be.render_stats(), "shadow": not args.no_shadow,
    "realtime_throttle": args.realtime,
    "max_behind_wall_s": max_late, "scenery": cfg.scenery, "wheel_support": cfg.wheel_support,
    "grain_pool_size": be.grains.n if be.grains else 0,
    "dynamic_layer": dynamic_layer(cfg),  # "rigid_pool" | "t0" | granular kind
    # grain bonds actually applied (GrainSpec x grain_cohesion; terrain/grain_cohesion.py)
    "grain_cohesion": ({"cohesion_pa": be.grains.cohesion, "viscous_damping": be.grains.viscous_damping,
                        "range_m": be.grains.grain.cohesion_range, "wall_s": be.grains.cohesion_wall_s}
                       if be.grains else None),
    "hide_parked_grains": cfg.hide_parked_grains,
    "terrain_origin": list(cfg.terrain_origin), "terrain_size": list(cfg.terrain_size),
    "device": args.device, "log_contacts": args.log_contacts,
    "sim_s": sim, "wall_s": wall, "rtf": sim / wall, "build_s": t_build,
    # the first control step includes lazy kernel compilation (large on the GPU backend)
    "first_step_s": float(step_wall[0]),
    "rtf_excl_first_step": (sim - period) / max(wall - float(step_wall[0]), 1e-9),
    "control_period_s": period,
    "step_wall_ms": {"mean": 1e3 * step_wall.mean(), "p50": 1e3 * np.percentile(step_wall, 50),
                     "p99": 1e3 * np.percentile(step_wall, 99), "max": 1e3 * step_wall.max()},
    "overrun_fraction": float(np.mean(step_wall > period)),
    "phases": pol.log, "max_load_kg": max_payload,
    "volume_initial_m3": v0, "volume_final_m3": v1, "volume_rel_error": abs(v1 - v0) / v0,
    "outside_m3": be.terrain.outside_volume,
    "grain_stats": be.grains.stats if be.grains else None,
    "timing_s": {kk: round(vv, 3) for kk, vv in be.timing.items()},
    "versions": {"python": sys.version.split()[0]},
    # EXPERIMENTAL entity versions: ledger checked every control step
    "experimental": experimental,
    "granular": cfg.granular, "granular_scene": cfg.granular_scene,
    "granular_scheme": cfg.granular_scheme, "granular_spawn": cfg.granular_spawn,
    "granular_region": list(cfg.granular_region) if cfg.granular_region else None,
    "substeps": be._substeps,  # = --substeps; raised to the MPM bound only for coarse psize
    "mpm_substeps_requested": cfg.substeps, "mpm_substeps_used": be._substeps,
    "granular_psize": cfg.granular_psize, "granular_grid_density": cfg.granular_grid_density,
    "particle_budget": cfg.particle_budget,
    "ledger_max_rel_err": max_ledger_err, "ledger_errors": ledger_msgs,
    "max_particles_in_bucket_m3": max_particle_load,
    "particle_patch": be.patch.summary() if be.patch is not None else None,
    # motion model (key `motion`), timeouts of the demo policy that fired
    **be.motion_summary(),
    "phase_timeouts": pol.timeouts,
}
import importlib.metadata as md

for pkg in ("genesis-world", "torch", "numpy"):
    try:
        report["versions"][pkg] = md.version(pkg)
    except md.PackageNotFoundError:
        report["versions"][pkg] = "not installed"
print(json.dumps({kk: report[kk] for kk in ("machine", "material", "policy", "motion", "cameras", "rtf",
                                             "sim_s",
                                             "wall_s", "step_wall_ms", "overrun_fraction",
                                             "max_load_kg", "volume_rel_error", "grain_pool_size",
                                             "dynamic_layer", "grain_cohesion", "grain_stats",
                                             "timing_s", "experimental", "granular",
                                             "ledger_max_rel_err", "ledger_errors",
                                             "max_particles_in_bucket_m3", "particle_patch",
                                             "build_s", "first_step_s", "phase_timeouts")},
                 indent=1))
report["provenance"] = run_provenance()  # commit and time, for GALLERY.md
report["config"] = run_config  # input file and settings (coaria.sim_config.save_config)
(out / "report.json").write_text(json.dumps(report, indent=1))
with open(out / "log.csv", "w") as f:
    f.write(",".join(cols) + "\n")
    f.writelines(",".join(str(x) for x in r) + "\n" for r in rows)
if any(frames.values()):
    import imageio
    for c, fr in frames.items():
        imageio.mimsave(out / f"dig_{c}.mp4", fr, fps=20, macro_block_size=8)
    n = min(len(fr) for fr in frames.values())
    views = list(frames)
    if len(views) >= 2:
        grid_cols = 2
        grid = []
        blank = np.zeros_like(frames[views[0]][0])
        for i in range(n):
            tiles = [frames[c][i] for c in views] + [blank] * (-len(views) % grid_cols)
            rows_img = [np.concatenate(tiles[j:j + grid_cols], 1)
                        for j in range(0, len(tiles), grid_cols)]
            grid.append(np.concatenate(rows_img, 0))
        imageio.mimsave(out / "dig_grid.mp4", grid, fps=20, macro_block_size=8)
        src = grid
    else:
        src = frames[views[0]]
    phases = [r[1] for r in rows]
    for ph in ("approach", "crowd", "curl", "reverse", "dump"):
        if ph in phases:
            i = min(phases.index(ph) + 10, len(src) - 1)
            imageio.imwrite(out / f"frame_{ph}.png", src[i])
np.save(out / "height_final.npy", be.terrain.height)
be.disconnect()
if not args.no_plots:
    subprocess.run([sys.executable, str(Path(__file__).with_name("plot_dig.py")), str(out)],
                   check=False)
