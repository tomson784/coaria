"""Coordinated loading demo: excavator + wheel loader load two dump trucks on one shared terrain.

  PYTHONPATH=src .venv/bin/python scripts/run_fleet.py                                # headless
  PYTHONPATH=src .venv/bin/python scripts/run_fleet.py --cameras overview,excavator,loader,follow_b
  PYTHONPATH=src .venv/bin/python scripts/run_fleet.py --policy idle --cameras overview  # stand still

Outputs in outputs/fleet[/<tag>]: config.toml (settings of the run, for scripts/simulate.py),
report.json, log.csv, fleet_<view>.mp4, fleet_grid.mp4, frame_<t>.png; with --telemetry also
telemetry.csv / telemetry_meta.json (joint angles, bucket forces of the T0 terrain model, truck
states, step time split; coaria.backends.fleet_telemetry), the input of
scripts/make_fleet_telemetry_video.py. The excavator and the wheel loader are simulated bodies
(`--motion kinematic`: they follow their commands without a body); the dump trucks are always
simulated bodies with wheel suspension, driven by wheel speed (coaria.backends.genesis_fleet).
Trucks are cad_truck (not a product model).
Rigid grain pool: 60 grains shared by both tools by default for materials with a
GrainSpec (`--grains 0`: T0 heightfield only, the layer before 2026-12-09).
"""
import argparse
import json
import time
from pathlib import Path

import numpy as np

from coaria.backends.genesis_fleet import FleetConfig, FleetSimulator
from coaria.cli_compat import (
    add_actuators_option,
    add_firm_soil_options,
    add_ground_grip_option,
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
from coaria.machines.package import machine_actuators
from coaria.provenance import run_provenance
from coaria.sim_config import (
    FLEET_MACHINES,
    add_config_options,
    check_method,
    file_errors,
    parse_with_config,
    save_config,
)
from coaria.terrain.protocol import ledger_errors

ap = argparse.ArgumentParser()
ap.add_argument("--cameras", default="", help="comma list: overview,excavator,loader,aerial,top (fixed), "
                "follow_a,follow_b (truck), ego_excavator,ego_loader,ego_truck_a,ego_truck_b "
                "(body-fixed forward-facing cameras)")
ap.add_argument("--res", default="640x360")
ap.add_argument("--policy", default="demo", choices=["demo", "idle"],
                help="demo: the loading demo (default); idle: every machine stands still, the "
                     "trucks parked at their loading spots (coaria.policies.idle)")
ap.add_argument("--seconds", type=float, default=None,
                help="upper limit (default 150 s, ends when both trucks left; 30 s with "
                     "--policy idle, which runs the whole time)")
ap.add_argument("--cycles", type=int, default=6, help="excavator dig cycles into truck A")
ap.add_argument("--passes", type=int, default=2, help="wheel-loader passes into truck B")
ap.add_argument("--no-scenery", action="store_true")
ap.add_argument("--field", default="pit", choices=["pit", "river"],
                help="background field: open-pit mine type or former-river gravel pit")
ap.add_argument("--no-shadow", action="store_true")
add_render_options(ap)  # --renderer, --quality (resolved by check_renamed)
ap.add_argument("--render", default=None, choices=["sync", "deferred"],
                help="default deferred. sync: read each camera image in the step; deferred: read it back at the "
                     "next camera tick (frames one render late with their acquisition stamp)")
ap.add_argument("--randomize-camera", action="store_true",
                help="sample the camera image post-processing per camera (seeded; appearance "
                     "only, not the camera pose or field of view)")
ap.add_argument("--quality-set", default="",
                help="override preset fields, e.g. supersample=1,sky_haze=0,camera_model=none")
ap.add_argument("--models", default="cad", choices=["cad"],
                help="machine set: cad (the only one; assets/models: backhoe, wheel loader, dump "
                     "trucks, belt conveyor with hopper)")
ap.add_argument("--telemetry", action="store_true",
                help="record telemetry.csv (one row per control step; coaria.backends.fleet_telemetry)")
ap.add_argument("--no-truck-genesis", action="store_true",
                help="telemetry without the Genesis reads of the trucks (their columns NaN)")
ap.add_argument("--stream-video", action="store_true",
                help="write the camera frames to the videos during the run (after the step timing) "
                     "instead of keeping them in memory; no fleet_grid.mp4")
ap.add_argument("--granular-config", default="",
                help="EXPERIMENTAL per-machine particle profile (JSON / YAML, "
                     "coaria.terrain.granular_profile): machines excavator / loader (tool t0 | region | cut), "
                     "truck_a / truck_b (bed t0); needs --device gpu")
ap.add_argument("--device", default="cpu", choices=["cpu", "gpu"])
ap.add_argument("--granular-substeps", type=int, default=5)
add_renamed_option(ap, "--grains", "--rocks", type=int, default=None,
                help="rigid grain pool size: default auto (60 for materials with a "
                     "GrainSpec, 0 with particles); 0 = T0 heightfield only")
ap.add_argument("--grain-cohesion", type=float, default=1.0,
                help="scale of the material's grain cohesion / viscous damping (0 = dry grains)")
ap.add_argument("--material", default="crushed_stone",
                help="terrain material (coaria.terrain.heightfield.MATERIALS)")
ap.add_argument("--out", default="outputs/fleet")
ap.add_argument("--tag", default="")
ap.add_argument("--cell", type=float, default=None,
                help="T0 heightfield cell (m); default: the scene's (0.1, fleet 0.2). Coarser: fewer cells to dig / relax / draw, the terrain is drawn coarser")
add_renamed_option(ap, "--motion", "--dynamics", LEGACY_MOTION, default="dynamic",
                   choices=["dynamic", "kinematic"],
                   help="motion model of the excavator and the loader: dynamic (default) = "
                        "roller-crawler backhoe and genesis_wl's dynamic wheel "
                        "loader in the same scene (CAD models only; also with --granular-config); "
                        "kinematic = the poses follow the commands exactly. "
                        "Formerly --dynamics physical|kinematic")
add_resistance_option(ap)
add_relaxation_option(ap)
add_firm_soil_options(ap)
add_ground_grip_option(ap)
add_actuators_option(ap)
add_config_options(ap)
args = parse_with_config(ap, "run_fleet.py")
check_renamed(ap, args)
check_method(ap, args, ("cad_backhoe", "cad_wl"))
if args.render is None:  # default: deferred (RTF first, frames one render late)
    args.render = "deferred"
if args.seconds is None:
    args.seconds = 30.0 if args.policy == "idle" else 150.0

cams = tuple(c for c in args.cameras.split(",") if c)
w, h = camera_resolution(ap, args.res)
out = Path(args.out) / args.tag if args.tag else Path(args.out)
out.mkdir(parents=True, exist_ok=True)
# of the file by machine name, or one typed value for every machine
actuators = (args.actuators if isinstance(args.actuators, dict)
             else dict.fromkeys(FLEET_MACHINES, args.actuators) if args.actuators else {})
cfg = FleetConfig(cameras=cams, camera_res=(w, h), excavator_cycles=args.cycles,
                  loader_passes=args.passes, scenery=not args.no_scenery, scenery_field=args.field,
                  shadow=not args.no_shadow, out_dir=str(out), render_quality=args.quality,
                  renderer=args.renderer,
                  render_randomize=args.randomize_camera,
                  render_overrides=args.quality_set,
                  render_mode=args.render,
                  device=args.device, granular_substeps=args.granular_substeps,
                  grain_pool=args.grains, grain_cohesion=args.grain_cohesion,
                  material=args.material, motion=args.motion, policy=args.policy,
                  resistance=args.resistance, relaxation=args.relaxation, pile_soil=args.pile_soil,
    firm_soil=firm_soil_values(args), ground_grip=args.ground_grip,
                  actuators=actuators,
                  **({"cell": args.cell} if args.cell else {}),
                  excavator="cad_backhoe", loader="cad_wl", truck="cad_truck", plant="cad")
if args.granular_config:
    from dataclasses import replace as _replace

    from coaria.terrain.granular_profile import load_profile
    try:
        with file_errors(args):
            cfg = _replace(cfg, granular=load_profile(args.granular_config))
    except (ValueError, TypeError, ImportError) as e:
        ap.error(f"--granular-config: {e}")
run_config = save_config(ap, args, out)
t_build = time.perf_counter()
try:
    with file_errors(args):
        sim = FleetSimulator(cfg)
except ValueError as e:  # invalid particle / pool options: a CLI error, not a traceback
    if not args.granular_config and args.grains is None and args.actuators is None:
        raise
    ap.error(str(e))
device = cfg.device if sim.particles else "cpu"  # the GPU is for particles only
if device != cfg.device:
    print(f"--device {cfg.device}: not used, a fleet without particles is calculated on the CPU")
if cams:
    with file_errors(args):
        sim._render()  # build the scene and warm up (not timed)
t_build = time.perf_counter() - t_build
rho = sim.material.density
np.save(out / "height_initial.npy", sim.terrain.height.copy())
frames = {c: [] for c in cams}
tel = None
if args.telemetry:
    from coaria.backends.fleet_telemetry import FleetTelemetry
    tel = FleetTelemetry(sim, truck_genesis=not args.no_truck_genesis)
    sim.on_tick = tel.on_tick
fps = cfg.control_hz
stills = {int(ts * fps): ts for ts in (5, 15, 30, 45, 60, 75, 90)}
writers = {}
if cams and args.stream_video:
    import imageio
    # quality 8 (imageio scale 0..10, default 5): these files are re-encoded by the composer
    writers = {c: imageio.get_writer(out / f"fleet_{c}.mp4", fps=fps, macro_block_size=8,
                                     quality=8) for c in cams}


def _grid(tiles):
    tiles = list(tiles) + [np.zeros_like(tiles[0])] * (-len(tiles) % 2)
    return np.concatenate([np.concatenate(tiles[j:j + 2], 1) for j in range(0, len(tiles), 2)], 0)


cols = ["t", "exc_phase", "exc_cycle", "wl_phase", "wl_pass", "truck_a", "truck_b",
        "exc_payload_m3", "wl_payload_m3", "truck_a_m3", "truck_b_m3", "total_m3", "active_grains",
        "wall_step_s"]
rows = []

v0 = sim.total_volume()
ledger = {"checks": 0, "rel_err_max": 0.0, "errors": 0, "first_errors": []}
start = time.perf_counter()
t_done = None
while sim.t < args.seconds and (t_done is None or sim.t < t_done + 3.0):  # 3 s after the end
    if t_done is None and sim.finished():
        t_done = sim.t
    t0 = time.perf_counter()
    sim.step()
    wall_step = time.perf_counter() - t0
    ta, tb = sim.trucks
    rows.append([round(sim.t, 3), sim.exc_policy.phase, sim.exc_policy.cycle,
                 sim.loader_policy.phase, sim.loader_policy.pass_k, ta.phase, tb.phase,
                 sim.exc_slot.payload_volume, sim.loader.slot.payload_volume, ta.load.volume,
                 tb.load.volume, sim.total_volume(),
                 int(sim.pool.active.sum()) if sim.pool is not None else 0, wall_step])
    # ledger every control step (privileged measurement, outside wall_step): terrain (incl. the
    # grains in flight, dynamic_volume) + tool payloads + truck beds vs the initial volume
    tot = sim.total_volume()
    errs = ledger_errors(sim.terrain, v0, extra_volume=tot - sim.terrain.total_volume())
    ledger["checks"] += 1
    ledger["rel_err_max"] = max(ledger["rel_err_max"], abs(tot - v0) / v0)
    if errs:
        ledger["errors"] += 1
        if len(ledger["first_errors"]) < 5:
            ledger["first_errors"].append((round(sim.t, 2), errs))
    row = tel.sample(sim, wall_step) if tel is not None else None
    if writers:
        t_enc = time.perf_counter()
        for c, wr in writers.items():
            wr.append_data(sim.frames[c])
        i = len(rows) - 1
        if i in stills:
            fr = [sim.frames[c] for c in cams]
            imageio.imwrite(out / f"frame_{stills[i]:03d}s.png", _grid(fr) if len(fr) >= 2 else fr[0])
        if row is not None:
            row["encode_s"] = time.perf_counter() - t_enc
    else:
        for c in cams:
            frames[c].append(sim.frames[c])
wall = time.perf_counter() - start
for wr in writers.values():
    wr.close()
wall_steps = float(sum(r[-1] for r in rows))
ta, tb = sim.trucks
v1 = sim.total_volume()
report = {
    "scene": "fleet",  # demo scene (scripts/demo_manifest.py scene_of_report)
    "policy": args.policy,
    "renderer": args.renderer, "quality": args.quality, "quality_set": args.quality_set,
    "field": args.field,
    "models": {"excavator": cfg.excavator, "loader": cfg.loader, "truck": cfg.truck,
               "plant": cfg.plant},
    "randomize_camera": args.randomize_camera,
    "cameras": list(cams), "camera_res": [w, h], "sim_s": sim.t, "wall_s": wall,
    "camera_post_s": sim.pipe.post_ms / 1e3 if getattr(sim, "pipe", None) else None,
    "rtf": sim.t / wall, "build_s": t_build,
    # rtf: whole loop (incl. in-loop video writing with --stream-video and telemetry);
    # rtf_steps: sim time / sum of wall_step_s (sim.step incl. rendering only)
    "rtf_steps": sim.t / wall_steps if wall_steps > 0 else None,
    "stream_video": args.stream_video, "telemetry": args.telemetry,
    "excavator_cycles": cfg.excavator_cycles, "loader_passes": cfg.loader_passes,
    "truck_a": {"log": ta.log, "load_m3": ta.load.volume, "load_kg": ta.load.volume * rho,
                "rim_overflow_m3": float(sim.stats.get("rim_overflow_truck_a", 0.0))},
    "truck_b": {"log": tb.log, "load_m3": tb.load.volume, "load_kg": tb.load.volume * rho,
                "rim_overflow_m3": float(sim.stats.get("rim_overflow_truck_b", 0.0))},
    "truck_side_spill_m3": float(sim.stats.get("side_spill", 0.0)),
    # fell over the bed walls (VesselLoad.spill_over_rim), both trucks
    "truck_rim_overflow_m3": float(sim.stats.get("rim_overflow", 0.0)),
    "events": sim.events, "excavator_phases": sim.exc_policy.log,
    "loader_phases": sim.loader_policy.log,
    "device": device, "material": cfg.material,
    # rigid grain pool: resolved size, layer, statistics (None without a pool)
    "grain_pool_size": sim.n_grains, "dynamic_layer": sim.dynamic_layer,
    "grain_cohesion": cfg.grain_cohesion, "grain_pool": sim.pool_summary(),
    "ledger": ledger,
    # EXPERIMENTAL particles: None without --granular-config
    "particle_mode": sim.granular_summary(),
    "volume_initial_m3": sim.v0, "volume_final_m3": v1,
    "volume_rel_error": abs(v1 - sim.v0) / sim.v0,
    "timing_s": {k: round(v, 2) for k, v in sim.timing.items()},
    # motion model of excavator and loader (key `motion`; the trucks are
    # rigid bodies), timeouts of the demo policies that fired
    "motion": cfg.motion, "terrain_reaction_fed_back": cfg.motion == "dynamic",
    "cell": cfg.cell,  # T0 heightfield cell (m)
    "resistance": sim.cfg.resistance,  # digging resistance model
    "relaxation": cfg.relaxation, "firm_soil": sim.firm_soil_report(),
    "ground_grip": sim.grip_report(),
    # response of the machines to their commands
    "actuators": {n: actuators_table(machine_actuators(cfg.actuators.get(n), m))
                  for n, m in FLEET_MACHINES.items()},
    # dynamic: actuator limits / peaks / time at the limits, reactions (None when kinematic;
    # key `physical` before contract 0.4.0)
    "dynamic_summary": sim.dynamic_summary(),
    # clash monitor (report only, both motion models; docs/contacts.md)
    "machine_contacts": sim.machine_contacts(),
    "phase_timeouts": {"excavator": sim.exc_policy.timeouts,
                       "loader": sim.loader_policy.timeouts},
    "note": ("excavator and loader " + ("Genesis rigid bodies (roller crawler; "
                                        "genesis_wl dynamic wheel loader)"
                                        if cfg.motion == "dynamic" else "kinematic")
             + "; dump trucks Genesis rigid bodies (wheel speed control, suspension); demo "
               "layout, not site data"),
}
report["provenance"] = run_provenance()  # commit and time, for GALLERY.md
report["config"] = run_config  # input file and settings (coaria.sim_config.save_config)
(out / "report.json").write_text(json.dumps(report, indent=1, default=float))
with open(out / "log.csv", "w") as f:
    f.write(",".join(cols) + "\n")
    f.writelines(",".join(str(x) for x in r) + "\n" for r in rows)
np.save(out / "height_final.npy", sim.terrain.height)


def _genesis_info() -> dict:
    """Genesis version and backend read at runtime (after FleetSimulator._build's gs.init)."""
    try:
        import genesis as gs
        return {"version": getattr(gs, "__version__", "?"),
                "backend": getattr(getattr(gs, "backend", None), "name", "?")}  # IntEnum
    except Exception as e:  # noqa: BLE001 - metadata only
        return {"error": repr(e)}


if tel is not None:
    import datetime
    import platform

    from coaria.backends.fleet_telemetry import truck_struck_m3
    tel.save(out, meta={
        "date": datetime.datetime.now().isoformat(timespec="seconds"),
        "host": platform.platform(), "python": platform.python_version(),
        "genesis": _genesis_info(),
        "cameras": list(cams), "camera_res": [w, h], "renderer": args.renderer, "quality": args.quality,
        "models": report["models"], "stream_video": args.stream_video,
        "truck_struck_m3": truck_struck_m3(ta.spec), "material": cfg.material,
        "density_kg_m3": rho, "single_run": True, "sim_s": sim.t, "rtf_steps": report["rtf_steps"],
    })
print(json.dumps({k: report[k] for k in ("policy", "motion", "dynamic_summary", "phase_timeouts", "sim_s", "wall_s", "rtf", "truck_a", "truck_b",
                                         "truck_side_spill_m3", "truck_rim_overflow_m3",
                                         "volume_rel_error", "grain_pool_size", "ledger",
                                         "machine_contacts")},
                 indent=1, default=float))
if cams and not writers:
    import imageio
    for c, fr in frames.items():
        imageio.mimsave(out / f"fleet_{c}.mp4", fr, fps=fps, macro_block_size=8)
    if len(cams) >= 2:
        # the grid is composed and written frame by frame: building it in memory doubled the
        # frame store (2026-12-06: OOM with 4 cameras over ~1900 frames)
        with imageio.get_writer(out / "fleet_grid.mp4", fps=fps, macro_block_size=8) as gw:
            for i in range(len(frames[cams[0]])):
                g = _grid([frames[c][i] for c in cams])
                gw.append_data(g)
                if i in stills:
                    imageio.imwrite(out / f"frame_{stills[i]:03d}s.png", g)
    else:
        for i, ts in stills.items():
            if i < len(frames[cams[0]]):
                imageio.imwrite(out / f"frame_{ts:03d}s.png", frames[cams[0]][i])
