"""Any number of machines at free places on one terrain (layout `free` of a configuration file).

  PYTHONPATH=src .venv/bin/python scripts/simulate.py configs/sim/free_scene.toml
  PYTHONPATH=src .venv/bin/python scripts/simulate.py configs/sim/free_scene.toml --policy idle
  PYTHONPATH=src .venv/bin/python scripts/simulate.py configs/sim/trench_loading.toml

The machines, their poses and the piles come from the file; scripts/simulate.py starts this script.
Every machine takes joint-level commands under its name (`coaria.backends.machine_scene`); your own
program can send them the same way as the loop below. In the dynamic motion model the machines are
simulated bodies that collide with each other; a kinematic machine has no collision body and passes
through the others. The report lists the pairs that came close (`machine_contacts`).

Outputs in outputs/scene[/<tag>]: config.toml (settings of the run, for scripts/simulate.py),
report.json (results by machine name; `sensors`: how many frames each LiDAR and each sensor of a
suite gave), log.csv (one row per control step), scene_<camera>.mp4 and
frame_last_<camera>.png.
"""
import argparse
import csv
import json
import math
import time
from collections import Counter
from pathlib import Path

import numpy as np

from coaria.backends.machine_scene import (
    MachineScene,
    MachineSceneConfig,
    machine_entries,
    pile_entries,
)
from coaria.backends.site_scenarios import pit_routes, strip_cuts, trench_loading
from coaria.cli_compat import (
    add_actuators_option,
    add_dig_area_options,
    add_firm_soil_options,
    add_ground_grip_option,
    add_lidar_options,
    add_pit_entry_options,
    add_relaxation_option,
    add_render_options,
    add_resistance_option,
    camera_resolution,
    check_renamed,
    firm_soil_values,
)
from coaria.core.actuator_table import actuators_table
from coaria.machines.package import add_machine_file_option, machine_actuators
from coaria.policies.loader_cut import StripCut
from coaria.policies.pit_drive import PitDrive
from coaria.policies.scene_sample import SceneSample
from coaria.policies.trench_loading import TrenchLoading
from coaria.provenance import run_provenance
from coaria.robots.registry import default_motion
from coaria.sim_config import (
    add_config_options,
    check_dig_area_options,
    file_errors,
    parse_with_config,
    save_config,
)

CONTROL_HZ = 20

ap = argparse.ArgumentParser()
add_machine_file_option(ap)
ap.add_argument("--policy", default="sample", choices=["sample", "idle", "trench", "pit", "strip"],
                help="sample: every joint and drive moves slowly to and fro (default); idle: every "
                     "machine stands still; trench: a cad_backhoe20 digs a trench into the "
                     "--dig-area and fills the cad_truck beside it, then the run ends; pit: every "
                     "machine that faces the --dig-area along x drives through it (--pit-entry), then "
                     "the run ends; strip: every wheel loader that faces the --dig-area along x cuts "
                     "its ground in thin layers and tips the soil behind it (--pit-entry), then the "
                     "run ends")
ap.add_argument("--seconds", type=float, default=None,
                help="length of the run (default 20 s; 30 s with --policy idle; with --policy trench, "
                     "pit or strip at most 200 s)")
ap.add_argument("--cameras", default="", help="comma list: overview,top (they stand still), "
                "follow_<machine>, ego_<machine> (fixed to its body)")
ap.add_argument("--res", default="640x360")
ap.add_argument("--camera-hz", type=int, default=20)
add_render_options(ap)  # --renderer, --quality (resolved by check_renamed)
ap.add_argument("--quality-set", default="",
                help="override preset fields, e.g. supersample=1,sky_haze=0,camera_model=none")
ap.add_argument("--randomize-camera", action="store_true",
                help="sample the camera image post-processing per camera (seeded)")
ap.add_argument("--render", default=None, choices=["sync", "deferred"],
                help="default deferred (sync with --viewer). sync: read each camera image in the "
                     "step; deferred: read it back at the next camera tick (frames one render late "
                     "with their acquisition stamp)")
ap.add_argument("--no-scenery", action="store_true")
ap.add_argument("--field", default="pit", choices=["pit", "river"],
                help="background field: open-pit mine type or former-river gravel pit")
ap.add_argument("--viewer", action="store_true", help="interactive Genesis viewer")
ap.add_argument("--realtime", action="store_true", help="not faster than the wall clock")
ap.add_argument("--motion", default=None, choices=["dynamic", "kinematic"],
                help="motion model of the machines that set none in the file. dynamic (default): "
                     "simulated bodies with limited drive forces, the reaction of the soil acts on "
                     "them; kinematic: they follow the commands exactly (default of a machine "
                     "package without a dynamic model)")
ap.add_argument("--material", default="crushed_stone",
                help="terrain material (coaria.terrain.heightfield.MATERIALS)")
ap.add_argument("--grains", type=int, default=0,
                help="number of rigid grains that all machines share (0, default: height field "
                     "only)")
ap.add_argument("--cell", type=float, default=0.2, help="T0 heightfield cell (m)")
add_resistance_option(ap)
add_relaxation_option(ap)
add_firm_soil_options(ap)
add_ground_grip_option(ap)
add_dig_area_options(ap)
add_pit_entry_options(ap)
add_actuators_option(ap)
add_lidar_options(ap)
ap.add_argument("--out", default="outputs/scene")
ap.add_argument("--tag", default="")
add_config_options(ap)
ap.set_defaults(machines=(), piles=(), terrain_origin=None, terrain_size=None)  # from the file
args = parse_with_config(ap, "run_scene.py")
check_renamed(ap, args)
res = camera_resolution(ap, args.res)
if not args.machines:
    ap.error("the machines come from a configuration file: scripts/simulate.py FILE")
if any("joint_converter" in m for m in args.machines):
    print("not used by run_scene.py: machines[].joint_converter (for the ROS bridge)")
if args.motion is None:
    args.machines = tuple({"motion": default_motion(m["model"]), **m} for m in args.machines)
motions = sorted({m.get("motion", args.motion) for m in args.machines})
if args.render is None:
    args.render = "sync" if args.viewer else "deferred"
if args.seconds is None:
    args.seconds = {"idle": 30.0, "trench": 200.0, "pit": 200.0,
                    "strip": 200.0}.get(args.policy, 20.0)

cams = tuple(c for c in args.cameras.split(",") if c)
out = Path(args.out) / args.tag if args.tag else Path(args.out)
area = {k: tuple(v) for k in ("terrain_origin", "terrain_size") if (v := getattr(args, k))}
with file_errors(args):
    check_dig_area_options(args)
cfg = MachineSceneConfig(
    machines=machine_entries(args.machines, args.motion, args.actuators), piles=pile_entries(args.piles),
    material=args.material, cell=args.cell, resistance=args.resistance,
    relaxation=args.relaxation, pile_soil=args.pile_soil,
    firm_soil=firm_soil_values(args), ground_grip=args.ground_grip, dig_area=args.dig_area,
    ground_soil=args.ground_soil or "firm", pit_entry=args.pit_entry, dig_ramp=args.dig_ramp,
    track_support=args.track_support,
    grain_pool=args.grains, **area, out_dir=str(out),
    cameras=cams, camera_res=res, camera_hz=args.camera_hz,
    render_mode=args.render, renderer=args.renderer, render_quality=args.quality,
    render_overrides=args.quality_set, render_randomize=args.randomize_camera,
    scenery=not args.no_scenery, scenery_field=args.field, show_viewer=args.viewer,
    lidar_hz=args.lidar_hz, lidar_pattern=args.lidar_pattern, lidar_fields=args.lidar_fields,
    lidar_objects=args.lidar_objects)
t_build = time.perf_counter()
with file_errors(args):
    if cams and CONTROL_HZ % args.camera_hz:  # one image per control step at most is recorded
        raise ValueError(f"camera_hz must divide {CONTROL_HZ} (the control rate)")
    trench = trench_loading(cfg) if args.policy == "trench" else None
    routes = pit_routes(cfg) if args.policy == "pit" else None
    cuts = strip_cuts(cfg) if args.policy == "strip" else None
    scene = MachineScene(cfg)
out.mkdir(parents=True, exist_ok=True)
run_config = save_config(ap, args, out)  # after the checks of the settings
with file_errors(args):
    scene.connect()
t_build = time.perf_counter() - t_build

names = list(scene.machines)
schemas = {n: m.schema for n, m in scene.machines.items()}
policy = (TrenchLoading(schemas, *trench) if trench else PitDrive(schemas, routes) if routes else
          StripCut(schemas, cuts) if cuts else
          SceneSample(schemas, **({"fraction": 0.0} if args.policy == "idle" else {})))
writers = {}
if cams:
    import imageio
    writers = {c: imageio.get_writer(out / f"scene_{c}.mp4", fps=args.camera_hz,
                                     macro_block_size=8) for c in cams}
v0 = scene.total_volume()
start_pose = {n: g["pose"] for n, g in scene.ground_truth().items()}
timing0 = dict(scene.timing)
travel, load_max = dict.fromkeys(names, 0.0), dict.fromkeys(names, 0.0)
last = start_pose
rows, wall_steps, ledger_err, written = [], [], 0.0, {}
frames = {n: Counter() for n in names}  # of the LiDARs and suites
obs = scene.observe()
start = time.perf_counter()
for k in range(max(1, round(args.seconds * CONTROL_HZ))):
    t0 = time.perf_counter()
    states = ({n: scene.machines[n].state() for n in cuts},) if cuts else ()  # ideal poses
    for name, cmd in policy.act(obs, *states).items():
        scene.machines[name].send_command(cmd)
    obs = scene.step(cfg.physics_hz // CONTROL_HZ)
    wall_steps.append(time.perf_counter() - t0)
    for n in names:
        frames[n].update(f.name for f in obs[n].sensors if f.name != "camera_ego")
    # for the report only, never an input of the policy
    gt = scene.ground_truth()
    ledger_err = max(ledger_err, abs(scene.total_volume() - v0))
    for n in names:
        travel[n] += math.dist(gt[n]["pose"][:2], last[n][:2])
        load_max[n] = max(load_max[n], gt[n]["payload_volume"])
    last = {n: gt[n]["pose"] for n in names}
    t = scene.stamp().ns / 1e9
    rows.append([round(t, 3), wall_steps[-1]]
                + [v for n in names for v in (*gt[n]["pose"], gt[n]["payload_volume"])])
    for c, w in writers.items():
        if written.get(c) != scene.frame_stamps[c]:  # a new image
            w.append_data(scene.frames[c])
            written[c] = scene.frame_stamps[c]
    if args.realtime:
        time.sleep(max(0.0, t - (time.perf_counter() - start)))
    if (trench or routes or cuts) and policy.done:
        break
wall = time.perf_counter() - start
scene.flush_render()
for c, w in writers.items():
    if written.get(c) != scene.frame_stamps[c]:
        w.append_data(scene.frames[c])
    w.close()
    imageio.imwrite(out / f"frame_last_{c}.png", scene.frames[c])

entries = {e.name: e for e in cfg.machines}
sim_s, steps = scene.stamp().ns / 1e9, np.array(wall_steps)
report = {
    "scene": "free", "policy": args.policy, "motion": motions[0] if len(motions) == 1 else "mixed",
    "material": cfg.material,
    "cell": cfg.cell, "resistance": scene.cfg.resistance,
    "relaxation": cfg.relaxation, "firm_soil": scene.firm_soil_report(),
    "ground_grip": scene.grip_report(),
    "dig_area": scene.dig_area_report(), "terrain_origin": cfg.terrain_origin, "terrain_size": cfg.terrain_size,
    "machines": {n: {"model": m.model, "motion": m.motion,
                     "actuators": actuators_table(machine_actuators(entries[n].actuators,
                                                                    m.model)),
                     "pose_start": start_pose[n],
                     "pose_end": last[n], "travel_m": travel[n], "payload_max_m3": load_max[n],
                     "payload_end_m3": m.payload_volume,
                     "command_state": obs[n].machine.command_state.value,
                     "feedback": m.schema.named(obs[n].machine.values, outputs=True)}
                 for n, m in scene.machines.items()},
    "machine_contacts": scene.machine_contacts(), "grains": scene.grain_summary(),
    "sensors": {n: dict(c) for n, c in frames.items() if c},
    "cameras": list(cams), "camera_res": cfg.camera_res, "camera_hz": cfg.camera_hz,
    "render": args.render, "renderer": args.renderer, "quality": args.quality,
    "field": args.field, "scenery": cfg.scenery,
    "sim_s": sim_s, "wall_s": wall, "build_s": t_build,
    # simulated time / time of the control steps (commands, step, pictures; no video writing)
    "rtf_steps": sim_s / float(steps.sum()),
    "step_ms": {"p50": 1e3 * float(np.median(steps)), "p95": 1e3 * float(np.quantile(steps, 0.95)),
                "max": 1e3 * float(steps.max())},
    "timing_s": {k: round(v - timing0[k], 3) for k, v in scene.timing.items()},
    "volume_initial_m3": v0, "volume_error_max_m3": ledger_err,
}
if trench:
    report["trench"] = {"excavator": policy.excavator, "phase": policy.trench.phase,
                        "cycles": policy.trench.cycle, "phases": policy.trench.log,
                        "phase_timeouts": policy.trench.timeouts,
                        "clearance": policy.trench.clear_stats}
if cuts:
    report["strip"] = {n: {"phase": p.phase, "passes": p.k, "phases": p.log,
                           "phase_timeouts": p.timeouts, "stall_retries": p.stall_retries}
                       for n, (p, _) in cuts.items()}
report["provenance"] = run_provenance()  # commit and time
report["config"] = run_config  # input file and settings (coaria.sim_config.save_config)
(out / "report.json").write_text(json.dumps(report, indent=1, default=float))
with open(out / "log.csv", "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["t", "wall_step_s"] + [f"{n}_{c}" for n in names
                                       for c in ("x", "y", "yaw", "payload_m3")])
    w.writerows(rows)
print(json.dumps({k: report[k] for k in ("policy", "machines", "machine_contacts", "sim_s",
                                         "rtf_steps", "step_ms", "volume_error_max_m3")},
                 indent=1, default=float))
