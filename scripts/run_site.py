"""Site-machine demos on crushed stone: excavator dig, dozer push, dump-truck conveyor loading.

  PYTHONPATH=src .venv/bin/python scripts/run_site.py --machine cad_backhoe
  PYTHONPATH=src .venv/bin/python scripts/run_site.py --machine cad_dozer --cameras side,chase,closeup,overview
  PYTHONPATH=src .venv/bin/python scripts/run_site.py --machine cad_truck --cameras side,front,chase,overview --realtime
  PYTHONPATH=src .venv/bin/python scripts/run_site.py --machine cad_backhoe --cameras ego,chase  # forward-facing ego camera
  PYTHONPATH=src .venv/bin/python scripts/run_site.py --machine cad_backhoe --policy idle --viewer --realtime

`--policy idle`: the machine stands in the field and does nothing (travel 0, joints held,
coaria.policies.idle; default 30 s); `--policy demo` (default) runs the built-in demo motion.
`--dig-area X Y LENGTH WIDTH DEPTH --material soil`: an excavator digs a trench into the flat
ground instead of a pile (coaria.terrain.dig_area). With `--pit-entry` a bulldozer cuts it in thin
layers.

Kinematic machines by default (no dynamics, docs/dynamics_scope.md);
`--motion dynamic` makes cad_truck a Genesis rigid body (wheels, suspension, bed on a hinge
with a torque limit) and cad_backhoe / cad_dozer roller crawlers with
torque-limited work joints and the tool reaction fed back as a resisting force
(coaria.backends.site_physical; the 20 t cad_backhoe20 likewise). cad_backhoe,
cad_backhoe20, cad_dozer and cad_truck run with the rigid grain pool by default
(`--grains 0` = T0 heightfield only; `--material soil|crushed_stone|coarse_rock`).
Outputs in outputs/site/<machine>[_tag]/: config.toml (settings of the run, for
scripts/simulate.py), report.json, log.csv, site_<view>.mp4, site_grid.mp4, frame_<phase>.png,
plot_site.png.

EXPERIMENTAL particle mode (MPM on the GPU,
cad_backhoe / cad_dozer / cad_truck only; docs/granular_entities.md):
  PYTHONPATH=src .venv/bin/python scripts/run_site.py --machine cad_dozer --granular mpm \
      --device gpu --cameras side,closeup
"""
import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

from coaria.backends.genesis_site import SiteSimulator
from coaria.backends.site_scenarios import build_scenario
from coaria.cli_compat import (
    add_actuators_option,
    add_dig_area_options,
    add_firm_soil_options,
    add_ground_grip_option,
    add_pit_entry_options,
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
from coaria.rendering.video import write_videos
from coaria.robots.registry import SITE_KINDS, builtin_kind, default_motion, list_machines
from coaria.robots.site_machines import is_site_machine, site_machine
from coaria.sim_config import (
    add_config_options,
    check_method,
    file_errors,
    parse_with_config,
    save_config,
)
from coaria.terrain.heightfield import MATERIALS
from coaria.terrain.resistance import PART_COLUMNS, part_values

ap = argparse.ArgumentParser()
ap.add_argument("--machine", default="cad_backhoe",
                help="cad_backhoe | cad_backhoe20 | cad_dozer | cad_truck (assets/models), or the "
                     "name of a machine package on COARIA_MACHINE_PATH / --machine-file "
                     "(docs/extending/tutorial_own_machine.md)")
add_machine_file_option(ap)
ap.add_argument("--material", default="crushed_stone", choices=sorted(MATERIALS),
                help="bulk material (default crushed_stone, the scenarios' material); "
                     "coarse_rock cannot be combined with --granular mpm")
ap.add_argument("--policy", default="demo", choices=["demo", "idle"],
                help="demo: the built-in demo motion (default); idle: the machine stands still "
                     "(travel 0, work joints held at the start pose; coaria.policies.idle)")
ap.add_argument("--seconds", type=float, default=None,
                help="episode length (default 90 s; 180 s with --motion dynamic: the dynamic "
                     "dozer pushes slower than the kinematic one; 30 s with "
                     "--policy idle). The run ends 1.5 s after the demo policy is done")
ap.add_argument("--cameras", default="", help="comma list: side,front,chase,closeup,overview,"
                                               "cab,orbit,ego (body-fixed forward-facing camera)")
ap.add_argument("--res", default="640x360")
ap.add_argument("--realtime", action="store_true", help="throttle to wall clock")
ap.add_argument("--viewer", action="store_true")
ap.add_argument("--no-scenery", action="store_true")
ap.add_argument("--field", default="pit", choices=["pit", "river"],
                help="background field: open-pit mine type or former-river gravel pit")
ap.add_argument("--no-shadow", action="store_true", help="disable the shadow pass")
add_render_options(ap)  # --renderer, --quality (resolved by check_renamed)
ap.add_argument("--render", default=None, choices=["sync", "deferred"],
                help="default deferred (sync with --viewer). sync: read each camera image in the step; deferred: read it back at the "
                     "next camera tick (frames one render late with their acquisition stamp)")
ap.add_argument("--randomize-camera", action="store_true",
                help="sample the camera image post-processing per camera (seeded; appearance "
                     "only, not the camera pose or field of view)")
ap.add_argument("--quality-set", default="",
                help="override preset fields, e.g. supersample=1,sky_haze=0,camera_model=none")
ap.add_argument("--cycles", type=int, default=3, help="excavator dig cycles; layers of a bulldozer that cuts the --dig-area")
ap.add_argument("--out", default="outputs/site")
ap.add_argument("--camera-hz", type=int, default=20, help="rendering rate (frames held between)")
ap.add_argument("--tag", default="")
# EXPERIMENTAL particle mode; T0 stays the default
ap.add_argument("--granular", default="t0", choices=["t0", "mpm", "pbd"],
                help="EXPERIMENTAL: a local patch of the material as Genesis MPM particles "
                     "(cad_backhoe / cad_dozer / cad_truck, needs --device gpu). pbd is not "
                     "offered for the site machines (error)")
ap.add_argument("--granular-scene", default="", choices=["", "small_pile", "small_windrow", "dump"],
                help="particle scene (default per machine: cad_backhoe small_pile, cad_dozer "
                     "small_windrow, cad_truck dump); also usable with --granular t0 as baseline")
ap.add_argument("--particle-budget", type=int, default=0,
                help="0: machine default, scaled to the same volume at the psize")
ap.add_argument("--granular-psize", type=float, default=0.05,
                help="m; 0.1 / m or a multiple of the 0.1 m cell (0.2, 0.3: coarse; not "
                     "cad_backhoe, its bucket is 0.36 m wide)")
ap.add_argument("--granular-grid-density", type=float, default=0.0,
                help="MPM cells per m; 0: auto, 0.5 / psize (10 at 0.05)")
ap.add_argument("--cell", type=float, default=None,
                help="T0 heightfield cell (m); default: the scene's (0.1, fleet 0.2). Coarser: fewer cells to dig / relax / draw, the terrain is drawn coarser")
ap.add_argument("--granular-substeps", type=int, default=5)
ap.add_argument("--granular-vis", default="particle", choices=["particle", "levelset"])
ap.add_argument("--granular-config", default="",
                help="per-machine particle profile (JSON / YAML, coaria.terrain.granular_profile); "
                     "overrides --granular / --granular-psize / --granular-grid-density / "
                     "--particle-budget")
ap.add_argument("--granular-scheme", default="region", choices=["region", "cut"],
                help="cad_backhoe: region = the small pile becomes particles at reset; cut = only "
                     "what the bucket cuts becomes particles (hybrid). cad_dozer: region = the "
                     "windrow at reset; cut = the band in front of the blade becomes particles, "
                     "what it leaves behind goes back to T0 (hybrid)")
ap.add_argument("--granular-spawn", default="bucket", choices=["bucket", "cut"])
ap.add_argument("--granular-show-proxy", action="store_true",
                help="draw the tool proxy plates (debug)")
ap.add_argument("--device", default="cpu", choices=["cpu", "gpu"],
                help="Genesis backend (the particle mode needs gpu)")
# rigid grain pool
add_renamed_option(ap, "--grains", "--rocks", type=int, default=None,
                help="rigid grain pool size (cad_backhoe / cad_backhoe20 / cad_dozer / cad_truck); "
                     "default: 60 when the material has a GrainSpec and --granular is t0, "
                     "else 0; "
                     "0 = T0 heightfield only")
ap.add_argument("--grain-cohesion", type=float, default=1.0,
                help="scale of the grain cohesion / viscous damping of the material (GrainSpec); "
                     "0 = dry grains")
add_renamed_option(ap, "--motion", "--dynamics", LEGACY_MOTION, default=None,
                   choices=["dynamic", "kinematic"],
                   help="motion model: dynamic (default) = Genesis "
                        "rigid body (cad_truck: wheels, suspension, bed on a hinge with a torque "
                        "limit; cad_backhoe / cad_backhoe20 / cad_dozer: roller crawler, "
                        "torque-limited joints, tool reaction fed back); kinematic = the pose "
                        "follows the commands exactly, the reaction is only logged (default of a "
                        "machine package without a dynamic model). Combines with --granular mpm (cad_backhoe / "
                        "cad_dozer / cad_truck). Formerly --dynamics physical|kinematic")
add_resistance_option(ap)
add_relaxation_option(ap)
add_firm_soil_options(ap)
add_ground_grip_option(ap)
add_dig_area_options(ap)
add_pit_entry_options(ap)
add_actuators_option(ap)
add_config_options(ap)
args = parse_with_config(ap, "run_site.py")
check_renamed(ap, args)
apply_machine_files(ap, args)
if args.motion is None:
    args.motion = default_motion(args.machine)
check_method(ap, args)
if not is_site_machine(args.machine):
    ap.error(f"--machine {args.machine!r}: not a site machine "
             f"({', '.join(list_machines(SITE_KINDS))}) nor a machine package on "
             "COARIA_MACHINE_PATH / --machine-file")
# default: deferred (RTF first, frames one render late with their acquisition stamp);
# the interactive viewer needs sync
if args.render is None:
    args.render = "sync" if args.viewer else "deferred"
if args.seconds is None:
    args.seconds = (30.0 if args.policy == "idle"
                    else 180.0 if args.motion == "dynamic" else 90.0)

cams = tuple(c for c in args.cameras.split(",") if c)
w, h = camera_resolution(ap, args.res)
spec = site_machine(args.machine)
gkw = {"material": args.material, "grain_pool": args.grains,
       "grain_cohesion": args.grain_cohesion, "granular": args.granular, "particle_budget": args.particle_budget,
       "granular_psize": args.granular_psize, "granular_grid_density": args.granular_grid_density,
       "motion": args.motion, "resistance": args.resistance, "relaxation": args.relaxation,
       "pile_soil": args.pile_soil, "firm_soil": firm_soil_values(args),
       "ground_grip": args.ground_grip,
       "dig_area": args.dig_area, "ground_soil": args.ground_soil or "firm",
       "pit_entry": args.pit_entry, "dig_ramp": args.dig_ramp,
       "track_support": args.track_support,
       "actuators": args.actuators,
       **({"cell": args.cell} if args.cell else {})}
_pkg_kind = None if builtin_kind(args.machine) else spec.kind  # machine package
if args.machine == "cad_backhoe" or _pkg_kind == "excavator":
    gkw.update(granular_scheme=args.granular_scheme, granular_spawn=args.granular_spawn)
elif args.machine == "cad_dozer" or _pkg_kind == "dozer":
    gkw.update(granular_scheme=args.granular_scheme)
if args.granular_config:
    from coaria.backends.genesis_site import granular_profile_kwargs
    from coaria.terrain.granular_profile import load_profile
    try:
        with file_errors(args):
            gkw.update(granular_profile_kwargs(args.machine, load_profile(args.granular_config)))
    except (ValueError, TypeError, ImportError) as e:
        ap.error(f"--granular-config: {e}")
try:
    with file_errors(args):
        cfg, policy = build_scenario(args.machine, cycles=args.cycles,
                                     cameras=cams, camera_res=(w, h),
                                     scenery=not args.no_scenery, scenery_field=args.field,
                                     show_viewer=args.viewer,
                                     shadow=not args.no_shadow, camera_hz=args.camera_hz,
                                     render_quality=args.quality, renderer=args.renderer,
                                     render_randomize=args.randomize_camera,
                                     render_overrides=args.quality_set,
                                     render_mode=args.render,
                                     granular_scene=args.granular_scene,
                                     granular_substeps=args.granular_substeps,
                                     granular_vis=args.granular_vis,
                                     granular_show_proxy=args.granular_show_proxy,
                                     device=args.device,
                                     **gkw)
        if args.dig_ramp is not None and args.policy == "demo":
            raise ValueError("--dig-ramp: the pit is dug already, the built-in motion has no trench "
                             "to dig there (use --policy idle, or run_scene.py --policy pit)")
        if args.dig_area is not None and args.policy == "demo":
            policy.check()  # the area holds the trench
        sim = SiteSimulator(cfg)
        if args.config:  # without a file the names are checked when the scene is built
            names = [*cfg.camera_fixed, "chase", "closeup", "cab", "orbit", "ego"]
            for c in cams:
                if c not in names:
                    raise ValueError(f"unknown camera {c!r} (choose from {', '.join(names)})")
except ValueError as e:  # invalid particle-mode options: a CLI error, not a traceback
    ap.error(str(e))
if args.policy == "idle":  # the scenario's layout stays (piles, start pose); no demo motion
    from coaria.policies.idle import IdleSitePolicy
    policy = IdleSitePolicy()
particles = cfg.granular != "t0"
control_hz = 20
ticks = cfg.physics_hz // control_hz
name = args.machine + (f"_{args.tag}" if args.tag else "")
out = Path(args.out) / name
out.mkdir(parents=True, exist_ok=True)
run_config = save_config(ap, args, out)
np.save(out / "height_initial.npy", sim.terrain.height.copy())
roles = list(spec.joints)
cols = ["t", "phase", "x", "y", "yaw", "v", "base_z", "pitch"] + [f"q_{r}" for r in roles] \
    + [f"rate_{r}" for r in roles] + ["tool_x", "tool_y", "tool_z", "payload_m3", "vessel_m3",
                                      "fed_m3", "cut_m3", "pushed_m3", "force_N", "conveyor",
                                      "wall_step_s", "machine_s", "terrain_s", "vis_s",
                                      "render_s", "granular_s", "physics_s", "patch_state",
                                      "particles_active", "particle_m3", "particle_held_m3",
                                      "proxy_err_m", "ledger_rel_err", "grains_s",
                                      "grains_active"]
physical = cfg.motion == "dynamic"
crawler = physical and spec.kind != "dump_truck"
if crawler:  # joint torques, applied tool reaction (kinematic log.csv unchanged)
    cols += [f"tau_{r}" for r in roles] + ["reaction_N", "roll"]
elif physical:  # bed hoist PD target / torque (kinematic log.csv unchanged)
    cols += ["bed_target", "bed_torque_Nm"]
parts = sim.cfg.resistance != "simple"  # what the digging force is made of
if parts:
    cols += PART_COLUMNS
rows = []
frames = {c: [] for c in cams}
st = sim.state()
prev = dict(sim.timing)
t_build = time.perf_counter()
if cams or args.viewer or particles or sim.n_grains or physical:
    with file_errors(args):
        sim._build()
t_build = time.perf_counter() - t_build
max_late = 0.0
start = time.perf_counter()
for k in range(int(args.seconds * control_hz)):
    t0 = time.perf_counter()
    cmd = policy.act(st)
    sim.send(cmd)
    st = sim.step(ticks)
    wall = time.perf_counter() - t0
    g = sim.ground_truth()
    tm = {kk: sim.timing[kk] - prev[kk] for kk in sim.timing}
    prev = dict(sim.timing)
    rows.append([st.t, policy.phase, st.x, st.y, st.yaw, st.v, g.base_z, g.pitch]
                + [st.joints[r] for r in roles]
                + [cmd.joint_rates.get(r, 0.0) for r in roles]
                + list(g.tool_edge) + [g.payload_volume, g.vessel_volume, g.fed_volume,
                                       g.last.cut_volume, g.last.pushed,
                                       float(np.linalg.norm(g.last.force)), int(st.conveyor_on),
                                       wall, tm["machine"], tm["terrain"], tm["vis"],
                                       tm["render"], tm["granular"], tm["physics"],
                                       g.patch_state, g.particles_active, g.particle_volume,
                                       g.particle_held_volume, g.proxy_err_m,
                                       g.ledger_rel_err, tm["grains"],
                                       int(sim.pool.active.sum()) if sim.pool else 0]
                + (list(sim._phys.tau_last) + [sim._phys.reaction_last, g.roll] if crawler
                   else [sim._phys.q_target, sim._phys.tau_last] if physical else [])
                + (part_values(sim.terrain.last_resistance) if parts else []))
    for c in cams:
        frames[c].append(sim.frames[c])
    late = (time.perf_counter() - start) - (k + 1) / control_hz  # >0: behind wall clock
    max_late = max(max_late, late)
    if args.realtime:
        lag = -late
        if lag > 0:
            time.sleep(lag)
    if policy.phase == "done" and policy.phase_t > 1.5:
        break
wall_total = time.perf_counter() - start
sim.release_patch()  # particle mode: hand what is still particles back to T0 before the ledger
step_wall = np.array([r[cols.index("wall_step_s")] for r in rows])
v_now = sim.total_volume()
inflow = sim.gt.fed_volume
report = {
    "scene": "site",  # demo scene (scripts/demo_manifest.py scene_of_report)
    "machine": args.machine, "material": cfg.material, "cameras": list(cams),
    "policy": args.policy,
    "renderer": args.renderer, "quality": args.quality, "quality_set": args.quality_set,
    "field": args.field,
    "randomize_camera": args.randomize_camera,
    "camera_res": [w, h], "camera_hz": args.camera_hz, "shadow": not args.no_shadow,
    "realtime_throttle": args.realtime,
    "max_behind_wall_s": max_late, "sim_s": st.t,
    "wall_s": wall_total, "rtf": st.t / wall_total, "build_s": t_build,
    "step_wall_ms": {"mean": 1e3 * step_wall.mean(), "p50": 1e3 * np.percentile(step_wall, 50),
                     "p99": 1e3 * np.percentile(step_wall, 99), "max": 1e3 * step_wall.max()},
    "overrun_fraction": float(np.mean(step_wall > 1.0 / control_hz)),
    "phases": policy.log, "volume_initial_m3": sim.v0, "volume_final_m3": v_now,
    "conveyor_fed_m3": inflow,
    "volume_rel_error": abs(v_now - sim.v0 - inflow) / max(sim.v0 + inflow, 1e-9),
    "max_payload_m3": max(r[cols.index("payload_m3")] for r in rows),
    "max_vessel_m3": max(r[cols.index("vessel_m3")] for r in rows),
    "rim_overflow_m3": sim.gt.rim_overflow,  # over the boards of the bed, without the pour
    "timing_s": {kk: round(vv, 3) for kk, vv in sim.timing.items()},
    "terrain_origin": list(cfg.terrain_origin), "terrain_size": list(cfg.terrain_size),
    "control_period_s": 1.0 / control_hz,
    "note": "kinematic machine; tool force computed but not applied",
    "experimental": particles, "granular": cfg.granular, "granular_scene": cfg.granular_scene,
    "device": cfg.device,
    "particle_mode": sim.granular_summary(),
    # rigid grain pool: resolved size, layer name (scripts/video_coverage.py)
    "grain_pool_size": sim.n_grains, "dynamic_layer": sim.dynamic_layer,
    "grain_cohesion": cfg.grain_cohesion, "grain_pool": sim.pool_summary(),
    # motion model (key `motion`), timeouts of the demo policy that fired
    "motion": cfg.motion, "terrain_reaction_fed_back": physical, "cell": cfg.cell,
    "resistance": sim.cfg.resistance,  # digging resistance model
    "relaxation": cfg.relaxation, "firm_soil": sim.firm_soil_report(),
    "ground_grip": sim.grip_report(),
    "dig_area": sim.dig_area_report(),
    # response of the machine to its commands
    "actuators": actuators_table(machine_actuators(cfg.actuators, args.machine)),
    "phase_timeouts": policy.timeouts,
}
if crawler:
    report["dynamic_summary"] = sim.dynamic_summary()
    report["dynamic_summary"]["stall_retries"] = getattr(policy, "stall_retries", [])
    from coaria.backends.site_physical import crawler_params
    n_rollers = (cfg.physical_params or crawler_params(args.machine)).n_rollers
    report["note"] = ("dynamic machine: Genesis rigid-body crawler "
                      f"({n_rollers} driven rollers per side, skid steering with yaw-rate feedback, one support plate "
                      "per track), work joints as torque-limited PDs with holding-torque feed-"
                      "forward; the T0 tool reaction is fed back to the tool link as a resisting "
                      "force only (clamped at 1.25 W); provisional limits, single run")
elif physical:
    report["dynamic_summary"] = sim.dynamic_summary()
    report["note"] = ("dynamic machine: Genesis rigid-body truck on "
                      "the ground plane and wheel support boxes, bed on a hinge with a torque-"
                      "limited PD; the terrain reaction would be fed back as a resisting force "
                      "only, cad_truck has no tool (0)")
if sim.n_grains:
    report["note"] += ("; rigid grain pool: grains collide with the "
                       "ground plane and the tool proxies, not with the T0 heaps")
if particles and physical:
    report["note"] += ("; EXPERIMENTAL particle mode: "
                       "MPM on the GPU, rigid collision on, MeshSet tool proxies driven "
                       "from the simulated tool pose (the machine itself does not couple), "
                       "particle reaction not fed back, no T0 reaction inside an active region "
                       "patch; single run, not calibrated")
elif particles:
    report["note"] += ("; EXPERIMENTAL particle mode: MPM on "
                       "the GPU, tool proxies driven kinematically, particle reaction not fed "
                       "back; single run, not calibrated")
if particles:
    ph = np.array([r[cols.index("physics_s")] for r in rows])
    report["physics_ms_per_tick"] = 1e3 * float(ph.sum()) / max(1, ticks * len(rows))

import importlib.metadata as md

report["versions"] = {"python": sys.version.split()[0]}
for pkg in ("genesis-world", "numpy"):
    try:
        report["versions"][pkg] = md.version(pkg)
    except md.PackageNotFoundError:
        report["versions"][pkg] = "not installed"
keys = ["machine", "material", "policy", "motion", "phase_timeouts", "dynamic_layer", "grain_pool_size", "cameras", "rtf", "sim_s", "wall_s", "step_wall_ms", "overrun_fraction",
        "phases", "max_payload_m3", "max_vessel_m3", "conveyor_fed_m3", "volume_rel_error"]
if particles:
    keys += ["build_s", "physics_ms_per_tick", "timing_s", "particle_mode"]
if sim.n_grains:
    keys += ["build_s", "timing_s", "grain_pool"]
if physical:
    keys += ["dynamic_summary"] + ([] if sim.n_grains else ["build_s", "timing_s"])
print(json.dumps({kk: report[kk] for kk in keys}, indent=1, default=str))
report["provenance"] = run_provenance()  # commit and time, for GALLERY.md
report["config"] = run_config  # input file and settings (coaria.sim_config.save_config)
(out / "report.json").write_text(json.dumps(report, indent=1, default=str))
with open(out / "log.csv", "w") as f:
    f.write(",".join(cols) + "\n")
    f.writelines(",".join(str(x) for x in r) + "\n" for r in rows)
np.save(out / "height_final.npy", sim.terrain.height)
if cams:
    phases = [r[1] for r in rows]
    write_videos(out, "site", frames, control_hz,
                 {ph: phases.index(ph) + 20 for ph in dict.fromkeys(phases)})

# ------------------------------------------------------------------ plots
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

d = {c: np.array([r[i] for r in rows], dtype=float) for i, c in enumerate(cols)
     if c not in ("phase", "patch_state")}
ph = [r[1] for r in rows]
fig, axs = plt.subplots(2, 3, figsize=(17, 9))
h0, h1 = np.load(out / "height_initial.npy"), sim.terrain.height
o, s_ = cfg.terrain_origin, cfg.terrain_size
ext = [o[0], o[0] + s_[0], o[1], o[1] + s_[1]]
ax = axs[0, 0]
im = ax.imshow((h1 - h0).T, origin="lower", extent=ext, cmap="bwr",
               vmin=-max(np.abs(h1 - h0).max(), 0.1), vmax=max(np.abs(h1 - h0).max(), 0.1))
ax.contour(np.linspace(ext[0], ext[1], h0.shape[0]), np.linspace(ext[2], ext[3], h0.shape[1]),
           h0.T, levels=[0.05, 1.0], colors="0.4", linewidths=0.7)
ax.plot(d["x"], d["y"], "k-", lw=1, label="base path")
ax.plot(d["tool_x"], d["tool_y"], "g-", lw=0.6, alpha=0.7, label="tool edge")
fig.colorbar(im, ax=ax, shrink=0.8, label="height change [m]")
ax.set_title("Terrain change (blue cut, red deposit)\nbase / tool paths")
ax.set_aspect("equal")
ax.legend(fontsize=7)


def shade(ax):
    start = 0
    cmap = plt.get_cmap("tab20")
    names = list(dict.fromkeys(ph))
    for i in range(1, len(ph) + 1):
        if i == len(ph) or ph[i] != ph[start]:
            ax.axvspan(d["t"][start], d["t"][min(i, len(ph) - 1)],
                       color=cmap(names.index(ph[start]) % 20), alpha=0.25, lw=0)
            start = i


ax = axs[0, 1]
shade(ax)
for r in roles:
    ax.plot(d["t"], d[f"q_{r}"], label=r)
ax.set_title("Joint angles (phases shaded)")
ax.set_xlabel("sim time [s]")
ax.set_ylabel("rad")
ax.legend(fontsize=7)
ax = axs[0, 2]
shade(ax)
ax.plot(d["t"], d["x"], label="base x")
ax.plot(d["t"], d["y"], label="base y")
ax.plot(d["t"], d["tool_z"], label="tool edge z")
ax.plot(d["t"], d["v"], label="speed [m/s]")
ax.set_title("Base position / speed, tool height")
ax.set_xlabel("sim time [s]")
ax.legend(fontsize=7)
ax = axs[1, 0]
shade(ax)
ax.plot(d["t"], d["payload_m3"], label="tool payload")
if particles:
    ax.plot(d["t"], d["particle_m3"], label="particles (active)")
    ax.plot(d["t"], d["particle_held_m3"], label="particles held (bucket / bed)")
if d["vessel_m3"].max() > 0:
    ax.plot(d["t"], d["vessel_m3"], label="vessel load")
    ax.plot(d["t"], d["fed_m3"], "--", label="conveyor fed (cumulative)")
ax.set_title("Material [m3, bulk]")
ax.set_xlabel("sim time [s]")
ax.legend(fontsize=7)
ax = axs[1, 1]
shade(ax)
ax.plot(d["t"], d["force_N"] / 1e3)
ax.set_title("Tool resistance from T0 [kN]\n"
             + ("(no tool)" if spec.kind == "dump_truck" else
                "(model value; acts on the machine, limited)" if physical else
                "(computed, not applied to the machine)"))
ax.set_xlabel("sim time [s]")
ax = axs[1, 2]
shade(ax)
period = 1.0 / control_hz
ax.plot(d["t"], 1e3 * d["wall_step_s"], lw=0.8, label="wall time per control step")
ax.axhline(1e3 * period, color="r", ls="--", label="real-time budget 50 ms")
ax.stackplot(d["t"], 1e3 * d["machine_s"], 1e3 * d["terrain_s"], 1e3 * d["granular_s"],
             1e3 * d["physics_s"], 1e3 * d["grains_s"],
             1e3 * d["vis_s"], 1e3 * d["render_s"],
             labels=["machine", "terrain", "granular", "physics",
                     "grains", "vis", "render"], alpha=0.5)
ax.set_title(f"Real-time: RTF {report['rtf']:.2f}, overrun "
             f"{100 * report['overrun_fraction']:.0f}%\n(cameras: {','.join(cams) or 'none'})")
ax.set_xlabel("sim time [s]")
ax.set_ylabel("ms")
ax.legend(fontsize=7)
fig.suptitle(f"{args.machine} ({spec.kind}) / {cfg.material}", fontsize=14)
fig.tight_layout()
fig.savefig(out / "plot_site.png", dpi=100)
print("outputs:", out)
