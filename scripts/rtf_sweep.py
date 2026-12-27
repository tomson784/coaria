"""RTF sweep: run list, driver, collector.

The run list is generated in code: required (135) = A group, repeats and
`--grains 0` (formerly `--rocks 0`) controls (96) + B1-B6 (24) + C0 (8) + C7a (7); recommended (86) = C1, C2,
C3, C4, C5a, C5b, C6, C7b, C9, R2; optional (58) = C1x, C2x, C3x, C4x, C5x, C6x, C7x, C8, C10
without the conditions that only reproduce an earlier version (TL --no-truck-walls, dig --plant
field: see OPTIONAL_DROPPED).

Without --priority, list / validate / run select the 221 runs of the 2026-12-17 sweep (required +
recommended), as before; the optional runs need --priority optional (or all), or their group named
in --group. `collect` without --priority takes every run (all 279) that has a monitor.json in
OUT_ROOT, so the optional rows are never dropped silently; `collect --priority all` is the same.
With a narrower filter it prints a note naming how many finished runs it left out.

  python scripts/rtf_sweep.py list [--priority required|recommended|optional|all] [--group A-dig,B2] [--ids 'C5*'] [-v]
  python scripts/rtf_sweep.py validate [filters]       # argparse + backend config of every run, no scene
  python scripts/rtf_sweep.py run [filters] [--out-root DIR] [--seconds-scale S] [--dry-run]
  python scripts/rtf_sweep.py collect [filters] [--out-root DIR] [--csv PATH]

`run` executes the pending runs in list order (A first, MPM groups last), one process at a
time through the GPU lock wrapper (--gpu-run), each into OUT_ROOT/<id>/. It is resumable: ids whose
latest row in OUT_ROOT/results.csv has status ok are skipped. A failed run (exit code, timeout, no
report.json) is recorded with its status and the console tail; the sweep goes on. Wall times are
monotonic (time.monotonic). Per run it records the lock wait, the run time after the lock, the GNU
time peak RSS and (polled) the whole-GPU memory from nvidia-smi.

`collect` rebuilds the rows from each run's report.json + log.csv + monitor.json; the columns are
those of the 2026-12-09 CSV plus the axes (material, cell, motion, grains, active_*,
cap_hit_pct, grain_stats, granular, granular_opts, numba, field, env, commit), `flags` (the
store_true switches of the run that no other column holds, sorted, e.g. "--no-shadow" or
"--realtime"; a "--realtime" row is throttled to wall clock, so its rtf is capped near 1) and
log_tail. The pool columns were named rocks / rocks_req / rocks_ms / rock_stats before contract 0.4.0,
and the motion model column `motion` (dynamic | kinematic) was `dynamics` (physical |
kinematic); the readers map those headers and values (LEGACY_COLUMNS, LEGACY_VALUES),
and evidence CSVs under docs/bench/ keep them. Run ids ("-phys-", "-kine-") and the `physics`
labels (genesis_rigid, genesis_fleet_physical, ...) keep their old spelling.
docs/bench/rtf_matrix.csv holds all 279 runs without the log_tail column: the 221 runs of the
2026-12-17 sweep (label sweep-2026-12-17, empty flags), then the 58 optional runs (optional-2026-12-17).

Never run with the private models (none are in the list). --seconds-scale (default 1.0) shortens
every run for smoke tests only; it is stored in each row.
"""
from __future__ import annotations

import argparse
import csv
import dataclasses
import datetime as dt
import fnmatch
import json
import os
import shutil
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
if str(REPO / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO / "scripts"))
from demo_manifest import report_value  # old report keys

from coaria.cli_compat import canonical_argv, script_renamed_flags  # old flag spellings
from coaria.core.naming import LEGACY_MOTION
from coaria.robots.registry import SITE_KINDS, list_machines

# interpreter for the runs: --python, else $RTF_SWEEP_PYTHON, else the one running this script
DEFAULT_PYTHON = os.environ.get("RTF_SWEEP_PYTHON") or sys.executable
# wrapper that serializes GPU jobs (prefixed to each run): --gpu-run, else $RTF_SWEEP_GPU_RUN,
# else none (the run is started directly; then nothing else may use the GPU meanwhile)
DEFAULT_GPU_RUN = os.environ.get("RTF_SWEEP_GPU_RUN", "")
PREV_CSV = REPO / "docs" / "bench" / "rtf_matrix_2026-12-09.csv"
PREV_CONTROLS_CSV = REPO / "docs" / "bench" / "rtf_matrix_controls_rocks0_2026-12-09.csv"
# COARIA_THIRD_PARTY: where third-party builds live outside the repository (docs/manual.md §5.5)
_THIRD_PARTY = os.environ.get("COARIA_THIRD_PARTY", "")
OPTIX_DIR = Path(_THIRD_PARTY) / "nvidia-linux-620.70.06/optix" if _THIRD_PARTY else None

# the five numba kernels with a NumPy fallback (COARIA_LIDAR_MESH_KERNEL is ROS only)
NUMBA_ENV_VARS = ("COARIA_TERRAIN_KERNEL", "COARIA_WHEEL_SUPPORT_KERNEL",
                  "COARIA_KINEMATICS_KERNEL", "COARIA_CAMERA_KERNEL",
                  "COARIA_PAYLOAD_HEAP_KERNEL")
NUMPY_ENV = {k: "numpy" for k in NUMBA_ENV_VARS}

SCRIPTS = {"dig": "scripts/run_dig.py", "site": "scripts/run_site.py",
           "tl": "scripts/run_truck_loading.py", "fleet": "scripts/run_fleet.py"}
SITE_MACHINES = list_machines(SITE_KINDS)  # the built-in site machines
# particle scene of each site machine (configs/demos/manifest.toml {granular_scene})
SITE_SCENE = {"cad_backhoe": "small_pile", "cad_dozer": "small_windrow", "cad_truck": "dump"}
# per-step log.csv column with the number of active pool grains
ACTIVE_COL = {"dig": "active_rocks", "site": "grains_active", "fleet": "active_grains",
              "tl": "active_rocks"}
# conditions of a row that names no other (for the axis columns; the resolved values come from
# report.json when present); --motion is always given
DEFAULTS = {
    "dig": {"material": "soil", "cell": "0.1", "motion": "dynamic", "device": "cpu"},
    "site": {"material": "crushed_stone", "cell": "0.1", "motion": "kinematic", "device": "cpu"},
    "tl": {"material": "crushed_stone", "cell": "0.1", "motion": "dynamic", "device": "cpu"},
    "fleet": {"material": "crushed_stone", "cell": "0.2", "motion": "kinematic", "device": "cpu"},
}
GROUP_ORDER = ["A-dig", "A-site", "A-fleet", "A-rep", "A-rocks0", "B1", "B2", "B3", "B4", "B5",
               "B6", "C0", "C7a", "C1", "C2", "C3", "C4", "C6", "C7b", "C9", "R2",
               "C1x", "C2x", "C3x", "C4x", "C7x", "C8", "C10",
               "C5a", "C5b", "R2-mpm", "C5x", "C6x"]
REQUIRED_GROUPS = {"A-dig", "A-site", "A-fleet", "A-rep", "A-rocks0", "B1", "B2", "B3", "B4",
                   "B5", "B6", "C0", "C7a"}
OPTIONAL_GROUPS = {"C1x", "C2x", "C3x", "C4x", "C5x", "C6x", "C7x", "C8", "C10"}
PRIORITIES = ("required", "recommended", "optional")
MPM_GROUPS = {"C5a", "C5b", "R2-mpm", "C5x", "C6x"}
# optional conditions that are not generated: they only reproduce an earlier
# version of the code or a non-CAD model (no past-version machines or methods)
OPTIONAL_DROPPED = {
    "C10 tl --no-truck-walls": "bed walls not as colliders = an earlier truck layout",
    "C8 dig --plant field": "the field's own crusher plant that the CAD conveyor (--plant cad) "
                            "replaced; not a CAD model",
}
OVERRUN_MS = 50.0


# Cam.quality and the CSV column `quality` keep the cell names of the old single-word presets
# (fast / balanced / photo / raytrace); the runs get the --renderer / --quality spelling
# (`quality_argv`)
QUALITY_ARGV = {"fast": ["--quality", "fast"], "balanced": ["--quality", "balanced"],
                "photo": ["--quality", "camera"],
                "raytrace": ["--renderer", "raytracer", "--quality", "camera"]}


def quality_argv(name: str) -> list[str]:
    return list(QUALITY_ARGV[name])


@dataclasses.dataclass(frozen=True)
class Cam:
    n: int
    res: str = "640x360"
    quality: str = "fast"  # cell name (QUALITY_ARGV)
    render: str = "sync"
    hz: int = 20


FAST1 = Cam(1)


@dataclasses.dataclass
class Run:
    id: str
    group: str
    priority: str          # required | recommended | optional
    run_kind: str          # main | repeat2 | repeat3 | control_rocks0
    scene: str             # dig | cad_backhoe | ... | tl | fleet
    argv: list[str]        # script arguments without --out
    env: dict[str, str] = dataclasses.field(default_factory=dict)
    cam: Cam | None = None
    prev_cell_id: str = ""  # cell_id of the same condition in docs/bench/rtf_matrix*.csv (2026-12-09)
    est_s: float = 0.0      # rough wall time incl. build and import

    @property
    def kind(self) -> str:  # dig | site | tl | fleet
        return "site" if self.scene in SITE_MACHINES else self.scene

    @property
    def script(self) -> str:
        return SCRIPTS[self.kind]

    @property
    def mpm(self) -> bool:
        return self.group in MPM_GROUPS

    @property
    def cell_id(self) -> str:  # condition id (repeats share it)
        for suf in ("-r2", "-r3"):
            if self.id.endswith(suf):
                return self.id[: -len(suf)]
        return self.id


# ---------------------------------------------------------------------------------------------
# run list


def _cameras(kind: str, n: int) -> str:
    if kind == "fleet":
        return {1: "overview", 2: "overview,excavator", 4: "overview,excavator,loader,follow_b"}[n]
    return {1: "side", 2: "side,front", 4: "side,front,chase,closeup"}[n]


def cam_args(kind: str, cam: Cam | None) -> list[str]:
    if cam is None:
        return []
    a = ["--cameras", _cameras(kind, cam.n), "--render", cam.render, "--res", cam.res,
         *quality_argv(cam.quality)]
    if kind != "fleet":  # run_fleet.py has no --camera-hz
        a += ["--camera-hz", str(cam.hz)]
    return a


def cam_tag(cam: Cam | None) -> str:
    if cam is None:
        return "c0"
    t = f"c{cam.n}-{cam.res.split('x')[0]}-{cam.quality}-{cam.render}"
    return t + (f"-{cam.hz}hz" if cam.hz != 20 else "")


def baseline(scene: str) -> list[str]:
    """Baseline commands (B / C groups)."""
    if scene == "dig":
        return ["--machine", "cad_wl", "--plant", "cad", "--material", "soil", "--seconds", "15",
                "--no-plots", "--device", "cpu"]
    if scene in SITE_MACHINES:
        return ["--machine", scene, "--cycles", "1", "--seconds", "20"]
    if scene == "tl":
        return ["--seconds", "30"]
    if scene == "fleet":
        return ["--models", "cad", "--seconds", "20"]
    raise KeyError(scene)


def set_opt(argv: list[str], flag: str, value: str | None) -> list[str]:
    """Replace (or append) `flag value`; value None removes the flag."""
    out, i = [], 0
    while i < len(argv):
        if argv[i] == flag:
            i += 2
            continue
        out.append(argv[i])
        i += 1
    return out + ([flag, value] if value is not None else [])


# -- A group: the previous sweep's conditions (docs/bench/rtf_matrix_2026-12-09.csv) -------------
# Same option order as the previous cmd column, plus the pins: site --grains 0
# --render sync, fleet --cell 0.1 --render sync, and --render sync where the previous command had
# no --render (the default was sync then; it is deferred now).

def _prev_cell_id(scene: str, cam: Cam | None, device: str, seconds: float) -> str:
    ncam = 0 if cam is None else cam.n
    parts = [scene, f"c{ncam}",
             "-" if cam is None else cam.res, "-" if cam is None else cam.render,
             "-" if cam is None else cam.quality, device, f"{cam.hz if cam else 20}hz",
             f"{seconds:g}s"]
    return "_".join(parts)


def a_dig_argv(cam: Cam | None, device: str = "cpu", seconds: str = "15.0") -> list[str]:
    a = ["--machine", "cad_wl", "--plant", "cad", "--material", "soil", "--seconds", seconds,
         "--no-plots", "--device", device, "--cameras", "" if cam is None else _cameras("dig", cam.n)]
    if cam is None:
        return a + ["--render", "sync"]
    return a + ["--render", cam.render, "--res", cam.res, *quality_argv(cam.quality),
                "--camera-hz", str(cam.hz)]


def a_site_argv(machine: str, cam: Cam | None, seconds: str = "20.0") -> list[str]:
    a = ["--machine", machine, "--cycles", "1", "--seconds", seconds,
         "--cameras", "" if cam is None else _cameras("site", cam.n)]
    if cam is not None:
        a += ["--res", cam.res, *quality_argv(cam.quality), "--camera-hz", str(cam.hz)]
    return a + ["--render", "sync", "--grains", "0"]


def a_fleet_argv(cam: Cam | None) -> list[str]:
    a = ["--models", "cad", "--seconds", "20.0",
         "--cameras", "" if cam is None else _cameras("fleet", cam.n)]
    if cam is not None:
        a += ["--res", cam.res, *quality_argv(cam.quality)]
    return a + ["--cell", "0.1", "--render", "sync"]


def a_conditions() -> list[tuple[str, str, Cam | None, list[str], str]]:
    """(group, scene, cam, argv, prev_cell_id) of the 79 A conditions."""
    out = []
    # A-dig (50)
    out.append(("A-dig", "dig", None, a_dig_argv(None), _prev_cell_id("cad_wl", None, "cpu", 15)))
    for q in ("fast", "balanced", "photo"):
        for n in (1, 2, 4):
            for res in ("640x360", "1280x720"):
                for r in ("sync", "async"):
                    c = Cam(n, res, q, r)
                    out.append(("A-dig", "dig", c, a_dig_argv(c),
                                _prev_cell_id("cad_wl", c, "cpu", 15)))
    for n in (1, 2, 4):
        c = Cam(n, render="async-drop")
        out.append(("A-dig", "dig", c, a_dig_argv(c), _prev_cell_id("cad_wl", c, "cpu", 15)))
    for n in (1, 4):
        for r in ("sync", "async"):
            c = Cam(n, render=r, hz=10)
            out.append(("A-dig", "dig", c, a_dig_argv(c), _prev_cell_id("cad_wl", c, "cpu", 15)))
    for c in (None, Cam(1), Cam(1, render="async")):
        out.append(("A-dig", "dig", c, a_dig_argv(c, device="gpu"),
                    _prev_cell_id("cad_wl", c, "gpu", 15)))
    for c in (Cam(1, quality="raytrace"), Cam(2, quality="raytrace"),
              Cam(1, quality="raytrace", render="async")):
        out.append(("A-dig", "dig", c, a_dig_argv(c, seconds="8.0"),
                    _prev_cell_id("cad_wl", c, "cpu", 8)))
    # A-site (25)
    out.append(("A-site", "cad_backhoe", None, a_site_argv("cad_backhoe", None),
                _prev_cell_id("cad_backhoe", None, "cpu", 20)))
    for q in ("fast", "balanced", "photo"):
        for n in (1, 2, 4):
            for res in ("640x360", "1280x720"):
                c = Cam(n, res, q)
                out.append(("A-site", "cad_backhoe", c, a_site_argv("cad_backhoe", c),
                            _prev_cell_id("cad_backhoe", c, "cpu", 20)))
    for n in (1, 2):
        c = Cam(n, quality="raytrace")
        out.append(("A-site", "cad_backhoe", c, a_site_argv("cad_backhoe", c, seconds="8.0"),
                    _prev_cell_id("cad_backhoe", c, "cpu", 8)))
    for m in ("cad_dozer", "cad_truck"):
        for c in (None, FAST1):
            out.append(("A-site", m, c, a_site_argv(m, c), _prev_cell_id(m, c, "cpu", 20)))
    # A-fleet (4)
    for c in (None, Cam(1), Cam(1, quality="balanced"), Cam(4)):
        out.append(("A-fleet", "fleet", c, a_fleet_argv(c), _prev_cell_id("fleet", c, "cpu", 20)))
    return out


def a_id(scene: str, cam: Cam | None, argv: list[str]) -> str:
    extra = []
    if "gpu" in argv:
        extra.append("gpu")
    sec = argv[argv.index("--seconds") + 1]
    if float(sec) == 8.0:
        extra.append("8s")
    return "-".join(["A", scene, cam_tag(cam)] + extra)


def build_runs() -> list[Run]:
    runs: list[Run] = []

    def add(group, scene, argv, cam=None, env=None, run_kind="main", rid=None, prev=""):
        prio = ("required" if group in REQUIRED_GROUPS else
                "optional" if group in OPTIONAL_GROUPS else "recommended")
        run = Run(rid or "", group, prio, run_kind, scene, list(argv), dict(env or {}), cam, prev)
        if "--motion" not in run.argv:  # the condition of the row, not the script's default
            run.argv.extend(["--motion", DEFAULTS[run.kind]["motion"]])
        runs.append(run)

    # ---- A (96) ---------------------------------------------------------------------------
    a_map: dict[tuple, Run] = {}
    for group, scene, cam, argv, prev in a_conditions():
        add(group, scene, argv, cam, rid=a_id(scene, cam, argv), prev=prev)
        a_map[(scene, cam, "gpu" in argv, float(argv[argv.index("--seconds") + 1]))] = runs[-1]
    rep6 = [a_map[("dig", None, False, 15.0)], a_map[("dig", FAST1, False, 15.0)],
            a_map[("dig", Cam(1, render="async"), False, 15.0)],
            a_map[("dig", Cam(4), False, 15.0)], a_map[("cad_backhoe", FAST1, False, 20.0)],
            a_map[("fleet", FAST1, False, 20.0)]]
    for r in rep6:
        for k in (2, 3):
            add("A-rep", r.scene, r.argv, r.cam, run_kind=f"repeat{k}", rid=f"{r.id}-r{k}",
                prev=f"{r.prev_cell_id}_r{k}")
    for key in (("dig", None, False, 15.0), ("dig", FAST1, False, 15.0),
                ("dig", Cam(1, quality="raytrace"), False, 8.0)):
        r = a_map[key]
        add("A-rocks0", r.scene, set_opt(r.argv, "--grains", "0"), r.cam, run_kind="control_rocks0",
            rid=f"{r.id}-rocks0", prev=r.prev_cell_id + "_rocks0")
    for key in (("fleet", None, False, 20.0), ("fleet", FAST1, False, 20.0)):
        r = a_map[key]
        add("A-rocks0", r.scene, r.argv + ["--grains", "0"], r.cam, run_kind="control_rocks0",
            rid=f"{r.id}-rocks0", prev=r.prev_cell_id + "_rocks0")

    # ---- B (24) ---------------------------------------------------------------------------
    for r in rep6 + [a_map[("dig", Cam(1, quality="photo"), False, 15.0)]]:  # B1
        add("B1", r.scene, r.argv, r.cam, NUMPY_ENV, rid="B1" + r.id[1:] + "-numpy",
            prev=r.prev_cell_id)
    for m in ("cad_backhoe", "cad_dozer", "cad_truck"):  # B2
        for c in (None, FAST1):
            add("B2", m, baseline(m) + ["--motion", "dynamic"] + cam_args("site", c), c,
                rid=f"B2-{m}-phys-{cam_tag(c)}")
    for mo, tag in (("kinematic", "kine"), ("dynamic", "phys")):  # B3 (ids keep "phys")
        for c in (None, FAST1):
            add("B3", "cad_backhoe20",
                baseline("cad_backhoe20") + ["--motion", mo] + cam_args("site", c), c,
                rid=f"B3-cad_backhoe20-{tag}-{cam_tag(c)}")
    for c in (None, FAST1):  # B4
        add("B4", "tl", baseline("tl") + cam_args("tl", c), c, rid=f"B4-tl-{cam_tag(c)}")
    for c in (None, FAST1):  # B5
        add("B5", "fleet", baseline("fleet") + ["--motion", "dynamic"] + cam_args("fleet", c),
            c, rid=f"B5-fleet-phys-{cam_tag(c)}")
    photo1 = Cam(1, quality="photo")  # B6
    r = a_map[("cad_backhoe", photo1, False, 20.0)]
    add("B6", r.scene, r.argv, r.cam, NUMPY_ENV, rid="B6" + r.id[1:] + "-numpy",
        prev=r.prev_cell_id)
    for env, suf in (({}, ""), (NUMPY_ENV, "-numpy")):
        add("B6", "fleet", baseline("fleet") + cam_args("fleet", photo1), photo1, env,
            rid=f"B6-fleet-{cam_tag(photo1)}{suf}")

    # ---- C0, C7a (required) ---------------------------------------------------------------
    for s in ("cad_backhoe", "cad_dozer", "cad_truck", "fleet"):
        for c in (None, FAST1):
            add("C0", s, baseline(s) + cam_args(_kind(s), c), c, rid=f"C0-{s}-{cam_tag(c)}")
    deferred1 = Cam(1, render="deferred")
    for s in ("dig",) + SITE_MACHINES + ("tl", "fleet"):
        add("C7a", s, baseline(s) + cam_args(_kind(s), deferred1), deferred1,
            rid=f"C7a-{s}-{cam_tag(deferred1)}")

    # ---- recommended -----------------------------------------------------------------------
    for s in ("cad_backhoe20", "tl", "fleet"):  # C1
        for c in (None, FAST1):
            add("C1", s, baseline(s) + ["--grains", "0"] + cam_args(_kind(s), c), c,
                rid=f"C1-{s}-rocks0-{cam_tag(c)}")
    for mat in ("crushed_stone", "coarse_rock", "soil_dry"):  # C2
        a = set_opt(baseline("dig"), "--material", "soil" if mat == "soil_dry" else mat)
        if mat == "soil_dry":
            a += ["--grain-cohesion", "0"]
        add("C2", "dig", a, rid=f"C2-dig-{mat}-c0")
    for s in SITE_MACHINES + ("tl", "fleet"):
        for mat in ("soil", "coarse_rock"):
            add("C2", s, baseline(s) + ["--material", mat], rid=f"C2-{s}-{mat}-c0")
    for s in ("dig",) + SITE_MACHINES + ("tl",):  # C3
        for cell in ("0.2", "0.3"):
            add("C3", s, baseline(s) + ["--cell", cell], rid=f"C3-{s}-cell{cell}-c0")
    add("C3", "fleet", baseline("fleet") + ["--cell", "0.3"], rid="C3-fleet-cell0.3-c0")
    for n in ("30", "120"):  # C4
        add("C4", "dig", baseline("dig") + ["--grains", n], rid=f"C4-dig-rocks{n}-c0")
    dig_gpu = set_opt(baseline("dig"), "--device", "gpu")
    c5a = {"t0gpu": ["--granular-scene", "small_pile", "--grains", "0"],
           "region": ["--granular", "mpm"],
           "cut": ["--granular-scene", "small_pile", "--granular-config",
                   "configs/granular/hybrid_dig.yaml"],
           "coarse": ["--granular-scene", "small_pile", "--granular-config",
                      "configs/granular/coarse_0.1.yaml"]}
    for meth, extra in c5a.items():  # C5a
        for c in (None, FAST1):
            add("C5a", "dig", dig_gpu + extra + cam_args("dig", c), c,
                rid=f"C5a-dig-{meth}-{cam_tag(c)}")
    gpu = ["--device", "gpu"]
    c5b = [  # (machine, method, extra args, cams)
        ("cad_backhoe", "t0gpu", ["--granular-scene", "small_pile", "--grains", "0"], (None,)),
        ("cad_backhoe", "region", ["--granular", "mpm", "--granular-scene", "small_pile"],
         (None, FAST1)),
        ("cad_backhoe", "cut", ["--granular-scene", "small_pile", "--granular-config",
                                "configs/granular/hybrid_dig.yaml"], (None,)),
        ("cad_backhoe", "coarse", ["--granular-scene", "small_pile", "--granular-config",
                                   "configs/granular/coarse_0.1.yaml"], (None,)),
        ("cad_dozer", "t0gpu", ["--granular-scene", "small_windrow", "--grains", "0"], (None,)),
        ("cad_dozer", "region", ["--granular", "mpm", "--granular-scene", "small_windrow"],
         (None, FAST1)),
        ("cad_dozer", "cut", ["--granular-config", "configs/granular/dozer_cut.yaml"], (None,)),
        ("cad_dozer", "coarse", ["--granular", "mpm", "--granular-scene", "small_windrow",
                                 "--granular-psize", "0.1", "--granular-grid-density", "5"],
         (None,)),
        ("cad_truck", "t0gpu", ["--granular-scene", "dump", "--grains", "0"], (None,)),
        ("cad_truck", "region", ["--granular", "mpm", "--granular-scene", "dump"], (None, FAST1)),
        ("cad_truck", "coarse", ["--granular", "mpm", "--granular-scene", "dump",
                                 "--granular-psize", "0.1", "--granular-grid-density", "5"],
         (None,)),
    ]
    for m, meth, extra, cams in c5b:  # C5b
        for c in cams:
            add("C5b", m, baseline(m) + extra + gpu + cam_args("site", c), c,
                rid=f"C5b-{m}-{meth}-{cam_tag(c)}")
    kin = ["--motion", "kinematic"]  # C6
    add("C6", "dig", baseline("dig") + kin, rid="C6-dig-kine-c0")
    add("C6", "dig", baseline("dig") + kin + cam_args("dig", FAST1), FAST1,
        rid=f"C6-dig-kine-{cam_tag(FAST1)}")
    add("C6", "dig", baseline("dig") + kin + ["--grains", "0"], rid="C6-dig-kine-rocks0-c0")
    for m in SITE_MACHINES:
        add("C6", m, baseline(m) + ["--motion", "dynamic", "--grains", "0"],
            rid=f"C6-{m}-phys-rocks0-c0")
    add("C6", "tl", baseline("tl") + kin, rid="C6-tl-kine-c0")
    add("C6", "tl", baseline("tl") + kin + cam_args("tl", FAST1), FAST1,
        rid=f"C6-tl-kine-{cam_tag(FAST1)}")
    add("C6", "tl", baseline("tl") + kin + ["--grains", "0"], rid="C6-tl-kine-rocks0-c0")
    add("C6", "fleet", baseline("fleet") + ["--motion", "dynamic", "--grains", "0"],
        rid="C6-fleet-phys-rocks0-c0")
    for c in (Cam(4, render="deferred"), Cam(1, quality="photo", render="deferred")):  # C7b
        add("C7b", "dig", baseline("dig") + cam_args("dig", c), c, rid=f"C7b-dig-{cam_tag(c)}")
    for s in SITE_MACHINES + ("tl", "fleet"):  # C9
        add("C9", s, baseline(s), env=NUMPY_ENV, rid=f"C9-{s}-c0-numpy")
    add("C9", "cad_backhoe", baseline("cad_backhoe") + ["--motion", "dynamic"], env=NUMPY_ENV,
        rid="C9-cad_backhoe-phys-c0-numpy")
    by_id = {r.id: r for r in runs}
    for base_id in ("C0-cad_backhoe-c0", "B2-cad_backhoe-phys-c0", "C5a-dig-region-c0",  # R2
                    "B5-fleet-phys-c0"):
        b = by_id[base_id]
        for k in (2, 3):
            add("R2-mpm" if b.group in MPM_GROUPS else "R2", b.scene, b.argv, b.cam, b.env,
                run_kind=f"repeat{k}", rid=f"{b.id}-r{k}")

    _optional_runs(add, runs)

    for r in runs:
        r.est_s = estimate_s(r)
    order = {g: i for i, g in enumerate(GROUP_ORDER)}
    runs.sort(key=lambda r: order[r.group])  # stable: list order inside a group
    return runs


def _kind(scene: str) -> str:
    return "site" if scene in SITE_MACHINES else scene


def _optional_runs(add, runs: list[Run]) -> None:
    """Optional groups C1x ... C10 (58 runs), without OPTIONAL_DROPPED. A condition whose
    script, argv and env equal a run already in the list is skipped (none is at present)."""
    have = {(r.script, tuple(sorted(argv_options(r.argv, r.script).items())),
             tuple(sorted(r.env.items()))) for r in runs}

    def opt(group, scene, argv, cam=None, rid=""):
        script = SCRIPTS[_kind(scene)]
        key = (script, tuple(sorted(argv_options(argv, script).items())), ())
        if key in have:
            return
        have.add(key)
        add(group, scene, argv, cam, rid=rid)

    def with_cam(scene, extra, cam, prefix=None):
        base = baseline(scene) if prefix is None else prefix
        return base + extra + cam_args(_kind(scene), cam)

    dig = baseline("dig")
    # C1x: parked pool rocks drawn too (render cost)
    opt("C1x", "dig", with_cam("dig", ["--show-parked-grains"], FAST1), FAST1,
        f"C1x-dig-parked-{cam_tag(FAST1)}")
    # C2x: material x camera
    for mat in ("crushed_stone", "coarse_rock"):
        opt("C2x", "dig", set_opt(dig, "--material", mat) + cam_args("dig", FAST1), FAST1,
            f"C2x-dig-{mat}-{cam_tag(FAST1)}")
    # C3x: more cells
    opt("C3x", "dig", dig + ["--cell", "0.05"], rid="C3x-dig-cell0.05-c0")
    for s in ("dig", "fleet"):
        opt("C3x", s, with_cam(s, ["--cell", "0.3"], FAST1), FAST1,
            f"C3x-{s}-cell0.3-{cam_tag(FAST1)}")
    for cell in ("0.2", "0.3"):
        opt("C3x", "dig", dig + ["--grains", "0", "--cell", cell], rid=f"C3x-dig-rocks0-cell{cell}-c0")
    # C4x: more pool caps
    opt("C4x", "dig", dig + ["--grains", "240"], rid="C4x-dig-rocks240-c0")
    opt("C4x", "dig", with_cam("dig", ["--grains", "120"], FAST1), FAST1,
        f"C4x-dig-rocks120-{cam_tag(FAST1)}")
    for s in ("cad_backhoe", "fleet"):
        for n in ("30", "120"):
            opt("C4x", s, baseline(s) + ["--grains", n], rid=f"C4x-{s}-rocks{n}-c0")
    # C5x: MPM sweep (one change from the dig region run of C5a)
    region = set_opt(dig, "--device", "gpu") + ["--granular", "mpm"]
    c5x_dig = [("psize0.2", ["--granular-psize", "0.2"], None),
               ("psize0.3", ["--granular-psize", "0.3"], None),
               ("budget65536", ["--particle-budget", "65536"], None),
               ("cut-budget16384", ["--granular-scheme", "cut", "--particle-budget", "16384"], None),
               ("grid20", ["--granular-grid-density", "20"], None),
               ("levelset", ["--granular-vis", "levelset"], FAST1),
               ("async", [], Cam(1, render="async"))]
    for name, extra, c in c5x_dig:
        opt("C5x", "dig", region + extra + cam_args("dig", c), c,
            f"C5x-dig-region-{name}-{cam_tag(c)}")
    opt("C5x", "dig", set_opt(region, "--material", "crushed_stone"),
        rid="C5x-dig-region-crushed_stone-c0")
    bh_region = baseline("cad_backhoe") + ["--granular", "mpm", "--granular-scene", "small_pile",
                                           "--device", "gpu"]
    for n in ("3", "10"):
        opt("C5x", "cad_backhoe", bh_region + ["--granular-substeps", n],
            rid=f"C5x-cad_backhoe-region-substeps{n}-c0")
    fleet_gpu = baseline("fleet") + ["--device", "gpu"]
    opt("C5x", "fleet", fleet_gpu + ["--grains", "0"], rid="C5x-fleet-t0gpu-c0")
    for prof in ("fleet_region", "fleet_loader_cut", "fleet_cut_0.1"):
        cams = (None, FAST1) if prof == "fleet_region" else (None,)
        for c in cams:
            opt("C5x", "fleet", fleet_gpu + ["--granular-config",
                                             f"configs/granular/{prof}.yaml"] + cam_args("fleet", c),
                c, f"C5x-fleet-{prof}-{cam_tag(c)}")
    # C6x: MPM region x the non-default motion model
    opt("C6x", "dig", region + ["--motion", "kinematic"], rid="C6x-dig-region-kine-c0")
    opt("C6x", "cad_backhoe", bh_region + ["--motion", "dynamic"],
        rid="C6x-cad_backhoe-region-phys-c0")
    opt("C6x", "cad_dozer", baseline("cad_dozer") + ["--granular", "mpm", "--granular-scene",
                                                      "small_windrow", "--device", "gpu",
                                                      "--motion", "dynamic"],
        rid="C6x-cad_dozer-region-phys-c0")
    # C7x: more rendering
    for c in (Cam(1, render="async"), Cam(1, render="async-drop")):
        opt("C7x", "tl", with_cam("tl", [], c), c, f"C7x-tl-{cam_tag(c)}")
    c = Cam(1, render="async-drop")
    opt("C7x", "dig", with_cam("dig", ["--realtime"], c), c, f"C7x-dig-{cam_tag(c)}-realtime")
    hz10 = Cam(1, hz=10)
    for s in ("cad_backhoe", "tl"):
        opt("C7x", s, with_cam(s, [], hz10), hz10, f"C7x-{s}-{cam_tag(hz10)}")
    for s in ("cad_dozer", "cad_truck"):
        for c in (Cam(4), Cam(1, quality="balanced")):
            opt("C7x", s, with_cam(s, [], c), c, f"C7x-{s}-{cam_tag(c)}")
    for c in (Cam(2), Cam(1, res="1280x720")):
        opt("C7x", "fleet", with_cam("fleet", [], c), c, f"C7x-fleet-{cam_tag(c)}")
    for c in (Cam(4), Cam(1, quality="balanced")):
        opt("C7x", "dig", set_opt(dig, "--device", "gpu") + cam_args("dig", c), c,
            f"C7x-dig-{cam_tag(c)}-gpu")
    c = Cam(1, quality="raytrace", render="deferred")
    opt("C7x", "dig", set_opt(dig, "--seconds", "8") + cam_args("dig", c), c,
        f"C7x-dig-{cam_tag(c)}-8s")
    opt("C7x", "dig", with_cam("dig", ["--randomize-camera"], FAST1), FAST1,
        f"C7x-dig-randcam-{cam_tag(FAST1)}")
    # C8: field, scenery, shadow (dig --plant field dropped: OPTIONAL_DROPPED)
    opt("C8", "dig", dig + ["--field", "river"], rid="C8-dig-river-c0")
    for s in ("dig", "cad_backhoe", "fleet"):
        opt("C8", s, with_cam(s, ["--field", "river"], FAST1), FAST1,
            f"C8-{s}-river-{cam_tag(FAST1)}")
    for flag in ("--no-scenery", "--no-shadow"):
        for s in ("dig", "fleet"):
            opt("C8", s, with_cam(s, [flag], FAST1), FAST1,
                f"C8-{s}-{flag[2:]}-{cam_tag(FAST1)}")
    # C10: other switches (tl --no-truck-walls dropped: OPTIONAL_DROPPED)
    opt("C10", "dig", dig + ["--no-wheel-support"], rid="C10-dig-no-wheel-support-c0")
    opt("C10", "fleet", baseline("fleet") + ["--telemetry"], rid="C10-fleet-telemetry-c0")
    opt("C10", "fleet", with_cam("fleet", ["--stream-video"], FAST1), FAST1,
        f"C10-fleet-stream-video-{cam_tag(FAST1)}")


# ---------------------------------------------------------------------------------------------
# time estimate: previous loop_wall_s + build_s + 7 s for the A conditions, otherwise
# per-scene guesses


_PREV_EST: dict[str, float] | None = None


def _prev_estimates() -> dict[str, float]:
    global _PREV_EST
    if _PREV_EST is None:
        _PREV_EST = {}
        for p in (PREV_CSV, PREV_CONTROLS_CSV):  # controls: cell_id already ends in _rocks0
            if not p.exists():
                continue
            rows = read_rows(p)
            for row in rows:
                if row.get("run_kind") not in ("main", "control_rocks0"):
                    continue
                try:
                    _PREV_EST[row["cell_id"]] = (float(row["loop_wall_s"]) + float(row["build_s"])
                                                 + 7.0)
                except (KeyError, ValueError):
                    pass
    return _PREV_EST


def estimate_s(r: Run) -> float:
    prev = _prev_estimates()
    base = r.prev_cell_id.removesuffix("_r2").removesuffix("_r3")
    if base and base in prev:
        est = prev[base]
    else:
        opts = argv_options(r.argv, r.script)
        cams = r.cam is not None
        phys = opts.get("--motion") == "dynamic"
        if r.mpm and "--granular-scene" in opts and opts.get("--grains") == "0":
            est = 60.0 if cams else 40.0          # T0 baseline of the MPM groups
        elif r.mpm:
            est = 120.0 if cams else 90.0
        elif r.cam and r.cam.quality == "raytrace":  # previous dig raytrace 1 cam 8 s: ~75 s
            est = 75.0
        elif r.kind == "dig":
            est = 35.0 if cams else 25.0
            if r.cam and r.cam.n == 4:
                est = 60.0
            if r.cam and r.cam.quality == "photo":
                est = 55.0
        elif r.kind == "site":
            if phys:
                est = 45.0 if cams else 30.0
            elif opts.get("--grains") == "0" and not cams:
                est = 10.0
            else:
                est = 35.0 if cams else 25.0
        elif r.kind == "tl":
            est = 50.0 if cams else 25.0
        else:  # fleet
            est = 75.0 if cams else 35.0
            if r.cam and r.cam.quality == "photo":
                est = 110.0
            if phys:
                est *= 1.3
    if r.env:  # numba off (B1: x1.14-1.71 slower)
        est *= 1.3
    return est


# ---------------------------------------------------------------------------------------------
# axes


def argv_options(argv: list[str], script: str | None = None) -> dict[str, str]:
    """--flag value pairs (store_true flags map to ""), old flag spellings mapped to the new
    ones (cli_compat.canonical_argv: --dynamics physical -> --motion dynamic, --rocks ->
    --grains); `script` (the run's script path) adds the flags renamed in that script only
    (cli_compat.script_renamed_flags), None the global renames only."""
    argv = canonical_argv(list(argv), script_renamed_flags(script))
    out, i = {}, 0
    while i < len(argv):
        a = argv[i]
        if a.startswith("--"):
            if i + 1 < len(argv) and not argv[i + 1].startswith("--"):
                out[a] = argv[i + 1]
                i += 2
                continue
            out[a] = ""
        i += 1
    return out


GRANULAR_FLAGS = ("--granular", "--granular-scene", "--granular-config", "--granular-scheme",
                  "--granular-spawn", "--granular-psize", "--granular-grid-density",
                  "--granular-vis", "--granular-substeps", "--particle-budget", "--substeps")


# store_true switches that do not change the measured condition (output only): not in `flags`
FLAGS_IGNORED = {"--no-plots"}


def switch_flags(argv: list[str]) -> str:
    """Sorted, space-joined store_true switches of argv (a flag with no value after it), without
    FLAGS_IGNORED. `--cameras ''` has a value and is not a switch."""
    out = {a for i, a in enumerate(argv) if a.startswith("--")
           and (i + 1 == len(argv) or argv[i + 1].startswith("--"))}
    return " ".join(sorted(out - FLAGS_IGNORED))


def axes(r: Run) -> dict[str, str]:
    o = argv_options(r.argv, r.script)
    d = DEFAULTS[r.kind]
    material = o.get("--material", d["material"])
    if material == "soil" and o.get("--grain-cohesion") == "0":
        material = "soil_dry"
    if "--granular-config" in o:
        granular = "profile:" + Path(o["--granular-config"]).stem
    else:
        granular = o.get("--granular", "t0")
    gopts = " ".join(f"{k} {o[k]}" for k in GRANULAR_FLAGS if k in o and k != "--granular")
    return {
        "material": material, "cell": o.get("--cell", d["cell"]),
        "motion": o.get("--motion", d["motion"]),
        "grains_req": o.get("--grains", "auto"), "granular": granular, "granular_opts": gopts,
        "numba": "numpy" if r.env.get("COARIA_TERRAIN_KERNEL") == "numpy" else "numba",
        "field": o.get("--field", "pit"), "device": o.get("--device", d["device"]),
        "env": ";".join(f"{k}={v}" for k, v in sorted(r.env.items())),
        "flags": switch_flags(r.argv),
    }


# ---------------------------------------------------------------------------------------------
# filters


def select(runs: list[Run], priority: str = "", groups: str = "", ids: str = "") -> list[Run]:
    """priority "" = required + recommended (the 2026-12-17 sweep; optional groups only when
    named in `groups`), "all" = every run, else that priority."""
    out = runs
    gs = {g.strip() for g in groups.split(",") if g.strip()}
    if priority == "":
        out = [r for r in out if r.priority != "optional" or r.group in gs]
    elif priority != "all":
        out = [r for r in out if r.priority == priority]
    if gs:
        out = [r for r in out if r.group in gs]
    if ids:
        pats = [p.strip() for p in ids.split(",") if p.strip()]
        out = [r for r in out if any(fnmatch.fnmatchcase(r.id, p) for p in pats)]
    return out


def scaled_argv(argv: list[str], scale: float) -> list[str]:
    if scale == 1.0:
        return list(argv)
    o = argv_options(argv)  # --seconds only: no script-specific rename needed
    return set_opt_inplace(argv, "--seconds", f"{float(o['--seconds']) * scale:g}")


def set_opt_inplace(argv: list[str], flag: str, value: str) -> list[str]:
    a = list(argv)
    a[a.index(flag) + 1] = value
    return a


# ---------------------------------------------------------------------------------------------
# dry validation: argparse + backend config of each run, without a Genesis scene


class _DryStop(Exception):
    pass


def validate_inprocess(runs: list[Run]) -> list[tuple[str, str]]:
    """Run each script up to the point where it would build the Genesis scene (connect /
    _build / _render) or save its first file, in this process. Returns [(id, error)]."""
    import contextlib
    import io
    import runpy
    import tempfile

    import numpy as np

    sys.path.insert(0, str(REPO / "src"))
    from coaria.backends.fleet_own_scene import OwnSceneFleet
    from coaria.backends.genesis_fleet import FleetSimulator
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend
    from coaria.backends.site_own_scene import OwnSceneSite

    def stop(*a, **k):
        raise _DryStop()

    GenesisWheelLoaderBackend.connect = stop
    SiteSimulator._build = OwnSceneSite._build = stop
    FleetSimulator._build = OwnSceneFleet._build = stop
    FleetSimulator._render = OwnSceneFleet._render = stop
    np.save = stop
    errors = []
    cwd = os.getcwd()
    os.chdir(REPO)
    try:
        with tempfile.TemporaryDirectory() as tmp:
            for r in runs:
                sys.argv = [r.script] + r.argv + ["--out", str(Path(tmp) / r.id)]
                err = io.StringIO()
                try:
                    with contextlib.redirect_stderr(err), contextlib.redirect_stdout(io.StringIO()):
                        runpy.run_path(r.script, run_name="__main__")
                    errors.append((r.id, "script ran to the end (no stop point reached)"))
                except _DryStop:
                    pass
                except SystemExit as e:
                    msg = err.getvalue().strip().splitlines()
                    errors.append((r.id, f"exit {e.code}: {msg[-1] if msg else ''}"))
                except Exception as e:  # noqa: BLE001 - report every rejection
                    errors.append((r.id, f"{type(e).__name__}: {e}"))
    finally:
        os.chdir(cwd)
    return errors


def validate_subprocess(python: str, ids: list[str]) -> list[tuple[str, str]]:
    """Validate exactly these (already selected) ids in a child process. `--priority all`: the
    priority filter must not apply a second time (the default would drop the optional runs). An
    error if the child validated another number of runs than given."""
    if not ids:
        return []
    env = run_env({})
    p = subprocess.run([python, str(Path(__file__).resolve()), "_validate", "--priority", "all",
                        "--ids", ",".join(ids)],
                       cwd=REPO, env=env, capture_output=True, text=True, check=False)
    if p.returncode not in (0, 1):
        return [("*", f"validator failed rc={p.returncode}: {p.stderr[-2000:]}")]
    out = []
    n = None
    for line in p.stdout.splitlines():
        if line.startswith("INVALID\t"):
            _, rid, msg = line.split("\t", 2)
            out.append((rid, msg))
        elif line.startswith("validated "):
            n = int(line.split()[1])
    if n != len(ids):
        out.append(("*", f"validator checked {n} runs of the {len(ids)} given"))
    return out


# ---------------------------------------------------------------------------------------------
# driver


def run_env(extra: dict[str, str]) -> dict[str, str]:
    env = dict(os.environ)
    env.pop("PYTHONPATH", None)
    env["PYTHONPATH"] = "src"
    for k in NUMBA_ENV_VARS:  # numba on unless the run sets numpy
        env.pop(k, None)
    if "COARIA_OPTIX_DIR" not in env and OPTIX_DIR is not None and OPTIX_DIR.exists():
        env["COARIA_OPTIX_DIR"] = str(OPTIX_DIR)  # raytrace (LuisaRender), as in the last sweep
    env.update(extra)
    return env


def git_sha() -> str:
    try:
        sha = subprocess.check_output(["git", "-C", str(REPO), "rev-parse", "--short=7", "HEAD"],
                                      text=True).strip()
        dirty = subprocess.check_output(["git", "-C", str(REPO), "status", "--porcelain",
                                         "--untracked-files=no"], text=True).strip()
        return sha + ("-dirty" if dirty else "")
    except (OSError, subprocess.CalledProcessError):
        return ""


def gpu_used_mb() -> int | None:
    try:
        return int(subprocess.check_output(
            ["nvidia-smi", "--query-gpu=memory.used", "--format=csv,noheader,nounits"],
            text=True, timeout=10).split()[0])
    except (OSError, subprocess.SubprocessError, ValueError, IndexError):
        return None


def _descendants(pid: int) -> set[int]:
    out = {pid}
    try:
        txt = subprocess.check_output(["ps", "-e", "-o", "pid=,ppid="], text=True)
    except (OSError, subprocess.SubprocessError):
        return out
    pairs = [tuple(map(int, ln.split())) for ln in txt.splitlines() if ln.strip()]
    changed = True
    while changed:
        changed = False
        for p, pp in pairs:
            if pp in out and p not in out:
                out.add(p)
                changed = True
    return out


def _top_other(mine: set[int]) -> list[str]:
    """Other processes using >= 1 core in a 1 s top sample (cpu_overlap, rtf_matrix.md §8.1)."""
    txt = subprocess.check_output(["top", "-b", "-n", "2", "-d", "1", "-w", "200"], text=True,
                                  timeout=20)
    last = txt.split("\ntop - ")[-1].splitlines()
    hdr = next((i for i, ln in enumerate(last) if ln.strip().startswith("PID")), None)
    res = []
    if hdr is None:
        return res
    for ln in last[hdr + 1:]:
        p = ln.split()
        if len(p) < 12:
            continue
        try:
            pid, cpu = int(p[0]), float(p[8].replace(",", "."))
        except ValueError:
            continue
        if cpu >= 100.0 and pid not in mine and p[11] != "top":
            res.append(f"{p[11]}:{cpu:.0f}%")
    return res


def _tail(path: Path, n: int = 15, limit: int = 1500) -> str:
    try:
        lines = path.read_text(errors="replace").splitlines()
    except OSError:
        return ""
    return " | ".join(ln.strip() for ln in lines[-n:] if ln.strip())[-limit:]


def find_report(run_dir: Path) -> Path | None:
    found = sorted(run_dir.rglob("report.json"))
    return found[0] if found else None


_CURRENT: dict = {"proc": None}  # process group of the running run (signal handler)


def _kill_group(pgid: int, sig: int) -> None:
    try:
        os.killpg(pgid, sig)
    except (ProcessLookupError, PermissionError):
        pass


def _on_signal(signum, frame):
    """The runs are in their own session (killpg on timeout), so a killed driver would leave
    the running one behind, holding the GPU lock and writing into a run dir that a resume
    wipes. Stop it first, then exit; the run has no row, so a resume repeats it."""
    proc = _CURRENT.get("proc")
    if proc is not None:
        _kill_group(proc.pid, signal.SIGTERM)
        try:
            proc.wait(timeout=15)  # reaps the wrapper (a zombie would still count in killpg)
        except subprocess.TimeoutExpired:
            pass
        _kill_group(proc.pid, signal.SIGKILL)
    print(f"interrupted by signal {signum}; resume with the same --out-root", flush=True)
    os._exit(128 + signum)


def execute(r: Run, out_root: Path, args, sha: str) -> dict:
    run_dir = out_root / r.id
    if run_dir.exists():
        shutil.rmtree(run_dir)  # a stale report.json of a failed attempt must not be collected
    run_dir.mkdir(parents=True)
    argv = scaled_argv(r.argv, args.seconds_scale) + ["--out", str(run_dir)]
    marker, rssf, console = run_dir / "lock_acquired", run_dir / "rss_kb.txt", run_dir / "console.txt"
    inner = ['touch "$0"; exec "$@"', str(marker)]
    if Path("/usr/bin/time").exists():
        inner = ['touch "$0"; exec /usr/bin/time -f %M -o "$1" "${@:2}"', str(marker), str(rssf)]
    prefix = [args.gpu_run] if args.gpu_run else []
    cmd = [*prefix, "bash", "-c", *inner, args.python, r.script, *argv]
    # MPM: the estimate is the weakest and a first run compiles the MPM kernels
    timeout_s = args.timeout or max(1200.0 if r.mpm else 600.0, 6.0 * r.est_s)
    (run_dir / "cmd.txt").write_text(" ".join([f"{k}={v}" for k, v in r.env.items()] + [
        a if a else "''" for a in cmd[len(prefix) + 2 + len(inner):]]) + "\n")
    t_call = time.monotonic()
    with open(console, "w") as fh:
        proc = subprocess.Popen(cmd, cwd=REPO, env=run_env(r.env), stdout=fh,
                                stderr=subprocess.STDOUT, start_new_session=True)
    _CURRENT["proc"] = proc
    while not marker.exists() and proc.poll() is None:
        time.sleep(0.05)
    t_start = time.monotonic()
    run_local = dt.datetime.now().astimezone().isoformat(timespec="seconds")
    base = gpu_used_mb() if not args.no_gpu_mem else None
    peak = [base or 0]
    overlap: list[str] = []
    stop = threading.Event()

    def mem_loop():
        while not stop.is_set():
            v = gpu_used_mb()
            if v is not None:
                peak[0] = max(peak[0], v)
            stop.wait(1.0)

    def cpu_loop():
        while not stop.is_set():
            try:
                overlap.extend(_top_other(_descendants(proc.pid)))
            except (OSError, subprocess.SubprocessError):
                pass
            stop.wait(4.0)

    threads = []
    if not args.no_gpu_mem:
        threads.append(threading.Thread(target=mem_loop, daemon=True))
    if not args.no_cpu_monitor:
        threads.append(threading.Thread(target=cpu_loop, daemon=True))
    for t in threads:
        t.start()
    timed_out = False
    try:
        rc = proc.wait(timeout=timeout_s)
    except subprocess.TimeoutExpired:
        timed_out = True
        try:
            os.killpg(proc.pid, signal.SIGTERM)
            rc = proc.wait(timeout=20)
        except (subprocess.TimeoutExpired, ProcessLookupError):
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            rc = proc.wait()
    t_end = time.monotonic()
    _kill_group(proc.pid, signal.SIGKILL)  # leftovers of the group (render workers, ffmpeg)
    _CURRENT["proc"] = None
    stop.set()
    for t in threads:
        t.join(timeout=25)
    rep = find_report(run_dir)
    if timed_out:
        status = f"timeout {timeout_s:.0f}s"
    elif rc != 0:
        status = f"fail rc={rc}"
    elif rep is None:
        status = "fail no report.json"
    else:
        status = "ok"
    try:
        rss = round(int(rssf.read_text().split()[-1]) / 1024)
    except (OSError, ValueError, IndexError):
        rss = None
    mon = {"id": r.id, "status": status, "rc": rc, "timed_out": timed_out,
           "timeout_s": timeout_s, "lock_wait_s": round(t_start - t_call, 2),
           "run_wall_s": round(t_end - t_start, 2), "run_local": run_local,
           "peak_rss_mb": rss, "gpu_mem_base_mb": base,
           "gpu_mem_peak_mb": peak[0] if base is not None else None,
           "cpu_overlap": ("no_monitor" if args.no_cpu_monitor else
                           "clean" if not overlap else "; ".join(sorted(set(overlap)))[:200]),
           "seconds_scale": args.seconds_scale, "git_sha": sha, "env": r.env,
           "argv": [r.script, *argv],
           "log_tail": "" if status == "ok" else _tail(console)}
    (run_dir / "monitor.json").write_text(json.dumps(mon, indent=1))
    return mon


# ---------------------------------------------------------------------------------------------
# collector


COLUMNS = [
    # identification / run list
    "run_id", "cell_id", "prev_cell_id", "group", "priority", "run_kind", "scene", "physics",
    # camera axes (rtf_matrix.csv)
    "ncam", "cameras", "res", "render", "quality", "device", "camera_hz", "sim_s_req",
    # new axes
    "material", "cell", "motion", "grains", "grains_req", "granular", "granular_opts", "numba",
    "field", "env", "flags",
    # results (rtf_matrix.csv)
    "sim_s", "loop_wall_s", "rtf", "step_p50_ms", "step_p99_ms", "step_max_ms", "step_mean_ms",
    "overrun_pct", "phys_ms", "terrain_ms", "vis_ms", "render_ms", "grains_ms", "granular_ms",
    "post_ms_per_step", "worker_ms_mean", "worker_ms_p99", "latency_ms_mean", "frames_delivered",
    "frames_skipped", "frames_per_sim_s", "build_s",
    # pool activity
    "active_mean", "active_max", "cap_hit_pct", "grain_stats",
    # run environment
    "gpu_mem_base_mb", "gpu_mem_peak_mb", "gpu_mem_delta_mb", "peak_rss_mb", "cpu_overlap",
    "run_local", "lock_wait_s", "run_wall_s", "seconds_scale", "git_sha", "commit", "status",
    "log_tail", "cmd",
]


# column names before contract 0.4.0 (rock -> grain, dynamics -> motion): readers map
# them, writers write the new ones
LEGACY_COLUMNS = {"rocks": "grains", "rocks_req": "grains_req", "rocks_ms": "grains_ms",
                  "rock_stats": "grain_stats", "dynamics": "motion"}
# old values of a (new) column: motion "physical" -> "dynamic" (contract 0.4.0)
LEGACY_VALUES = {"motion": LEGACY_MOTION}


def legacy_row(row: dict) -> dict:
    """A CSV row with the old column names and values mapped to the current ones
    (LEGACY_COLUMNS, LEGACY_VALUES)."""
    out = {LEGACY_COLUMNS.get(k, k): v for k, v in row.items()}
    for k, vm in LEGACY_VALUES.items():
        if isinstance(out.get(k), str):
            out[k] = vm.get(out[k], out[k])
    return out


def read_rows(path: Path) -> list[dict]:
    """Rows of a sweep CSV (results / collected / docs/bench), old headers mapped."""
    with open(path, newline="") as fh:
        return [legacy_row(r) for r in csv.DictReader(fh)]


def _mean(xs):
    return sum(xs) / len(xs) if xs else 0.0


def _pct(xs, q):
    s = sorted(xs)
    if not s:
        return 0.0
    k = (len(s) - 1) * q
    f = int(k)
    c = min(f + 1, len(s) - 1)
    return s[f] + (s[c] - s[f]) * (k - f)


def _r(x, n=3):
    return "" if x is None or x == "" else round(float(x), n)


def physics_label(kind: str, motion: str, ncam: int, pool: int, granular: str) -> str:
    """rtf_matrix.csv `physics` (genesis_rigid / kinematic_numpy[+genesis_render] /
    genesis_fleet), extended for the variants that did not exist then. The labels keep their
    spelling (genesis_fleet_physical = the dynamic fleet): they key the comparison with
    docs/bench/rtf_matrix_2026-12-09.csv. `motion` "dynamic" | "kinematic" (old "physical" ok)."""
    dyn = LEGACY_MOTION.get(motion, motion) == "dynamic"
    if kind in ("dig", "tl"):
        if dyn:
            return "genesis_rigid"
        built = ncam or pool or granular != "t0"  # else no Genesis scene
        return "genesis_kinematic" if built else "kinematic_numpy"
    if kind == "fleet":
        return "genesis_fleet" + ("_physical" if dyn else "")
    if dyn:
        return "genesis_rigid_site"
    if ncam == 0 and pool == 0 and granular == "t0":
        return "kinematic_numpy"
    return "kinematic_numpy+genesis_render" if ncam else "kinematic_numpy+genesis"


def collect_row(r: Run, run_dir: Path) -> dict | None:
    monp = run_dir / "monitor.json"
    if not monp.exists():
        return None
    mon = json.loads(monp.read_text())
    ax = axes(r)
    o = argv_options(r.argv, r.script)
    cam = r.cam
    row = {k: "" for k in COLUMNS}
    row.update(
        run_id=r.id, cell_id=r.cell_id, prev_cell_id=r.prev_cell_id, group=r.group,
        priority=r.priority, run_kind=r.run_kind, scene=r.scene,
        ncam=0 if cam is None else cam.n,
        cameras="" if cam is None else _cameras(r.kind, cam.n),
        res="-" if cam is None else cam.res, render="-" if cam is None else cam.render,
        quality="-" if cam is None else cam.quality, device=ax["device"],
        camera_hz=20 if cam is None else cam.hz,
        sim_s_req=float(o["--seconds"]) * float(mon.get("seconds_scale", 1.0)),
        material=ax["material"], cell=ax["cell"], motion=ax["motion"],
        grains_req=ax["grains_req"], granular=ax["granular"], granular_opts=ax["granular_opts"],
        numba=ax["numba"], field=ax["field"], env=ax["env"], flags=ax["flags"],
        gpu_mem_base_mb=mon.get("gpu_mem_base_mb") or "",
        gpu_mem_peak_mb=mon.get("gpu_mem_peak_mb") or "",
        peak_rss_mb=mon.get("peak_rss_mb") or "", cpu_overlap=mon.get("cpu_overlap", ""),
        run_local=mon.get("run_local", ""), lock_wait_s=mon.get("lock_wait_s", ""),
        run_wall_s=mon.get("run_wall_s", ""), seconds_scale=mon.get("seconds_scale", 1.0),
        git_sha=mon.get("git_sha", ""), status=mon.get("status", ""),
        log_tail=mon.get("log_tail", ""),
        cmd=" ".join(f"{k}={v}" for k, v in sorted(r.env.items()))
        + (" " if r.env else "") + " ".join(
            a if a else "''" for a in [r.script] + scaled_argv(
                r.argv, float(mon.get("seconds_scale", 1.0))) + ["--out", f"OUT/{r.id}"]),
    )
    if mon.get("gpu_mem_base_mb") is not None and mon.get("gpu_mem_peak_mb") is not None:
        row["gpu_mem_delta_mb"] = mon["gpu_mem_peak_mb"] - mon["gpu_mem_base_mb"]
    rep_p = find_report(run_dir)
    if rep_p is None or mon.get("status") != "ok":
        row["physics"] = physics_label(r.kind, ax["motion"], row["ncam"], 0, ax["granular"])
        return row
    rep = json.loads(rep_p.read_text())
    with open(rep_p.parent / "log.csv") as fh:
        lg = list(csv.DictReader(fh))
    n = max(1, len(lg))
    ws = [float(x["wall_step_s"]) * 1000 for x in lg]
    sim_s, wall_s = float(rep["sim_s"]), float(rep["wall_s"])
    row.update(sim_s=_r(sim_s), loop_wall_s=_r(wall_s), rtf=_r(sim_s / wall_s),
               step_p50_ms=_r(_pct(ws, .5)), step_p99_ms=_r(_pct(ws, .99)),
               step_max_ms=_r(max(ws) if ws else 0.0), step_mean_ms=_r(_mean(ws)),
               overrun_pct=_r(100 * sum(x > OVERRUN_MS for x in ws) / n),
               build_s=_r(rep.get("build_s") or 0.0))
    for k in ("cell", "material", "field"):
        if rep.get(k) not in (None, ""):
            row[k] = rep[k] if k != "material" or ax["material"] != "soil_dry" else "soil_dry"
    mo = report_value(rep, "motion", "dynamics")  # `dynamics` in reports before contract 0.4.0
    if mo not in (None, ""):
        row["motion"] = LEGACY_MOTION.get(mo, mo)
    pool = report_value(rep, "grain_pool_size", "rock_pool")
    try:
        pool = int(pool)
    except (TypeError, ValueError):
        pool = 0
    row["grains"] = pool
    prov = rep.get("provenance") or {}
    if prov:
        row["commit"] = (prov.get("git_commit") or "") + ("-dirty" if prov.get("git_dirty") else "")

    def col(c):
        return _mean([float(x[c]) * 1000 for x in lg if x.get(c) not in (None, "")])

    t = rep.get("timing_s") or {}
    if r.kind in ("dig", "tl"):
        # pool time column: grains_s (rocks_s in logs written before contract 0.4.0)
        gcol = "rocks_s" if lg and "rocks_s" in lg[0] and "grains_s" not in lg[0] else "grains_s"
        row["phys_ms"] = _r(col("physics_s") + col("support_s") + col(gcol))
        row["terrain_ms"] = _r(col("terrain_s"))
        row["vis_ms"] = _r(col("vis_s"))
        row["render_ms"] = _r(col("render_s"))
        row["grains_ms"] = _r(col(gcol))
        if "granular_s" in (lg[0] if lg else {}):
            row["granular_ms"] = _r(col("granular_s"))
        gs = report_value(rep, "grain_stats", "rock_stats")
        row["grain_stats"] = json.dumps(gs, separators=(",", ":")) if gs is not None else ""
    elif r.kind == "site":
        # machine_s as in rtf_matrix_2026-12-09.csv (kinematic, no pool, so physics_s and grains_s
        # are 0 there). With the pool or --motion dynamic the scene step is timed in
        # physics_s and the pool overhead in grains_s; both are added (as dig's phys_ms holds
        # physics_s + support_s + grains_s). Kinematic particle mode steps the scene inside
        # granular_s (site_own_scene._granular_tick), so physics_s is not added there.
        phys = col("machine_s") + col("grains_s")
        if ax["granular"] == "t0" or ax["motion"] == "dynamic":
            phys += col("physics_s")
        row["phys_ms"] = _r(phys)
        row["terrain_ms"] = _r(col("terrain_s"))
        row["vis_ms"] = _r(col("vis_s"))
        row["render_ms"] = _r(col("render_s"))
        row["grains_ms"] = _r(col("grains_s"))
        row["granular_ms"] = _r(col("granular_s"))
        gp = rep.get("grain_pool") or {}
        row["grain_stats"] = json.dumps(gp.get("stats"), separators=(",", ":")) if gp else ""
    else:  # fleet: timing_s totals over the run
        row["phys_ms"] = _r(1000 * t.get("machines", 0.0) / n)
        row["terrain_ms"] = _r(1000 * t["terrain"] / n) if t.get("terrain") else ""
        row["vis_ms"] = _r(1000 * t.get("vis", 0.0) / n)
        row["render_ms"] = _r(1000 * t.get("render", 0.0) / n)
        row["grains_ms"] = _r(1000 * t["grains"] / n) if "grains" in t else ""
        row["granular_ms"] = _r(1000 * t["granular"] / n) if "granular" in t else ""
        gp = rep.get("grain_pool") or {}
        row["grain_stats"] = json.dumps(gp.get("stats"), separators=(",", ":")) if gp else ""
    if r.kind == "site":
        built = bool(row["ncam"]) or pool > 0 or ax["motion"] == "dynamic" \
            or ax["granular"] != "t0"
        row["physics"] = physics_label(r.kind, ax["motion"], row["ncam"],
                                       1 if built else 0, ax["granular"])
    else:
        row["physics"] = physics_label(r.kind, ax["motion"], row["ncam"], pool, ax["granular"])
    acol = ACTIVE_COL[r.kind]
    act = [float(x[acol]) for x in lg if x.get(acol) not in (None, "")]
    if act:
        row["active_mean"] = _r(_mean(act), 2)
        row["active_max"] = int(max(act))
        row["cap_hit_pct"] = _r(100 * sum(a >= pool for a in act) / len(act), 2) if pool > 0 else ""
    cp = rep.get("camera_post_s")
    row["post_ms_per_step"] = _r(1000 * cp / n) if cp is not None and row["ncam"] else ""
    rs = rep.get("render_stats") or {}
    if rs and cam is not None and cam.render.startswith("async"):
        row.update(worker_ms_mean=rs.get("worker_ms_mean", ""),
                   worker_ms_p99=rs.get("worker_ms_p99", ""),
                   latency_ms_mean=rs.get("latency_ms_mean", ""),
                   frames_delivered=rs.get("delivered", ""), frames_skipped=rs.get("skipped", ""),
                   frames_per_sim_s=_r(rs.get("delivered", 0) / sim_s, 2))
    return row


def write_csv(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=COLUMNS)
        w.writeheader()
        w.writerows(rows)


def _is_evidence(path: Path) -> bool:
    """A recorded CSV under docs/bench/ (evidence: never rewritten)."""
    try:
        path.resolve().relative_to((REPO / "docs" / "bench").resolve())
    except ValueError:
        return False
    return True


def append_csv(path: Path, row: dict) -> None:
    new = not path.exists()
    if not new:
        with open(path, newline="") as fh:
            rd = csv.DictReader(fh)
            old = None if rd.fieldnames == COLUMNS else [legacy_row(x) for x in rd]
        # written before a column was added (flags) or renamed: rewrite it once
        # with the current header, except a recorded CSV under docs/bench/ (evidence)
        if old is not None:
            if _is_evidence(path):
                raise SystemExit(f"{path}: recorded evidence with an older header is not "
                                 "rewritten; write to a new CSV")
            write_csv(path, [{k: x.get(k) or "" for k in COLUMNS} for x in old])
    with open(path, "a", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=COLUMNS)
        if new:
            w.writeheader()
        w.writerow(row)


def done_ids(results: Path) -> set[str]:
    if not results.exists():
        return set()
    last = {}
    rows = read_rows(results)
    for row in rows:
        last[row["run_id"]] = row["status"]
    return {k for k, v in last.items() if v == "ok"}


# ---------------------------------------------------------------------------------------------
# CLI


def _fmt_s(s: float) -> str:
    return f"{int(s // 3600)}h{int(s % 3600 // 60):02d}m"


def cmd_list(runs: list[Run], all_runs: list[Run], verbose: bool) -> None:
    by = {}
    for r in runs:
        by.setdefault((r.priority, r.group), []).append(r)
    print(f"{'priority':<12} {'group':<9} {'runs':>4} {'est':>7}")
    for (p, g), rs in sorted(by.items(), key=lambda kv: (PRIORITIES.index(kv[0][0]),
                                                          GROUP_ORDER.index(kv[0][1]))):
        print(f"{p:<12} {g:<9} {len(rs):>4} {_fmt_s(sum(r.est_s for r in rs)):>7}")
    for p in PRIORITIES:
        rs = [r for r in runs if r.priority == p]
        print(f"total {p}: {len(rs)} runs, est {_fmt_s(sum(r.est_s for r in rs))}")
    print(f"total: {len(runs)} runs (of {len(all_runs)}), est {_fmt_s(sum(r.est_s for r in runs))}")
    if verbose:
        for r in runs:
            env = " ".join(f"{k}={v}" for k, v in r.env.items())
            print(f"{r.id}\t{r.group}\t{r.priority}\t{r.run_kind}\t{r.est_s:.0f}s\t"
                  f"{env + ' ' if env else ''}{r.script} "
                  + " ".join(a if a else "''" for a in r.argv))


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)

    def filters(p):
        p.add_argument("--priority", default="",
                       choices=["", "required", "recommended", "optional", "all"],
                       help="default: required + recommended (the 221 runs); optional runs only "
                       "with optional / all or their group in --group")
        p.add_argument("--group", default="", help="comma list of groups (A-dig, B2, C5a, ...)")
        p.add_argument("--ids", default="", help="comma list of ids or fnmatch patterns")

    p_list = sub.add_parser("list")
    filters(p_list)
    p_list.add_argument("-v", "--verbose", action="store_true")
    p_val = sub.add_parser("validate")
    filters(p_val)
    p_val.add_argument("--python", default=DEFAULT_PYTHON)
    p_vi = sub.add_parser("_validate")  # in-process worker (run with the project venv)
    filters(p_vi)
    default_root = REPO / "outputs" / "rtf_remeasure"  # no date: resumable across midnight
    p_run = sub.add_parser("run")
    filters(p_run)
    p_run.add_argument("--out-root", type=Path, default=default_root)
    p_run.add_argument("--python", default=DEFAULT_PYTHON)
    p_run.add_argument("--gpu-run", default=DEFAULT_GPU_RUN,
                       help="wrapper that runs GPU jobs one at a time (default: $RTF_SWEEP_GPU_RUN, "
                       "else none: the run is started directly)")
    p_run.add_argument("--timeout", type=float, default=0.0,
                       help="per-run timeout after the lock (s); 0: max(600, 6 x estimate)")
    p_run.add_argument("--seconds-scale", type=float, default=1.0,
                       help="DEBUG / smoke only: multiply every --seconds (default 1.0)")
    p_run.add_argument("--no-validate", action="store_true")
    p_run.add_argument("--no-gpu-mem", action="store_true")
    p_run.add_argument("--no-cpu-monitor", action="store_true")
    p_run.add_argument("--dry-run", action="store_true", help="print the pending commands only")
    p_col = sub.add_parser("collect")
    filters(p_col)
    p_col.add_argument("--out-root", type=Path, default=default_root)
    p_col.add_argument("--csv", type=Path, default=None,
                       help="default OUT_ROOT/collected.csv")
    a = ap.parse_args(argv)

    all_runs = build_runs()
    runs = select(all_runs, a.priority, a.group, a.ids)
    hidden = {r.id for r in select(all_runs, "all", a.group, a.ids)} - {r.id for r in runs}  # --ids
    if hidden and a.ids and a.cmd in ("list", "validate", "run"):
        print(f"note: {len(hidden)} matching optional / other-priority runs not selected "
              f"(e.g. {min(hidden)}); add --priority optional or all")
    if a.cmd == "list":
        cmd_list(runs, all_runs, a.verbose)
        return 0
    if a.cmd == "_validate":
        errs = validate_inprocess(runs)
        # an exact id (no fnmatch pattern) that the filters did not select is an error, not a pass
        exact = [p.strip() for p in a.ids.split(",") if p.strip() and not set("*?[") & set(p)]
        got = {r.id for r in runs}
        errs += [(x, "not selected (unknown id or filtered out by --priority / --group)")
                 for x in exact if x not in got]
        for rid, msg in errs:
            print(f"INVALID\t{rid}\t{msg}")
        print(f"validated {len(runs)} runs, {len(errs)} invalid")
        return 1 if errs else 0
    if a.cmd == "validate":
        errs = validate_subprocess(a.python, [r.id for r in runs])
        for rid, msg in errs:
            print(f"INVALID {rid}: {msg}")
        print(f"validated {len(runs)} runs: {len(errs)} invalid")
        return 1 if errs else 0
    if a.cmd == "run":
        out_root = a.out_root.resolve()
        out_root.mkdir(parents=True, exist_ok=True)
        results = out_root / "results.csv"
        done = done_ids(results)
        pending = [r for r in runs if r.id not in done]
        print(f"{len(runs)} selected, {len(runs) - len(pending)} done, {len(pending)} pending, "
              f"est {_fmt_s(sum(r.est_s for r in pending) * a.seconds_scale)}"
              + (f" (seconds-scale {a.seconds_scale})" if a.seconds_scale != 1.0 else ""),
              flush=True)
        if a.dry_run:
            for r in pending:
                print(r.id, r.script, " ".join(scaled_argv(r.argv, a.seconds_scale)))
            return 0
        if pending and not a.no_validate:
            errs = validate_subprocess(a.python, [r.id for r in pending])
            if errs:
                for rid, msg in errs:
                    print(f"INVALID {rid}: {msg}")
                return 2
        sha = git_sha()
        t0 = time.monotonic()
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, _on_signal)
        for i, r in enumerate(pending, 1):
            try:
                mon = execute(r, out_root, a, sha)
            except Exception as e:  # noqa: BLE001 - record and go on
                mon = {"status": f"driver_error {type(e).__name__}", "lock_wait_s": "",
                       "run_wall_s": "", "log_tail": str(e)[:1500]}
                (out_root / r.id).mkdir(parents=True, exist_ok=True)
                (out_root / r.id / "monitor.json").write_text(json.dumps(mon, indent=1))
            try:
                row = collect_row(r, out_root / r.id)
            except Exception as e:  # noqa: BLE001 - e.g. a truncated log.csv
                mon["status"] = f"collect_error {type(e).__name__}"
                (out_root / r.id / "monitor.json").write_text(json.dumps(
                    {**mon, "log_tail": f"{e} | {mon.get('log_tail', '')}"[:1500]}, indent=1))
                row = collect_row(r, out_root / r.id)  # status != ok: no metrics read
            append_csv(results, row)
            print(f"[{i}/{len(pending)}] {mon['status']:<8} {r.id} rtf={row.get('rtf', '')} "
                  f"lock={mon['lock_wait_s']}s run={mon['run_wall_s']}s "
                  f"elapsed={_fmt_s(time.monotonic() - t0)}", flush=True)
        print("SWEEP_DONE", flush=True)
        return 0
    if a.cmd == "collect":
        out_root = a.out_root.resolve()
        if a.priority == "":  # every finished run, optional included (only those with a monitor)
            runs = select(all_runs, "all", a.group, a.ids)
        rows = [row for r in runs if (row := collect_row(r, out_root / r.id)) is not None]
        path = a.csv or out_root / "collected.csv"
        write_csv(path, rows)
        ok = sum(1 for x in rows if x["status"] == "ok")
        print(f"collected {len(rows)} runs ({ok} ok) -> {path}")
        sel = {r.id for r in runs}
        left = [r.id for r in all_runs
                if r.id not in sel and (out_root / r.id / "monitor.json").exists()]
        if left:
            print(f"note: {len(left)} finished runs in {out_root} not selected by the filters "
                  f"(e.g. {left[0]}); use collect without --priority / --group / --ids for all")
        return 0
    return 2


if __name__ == "__main__":
    sys.exit(main())
