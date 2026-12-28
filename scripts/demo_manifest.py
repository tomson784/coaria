"""The demo video manifest (configs/demos/manifest.toml): cells, support rules, milestones.

A cell is one recording: a scene (demo script), a machine, a soil method, a render quality,
whether the forward-facing robot ego camera is among the cameras and the motion model
("" = the scene's default, matched against report["motion"] (older runs: report["dynamics"]),
missing = the default). This module expands the manifest into
cells, finds the newest existing run of each cell under the gallery root (from report.json, the
same classification as the coverage tables), and says whether that run is up to date: a run is
out of date when its code lacks a milestone that affects the cell, or when the cell's command
line changed since (runs that recorded their arguments only). Standard library only.
"""
from __future__ import annotations

import datetime as dt
import json
import sys
import tomllib
from dataclasses import dataclass, field
from functools import cache
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]

# Old and new spellings of a renamed flag count as the same argument (status()). This
# checkout's src/ goes first so an unrelated installed `coaria` without cli_compat is not used.
if str(REPO / "src") not in sys.path:
    sys.path.insert(0, str(REPO / "src"))
from coaria.cli_compat import canonical_argv, script_renamed_flags
from coaria.core.naming import LEGACY_MOTION, renamed_fields, take_renamed

MANIFEST = REPO / "configs" / "demos" / "manifest.toml"

_MISSING = object()


def report_value(r: dict, new: str, *old: str, default=None):
    """Value of report.json key `new`, else of the first old spelling present (reports
    recorded before a rename in contract 0.4.0: e.g. `grain_pool_size` / `rock_pool`), else
    `default`. A key that is present with the value None counts as present."""
    for k in (new, *old):
        v = r.get(k, _MISSING) if isinstance(r, dict) else _MISSING
        if v is not _MISSING:
            return v
    return default


@cache
def load(path: Path = MANIFEST) -> dict:
    with open(path, "rb") as f:
        return normalize(tomllib.load(f))


def _motion_names(v):
    """Old motion model names in a value or a list of them mapped to the new ones."""
    if isinstance(v, list):
        return [LEGACY_MOTION.get(x, x) if isinstance(x, str) else x for x in v]
    return LEGACY_MOTION.get(v, v) if isinstance(v, str) else v


def normalize(m: dict) -> dict:
    """The manifest with the keys renamed in contract 0.4.0 in their new spelling: [dynamics.<old
    name>] -> [motion.<new name>] (id_suffix = the old name, args canonical),
    [[unsupported_dynamics]] -> [[unsupported_motion]], `dynamics` -> `motion` in [scripts.*],
    [[matrix]] and [[cell]] (old values mapped). Old and new spelling of the same key = error."""
    w = "demo manifest"
    m = take_renamed(m, "motion", "dynamics", w)
    if "motion" in m:
        mo = {}
        for k, v in m["motion"].items():
            v = dict(v)
            v.setdefault("id_suffix", k)
            # global table: a [motion] entry is appended to every scene's argv; status()
            # canonicalises the whole argv again with the cell script's table
            v["args"] = canonical_argv(list(v.get("args", [])))
            mo[LEGACY_MOTION.get(k, k)] = v
        m["motion"] = mo
    m = take_renamed(m, "unsupported_motion", "unsupported_dynamics", w)

    def fix(d: dict, where: str) -> dict:
        d = take_renamed(d, "motion", "dynamics", where)
        if "motion" in d:
            d["motion"] = _motion_names(d["motion"])
        return d
    if "unsupported_motion" in m:
        m["unsupported_motion"] = [fix(r, f"{w} [[unsupported_motion]]")
                                   for r in m["unsupported_motion"]]
    if "scripts" in m:
        m["scripts"] = {k: fix(v, f"{w} [scripts.{k}]") for k, v in m["scripts"].items()}
    for key in ("matrix", "cell"):
        if key in m:
            m[key] = [fix(x, f"{w} [[{key}]]") for x in m[key]]
    return m


def _names(spec: list[str] | None, universe: list[str], m: dict) -> list[str]:
    """Expand "@group" and "*" against `universe`; None (key missing) means everything."""
    if spec is None:
        return list(universe)
    out: list[str] = []
    for s in spec:
        if s == "*":
            out += universe
        elif s.startswith("@"):
            out += m["groups"][s[1:]]
        else:
            out.append(s)
    return out


def machines(m: dict | None = None) -> list[tuple[str, str]]:
    m = m or load()
    return [(k, v["label"]) for k, v in m["machines"].items()]


def methods(m: dict | None = None) -> list[tuple[str, str]]:
    m = m or load()
    return [(k, v["label"]) for k, v in m["methods"].items()]


def scene_of(machine: str, m: dict | None = None) -> str:
    m = m or load()
    return m["machines"][machine]["script"]


DEFAULT_MOTION = "dynamic"  # what the demo scripts use without --motion


def scene_motion(scene: str, m: dict | None = None) -> str:
    """The motion model of the scene's plain cells ([scripts.<scene>].motion)."""
    m = m or load()
    return m["scripts"][scene].get("motion", "dynamic")


def motions(m: dict | None = None) -> list[tuple[str, str]]:
    """(motion model, label) of the manifest's [motion] table."""
    m = m or load()
    return [(k, v["label"]) for k, v in m.get("motion", {}).items()]


def motion_unsupported(machine: str, motion: str, m: dict | None = None,
                       scene: str | None = None, method: str | None = None) -> str | None:
    """Why the motion model `motion` is not offered for `machine` (in its scene or `scene`;
    with `method`, for that soil method), else None. The scene's default is always offered. A
    rule with `methods` covers only those methods (motion model x particles); it
    does not apply when no method is given."""
    m = m or load()
    motion = LEGACY_MOTION.get(motion, motion)
    if motion == scene_motion(scene or scene_of(machine, m), m):
        return None
    for rule in m.get("unsupported_motion", []):
        if machine not in _names(rule["machines"], [], m) or motion not in rule["motion"]:
            continue
        if "methods" in rule and (method is None or method not in _names(
                rule["methods"], list(m["methods"]), m)):
            continue
        return rule["reason"]
    return None


def report_motion(r: dict, m: dict | None = None) -> str:
    """The motion model of a run: report["motion"], else report["dynamics"] (runs recorded
    before contract 0.4.0; "physical" = "dynamic"), else its scene's default (older runs
    have neither key)."""
    d = report_value(r, "motion", "dynamics")
    if isinstance(d, str) and d:
        return LEGACY_MOTION.get(d, d)
    return scene_motion(scene_of_report(r), m)


# old names; tests and helpers import them
scene_dynamics = scene_motion
dynamics = motions
dynamics_unsupported = motion_unsupported
report_dynamics = report_motion


def unsupported(machine: str, method: str, m: dict | None = None,
                scene: str | None = None) -> str | None:
    """Why `method` is not offered for `machine` (in its own scene or `scene`), else None.

    Methods that are not soil methods (quality names, "ego") are always offered.
    """
    m = m or load()
    if method not in m["methods"]:
        return None
    for rule in m.get("unsupported", []):
        if machine in _names(rule["machines"], [], m) and method in _names(
                rule["methods"], list(m["methods"]), m):
            return rule["reason"]
    if _method_args(m, machine, method, scene or scene_of(machine, m)) is None:
        return f"{method} は {scene or scene_of(machine, m)} の場面にない"
    return None


def quality_unsupported(machine: str, method: str, quality: str, m: dict | None = None
                        ) -> str | None:
    """Why this machine and method cannot be recorded with the render setting `quality`, or None.
    The cell stays, with the videos there are of it."""
    m = m or load()
    for rule in m.get("unsupported_quality", []):
        if quality in rule["qualities"] and machine in _names(rule["machines"], [], m) \
                and method in _names(rule["methods"], list(m["methods"]), m):
            return rule["reason"]
    return None


@renamed_fields(dynamics=("motion", LEGACY_MOTION))  # old field name
@dataclass(frozen=True)
class Cell:
    id: str
    scene: str
    machine: str
    method: str
    quality: str
    ego: bool
    argv: tuple[str, ...]           # script path and its arguments, without --out
    match: tuple[tuple[str, object], ...] = field(default=())  # report.json fields to equal
    material: str = ""              # [materials] key; "" = the scene's own material
    variant: str = ""               # [variants] key (field, camera randomization, ...); "" none
    motion: str = ""                # [motion] key other than the scene's default; "" default

    @property
    def key(self) -> tuple[str, str, str, str]:
        return (self.scene, self.machine, self.method, self.quality)


def _method_args(m: dict, machine: str, method: str, scene: str) -> list[str] | None:
    """The method's arguments for this machine: its own entry under `machines`, else the
    scene's; None when the method has neither (not offered)."""
    spec = m["methods"][method]
    own = (spec.get("machines") or {}).get(machine)
    return own if own is not None else spec.get(scene)


def _default_method(machine: str, scene: str, m: dict) -> str:
    return "pool" if unsupported(machine, "pool", m, scene) is None else "t0"


def _cell(m: dict, scene: str, machine: str, method: str, quality: str, ego: bool,
          cid: str | None = None, material: str = "", variant: str = "",
          motion: str = "") -> Cell:
    sc = m["scripts"][scene]
    mvars = {"machine": machine, **{k: v for k, v in m["machines"][machine].items()
                                    if isinstance(v, str)}}
    argv = [a.format(**mvars) for a in sc["argv"]]
    match = dict(sc.get("match") or {})
    if material:
        mat = m["materials"][material]
        if "--material" in argv:  # keep the scene's argument order, change only the value
            argv[argv.index("--material") + 1] = mat["material"]
        else:
            argv += ["--material", mat["material"]]
        argv += mat.get("args", [])
        match.update({"material": mat["material"], "_dry": bool(mat.get("dry", False))})
    if variant:
        v = m["variants"][variant]
        argv += v.get("args", [])
        match.update(v.get("match", {}))
    if motion == scene_motion(scene, m):
        motion = ""  # the plain cell
    suffix = ""
    argv += m["motion"][motion or scene_motion(scene, m)]["args"]  # always named
    if motion:
        suffix = m["motion"][motion].get("id_suffix", motion)  # ids keep "physical"
    margs = _method_args(m, machine, method, scene)
    argv += [a.format(**mvars) for a in margs] + m["qualities"][quality]
    argv += ["--cameras", sc["ego_cameras"] if ego else sc["cameras"]]
    cid = cid or ((f"{scene}_" if scene != scene_of(machine, m) else "")
                  + f"{machine}_{method}" + (f"_{material}" if material else "")
                  + (f"_{variant}" if variant else "") + (f"_{suffix}" if suffix else "")
                  + f"_{quality}" + ("_ego" if ego else ""))
    return Cell(cid, scene, machine, method, quality, ego, tuple(argv),
                tuple(sorted(match.items())), material, variant, motion)


def material_unsupported(machine: str, method: str, material: str, m: dict | None = None
                         ) -> str | None:
    """Why `material` is not recorded for this machine and method, or None."""
    m = m or load()
    mat = m["materials"][material]
    scene = scene_of(machine, m)
    if not m["scripts"][scene].get("materials", True):
        return f"{scene} の場面は材料を選べない（{m['scripts'][scene].get('material', '')} 固定）"
    if "methods" in mat and method not in mat["methods"]:
        return mat.get("reason", f"{material} は {method} にない")
    return None


@cache
def cells(path: Path = MANIFEST) -> tuple[Cell, ...]:
    """Every cell of the manifest, matrices expanded, unsupported pairs dropped."""
    m = load(path)
    out: dict[str, Cell] = {}
    allm = list(m["machines"])
    for mx in m.get("matrix", []):
        for machine in _names(mx["machines"], allm, m):
            scene = mx.get("scene") or scene_of(machine, m)
            for method in _names(mx["methods"], list(m["methods"]), m):
                if method == "default":
                    method = _default_method(machine, scene, m)
                if unsupported(machine, method, m, scene):
                    continue
                for mat in mx.get("materials", [""]):
                    if mat and (mat == m["scripts"][scene].get("material")
                                or material_unsupported(machine, method, mat, m)):
                        continue  # the scene's own material is the plain cell
                    for var in mx.get("variants", [""]):
                        if var and machine not in _names(
                                m["variants"][var].get("machines"), [machine], m):
                            continue
                        for mo in _motions_of_matrix(mx, scene, m):
                            if mo and motion_unsupported(machine, mo, m, scene, method):
                                continue
                            for q in mx["qualities"]:
                                c = _cell(m, scene, machine, method, q, bool(mx.get("ego")),
                                          material=mat, variant=var, motion=mo)
                                out.setdefault(c.id, c)
    for c in m.get("cell", []):
        scene = c.get("scene") or scene_of(c["machine"], m)
        if unsupported(c["machine"], c["method"], m, scene):
            raise ValueError(f"cell {c['id']}: {c['method']} is not offered for {c['machine']}")
        if c.get("motion") and motion_unsupported(c["machine"], c["motion"], m, scene,
                                                  c["method"]):
            raise ValueError(f"cell {c['id']}: {c['motion']} is not offered for {c['machine']}")
        out[c["id"]] = _cell(m, scene, c["machine"], c["method"], c.get("quality", "fast"),
                             bool(c.get("ego")), c["id"], c.get("material", ""),
                             c.get("variant", ""), c.get("motion", ""))
    return tuple(out.values())


def _motions_of_matrix(mx: dict, scene: str, m: dict) -> list[str]:
    """A matrix's `motion` list for this scene: "" = the default (key missing), "other" =
    every motion model but the scene's default, a name = itself."""
    out: list[str] = []
    for d in mx.get("motion", [""]):
        if d == "other":
            out += [k for k in m.get("motion", {}) if k != scene_motion(scene, m)]
        else:
            out.append(d)
    return out


# ---------------------------------------------------------------- existing runs


# scenes a run report names in its "scene" key (scripts/run_*.py)
REPORT_SCENES = ("dig", "truck_loading", "site", "fleet")


def scene_of_report(r: dict) -> str:
    """The demo scene of a run: report["scene"] (written by the run scripts), else, for runs
    recorded before that key, by key presence ("models" fleet, "truck" truck_loading,
    "machine" site, else dig). An unknown "scene" value also falls back to key presence: e.g.
    viz_lidar writes the machine name there. viz_lidar --scene truck_loading writes
    "truck_loading", a known value, so such a run counts as truck_loading."""
    s = r.get("scene")
    if isinstance(s, str) and s in REPORT_SCENES:
        return s
    if "models" in r:
        return "fleet"
    if "truck" in r:
        return "truck_loading"
    if "machine" in r:
        return "site"
    return "dig"


def run_matches(cell: Cell, r: dict, classify) -> bool:
    """Does the report `r` (classified by video_coverage.classify) record this cell?"""
    machine, method, quality, ego = classify(r)
    if (scene_of_report(r), machine, method, quality) != cell.key:
        return False
    if cell.ego and not ego:
        return False
    if report_motion(r) != (cell.motion or scene_motion(cell.scene)):
        return False
    if "cell" not in dict(cell.match):
        # a cell without a T0 cell variant is the scene's default grid: a run on another grid,
        # or one given --cell at all (the "cell" matrix, its own table), is not it. Runs
        # without the key (before --cell) are.
        if "--cell" in (recorded_argv(r) or []):
            return False
        d = scene_cell(cell.scene)
        if (d is not None and isinstance(r.get("cell"), (int, float))
                and abs(r["cell"] - d) > 1e-9):
            return False
    r = {**r, "_dry": is_dry(r)}
    return all(r.get(k, MATCH_DEFAULTS.get(k)) == v for k, v in cell.match)


def scene_cell(scene: str, m: dict | None = None) -> float | None:
    """The scene's default T0 heightfield cell ([scripts.<scene>].cell), None if not given."""
    m = m or load()
    return m["scripts"][scene].get("cell")


# value of a match field when a report does not have it (older runners)
MATCH_DEFAULTS = {"field": "pit", "randomize_camera": False, "telemetry": False,
                  "plant": "field"}


def is_dry(r: dict) -> bool:
    """Soil recorded without the grain bonds (`--grain-cohesion 0`): run_dig writes the applied
    bonds as a dict, run_fleet the factor."""
    if r.get("material") != "soil":
        return False
    g = r.get("grain_cohesion")
    if isinstance(g, dict):
        return not (g.get("cohesion_pa") or g.get("viscous_damping"))
    return isinstance(g, (int, float)) and g == 0


def _without_motion(argv: list[str]) -> list[str]:
    """`argv` without --motion: older runs do not name the scene's own motion model, and
    `run_matches` compares it by the report."""
    if "--motion" not in argv:
        return argv
    i = argv.index("--motion")
    return argv[:i] + argv[i + 2:]


def recorded_argv(r: dict) -> list[str] | None:
    """The arguments of a run (no script path, no --out / --tag), when report.json has them."""
    p = r.get("provenance") if isinstance(r.get("provenance"), dict) else {}
    a = p.get("argv")
    if not isinstance(a, list):
        return None
    out, skip = [], False
    for x in a:
        if skip:
            skip = False
            continue
        if x in ("--out", "--tag"):
            skip = True
            continue
        out.append(x)
    return out


@dataclass
class Status:
    cell: Cell
    run: Path | None                 # newest matching run
    state: str                       # "missing" | "stale" | "ok"
    reasons: list[str]
    when: dt.datetime | None = None
    commit: str | None = None
    wall_s: float | None = None
    report: dict | None = None        # the run's report.json (for scripts/demo_checks.py)


def milestones(m: dict | None = None) -> list[dict]:
    m = m or load()
    return list(m.get("milestone", []))


def affects(ms: dict, cell: Cell, m: dict | None = None) -> bool:
    m = m or load()
    a = ms.get("affects") or {}
    return (cell.machine in _names(a.get("machines"), [cell.machine], m)
            and cell.method in _names(a.get("methods"), [cell.method], m)
            and cell.quality in _names(a.get("qualities"), [cell.quality], m)
            and cell.scene in _names(a.get("scenes"), [cell.scene], m))


def find_runs(root: Path) -> list[tuple[Path, dict]]:
    out = []
    for rep in sorted(root.rglob("report.json")):
        if ".thumbs" in rep.parts or not any(rep.parent.glob("*.mp4")):
            continue
        try:
            out.append((rep.parent, json.loads(rep.read_text())))
        except (OSError, ValueError):
            continue
    return out


def status(root: Path, classify, provenance, contains, only: list[Cell] | None = None
           ) -> list[Status]:
    """Status of every cell against the runs under `root`.

    classify: video_coverage.classify; provenance(run) / contains(prov, date): from
    scripts/video_milestones.py (passed in so this module stays free of git calls).
    """
    runs = find_runs(root)
    out = []
    for c in only or cells():
        hits = [(provenance(p), p, r) for p, r in runs if run_matches(c, r, classify)]
        if not hits:
            out.append(Status(c, None, "missing", ["未撮影"]))
            continue
        prov, run, r = max(hits, key=lambda h: h[0]["time"])
        reasons = []
        commit = prov.get("commit")
        reasons += [f"{ms['id']} 未反映" for ms in milestones()
                    if affects(ms, c) and not contains(prov, ms["date"])]
        a = recorded_argv(r)
        tbl = script_renamed_flags(c.argv[0]) if c.argv else None
        if a is not None and _without_motion(canonical_argv(a, tbl)) \
                != _without_motion(canonical_argv(list(c.argv[1:]), tbl)):
            reasons.append("引数が変わった")
        out.append(Status(c, run, "stale" if reasons else "ok", reasons, prov["time"], commit,
                          r.get("wall_s"), r))
    return out
