"""Machine packages: a machine brought in from outside the source tree.

A machine package is a directory with the machine's URDF (and meshes, if any) and a
`coaria_machine.toml` manifest that tells COARIA what the machine is (its kind), which URDF
joints play which role, where the tool's cutting edge is, where the cameras / LiDARs sit and
so on. The file format is documented in docs/extending/machine_package_format.md; the
tutorial is docs/extending/tutorial_own_machine.md; a complete sample is
examples/machine_package/sample_excavator.

Discovery (`packages`):

- `$COARIA_MACHINE_PATH` (`ENV_VAR`): colon-separated entries, each a package directory (it
  holds `coaria_machine.toml`), a directory whose sub-directories are packages, or a manifest
  file itself;
- `add_machine_file(path)` (the scripts' `--machine-file`): puts one manifest (or package
  directory) in front of that variable, in this process and in every process it starts (the
  render worker and the other child processes inherit the environment).

Every manifest key is checked (unknown keys, types, units in range, roles of the kind, files
present); an error names the file and the key. A package whose name is a built-in model
(`cad_*`), a local model (`local_*`) or the name of another package is an error. Names: lower-case letters, digits and `_`, starting with a letter.

Kinds (`KINDS`): excavator, dozer, wheel loader and dump truck reuse the machine model of that
kind (motion models, tool contact, drives); `custom` (format 2) is a machine with its
own mechanism: driven joints with free role names, each with a drive mode (`DRIVE_MODES`:
position, velocity, torque) and an effort limit, a locomotion type (`LOCOMOTION`: tracks,
wheels, articulated, none) and an optional tool. Excavators, dozers, dump trucks and custom
machines are site machines (`SITE_KINDS`, `coaria.robots.site_machines`); wheel loaders are
`coaria.robots.wheel_loader.WheelLoaderSpec`.

Formats (`FORMATS`): 1 (the four kinds) and 2 (format 1 plus kind `custom`). A format-1
manifest reads the same under format 2.

Pure Python (stdlib `tomllib`), no NumPy / simulator / ROS imports: the ROS-free config
checks and the suite loader can ask for package names without the simulator.
"""
from __future__ import annotations

import math
import os
import re
import tomllib
from dataclasses import dataclass, field
from pathlib import Path

from coaria.core.actuator_table import actuators_from_table
from coaria.core.joint_response import DEFAULT_KEY, TRAVEL, ActuatorConfig, actuator_config

ENV_VAR = "COARIA_MACHINE_PATH"
MANIFEST = "coaria_machine.toml"
FORMAT = 2  # the newest format
FORMATS = (1, 2)
# kinds a package may have (a built-in kind's machine model is reused; custom: its own mechanism)
KINDS = ("excavator", "dozer", "wheel_loader", "dump_truck", "custom")
CUSTOM = "custom"
# kinds of the site scene (`run_site.py`, SiteMachineSpec); crawlers: the roller model of the
# dynamic variant (custom: rollers under the base for every locomotion type)
SITE_KINDS = ("excavator", "dozer", "dump_truck", "custom")
CRAWLER_KINDS = ("excavator", "dozer", "custom")
# custom kind: per-joint drive modes and locomotion types
DRIVE_MODES = ("position", "velocity", "torque")
LOCOMOTION = ("tracks", "wheels", "articulated", "none")
# work-joint roles per kind (keys of [joints] / [joint_speed]), as the built-in machines
# (custom: free role names, `[joints.<role>]` tables)
ROLES = {"excavator": ("swing", "boom", "arm", "bucket"), "dozer": ("lift", "tilt"),
         "wheel_loader": ("steer", "boom", "bucket"), "dump_truck": ("vessel",)}
# [joints] wheels: how many (wheel loader: rear left, rear right, front left, front right;
# dump truck: two per axle of [bed] axles_x, left then right)
WL_WHEELS = 4
TOOL_MODES = ("attitude", "drive", "push")
_NAME = re.compile(r"[a-z][a-z0-9_]*")
_RESERVED_PREFIXES = ("cad_", "local_")


class PackageError(ValueError):
    """A machine package that cannot be used (message names the file and the key)."""


@dataclass(frozen=True)
class MachinePackage:
    """One validated `coaria_machine.toml`. Paths are absolute. Numbers in SI units (m, rad,
    rad/s, m/s, N m, kg); xz points are in the normalised link frame of the tool link (origin
    at the link's joint, axes = the machine axes at the zero pose: x forward, z up)."""

    name: str
    kind: str
    dir: Path
    manifest: Path
    urdf: Path
    note: str = ""
    model: dict = field(default_factory=dict)  # CadModel keyword arguments ([model])
    joints: dict = field(default_factory=dict)  # role -> URDF joint name
    joint_speed: dict = field(default_factory=dict)  # role -> rad/s
    travel: dict = field(default_factory=dict)  # track_length, track_gauge, max_speed, ...
    body_link: str | None = None  # excavator: upper structure link (swings)
    tool: dict = field(default_factory=dict)  # [tool]
    cameras: dict = field(default_factory=dict)  # name -> CameraMount dict
    lidars: dict = field(default_factory=dict)  # name -> LidarMount dict
    dynamic: dict | None = None  # [dynamic]: CrawlerParams keyword arguments
    demo: dict = field(default_factory=dict)  # [demo]
    converter: str = ""  # "<absolute path>.py:<factory>" or ""
    suites: tuple = ()  # absolute paths of the package's sensor suites
    granular: bool = True  # particle scenes offered (granular != t0)
    wheels: tuple = ()  # wheel loader / dump truck: wheel joints ([joints] wheels)
    bed: dict | None = None  # dump truck: [bed] (DumpTruckSpec fields, the vessel link)
    format: int = 1
    # custom kind: role -> {"mode", "effort", "positive"} and [locomotion]
    drive: dict = field(default_factory=dict)
    locomotion: dict = field(default_factory=dict)
    # [actuators]: response to the commands; None: none is given
    actuators: ActuatorConfig | None = None

    def drive_mode(self, role: str) -> str:
        """Drive mode of a role's joint ("velocity" for every built-in kind)."""
        return self.drive.get(role, {}).get("mode", "velocity")

    def suite_ids(self) -> dict:
        """suite file stem -> path (the id a bridge's --sensor-suite may name)."""
        return {p.stem: p for p in self.suites}


# ------------------------------------------------------------------------------ reader
class _T:
    """Strict reader of one TOML table: every key must be read (`done`)."""

    def __init__(self, d: object, src: Path, path: str) -> None:
        if not isinstance(d, dict):
            raise PackageError(f"{src}: [{path}] must be a table")
        self.d, self.src, self.path, self.used = d, src, path, set()

    def where(self, key: str) -> str:
        return f"{self.src}: {self.path + '.' if self.path else ''}{key}"

    def has(self, key: str) -> bool:
        return key in self.d

    def raw(self, key: str, default=None):
        self.used.add(key)
        return self.d.get(key, default)

    def str(self, key: str, default: str | None = None, required: bool = False) -> str | None:
        if key not in self.d:
            if required:
                raise PackageError(f"{self.where(key)} is required")
            return default
        v = self.raw(key)
        if not isinstance(v, str) or not v:
            raise PackageError(f"{self.where(key)} must be a non-empty string (got {v!r})")
        return v

    def num(self, key: str, default: float | None = None, required: bool = False,
            lo: float | None = None, hi: float | None = None, positive: bool = False
            ) -> float | None:
        if key not in self.d:
            if required:
                raise PackageError(f"{self.where(key)} is required")
            return default
        return _num(self.raw(key), self.where(key), lo, hi, positive)

    def int(self, key: str, default: int, lo: int = 1) -> int:
        if key not in self.d:
            return default
        v = self.raw(key)
        if isinstance(v, bool) or not isinstance(v, int) or v < lo:
            raise PackageError(f"{self.where(key)} must be an integer >= {lo} (got {v!r})")
        return v

    def bool(self, key: str, default: bool) -> bool:
        if key not in self.d:
            return default
        v = self.raw(key)
        if not isinstance(v, bool):
            raise PackageError(f"{self.where(key)} must be true or false (got {v!r})")
        return v

    def vec(self, key: str, n: int, default=None, required: bool = False):
        if key not in self.d:
            if required:
                raise PackageError(f"{self.where(key)} is required ({n} numbers)")
            return default
        return _vec(self.raw(key), n, self.where(key))

    def strs(self, key: str) -> tuple:
        v = self.raw(key, [])
        if not isinstance(v, list) or not all(isinstance(x, str) and x for x in v):
            raise PackageError(f"{self.where(key)} must be a list of strings (got {v!r})")
        return tuple(v)

    def table(self, key: str, required: bool = False) -> _T | None:
        if key not in self.d:
            if required:
                raise PackageError(f"{self.src}: [{self.path + '.' if self.path else ''}{key}] "
                                   "is required")
            return None
        return _T(self.raw(key), self.src, f"{self.path}.{key}" if self.path else key)

    def done(self) -> None:
        extra = sorted(set(self.d) - self.used)
        if extra:
            where = f"[{self.path}]" if self.path else "the top level"
            raise PackageError(f"{self.src}: unknown key(s) {extra} in {where} "
                               "(see docs/extending/machine_package_format.md)")


def _num(v, where: str, lo=None, hi=None, positive=False) -> float:
    if isinstance(v, bool) or not isinstance(v, int | float) or not math.isfinite(v):
        raise PackageError(f"{where} must be a finite number (got {v!r})")
    v = float(v)
    if positive and not v > 0:
        raise PackageError(f"{where} must be > 0 (got {v!r})")
    if (lo is not None and v < lo) or (hi is not None and v > hi):
        raise PackageError(f"{where} must be in [{lo}, {hi}] (got {v!r})")
    return v


def _vec(v, n: int, where: str) -> tuple:
    if not isinstance(v, list) or len(v) != n:
        raise PackageError(f"{where} must be a list of {n} numbers (got {v!r})")
    return tuple(_num(x, where) for x in v)


def _points(v, where: str) -> tuple:
    if not isinstance(v, list):
        raise PackageError(f"{where} must be a list of [x, z] points (got {v!r})")
    return tuple(_vec(p, 2, where) for p in v)


def _rel_file(t: _T, key: str, base: Path, value: str | None = None, suffix: str = "") -> Path:
    rel = value if value is not None else t.str(key, required=True)
    if Path(rel).is_absolute():
        raise PackageError(f"{t.where(key)} must be relative to the package directory "
                           f"(got {rel!r})")
    p = (base / rel).resolve()
    if not p.is_file():
        raise PackageError(f"{t.where(key)}: file {p} not found")
    if suffix and p.suffix != suffix:
        raise PackageError(f"{t.where(key)}: expected a {suffix} file (got {rel!r})")
    return p


# ------------------------------------------------------------------------------ sections
def _model(t: _T | None) -> dict:
    """[model]: coaria.robots.cad_models.CadModel fields (preparation of the URDF)."""
    if t is None:
        return {}
    out: dict = {}
    if t.has("root_origin"):
        out["root_origin"] = t.vec("root_origin", 3)
    for key in ("flip", "no_collision"):
        if t.has(key):
            out[key] = t.strs(key)
    lim = t.table("limits")
    if lim is not None:
        out["limits"] = {}
        for j in list(lim.d):
            lo, hi = lim.vec(j, 2)
            if not lo < hi:
                raise PackageError(f"{lim.where(j)}: lower must be below upper (got {lo}, {hi})")
            out["limits"][j] = (lo, hi)
        lim.done()
    wh = t.table("wheels")
    if wh is not None:
        out["wheels"] = {}
        for lk in list(wh.d):
            r, w = wh.vec(lk, 2)
            if not (r > 0 and w > 0):
                raise PackageError(f"{wh.where(lk)}: [radius, width] must be > 0")
            out["wheels"][lk] = (r, w)
        wh.done()
    col = t.table("colors")
    if col is not None:
        out["colors"] = {lk: _rgba(col, lk) for lk in list(col.d)}
        col.done()
    if t.has("visual_faces"):
        frac, lo, hi = t.vec("visual_faces", 3)
        if not (0 < frac <= 1 and 1 <= lo <= hi):
            raise PackageError(f"{t.where('visual_faces')}: [fraction (0, 1], min, max] with "
                               "1 <= min <= max")
        out["visual_faces"] = (frac, int(lo), int(hi))
    if t.has("collision_faces"):
        out["collision_faces"] = t.int("collision_faces", 1500, lo=4)
    links = t.raw("linkages", [])
    if not isinstance(links, list):
        raise PackageError(f"{t.where('linkages')} must be an array of tables [[model.linkages]]")
    lks = []
    for i, d in enumerate(links):
        lt = _T(d, t.src, f"model.linkages[{i}]")
        lks.append({"barrel": lt.str("barrel", required=True), "rod": lt.str("rod", required=True),
                    "attach_link": lt.str("attach_link"), "tip": lt.vec("tip", 3)})
        lt.done()
    if lks:
        out["linkages"] = lks
    paints = t.raw("paint", [])
    if not isinstance(paints, list):
        raise PackageError(f"{t.where('paint')} must be an array of tables [[model.paint]]")
    ps = []
    for i, d in enumerate(paints):
        pt = _T(d, t.src, f"model.paint[{i}]")
        bodies = pt.raw("bodies")
        if not isinstance(bodies, list) or not bodies:
            raise PackageError(f"{pt.where('bodies')} must be a list of [[lo x, y, z], "
                               "[hi x, y, z]] boxes")
        bx = tuple((_vec(b[0], 3, pt.where("bodies")), _vec(b[1], 3, pt.where("bodies")))
                   if isinstance(b, list) and len(b) == 2 else
                   _vec(b, 2, pt.where("bodies")) for b in bodies)
        ps.append({"link": pt.str("link", required=True), "rgba": _rgba(pt, "rgba"),
                   "bodies": bx, "label": pt.str("label", "")})
        pt.done()
    if ps:
        out["paint"] = ps
    t.done()
    return out


def _rgba(t: _T, key: str) -> str:
    v = t.raw(key)
    parts = v.split() if isinstance(v, str) else []
    try:
        ok = len(parts) == 4 and all(0.0 <= float(x) <= 1.0 for x in parts)
    except ValueError:
        ok = False
    if not ok:
        raise PackageError(f"{t.where(key)} must be \"r g b a\" with values in [0, 1] "
                           f"(got {v!r})")
    return v


def _tool(t: _T | None, kind: str) -> dict:
    if t is None:
        raise PackageError(f"[tool] is required for kind {kind!r}")
    mode = t.str("mode", {"dozer": "push", "wheel_loader": "attitude"}.get(kind, "drive"))
    if mode not in TOOL_MODES:
        raise PackageError(f"{t.where('mode')} must be one of {TOOL_MODES} (got {mode!r})")
    if kind == "dozer" and mode != "push":
        raise PackageError(f"{t.where('mode')}: a dozer blade uses mode \"push\"")
    if kind not in ("dozer", CUSTOM) and mode == "push":
        raise PackageError(f"{t.where('mode')}: mode \"push\" is for dozer blades")
    out = {"link": t.str("link", required=True), "mode": mode,
           "edge_xz": t.vec("edge_xz", 2, required=True),
           "lip_xz": t.vec("lip_xz", 2, required=True),
           "heap_factor": t.num("heap_factor", 1.0, lo=0.0, hi=3.0),
           "side_spill_cost": t.num("side_spill_cost", 10.0 if kind == "dozer" else 1.0,
                                    positive=True),
           "width_margin": t.num("width_margin", 0.0, lo=0.0),
           "shell_abs_y": t.num("shell_abs_y", None, lo=0.0),
           "mouth_lip_xz": t.vec("mouth_lip_xz", 2),
           "teeth": t.bool("teeth", False),
           "side_pour": t.bool("side_pour", False),
           "work_links": t.strs("work_links"),
           # for the wedge digging resistance; None = its default / derived from the outline
           "edge_thickness": t.num("edge_thickness", None, hi=0.5, positive=True),
           "rake_deg": t.num("rake_deg", None, lo=-180.0, hi=180.0),
           "edge_width": t.num("edge_width", None, positive=True)}
    if t.has("extra_xz"):
        out["extra_xz"] = _points(t.raw("extra_xz"), t.where("extra_xz"))
    if mode == "push" and (out["mouth_lip_xz"] is not None or out["teeth"]):
        raise PackageError(f"{t.src}: [tool] mouth_lip_xz / teeth are for buckets, not blades")
    if out["side_pour"] and mode == "push":
        raise PackageError(f"{t.where('side_pour')} is for buckets, not blades")
    if out["teeth"] and out["mouth_lip_xz"] is None:
        raise PackageError(f"{t.where('teeth')} needs mouth_lip_xz")
    t.done()
    return out


def _mount(t: _T, camera: bool) -> dict:
    out = {"parent": t.str("parent", "base"), "xyz": t.vec("xyz", 3, required=True),
           "rpy_deg": t.vec("rpy_deg", 3, (0.0, 0.0, 0.0)), "note": t.str("note", "")}
    if camera:
        out["vfov_deg"] = t.num("vfov_deg", 60.0, lo=1.0, hi=170.0)
    t.done()
    return out


def _mounts(t: _T | None, camera: bool) -> dict:
    if t is None:
        return {}
    out = {}
    for name in list(t.d):
        if not _NAME.fullmatch(name):
            raise PackageError(f"{t.where(name)}: mount names use a-z, 0-9, _")
        out[name] = _mount(t.table(name), camera)
    t.done()
    return out


# CrawlerParams fields a package may set ([dynamic]); see coaria.backends.site_physical
_DYN_NUM = ("roller_radius", "roller_mass", "track_width", "drawbar", "slip_rad", "friction",
            "omega", "joint_lead", "yaw_kp", "yaw_ki", "yaw_i_max", "yaw_boost", "plate_thick",
            "plate_threshold", "plate_rise", "reaction_clamp_w", "reaction_tau",
            "reaction_rise_w", "tool_reaction_mass")


def _dynamic(t: _T | None, kind: str, roles: tuple) -> dict | None:
    if t is None:
        return None
    out: dict = {}
    for k in ("roller_radius", "roller_mass", "track_width"):
        out[k] = t.num(k, required=True, positive=True)
    out["body"] = t.vec("body", 3, required=True)
    if not all(v > 0 for v in out["body"]):
        raise PackageError(f"{t.where('body')}: chassis box size must be > 0")
    jt = t.table("joint_torque", required=True)
    out["joint_torque"] = {r: jt.num(r, required=True, positive=True) for r in roles}
    jt.done()
    for k in _DYN_NUM:
        if k not in out and t.has(k):
            out[k] = t.num(k, lo=0.0)
    if t.has("n_rollers"):
        out["n_rollers"] = t.int("n_rollers", 5, lo=2)
    if t.has("plates"):
        out["plates"] = t.bool("plates", True)
    if t.has("roller_shape"):
        out["roller_shape"] = t.str("roller_shape")
        if out["roller_shape"] not in ("cylinder", "sphere_pair"):
            raise PackageError(f"{t.where('roller_shape')} must be cylinder or sphere_pair")
    ra = t.table("rate_accel")
    if ra is not None:
        out["rate_accel"] = {r: ra.num(r, positive=True) for r in roles if ra.has(r)}
        ra.done()
    t.done()
    return out


# ------------------------------------------------------------------------------ custom kind
def _custom_joints(t: _T | None, src: Path) -> tuple[dict, dict, dict]:
    """[joints.<role>] of kind custom: role -> URDF joint, rate limit, drive."""
    if t is None or not t.d:
        raise PackageError(f"{src}: [joints.<role>] tables are required for kind 'custom' "
                           "(one per driven joint)")
    joints, speed, drive = {}, {}, {}
    for role in list(t.d):
        if not _NAME.fullmatch(role):
            raise PackageError(f"{t.where(role)}: role names use a-z, 0-9, _ (starting with a "
                               "letter)")
        if role in ("wheels",):
            raise PackageError(f"{t.where(role)}: {role!r} is reserved")
        jt = t.table(role)
        joints[role] = jt.str("joint", required=True)
        mode = jt.str("mode", "velocity")
        if mode not in DRIVE_MODES:
            raise PackageError(f"{jt.where('mode')} must be one of {DRIVE_MODES} (got {mode!r})")
        speed[role] = jt.num("speed", required=True, positive=True)
        drive[role] = {"mode": mode, "effort": jt.num("effort", required=True, positive=True),
                       "positive": jt.str("positive", "")}
        jt.done()
    if len(set(joints.values())) != len(joints):
        raise PackageError(f"{src}: [joints.<role>] name the same URDF joint twice "
                           f"({list(joints.values())})")
    t.done()
    return joints, speed, drive


def _locomotion(t: _T | None, src: Path, roles: tuple, drive: dict) -> dict:
    """[locomotion] of kind custom: type and its sizes / limits."""
    if t is None:
        raise PackageError(f"{src}: [locomotion] is required for kind 'custom'")
    typ = t.str("type", required=True)
    if typ not in LOCOMOTION:
        raise PackageError(f"{t.where('type')} must be one of {LOCOMOTION} (got {typ!r})")
    out: dict = {"type": typ}
    if typ == "none":
        out["contact_length"] = t.num("contact_length", required=True, positive=True)
        out["gauge"] = t.num("gauge", required=True, positive=True)
        out["max_speed"] = out["max_yaw_rate"] = 0.0
    else:
        out["max_speed"] = t.num("max_speed", required=True, positive=True)
        out["max_yaw_rate"] = t.num("max_yaw_rate", required=True, positive=True)
        out["gauge"] = t.num("gauge", required=True, positive=True)
    if typ == "tracks":
        out["contact_length"] = t.num("contact_length", required=True, positive=True)
    if typ in ("wheels", "articulated"):
        out["wheel_radius"] = t.num("wheel_radius", required=True, positive=True)
    if typ == "wheels":  # skid-steered wheels: the axles span the wheelbase
        out["wheelbase"] = t.num("wheelbase", required=True, positive=True)
        out["contact_length"] = out["wheelbase"] + 2 * out["wheel_radius"]
    if typ == "articulated":
        out["steer"] = t.str("steer", required=True)
        if out["steer"] not in roles:
            raise PackageError(f"{t.where('steer')} must name a role of [joints.<role>] (got "
                               f"{out['steer']!r}; roles: {list(roles)})")
        if drive[out["steer"]]["mode"] == "torque":
            raise PackageError(f"{t.where('steer')}: the articulation joint takes position or "
                               "velocity commands (the travel kinematics read its angle)")
        out["front_length"] = t.num("front_length", required=True, positive=True)
        out["rear_length"] = t.num("rear_length", required=True, positive=True)
        # from the rear to the front tyre ends, centred on the base (the hinge): the rollers of
        # the dynamic stand-in sit under the axles
        if abs(out["front_length"] - out["rear_length"]) > 1e-6:
            raise PackageError(f"{t.where('front_length')}: front_length and rear_length must "
                               "be equal for now (the base link sits at the hinge, midway "
                               "between the axles)")
        out["contact_length"] = (out["front_length"] + out["rear_length"]
                                 + 2 * out["wheel_radius"])
    t.done()
    return out


def _custom_dynamic(t: _T | None, loco: dict, roles: tuple) -> dict | None:
    """[dynamic] of kind custom: CrawlerParams without joint_torque (the efforts are in
    [joints.<role>]); the rollers stand in for the tracks / wheels."""
    if t is None:
        return None
    out: dict = {}
    r = loco.get("wheel_radius")
    out["roller_radius"] = t.num("roller_radius", r, required=r is None, positive=True)
    for k in ("roller_mass", "track_width"):
        out[k] = t.num(k, required=True, positive=True)
    out["body"] = t.vec("body", 3, required=True)
    if not all(v > 0 for v in out["body"]):
        raise PackageError(f"{t.where('body')}: chassis box size must be > 0")
    for k in _DYN_NUM:
        if k not in out and t.has(k):
            out[k] = t.num(k, lo=0.0)
    n_default = 2 if loco["type"] in ("wheels", "articulated") else 5  # wheels: one per axle
    out["n_rollers"] = t.int("n_rollers", n_default, lo=2)
    if t.has("plates"):
        out["plates"] = t.bool("plates", True)
    elif loco["type"] in ("wheels", "articulated"):
        out["plates"] = False  # wheels ride the T0 heights through the ground fit, no plates
    if t.has("roller_shape"):
        out["roller_shape"] = t.str("roller_shape")
        if out["roller_shape"] not in ("cylinder", "sphere_pair"):
            raise PackageError(f"{t.where('roller_shape')} must be cylinder or sphere_pair")
    ra = t.table("rate_accel")
    if ra is not None:
        out["rate_accel"] = {r: ra.num(r, positive=True) for r in roles if ra.has(r)}
        ra.done()
    t.done()
    return out


def _custom_demo(t: _T | None, roles: tuple) -> dict:
    """[demo] of kind custom: the check scene (flat ground, optional piles), not a demo
    motion (a custom machine has no built-in demo; its control is the developer's)."""
    out: dict = {"terrain_size": (20.0, 12.0), "piles": ()}
    if t is None:
        return out
    if t.has("terrain_size"):
        out["terrain_size"] = t.vec("terrain_size", 2)
        if not all(v > 0 for v in out["terrain_size"]):
            raise PackageError(f"{t.where('terrain_size')} must be > 0")
    piles = t.raw("piles", [])
    if not isinstance(piles, list):
        raise PackageError(f"{t.where('piles')} must be a list of [x, y, radius, height]")
    out["piles"] = tuple(_vec(p, 4, t.where("piles")) for p in piles)
    ij = t.table("init_joints")
    if ij is not None:
        out["init_joints"] = {r: ij.num(r) for r in roles if ij.has(r)}
        ij.done()
    t.done()
    return out


# WheelSuspension fields ([dynamic.suspension] of a wheel loader; coaria.robots.wheel_suspension)
_SUSPENSION = ("sag", "zeta", "bump", "droop", "hub_mass")


def _wl_dynamic(t: _T | None) -> dict | None:
    """[dynamic] of a wheel loader (--motion dynamic, GenesisWLConfig / WheelSuspension)."""
    if t is None:
        return None
    out: dict = {}
    for k in ("tractive_force", "max_terrain_force"):
        if t.has(k):
            out[k] = t.num(k, positive=True)
    st = t.table("suspension")
    if st is not None:
        if not st.bool("enabled", True):
            out["suspension"] = None
        else:
            out["suspension"] = {k: st.num(k, positive=True) for k in _SUSPENSION if st.has(k)}
        st.done()
    t.done()
    return out


def _wl_demo(t: _T | None, roles: tuple) -> dict:
    """[demo] of a wheel loader: the dig demo's dig_boom / edge_x0 (run_dig.py, truck loading)."""
    if t is None:
        return {}
    out: dict = {}
    if t.has("dig_boom"):
        out["dig_boom"] = t.num("dig_boom", lo=-1.0, hi=1.0)
    if t.has("edge_x0"):
        out["edge_x0"] = t.num("edge_x0", positive=True)
    t.done()
    return out


_BED_PAIRS = ("floor_x", "floor_y", "cab_x", "cab_z")
_BED_POS = ("floor_z", "side_height", "wall", "guard_height", "cab_width", "wheel_radius",
            "track")


def _bed(t: _T | None, src: Path) -> dict:
    """[bed] of a dump truck: DumpTruckSpec fields (truck frame: origin on the ground under the
    bed centre, x towards the cab, z up) and the vessel link."""
    if t is None:
        raise PackageError(f"{src}: [bed] is required for kind 'dump_truck'")
    out: dict = {"link": t.str("link", required=True)}
    for k in _BED_PAIRS:
        lo, hi = t.vec(k, 2, required=True)
        if not lo < hi:
            raise PackageError(f"{t.where(k)}: [low, high] with low < high (got {lo}, {hi})")
        out[k] = (lo, hi)
    for k in _BED_POS:
        out[k] = t.num(k, required=True, positive=True)
    out["floor_top_z"] = t.num("floor_top_z", None, positive=True)
    if out["floor_top_z"] is not None and out["floor_top_z"] < out["floor_z"]:
        raise PackageError(f"{t.where('floor_top_z')} must be >= floor_z")
    ax = t.raw("axles_x")
    if not isinstance(ax, list) or len(ax) < 2:
        raise PackageError(f"{t.where('axles_x')} must be a list of >= 2 axle x positions (m)")
    out["axles_x"] = tuple(_num(x, t.where("axles_x")) for x in ax)
    out["nominal_payload_kg"] = t.num("nominal_payload_kg", 10_000.0, positive=True)
    out["empty_mass"] = t.num("empty_mass", None, positive=True)
    out["bed_torque"] = t.num("bed_torque", None, positive=True)
    t.done()
    return out


def _demo(t: _T | None, kind: str, roles: tuple) -> dict:
    if t is None:
        return {}
    if kind == "wheel_loader":
        return _wl_demo(t, roles)
    out: dict = {"scale": t.num("scale", 1.0, positive=True)}
    ij = t.table("init_joints")
    if ij is not None:
        out["init_joints"] = {r: ij.num(r) for r in roles if ij.has(r)}
        ij.done()
    sc = t.table("scenario")
    if sc is not None:  # fields of the kind's scenario dataclass, checked when it is built
        out["scenario"] = dict(sc.d)
        sc.used.update(sc.d)
        sc.done()
    t.done()
    return out


# ------------------------------------------------------------------------------ loading
def _actuators(top: _T, base: Path, roles: tuple, joints: dict, wheels: tuple
               ) -> ActuatorConfig | None:
    """[actuators]: the table of `coaria.core.actuator_table`."""
    if not top.has("actuators"):
        return None
    try:
        out = actuators_from_table(top.raw("actuators"), top.where("actuators"), base)
    except ValueError as e:
        raise PackageError(str(e)) from None
    if clash := {DEFAULT_KEY, TRAVEL} & set(roles):
        raise PackageError(f"{top.where('actuators')}: the role names {sorted(clash)} have another "
                           "meaning here; rename the roles")
    known = (DEFAULT_KEY, TRAVEL, *roles, *joints.values(), *wheels)
    for key in out.channels:
        if key not in known:
            raise PackageError(f"{top.where('actuators')}.channels: no channel {key!r} (one of "
                               f"{', '.join(dict.fromkeys(known))})")
    return out


def machine_actuators(value: object, model: str) -> ActuatorConfig:
    """The response of the machine `model` to its commands: the setting `value` (a model name or
    an `ActuatorConfig`), None: that of its machine package, else "none"."""
    if value is None and (pkg := find(model)) is not None and pkg.actuators is not None:
        return pkg.actuators
    return actuator_config(value)


def load_package(path: str | Path) -> MachinePackage:
    """Read and validate one package (`path`: the manifest or the package directory)."""
    p = Path(path).expanduser()
    src = p if p.suffix == ".toml" else p / MANIFEST
    if not src.is_file():
        raise PackageError(f"{src}: machine package manifest not found")
    src = src.resolve()
    base = src.parent
    try:
        data = tomllib.loads(src.read_text(encoding="utf-8"))
    except tomllib.TOMLDecodeError as e:
        raise PackageError(f"{src}: invalid TOML ({e})") from None
    top = _T(data, src, "")
    fmt = top.raw("format")
    if fmt not in FORMATS:
        raise PackageError(f"{src}: format must be 1 or 2 (got {fmt!r})")
    name = top.str("name", required=True)
    if not _NAME.fullmatch(name) or name.startswith(_RESERVED_PREFIXES):
        raise PackageError(f"{top.where('name')}: {name!r} must use a-z, 0-9, _ (starting with "
                           f"a letter) and must not start with {_RESERVED_PREFIXES}")
    kind = top.str("kind", required=True)
    if kind not in KINDS:
        raise PackageError(f"{top.where('kind')} must be one of {KINDS} (got {kind!r}; a "
                           "machine with its own mechanism is kind \"custom\", format 2)")
    if kind == CUSTOM and fmt < 2:
        raise PackageError(f"{top.where('kind')}: kind \"custom\" needs format = 2")
    urdf = _rel_file(top, "urdf", base, suffix=".urdf")
    note = top.str("note", "")
    model = _model(top.table("model"))
    drive: dict = {}
    locomotion: dict = {}
    wheels: tuple = ()
    bed = None
    body_link = None
    if kind == CUSTOM:
        joints, joint_speed, drive = _custom_joints(top.table("joints"), src)
        roles = tuple(joints)
        if top.has("joint_speed") or top.has("travel"):
            raise PackageError(f"{src}: kind \"custom\" gives the rate limits in "
                               "[joints.<role>] speed and the travel in [locomotion] (no "
                               "[joint_speed] / [travel])")
        locomotion = _locomotion(top.table("locomotion"), src, roles, drive)
        travel = {"track_length": locomotion["contact_length"],
                  "track_gauge": locomotion["gauge"], "max_speed": locomotion["max_speed"],
                  "max_yaw_rate": locomotion["max_yaw_rate"]}
    else:
        if top.has("locomotion"):
            raise PackageError(f"{src}: [locomotion] is for kind \"custom\" (kind {kind!r} "
                               "uses [travel])")
        roles = ROLES[kind]
        jt = top.table("joints", required=True)
        joints = {r: jt.str(r, required=True) for r in roles}
        wheels = jt.strs("wheels") if kind in ("wheel_loader", "dump_truck") else ()
        if kind == "wheel_loader" and len(wheels) != WL_WHEELS:
            raise PackageError(f"{jt.where('wheels')} must list the {WL_WHEELS} wheel joints: "
                               "rear left, rear right, front left, front right (got "
                               f"{list(wheels)})")
        jt.done()
        sp = top.table("joint_speed", required=True)
        joint_speed = {r: sp.num(r, required=True, positive=True) for r in roles}
        sp.done()
        bed = _bed(top.table("bed"), src) if kind == "dump_truck" else None
        if bed is not None and len(wheels) != 2 * len(bed["axles_x"]):
            raise PackageError(f"{jt.where('wheels')} must list 2 wheel joints per axle of "
                               f"bed.axles_x ({2 * len(bed['axles_x'])}: axle by axle in that "
                               f"order, left then right; got {list(wheels)})")
        tr = top.table("travel", required=True)
        if kind == "wheel_loader":
            travel = {k: tr.num(k, required=True, positive=True)
                      for k in ("max_speed", "wheel_radius", "spawn_height")}
            travel["base_link"] = tr.str("base_link")  # default: the URDF root link
        elif kind == "dump_truck":
            travel = {k: tr.num(k, required=True, positive=True)
                      for k in ("max_speed", "max_yaw_rate")}
            ax = bed["axles_x"]
            travel["track_length"] = tr.num("track_length", max(ax) - min(ax), positive=True)
            travel["track_gauge"] = tr.num("track_gauge", bed["track"], positive=True)
        else:
            travel = {k: tr.num(k, required=True, positive=True)
                      for k in ("track_length", "track_gauge", "max_speed", "max_yaw_rate")}
            body_link = tr.str("body_link") if kind == "excavator" else None
            if kind == "excavator" and body_link is None:
                raise PackageError(f"{tr.where('body_link')} is required for an excavator (the "
                                   "upper structure link that swings)")
        tr.done()
    tool = _tool(top.table("tool"), kind) if kind != "dump_truck" else {}
    if kind == "dump_truck" and top.has("tool"):
        raise PackageError(f"{src}: a dump truck has no [tool] (its bed is [bed])")
    cameras = _mounts(top.table("cameras"), camera=True)
    lidars = _mounts(top.table("lidars"), camera=False)
    if kind == "wheel_loader":
        dynamic = _wl_dynamic(top.table("dynamic"))
    elif kind == "dump_truck":
        dynamic = None
        if top.has("dynamic"):
            raise PackageError(f"{src}: a dump truck's dynamic values are [bed] empty_mass / "
                               "bed_torque (no [dynamic])")
    elif kind == CUSTOM:
        dynamic = _custom_dynamic(top.table("dynamic"), locomotion, roles)
    else:
        dynamic = _dynamic(top.table("dynamic"), kind, roles)
    demo = (_custom_demo(top.table("demo"), roles) if kind == CUSTOM
            else _demo(top.table("demo"), kind, roles))
    granular = True
    converter, suites = "", ()
    ct = top.table("control")
    if ct is not None:
        conv = ct.str("converter")
        if conv is not None:
            file, sep, attr = conv.rpartition(":")
            if not sep or not attr.isidentifier():
                raise PackageError(f"{ct.where('converter')} must be \"<file>.py:<factory>\" "
                                   f"(got {conv!r})")
            converter = f"{_rel_file(ct, 'converter', base, file, '.py')}:{attr}"
        suites = tuple(_rel_file(ct, "suites", base, s, ".yaml") for s in ct.strs("suites"))
        ct.done()
    actuators = _actuators(top, base, roles, joints,
                           wheels if kind == "wheel_loader" else ())
    gt = top.table("granular")
    if gt is not None:
        granular = gt.bool("particles", True)
        gt.done()
    if kind == CUSTOM:
        if gt is not None and granular:
            raise PackageError(f"{src}: granular.particles: a custom machine has no particle "
                               "scene yet (T0 only; set it to false or leave "
                               "[granular] out)")
        granular = False
    top.done()
    return MachinePackage(name, kind, base, src, urdf, note, model, joints, joint_speed,
                          travel, body_link, tool, cameras, lidars, dynamic, demo, converter,
                          suites, granular, wheels, bed, fmt, drive, locomotion, actuators)


def _entries(value: str) -> list[Path]:
    """Manifests named by a COARIA_MACHINE_PATH value (in order)."""
    out = []
    for e in value.split(os.pathsep):
        if not e.strip():
            continue
        p = Path(e.strip()).expanduser()
        if p.suffix == ".toml":
            if not p.is_file():
                raise PackageError(f"{ENV_VAR}: {p} not found")
            out.append(p)
        elif (p / MANIFEST).is_file():
            out.append(p / MANIFEST)
        elif p.is_dir():
            out += sorted(q / MANIFEST for q in p.iterdir() if (q / MANIFEST).is_file())
        else:
            raise PackageError(f"{ENV_VAR}: {p} is not a directory or a {MANIFEST}")
    return out


_CACHE: dict[str, dict[str, MachinePackage]] = {}


def _reserved(name: str) -> str | None:
    from coaria.robots.cad_models import CAD_MODELS  # numpy only (no simulator)
    if name in CAD_MODELS:
        return "a built-in model"
    return None


def packages(env: dict | None = None) -> dict[str, MachinePackage]:
    """All packages on `$COARIA_MACHINE_PATH` (name -> package; cached per value). Raises
    PackageError for a broken package or a name clash."""
    value = (os.environ if env is None else env).get(ENV_VAR, "")
    if value in _CACHE:
        return _CACHE[value]
    out: dict[str, MachinePackage] = {}
    for src in _entries(value):
        pkg = load_package(src)
        why = _reserved(pkg.name)
        if why:
            raise PackageError(f"{pkg.manifest}: name {pkg.name!r} is {why}")
        if pkg.name in out:
            if out[pkg.name].manifest == pkg.manifest:
                continue
            raise PackageError(f"{pkg.manifest}: name {pkg.name!r} is already used by "
                               f"{out[pkg.name].manifest}")
        out[pkg.name] = pkg
    _CACHE[value] = out
    return out


def find(name: str) -> MachinePackage | None:
    """The package named `name`, or None (no package path set: None without reading)."""
    if not name or not os.environ.get(ENV_VAR):
        return None
    return packages().get(name)


def kind_of(name: str) -> str | None:
    pkg = find(name)
    return pkg.kind if pkg is not None else None


def find_kind(name: str, kinds: tuple) -> MachinePackage | None:
    """The package named `name` if its kind is one of `kinds`, else None."""
    pkg = find(name)
    return pkg if pkg is not None and pkg.kind in kinds else None


def add_machine_file(path: str | Path) -> MachinePackage:
    """Put one package (manifest or directory) in front of `$COARIA_MACHINE_PATH` (this process
    and its children) and return it (validated)."""
    pkg = load_package(path)
    old = os.environ.get(ENV_VAR, "")
    entries = [str(pkg.manifest)] + [e for e in old.split(os.pathsep) if e]
    os.environ[ENV_VAR] = os.pathsep.join(dict.fromkeys(entries))
    packages()  # validate the whole path now (name clashes)
    return pkg


def add_machine_file_option(ap) -> None:
    """`--machine-file PATH` (repeatable) on an argparse parser (`apply_machine_files`)."""
    ap.add_argument("--machine-file", action="append", default=[], metavar="PATH",
                    help="machine package (its coaria_machine.toml or directory) to register "
                         f"in front of ${ENV_VAR} (repeatable; "
                         "docs/extending/tutorial_own_machine.md)")


def apply_machine_files(ap, args) -> None:
    """Register `args.machine_file` (argparse error on a broken package)."""
    try:
        for f in getattr(args, "machine_file", []) or []:
            add_machine_file(f)
        if os.environ.get(ENV_VAR):
            packages()
    except PackageError as e:
        ap.error(str(e))


__all__ = ["CRAWLER_KINDS", "CUSTOM", "DRIVE_MODES", "ENV_VAR", "FORMAT", "FORMATS", "KINDS",
           "LOCOMOTION", "MANIFEST", "ROLES", "SITE_KINDS",
           "MachinePackage", "PackageError", "add_machine_file", "add_machine_file_option",
           "apply_machine_files", "find", "find_kind", "kind_of", "load_package",
           "machine_actuators", "packages"]
