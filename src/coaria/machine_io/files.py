"""Profile and sensor-suite files (YAML) -> `ActuationProfile` / `SensorSuite`.

Strict: unknown keys anywhere are errors (with a dotted path), the `format:` key must match,
and every value is validated by the Core dataclasses. The sha256 fingerprint is computed from
the parsed content (keys sorted, compact JSON), so it does not depend on key order, comments or
formatting. `${VAR}` is expanded only in `identified.path`; identified files (actuator values
identified on a real machine) override the `actuators:` section. They are read only from
outside the repository or from the gitignored `configs/local/` (anything else in the repository
is refused, so identified values are not committed by mistake); an unset `${VAR}` is an error
(no silent fallback to the placeholder values); load errors name the key only, never a value
from the identified file.

PyYAML is imported lazily, only by `load_profile` / `load_suite` (optional extra
`machine-io`); the `*_from_mapping` functions need no YAML.
"""
from __future__ import annotations

import hashlib
import json
import math
import os
import re
from collections.abc import Mapping
from dataclasses import fields
from pathlib import Path

from coaria.core.machine import (
    WHEEL_LOADER_SCHEMA,
    ChannelSpec,
    MachineSchema,
    SchemaRegistry,
    SchemaRole,
)
from coaria.core.machine_io import (
    ActuationProfile,
    ActuatorSpec,
    ChannelCalibration,
    ControllerSpec,
    Curve,
    IntentTiming,
    OutputModel,
    ProfileKind,
)
from coaria.core.naming import warn_renamed
from coaria.core.sensors import Datum, MountPose, Noise, SensorSpec, SensorSuite
from coaria.machines.site_machine_io import WHEEL_LOADER, logical_names
from coaria.machines.wheel_loader_io import INTENT_SCHEMA

# 0.2 (contract 0.4.0): the INTENT -> RAW section is `controller:` (was
# `encoder:`). 0.1 files still load; `encoder:` is accepted under either format with a
# DeprecationWarning, both keys = error.
PROFILE_FORMAT = "coaria.machine_io.profile/0.2"
PROFILE_FORMATS_ACCEPTED = ("coaria.machine_io.profile/0.1", "coaria.machine_io.profile/0.2")
SUITE_FORMAT = "coaria.machine_io.suite/0.1"
REPO_ROOT = Path(__file__).resolve().parents[3]
CONFIG_DIR = REPO_ROOT / "configs" / "machine_io"

_REQ = object()


def core_schemas() -> SchemaRegistry:
    """Canonical / intent / target schemas a profile may refer to."""
    from coaria.control.target_tracking import TARGET_SCHEMA
    return SchemaRegistry(WHEEL_LOADER_SCHEMA, INTENT_SCHEMA, TARGET_SCHEMA)


class _Obj:
    """Strict reader of one mapping: every key must be consumed."""

    def __init__(self, d: object, path: str) -> None:
        if d is None:
            d = {}
        if not isinstance(d, Mapping):
            raise ValueError(f"{path}: expected a mapping, got {type(d).__name__}")  # noqa: TRY004
        self.d, self.path, self.used = d, path, set()

    def __contains__(self, key: str) -> bool:
        return key in self.d

    def get(self, key: str, default: object = _REQ) -> object:
        if key not in self.d:
            if default is _REQ:
                raise ValueError(f"{self.p(key)}: required")
            return default
        self.used.add(key)
        return self.d[key]

    def obj(self, key: str, default: object = _REQ) -> _Obj:
        return _Obj(self.get(key, {} if default is _REQ else default), self.p(key))

    def p(self, key: object) -> str:
        return f"{self.path}.{key}" if self.path else str(key)

    def done(self) -> None:
        extra = [k for k in self.d if k not in self.used]
        if extra:
            raise ValueError(f"{self.path or '<top>'}: unknown keys {sorted(map(str, extra))}")


def _num(v: object, path: str) -> float:
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
        raise ValueError(f"{path}: expected a finite number, got {v!r}")
    return float(v)


def _int(v: object, path: str) -> int:
    if isinstance(v, bool) or not isinstance(v, int):
        raise ValueError(f"{path}: expected an integer, got {v!r}")  # noqa: TRY004
    return v


def _str(v: object, path: str) -> str:
    if not isinstance(v, str) or not v:
        raise ValueError(f"{path}: expected a non-empty string, got {v!r}")
    return v


def _bool(v: object, path: str) -> bool:
    if not isinstance(v, bool):
        raise ValueError(f"{path}: expected true / false, got {v!r}")  # noqa: TRY004
    return v


def _list(v: object, path: str) -> list:
    if v is None:
        return []
    if not isinstance(v, (list, tuple)):
        raise ValueError(f"{path}: expected a list, got {type(v).__name__}")  # noqa: TRY004
    return list(v)


def canonical_sha256(d: object) -> str:
    """sha256 of the content: JSON with sorted keys and compact separators."""
    text = json.dumps(d, sort_keys=True, separators=(",", ":"), ensure_ascii=False, default=str)
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


def _wrap(fn, source: str):
    try:
        return fn()
    except ValueError as e:
        raise ValueError(f"{source}: {e}") from None


# ---------------------------------------------------------------------------- profile
def _channel(o: _Obj) -> ChannelSpec:
    disc = o.get("discrete", None)
    if disc is not None:
        disc = tuple(_num(x, o.p("discrete")) for x in _list(disc, o.p("discrete")))
    c = ChannelSpec(_str(o.get("name"), o.p("name")), _str(o.get("unit"), o.p("unit")),
                    _num(o.get("lo"), o.p("lo")), _num(o.get("hi"), o.p("hi")),
                    _num(o.get("neutral", 0.0), o.p("neutral")), disc,
                    str(o.get("doc", "")))
    o.done()
    return c


def _actuator(o: _Obj) -> ActuatorSpec:
    typ = _str(o.get("type"), o.p("type"))
    rl = o.get("rate_limit_per_s", None)
    kw = {"deadtime_s": _num(o.get("deadtime_s", 0.0), o.p("deadtime_s")),
          "tau_s": _num(o.get("tau_s", 0.0), o.p("tau_s")),
          "rate_limit_per_s": None if rl is None else _num(rl, o.p("rate_limit_per_s")),
          "backlash": _num(o.get("backlash", 0.0), o.p("backlash"))}
    params = []
    if typ == "servo_rate":
        ff = o.get("ff", "valve_inverse")
        if ff not in ("valve_inverse", "none"):
            raise ValueError(f"{o.p('ff')}: valve_inverse | none")
        sl = o.get("speed_loop", "tracker")
        if sl != "tracker":
            raise ValueError(f"{o.p('speed_loop')}: only 'tracker' is implemented")
        params = [("ff", ff), ("kp", _num(o.get("kp", 0.5), o.p("kp"))),
                  ("ki", _num(o.get("ki", 0.0), o.p("ki"))), ("speed_loop", sl)]
    o.done()
    return ActuatorSpec(typ, params=tuple(params), **kw)


def _actuators(o: _Obj) -> tuple[tuple[str, ActuatorSpec], ...]:
    out = []
    for key in list(o.d):
        if key == "signal_loss":
            if o.get("signal_loss") is not None:
                raise ValueError(f"{o.p('signal_loss')}: ECU signal-loss behaviour is not "
                                 "modelled yet (open item); leave it null")
            continue
        out.append((str(key), _actuator(o.obj(key))))
    o.done()
    return tuple(out)


def _controller(o: _Obj) -> ControllerSpec:
    typ = _str(o.get("type"), o.p("type"))
    from coaria.control.target_tracking import TrackerParams
    names = {f.name for f in fields(TrackerParams)}
    tr = o.obj("tracker")
    tracker = []
    for k in list(tr.d):
        if k not in names:
            raise ValueError(f"{tr.p(k)}: not a TrackerParams field")
        tracker.append((k, _num(tr.get(k), tr.p(k))))
    tr.done()
    fb = o.obj("feedback")
    feedback = tuple((str(k), _str(fb.get(k), fb.p(k))) for k in list(fb.d))
    fb.done()
    sat = o.obj("saturation")
    saturation = []
    for k in list(sat.d):
        v = _list(sat.get(k), sat.p(k))
        if len(v) != 2:
            raise ValueError(f"{sat.p(k)}: expected [lo, hi]")
        saturation.append((str(k), _num(v[0], sat.p(k)), _num(v[1], sat.p(k))))
    sat.done()
    res = o.obj("resolution")
    resolution = tuple((str(k), _num(res.get(k), res.p(k))) for k in list(res.d))
    res.done()
    params = []
    for k in ("articulation_kp", "sensor_timeout_s"):
        if k in o:
            params.append((k, _num(o.get(k), o.p(k))))
    o.done()
    return ControllerSpec(typ, tuple(tracker), feedback, tuple(saturation), resolution,
                          tuple(params))


def _calibration(o: _Obj) -> tuple[ChannelCalibration, ...]:
    out = []
    for ch in list(o.d):
        c = o.obj(ch)
        maps_to = _str(c.get("maps_to"), c.p("maps_to"))
        curve = table = None
        if "curve" in c:
            pts = []
            for i, pt in enumerate(_list(c.get("curve"), c.p("curve"))):
                pt = _list(pt, f"{c.p('curve')}[{i}]")
                if len(pt) != 2:
                    raise ValueError(f"{c.p('curve')}[{i}]: expected [raw, fraction]")
                pts.append((_num(pt[0], c.p("curve")), _num(pt[1], c.p("curve"))))
            curve = _wrap(lambda pts=pts: Curve(tuple(pts)), c.p("curve"))
        if "table" in c:
            t = c.get("table")
            if not isinstance(t, Mapping):
                raise ValueError(f"{c.p('table')}: expected a mapping raw -> canonical")
            table = tuple((_num(k, c.p("table")), _num(v, c.p("table"))) for k, v in t.items())
        c.done()
        out.append(_wrap(lambda ch=ch, m=maps_to, cu=curve, ta=table:
                         ChannelCalibration(str(ch), m, cu, ta), o.p(ch)))
    o.done()
    return tuple(out)


def profile_from_mapping(d: Mapping, *, source: str = "<mapping>",
                         env: Mapping[str, str] | None = None,
                         identified: Mapping | None = None) -> ActuationProfile:
    """Build a profile from parsed YAML. `identified`: content of an identified file (else
    read from `identified.path` when it resolves)."""
    env = os.environ if env is None else env
    return _wrap(lambda: _profile(d, env, identified), source)


def _profile(d: Mapping, env: Mapping[str, str], identified: Mapping | None) -> ActuationProfile:
    top = _Obj(d, "")
    fmt = top.get("format")
    if fmt not in PROFILE_FORMATS_ACCEPTED:
        raise ValueError(f"format: expected one of {list(PROFILE_FORMATS_ACCEPTED)}, "
                         f"got {fmt!r}")
    reg = core_schemas()
    pr = top.obj("profile")
    pid = _str(pr.get("id"), pr.p("id"))
    if not re.fullmatch(r"[a-z][a-z0-9_]*", pid):
        raise ValueError(f"profile.id: lower-case identifier expected, got {pid!r}")
    version = _str(pr.get("version"), pr.p("version"))
    kind = ProfileKind(_str(pr.get("kind"), pr.p("kind")))
    can_id, int_id = _str(pr.get("canonical"), "profile.canonical"), _str(
        pr.get("intent"), "profile.intent")
    if can_id not in reg or int_id not in reg:
        raise ValueError(f"profile.canonical / intent: unknown schema ({can_id}, {int_id}); "
                         f"known {sorted(reg)}")
    canonical, intent = reg[can_id], reg[int_id]
    suite = _str(pr.get("sensor_suite"), pr.p("sensor_suite"))
    provisional = _bool(pr.get("provisional", True), pr.p("provisional"))
    doc = str(pr.get("doc", ""))
    pr.done()

    g = top.obj("geometry")
    geometry = []
    if "from_model" in g:
        geometry.append(("from_model", _str(g.get("from_model"), g.p("from_model"))))
    for k in ("rear_axle_to_hinge_m", "hinge_to_front_axle_m", "articulation_limit_deg"):
        if k in g:
            geometry.append((k, _num(g.get(k), g.p(k))))
    g.done()

    t = top.obj("timing")
    command_hz = _int(t.get("command_hz"), t.p("command_hz"))
    ttl_periods = _int(t.get("ttl_periods"), t.p("ttl_periods"))
    t.done()

    it = top.obj("intent")
    kw = {}
    for f in fields(IntentTiming):
        if f.name in it:
            v = it.get(f.name)
            kw[f.name] = _bool(v, it.p(f.name)) if f.name == "accept_unstamped" else _num(
                v, it.p(f.name))
    it.done()
    timing = IntentTiming(**kw)

    out_models: list = []
    if kind == ProfileKind.CANONICAL:
        for k in ("raw", "calibration", "constants"):
            if k in top:
                raise ValueError(f"{k}: not allowed for kind canonical (RAW is {can_id})")
        raw, raw_from = canonical, tuple((c.name, c.name) for c in canonical.outputs)
        calibration, constants = (), ()
        om_doc = top.obj("output_models", {})  # kind canonical: outputs are the canonical ones
        for k in list(om_doc.d):
            mo = om_doc.obj(k)
            om = OutputModel(*(_num(mo.get(f, 0.0), mo.p(f))
                               for f in ("noise_std", "quantum", "latency_s")))
            mo.done()
            if not om.idealised:
                out_models.append((str(k), om))
        om_doc.done()
    else:
        if "output_models" in top:
            raise ValueError("output_models: only for kind canonical; give noise_std / "
                             "quantum / latency_s in raw.outputs")
        r = top.obj("raw")
        inputs = tuple(_channel(_Obj(x, f"raw.inputs[{i}]"))
                       for i, x in enumerate(_list(r.get("inputs"), "raw.inputs")))
        can_out = {c.name: c for c in canonical.outputs}
        outs, raw_from = [], []
        for i, x in enumerate(_list(r.get("outputs", []), "raw.outputs")):
            o = _Obj(x, f"raw.outputs[{i}]")
            name, src = _str(o.get("name"), o.p("name")), _str(o.get("from"), o.p("from"))
            doc_o = str(o.get("doc", ""))
            om = OutputModel(*(_num(o.get(k, 0.0), o.p(k))
                               for k in ("noise_std", "quantum", "latency_s")))
            if not om.idealised:
                out_models.append((name, om))
            o.done()
            if src not in can_out:
                raise ValueError(f"{o.p('from')}: {src!r} is not an output of {can_id}")
            b = can_out[src]
            outs.append(ChannelSpec(name, b.unit, b.lo, b.hi, b.neutral, b.discrete,
                                    doc_o or b.doc))
            raw_from.append((name, src))
        fbo = r.obj("fallback")
        fallback = tuple((str(k), _num(fbo.get(k), fbo.p(k))) for k in list(fbo.d))
        fbo.done()
        r.done()
        raw = MachineSchema(pid, version, inputs, tuple(outs), fallback, role=SchemaRole.RAW)
        raw_from = tuple(raw_from)
        calibration = _calibration(top.obj("calibration"))
        co = top.obj("constants")
        constants = tuple((str(k), _num(co.get(k), co.p(k))) for k in list(co.d))
        co.done()

    if "encoder" in top:
        if "controller" in top:
            raise ValueError("controller: and encoder: both given")
        warn_renamed("encoder:", "controller:", "machine I/O profile")
        controller = _controller(top.obj("encoder"))
    else:
        controller = _controller(top.obj("controller"))
    act_doc = top.get("actuators", {})
    idp = None
    ido = top.obj("identified", {"path": None})
    path = ido.get("path", None)
    ido.done()
    if path is not None:
        idp = _expand(_str(path, "identified.path"), env)
        if identified is None:
            identified = _read_identified(Path(idp))
    if identified is not None:
        try:
            io = _Obj(identified, "identified")
            act_doc = {**(act_doc or {}), **(io.get("actuators", {}) or {})}
            io.done()
            actuators = _actuators(_Obj(act_doc, "actuators"))
        except ValueError as e:  # name the key, never echo identified values
            raise ValueError(f"actuators (with identified values): {_redact(e)}") from None
    else:
        actuators = _actuators(_Obj(act_doc, "actuators"))
    can = None
    if top.get("can", None) is not None:
        from coaria.machine_io.can_codec import CanCodec, can_spec_from_mapping
        can = can_spec_from_mapping(_Obj(top.get("can"), "can"))
        CanCodec(raw, can)  # every raw input in exactly one signal
    top.done()
    sha = canonical_sha256({"profile": d, "identified": identified})
    return ActuationProfile(
        id=pid, version=version, kind=kind, doc=doc, provisional=provisional, raw=raw,
        raw_output_from=raw_from, canonical=canonical, intent=intent,
        calibration=calibration, constants=constants, controller=controller, actuators=actuators,
        command_hz=command_hz, ttl_periods=ttl_periods, intent_timing=timing,
        geometry=tuple(geometry), sensor_suite=suite, can=can, identified_path=idp, sha256=sha,
        raw_output_models=tuple(out_models))


def _redact(e: Exception) -> str:
    """Error text without values: keep the dotted key path (before the first ': ')."""
    msg = str(e)
    if ": unknown keys [" in msg:  # key names only, no values
        return msg
    head, sep, _ = msg.partition(": ")
    return f"{head}: invalid value (not shown)" if sep else "invalid content (not shown)"


LOCAL_DIR = REPO_ROOT / "configs" / "local"


def check_identified_location(path: Path, repo_root: Path = REPO_ROOT) -> Path:
    """Identified files live outside the repository or under the gitignored configs/local/."""
    rp = path.expanduser().resolve()
    root = repo_root.resolve()
    local = (root / "configs" / "local").resolve()
    if rp.is_relative_to(root) and not rp.is_relative_to(local):
        raise ValueError(f"identified.path {path} is inside the repository; put identified "
                         f"files outside it or under {local} (gitignored)")
    return rp


def _read_identified(path: Path) -> Mapping:
    rp = check_identified_location(path)
    if not rp.is_file():
        raise ValueError(f"identified.path: file {path} not found")
    try:
        return _read_yaml(rp)
    except Exception as e:  # noqa: BLE001 - YAML errors may quote the file: type only
        raise ValueError(f"identified file {path}: could not be read "
                         f"({type(e).__name__}; content not shown)") from None


def _expand(path: str, env: Mapping[str, str]) -> str:
    """`${VAR}` expansion; an unset variable is an error (the profile would otherwise run on
    its placeholder values without notice)."""
    missing = []

    def sub(m: re.Match) -> str:
        v = env.get(m.group(1))
        if v is None or v == "":
            missing.append(m.group(1))
            return ""
        return v
    out = re.sub(r"\$\{([A-Za-z_][A-Za-z0-9_]*)\}", sub, path)
    if missing:
        raise ValueError(f"identified.path: environment variable(s) {missing} unset; set them "
                         "or set identified.path to null (placeholder values)")
    return out


# ---------------------------------------------------------------------------- suite
def _quat_from_rpy_deg(r: float, p: float, y: float) -> tuple[float, float, float, float]:
    r, p, y = (math.radians(v) / 2.0 for v in (r, p, y))
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p), math.sin(p),
                              math.cos(y), math.sin(y))
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


_NOISE_EXTRA = ("gyro_std", "accel_std", "gyro_bias_rw", "accel_bias_rw", "orientation_std")
_PARAMS = {"gnss": {"fix"}, "imu": {"orientation", "accel_lowpass_samples"},
           "joint_encoder": {"joint"}, "wheel_speed": {"wheels"},
           "gnss_heading": {"secondary_xyz"}, "track_speed": {"side"}}


def _param(typ: str, key: str, v: object, path: str) -> object:
    """Type-check one sensor parameter (a YAML string "false" must not become True)."""
    if key == "orientation":
        return _bool(v, path)
    if key == "accel_lowpass_samples":
        n = _int(v, path)
        if n < 1:
            raise ValueError(f"{path}: must be >= 1 (number of IMU samples averaged)")
        return n
    if key == "secondary_xyz":
        xyz = tuple(_num(x, path) for x in _list(v, path))
        if len(xyz) != 3:
            raise ValueError(f"{path}: expected 3 values (secondary antenna on the mount link)")
        return xyz
    if key == "wheels":
        if v != "all":
            raise ValueError(f"{path}: only 'all' (mean surface speed of all wheels) is "
                             f"implemented, got {v!r}")
        return v
    return _str(v, path)  # gnss.fix, joint_encoder.joint, track_speed.side (checked further on)


def _sensor(o: _Obj, machine: str = WHEEL_LOADER) -> SensorSpec:
    name = _str(o.get("name"), o.p("name"))
    typ = _str(o.get("type"), o.p("type"))
    m = o.obj("mount")
    link = _str(m.get("link"), m.p("link"))
    xyz = tuple(_num(v, m.p("xyz")) for v in _list(m.get("xyz"), m.p("xyz")))
    if "quat_xyzw" in m and "rpy_deg" in m:
        raise ValueError(f"{m.path}: give rpy_deg or quat_xyzw, not both")
    if "quat_xyzw" in m:
        q = tuple(_num(v, m.p("quat_xyzw")) for v in _list(m.get("quat_xyzw"), m.p("quat_xyzw")))
    else:
        rpy = [_num(v, m.p("rpy_deg")) for v in _list(m.get("rpy_deg", [0, 0, 0]),
                                                        m.p("rpy_deg"))]
        if len(rpy) != 3:
            raise ValueError(f"{m.p('rpy_deg')}: expected 3 values")
        q = _quat_from_rpy_deg(*rpy)
    m.done()
    n = o.obj("noise")
    std = tuple(_num(v, n.p("std")) for v in _list(n.get("std", []), n.p("std")))
    brw = tuple(_num(v, n.p("bias_rw")) for v in _list(n.get("bias_rw", []), n.p("bias_rw")))
    outages = []
    for i, w in enumerate(_list(n.get("outages_s", []), n.p("outages_s"))):
        w = _list(w, f"{n.p('outages_s')}[{i}]")
        if len(w) != 2:
            raise ValueError(f"{n.p('outages_s')}[{i}]: expected [start_s, end_s]")
        outages.append((round(_num(w[0], n.p("outages_s")) * 1e9),
                        round(_num(w[1], n.p("outages_s")) * 1e9)))
    extra = tuple((k, _num(n.get(k), n.p(k))) for k in _NOISE_EXTRA if k in n)
    noise = Noise(std, brw, _num(n.get("quantum", 0.0), n.p("quantum")),
                  _num(n.get("dropout_p", 0.0), n.p("dropout_p")), tuple(outages),
                  _num(n.get("scale_error", 0.0), n.p("scale_error")), extra)
    n.done()
    pa = o.obj("params")
    allowed = _PARAMS.get(typ, set())
    params = []
    for k in list(pa.d):
        if k not in allowed:
            raise ValueError(f"{pa.p(k)}: unknown parameter for type {typ} "
                             f"(allowed {sorted(allowed)})")
        params.append((str(k), _param(typ, str(k), pa.get(k), pa.p(k))))
    pa.done()
    links, joints, sides = logical_names(machine)
    if typ == "joint_encoder" and dict(params).get("joint") not in joints:
        raise ValueError(f"{pa.p('joint')}: one of {joints} ({machine})")
    if typ == "track_speed" and dict(params).get("side") not in sides:
        raise ValueError(f"{pa.p('side')}: one of {sides} ({machine}"
                         + ("" if sides else ": no tracks") + ")")
    if link not in links:
        raise ValueError(f"{m.p('link')}: one of {links} ({machine}), got {link!r}")
    spec = SensorSpec(name=name, type=typ, frame_id=_str(o.get("frame_id"), o.p("frame_id")),
                      mount=MountPose(link, xyz, q), rate_hz=_int(o.get("rate_hz"),
                                                                    o.p("rate_hz")),
                      latency_ns=round(_num(o.get("latency_s", 0.0), o.p("latency_s")) * 1e9),
                      noise=noise, mirrors=str(o.get("mirrors", "")), params=tuple(params))
    o.done()
    return spec


def suite_from_mapping(d: Mapping, *, source: str = "<mapping>") -> SensorSuite:
    return _wrap(lambda: _suite(d), source)


def _suite(d: Mapping) -> SensorSuite:
    top = _Obj(d, "")
    fmt = top.get("format")
    if fmt != SUITE_FORMAT:
        raise ValueError(f"format: expected {SUITE_FORMAT!r}, got {fmt!r}")
    s = top.obj("suite")
    sid, version = _str(s.get("id"), s.p("id")), _str(s.get("version"), s.p("version"))
    provisional = _bool(s.get("provisional", True), s.p("provisional"))
    doc = str(s.get("doc", ""))
    machine = _str(s.get("machine", WHEEL_LOADER), s.p("machine"))
    logical_names(machine)  # raises for an unknown machine kind
    s.done()
    da = top.obj("datum")
    datum = Datum(_num(da.get("lat_deg"), da.p("lat_deg")), _num(da.get("lon_deg"),
                                                                 da.p("lon_deg")),
                  _num(da.get("alt_m"), da.p("alt_m")))
    da.done()
    seed = _int(top.get("seed", 0), "seed")
    sensors = tuple(_wrap(lambda i=i, x=x: _sensor(_Obj(x, f"sensors[{i}]"), machine),
                          f"sensors[{i}]")
                    for i, x in enumerate(_list(top.get("sensors"), "sensors")))
    top.done()
    return SensorSuite(sid, version, datum, seed, sensors, provisional, doc,
                       canonical_sha256(d), machine)


# ---------------------------------------------------------------------------- files
def _read_yaml(path: Path) -> Mapping:
    try:
        import yaml
    except ImportError as e:  # pragma: no cover
        raise RuntimeError("PyYAML is needed to read machine I/O files "
                           "(pip install 'coaria[machine-io]')") from e
    with open(path, encoding="utf-8") as f:
        d = yaml.safe_load(f)
    if not isinstance(d, Mapping):
        raise ValueError(f"{path}: top level must be a mapping")  # noqa: TRY004
    return d


def load_profile(path: str | Path, *, env: Mapping[str, str] | None = None) -> ActuationProfile:
    path = Path(path)
    return profile_from_mapping(_read_yaml(path), source=str(path), env=env)


def load_suite(path: str | Path) -> SensorSuite:
    path = Path(path)
    return suite_from_mapping(_read_yaml(path), source=str(path))


def find_profile(id_or_path: str) -> Path:
    """A path, or a profile id under configs/machine_io/profiles/."""
    p = Path(id_or_path)
    if p.suffix in (".yaml", ".yml"):
        if not p.is_file():
            raise FileNotFoundError(f"profile file {p} not found")
        return p
    q = CONFIG_DIR / "profiles" / f"{id_or_path}.yaml"
    if not q.is_file():
        raise FileNotFoundError(f"no profile {id_or_path!r} in {q.parent}")
    return q


def find_suite(full_id: str) -> Path:
    """"<id>/<version>" -> configs/machine_io/suites/<id>.yaml, else the suite of that id that
    a machine package lists in [control] suites; a path to a .yaml file is taken
    as it is. The version is checked on load."""
    p = Path(full_id)
    if p.suffix in (".yaml", ".yml"):
        if not p.is_file():
            raise FileNotFoundError(f"sensor suite file {p} not found")
        return p
    sid, _, version = full_id.partition("/")
    q = CONFIG_DIR / "suites" / f"{sid}.yaml"
    if not q.is_file():
        from coaria.machines.package import ENV_VAR, packages
        found = [pk.suite_ids()[sid] for pk in packages().values() if sid in pk.suite_ids()]
        if not found:
            raise FileNotFoundError(f"no sensor suite {full_id!r} in {q.parent} nor in the "
                                    f"machine packages (${ENV_VAR})")
        q = found[0]
    if version:
        s = load_suite(q)
        if s.version != version:
            raise ValueError(f"suite {q} has version {s.version}, wanted {version}")
    return q


TICK_S = 0.01  # 100 Hz physics


def bind(profile: ActuationProfile, suite: SensorSuite, *, allow_other_suite: bool = False
         ) -> None:
    """Check that a profile and a suite belong together (raises ValueError).

    By default the suite must be the profile's own (`profile.sensor_suite`). With
    `allow_other_suite` any suite is accepted that provides every `sensor:` source of the
    controller with the right type / joint and timing (e.g. a degraded variant for tests).
    Every `sensor:` source must deliver a fresh sample within the controller's
    `sensor_timeout_s`: period + latency + one tick must stay below it, otherwise the controller
    would fall back to the RAW fallback without any error."""
    if suite.machine != WHEEL_LOADER:  # profiles map to the wheel loader schema
        raise ValueError(f"suite {suite.full_id} is for {suite.machine}; machine I/O profiles "
                         "are wheel-loader profiles (site machines: SensorSuiteBackend)")
    if suite.full_id != profile.sensor_suite and not allow_other_suite:
        raise ValueError(f"profile {profile.schema_id} expects sensor suite "
                         f"{profile.sensor_suite}, got {suite.full_id}")
    timeout = float(profile.controller.param("sensor_timeout_s", 2.0 / profile.command_hz))
    want = {"vehicle_speed": ("wheel_speed",), "articulation_angle": ("joint_encoder",),
            "boom_angle": ("joint_encoder",), "bucket_angle": ("joint_encoder",)}
    joint_of = {"articulation_angle": "articulation", "boom_angle": "boom",
                "bucket_angle": "bucket"}
    for name, (kind, ref) in profile.controller.sources().items():
        if kind != "sensor":
            continue
        try:
            s = suite.sensor(ref)
        except KeyError:
            raise ValueError(f"profile {profile.schema_id}: controller.feedback.{name} needs "
                             f"sensor {ref!r}, not in suite {suite.full_id}") from None
        if s.type not in want[name]:
            raise ValueError(f"controller.feedback.{name}: sensor {ref} is a {s.type}, need "
                             f"{want[name]}")
        if name in joint_of and s.param("joint") != joint_of[name]:
            raise ValueError(f"controller.feedback.{name}: sensor {ref} measures joint "
                             f"{s.param('joint')!r}, need {joint_of[name]!r}")
        worst = 1.0 / s.rate_hz + s.latency_ns / 1e9 + TICK_S
        if worst >= timeout:
            raise ValueError(f"controller.feedback.{name}: sensor {ref} ({s.rate_hz} Hz, latency "
                             f"{s.latency_ns / 1e9:g} s) can be {worst:.3f} s old, at or above "
                             f"controller.sensor_timeout_s {timeout:g} s (the controller would fall "
                             "back); raise sensor_timeout_s or the sensor rate")



def load_bound(profile_id_or_path: str, suite_id: str | None = None,
               env: Mapping[str, str] | None = None) -> tuple[ActuationProfile, SensorSuite]:
    """Load a profile and its suite (the profile's own unless `suite_id` is given) and bind."""
    p = load_profile(find_profile(profile_id_or_path), env=env)
    s = load_suite(find_suite(suite_id or p.sensor_suite))
    bind(p, s, allow_other_suite=suite_id is not None)
    return p, s


__all__ = ["CONFIG_DIR", "LOCAL_DIR", "PROFILE_FORMAT", "PROFILE_FORMATS_ACCEPTED", "SUITE_FORMAT",
           "bind",
           "canonical_sha256", "check_identified_location",
           "core_schemas", "find_profile", "find_suite", "load_bound", "load_profile",
           "load_suite", "profile_from_mapping", "suite_from_mapping"]
