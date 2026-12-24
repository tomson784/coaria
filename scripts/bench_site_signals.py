"""Site-machine helpers shared by the ROS 2 bridge benchmarks (bench_ros2_bridge.py,
bench_ros2_genesis_rtf.py).

The site machines (cad_backhoe, cad_dozer, cad_truck) take joint-level commands behind the
`sample_skid_drive` converter (`sample_skid_drive/0.1`: vehicle_speed, yaw_rate,
`<work joint>_rate`). The benchmarks send a small FIXED periodic test signal (not a tuned
motion): travel held at 0 (the machine stays where it is, as the wheel loader's brake-held
script), the first work joint's rate switching sign every 100 commands (starting negative),
the second one's every 50 commands (starting positive), each at a quarter of its rate limit;
further work joints held at 0. ROS-free and Genesis-free (pure schema arithmetic).
"""
from __future__ import annotations

import argparse
import sys

SITE_MODELS = ("cad_backhoe", "cad_dozer", "cad_truck")
SITE_MOTIONS = ("kinematic", "dynamic")  # motion models (was "physical")
SITE_DYNAMICS = SITE_MOTIONS  # deprecated name
_LEGACY_MOTION = {"physical": "dynamic"}  # = coaria.core.naming.LEGACY_MOTION (no import here)
SITE_CONVERTERS = ("sample_skid_drive",)  # the only converter whose inputs the signal knows


def is_site(model: str) -> bool:
    return model in SITE_MODELS


def default_namespace(model: str) -> str:
    """Bridge topic namespace: `wheel_loader` (unchanged) or the site machine's short name
    (`backhoe`, `dozer`, `truck`, as in docs/ros2.md §16.6)."""
    return model.removeprefix("cad_") if is_site(model) else "wheel_loader"


def site_command_schema(model: str, converter: str = "sample_skid_drive"):
    """The command schema the bridge exposes for `model` with `converter` (built from the same
    MachineInfo as `coaria.backends.site_joint.site_machine_info`, without a simulator)."""
    from coaria.backends.site_joint import drive_layout, site_joint_schema
    from coaria.joint_io import MachineInfo, load_converter
    from coaria.robots.site_machines import site_machine
    if converter not in SITE_CONVERTERS:
        raise ValueError(f"converter {converter!r}: the bench signal knows {SITE_CONVERTERS}")
    s = site_machine(model)
    lay = drive_layout(model)
    info = MachineInfo(model, site_joint_schema(model), tuple(s.joints[r] for r in s.joints),
                       lay.names, lay.radius, wheel_sides=lay.sides, track=lay.track)
    return load_converter(converter, info).schema


def work_channels(schema) -> list:
    """The work-joint rate channels of a `sample_skid_drive` schema, in schema order."""
    return [c for c in schema.inputs if c.name not in ("vehicle_speed", "yaw_rate")]


def site_values(k: int, schema, vehicle_speed: float = 0.0) -> dict[str, float]:
    """Command k of the fixed site test signal (deterministic; see the module docstring)."""
    out = {"vehicle_speed": vehicle_speed, "yaw_rate": 0.0}
    work = work_channels(schema)
    if work:
        out[work[0].name] = 0.25 * work[0].hi * (-1.0 if (k // 100) % 2 == 0 else 1.0)
    if len(work) > 1:
        out[work[1].name] = 0.25 * work[1].hi * (1.0 if (k // 50) % 2 == 0 else -1.0)
    return out


def site_outputs(schema, names, values) -> tuple[float | str, float | str]:
    """(position of the first work joint, of the second; "" when absent) from feedback names /
    values; recorded in the final_boom / final_bucket columns of the RTF CSV."""
    o = dict(zip(names, values, strict=True))
    work = [c.name.removesuffix("_rate") for c in work_channels(schema)]
    pos = [round(float(o[f"{j}_position"]), 4) if f"{j}_position" in o else ""
           for j in work[:2]] + ["", ""]
    return pos[0], pos[1]


def add_site_motion_args(p: argparse.ArgumentParser) -> None:
    """`--site-motion {kinematic,dynamic}` and its deprecated spelling `--site-dynamics`
    (hidden, old value "physical" accepted). Call `resolve_site_motion` after
    parsing. Plain argparse: these benchmarks also run where coaria is not importable."""
    p.add_argument("--site-motion", default=None, choices=SITE_MOTIONS,
                   help="site machines: motion model kinematic (default) or dynamic")
    p.add_argument("--site-dynamics", dest="site_dynamics_old", default=None,
                   choices=[*SITE_MOTIONS, *_LEGACY_MOTION], help=argparse.SUPPRESS)


def resolve_site_motion(p: argparse.ArgumentParser, a: argparse.Namespace) -> None:
    """Fold the deprecated `--site-dynamics` into `a.site_motion` (both = parser error)."""
    old = a.site_dynamics_old
    if old is not None:
        if a.site_motion is not None:
            p.error("--site-motion and its deprecated spelling --site-dynamics given; "
                    "use --site-motion only")
        print("warning: --site-dynamics is deprecated, use --site-motion (physical -> dynamic)",
              file=sys.stderr)
        a.site_motion = _LEGACY_MOTION.get(old, old)
    if a.site_motion is None:
        a.site_motion = "kinematic"


# the bridge's --render-mode values ("async" was the old name of "auto")
RENDER_MODES = ("auto", "sync", "deferred", "split")
_LEGACY_RENDER_MODE = {"async": "auto"}  # = coaria.core.naming.BRIDGE_RENDER_MODE_LEGACY


def add_render_mode_arg(p: argparse.ArgumentParser, help: str) -> None:
    """The bridge's `--render-mode` (default "auto"; the old value "async" is accepted, hidden
    from the help). Call `resolve_render_mode` after parsing."""
    p.add_argument("--render-mode", default="auto",
                   choices=[*RENDER_MODES, *_LEGACY_RENDER_MODE],
                   metavar="{" + ",".join(RENDER_MODES) + "}", help=help)


def resolve_render_mode(a: argparse.Namespace) -> None:
    """Map the deprecated `--render-mode async` to "auto" (one warning line)."""
    if a.render_mode in _LEGACY_RENDER_MODE:
        print("warning: deprecated value for --render-mode (async -> auto)", file=sys.stderr)
        a.render_mode = _LEGACY_RENDER_MODE[a.render_mode]


def site_bridge_args(a) -> list[str]:
    """Bridge options of a site machine run (`a`: joint_converter, site_motion)."""
    return ["--joint-converter", a.joint_converter, "--site-motion", a.site_motion]
