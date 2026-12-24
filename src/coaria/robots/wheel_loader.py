"""Wheel-loader model registry and URDF preparation (no ROS, no simulator imports).

Public model: the CAD loader `cad_wl` (coaria.robots.cad_models, assets/models); wheel-loader
machine packages resolve through `MODELS` by name.
Local descriptions (`local_*`) are not public and are not in the repository; they are registered
only when the local manifest (coaria.local_models, gitignored) lists them, with their numbers,
and an existing directory, and the bridges host them only with the opt-in of
coaria.private_models.

Those xacro files only use `${...}` math expressions (radians, arithmetic). We expand those
with a restricted evaluator instead of depending on ROS xacro, and resolve `package://` URIs to
the local directory (coaria.local_models.resolve_package_uris). Full xacro (macros, includes,
args) is NOT supported and is rejected explicitly.
"""
from __future__ import annotations

import math
import os
import re
import struct
import warnings
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from coaria import local_models
from coaria.robots.bucket_outline import convex_hull_2d, plate_outline_on_inner
from coaria.robots.wheel_suspension import WheelSuspension, add_wheel_suspension
from coaria.terrain.heightfield import BucketGeometry
from coaria.terrain.tool_plates import PLATE_THICKNESS

REPO_ROOT = Path(__file__).resolve().parents[3]

_EXPR = re.compile(r"\$\{([^}]*)\}")
_ALLOWED = {"radians": math.radians, "degrees": math.degrees, "pi": math.pi,
            "sin": math.sin, "cos": math.cos, "sqrt": math.sqrt}


def _eval(expr: str) -> str:
    if not re.fullmatch(r"[\w\s.+\-*/()]*", expr):
        raise ValueError(f"unsupported xacro expression: {expr!r}")
    names = set(re.findall(r"[A-Za-z_]\w*", expr))
    if names - set(_ALLOWED):
        raise ValueError(f"unsupported xacro names {names - set(_ALLOWED)} in {expr!r}")
    return repr(float(eval(expr, {"__builtins__": {}}, _ALLOWED)))


def expand_xacro(text: str, description_dir: Path | None = None) -> str:
    """Expand the `${...}` math and resolve `package://` URIs against `description_dir`
    (None: leave them)."""
    if re.search(r"<xacro:(macro|include|arg|property|if|unless)", text):
        raise ValueError("full xacro features are not supported by the minimal expander")
    text = _EXPR.sub(lambda m: _eval(m.group(1)), text)
    if description_dir is None:
        return text
    return local_models.resolve_package_uris(text, description_dir)


@dataclass(frozen=True, slots=True)
class WheelLoaderSpec:
    name: str
    xacro: str  # local models: unused (the manifest names the file; "" otherwise)
    wheel_radius: float
    spawn_height: float  # base_link z at spawn so that wheels touch ground
    bucket: BucketGeometry
    steer_joint: str = "rear2front"
    boom_joint: str = "front2boom"
    bucket_joint: str = "boom2bucket"
    wheel_joints: tuple[str, ...] = ("rear2left_wheel", "rear2right_wheel",
                                     "front2left_wheel", "front2right_wheel")
    bucket_link: str = "bucket_link"
    base_link: str = "rear_body_link"
    note: str = ""
    cad: str | None = None  # coaria.robots.cad_models name (assets/models)
    local: str | None = None  # coaria.local_models name (xacro from the local manifest)
    # per-model calibration (scripts/calibrate_dig_boom.py, scripts/run_dig.py)
    dig_boom: float = 0.04  # lowest boom angle with the front wheels loaded, bucket clear
    edge_x0: float = 6.0  # cutting-edge x at the start pose (dig pose, base at the origin)
    # spring-damper per wheel (coaria.robots.wheel_suspension); None: wheels fixed to the body
    suspension: WheelSuspension | None = field(default_factory=WheelSuspension)

    def urdf_path(self, out_dir: Path, hollow_bucket: bool = False) -> Path:
        """Expanded URDF for the simulator (with the wheel suspension, if any).

        hollow_bucket: replace the bucket mesh collision (convexified by simulators, which closes
        the opening) with thin box plates along the profile, so particles can enter the bucket.
        """
        p = self._base_urdf_path(out_dir, hollow_bucket)
        if self.suspension is None:
            return p
        text = add_wheel_suspension(p.read_text(encoding="utf-8"), self.wheel_joints,
                                    self.suspension)
        dst = p.with_name(p.stem + "_susp.urdf")
        if not dst.exists() or dst.read_text(encoding="utf-8") != text:
            tmp = dst.with_name(f".{dst.name}.{os.getpid()}.tmp")
            tmp.write_text(text, encoding="utf-8")
            os.replace(tmp, dst)
        return dst

    def _base_urdf_path(self, out_dir: Path, hollow_bucket: bool) -> Path:
        out_dir.mkdir(parents=True, exist_ok=True)
        if self.cad is not None:
            from coaria.robots.cad_models import cad_model, write_urdf
            over = {self.bucket_link: bucket_plates_xml(self.bucket)} if hollow_bucket else None
            return write_urdf(cad_model(self.cad), out_dir, "_hollow" if hollow_bucket else "",
                              over)
        if self.local is None:
            raise ValueError(f"wheel loader {self.name!r} has no description source")
        text = strip_sensor_collisions(local_xacro_text(self.local))
        dst = out_dir / (self.name + ("_hollow" if hollow_bucket else "") + ".urdf")
        if hollow_bucket:
            text = replace_link_collision(text, self.bucket_link, bucket_plates_xml(self.bucket))
        if not dst.exists() or dst.read_text(encoding="utf-8") != text:
            # atomic: parallel jobs share out_dir and must never read a half-written file
            tmp = dst.with_name(f".{dst.name}.{os.getpid()}.tmp")
            tmp.write_text(text, encoding="utf-8")
            os.replace(tmp, dst)
        return dst


def bucket_plates_xml(b: BucketGeometry, thickness: float = PLATE_THICKNESS) -> str:
    """URDF <collision> boxes: one plate per edge of `b.plate_profile_xz` (opening skipped;
    for cad_wl the inner faces on the drawn mid-width inner outline) + two side plates."""
    prof = np.asarray(b.plate_profile_xz)
    out = []
    n = len(prof)
    for k in range(n):
        a, c = prof[k], prof[(k + 1) % n]
        d = c - a
        length = float(np.hypot(*d))
        if length < 0.05:
            continue
        outward = np.array([d[1], -d[0]]) / length  # CCW polygon
        if outward[0] > 0.5:  # faces the opening side
            continue
        mid = (a + c) / 2 - outward * thickness / 2
        pitch = float(np.arctan2(-d[1], d[0]))
        out.append(f'<collision><origin xyz="{mid[0]:.4f} 0 {mid[1]:.4f}" rpy="0 {pitch:.5f} 0"/>'
                   f'<geometry><box size="{length:.4f} {b.width:.4f} {thickness}"/></geometry>'
                   '</collision>')
    lo, hi = prof.min(0), prof.max(0)
    for sy in (-1, 1):
        y = sy * (b.width / 2 - thickness / 2)
        out.append(f'<collision><origin xyz="{(lo[0] + hi[0]) / 2:.4f} {y:.4f} '
                   f'{(lo[1] + hi[1]) / 2:.4f}" rpy="0 0 0"/><geometry><box size="'
                   f'{hi[0] - lo[0]:.4f} {thickness} {hi[1] - lo[1]:.4f}"/></geometry></collision>')
    return "\n".join(out)


SENSOR_LINK = re.compile(r"_(imu|gnss|lidar)_link$")


def strip_sensor_collisions(urdf: str) -> str:
    """Drop the collision geometry of sensor-mount links (IMU / GNSS / LiDAR boxes, mass ~0).

    Genesis merges fixed links into their parent; a bucket IMU box below the bucket pin can then
    stick out below the bucket shell in the dig pose, land on the ground plane and prop the front
    tyres off the ground (seen with an earlier wheel-loader model; the measured values are not
    published). Visuals are kept.
    """
    for name in re.findall(r'<link name="([^"]+)"', urdf):
        if SENSOR_LINK.search(name):
            urdf = replace_link_collision(urdf, name, "")
    return urdf


def replace_link_collision(urdf: str, link: str, collision_xml: str) -> str:
    m = re.search(rf'<link name="{link}">(.*?)</link>', urdf, flags=re.DOTALL)
    if not m:
        raise ValueError(f"link {link} not found")
    body = re.sub(r"<collision>.*?</collision>", "", m.group(1), flags=re.DOTALL)
    return urdf[:m.start(1)] + collision_xml + body + urdf[m.end(1):]


def read_stl_vertices(path: Path) -> np.ndarray:
    data = path.read_bytes()
    if data[:5] == b"solid" and b"facet" in data[:400]:
        v = re.findall(rb"vertex\s+(\S+)\s+(\S+)\s+(\S+)", data)
        return np.asarray(v, dtype=float)
    n = int(np.frombuffer(data[80:84], np.uint32)[0])
    rec = np.frombuffer(data[84:84 + n * 50], dtype=np.dtype(
        [("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    return rec["v"].reshape(-1, 3).astype(float)


def local_xacro_text(name: str) -> str:
    """The expanded xacro of a local manifest model (`coaria.local_models`, key `xacro`)."""
    m = local_models.local_model(name)
    if m is None:
        raise ValueError(f"local model {name!r} is not available (local manifest: "
                         f"{local_models.manifest_path()})")
    return expand_xacro(m.path("xacro").read_text(encoding="utf-8"), m.dir)


def bucket_from_mesh(path: Path, offset, x_min: float, edge_xz, lip_xz,
                     width_margin: float = 0.1) -> BucketGeometry:
    """Envelope = convex hull of the bucket mesh side profile (x>=x_min excludes pin bosses)."""
    v = read_stl_vertices(path) + np.asarray(offset)
    sel = v[v[:, 0] >= x_min]
    hull = convex_hull_2d(sel[:, [0, 2]])
    width = float(v[:, 1].max() - v[:, 1].min()) - 2 * width_margin
    from coaria.robots.bucket_outline import tool_inner_outline
    inner = tool_inner_outline(path, hull, edge_xz, lip_xz, width / 2, offset=offset) \
        if path.exists() else None
    return BucketGeometry(tuple(map(tuple, hull)), tuple(edge_xz), tuple(lip_xz), width,
                          inner_profile_xz=inner)


def _cad_specs() -> dict[str, WheelLoaderSpec]:
    """Wheel loader of assets/models (coaria.robots.cad_models), if present."""
    from coaria.robots.cad_models import CAD_MODELS, CAD_WL_JOINTS, mesh_dir
    m = CAD_MODELS["cad_wl"]
    if not m.available():
        return {}
    import trimesh  # optional dependency (sim extra); geometry only
    v = np.asarray(trimesh.load(mesh_dir(m) / "bucket_visual.stl", force="mesh").vertices)
    sel = v[v[:, 0] >= -0.12]  # without the pin bosses behind the back wall
    hull = convex_hull_2d(sel[:, [0, 2]])
    width = float(np.ptp(v[:, 1])) - 0.2
    # shell outline: the shell near the side plates (|y| > 1 m) has no brackets behind the
    # back wall; the hull above reaches about 0.3 m behind it (x -0.12). The payload drawn
    # there stuck out behind the bucket (2026-12-08), and so did the particles held by
    # collision plates built on the hull (2026-12-18): both use the shell now. T0 ledger
    # unchanged (hull above).
    shell = convex_hull_2d(v[np.abs(v[:, 1]) > 1.0][:, [0, 2]])
    from coaria.robots.bucket_outline import tool_inner_outline
    inner = tool_inner_outline(mesh_dir(m) / "bucket_visual.stl", shell, (1.70, -0.43),
                               (0.59, 0.90), width / 2)
    # collision plates: the curved back wall and the heel between the side plates lie 5-9 cm
    # inside the shell, and particles held by plates on the shell were drawn through them
    # (2026-12-18); the plates' inner faces go on the mid-width inner outline instead
    plates = plate_outline_on_inner(inner, shell, (1.70, -0.43), (0.59, 0.90)) if inner is not None else None
    bucket = BucketGeometry(tuple(map(tuple, hull)), (1.70, -0.43), (0.59, 0.90), width,
                            shell_profile_xz=tuple(map(tuple, shell)), inner_profile_xz=inner,
                            plate_outline_xz=plates)
    # scripts/calibrate_dig_boom.py cad_wl (2026-12-06; rechecked 2026-12-07 with the suspension)
    spec = WheelLoaderSpec(
        "cad_wl", "", wheel_radius=0.8, spawn_height=0.82, bucket=bucket,
        steer_joint=CAD_WL_JOINTS["steer"], boom_joint=CAD_WL_JOINTS["boom"],
        bucket_joint=CAD_WL_JOINTS["bucket"], wheel_joints=CAD_WL_JOINTS["wheels"],
        bucket_link="bucket", base_link="base_link_2", note=m.note, cad="cad_wl",
        dig_boom=0.06, edge_x0=6.42)
    return {spec.name: spec}


def _specs() -> dict[str, WheelLoaderSpec]:
    specs = _cad_specs()
    specs.update(_local_specs())  # local, non-public descriptions (optional)
    return specs


def _local_specs() -> dict[str, WheelLoaderSpec]:
    """The wheel loaders of the local manifest (coaria.local_models), each only if its directory
    exists. Every number comes from the manifest (`WheelLoaderParams`; derived from the local
    meshes, provisional, not manufacturer data); tracked code holds none of them."""
    out = {}
    for name, m in local_models.load_manifest(strict=False).items():
        if not m.available() or m.params is None:
            continue
        p = m.params
        try:
            bucket = bucket_from_mesh(m.path("bucket_mesh"), p.bucket_mesh_offset,
                                      p.bucket_x_min, edge_xz=p.bucket_edge_xz,
                                      lip_xz=p.bucket_lip_xz)
        except (OSError, ValueError, IndexError, struct.error) as e:  # a broken local entry: public models stay
            warnings.warn(f"local model [{name}] skipped: bucket mesh: {e}", RuntimeWarning,
                          stacklevel=2)
            continue
        out[name] = WheelLoaderSpec(
            name, "", wheel_radius=p.wheel_radius, spawn_height=p.spawn_height, bucket=bucket,
            note=p.note, local=name, dig_boom=p.dig_boom, edge_x0=p.edge_x0)
    return out


class _Models(dict):
    """The wheel-loader registry: the built-in specs (iteration, `len`, `sorted` list those
    only), and a wheel-loader machine package (`$COARIA_MACHINE_PATH`) for any other
    name: `MODELS[name]`, `name in MODELS` and `MODELS.get(name)` look the package up
    (`coaria.robots.packaged.package_wheel_loader_spec`). Without the variable no package is
    read."""

    def __missing__(self, name: str) -> WheelLoaderSpec:
        spec = _package_spec(name)
        if spec is None:
            raise KeyError(name)
        return spec

    def __contains__(self, name: object) -> bool:
        return dict.__contains__(self, name) or (isinstance(name, str)
                                                 and _package_spec(name) is not None)

    def get(self, name, default=None):
        return self[name] if name in self else default  # noqa: SIM401 (self.get recurses)


def _package_spec(name: str) -> WheelLoaderSpec | None:
    from coaria.machines.package import find_kind
    if find_kind(name, ("wheel_loader",)) is None:  # cheap: no URDF / mesh work
        return None
    from coaria.robots.packaged import package_wheel_loader_spec
    return package_wheel_loader_spec(name)


MODELS: dict[str, WheelLoaderSpec] = _Models(_specs())
