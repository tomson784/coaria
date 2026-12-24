"""Body-fixed LiDAR mounts.

A mount is a static extrinsic of the LiDAR frame (REP-103: x forward, y left, z up; azimuth 0
along +x) in a frame of the machine, like the calibration of a sensor bolted to a real machine.
Same parents as the ego cameras (coaria.robots.camera_mounts):

- wheel loader (cad_wl): "base" = rear frame (the base link, as the ego camera:
  origin at the rear-axle centre). The bridge publishes the mount in `rear_body` (the ground
  point under the rear-axle centre), i.e. shifted by the base link's height above the ground.
- cad_backhoe: "swing_link" (upper structure, swings with the cab; at q = 0 it is 0.4 m above
  the machine base and turned to the machine axes by the CAD normalisation); cad_backhoe20 the
  same (1.1 m above the base).
- cad_dozer / cad_truck: "base" (site machine frame; cad_truck: on the ground under the bed
  centre, x toward the cab).

The `roof` mounts sit level (rpy 0) about 0.15 m above the cab roof, from the public model
geometry only (camera_mounts notes; for the CAD models the mesh bounds of the roof bodies in
the normalised link frames, as the cab paint boxes of coaria.robots.cad_models). Private
models (local_*, from the local manifest) have no mount. Values are provisional (not a real sensor
installation).
cad_wl also has a `rear` mount (an example of a machine with two LiDARs, front and rear;
the `roof` mount stands for the front one in the example remap table wl_example_names), level,
at the rear end of the rear frame, likewise from the public mesh only.

rpy_deg follows the URDF / `coaria.robots.kinematics.rpy_matrix` convention (as the camera
mounts): R = Rz(yaw) @ Ry(pitch) @ Rx(roll), i.e. roll about x, then pitch about the fixed y,
then yaw about the fixed z (equivalently intrinsic yaw, pitch, roll).

Pure data (no simulator imports).
"""
from __future__ import annotations

from dataclasses import dataclass

ROOF_LIDAR = "roof"
REAR_LIDAR = "rear"  # second LiDAR (cad_wl only)


@dataclass(frozen=True)
class LidarMount:
    parent: str  # "base" (machine base frame) or a URDF link name
    xyz: tuple[float, float, float]  # m, in the parent frame
    rpy_deg: tuple[float, float, float] = (0.0, 0.0, 0.0)  # deg, roll / pitch / yaw
    note: str = ""

    def __post_init__(self) -> None:
        if len(self.xyz) != 3 or len(self.rpy_deg) != 3:
            raise ValueError("LidarMount: xyz and rpy_deg need 3 values")
        if not self.parent:
            raise ValueError("LidarMount: empty parent")

    @classmethod
    def from_dict(cls, d: dict) -> LidarMount:
        """From a config mapping {parent, xyz[, rpy_deg, note]} (unknown keys raise)."""
        unknown = set(d) - {"parent", "xyz", "rpy_deg", "note"}
        if unknown:
            raise ValueError(f"LidarMount: unknown keys {sorted(unknown)}")
        return cls(parent=str(d.get("parent", "base")),
                   xyz=tuple(float(v) for v in d["xyz"]),
                   rpy_deg=tuple(float(v) for v in d.get("rpy_deg", (0.0, 0.0, 0.0))),
                   note=str(d.get("note", "")))


LIDAR_MOUNTS: dict[str, dict[str, LidarMount]] = {
    # wheel loaders: parent = rear frame (base link: rear-axle centre)
    "cad_wl": {ROOF_LIDAR: LidarMount(
        "base", (1.05, 0.0, 2.77),
        note="roof plate x 0.2..1.7 z <= 2.53, roof unit x 0.75..1.35 top 2.62: unit centre, "
             "0.15 above (beacon x 0.54..0.67 top 2.67 and the antenna at y 0.62 aside)"),
               # second LiDAR (opt-in `--lidars roof,rear`): rear end of the rear frame
               REAR_LIDAR: LidarMount(
        "base", (-1.9, 0.0, 1.25),
        note="hood top 1.55 at x -0.6..0.1 falling to 1.16 at its rear edge x -1.7, counterweight "
             "top 0.6 at x -2.2..-1.8 (vertical rays on the public mesh, base frame): behind the "
             "hood edge on a virtual bracket 0.65 above the counterweight, 2.05 above the "
             "ground; 0.3 behind the gnss_rear antenna of the cad_wl suites")},
    # excavator: parent = upper structure (swings)
    "cad_backhoe": {ROOF_LIDAR: LidarMount(
        "swing_link", (0.35, 0.40, 1.94),
        note="cab glass x -0.06..0.77, y 0.09..0.72 (left of the boom), roof 2.185 in the "
             "machine frame = 1.785 in swing_link (0.4 above the base): cab centre, 0.15 above")},
    "cad_backhoe20": {ROOF_LIDAR: LidarMount(
        "swing_link", (0.95, 0.90, 2.09),
        note="cab x 0.1..1.8, y 0.45..1.36 (left of the boom), roof 1.94 in swing_link (1.1 "
             "above the base, 3.04 in the machine frame; work lights x 1.55..1.67 up to 2.04): "
             "cab centre, 0.15 above")},
    # dozer / dump truck: parent = body
    "cad_dozer": {ROOF_LIDAR: LidarMount(
        "base", (-0.15, 0.0, 3.05),
        note="cab x -0.85..0.45, roof z <= 2.79, roof unit x -0.7..0.0 top 2.9: 0.15 above "
             "the unit, ahead of the beacon (x -0.41..-0.29, top 3.0)")},
    "cad_truck": {ROOF_LIDAR: LidarMount(
        "base", (4.0, 0.0, 3.13),
        note="cab shell x 2.9..5.02, roof 2.95, highest roof part 2.985 at x 4.5..4.75: cab "
             "centre, 0.15 above (exhaust stack at x 3.1, y 0.9 up to 3.45)")},
}


def lidar_mount(model: str, name: str = ROOF_LIDAR,
                override: LidarMount | dict | None = None) -> LidarMount:
    """Mount `name` of the LiDAR on `model`; `override` (a LidarMount or its dict form, e.g. a
    calibrated real-machine extrinsic) replaces the default. Raises ValueError for an unknown
    model or mount name (private models never have one)."""
    if override is not None:
        return override if isinstance(override, LidarMount) else LidarMount.from_dict(override)
    try:
        mounts = LIDAR_MOUNTS[model]
    except KeyError:
        from coaria.robots.packaged import package_lidar_mounts
        mounts = package_lidar_mounts(model)  # a machine package's [lidars.*]
    if mounts is None:
        raise ValueError(f"no LiDAR mounts for model {model!r} "
                         f"(defined: {sorted(LIDAR_MOUNTS)})")
    try:
        return mounts[name]
    except KeyError:
        raise ValueError(f"no LiDAR mount {name!r} for model {model!r} "
                         f"(defined: {sorted(mounts)})") from None


__all__ = ["LIDAR_MOUNTS", "REAR_LIDAR", "ROOF_LIDAR", "LidarMount", "lidar_mount"]
