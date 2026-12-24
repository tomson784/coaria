"""Body-fixed robot cameras ("ego": the forward view a policy on the machine would see).

A mount is a static extrinsic in a frame of the machine (REP-103: x forward, y left, z up),
like the calibration of a camera bolted to a real machine. The camera never tracks the tool:
it moves only with its parent frame (wheel loader rear body, excavator upper structure,
dozer / truck body), so it yaws, pitches and rolls with it.

Parent frames:
- wheel loaders (cad_wl, fleet KinematicLoader): "base" = rear frame, origin at
  the rear-axle centre. The cab is on the rear frame, so this is the operator's / a retrofit
  camera's viewpoint (the bucket moves across the image when steering, as seen from a cab).
- excavators: the upper structure link (`spec.extra["body_link"]`), so the camera swings.
- dozers / trucks: "base" (site / fleet truck frame).

The mounts sit just ahead of the cab roof's front edge, outside the glass (the generic glass
is drawn opaque); the cad_dozer one sits on the hood front instead (blade view). rpy in degrees, positive pitch = nose down. vfov_deg is the vertical field
of view (Genesis `fov`). Mount values are provisional (CPU geometry from the mesh bounds,
tuned by screenshots; docs/interface_contract.md, ポリシー用カメラ). Private models (local_*,
from the local manifest) have no mount.

Pure data (no simulator imports).
"""
from __future__ import annotations

from dataclasses import dataclass

EGO_CAMERA = "ego"


@dataclass(frozen=True)
class CameraMount:
    parent: str  # "base" (machine base frame) or a URDF link name
    xyz: tuple[float, float, float]  # m, in the parent frame
    rpy_deg: tuple[float, float, float]  # deg, roll / pitch (positive = looking down) / yaw
    vfov_deg: float  # vertical field of view
    note: str = ""

    def __post_init__(self) -> None:
        if len(self.xyz) != 3 or len(self.rpy_deg) != 3:
            raise ValueError("CameraMount: xyz and rpy_deg need 3 values")
        if not 1.0 <= float(self.vfov_deg) <= 170.0:
            raise ValueError(f"CameraMount: vfov_deg {self.vfov_deg} out of [1, 170]")
        if not self.parent:
            raise ValueError("CameraMount: empty parent")

    @classmethod
    def from_dict(cls, d: dict) -> CameraMount:
        """From a config mapping {parent, xyz, rpy_deg, vfov_deg[, note]} (unknown keys raise)."""
        unknown = set(d) - {"parent", "xyz", "rpy_deg", "vfov_deg", "note"}
        if unknown:
            raise ValueError(f"CameraMount: unknown keys {sorted(unknown)}")
        return cls(parent=str(d.get("parent", "base")),
                   xyz=tuple(float(v) for v in d["xyz"]),
                   rpy_deg=tuple(float(v) for v in d.get("rpy_deg", (0.0, 0.0, 0.0))),
                   vfov_deg=float(d.get("vfov_deg", 60.0)), note=str(d.get("note", "")))


EGO_MOUNTS: dict[str, CameraMount] = {
    # wheel loaders: parent = rear frame (rear-axle centre)
    "cad_wl": CameraMount("base", (1.78, 0.0, 2.60), (0.0, 12.0, 0.0), 62.0,
                          "roof front overhang x <= 1.70, z 2.45..2.65"),
    # excavators: parent = upper structure (rotates with swing)
    "cad_backhoe": CameraMount("swing_link", (0.85, 0.40, 1.70), (0.0, 22.0, 0.0), 72.0,
                               "cab glass y 0.09..0.72, front x 0.77, roof 2.19 (machine)"),
    "cad_backhoe20": CameraMount("swing_link", (1.85, 0.90, 1.55), (0.0, 22.0, 0.0), 72.0,
                                 "cab x 0.1..1.8, y 0.45..1.36 (left of the boom), front glass "
                                 "x 1.78, roof 1.94 above swing_link (3.04 machine); as "
                                 "cad_backhoe: just ahead of the front glass, under the visor"),
    # dozers: parent = body
    # on the hood front (hood top z 1.9 at x 1.83): from the roof front edge (0.6, 0, 2.95)
    # the precleaner, stack and lift cylinders hid the blade in the push (screenshot); at
    # pitch 25 / vfov 70 the blade top (about x 2.4, z 1.1) stayed below the image (demo
    # video), so pitch 42 / vfov 75: blade top in the lower image, horizon near the top
    "cad_dozer": CameraMount("base", (1.95, 0.0, 2.30), (0.0, 42.0, 0.0), 75.0,
                             "hood front; blade top and windrow in the lower image"),
    # dump trucks: truck frame (on the ground under the bed centre, x toward the cab)
    "cad_truck": CameraMount("base", (5.05, 0.0, 2.70), (0.0, 10.0, 0.0), 55.0,
                             "windscreen x <= 4.966, z 2.06..2.83; visor z >= 2.9"),
}


def ego_mount(model: str, override: CameraMount | dict | None = None) -> CameraMount:
    """Mount of the ego camera of `model`; `override` (a CameraMount or its dict form, e.g.
    a calibrated real-machine extrinsic) replaces the default. Raises ValueError for a model
    without a mount (private models never have one)."""
    if override is not None:
        return override if isinstance(override, CameraMount) else CameraMount.from_dict(override)
    if model not in EGO_MOUNTS:  # a machine package's [cameras.ego]
        from coaria.robots.packaged import package_ego_mount
        m = package_ego_mount(model)
        if m is not None:
            return m
    try:
        return EGO_MOUNTS[model]
    except KeyError:
        raise ValueError(f"no '{EGO_CAMERA}' camera mount for model {model!r} "
                         f"(defined: {sorted(EGO_MOUNTS)})") from None
