"""Dump truck description (10 t class road truck, cab-over, 3 axles) for loading demos.

`DumpTruckSpec` holds the bed / cab / axle dimensions the loading policies, the T0 vessel load
and the simplified physics body (`truck_urdf`: boxes and cylinders) use. The only truck is
`cad_truck` (assets/models), measured from its meshes.
Pure NumPy, no simulator imports. Truck frame: origin on the ground under the bed centre,
x towards the cab, z up.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class DumpTruckSpec:
    name: str
    bed_x: tuple[float, float]  # inner floor, m
    bed_y: tuple[float, float]
    floor_z: float
    side_height: float  # rim = floor + side height
    wall: float
    guard_height: float  # front protector above the floor
    cab_x: tuple[float, float]
    cab_width: float
    cab_z: tuple[float, float]
    wheel_radius: float
    axles_x: tuple[float, ...]
    track: float
    nominal_payload_kg: float = 10_000.0
    # top of the drawn bed floor when it differs from `floor_z` (the load ledger's floor); the
    # physics floor plate is put up to it so a bucket rests on the floor that is drawn
    floor_top_z: float | None = None

    @property
    def floor_plate_top_z(self) -> float:
        return self.floor_z if self.floor_top_z is None else self.floor_top_z

    @property
    def rim_z(self) -> float:
        return self.floor_z + self.side_height

    @property
    def bed_box(self):
        return self.bed_x, self.bed_y, self.floor_z

    @property
    def wall_heights(self) -> tuple[float, float, float, float]:
        """Wall heights above the floor at bed_x[0] (tailgate), bed_x[1] (front guard), bed_y[0],
        bed_y[1] (side boards), for `VesselLoad(..., wall_heights=...)`."""
        return self.side_height, self.guard_height, self.side_height, self.side_height

    @property
    def outer_half_width(self) -> float:
        return self.bed_y[1] + self.wall + 0.07  # side boards + rails

    @property
    def bed_volume(self) -> float:
        """Struck volume of the bed (level with the rim)."""
        return (self.bed_x[1] - self.bed_x[0]) * (self.bed_y[1] - self.bed_y[0]) \
            * self.side_height

    def collision_boxes(self) -> list[tuple[tuple[float, float, float], tuple[float, float, float]]]:
        """(centre, size) boxes in the truck frame: chassis + wheels envelope and cab. The bed
        walls above the chassis are not colliders (the loader bucket passes over them)."""
        x0 = min(self.bed_x[0] - self.wall, min(self.axles_x) - self.wheel_radius)
        x1 = self.cab_x[1]
        w = 2 * self.outer_half_width
        return [(((x0 + x1) / 2, 0.0, self.floor_z / 2), (x1 - x0, w, self.floor_z)),
                (((self.cab_x[0] + self.cab_x[1]) / 2, 0.0, (self.cab_z[0] + self.cab_z[1]) / 2),
                 (self.cab_x[1] - self.cab_x[0], self.cab_width, self.cab_z[1] - self.cab_z[0]))]


# dump truck of assets/models (coaria.robots.cad_models "cad_truck"), measured from its meshes
# (2026-12-06): bed floor 5.3 x 2.34 m inside, floor 1.15 m, sides 0.72 m, front guard 1.52 m,
# axles at +3.6 / -0.15 / -1.45 m from the bed centre (truck frame = the model's base frame)
CAD_TRUCK = DumpTruckSpec(
    name="cad_truck", bed_x=(-2.65, 2.65), bed_y=(-1.17, 1.17), floor_z=1.15, side_height=0.72,
    wall=0.075, guard_height=1.52, cab_x=(2.80, 4.98), cab_width=2.96, cab_z=(0.90, 3.45),
    wheel_radius=0.525, axles_x=(3.60, -0.15, -1.45), track=1.86,
    floor_top_z=1.20)  # the CAD floor plate is 1.15..1.20 m (2026-12-17)

class _Trucks(dict):
    """The truck registry: the built-in specs (iteration lists those only), and a dump-truck
    machine package (`$COARIA_MACHINE_PATH`) for any other name (`TRUCKS[name]`,
    `name in TRUCKS`, `TRUCKS.get`; `coaria.robots.packaged.package_truck_spec`)."""

    def __missing__(self, name: str) -> DumpTruckSpec:
        spec = _package_truck(name)
        if spec is None:
            raise KeyError(name)
        return spec

    def __contains__(self, name: object) -> bool:
        return dict.__contains__(self, name) or (isinstance(name, str)
                                                 and _package_truck(name) is not None)

    def get(self, name, default=None):
        return self[name] if name in self else default  # noqa: SIM401 (self.get recurses)


def _package_truck(name: str) -> DumpTruckSpec | None:
    from coaria.machines.package import find_kind
    if find_kind(name, ("dump_truck",)) is None:
        return None
    from coaria.robots.packaged import package_truck_spec
    return package_truck_spec(name)


TRUCKS: dict[str, DumpTruckSpec] = _Trucks({"cad_truck": CAD_TRUCK})


def truck_spec(name: str) -> DumpTruckSpec:
    """The truck `name` of `TRUCKS` (or a dump-truck machine package); an unknown name raises
    ValueError."""
    try:
        return TRUCKS[name]
    except KeyError:
        raise ValueError(f"unknown truck {name!r} (choose from {sorted(TRUCKS)}, or a dump-truck "
                         "machine package on $COARIA_MACHINE_PATH)") from None


def tipping_bed(name: str) -> TippingBed:
    """The bed hinge of the physical site truck `name`: cad_truck's (`TippingBed()`) or a
    dump-truck machine package's vessel joint."""
    if name == "cad_truck":
        return TippingBed()
    from coaria.robots.packaged import package_tipping_bed
    bed = package_tipping_bed(name)
    if bed is None:
        raise ValueError(f"no tipping bed for truck {name!r}")
    return bed


def pose_matrix(x: float, y: float, yaw: float) -> np.ndarray:
    T = np.eye(4)
    c, s = np.cos(yaw), np.sin(yaw)
    T[:2, :2] = [[c, -s], [s, c]]
    T[:2, 3] = (x, y)
    return T


@dataclass(frozen=True)
class Suspension:
    """Independent vertical spring-damper per wheel (prismatic joint `susp_<axle>_<side>`).

    Provisional values, not from a product: spring rates set so that each wheel sinks
    `sag_full` m with the nominal payload in the bed, damping ratio `zeta` on the corner mass."""
    sag_full: float = 0.10  # m, static sag at nominal payload
    ref_payload_fraction: float = 0.5  # design ride height (spring origin) at this payload
    zeta: float = 0.4
    bump: float = 0.15  # m, compression travel above the design ride height
    droop: float = 0.06  # m, extension travel below the unloaded spring length
    hub_mass: float = 150.0  # unsprung axle mass per wheel (plus the wheel)
    payload_x: float = 0.0  # payload centre of mass in the truck frame (bed centre)


DEFAULT_SUSPENSION = Suspension()


@dataclass(frozen=True)
class TippingBed:
    """Bed on a rear hinge (physical site truck): revolute joint `bed_tip` about the
    truck y axis at `hinge` (x, z in the truck frame); negative q tips the bed up (front rises),
    as the CAD `bed_joint`. The bed link frame is the hinge with the truck axes at q = 0 (the CAD
    `bed` link frame of cad_truck). Its colliders are the hollow bed of the spec (floor plate and
    walls, `bed_collision_boxes`), the `payload` link hangs from the bed. `mass`: bed + tailgate
    (cad_truck URDF 1800 + 250 kg).
    The joint effort here is only the URDF value; the torque limit is set after the build."""
    hinge: tuple[float, float] = (-2.30, 1.075)
    mass: float = 2050.0
    lower: float = -0.872664626
    upper: float = 0.0
    damping: float = 0.0


def _chassis_com_x(spec: DumpTruckSpec) -> float:
    x0 = min(spec.bed_x[0] - spec.wall, min(spec.axles_x) - spec.wheel_radius)
    return (x0 + spec.cab_x[1]) / 2 + 0.5


def wheel_static_loads(spec: DumpTruckSpec, empty_mass: float, payload: float,
                       payload_x: float = 0.0, g: float = 9.81) -> np.ndarray:
    """Static vertical load per wheel (N), per axle in `spec.axles_x` order: lever rule between
    the front axle and the centroid of the rear axle group (shared equally by its wheels)."""
    ax = np.asarray(spec.axles_x, float)
    front = int(np.argmax(ax))
    rear = [k for k in range(len(ax)) if k != front]
    xr = float(np.mean(ax[rear]))
    wb = ax[front] - xr
    out = np.zeros(len(ax))
    for m, x in ((empty_mass, _chassis_com_x(spec)), (payload, payload_x)):
        f = m * g * (x - xr) / wb
        out[front] += f / 2
        out[rear] += (m * g - f) / (2 * len(rear))
    return out


def suspension_params(spec: DumpTruckSpec, susp: Suspension, empty_mass: float = 9000.0
                      ) -> list[dict]:
    """Per axle: spring rate k (N/m), damping c (N s/m), spring pre-extension `offset` (m, the
    wheel hangs this far below its design position when the spring is free) and limits."""
    full = wheel_static_loads(spec, empty_mass, spec.nominal_payload_kg, susp.payload_x)
    ref = wheel_static_loads(spec, empty_mass,
                             spec.nominal_payload_kg * susp.ref_payload_fraction, susp.payload_x)
    out = []
    for f_full, f_ref in zip(full, ref, strict=True):
        k = f_full / susp.sag_full
        offset = f_ref / k
        c = 2 * susp.zeta * float(np.sqrt(k * f_ref / 9.81))
        out.append({"k": float(k), "c": c, "offset": float(offset),
                    "lower": -susp.droop, "upper": float(offset + susp.bump)})
    return out


def _inertial_link(name: str, mass: float, xyz, box) -> str:
    """Link with mass only (no geometry): inertia of a solid box of size `box`."""
    a, b, c = box
    return (f'<link name="{name}"><inertial><origin xyz="{xyz[0]} {xyz[1]} {xyz[2]}" rpy="0 0 0"/>'
            f'<mass value="{mass}"/><inertia ixx="{mass * (b * b + c * c) / 12:.4f}" ixy="0" ixz="0" '
            f'iyy="{mass * (a * a + c * c) / 12:.4f}" iyz="0" izz="{mass * (a * a + b * b) / 12:.4f}"/>'
            '</inertial></link>')


# bed floor plate thickness of the physics colliders (m). >= the tunnelling bound of the work-link
# colliders (docs/contacts.md: worst work-link travel per substep about 1.75 cm)
BED_FLOOR_THICKNESS = 0.10


def bed_collision_boxes(spec: DumpTruckSpec) -> list[
        tuple[str, tuple[float, float, float], tuple[float, float, float]]]:
    """(label, centre, size) of the hollow bed of `truck_urdf` in the truck frame:
    floor (a plate `BED_FLOOR_THICKNESS` thick below the drawn floor top
    `floor_plate_top_z` (= `floor_z` unless `floor_top_z` is set; cad_truck 1.20 m), the inner floor `bed_x` x `bed_y`), tailgate and front_guard (`wall` thick outside
    the inner floor, the front guard from the floor up to `guard_height`), side_left /
    side_right (side boards with rails, from the inner floor edge out to `outer_half_width`,
    floor to rim). The walls are the planner / clash-monitor part boxes
    (`clearance.truck_part_boxes`). The outline is the earlier solid bed box (floor to rim, out
    to the walls); only the inside of the bed above the floor is now empty."""
    (x0, x1), (y0, y1), fz = spec.bed_box
    w, ow, rim = spec.wall, spec.outer_half_width, spec.rim_z
    gt = fz + spec.guard_height
    sw = ow - y1  # side board + rail thickness
    ft = BED_FLOOR_THICKNESS
    return [
        ("floor", ((x0 + x1) / 2, (y0 + y1) / 2, spec.floor_plate_top_z - ft / 2),
         (x1 - x0, y1 - y0, ft)),
        ("tailgate", (x0 - w / 2, 0.0, (fz + rim) / 2), (w, 2 * ow, rim - fz)),
        ("front_guard", (x1 + w / 2, 0.0, (fz + gt) / 2), (w, 2 * ow, gt - fz)),
        ("side_left", ((x0 + x1) / 2, y1 + sw / 2, (fz + rim) / 2), (x1 - x0 + 2 * w, sw, rim - fz)),
        ("side_right", ((x0 + x1) / 2, -y1 - sw / 2, (fz + rim) / 2),
         (x1 - x0 + 2 * w, sw, rim - fz))]


def _bed_envelope(spec: DumpTruckSpec) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """(centre, size) of the bed envelope (floor to rim, out to the walls): the inertia box of the
    tipping bed link (the solid bed collider of the earlier version; mass and inertia unchanged)."""
    return (((spec.bed_x[0] + spec.bed_x[1]) / 2, 0.0, (spec.floor_z + spec.rim_z) / 2),
            (spec.bed_x[1] - spec.bed_x[0] + 2 * spec.wall, 2 * spec.outer_half_width,
             spec.side_height))


def truck_collision_boxes(spec: DumpTruckSpec, clearance: float = 0.55) -> list[
        tuple[str, tuple[float, float, float], tuple[float, float, float]]]:
    """(label, centre, size) of the collision boxes of `truck_urdf` in the truck frame: frame
    (ground clearance to the floor level), the hollow bed (`bed_collision_boxes`: floor plate,
    tailgate, front guard from the floor to its top, side boards) and cab. Until 2026-12-16 the
    bed was one solid box from the floor to the rim (a bucket lowered into the bed stopped at rim
    height); the clash monitor uses the same parts (`clearance.truck_part_boxes(floor=True)`)."""
    x0 = min(spec.bed_x[0] - spec.wall, min(spec.axles_x) - spec.wheel_radius)
    x1 = spec.cab_x[1]
    w = 2 * spec.outer_half_width
    return [
        ("frame", ((x0 + x1) / 2, 0.0, (clearance + spec.floor_z) / 2),
         (x1 - x0, w - 0.3, spec.floor_z - clearance)),
        *bed_collision_boxes(spec),
        ("cab", ((spec.cab_x[0] + spec.cab_x[1]) / 2, 0.0, (spec.cab_z[0] + spec.cab_z[1]) / 2),
         (spec.cab_x[1] - spec.cab_x[0], spec.cab_width, spec.cab_z[1] - spec.cab_z[0]))]


def truck_urdf(spec: DumpTruckSpec, empty_mass: float = 9000.0, wheel_mass: float = 180.0,
               tyre_width: float = 0.40, clearance: float = 0.55,
               suspension: Suspension | None = DEFAULT_SUSPENSION,
               tipping_bed: TippingBed | None = None) -> str:
    """URDF of the truck as a physical body: chassis (frame, hollow bed (floor plate, tailgate,
    front guard, side boards), cab boxes: `truck_collision_boxes`) and six rigid wheels
    on continuous joints (`wheel_<axle>_<left|right>`), driven by wheel velocity. Base frame as
    the truck frame (origin on the ground under the bed centre). No steering linkage.

    With `suspension`, each wheel hangs from a hub on a vertical prismatic joint
    `susp_<axle>_<side>` (q > 0: compression; damping in the URDF, the spring rate is set after
    build: `suspension_params(...)[axle]["k"]`, rest at q = 0). A `payload` link (fixed to the
    chassis, kept unmerged) carries the bed load mass (set at run time). `suspension=None`: the
    earlier rigid wheels on a rigid chassis.

    With `tipping_bed` (needs `suspension`), the bed boxes (floor, walls) are on a `bed` link on the
    revolute joint `bed_tip` (see `TippingBed`; its inertia is that of the bed envelope, a solid
    box floor to rim), the `payload` link is fixed to the bed and the chassis keeps
    `empty_mass - tipping_bed.mass`. Without it the output is unchanged."""
    x0 = min(spec.bed_x[0] - spec.wall, min(spec.axles_x) - spec.wheel_radius)
    x1 = spec.cab_x[1]
    w = 2 * spec.outer_half_width
    named = truck_collision_boxes(spec, clearance)
    bed_labels = {n for n, _, _ in bed_collision_boxes(spec)}
    boxes = [(c, sz) for _, c, sz in named]
    on_bed = [(c, sz) for n, c, sz in named if n in bed_labels]
    on_chassis = [(c, sz) for n, c, sz in named if n not in bed_labels]
    def _col(bxs, dx=0.0, dz=0.0):
        return "".join(f'<collision><origin xyz="{c[0] - dx:.3f} {c[1]:.3f} {c[2] - dz:.3f}" '
                       f'rpy="0 0 0"/><geometry><box size="{s[0]:.3f} {s[1]:.3f} {s[2]:.3f}"/>'
                       '</geometry></collision>' for c, s in bxs)
    if tipping_bed is not None and suspension is None:
        raise ValueError("tipping_bed needs the suspension layout (payload link)")
    tb = tipping_bed
    # tipping: frame + cab on the chassis, the bed floor and walls on the bed link
    col = _col(boxes if tb is None else on_chassis)
    m_ch = empty_mass if tb is None else empty_mass - tb.mass
    L, W, H = x1 - x0, w, spec.cab_z[1]
    chassis = (f'<link name="chassis">{col}<inertial><origin xyz="{(x0 + x1) / 2 + 0.5:.3f} 0 1.0" '
               f'rpy="0 0 0"/><mass value="{m_ch:.0f}"/><inertia ixx="{m_ch * (W * W + H * H) / 12:.0f}"'
               f' ixy="0" ixz="0" iyy="{m_ch * (L * L + H * H) / 12:.0f}" iyz="0" '
               f'izz="{m_ch * (L * L + W * W) / 12:.0f}"/></inertial></link>')
    r = spec.wheel_radius
    iw = wheel_mass * r * r / 2  # about the axle; across: m (3 r^2 + w^2) / 12
    ia = wheel_mass * (3 * r * r + tyre_width ** 2) / 12
    links, joints = [], []
    sp = suspension_params(spec, suspension, empty_mass) if suspension else None
    if tb is not None:  # bed on the rear hinge; boxes and inertia in the hinge frame
        hx, hz = tb.hinge
        (bc, bs) = _bed_envelope(spec)
        bm = tb.mass
        links.append(f'<link name="bed">{_col(on_bed, hx, hz)}<inertial><origin '
                     f'xyz="{bc[0] - hx:.3f} 0 {bc[2] - hz:.3f}" rpy="0 0 0"/><mass value="{bm:.0f}"/>'
                     f'<inertia ixx="{bm * (bs[1] ** 2 + bs[2] ** 2) / 12:.1f}" ixy="0" ixz="0" '
                     f'iyy="{bm * (bs[0] ** 2 + bs[2] ** 2) / 12:.1f}" iyz="0" '
                     f'izz="{bm * (bs[0] ** 2 + bs[1] ** 2) / 12:.1f}"/></inertial></link>')
        joints.append(f'<joint name="bed_tip" type="revolute"><origin xyz="{hx:.4f} 0 {hz:.4f}" '
                      'rpy="0 0 0"/><parent link="chassis"/><child link="bed"/><axis xyz="0 1 0"/>'
                      f'<limit lower="{tb.lower:.9g}" upper="{tb.upper:.9g}" effort="1e7" '
                      f'velocity="1"/><dynamics damping="{tb.damping:.1f}"/></joint>')
        # payload at the bed link origin: its centre of mass is set in the bed frame at run time
        links.append(_inertial_link("payload", 1.0, (0.0, 0.0, 0.0), (0.1, 0.1, 0.1)))
        joints.append('<joint name="payload" type="fixed"><origin xyz="0 0 0" rpy="0 0 0"/>'
                      '<parent link="bed"/><child link="payload"/></joint>')
    elif suspension:
        links.append(_inertial_link("payload", 1.0, (0.0, 0.0, 0.0), (0.1, 0.1, 0.1)))
        joints.append(f'<joint name="payload" type="fixed"><origin xyz="{suspension.payload_x:.3f} 0 '
                      f'{spec.floor_z + 0.35:.3f}" rpy="0 0 0"/><parent link="chassis"/>'
                      '<child link="payload"/></joint>')
    for k, ax in enumerate(spec.axles_x):
        for side, y in (("left", spec.track / 2), ("right", -spec.track / 2)):
            n = f"wheel_{k}_{side}"
            links.append(f'<link name="{n}"><collision><origin xyz="0 0 0" rpy="0 0 0"/><geometry>'
                         f'<cylinder radius="{r:.3f}" length="{tyre_width:.3f}"/></geometry></collision>'
                         f'<inertial><origin xyz="0 0 0" rpy="0 0 0"/><mass value="{wheel_mass:.0f}"/>'
                         f'<inertia ixx="{ia:.1f}" ixy="0" ixz="0" iyy="{ia:.1f}" iyz="0" '
                         f'izz="{iw:.1f}"/></inertial></link>')
            parent, z = "chassis", r
            if sp:
                h, a = f"hub_{k}_{side}", sp[k]
                links.append(_inertial_link(h, suspension.hub_mass, (0.0, 0.0, 0.0), (0.3, 0.3, 0.3)))
                joints.append(f'<joint name="susp_{k}_{side}" type="prismatic"><origin '
                              f'xyz="{ax:.3f} {y:.3f} {r - a["offset"]:.4f}" rpy="0 0 0"/>'
                              f'<parent link="chassis"/><child link="{h}"/><axis xyz="0 0 1"/>'
                              f'<limit lower="{a["lower"]:.4f}" upper="{a["upper"]:.4f}" '
                              f'effort="1e7" velocity="10"/><dynamics damping="{a["c"]:.1f}"/></joint>')
                parent, ax_, y_, z = h, 0.0, 0.0, 0.0
            else:
                ax_, y_ = ax, y
            joints.append(f'<joint name="{n}" type="continuous"><origin xyz="{ax_:.3f} {y_:.3f} '
                          f'{z:.3f}" rpy="-1.5707963 0 0"/><parent link="{parent}"/>'
                          f'<child link="{n}"/><axis xyz="0 0 1"/></joint>')
    return (f'<?xml version="1.0"?>\n<robot name="{spec.name}">{chassis}' + "".join(links)
            + "".join(joints) + "</robot>\n")
