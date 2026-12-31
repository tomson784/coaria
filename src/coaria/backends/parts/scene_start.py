"""Start of a scene with several named machines (`machine_scene.MachineScene`): every machine
stands inside the terrain area, on free ground and clear of the others, and the background leaves
room for the terrain."""
from __future__ import annotations

import math

import numpy as np

from coaria.robots.clearance import body_clash_boxes, obb_depth
from coaria.robots.registry import DUMP_TRUCK, WHEEL_LOADER
from coaria.robots.wheel_suspension import wheel_mount

ON_PILE = 0.02  # m of material under a wheel or track


def support_points(member) -> np.ndarray:
    """(N, 2) world points under the wheels or tracks of a machine."""
    u, s = member.unit, member.unit.spec
    c, sn = math.cos(u.yaw), math.sin(u.yaw)
    if member.kind == WHEEL_LOADER:  # axles and half track of `KinematicLoader.place`
        front = wheel_mount(u.kin, s.wheel_joints[2])[0, 3]
        along, half = np.array([0.0, u.kin.joints[s.steer_joint].origin[0, 3] + front]), 1.0
    elif member.kind == DUMP_TRUCK:
        from coaria.robots.dump_truck import truck_spec
        truck = truck_spec(member.model)
        along, half = np.array(truck.axles_x), 0.5 * truck.track
    else:
        along, half = np.linspace(-0.5, 0.5, 7) * s.track_length, 0.5 * s.track_gauge
    a, b = (g.ravel() for g in np.meshgrid(along, [-half, half], indexing="ij"))
    return np.column_stack([u.x + a * c - b * sn, u.y + a * sn + b * c])


def body_boxes(member):
    """World boxes of a machine without its boom, arm, blade and tool."""
    u, s = member.unit, member.unit.spec
    work = ({s.boom_joint} if member.kind == WHEEL_LOADER
            else {j for role, j in s.joints.items() if role in ("boom", "lift")})
    urdf = u.urdf if member.kind == WHEEL_LOADER else s.urdf_text()

    def on_work(link: str) -> bool:
        while (joint := u.kin.parent_joint.get(link)) is not None:
            if joint in work:
                return True
            link = u.kin.joints[joint].parent
        return False

    boxes = body_clash_boxes(urdf, spacing=0.15)
    return boxes.for_links([lk for lk in boxes.links if not on_work(lk)]).world(u.link_T)


def check_not_in_pit(member, terrain) -> None:
    """ValueError if the machine would start in the pit of `dig_area` (`pit_entry`)."""
    p = support_points(member)
    if (terrain.support_heights_at(p[:, 0], p[:, 1]) - terrain.ground_level).min() < -ON_PILE:
        raise ValueError(f"machine {member.name!r}: starts in the pit of dig_area; let it start on "
                         "the flat ground")


def check_start(members, terrain, piles=()) -> None:
    """ValueError with the names of the machines that cannot start where they stand, or for a
    pile that is not on the terrain."""
    t = terrain
    low, high = np.array([t.x0, t.y0]), np.array([t.x0 + t.nx * t.cell, t.y0 + t.ny * t.cell])
    area = f"the terrain (x {low[0]:g} to {high[0]:g} m, y {low[1]:g} to {high[1]:g} m)"
    for p in piles:
        half = np.array([p.radius, p.radius + 0.5 * p.length])
        if (p.center - half < low).any() or (p.center + half > high).any():
            raise ValueError(f"the pile at ({p.center[0]:g}, {p.center[1]:g}) reaches outside "
                             f"{area}")
    for m in members:
        p = support_points(m)
        if (p < low).any() or (p > high).any():
            raise ValueError(f"machine {m.name!r}: starts outside {area}")
        if (t.heights_at(p[:, 0], p[:, 1]) - t.ground_level).max() > ON_PILE:
            raise ValueError(f"machine {m.name!r}: starts with a wheel or track on a pile")
        check_not_in_pit(m, t)
    boxes = [body_boxes(m) for m in members] if len(members) > 1 else []
    for i, a in enumerate(boxes):
        for k in range(i + 1, len(boxes)):
            if len(a) and len(boxes[k]) and obb_depth(a, boxes[k]).max() > 0.0:
                raise ValueError(f"machines {members[i].name!r} and {members[k].name!r} overlap "
                                 "at the start")


def check_scenery(field: str, origin, size, seed: int) -> None:
    """ValueError if the terrain area reaches into the walls or the water of the background."""
    from coaria.backends.scene_assets import field_heights
    ctr = (origin[0] + 0.5 * size[0], origin[1] + 0.5 * size[1])
    xs, ys, Z = field_heights(field, ctr, seed)
    inside = Z[(np.abs(xs - ctr[0]) <= 0.5 * size[0])[:, None]
               & (np.abs(ys - ctr[1]) <= 0.5 * size[1])[None]]
    if np.abs(inside).max(initial=0.0) > 0.05:
        raise ValueError(f"the terrain of {size[0]:g} x {size[1]:g} m does not fit on the floor "
                         f"of the scenery {field!r}; make it smaller or switch the scenery off")
