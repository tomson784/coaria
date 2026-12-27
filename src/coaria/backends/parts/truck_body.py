"""Dump truck as a rigid body (`DumpTruck`), its route and the display values of the CAD truck
wheels, shared by the fleet and the dynamic site truck.

No Genesis import: the entity is handed in (`DumpTruck.attach`).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from coaria.backends.parts.util import _np, _quat_to_R, _R_to_quat
from coaria.robots.dump_truck import (
    DEFAULT_SUSPENSION,
    DumpTruckSpec,
    Suspension,
    pose_matrix,
    suspension_params,
)
from coaria.terrain.vessel import VesselLoad

# CAD truck wheel links in the order of the simulated truck's wheels (spec.axles_x: front,
# first rear, second rear; left, right)
CAD_TRUCK_WHEELS = tuple(f"wheel_{a}_{s}" for a in ("front", "rear1", "rear2")
                         for s in ("left", "right"))


@dataclass
class TruckRoute:
    """Straight approach to the loading spot (bed centre `park`, heading `yaw`), then straight on
    to leave. `approach` / `leave`: distances (m) before / after the spot. reverse_in: the truck
    backs in to the spot (it starts `approach` m ahead of it, on the side it leaves to), then
    drives off forward."""
    park: tuple[float, float]
    yaw: float
    approach: float = 30.0
    leave: float = 20.0  # inside the quarry pit (the scenery wall is beyond)
    reverse_in: bool = False
    max_speed: float = 4.0  # m/s (about 14 km/h on site)
    accel: float = 1.0  # m/s^2
    decel: float = 0.8  # m/s^2


class DumpTruck:
    """Generic dump truck as a rigid body (chassis + six rigid wheels on independent
    spring-damper suspension, no steering linkage)
    driven along its route by wheel velocity; heading is held by a left / right wheel-speed
    difference (skid steering of the straight route).

    phases: "approach" -> "parked" (until `depart()`) -> "leave" -> "gone" (stopped at the end of
    the route, or blocked: less than 0.5 m progress in `blocked_time` s, e.g. against a wall)."""

    blocked_time = 3.0

    def __init__(self, name: str, spec: DumpTruckSpec, route: TruckRoute, material,
                 suspension: Suspension | None = DEFAULT_SUSPENSION,
                 relaxation: str = "isotropic") -> None:
        self.name, self.spec, self.route, self.material = name, spec, route, material
        self.suspension = suspension
        self.relaxation = relaxation  # of the load (HeightfieldTerrain.relax)
        self.entity = None
        self.reset()

    def start_pose(self) -> np.ndarray:
        r = self.route
        a = -r.approach if r.reverse_in else r.approach
        return pose_matrix(r.park[0] - a * math.cos(r.yaw), r.park[1] - a * math.sin(r.yaw),
                           r.yaw)

    def reset(self) -> None:
        self.v_cmd = 0.0
        self.phase = "approach"
        self.load = VesselLoad(self.spec.bed_box, self.material,
                               wall_heights=self.spec.wall_heights,
                               relaxation=self.relaxation)
        self.log: list[tuple[float, str]] = []
        self._stuck = 0.0
        self._stuck_ref = None  # (t, s) where the last 0.5 m of progress started
        self._T = self.start_pose()
        if self.entity is not None:
            self._place_at_start()

    # -- physics binding
    def attach(self, entity) -> None:
        self.entity = entity
        self.wheel_dofs = [entity.get_joint(f"wheel_{k}_{side}").dofs_idx_local[0]
                           for k in range(len(self.spec.axles_x)) for side in ("left", "right")]
        # wheel links (local indices, same order as wheel_dofs): for reading their contact forces
        self.wheel_links = [entity.get_link(f"wheel_{k}_{side}").idx_local
                            for k in range(len(self.spec.axles_x)) for side in ("left", "right")]
        n = len(self.wheel_dofs)
        entity.set_dofs_kv(np.full(n, 2.0e4), self.wheel_dofs)
        # traction / braking torque per wheel (provisional: about 0.35 g on the empty truck)
        entity.set_dofs_force_range(np.full(n, -1.6e4), np.full(n, 1.6e4), self.wheel_dofs)
        # suspension springs (rest at q = 0; damping comes from the URDF), if the URDF has them
        names = {j.name for j in entity.joints}
        self.susp_dofs = []
        if "susp_0_left" in names:
            sp = suspension_params(self.spec, self.suspension)
            self.susp_dofs = [entity.get_joint(f"susp_{k}_{side}").dofs_idx_local[0]
                              for k in range(len(self.spec.axles_x)) for side in ("left", "right")]
            entity.set_dofs_stiffness(np.array([sp[k]["k"] for k in range(len(sp))
                                                for _ in range(2)]), self.susp_dofs)
        self._payload_link = (entity.get_link("payload").idx_local
                              if "payload" in {lk.name for lk in entity.links} else None)
        self._payload_mass = None
        self._place_at_start()

    def _place_at_start(self) -> None:
        T = self.start_pose()
        if self.susp_dofs:  # start near the static compression (design ride height)
            sp = suspension_params(self.spec, self.suspension)
            self.entity.set_dofs_position(np.array([sp[k]["offset"] for k in range(len(sp))
                                                    for _ in range(2)]), self.susp_dofs)
        self.entity.set_pos(T[:3, 3] + np.array([0.0, 0.0, 0.02]))
        self.entity.set_quat(_R_to_quat(T[:3, :3]))
        self.entity.zero_all_dofs_velocity()
        self._T = T

    def update_payload(self, min_change: float = 50.0) -> None:
        """Bed load onto the `payload` link (when its mass changed by `min_change` kg or more):
        mass, centre of mass at the load centroid (`VesselLoad.centroid`, so an uneven load
        shifts the axle loads), box inertia of the bed footprint about it."""
        if self.entity is None or self._payload_link is None:
            return
        m = max(1.0, self.load.volume * self.material.density)
        if self._payload_mass is not None and abs(m - self._payload_mass) < min_change:
            return
        (x0, x1), (y0, y1), _ = self.spec.bed_box
        a, b, c = x1 - x0, y1 - y0, 0.6
        inertia = np.diag([m * (b * b + c * c), m * (a * a + c * c), m * (a * a + b * b)]) / 12
        # payload link frame: (suspension.payload_x, 0, floor_z + 0.35) in the truck frame
        px = self.suspension.payload_x if self.suspension else 0.0
        com = self.load.centroid() - np.array([px, 0.0, self.spec.floor_z + 0.35])
        self.entity.set_links_mass(np.array([m]), [self._payload_link])
        self.entity.set_links_COM(com[None], [self._payload_link])
        self.entity.set_links_inertia(inertia[None], [self._payload_link])
        self._payload_mass = m
        self.payload_com = com

    def sync(self) -> None:
        """Read the rigid-body pose (after a physics step)."""
        p = _np(self.entity.get_pos())
        self._T = np.eye(4)
        self._T[:3, :3] = _quat_to_R(_np(self.entity.get_quat()))
        self._T[:3, 3] = p

    @property
    def T(self) -> np.ndarray:
        return self._T

    @property
    def parked(self) -> bool:
        return self.phase == "parked"

    def depart(self, t: float) -> None:
        if self.phase == "parked":
            self._goto("leave", t)

    def _goto(self, phase: str, t: float) -> None:
        self.phase = phase
        self.log.append((round(t, 2), phase))

    def route_coords(self) -> tuple[float, float, float]:
        """(s along the route from the loading spot, lateral offset, heading error)."""
        r = self.route
        d = np.array([math.cos(r.yaw), math.sin(r.yaw)])
        rel = self._T[:2, 3] - np.asarray(r.park)
        yaw = math.atan2(self._T[1, 0], self._T[0, 0])
        dyaw = (yaw - r.yaw + math.pi) % (2 * math.pi) - math.pi
        return float(rel @ d), float(d[0] * rel[1] - d[1] * rel[0]), dyaw

    def tick(self, dt: float, t: float) -> None:
        """Wheel-velocity command for the next physics step."""
        r = self.route
        self.update_payload()
        s, lat, dyaw = self.route_coords()
        if self.phase == "approach" and r.reverse_in:
            v_t = -min(r.max_speed, math.sqrt(max(2 * r.decel * max(s, 0.0), 0.0)))
        elif self.phase == "approach":
            v_t = min(r.max_speed, math.sqrt(max(2 * r.decel * max(-s, 0.0), 0.0)))
        elif self.phase == "leave":
            v_t = r.max_speed
        else:
            v_t = 0.0
        if self.v_cmd < 0.0 or v_t < 0.0:  # backing in: accel / decel mirrored
            self.v_cmd += float(np.clip(v_t - self.v_cmd, -r.accel * dt, r.decel * dt * 1.5))
        else:
            self.v_cmd += float(np.clip(v_t - self.v_cmd, -r.decel * dt * 1.5, r.accel * dt))
        if self.phase == "approach" and (s <= 0.05 if r.reverse_in else s >= -0.05):
            self.v_cmd = 0.0
            self._goto("parked", t)
        elif self.phase == "leave":
            if s >= r.leave:
                self.v_cmd = 0.0
                self._goto("gone", t)
            else:  # against a wall or another obstacle: give up after a while
                # progress along the route over the last `blocked_time` s (robust to the
                # chassis jitter of a truck pushing against a wall, unlike the speed)
                if self.v_cmd > 1.0:
                    if self._stuck_ref is None or s - self._stuck_ref[1] > 0.5:
                        self._stuck_ref = (t, s)
                    self._stuck = t - self._stuck_ref[0]
                else:
                    self._stuck_ref, self._stuck = None, 0.0
                if self._stuck > self.blocked_time:
                    self.v_cmd = 0.0
                    self._goto("gone", t)
                    self.log.append((round(t, 2), "blocked"))
        # hold the route line: yaw-rate command -> wheel-speed difference (skid steering); the
        # lateral term changes sign when backing (lat' = v sin(dyaw))
        sgn = -1.0 if self.v_cmd < 0.0 else 1.0
        w = -1.2 * dyaw - 0.6 * sgn * lat / max(abs(self.v_cmd), 1.0)
        w = float(np.clip(w, -0.3, 0.3)) if abs(self.v_cmd) > 0.05 else 0.0
        self.drive(self.v_cmd, w)

    def drive(self, v: float, w: float) -> None:
        """Wheel-velocity command: travel speed v (m/s) and yaw rate w (rad/s) as a left / right
        wheel-speed difference (skid steering)."""
        dv = w * self.spec.track / 2
        vr = self.spec.wheel_radius
        left, right = (v - dv) / vr, (v + dv) / vr
        self.entity.control_dofs_velocity(np.array([left, right] * len(self.spec.axles_x)),
                                          self.wheel_dofs)


def cad_truck_wheel_q(tr: DumpTruck, spin_idx: list, susp_idx: list) -> tuple[list, list]:
    """Display values (q, dof indices) of the CAD truck wheels from the simulated truck: wheel
    angles and the suspension travel (display q = simulated q - design compression; the CAD
    geometry is the design ride height). Shared by the fleet and the physical site truck."""
    e = tr.entity
    q = list(_np(e.get_dofs_position(tr.wheel_dofs)))
    idx = list(spin_idx)
    if tr.susp_dofs:
        sp = suspension_params(tr.spec, tr.suspension)
        off = np.array([sp[k]["offset"] for k in range(len(sp)) for _ in range(2)])
        q += list(_np(e.get_dofs_position(tr.susp_dofs)) - off)
        idx += list(susp_idx)
    return q, idx
