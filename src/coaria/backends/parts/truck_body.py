"""Dump truck as a rigid body (`DumpTruck`) and the display values of the CAD truck
wheels, shared by the fleet and the dynamic site truck.

No Genesis import: the entity is handed in (`DumpTruck.attach`).
"""
from __future__ import annotations

import math

import numpy as np

from coaria.backends.parts.util import _np, _quat_to_R, _R_to_quat
from coaria.policies.truck_route import RouteDriver, TruckRoute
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


class DumpTruck:
    """Generic dump truck as a rigid body (chassis + six rigid wheels on independent
    spring-damper suspension, no steering linkage)
    driven along its route by wheel velocity; heading is held by a left / right wheel-speed
    difference (skid steering of the straight route). `driver`: the `RouteDriver` that `tick`
    asks."""

    def __init__(self, name: str, spec: DumpTruckSpec, route: TruckRoute, material,
                 suspension: Suspension | None = DEFAULT_SUSPENSION,
                 relaxation: str = "isotropic") -> None:
        self.name, self.spec, self.material = name, spec, material
        self.driver = RouteDriver(route)
        self.suspension = suspension
        self.relaxation = relaxation  # of the load (HeightfieldTerrain.relax)
        self.entity = None
        self.reset()

    def start_pose(self) -> np.ndarray:
        return pose_matrix(*self.route.start())

    def reset(self) -> None:
        self.driver.reset()
        self.load = VesselLoad(self.spec.bed_box, self.material,
                               wall_heights=self.spec.wall_heights,
                               relaxation=self.relaxation)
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
        self._omega = None  # nothing sent since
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

    # -- the driver
    @property
    def route(self) -> TruckRoute:
        return self.driver.route

    @property
    def phase(self) -> str:
        return self.driver.phase

    @property
    def v_cmd(self) -> float:
        return self.driver.v_cmd

    @property
    def log(self) -> list[tuple[float, str]]:
        return self.driver.log

    @property
    def parked(self) -> bool:
        return self.driver.parked

    def depart(self, t: float) -> None:
        self.driver.depart(t)

    def tick(self, dt: float, t: float) -> None:
        """Wheel-velocity command for the next physics step."""
        self.update_payload()
        T = self._T
        self.drive(*self.driver.drive(float(T[0, 3]), float(T[1, 3]),
                                      math.atan2(T[1, 0], T[0, 0]), dt, t))

    def drive(self, v: float, w: float) -> None:
        """Wheel-velocity command: travel speed v (m/s) and yaw rate w (rad/s) as a left / right
        wheel-speed difference (skid steering)."""
        dv = w * self.spec.track / 2
        vr = self.spec.wheel_radius
        left, right = (v - dv) / vr, (v + dv) / vr
        self.spin(np.array([left, right] * len(self.spec.axles_x)))

    def spin(self, omega: np.ndarray) -> None:
        """Wheel speeds [rad/s] in the order of `wheel_dofs`; the simulation holds the last ones,
        so only a change is sent."""
        if self._omega is None or not np.array_equal(omega, self._omega):
            self.entity.control_dofs_velocity(omega, self.wheel_dofs)
            self._omega = omega.copy()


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
