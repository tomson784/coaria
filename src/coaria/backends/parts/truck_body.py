"""Dump truck as a rigid body (`DumpTruck`), which the dynamic site truck
(`site_physical.PhysicalSiteTruck`) builds on, and the display values of the CAD truck wheels.

No Genesis import: the entity is handed in (`DumpTruck.attach`).
"""
from __future__ import annotations

import numpy as np

from coaria.backends.parts.scene_reads import body_pos, body_quat, dofs_position
from coaria.backends.parts.util import _quat_to_R, _R_to_quat, write_dofs
from coaria.robots.dump_truck import (
    DEFAULT_SUSPENSION,
    DumpTruckSpec,
    Suspension,
    pose_matrix,
    suspension_params,
)

# CAD truck wheel links in the order of the simulated truck's wheels (spec.axles_x: front,
# first rear, second rear; left, right)
CAD_TRUCK_WHEELS = tuple(f"wheel_{a}_{s}" for a in ("front", "rear1", "rear2")
                         for s in ("left", "right"))


class DumpTruck:
    """Generic dump truck as a rigid body (chassis + six rigid wheels on independent
    spring-damper suspension, no steering linkage), driven by wheel velocity; it turns by a
    left / right wheel-speed difference. `start`: x, y, yaw where it is placed."""

    def __init__(self, name: str, spec: DumpTruckSpec, start: tuple[float, float, float],
                 suspension: Suspension | None = DEFAULT_SUSPENSION) -> None:
        self.name, self.spec, self.start = name, spec, start
        self.suspension = suspension
        self.entity = None
        self._T = self.start_pose()

    def start_pose(self) -> np.ndarray:
        return pose_matrix(*self.start)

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

    def sync(self) -> None:
        """Read the rigid-body pose (after a physics step)."""
        p = body_pos(self.entity)
        self._T = np.eye(4)
        self._T[:3, :3] = _quat_to_R(body_quat(self.entity))
        self._T[:3, 3] = p

    @property
    def T(self) -> np.ndarray:
        return self._T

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
            write_dofs(self.entity.control_dofs_velocity, self.wheel_dofs, omega)
            self._omega = omega.copy()


def cad_truck_wheel_q(tr: DumpTruck, spin_idx: list, susp_idx: list) -> tuple[list, list]:
    """Display values (q, dof indices) of the CAD truck wheels from the simulated truck: wheel
    angles and the suspension travel (display q = simulated q - design compression; the CAD
    geometry is the design ride height)."""
    e = tr.entity
    q = list(dofs_position(e, tr.wheel_dofs))
    idx = list(spin_idx)
    if tr.susp_dofs:
        sp = suspension_params(tr.spec, tr.suspension)
        off = np.array([sp[k]["offset"] for k in range(len(sp)) for _ in range(2)])
        q += list(dofs_position(e, tr.susp_dofs) - off)
        idx += list(susp_idx)
    return q, idx
