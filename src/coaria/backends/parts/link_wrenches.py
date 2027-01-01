"""External wrenches on the simulated links, handed to Genesis together.

One call of Genesis costs nearly the same for one link as for every link of the scene. So the tool
reactions of the machines are collected with `add_wrenches`, and the scene hands them over with one
`apply_wrenches` when every tool has met the terrain. They act over the next step.

Genesis takes the lever arm of a force from the state at the call, and a write to the state (a grain,
a support of the wheels or tracks) can change it in the last digits. So hand over before such a
write: `GrainPool` does it before it places grains, the scene before the supports. The bonds of the
grains, computed after the supports, are a call of their own.

A stand-in without a change log (tests) is called directly. Batched scenes (n_envs > 0) are not
supported."""
from __future__ import annotations

import numpy as np

_ATTR = "_coaria_link_wrenches"


class _Waiting:
    def __init__(self, n_links: int) -> None:
        self.force, self.torque = np.zeros((2, n_links, 3))
        self.any = False


def add_wrenches(solver, links, force: np.ndarray, torque: np.ndarray) -> None:
    """World forces (N) and torques (N m, about the link origins) on `links` (indices in the
    solver, each at most once per call), on top of what waits already. `solver`:
    `scene.sim.rigid_solver` of a built scene."""
    if not hasattr(solver, "changelog"):
        solver.apply_links_external_wrench(force=force, torque=torque, links_idx=links)
        return
    w = solver.__dict__.get(_ATTR)
    if w is None:
        w = _Waiting(solver.n_links)
        setattr(solver, _ATTR, w)
    w.force[links] += force
    w.torque[links] += torque
    w.any = True


def apply_wrenches(solver) -> None:
    """Hand over what waits, if anything, for the next step."""
    w = solver.__dict__.get(_ATTR)
    if w is not None and w.any:
        solver.apply_links_external_wrench(force=w.force, torque=w.torque)
        drop_wrenches(solver)


def drop_wrenches(solver) -> None:
    """Forget what waits: a tick that raised can leave something behind, a new episode starts
    without it."""
    w = solver.__dict__.get(_ATTR)
    if w is not None:
        w.force[:] = 0.0
        w.torque[:] = 0.0
        w.any = False
