"""Reads of the simulated bodies: every quantity of the whole rigid solver at most once per state.

One read of Genesis costs nearly the same for one body as for all of them. So the first request for
a quantity copies it for every link (or dof) of the scene, and the requests that follow take their
part of the copy. The change log of the solver tells when the state was written, by a step, a reset
or a setter, whoever called it: the copies are then dropped, so a value is never older than the state.

The functions take a Genesis entity or link (`x`), or the solver, and return NumPy arrays in the
precision of Genesis. These are views of the copies: read-only. A stand-in without a solver (tests)
is read directly. Batched scenes (n_envs > 0) are not supported."""
from __future__ import annotations

import numpy as np

from coaria.backends.parts.util import _np

_ATTR = "_coaria_scene_reads"


class SceneReads:
    """The copies of one rigid solver (`scene.sim.rigid_solver`, built)."""

    def __init__(self, solver) -> None:
        self.solver = solver
        self._changes = solver.changelog.track()
        self._copies: dict[str, np.ndarray | None] = {}
        # Genesis can place the origin of a link apart from the one it was authored with (an offset
        # of the morph): entities and links report the authored one, the solver its own
        self.offset = np.logical_or(*((_np(get()) != _np(get(relative=True))).any(axis=1)
                                      for get in (solver.get_links_pos, solver.get_links_quat)))

    def get(self, name: str) -> np.ndarray | None:
        """`solver.get_<name>()` for every link or dof; None where Genesis has no value now (forces
        after a change of the state, until the next step)."""
        if self._changes.pull() is not None:
            self._copies.clear()
        if name not in self._copies:
            v = getattr(self.solver, f"get_{name}")()
            if v is not None:
                v = _np(v)
                v.flags.writeable = False
            self._copies[name] = v
        return self._copies[name]


def scene_reads(solver) -> SceneReads:
    """The copies of `solver`, made at the first call and kept with it."""
    r = solver.__dict__.get(_ATTR)
    if r is None:
        r = SceneReads(solver)
        setattr(solver, _ATTR, r)
    return r


def _of(x) -> SceneReads | None:
    solver = getattr(x, "solver", None)
    return None if solver is None else scene_reads(solver)


# -- links by their index in the solver
def _links(solver, name: str, links) -> np.ndarray:
    if not hasattr(solver, "changelog"):
        return _np(getattr(solver, f"get_{name}")(links))
    return scene_reads(solver).get(name)[links]


def links_pos(solver, links) -> np.ndarray:
    return _links(solver, "links_pos", links)


def links_quat(solver, links) -> np.ndarray:
    """wxyz"""
    return _links(solver, "links_quat", links)


def links_vel(solver, links) -> np.ndarray:
    return _links(solver, "links_vel", links)


def links_ang(solver, links) -> np.ndarray:
    return _links(solver, "links_ang", links)


# -- one body: an entity (its base link) or a link
def _body(x, name: str) -> np.ndarray:
    r = _of(x)
    if r is not None:
        link = x.base_link_idx if hasattr(x, "base_link_idx") else x.idx
        if not r.offset[link]:
            return r.get(f"links_{name}")[link]
    return _np(getattr(x, f"get_{name}")())


def body_pos(x) -> np.ndarray:
    return _body(x, "pos")


def body_quat(x) -> np.ndarray:
    """wxyz"""
    return _body(x, "quat")


def body_vel(x) -> np.ndarray:
    return _body(x, "vel")


def body_ang(x) -> np.ndarray:
    return _body(x, "ang")


# -- dofs of an entity, by their index in it (None: all)
def _dofs(e, name: str, idx) -> np.ndarray | None:
    r = _of(e)
    if r is None:
        v = getattr(e, f"get_{name}")(*(() if idx is None else (idx,)))
        return None if v is None else _np(v)
    v = r.get(name)
    if v is None:
        return None
    v = v[e.dof_start:e.dof_start + e.n_dofs]
    return v if idx is None else v[idx]


def dofs_position(e, idx=None) -> np.ndarray:
    return _dofs(e, "dofs_position", idx)


def dofs_velocity(e, idx=None) -> np.ndarray:
    return _dofs(e, "dofs_velocity", idx)


def dofs_control_force(e, idx=None) -> np.ndarray | None:
    """Of the last step; None after a change of the state."""
    return _dofs(e, "dofs_control_force", idx)
