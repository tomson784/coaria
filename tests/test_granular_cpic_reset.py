"""Reused particle slots get their MPM CPIC normals reset (else a fleet's tool proxy drifts).

Genesis 1.5.0 keeps per particle and rigid geom the CPIC normal of the side the particle last saw,
and `set_particles_pos` does not reset it: a reused slot placed far away collided with another
machine's tool proxy from any distance. No Genesis here: a stub module with torch tensors."""
from __future__ import annotations

import sys
import types

import pytest

np = pytest.importorskip("numpy")

torch = pytest.importorskip("torch")

from coaria.backends import genesis_granular as GG
from coaria.backends.genesis_granular import GranularOptions
from coaria.terrain.granular import GranularPatchSpec
from coaria.terrain.heightfield import HeightfieldTerrain

PS = 0.05


class _Normals:
    """Stands for the Quadrants tensor: `.data` (particles, geoms, envs, 3)."""

    def __init__(self, n, n_geoms=3):
        self.data = torch.ones((n, n_geoms, 1, 3))

    def from_torch(self, t):
        self.data.copy_(t)


class _Changelog:
    def __init__(self):
        self.added = []

    def add(self, data, envs_idx=None):
        self.added.append(data)


def _stub_genesis(monkeypatch, zerocopy: bool):
    gs = types.ModuleType("genesis")
    gs.device = "cpu"
    gs.use_zerocopy = zerocopy
    utils = types.ModuleType("genesis.utils")
    misc = types.ModuleType("genesis.utils.misc")

    def qd_to_torch(value, copy=None):
        if getattr(value, "stale", False) and copy is not False:
            return None  # as Genesis: a copy of an array neither fresh nor refreshable
        return value.data.clone() if copy else value.data

    def qd_from_torch(value, tensor):
        value.from_torch(tensor)
    misc.qd_to_torch = qd_to_torch
    misc.qd_from_torch = qd_from_torch
    monkeypatch.setitem(sys.modules, "genesis", gs)
    monkeypatch.setitem(sys.modules, "genesis.utils", utils)
    monkeypatch.setitem(sys.modules, "genesis.utils.misc", misc)


def _entity(n_solver, start, is_cpic=True):
    solver = types.SimpleNamespace(
        n_particles=n_solver, changelog=_Changelog(),
        mpm_config=types.SimpleNamespace(is_cpic=is_cpic),
        mpm_state=types.SimpleNamespace(particles_cpic=types.SimpleNamespace(
            rigid_normal=_Normals(n_solver))))
    return types.SimpleNamespace(solver=solver, particle_start=start)


@pytest.mark.parametrize("zerocopy", [True, False])
def test_reset_cpic_normals_zeroes_exactly_the_slots(monkeypatch, zerocopy):
    _stub_genesis(monkeypatch, zerocopy)
    ent = _entity(10, start=4)  # the entity's particles are solver rows 4..9
    assert GG.reset_cpic_normals(ent, np.array([0, 2])) is True
    rn = ent.solver.mpm_state.particles_cpic.rigid_normal.data
    zero = torch.zeros(10, dtype=torch.bool)
    zero[[4, 6]] = True
    assert torch.all(rn[zero] == 0) and torch.all(rn[~zero] == 1)
    assert ent.solver.changelog.added == [ent.solver.mpm_state.particles_cpic.rigid_normal]
    # torch indices as the patch passes them
    assert GG.reset_cpic_normals(ent, torch.tensor([5])) is True
    assert torch.all(rn[9] == 0)


def test_reset_cpic_normals_without_cpic_is_a_no_op(monkeypatch):
    _stub_genesis(monkeypatch, True)
    ent = _entity(6, start=0, is_cpic=False)
    assert GG.reset_cpic_normals(ent, np.array([1])) is False
    assert torch.all(ent.solver.mpm_state.particles_cpic.rigid_normal.data == 1)


def test_reset_cpic_normals_raises_when_the_copy_is_refused(monkeypatch):
    _stub_genesis(monkeypatch, False)
    ent = _entity(6, start=0)
    ent.solver.mpm_state.particles_cpic.rigid_normal.stale = True
    with pytest.raises(RuntimeError, match="could not be read"):
        GG.reset_cpic_normals(ent, np.array([1]))
    assert ent.solver.changelog.added == []


def test_reset_cpic_normals_rejects_an_unknown_layout(monkeypatch):
    _stub_genesis(monkeypatch, True)
    ent = _entity(6, start=0)
    ent.solver.n_particles = 7
    with pytest.raises(RuntimeError, match="layout"):
        GG.reset_cpic_normals(ent, np.array([1]))


# ------------------------------------------------------------- the patch calls it on reuse
class _NpEntity:
    def __init__(self, n):
        self.pos = np.zeros((n, 3))
        self.vel = np.zeros((n, 3))
        self.active = np.zeros(n, bool)

    def set_particles_pos(self, p, idx):
        self.pos[np.asarray(idx)] = np.asarray(p)

    def set_particles_vel(self, v, idx):
        self.vel[np.asarray(idx)] = np.asarray(v)

    def get_particles_pos(self):
        return self.pos

    def get_particles_active(self):
        return self.active


def _np_patch(spec, kind="mpm", cpic=True):
    class NpPatch(GG.GenesisParticlePatch):
        def __init__(self):
            self.spec, self.state, self.surface_revision, self.n_active = spec, "idle", 0, 0
            self.opts = GranularOptions(kind=kind, cpic=cpic)
            self._surface = self._pos = None
            self.in_bucket_volume, self.nonfinite, self.want_overlay = 0.0, 0, False
            self.entity = _NpEntity(spec.budget)
            self.stats = {k: 0.0 for k in ("read_ms", "to_payload_m3", "to_ground_m3",
                                            "to_outside_m3", "converted_m3", "converted_last_m3",
                                            "remainder_m3", "to_held_m3")}
            self.stats.update(activations=0, releases=0, reads=0, n_outside=0,
                              active_mismatch=0, activate_ms=[], release_ms=[])

        def _t(self, a, dtype=None):
            return np.asarray(a)

        def _idx(self, n):
            return np.arange(n)

        def _idx_of(self, idx):
            return np.asarray(idx)

        def _upload_flags(self, mask):
            self.entity.active[:] = mask

    return NpPatch()


def test_spawn_and_activation_reset_the_slots_they_fill(monkeypatch):
    calls = []
    monkeypatch.setattr(GG, "reset_cpic_normals",
                        lambda ent, idx: calls.append(np.asarray(idx).tolist()) or True)
    t = HeightfieldTerrain(4.0, 4.0, 0.1, (0.0, 0.0))
    t.height[:] = 1.0
    spec = GranularPatchSpec("mpm", (0.5, 0.5, 3.5, 3.5), 0.0, 2.6, PS, 8)
    pt = _np_patch(spec)
    p = np.column_stack([np.full(5, 2.0), np.full(5, 2.0), 2.0 + PS * np.arange(5)])
    pt.spawn(t, p)
    assert calls == [[0, 1, 2, 3, 4]]
    # free slots 1 and 3 (as merge / capture / release_held do), then reuse them
    mask = pt.active_mask.copy()
    mask[[1, 3]] = False
    pt._set_mask(mask)
    t.dynamic_volume -= 2 * PS ** 3
    pt.spawn(t, p[:3])
    assert calls[-1] == [1, 3, 5]  # the reused slots first, all of them reset
    assert pt.check(t) == []
    # region scheme: activate_from fills slots 0..n-1 again
    pt.release(t, lambda q: np.zeros(len(q), bool))
    pt.activate_from(t, p[:2])
    assert calls[-1] == [0, 1]


@pytest.mark.parametrize("kind,cpic", [("pbd", True), ("mpm", False)])
def test_no_reset_without_mpm_cpic(monkeypatch, kind, cpic):
    calls = []
    monkeypatch.setattr(GG, "reset_cpic_normals", lambda ent, idx: calls.append(idx) or True)
    t = HeightfieldTerrain(4.0, 4.0, 0.1, (0.0, 0.0))
    spec = GranularPatchSpec(kind, (0.5, 0.5, 3.5, 3.5), 0.0, 2.6, PS, 8)
    pt = _np_patch(spec, kind=kind, cpic=cpic)
    pt.spawn(t, np.array([[2.0, 2.0, 2.0]]))
    assert calls == []
