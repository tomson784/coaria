"""Reused MPM slot far from a free rigid body must not push it (stale CPIC normal, 2026-12-09).

Skipped without Genesis + CUDA. Run one Genesis GPU process at a time
(do not run other GPU jobs in parallel),
with LD_LIBRARY_PATH=/usr/lib/wsl/lib on WSL2:
  env -u PYTHONPATH PYTHONPATH=src LD_LIBRARY_PATH=/usr/lib/wsl/lib \\
      .venv/bin/python -m pytest -q tests/test_granular_cpic_reset_genesis.py
"""
import types

import pytest

np = pytest.importorskip("numpy")

gs = pytest.importorskip("genesis")
torch = pytest.importorskip("torch")
if not torch.cuda.is_available():
    pytest.skip("CUDA not available (mpm needs the GPU backend)", allow_module_level=True)

from coaria.backends.genesis_granular import (
    GenesisParticlePatch,
    GranularOptions,
    solver_scene_kwargs,
)
from coaria.terrain.granular import GranularPatchSpec
from coaria.terrain.heightfield import HeightfieldTerrain


@pytest.mark.parametrize("zerocopy", [True, False], ids=["zerocopy", "copy"])
def test_reused_slot_far_away_does_not_push_a_free_body(zerocopy):
    if not getattr(gs, "_initialized", False):
        gs.init(backend=gs.gpu, logging_level="warning")
    if gs.backend == gs.cpu:
        pytest.skip("Genesis already initialised on the CPU backend in this process")
    spec = GranularPatchSpec("mpm", (-1.0, -1.0, 9.0, 1.0), -1.2, 1.0, 0.05, 256)
    opts = GranularOptions(kind="mpm", grid_density=10.0, margin=0.3, rigid_collision=False)
    scene = gs.Scene(sim_options=gs.options.SimOptions(dt=0.01, substeps=5),
                     **solver_scene_kwargs(spec, opts), show_viewer=False)
    box = scene.add_entity(gs.morphs.Box(size=(1.0, 1.0, 0.1), pos=(0.0, 0.0, 0.0)),
                           material=gs.materials.Rigid(rho=2000, gravity_compensation=1.0))
    mat = types.SimpleNamespace(density=1600.0, repose_angle_deg=35.0, color=(0.6, 0.5, 0.3))
    patch = GenesisParticlePatch(scene, spec, opts, mat)
    scene.build()
    patch.post_build()
    terrain = HeightfieldTerrain(12.0, 4.0, 0.1, (-2.0, -2.0))
    g = np.arange(64)
    top = np.column_stack([-0.15 + (g % 4) * 0.1, -0.15 + (g // 4 % 4) * 0.1,
                           0.1 + (g // 16) * 0.06])
    far = top + np.array([8.0, 0.0, -1.0])  # > 7 m from the box, below its plane

    def run(reset: bool) -> float:
        # phase 1: the slots rest on the box (their CPIC normal for it ~ +z). In the second run
        # they are reused slots, reset: they must still be held by the box, not fall through
        # (free fall over 0.2 s would take the lowest layer ~0.2 m down, below the box top).
        patch.spawn(terrain, top)
        for _ in range(20):
            scene.step()
        box_top = float(box.get_pos().cpu().numpy().reshape(-1)[2]) + 0.05
        z = patch.read_positions()[:, 2]
        assert z.size == 64 and float(z.min()) > box_top - 0.03, (float(z.min()), box_top)
        patch._set_mask(np.zeros(spec.budget, bool))  # freed (ledger not used here)
        terrain.dynamic_volume = 0.0
        # phase 2: the same slots far away, moving down (as with a tool's velocity)
        if not reset:
            patch._reset_slots = lambda idx: None
        try:
            assert patch.spawn(terrain, far, np.array([0.0, 0.0, -1.0])) == 64
        finally:
            patch.__dict__.pop("_reset_slots", None)
        assert np.array_equal(np.flatnonzero(patch.active_mask), g)  # reused slots
        box.set_qpos(np.array([0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]))
        box.set_dofs_velocity(np.zeros(6))
        w_max = 0.0
        for _ in range(30):
            scene.step()
            w = box.get_dofs_velocity().cpu().numpy()[3:]
            w_max = max(w_max, float(np.linalg.norm(w)))
        patch._set_mask(np.zeros(spec.budget, bool))
        terrain.dynamic_volume = 0.0
        return w_max

    if zerocopy:
        w_fixed = run(reset=True)
        w_stale = run(reset=False)  # control: Genesis 1.5.0 without the reset
    else:  # the copy branch of reset_cpic_normals (qd_to_torch copy + qd_from_torch)
        assert gs.use_zerocopy.is_supported
        with gs.use_zerocopy.disabled():
            w_fixed = run(reset=True)
            w_stale = run(reset=False)
    assert w_fixed < 1e-3
    assert w_stale > 0.5, "the control no longer reproduces the stale normal (Genesis changed?)"
