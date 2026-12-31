"""`parts.util.place_fixed_links`: the support boxes end where one call for all of them puts them,
and what stands on them moves the same."""
from __future__ import annotations

import pytest

np = pytest.importorskip("numpy")

from coaria.backends.parts.util import place_fixed_links


def _yaw(a):
    return [np.cos(a / 2), 0.0, 0.0, np.sin(a / 2)]


@pytest.mark.parametrize("n", [2, 4, 6])
def test_genesis_moves_the_same_as_with_one_call(n):
    pytest.importorskip("genesis")
    import genesis as gs

    from coaria.backends.parts.genesis_start import start_genesis
    from coaria.backends.parts.util import _np
    start_genesis("cpu", 0)

    def run(place):
        scene = gs.Scene(sim_options=gs.options.SimOptions(dt=0.01), show_viewer=False)
        boxes = [scene.add_entity(gs.morphs.Box(pos=(3.0 * k, 0.0, 0.0), size=(1.0, 1.0, 0.2),
                                                fixed=True)) for k in range(n)]
        loads = [scene.add_entity(gs.morphs.Box(pos=(3.0 * k, 0.0, 0.21), size=(0.4, 0.4, 0.2)))
                 for k in range(n)]
        scene.build()
        solver, links = scene.sim.rigid_solver, np.array([b.base_link.idx for b in boxes])
        out = []
        for t in range(40):
            pos = np.array([[3.0 * k, 0.0, 0.002 * t * (k + 1)] for k in range(n)])
            place(solver, links, pos, np.array([_yaw(0.005 * t * (k + 1)) for k in range(n)]))
            scene.step()
            out.append([_np(solver.get_links_pos()), _np(solver.get_dofs_velocity())])
        assert loads[-1].get_pos()[2] > 0.25  # lifted by its box
        return out

    def one_call(solver, links, pos, quat):
        solver.set_base_links_pos(pos, links)
        solver.set_base_links_quat(quat, links)

    for (p, v), (q, w) in zip(run(one_call), run(place_fixed_links), strict=True):
        np.testing.assert_array_equal(p, q)
        np.testing.assert_array_equal(v, w)
