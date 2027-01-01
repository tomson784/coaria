"""`parts.link_wrenches`: tool reactions go to Genesis together, with the same motion as one by one."""
from types import SimpleNamespace

import pytest

np = pytest.importorskip("numpy")

from coaria.backends.parts.link_wrenches import add_wrenches, apply_wrenches, drop_wrenches

F, Q = np.array([[1.0, 2.0, 3.0]]), np.array([[0.1, 0.2, 0.3]])


def _solver(calls):
    return SimpleNamespace(changelog=None, n_links=5, apply_links_external_wrench=lambda **k:
                           calls.append({n: v.copy() for n, v in k.items()}))


def test_one_call_for_all_links():
    calls = []
    s = _solver(calls)
    apply_wrenches(s)  # nothing waits
    add_wrenches(s, [1], F, Q)
    add_wrenches(s, np.array([3, 4]), np.repeat(F, 2, 0), np.repeat(Q, 2, 0))
    add_wrenches(s, [3], F, Q)  # adds up
    assert not calls
    apply_wrenches(s)
    apply_wrenches(s)  # handed over once
    (c,) = calls
    assert set(c) == {"force", "torque"}
    n = np.array([0.0, 1.0, 0.0, 2.0, 1.0])[:, None]
    np.testing.assert_array_equal(c["force"], n * F)
    np.testing.assert_array_equal(c["torque"], n * Q)
    add_wrenches(s, [0], F, Q)
    apply_wrenches(s)
    assert calls[1]["force"][0].tolist() == F[0].tolist() and not calls[1]["force"][1:].any()
    add_wrenches(s, [2], F, Q)
    drop_wrenches(s)
    apply_wrenches(s)
    assert len(calls) == 2


def test_a_stand_in_is_called_directly():
    calls = []
    s = SimpleNamespace(apply_links_external_wrench=lambda **k: calls.append(k))
    add_wrenches(s, [7], F, Q)
    assert calls == [{"force": F, "torque": Q, "links_idx": [7]}]
    apply_wrenches(s)
    assert len(calls) == 1


def test_same_motion_as_one_call_per_link():
    gs = pytest.importorskip("genesis")
    from coaria.backends.parts.genesis_start import start_genesis
    from coaria.backends.parts.util import _np
    start_genesis("cpu", 0)
    out = []
    for together in (False, True):
        s = gs.Scene(sim_options=gs.options.SimOptions(dt=0.01), show_viewer=False)
        boxes = [s.add_entity(gs.morphs.Box(pos=(2.0 * k, 0.0, 3.0), size=(0.5, 0.4, 0.3)))
                 for k in range(3)]
        s.build()
        solver = s.sim.rigid_solver
        for i in range(20):
            for k in (0, 2):
                f, q = (1e3 + 37.0 * i) * (k + 1) * F, 50.0 * Q
                if together:
                    add_wrenches(solver, [boxes[k].base_link_idx], f, q)
                else:
                    solver.apply_links_external_wrench(force=f, torque=q,
                                                       links_idx=[boxes[k].base_link_idx])
            apply_wrenches(solver)
            s.step()
        out.append((_np(solver.get_dofs_position()), _np(solver.get_dofs_velocity())))
    for a, b in zip(*out, strict=True):
        np.testing.assert_array_equal(a, b)
    assert abs(out[0][1]).max() > 0.1  # they did act
