"""`parts.util.write_dofs`: dofs handed to Genesis as a slice get the values a list gives."""
from __future__ import annotations

import pytest

np = pytest.importorskip("numpy")

from coaria.backends.parts.util import write_dofs


@pytest.mark.parametrize("idx, where", [
    ([6, 7, 8], slice(6, 9, 1)), ([5], slice(5, 6, 1)), ([22, 24, 18, 20], slice(18, 25, 2)),
    ([9, 7, 8], slice(7, 10, 1)), (np.array([8, 10, 12]), slice(8, 13, 2)),
    ([1, 2, 4], [1, 2, 4]), ([4, 1, 2], [4, 1, 2]), ([3, 3], [3, 3]), ([], []),
])
def test_every_dof_gets_its_value(idx, where):
    pos, vel = 1.0 + np.arange(len(idx)), -1.0 - np.arange(len(idx))
    got = []
    write_dofs(lambda *a: got.append(a), idx, pos, vel)
    (p, v, w), = got
    assert w == where
    for sent, value in ((p, pos), (v, vel)):
        a, b = np.zeros(30), np.zeros(30)
        a[w], b[np.asarray(idx, int)] = sent, value
        np.testing.assert_array_equal(a, b)


def test_values_are_not_changed_in_place():
    v = np.array([1.0, 2.0, 3.0, 4.0])
    write_dofs(lambda *a: None, [22, 24, 18, 20], v)
    assert v.tolist() == [1.0, 2.0, 3.0, 4.0]


def test_genesis_moves_the_same_as_with_a_list(tmp_path):
    """Two equal fans of four joints, one commanded with lists and one with `write_dofs`."""
    pytest.importorskip("genesis")
    import genesis as gs

    from coaria.backends.parts.genesis_start import start_genesis
    from coaria.backends.parts.util import _np
    start_genesis("cpu", 0)
    inertial = ('<inertial><mass value="1"/><origin xyz="0.3 0 0"/>'
                '<inertia ixx="0.1" iyy="0.1" izz="0.1" ixy="0" ixz="0" iyz="0"/></inertial>')
    text = f'<robot name="fan"><link name="base">{inertial}</link>'
    for k in range(4):
        text += (f'<link name="l{k}">{inertial}</link><joint name="j{k}" type="continuous">'
                 f'<parent link="base"/><child link="l{k}"/><axis xyz="0 1 0"/></joint>')
    path = tmp_path / "fan.urdf"
    path.write_text(text + "</robot>")
    scene = gs.Scene(sim_options=gs.options.SimOptions(dt=0.01), show_viewer=False)
    a, b = (scene.add_entity(gs.morphs.URDF(file=str(path), fixed=True)) for _ in range(2))
    scene.build()
    for e in (a, b):
        e.set_dofs_kp(np.full(4, 200.0))
        e.set_dofs_kv(np.full(4, 20.0))
    x, y = np.array([0.1, -0.2, 0.3, 0.7]), np.array([1.0, 0.5, -0.5, 2.0])
    for idx in ([0, 1, 2, 3], [2, 3, 0, 1], [2, 0], [0, 1, 3]):
        n = len(idx)
        for name, values in (("control_dofs_position", (x[:n],)),
                             ("control_dofs_velocity", (y[:n],)),
                             ("control_dofs_force", (y[:n],)),
                             ("control_dofs_position_velocity", (x[:n], y[:n])),
                             ("set_dofs_velocity", (y[:n],))):
            getattr(a, name)(*values, idx)
            write_dofs(getattr(b, name), idx, *values)
            for _ in range(3):
                scene.step()
            qa, qb = _np(a.get_dofs_position()), _np(b.get_dofs_position())
            assert np.abs(_np(a.get_dofs_velocity())).max() > 0
            np.testing.assert_array_equal(qa, qb, err_msg=f"{name} {idx}")
