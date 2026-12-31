"""`parts.scene_reads`: one copy of each quantity per state, never older than the state."""
from types import SimpleNamespace

import pytest

np = pytest.importorskip("numpy")

from coaria.backends.parts import scene_reads as sr

BODY = ("pos", "quat", "vel", "ang")
DOFS = ("position", "velocity", "control_force")


def test_a_stand_in_without_a_solver_is_read_directly():
    e = SimpleNamespace(get_pos=lambda: np.arange(3.0), get_dofs_position=lambda idx=None: idx,
                        get_dofs_control_force=lambda idx: None)
    assert sr.body_pos(e).tolist() == [0, 1, 2]
    assert sr.dofs_position(e, [1, 2]).tolist() == [1, 2]
    assert sr.dofs_control_force(e, [0]) is None
    solver = SimpleNamespace(get_links_pos=lambda links: np.eye(3)[links])
    assert sr.links_pos(solver, [2]).tolist() == [[0, 0, 1]]


@pytest.fixture(scope="module")
def scene(tmp_path_factory):
    gs = pytest.importorskip("genesis")
    from coaria.backends.parts.genesis_start import start_genesis
    start_genesis("cpu", 0)
    urdf = tmp_path_factory.mktemp("arm") / "arm.urdf"
    inertial = ('<inertial><mass value="1"/><inertia ixx="0.1" iyy="0.1" izz="0.1" ixy="0" ixz="0" '
                'iyz="0"/></inertial>')
    shape = '<collision><geometry><box size="0.4 0.2 0.1"/></geometry></collision>'
    urdf.write_text(f"""<robot name="arm">
      <link name="base">{inertial}{shape}</link><link name="tip">{inertial}</link>
      <joint name="j" type="revolute"><parent link="base"/><child link="tip"/>
        <origin xyz="0.5 0 0"/><axis xyz="0 1 0"/>
        <limit lower="-1" upper="1" effort="50" velocity="5"/></joint></robot>""")
    s = gs.Scene(sim_options=gs.options.SimOptions(dt=0.01), show_viewer=False)
    s.add_entity(gs.morphs.Plane(visualization=False))
    a, b = (s.add_entity(gs.morphs.URDF(file=str(urdf), pos=(2.0 * k, 0.0, 0.3)))
            for k in range(2))
    box = s.add_entity(gs.morphs.Box(pos=(9.0, 0.0, 0.0), size=(1, 1, 1), fixed=True))
    s.build()
    return s, a, b, box


def _check(scene) -> None:
    """Every function against a direct read of Genesis."""
    from coaria.backends.parts.util import _np
    s, *bodies = scene
    solver = s.sim.rigid_solver
    links = np.array([3, 1, 2])
    for n in BODY:
        got = getattr(sr, f"links_{n}")(solver, links)
        np.testing.assert_array_equal(got, _np(getattr(solver, f"get_links_{n}")(links)))
        for x in (*bodies, bodies[0].get_link("tip")):
            np.testing.assert_array_equal(getattr(sr, f"body_{n}")(x),
                                          _np(getattr(x, f"get_{n}")()), err_msg=n)
    for e in bodies[:2]:
        for n in DOFS:
            for idx in ((), ([6, 0],)):
                got, want = getattr(sr, f"dofs_{n}")(e, *idx), getattr(e, f"get_dofs_{n}")(*idx)
                assert (got is None) == (want is None), n
                if want is not None:
                    np.testing.assert_array_equal(got, _np(want), err_msg=n)


def test_reads_follow_every_way_to_change_the_state(scene):
    s, a, b, box = scene
    solver = s.sim.rigid_solver
    _check(scene)
    writes = {
        "step": s.step,
        "qpos": lambda: a.set_qpos(np.array([0.1, 0, 0.6, 1, 0, 0, 0, 0.2])),
        "dofs_position": lambda: b.set_dofs_position(np.array([0.3]), [6]),
        "dofs_velocity": lambda: b.set_dofs_velocity(np.array([0.4]), [6]),
        "pos": lambda: a.set_pos(np.array([0.2, 0.1, 0.7])),
        "quat": lambda: a.set_quat(np.array([0.8, 0, 0, 0.6])),
        "zero velocity": a.zero_all_dofs_velocity,
        "fixed link": lambda: solver.set_base_links_pos(np.array([8.0, 0, 0]),
                                                        int(box.base_link_idx)),
        "fixed links": lambda: solver.set_base_links_quat(np.array([[0.6, 0, 0, 0.8]]),
                                                          np.array([box.base_link_idx])),
        "mass": lambda: a.set_links_mass(np.array([2.0]), [0]),
        "command": lambda: a.control_dofs_velocity(np.array([1.0]), [6]),
        "step again": s.step, "reset": s.reset, "step after the reset": s.step}
    for name, write in writes.items():
        write()
        try:
            _check(scene)
        except AssertionError as err:
            raise AssertionError(f"after {name}") from err


def test_one_copy_per_state(scene, monkeypatch):
    s, a, b, _ = scene
    solver, n = s.sim.rigid_solver, []
    original = solver.get_links_pos
    monkeypatch.setattr(solver, "get_links_pos", lambda *x, **k: n.append(1) or original(*x, **k))
    s.step()
    p = sr.body_pos(a)
    sr.body_pos(b), sr.links_pos(solver, [0, 1])
    assert len(n) == 1
    with pytest.raises(ValueError):
        p[0] = 1.0  # read-only
    before = p.copy()
    a.set_pos(np.array([5.0, 0.0, 1.0]))
    assert sr.body_pos(a)[0] == 5.0 and len(n) == 2
    np.testing.assert_array_equal(p, before)  # an earlier value does not change


def test_an_offset_origin_is_the_one_genesis_reports():
    gs = pytest.importorskip("genesis")
    from coaria.backends.parts.genesis_start import start_genesis
    from coaria.backends.parts.util import _np
    start_genesis("cpu", 0)
    s = gs.Scene(show_viewer=False)
    e = s.add_entity(gs.morphs.Box(pos=(1.0, 0.0, 1.0), size=(0.2, 0.2, 0.2),
                                   offset_pos=(0.1, 0.0, 0.0)))
    plain = s.add_entity(gs.morphs.Box(pos=(3.0, 0.0, 1.0), size=(0.2, 0.2, 0.2)))
    s.build()
    s.step()
    solver = s.sim.rigid_solver
    assert sr.scene_reads(solver).offset.tolist() == [True, False]
    for x in (e, plain):
        for n in BODY:
            np.testing.assert_array_equal(getattr(sr, f"body_{n}")(x), _np(getattr(x, f"get_{n}")()))
    np.testing.assert_array_equal(sr.links_pos(solver, [0]), _np(solver.get_links_pos([0])))
