"""numba kernels of the forward kinematics (URDFKinematics.link_transform / link_transforms /
link_twist, site_physical.holding_torques) against the NumPy reference path
(COARIA_KINEMATICS_KERNEL=numpy), on the public CAD URDFs (cad_wl, cad_backhoe, cad_dozer,
cad_truck), random joint values / bases / twists, and edge cases (root link, missing joints,
base None, non-rigid base, large angles, an unnormalised axis, a prismatic joint).

Tolerance: allclose(rtol=1e-12, atol=1e-12). Not bit-identical: NumPy multiplies the 4x4s with
BLAS and uses its own sin/cos, the kernel sums in an explicit loop with libm sin/cos (differences
seen are a few ulp). The equivalence tests skip without numba; the fallback test does not.
"""
from pathlib import Path

import pytest

np = pytest.importorskip("numpy")

from coaria.robots import kinematics
from coaria.robots.kinematics import URDFKinematics, axis_angle

ROOT = Path(__file__).resolve().parents[1] / "assets" / "models"
URDFS = {
    "cad_wl": "wheel_loader_description/urdf/wheel_loader.urdf",
    "cad_backhoe": "backhoe_description/urdf",
    "cad_dozer": "bulldozer_description/urdf",
    "cad_truck": "dump_truck_description/urdf",
}
TOL = {"rtol": 1e-12, "atol": 1e-12}


def _urdf(name):
    p = ROOT / URDFS[name]
    if p.is_dir():
        files = sorted(p.glob("*.urdf"))
        assert files, p
        p = files[0]
    if not p.is_file():
        pytest.skip(f"{p} not present")
    return p


@pytest.fixture(params=list(URDFS))
def kin(request):
    return URDFKinematics(_urdf(request.param))


def _np(monkeypatch):
    monkeypatch.setenv("COARIA_KINEMATICS_KERNEL", "numpy")


def _nb(monkeypatch):
    pytest.importorskip("numba")
    monkeypatch.delenv("COARIA_KINEMATICS_KERNEL", raising=False)
    assert kinematics.kernel_name() == "numba"


def _base(rng, rigid=True):
    T = np.eye(4)
    T[:3, :3] = axis_angle(rng.normal(size=3), rng.uniform(-np.pi, np.pi))
    T[:3, 3] = rng.normal(size=3) * 20
    if not rigid:
        T = T + rng.normal(size=(4, 4)) * 0.1
    return T


def _links(kin):
    return sorted({j.child for j in kin.joints.values()} | {j.parent for j in kin.joints.values()})


def test_fallback_without_numba(monkeypatch):
    """numba not importable: NumPy path, same results as forcing it."""
    monkeypatch.delenv("COARIA_KINEMATICS_KERNEL", raising=False)
    monkeypatch.setattr(kinematics, "_NB", {"k": None})
    assert kinematics.kernel_name() == "numpy"
    kin = URDFKinematics(URDF_PRISMATIC)
    q = {"j1": 0.4, "j2": 0.3, "j3": -1.0}
    T = kin.link_transform("d", q)
    assert np.array_equal(T, kin._link_transform_np("d", q))
    assert np.array_equal(kin.link_transforms(["d", "b"], q)[0], T)
    from coaria.backends import site_physical
    assert site_physical._hold_kernel() is None


def test_kernel_switch(monkeypatch):
    _np(monkeypatch)
    assert kinematics.kernel_name() == "numpy"
    _nb(monkeypatch)


def test_link_transform_matches_numpy(kin, monkeypatch):
    rng = np.random.default_rng(1)
    for trial in range(20):
        q = {j: float(rng.uniform(-4, 4)) for j in kin.joints if rng.random() < 0.8}
        base = None if trial % 5 == 0 else _base(rng, rigid=trial % 7 != 3)
        for link in _links(kin):
            _np(monkeypatch)
            ref = kin.link_transform(link, q, base)
            _nb(monkeypatch)
            got = kin.link_transform(link, q, base)
            assert got.shape == (4, 4) and got.dtype == np.float64
            np.testing.assert_allclose(got, ref, **TOL)
        _np(monkeypatch)
        ref = np.array([kin.link_transform(lk, q, base) for lk in _links(kin)])
        _nb(monkeypatch)
        np.testing.assert_allclose(kin.link_transforms(_links(kin), q, base), ref, **TOL)
        _np(monkeypatch)
        np.testing.assert_allclose(kin.link_transforms(_links(kin), q, base), ref, rtol=0, atol=0)


def test_link_transform_edge_cases(kin, monkeypatch):
    _nb(monkeypatch)
    root = next(lk for lk in _links(kin) if lk not in kin.parent_joint)
    assert np.array_equal(kin.link_transform(root, {}), np.eye(4))
    b = _base(np.random.default_rng(2))
    T = kin.link_transform(root, {}, b)
    assert np.array_equal(T, b) and T is not b
    T[0, 0] = 99.0  # a fresh array each call (cached chain arrays are not exposed)
    assert kin.link_transform(root, {}, b)[0, 0] == b[0, 0]
    # int base, numpy-scalar joint values, unknown joint names ignored. (np.float32 values are
    # not covered: the kernel converts them to float64, the NumPy path takes sin/cos in float32;
    # the simulators pass Python floats.)
    leaf = max(_links(kin), key=lambda lk: len(kin._tree((lk,)).names))
    q = {n: np.float64(0.3) for n in kin.joints} | {"no_such_joint": 5.0}
    got = kin.link_transform(leaf, q, np.eye(4, dtype=int))
    _np(monkeypatch)
    np.testing.assert_allclose(got, kin.link_transform(leaf, q, np.eye(4, dtype=int)), **TOL)
    assert kin.link_transforms([], {}).shape == (0, 4, 4)


def test_link_twist_matches_numpy(kin, monkeypatch):
    rng = np.random.default_rng(3)
    for _ in range(10):
        q = {j: float(rng.uniform(-3, 3)) for j in kin.joints}
        qd = {j: float(rng.uniform(-2, 2)) for j in kin.joints if rng.random() < 0.7}
        base, v0, w0 = _base(rng), rng.normal(size=3), rng.normal(size=3)
        for link in _links(kin):
            _np(monkeypatch)
            ref = kin.link_twist(link, q, qd, base, v0, w0)
            _nb(monkeypatch)
            got = kin.link_twist(link, q, qd, base, list(v0), tuple(w0))
            for a, b in zip(got, ref):
                np.testing.assert_allclose(a, b, **TOL)


URDF_PRISMATIC = """<robot name="t">
<link name="a"/><link name="b"/><link name="c"/><link name="d"/>
<joint name="j1" type="revolute"><parent link="a"/><child link="b"/>
 <origin xyz="0.1 0.2 0.3" rpy="0.1 -0.2 0.3"/><axis xyz="0 2 1"/></joint>
<joint name="j2" type="prismatic"><parent link="b"/><child link="c"/>
 <origin xyz="1 0 0"/><axis xyz="3 0 4"/></joint>
<joint name="j3" type="continuous"><parent link="c"/><child link="d"/>
 <axis xyz="0 0 -1"/></joint>
</robot>"""


def test_prismatic_and_unnormalised_axes(monkeypatch):
    kin = URDFKinematics(URDF_PRISMATIC)
    rng = np.random.default_rng(4)
    for _ in range(50):
        q = {"j1": rng.uniform(-10, 10), "j2": rng.uniform(-2, 2), "j3": rng.uniform(-1e3, 1e3)}
        qd = {k: rng.normal() for k in q}
        base, v0, w0 = _base(rng), rng.normal(size=3), rng.normal(size=3)
        _np(monkeypatch)
        ref = kin.link_transform("d", q, base), kin.link_twist("d", q, qd, base, v0, w0)
        _nb(monkeypatch)
        np.testing.assert_allclose(kin.link_transform("d", q, base), ref[0], rtol=1e-12,
                                   atol=1e-11)  # |q3| up to 1e3 rad: sin/cos ulps
        for a, b in zip(kin.link_twist("d", q, qd, base, v0, w0), ref[1]):
            np.testing.assert_allclose(a, b, rtol=1e-12, atol=1e-11)


@pytest.mark.parametrize("machine", ["cad_backhoe", "cad_dozer"])
def test_holding_torques_match_numpy(machine, monkeypatch):
    pytest.importorskip("trimesh")
    from coaria.backends.site_physical import holding_torques, lump_groups, parse_inertials
    from coaria.robots.site_machines import site_machine
    spec = site_machine(machine)
    kin = spec.kinematics()
    driven = [spec.joints[r] for r in spec.joints]
    _, props = lump_groups(kin, parse_inertials(spec.urdf_text()), driven)
    rng = np.random.default_rng(5)
    for trial in range(20):
        q = {j: float(rng.uniform(-1, 1)) for j in driven}
        base = _base(rng)
        loads = [(spec.tool.link, rng.normal(size=3), rng.normal(size=3) * 5000)
                 for _ in range(trial % 3)]
        pr = props if trial % 4 else {k: (0.0, v[1], v[2]) for k, v in props.items()}
        _np(monkeypatch)
        ref = holding_torques(kin, driven, q, base, pr, loads)
        _nb(monkeypatch)
        got = holding_torques(kin, driven, q, base, pr, loads)
        np.testing.assert_allclose(got, ref, rtol=1e-12, atol=1e-9)  # torques ~1e4-1e5 N m


def test_one_element_array_joint_values(monkeypatch):
    """1-element arrays as joint values (the NumPy path broadcasts them) give the same pose
    (also mixed with scalars and missing joints)."""
    kin = URDFKinematics(URDF_PRISMATIC)
    q = {"j1": np.array([0.4]), "j2": 0.3, "j3": np.array(-1.0)}
    qd = {"j1": np.array([1.0])}
    b, v0, w0 = np.eye(4), np.zeros(3), np.array([0.0, 0.0, 1.0])
    _np(monkeypatch)
    ref = kin.link_transform("d", q), kin.link_twist("d", q, qd, b, v0, w0)
    _nb(monkeypatch)
    np.testing.assert_allclose(kin.link_transform("d", q), ref[0], **TOL)
    np.testing.assert_allclose(kin.link_transforms(["d"], q)[0], ref[0], **TOL)
    for a, r in zip(kin.link_twist("d", q, qd, b, v0, w0), ref[1]):
        np.testing.assert_allclose(a, r, **TOL)


def test_holding_torques_edge_cases(monkeypatch):
    """Loads as a generator, no driven joints, no masses: as the NumPy path."""
    pytest.importorskip("trimesh")
    from coaria.backends.site_physical import holding_torques, lump_groups, parse_inertials
    from coaria.robots.site_machines import site_machine
    spec = site_machine("cad_backhoe")
    kin = spec.kinematics()
    driven = [spec.joints[r] for r in spec.joints]
    _, props = lump_groups(kin, parse_inertials(spec.urdf_text()), driven)
    q = {j: 0.2 for j in driven}
    loads = [(spec.tool.link, np.array([1.0, 2.0, 0.5]), np.array([0.0, 100.0, -3000.0]))]
    for dr, pr, ld in ((driven, props, loads), ([], props, loads), (driven, {}, loads),
                       (driven, {}, [])):
        _np(monkeypatch)
        ref = holding_torques(kin, dr, q, None, pr, ld)
        _nb(monkeypatch)
        got = holding_torques(kin, dr, q, None, pr, (x for x in ld))
        assert got.shape == ref.shape == (len(dr),)
        np.testing.assert_allclose(got, ref, rtol=1e-12, atol=1e-9)
