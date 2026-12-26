"""LiDAR meshes of the machines and trucks (NumPy / numba, no Genesis)."""

import os
from pathlib import Path
from types import SimpleNamespace

import pytest

np = pytest.importorskip("numpy")

from coaria.backends.lidar_producer import LidarProducer, validate_lidar_config
from coaria.core.contracts import ClockDomain, Stamp
from coaria.rendering import lidar_mesh as LM
from coaria.rendering.lidar_model import LABEL_TERRAIN, LidarPattern, scan_heightfield
from coaria.rendering.lidar_objects import LidarObjects, boxes, concat, intersect, spheres

try:
    import numba  # noqa: F401
    KERNELS = ["numpy", "numba"]
except ImportError:  # numba is in the sim extra, not in the test extra (CI `test` job)
    KERNELS = ["numpy"]


@pytest.fixture
def mesh_kernel(monkeypatch):
    """Without numba (the `test` extra): force the NumPy kernel (it cannot reach 10 Hz, but
    these tests scan only a few times)."""
    if "numba" not in KERNELS:
        monkeypatch.setenv("COARIA_LIDAR_MESH_KERNEL", "numpy")

MS = 1_000_000


def _rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def _brute(o, d, tris_world):
    """Nearest hit (t, mesh index) of every ray over all triangles, one ray at a time."""
    best = np.full(len(d), np.inf)
    idx = np.full(len(d), -1)
    for k, w in enumerate(tris_world):
        e1, e2 = w[:, 1] - w[:, 0], w[:, 2] - w[:, 0]
        for i in range(len(d)):
            t = LM._mt(o, np.broadcast_to(d[i], e1.shape), w[:, 0], e1, e2).min()
            if t < best[i]:
                best[i], idx[i] = t, k
    return best, idx


@pytest.mark.parametrize("kernel", KERNELS)
@pytest.mark.parametrize("seed", [0, 1])
def test_mesh_hits_match_brute_force_moller_trumbore(kernel, seed):
    rng = np.random.default_rng(seed)
    a = rng.uniform(-1.5, 1.5, (700, 1, 3))
    soup = a + rng.normal(scale=0.25, size=(700, 3, 3))  # a soup of small triangles
    meshes = [soup, LM.sphere_triangles(0.8), LM.box_triangles((1.0, 2.0, 0.5))]
    bank = LM.MeshBank(meshes)
    T = np.tile(np.eye(4), (4, 1, 1))
    T[0, :3, 3] = (5.0, 0.5, 0.2)
    T[1, :3, :3], T[1, :3, 3] = _rz(0.7), (4.0, -2.0, 0.4)
    T[2, :3, :3], T[2, :3, 3] = _rz(-0.3), (3.0, 2.5, -0.3)
    T[3, :3, 3] = (7.0, -0.5, 0.0)  # the soup again (two instances of one mesh)
    g = LM.MeshGroup(bank, np.array([0, 1, 2, 0]), T, ("a", "b", "c", "d"))
    o = np.array([0.1, -0.2, 0.3])
    d = rng.normal(size=(1500, 3))
    d[:, 0] = np.abs(d[:, 0]) * 2.5
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    t, n, k = LM.intersect_group(g, o, d, 50.0, kernel=kernel)
    world = [meshes[m] @ T[i, :3, :3].T + T[i, :3, 3] for i, m in enumerate([0, 1, 2, 0])]
    tb, kb = _brute(o, d, world)
    hit = np.isfinite(tb)
    assert hit.sum() > 300
    assert np.array_equal(np.isfinite(t), hit)
    assert np.max(np.abs(t[hit] - tb[hit])) < 1e-9
    assert np.array_equal(k[hit], kb[hit])
    assert np.allclose(np.linalg.norm(n[hit], axis=1), 1.0)
    assert np.all(np.einsum("ij,ij->i", n[hit], d[hit]) <= 1e-12)  # facing the ray
    assert np.all(k[~hit] == -1) and np.all(n[~hit] == 0)
    # rmax cuts the hits beyond it
    t2, _, _ = LM.intersect_group(g, o, d, 4.0, kernel=kernel)
    assert np.array_equal(np.isfinite(t2), hit & (tb <= 4.0))


@pytest.mark.skipif("numba" not in KERNELS, reason="numba not installed")
def test_numba_and_numpy_kernels_agree():
    rng = np.random.default_rng(3)
    bank = LM.MeshBank([LM.cylinder_triangles(0.5, 3.0), LM.sphere_triangles(1.0)])
    T = np.tile(np.eye(4), (2, 1, 1))
    T[0, :3, 3] = (4.0, 0.0, 0.0)
    T[1, :3, 3] = (0.0, 5.0, 1.0)
    g = LM.MeshGroup(bank, np.array([0, 1]), T)
    d = rng.normal(size=(4000, 3))
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    a = LM.intersect_group(g, np.zeros(3), d, 100.0, kernel="numpy")
    b = LM.intersect_group(g, np.zeros(3), d, 100.0, kernel="numba")
    fin = np.isfinite(a[0])
    assert fin.sum() > 100 and np.array_equal(fin, np.isfinite(b[0]))
    assert np.max(np.abs(a[0][fin] - b[0][fin])) < 1e-12
    assert np.array_equal(a[2], b[2]) and np.allclose(a[1], b[1])


@pytest.mark.parametrize("kernel", KERNELS)
def test_cube_gives_exact_distances_and_face_normals(kernel):
    g = LM.static_mesh(LM.box_triangles((2.0, 2.0, 2.0)), np.eye(4), "cube", warm_up=False)
    g = LM.MeshGroup(g.bank, g.mesh, np.array([[[1, 0, 0, 5.0], [0, 1, 0, 0], [0, 0, 1, 0],
                                                [0, 0, 0, 1]]]), ("cube",))
    d = np.array([[1.0, 0, 0], [-1.0, 0, 0], [np.cos(0.1), np.sin(0.1), 0], [0, 0, 1.0]])
    t, n, k = LM.intersect_group(g, np.zeros(3), d, 100.0, kernel=kernel)
    assert t[0] == pytest.approx(4.0, abs=1e-12) and np.allclose(n[0], (-1, 0, 0))
    assert np.isinf(t[1]) and np.isinf(t[3]) and k[1] == -1
    assert t[2] == pytest.approx(4.0 / np.cos(0.1), abs=1e-12)
    # from inside the cube (two-sided): the far face is seen from the inside, normal toward us
    t, n, _ = LM.intersect_group(g, np.array([5.0, 0.0, 0.0]), d[:2], 100.0, kernel=kernel)
    assert t == pytest.approx([1.0, 1.0]) and np.allclose(n, [(-1, 0, 0), (1, 0, 0)])


@pytest.mark.parametrize("kernel", KERNELS)
def test_rays_through_a_shared_edge_do_not_slip_through(kernel):
    """Rays aimed exactly at the diagonal shared by the two top triangles of a cube hit the top
    face (the barycentric tolerance): without it some slipped between them through rounding and
    returned the bottom face, up to 2.6 m too far (review probe, 2026-12-16)."""
    cube = LM.static_mesh(LM.box_triangles((2.0, 2.0, 2.0)), None, "cube", warm_up=False)
    s = np.linspace(-0.999, 0.999, 401)
    target = np.c_[s, s, np.ones_like(s)]
    for o in (np.array([0.3, -0.7, 5.0]), np.array([3.1, 2.2, 4.7]),
              np.array([-2.3, 0.4, 6.1])):
        d = target - o
        r = np.linalg.norm(d, axis=1)
        t, n, _ = LM.intersect_group(cube, o, d / r[:, None], 200.0, kernel=kernel)
        assert np.max(np.abs(t - r)) < 1e-9, o
        assert np.allclose(n, (0, 0, 1))


@pytest.mark.parametrize("kernel", KERNELS)
def test_open_box_is_hollow_and_the_floor_inside_is_seen(kernel):
    """A bucket-like open box (no lid): a ray from above enters and hits the floor."""
    tri = LM.box_triangles((2.0, 2.0, 1.0))
    top = np.all(np.isclose(tri[:, :, 2], 0.5), axis=1)
    g = LM.static_mesh(tri[~top], np.eye(4), "bucket", warm_up=False)
    o = np.array([0.2, 0.1, 3.0])
    t, n, _ = LM.intersect_group(g, o, np.array([[0, 0, -1.0]]), 10.0, kernel=kernel)
    assert t[0] == pytest.approx(3.5) and np.allclose(n[0], (0, 0, 1))


def _urdf(tmp_path):
    """Two links: a base with a box visual, an arm (revolute about z) with a cylinder visual
    and no collision; a wheel on a continuous joint with an STL visual."""
    from coaria.rendering.lidar_mesh import box_triangles
    stl = tmp_path / "w.stl"
    tri = box_triangles((0.4, 0.4, 0.4)).astype(np.float32)
    rec = np.zeros(len(tri), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    rec["v"] = tri
    stl.write_bytes(b"\0" * 80 + np.uint32(len(tri)).tobytes() + rec.tobytes())
    return f"""<robot name="r">
<link name="base"><visual><origin xyz="0 0 0.5"/><geometry><box size="2 1 1"/></geometry>
</visual><collision><geometry><box size="2 1 1"/></geometry></collision></link>
<link name="arm"><visual><origin xyz="1 0 0" rpy="0 1.5707963267948966 0"/><geometry>
<cylinder radius="0.1" length="2"/></geometry></visual></link>
<link name="wheel"><visual><geometry><mesh filename="{stl}"/></geometry></visual></link>
<link name="empty"/>
<joint name="j_arm" type="revolute"><parent link="base"/><child link="arm"/>
<origin xyz="0 0 1.5"/><axis xyz="0 0 1"/></joint>
<joint name="j_wheel" type="continuous"><parent link="base"/><child link="wheel"/>
<origin xyz="-3 0 0.2"/><axis xyz="0 1 0"/></joint>
<joint name="j_empty" type="fixed"><parent link="base"/><child link="empty"/></joint>
</robot>"""


@pytest.mark.parametrize("kernel", KERNELS)
def test_link_meshes_from_urdf_visuals_and_poses(tmp_path, kernel, monkeypatch):
    monkeypatch.setenv("COARIA_LIDAR_MESH_KERNEL", kernel)
    lm = LM.LinkMeshes(_urdf(tmp_path), warm_up=False)
    assert lm.links == ("base", "arm", "wheel") and lm.skipped == []
    assert lm.names == ("link:base", "link:arm", "link:wheel")
    assert lm.triangles["base"] == 12 and lm.triangles["wheel"] == 12
    # the arm (cylinder, no collision geometry) along +x at z 1.5: hit from above
    g = lm.world({"j_arm": 0.0})
    t, _, k = LM.intersect_group(g, np.array([1.5, 0.03, 3.0]), np.array([[0, 0, -1.0]]), 10.0)
    assert lm.names[k[0]] == "link:arm"
    assert t[0] == pytest.approx(1.5 - np.sqrt(0.1 ** 2 - 0.03 ** 2), abs=2e-3)
    # turned 90 deg: the arm lies along +y, the ray at x 1.5 now hits the base top (z 1)
    g = lm.world({"j_arm": np.pi / 2})
    t, _, k = LM.intersect_group(g, np.array([0.5, 0.0, 3.0]), np.array([[0, 0, -1.0]]), 10.0)
    assert lm.names[k[0]] == "link:base" and t[0] == pytest.approx(2.0)
    t, _, k = LM.intersect_group(g, np.array([0.0, 1.5, 3.0]), np.array([[0, 0, -1.0]]), 10.0)
    assert lm.names[k[0]] == "link:arm"
    # a root pose moves everything; link_T poses directly
    B = np.eye(4)
    B[:3, 3] = (10.0, 0.0, 0.0)
    g = lm.world({}, B)
    t, _, k = LM.intersect_group(g, np.array([10.0, 0.4, 3.0]), np.array([[0, 0, -1.0]]), 10.0)
    assert lm.names[k[0]] == "link:base" and t[0] == pytest.approx(2.0)
    poses = lm.link_poses({"j_wheel": 0.3}, np.eye(4))
    g2 = lm.world(link_T=poses)
    assert np.allclose(g2.T, lm.world({"j_wheel": 0.3}).T)
    # continuous joints turn the mesh
    assert not np.allclose(poses["wheel"][:3, :3], np.eye(3))


def test_mesh_objects_index_order_names_and_concat():
    g = LM.static_mesh(LM.box_triangles((1, 1, 1)), np.eye(4), "truck:body", warm_up=False)
    a = concat(boxes([(5.0, 0, 0)], [(1, 1, 1)], names=("link:x",)),
               LidarObjects(meshes=(g,)), spheres([(0, 5.0, 0)], 0.5, names=("rock",)))
    assert len(a) == 3 and a.n_mesh_instances == 1
    assert a.object_names() == ("link:x", "rock", "truck:body")
    o = np.array([0.0, 0.0, 3.0])
    d = np.array([[5.0, 0, -3.0], [0, 5.0, -3.0], [0, 0, -1.0], [-1.0, 0, 0]])
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    t, n, k = intersect(a, o, d, 100.0, return_index=True)
    assert list(k) == [0, 1, 2, -1]
    assert t[2] == pytest.approx(2.5) and np.allclose(n[2], (0, 0, 1))
    t1, n1 = intersect(a, o, d, 100.0)
    assert np.array_equal(t, t1) and np.array_equal(n, n1)


def test_scan_labels_with_meshes_and_terrain():
    g = LM.static_mesh(LM.box_triangles((2.0, 40.0, 4.0)), None, "truck:body", warm_up=False)
    g = LM.MeshGroup(g.bank, g.mesh, np.array([[[1, 0, 0, 6.0], [0, 1, 0, 0], [0, 0, 1, 1.0],
                                                [0, 0, 0, 1]]]), ("truck:body",))
    obj = LidarObjects(meshes=(g,))
    pat = LidarPattern("t", (-10.0, 0.0), 360, 0.5, 50.0)
    S = np.eye(4)
    S[2, 3] = 2.0
    h = np.zeros((200, 200))
    c, lab = scan_heightfield(h, -20.0, -20.0, 0.2, S, pat, objects=obj, return_labels=True)
    assert set(np.unique(lab)) <= {LABEL_TERRAIN, 0}
    wall = lab == 0
    assert np.allclose(c[wall, 0], 5.0, atol=1e-5)  # the face at x = 5
    c0 = scan_heightfield(h, -20.0, -20.0, 0.2, S, pat, objects=obj)
    assert c0.tobytes() == c.tobytes()


def test_empty_meshes_tuple_changes_nothing():
    """An empty meshes tuple scans bit for bit as a LidarObjects without it."""
    rng = np.random.default_rng(5)
    h = rng.uniform(0, 1, (100, 100))
    S = np.eye(4)
    S[:3, 3] = (0.2, 0.3, 2.5)
    b = boxes([(4.0, 0.5, 1.0)], [(1.0, 2.0, 2.0)], names=("link:a",))
    b2 = LidarObjects(b.box_c, b.box_R, b.box_h, names=b.names, meshes=())
    for pat in ("generic16", "generic32"):
        x = scan_heightfield(h, -10.0, -10.0, 0.2, S, pat, objects=b, return_labels=True)
        y = scan_heightfield(h, -10.0, -10.0, 0.2, S, pat, objects=b2, return_labels=True)
        assert x[0].tobytes() == y[0].tobytes() and x[1].tobytes() == y[1].tobytes()


def test_rate_is_validated():
    with pytest.raises(ValueError, match="10 Hz"):
        validate_lidar_config("cad_wl", ("roof",), 100, 20)
    with pytest.raises(ValueError, match="10 Hz"):
        LidarProducer("cad_wl", ("roof",), physics_hz=100, lidar_hz=20, pattern="generic32")
    # a custom pattern is not capped; 10 Hz and below pass
    validate_lidar_config("cad_wl", ("roof",), 100, 20,
                          pattern=LidarPattern("c", (0.0,), 8))
    for hz in (1, 5, 10):
        validate_lidar_config("cad_wl", ("roof",), 100, hz)


@pytest.mark.filterwarnings("ignore:LiDAR mesh kernel. NumPy")
def test_producer_scans_mesh_objects_from_the_snapshot(mesh_kernel):
    """LidarProducer with objects: the backend's snapshot holds a mesh; the cloud sees its
    face (here a wall 5.5 m ahead of the cad_wl base) and the debug labels name it."""
    g = LM.static_mesh(LM.box_triangles((1.0, 20.0, 4.0)), None, "truck:body", warm_up=False)
    g = LM.MeshGroup(g.bank, g.mesh, np.array([[[1, 0, 0, 6.0], [0, 1, 0, 0], [0, 0, 1, 1.0],
                                                [0, 0, 0, 1]]]), ("truck:body",))
    terrain = SimpleNamespace(height=np.zeros((100, 100)), x0=-10.0, y0=-10.0, cell=0.2,
                              revision=0)
    lp = LidarProducer("cad_wl", ("roof",), physics_hz=100, lidar_hz=10, wait=True,
                       objects="scene")
    lp.enable_drain(4)
    lp.enable_debug(4)
    st = Stamp(100 * MS, ClockDomain.SIM, 0)
    assert lp.capture(st, terrain, {"base": np.eye(4)},
                      objects=lambda: LidarObjects(meshes=(g,))) == 1
    lp.poll()
    (f, _), = lp.drain()
    (dbg, ) = lp.drain_debug()
    assert f.stamp.ns == dbg.stamp_ns == 100 * MS and dbg.object_names == ("truck:body",)
    from coaria.robots.lidar_mounts import LIDAR_MOUNTS
    x = 5.5 - LIDAR_MOUNTS["cad_wl"]["roof"].xyz[0]
    on = dbg.labels == 0
    assert on.sum() > 100 and np.allclose(f.payload[on, 0], x, atol=1e-4)
    assert lp.stats()["objects_n"] == 1
    lp.close()


def test_mesh_kernel_falls_back_to_numpy_with_one_warning(monkeypatch):
    """Without numba the producer (objects other than "off") falls back to the NumPy kernel
    with one RuntimeWarning per process that names the sim extra and says the scans are slow;
    COARIA_LIDAR_MESH_KERNEL=numpy forces NumPy with its own one warning. The kernel is in
    stats(); objects "off" checks nothing."""
    import warnings
    kw = {"physics_hz": 100, "lidar_hz": 10, "objects": "all"}
    off = LidarProducer("cad_wl", ("roof",), physics_hz=100, lidar_hz=10)
    assert off.mesh_kernel == "" and "mesh_kernel" not in off.stats()
    if "numba" in KERNELS:
        lp = LidarProducer("cad_wl", ("roof",), **kw)
        assert lp.stats()["mesh_kernel"] == "numba"
        assert set(lp.stats()) == set(off.stats()) | {"mesh_kernel"}
    monkeypatch.setitem(LM._NB, "k", None)  # as if numba could not be imported
    monkeypatch.setattr(LM, "_WARNED", set())
    monkeypatch.delenv("COARIA_LIDAR_MESH_KERNEL", raising=False)
    assert LM.kernel_name() == "numpy"
    with pytest.warns(RuntimeWarning, match="LiDAR mesh kernel: NumPy") as rec:
        lp = LidarProducer("cad_wl", ("roof",), **kw)
    msg = str(rec[0].message)
    assert "sim extra" in msg and "numba==0.68.1" in msg and "slow" in msg
    assert lp.stats()["mesh_kernel"] == "numpy"
    with warnings.catch_warnings():  # once per process
        warnings.simplefilter("error")
        assert LidarProducer("cad_wl", ("roof",), **kw).mesh_kernel == "numpy"
        assert LidarProducer("cad_wl", ("roof",), physics_hz=100, lidar_hz=10).mesh_kernel == ""
    monkeypatch.setenv("COARIA_LIDAR_MESH_KERNEL", "numpy")
    with pytest.warns(RuntimeWarning, match="COARIA_LIDAR_MESH_KERNEL=numpy"):
        lp = LidarProducer("cad_wl", ("roof",), **kw)
    assert lp.stats()["mesh_kernel"] == "numpy"


def test_numpy_fallback_scans_the_same_mesh(monkeypatch):
    """The NumPy fallback scans a mesh as the numba kernel does (same hits up to float
    rounding; here a wall: every object point on its face)."""
    monkeypatch.setitem(LM._NB, "k", None)
    monkeypatch.setattr(LM, "_WARNED", {"missing"})  # warned already
    monkeypatch.delenv("COARIA_LIDAR_MESH_KERNEL", raising=False)
    g = LM.static_mesh(LM.box_triangles((1.0, 20.0, 4.0)), None, "truck:body", warm_up=False)
    g = LM.MeshGroup(g.bank, g.mesh, np.array([[[1, 0, 0, 6.0], [0, 1, 0, 0], [0, 0, 1, 1.0],
                                                [0, 0, 0, 1]]]), ("truck:body",))
    S = np.eye(4)
    S[2, 3] = 2.0
    c, lab = scan_heightfield(np.zeros((100, 100)), -10.0, -10.0, 0.2, S, "generic16",
                              objects=LidarObjects(meshes=(g,)), return_labels=True)
    on = lab == 0
    assert on.sum() > 50 and np.allclose(c[on, 0], 5.5, atol=1e-5)


def test_threads_follow_the_cpu_affinity(monkeypatch):
    monkeypatch.delenv("COARIA_LIDAR_MESH_THREADS", raising=False)
    if hasattr(os, "sched_getaffinity"):
        monkeypatch.setattr(os, "sched_getaffinity", lambda pid: {0, 1})
        assert LM._threads() == 2
    monkeypatch.setenv("COARIA_LIDAR_MESH_THREADS", "3")
    assert LM._threads() == 3


def test_kernel_env_forces_numpy(monkeypatch):
    monkeypatch.setenv("COARIA_LIDAR_MESH_KERNEL", "numpy")
    assert LM.kernel_name() == "numpy"
    monkeypatch.delenv("COARIA_LIDAR_MESH_KERNEL")
    assert LM.kernel_name() == ("numba" if "numba" in KERNELS else "numpy")


# ---------------------------------------------------------------- CAD models (assets/models)
def _cad_available(*names):
    try:
        from coaria.robots.cad_models import CAD_MODELS
        return all(CAD_MODELS[n].available() for n in names)
    except (ImportError, KeyError, OSError):
        return False


needs_cad = pytest.mark.skipif(not _cad_available("cad_backhoe20", "cad_truck"),
                               reason="assets/models not present")


@needs_cad
def test_cad_visual_meshes_include_links_without_collision():
    """cad_backhoe20: every link with a visual mesh is seen, also the cylinders / rods that
    have no collision geometry."""
    import xml.etree.ElementTree as ET
    pytest.importorskip("trimesh")
    from coaria.robots.cad_models import cad_model, urdf_text
    text = urdf_text(cad_model("cad_backhoe20"))
    lm = LM.LinkMeshes(text, warm_up=False)
    no_collision = {lk.get("name") for lk in ET.fromstring(text).findall("link")
                    if lk.find("visual") is not None and lk.find("collision") is None}
    assert {"boom_cyl_l_barrel_link", "arm_cyl_rod_link", "bucket_cyl_rod_link"} \
        <= no_collision & set(lm.links)
    assert lm.n_triangles == sum(lm.triangles.values()) > 50_000 and lm.skipped == []


@needs_cad
@pytest.mark.filterwarnings("ignore:LiDAR mesh kernel. NumPy")
def test_site_mesh_mode_sees_the_cylinders_kinematic(tmp_path, mesh_kernel):
    """SiteJointBackend (cad_backhoe20, kinematic, no Genesis), lidar_objects "all": the cloud
    has points on the hydraulic cylinder links (no collision geometry), each object point lies
    on a triangle of its link."""
    pytest.importorskip("trimesh")
    from dataclasses import replace

    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_joint import SiteJointBackend
    from coaria.backends.site_scenarios import build_scenario
    from coaria.rendering.lidar_model import mount_T
    from coaria.robots.lidar_mounts import LIDAR_MOUNTS
    cfg, _ = build_scenario("cad_backhoe20", grain_pool=0, out_dir=str(tmp_path),
                            lidars=("roof",), lidar_wait=True, lidar_objects="all",
                            lidar_pattern="generic32", motion="kinematic")
    cfg = replace(cfg, terrain_origin=(-15.0, -15.0), terrain_size=(30.0, 30.0))
    be = SiteJointBackend(SiteSimulator(cfg))
    be.enable_lidar_drain(4)
    be.enable_lidar_debug(4)
    be.connect()
    be.step(10)
    (f, _), = be.drain_lidar()
    (dbg, ) = be.drain_lidar_debug()
    names = np.array(dbg.object_names + ("-",))
    lab = np.where(dbg.labels >= 0, dbg.labels, len(names) - 1)
    labels = names[lab]
    sim = be.sim
    T = sim.frame_T("swing_link") @ mount_T(LIDAR_MOUNTS["cad_backhoe20"]["roof"])
    assert np.allclose(T, dbg.sensor_T)
    w = f.payload[:, :3].astype(float) @ T[:3, :3].T + T[:3, 3]
    g = sim.lidar_objects().meshes[0]
    # consistency of the cloud with the snapshot it was cast against (the posing itself
    # is checked against the display mesh in test_site_mesh_poses_match_the_display_mesh)
    obj = dbg.labels >= 0
    d = w[obj] - T[:3, 3]
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    t, _, k = LM.intersect_group(g, T[:3, 3], d, 200.0)
    r = np.linalg.norm(w[obj] - T[:3, 3], axis=1)
    assert np.allclose(t, r, atol=2e-3)
    assert np.array_equal(k, dbg.labels[obj])
    be.disconnect()
    cyl = [n for n in set(labels) if "cyl" in n]
    assert cyl


def _bank_vertices(g):
    """World vertices (3 per triangle) of a MeshGroup."""
    b = g.bank
    out = []
    for m, Ti in zip(g.mesh, g.T, strict=True):
        t0, F = int(b.tri0[m]), b.faces[m]
        v = np.concatenate([b.v0[t0:t0 + F], b.v0[t0:t0 + F] + b.e1[t0:t0 + F],
                            b.v0[t0:t0 + F] + b.e2[t0:t0 + F]])
        out.append(v @ Ti[:3, :3].T + Ti[:3, 3])
    return np.concatenate(out)


@needs_cad
@pytest.mark.parametrize("machine", ["cad_backhoe20", "cad_dozer", "cad_truck"])
def test_site_mesh_poses_match_the_display_mesh(machine, tmp_path):
    """The site's LiDAR snapshot (`SiteSimulator.lidar_objects`: `display_q` of the unit,
    URDF forward kinematics) at random joint values puts every vertex where the independent
    display path puts it (`cad_models.merged_mesh`: URDFKinematics + display_q, in the base
    frame), including the solved hydraulic cylinders. Locks the posing in (not only a re-cast against
    the LiDAR's own snapshot)."""
    pytest.importorskip("trimesh")
    pytest.importorskip("scipy")
    from scipy.spatial import cKDTree

    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_scenarios import build_scenario
    from coaria.robots.cad_models import cad_model, merged_mesh
    cfg, _ = build_scenario(machine, grain_pool=0, out_dir=str(tmp_path), lidars=("roof",),
                            lidar_objects="all", motion="kinematic")
    sim = SiteSimulator(cfg)
    rng = np.random.default_rng(7)
    for j in sim.spec.joints.values():  # the driven joints, inside their limits
        lo, hi = sim.kin.limits(j)
        lo, hi = (lo, hi) if np.isfinite(lo) and np.isfinite(hi) else (-1.0, 1.0)
        sim.q[j] = float(rng.uniform(lo + 0.1 * (hi - lo), hi - 0.1 * (hi - lo)))
    g = sim.lidar_objects().meshes[0]
    pts = _bank_vertices(g)
    B = sim.base_T()
    mm = merged_mesh(cad_model(sim.spec.cad), dict(sim.q))
    V = np.asarray(mm.vertices) @ B[:3, :3].T + B[:3, 3]
    d1 = cKDTree(pts).query(V)[0]
    d2 = cKDTree(V).query(pts)[0]
    assert max(d1.max(), d2.max()) < 1e-6, (machine, d1.max(), d2.max())


@needs_cad
def test_truck_mesh_matches_the_display_mesh():
    """`genesis_wl.lidar_truck_mesh` (cad_truck) poses the URDF visuals as the renderer's
    `scene_assets.truck_mesh` (same bounds, triangle count within 1 %: trimesh drops
    degenerate faces on load)."""
    pytest.importorskip("trimesh")
    from coaria.backends.genesis_wl import lidar_truck_mesh
    from coaria.backends.scene_assets import truck_mesh
    from coaria.robots.dump_truck import CAD_TRUCK, TRUCKS, pose_matrix
    T = pose_matrix(3.0, -8.0, 0.5)
    for spec in (CAD_TRUCK, TRUCKS["cad_truck"]):
        g = lidar_truck_mesh(spec, T).meshes[0]
        disp = truck_mesh(spec)
        b = g.bank
        pts = []
        for m, Ti in zip(g.mesh, g.T, strict=True):
            t0, F = int(b.tri0[m]), b.faces[m]
            v = np.concatenate([b.v0[t0:t0 + F], b.v0[t0:t0 + F] + b.e1[t0:t0 + F]])
            pts.append(v @ Ti[:3, :3].T + Ti[:3, 3])
        pts = np.concatenate(pts)
        dv = np.asarray(disp.vertices) @ T[:3, :3].T + T[:3, 3]
        assert np.allclose(pts.min(axis=0), dv.min(axis=0), atol=1e-4)
        assert np.allclose(pts.max(axis=0), dv.max(axis=0), atol=1e-4)
        assert abs(b.n_faces - len(disp.faces)) <= 0.01 * len(disp.faces)
        assert all(n.startswith("truck:") for n in g.object_names())


def test_mesh_module_does_not_import_genesis_or_torch():
    import subprocess
    import sys
    code = ("import sys\nimport coaria.rendering.lidar_mesh as m\n"
            "import numpy as np\n"
            "g = m.static_mesh(m.box_triangles((1, 1, 1)), None, 'x')\n"
            "m.intersect_group(g, np.zeros(3) - 3, np.array([[1.0, 1.0, 1.0]]) / 3 ** .5, 9)\n"
            "assert not any(k.split('.')[0] in ('genesis', 'torch', 'rclpy') "
            "for k in sys.modules), 'heavy import'\n")
    env = {**os.environ, "PYTHONPATH": os.pathsep.join(sys.path)}
    r = subprocess.run([sys.executable, "-c", code], env=env, capture_output=True, text=True,
                       check=False)
    assert r.returncode == 0, r.stderr


def test_no_geometry_option_is_left():
    """Owner decision 2026-12-22: the LiDAR sees machines and trucks only as their meshes, so
    there is no geometry option: not in the configs, the producer, make_backend, the bridge
    config / CLI or the scripts."""
    import dataclasses
    import inspect

    from coaria.adapters.ros2 import backend as rb
    from coaria.adapters.ros2.config import BridgeConfig, config_from_mapping
    from coaria.backends.genesis_site import SiteConfig
    from coaria.backends.genesis_wl import GenesisWLConfig
    for cls in (SiteConfig, GenesisWLConfig, BridgeConfig):
        assert "lidar_geometry" not in {f.name for f in dataclasses.fields(cls)}, cls
    for fn in (LidarProducer.__init__, validate_lidar_config):
        assert "geometry" not in inspect.signature(fn).parameters
    assert "lidar_geometry" not in inspect.signature(rb.make_backend).parameters
    with pytest.raises(ValueError, match="unknown bridge option"):
        config_from_mapping({"lidars": "roof", "lidar_geometry": "mesh"})
    root = Path(__file__).resolve().parents[1]
    for name in ("src/coaria/adapters/ros2/bridge.py", "scripts/viz_lidar.py",
                 "scripts/bench_ros2_genesis_rtf.py", "scripts/bench_lidar_scan_time.py"):
        text = (root / name).read_text()
        assert '"--lidar-geometry"' not in text and '"--geometry"' not in text, name


def test_make_backend_forwards_the_objects(monkeypatch):
    """make_backend: lidar_objects goes to the Genesis backend only when asked for."""
    import types

    from coaria.adapters.ros2 import backend as rb
    seen = []
    monkeypatch.setattr(rb, "_site_backend", lambda *a: seen.append(a) or "site")
    monkeypatch.setattr(rb, "importlib", types.SimpleNamespace(
        util=types.SimpleNamespace(find_spec=lambda name: object())))
    kw = {"model": "cad_backhoe", "control_mode": "joint", "lidars": ("roof",)}
    rb.make_backend("genesis", 10_000_000, **kw)
    assert "lidar_objects" not in seen[-1][-1]
    rb.make_backend("genesis", 10_000_000, lidar_objects="all", **kw)
    assert seen[-1][-1]["lidar_objects"] == "all" and "lidar_geometry" not in seen[-1][-1]


def test_core_and_lazy_paths_do_not_import_numba():
    """numba (sim extra) is imported only by coaria.rendering.lidar_mesh when a mesh kernel is
    needed: the core / contracts / interfaces, the bridge config and a LiDAR producer with
    objects "off" never import it."""
    import subprocess
    import sys
    src = Path(__file__).resolve().parents[1] / "src" / "coaria"
    for p in (src / "core").rglob("*.py"):
        assert "numba" not in p.read_text(), p
    code = ("import sys\nimport coaria, coaria.core.contracts, coaria.core.interfaces, "
            "coaria.core.runtime, coaria.core.sensors, coaria.cli\n"
            "import coaria.adapters.ros2.config, coaria.adapters.ros2.backend\n"
            "import coaria.rendering.lidar_mesh\n"
            "from coaria.backends.lidar_producer import LidarProducer\n"
            "LidarProducer('cad_wl', ('roof',), physics_hz=100, lidar_hz=10)\n"
            "bad = [k for k in sys.modules if k.split('.')[0] in ('numba', 'llvmlite')]\n"
            "assert not bad, bad\n")
    env = {**os.environ, "PYTHONPATH": os.pathsep.join(sys.path)}
    r = subprocess.run([sys.executable, "-c", code], env=env, capture_output=True, text=True,
                       check=False)
    assert r.returncode == 0, r.stderr
