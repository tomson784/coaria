"""Fleet display reuse (no GPU): payload heaps kept while their shape holds, debug meshes only
re-posed, the offscreen GL context held over a camera tick."""
from types import SimpleNamespace

import pytest

np = pytest.importorskip("numpy")

from coaria.backends.wl_visuals import payload_same


def test_payload_same_volume_and_tilt():
    up = np.array([0.0, 0.0, 1.0])
    sig = (1.0, up)
    assert payload_same(sig, 1.0, up)
    assert payload_same(sig, 1.009, up)
    assert not payload_same(sig, 1.02, up)
    # small volumes: the absolute tolerance
    assert payload_same((0.05, up), 0.0515, up)
    assert not payload_same((0.05, up), 0.053, up)
    a = np.radians(0.5)
    assert payload_same(sig, 1.0, np.array([np.sin(a), 0.0, np.cos(a)]))
    a = np.radians(2.0)
    assert not payload_same(sig, 1.0, np.array([np.sin(a), 0.0, np.cos(a)]))


class _Scene:
    def __init__(self):
        self.drawn, self.cleared, self.moved = [], [], []

    def draw_debug_mesh(self, mesh, T=None):
        obj = object()
        self.drawn.append((mesh, T))
        return obj

    def clear_debug_object(self, obj):
        self.cleared.append(obj)

    def update_debug_objects(self, objs, poses):
        self.moved.append((objs, poses))


def _view():
    """A `SceneView` with nothing but its scene."""
    from coaria.backends.scene_view import SceneView
    v = object.__new__(SceneView)
    v.scene, v.mirror, v._drawn, v._drawn_T, v._drawn_sig = _Scene(), None, {}, {}, {}
    return v


def _place(v, key, same, build, T):
    from coaria.backends.parts.scene_draw import place_mesh
    place_mesh(v.scene, v.mirror, v._drawn, v._drawn_T, v._drawn_sig, key, same, build, T,
               v._replace)


def test_place_rebuilds_only_when_signature_changes():
    f = _view()
    T0, T1 = np.eye(4), np.eye(4)
    T1[:3, 3] = (1.0, 2.0, 3.0)
    built = []

    def build(sig):
        def b():
            built.append(sig)
            return f"mesh{sig}", sig
        return b

    _place(f, "pay", lambda s: s == 1, build(1), T0)
    assert built == [1] and len(f.scene.drawn) == 1
    _place(f, "pay", lambda s: s == 1, build(1), T0)  # same pose: nothing
    assert built == [1] and not f.scene.moved
    _place(f, "pay", lambda s: s == 1, build(1), T1)  # moved: re-posed, not rebuilt
    assert built == [1] and len(f.scene.moved) == 1
    assert np.array_equal(f.scene.moved[0][1][0], T1)
    _place(f, "pay", lambda s: s == 2, build(2), T1)  # changed: rebuilt
    assert built == [1, 2] and len(f.scene.drawn) == 2 and len(f.scene.cleared) == 1
    f._replace("pay", None)  # removed: the next one is built again
    _place(f, "pay", lambda s: True, build(3), T1)
    assert built == [1, 2, 3]
    f._replace("pay", "other", T1)  # drawn directly: not taken for a kept one
    _place(f, "pay", lambda s: True, build(4), T1)
    assert built == [1, 2, 3, 4]


def test_place_with_mirror_always_builds():
    f = _view()
    calls = []
    f.mirror = SimpleNamespace(set=lambda k, m, T: calls.append(k))
    for _ in range(2):
        _place(f, "pay", lambda s: True, lambda: ("m", 0), np.eye(4))
    assert calls == ["pay", "pay"]


def _offscreen_cam():
    pytest.importorskip("genesis")
    from genesis.ext.pyrender.offscreen import OffscreenRenderer
    calls = []
    r = object.__new__(OffscreenRenderer)
    r._has_valid_context = False
    r._platform = SimpleNamespace(make_current=lambda: calls.append("cur"),
                                  make_uncurrent=lambda: calls.append("uncur"))
    cam = SimpleNamespace(_rasterizer=SimpleNamespace(_offscreen=True, _renderer=r))
    return cam, r, calls


def test_holding_makes_current_once():
    from coaria.backends import gl_context
    cam, r, calls = _offscreen_cam()
    with gl_context.holding([cam, cam]):
        assert gl_context.held([cam])
        for _ in range(3):  # as Genesis around each camera render
            r.make_current()
            r.make_uncurrent()
        with gl_context.holding([cam]):  # nested: no-op
            pass
    assert calls == ["cur", "uncur"]
    assert not gl_context.held([cam]) and not r._has_valid_context
    r.make_current()  # outside: the Genesis behaviour again
    r.make_uncurrent()
    assert calls == ["cur", "uncur", "cur", "uncur"]


def test_holding_releases_on_error_and_skips_viewer():
    from coaria.backends import gl_context
    cam, _r, calls = _offscreen_cam()
    with pytest.raises(ValueError), gl_context.holding([cam]):
        raise ValueError
    assert calls == ["cur", "uncur"] and not gl_context.held([cam])
    viewer_cam = SimpleNamespace(_rasterizer=SimpleNamespace(_offscreen=False, _renderer=None))
    with gl_context.holding([viewer_cam]):
        pass
    with gl_context.holding([]):
        pass


def _pyrender_mesh(n_quads: int, z: float = 0.0, rgb=(200, 100, 50)):
    import trimesh
    pytest.importorskip("genesis")
    from genesis.ext.pyrender.mesh import Mesh
    v = np.array([[x, y, z] for x in range(n_quads + 1) for y in (0, 1)], float)
    f = []
    for k in range(n_quads):
        a, b, c, d = 2 * k, 2 * k + 2, 2 * k + 3, 2 * k + 1
        f += [[a, b, c], [a, c, d]]
    m = trimesh.Trimesh(v, np.array(f), process=False)
    m.visual.vertex_colors = np.tile(np.array([*rgb, 255], np.uint8), (len(v), 1))
    return m, Mesh.from_trimesh(m, is_marker=True)


class _Jit:
    def __init__(self, prims):
        self.primitive_list = list(prims)
        self._primitive_index = {p: i for i, p in enumerate(prims)}
        self.n_indices = np.array([-len(p.positions) for p in prims], np.int32)
        self.bounds_geom = np.zeros((len(prims), 2, 3), np.float32)
        self.centroid_geom = np.zeros((len(prims), 3), np.float32)
        self.queued = []
        self.revision = 0
        self._scene = SimpleNamespace(bump_revision=self._bump)

    def _bump(self):
        self.revision += 1

    def update_buffer(self, prims, name, data):
        self.queued.append((name, data[0]))
        if name == "pos":
            self.bounds_geom[0] = data[0].min(axis=0), data[0].max(axis=0)


def test_marker_rewrite_in_place():
    from coaria.backends import marker_inplace
    _m0, pm = _pyrender_mesh(4)
    prim = pm.primitives[0]
    node = SimpleNamespace(mesh=pm)
    marker = object()
    jit = _Jit([prim])
    scene = SimpleNamespace(visualizer=SimpleNamespace(context=SimpleNamespace(
        _shapes_nodes={marker: SimpleNamespace(nodes=[node])}, jit=jit)))
    m1, _ = _pyrender_mesh(4, z=0.5, rgb=(10, 20, 30))
    assert marker_inplace.rewrite(scene, marker, m1)
    assert [n for n, _ in jit.queued] == ["pos", "normal", "vertex"]
    pos = dict(jit.queued)["pos"]
    assert pos.shape == (24, 3) and np.allclose(pos[:, 2], 0.5)
    assert np.allclose(jit.bounds_geom[0, :, 2], 0.5) and np.isclose(jit.centroid_geom[0, 2], 0.5)
    assert np.allclose(dict(jit.queued)["vertex"][:, :3], np.array([10, 20, 30]) / 255, atol=1e-6)
    # a different triangle count, an undrawn marker: not rewritten
    m2, _ = _pyrender_mesh(5)
    assert not marker_inplace.rewrite(scene, marker, m2)
    assert not marker_inplace.rewrite(scene, object(), m1)


def test_marker_replace_falls_back_and_moves():
    from coaria.backends import marker_inplace
    m0, pm = _pyrender_mesh(2)
    jit = _Jit([pm.primitives[0]])
    sc = _Scene()
    nodes = {}
    sc.visualizer = SimpleNamespace(context=SimpleNamespace(_shapes_nodes=nodes, jit=jit))
    dbg, poses = {}, {}
    T0, T1 = np.eye(4), np.eye(4)
    T1[0, 3] = 2.0
    assert marker_inplace.replace(sc, dbg, poses, "k", m0, T0) == "drawn"
    nodes[dbg["k"]] = SimpleNamespace(nodes=[SimpleNamespace(mesh=pm)])  # drawn by a render
    assert marker_inplace.replace(sc, dbg, poses, "k", m0, T0) == "rewritten"
    assert not sc.moved
    assert marker_inplace.replace(sc, dbg, poses, "k", m0, T1) == "rewritten"
    assert len(sc.moved) == 1 and len(sc.drawn) == 1
    m3, _ = _pyrender_mesh(3)
    assert marker_inplace.replace(sc, dbg, poses, "k", m3, T1) == "drawn"
    assert len(sc.drawn) == 2 and len(sc.cleared) == 1
    assert marker_inplace.replace(sc, dbg, poses, "k", None) == "removed"
    assert "k" not in dbg and "k" not in poses


def test_prim_cull_hides_and_restores_counts():
    from coaria.backends import prim_cull
    prims = [_pyrender_mesh(k + 1)[1].primitives[0] for k in range(3)]
    jit = _Jit(prims)
    full = jit.n_indices.copy()
    prim_cull.set_hidden(jit, [prims[1]])
    assert list(jit.n_indices) == [full[0], 0, full[2]] and jit.revision == 1
    prim_cull.set_hidden(jit, [prims[0], prims[2]])
    assert list(jit.n_indices) == [0, full[1], 0]
    prim_cull.set_hidden(jit, [])
    assert list(jit.n_indices) == list(full)


def test_marker_rewrite_pads_fewer_triangles():
    from coaria.backends import marker_inplace
    _m0, pm = _pyrender_mesh(4)  # 8 triangles drawn
    prim = pm.primitives[0]
    marker = object()
    jit = _Jit([prim])
    scene = SimpleNamespace(visualizer=SimpleNamespace(context=SimpleNamespace(
        _shapes_nodes={marker: SimpleNamespace(nodes=[SimpleNamespace(mesh=pm)])}, jit=jit)))
    m1, _ = _pyrender_mesh(3, z=0.5)  # 6 triangles: the last 2 drawn degenerate
    assert marker_inplace.rewrite(scene, marker, m1)
    q = dict(jit.queued)
    assert q["pos"].shape == (24, 3)
    assert np.allclose(q["pos"][18:], m1.vertices[0])  # all on vertex 0: no pixels
    assert np.allclose(q["normal"][18:], 0.0) and np.allclose(q["normal"][:18, 2], 1.0)
    assert np.allclose(jit.bounds_geom[0, 1, 0], 3.0)  # the bounds of the new mesh alone


def test_marker_replace_draws_grown_mesh_with_headroom():
    from coaria.backends import marker_inplace
    m0, pm = _pyrender_mesh(2)
    jit = _Jit([pm.primitives[0]])
    sc = _Scene()
    nodes = {}
    sc.visualizer = SimpleNamespace(context=SimpleNamespace(_shapes_nodes=nodes, jit=jit))
    dbg, poses = {}, {}
    assert marker_inplace.replace(sc, dbg, poses, "k", m0, np.eye(4)) == "drawn"
    assert len(sc.drawn[0][0].faces) == 4  # first draw: as given
    nodes[dbg["k"]] = SimpleNamespace(nodes=[SimpleNamespace(mesh=pm)])
    m5, _ = _pyrender_mesh(5)  # 10 triangles: outgrew the drawn 4
    assert marker_inplace.replace(sc, dbg, poses, "k", m5, np.eye(4)) == "drawn"
    grown = sc.drawn[-1][0]
    assert len(grown.faces) == 10 + marker_inplace.MIN_SPARE
    assert np.array_equal(grown.faces[:10], m5.faces) and not grown.faces[10:].any()
    assert len(grown.vertices) == len(m5.vertices)


def test_context_sync_skips_while_no_node_changes():
    pytest.importorskip("genesis")
    from genesis.ext.pyrender.scene import Scene

    from coaria.backends import context_sync
    runs = []

    def orig(self, scene, flags):
        runs.append(flags)
        self._context_revision = (scene.revision, flags & 7)

    update_context = context_sync._skipping(orig, 7)
    add = context_sync._counted(Scene.add_node)
    scene = Scene()
    jit = SimpleNamespace(_context_revision=None)
    update_context(jit, scene, 1)
    update_context(jit, scene, 1)
    scene.bump_revision()  # a buffer update or a moved node: no new node
    update_context(jit, scene, 1)
    assert len(runs) == 1 and jit._context_revision == (scene.revision, 1)
    update_context(jit, scene, 2)  # other shadow flags
    assert len(runs) == 2
    from genesis.ext.pyrender.node import Node
    add(scene, Node())
    update_context(jit, scene, 2)
    assert len(runs) == 3
    jit._context_revision = None  # the context was deleted
    update_context(jit, scene, 2)
    assert len(runs) == 4

