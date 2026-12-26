"""Mesh conversion of the experimental Nyx mirror (no Genesis / Nyx needed)."""
import pytest

np = pytest.importorskip("numpy")
trimesh = pytest.importorskip("trimesh")

from coaria.backends.nyx_mirror import face_soup
from coaria.backends.raytrace_mirror import palette_mesh


@pytest.mark.parametrize("posed", [False, True])
def test_face_soup_matches_the_luisa_mirror(posed):
    m = trimesh.creation.icosphere(subdivisions=2)
    m.visual.vertex_colors = np.random.default_rng(0).integers(0, 256, (len(m.vertices), 4),
                                                               dtype=np.uint8)
    T = trimesh.transformations.rotation_matrix(0.7, (1, 2, 3), (0.1, 0.2, 0.3)) if posed else None
    verts, uvs = face_soup(m, T)
    want_v, _, _, want_uv = palette_mesh(m, T)
    assert verts.dtype == uvs.dtype == np.float32
    np.testing.assert_allclose(verts, want_v, atol=1e-5)
    np.testing.assert_allclose(uvs, want_uv, atol=1e-6)


def test_mesh_without_colours_is_grey():
    m = trimesh.Trimesh([[0, 0, 0], [1, 0, 0], [0, 1, 0]], [[0, 1, 2]], process=False)
    verts, uvs = face_soup(m)
    assert verts.shape == (3, 3) and np.ptp(uvs, axis=0).max() == 0


def test_arena_keeps_every_mesh_through_random_changes():
    """Applying clears then writes to a buffer always leaves exactly the current meshes."""
    from coaria.backends.nyx_mirror import TriangleArena
    rng = np.random.default_rng(1)
    arena, want = TriangleArena(400), {}
    owner = np.zeros(400, int)  # value of the first vertex of each drawn triangle, 0 = cleared
    for step in range(1, 600):
        key = f"k{rng.integers(6)}"
        n = int(rng.integers(0, 50))
        verts = np.full((3 * n, 3), step, np.float32)
        arena.set(key, verts, np.zeros((3 * n, 2), np.float32))
        want[key] = (step, n)
        if rng.random() < 0.4:
            clear, write = arena.take()
            for a, b in clear:
                owner[a:b] = 0
            for a, v, _ in write:
                owner[a:a + len(v) // 3] = v[::3, 0]
            got = {int(s): int((owner == s).sum()) for s in np.unique(owner) if s}
            assert got == {s: m for s, m in want.values() if m}
            assert arena.used == sum(m for _, m in want.values())


def test_arena_refuses_more_than_its_budget():
    from coaria.backends.nyx_mirror import TriangleArena
    arena = TriangleArena(10)
    with pytest.raises(ValueError, match="no room for 'big'"):
        arena.set("big", np.zeros((33, 3), np.float32), np.zeros((33, 2), np.float32))


@pytest.mark.parametrize(("option", "text"), [
    ({"motion": "kinematic"}, "kinematic"), ({"grain_pool": 10}, "grain_pool"),
    ({"render_mode": "async"}, "async"), ({"show_viewer": True}, "show_viewer")])
def test_wheel_loader_refuses_what_nyx_does_not_draw(option, text):
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    with pytest.raises(ValueError, match=text):
        GenesisWheelLoaderBackend(GenesisWLConfig(cameras=("ego",), renderer="nyx", **option))


@pytest.mark.parametrize(("option", "text"), [
    ({"granular": "mpm", "device": "gpu"}, "mpm"), ({"render_mode": "split"}, "split"),
    ({"show_viewer": True}, "show_viewer")])
def test_site_machines_refuse_what_nyx_does_not_draw(option, text):
    from coaria.backends.genesis_site import SiteConfig, SiteSimulator
    with pytest.raises(ValueError, match=f"'nyx' is experimental.*{text}"):
        SiteSimulator(SiteConfig(machine="cad_backhoe", cameras=("chase",), renderer="nyx",
                                 **{"motion": "kinematic", **option}))


def test_fleet_refuses_particles_with_nyx():
    from coaria.backends.genesis_fleet import FleetConfig, FleetSimulator
    with pytest.raises(ValueError, match="'nyx' is experimental.*granular"):
        FleetSimulator(FleetConfig(cameras=("overview",), renderer="nyx", granular=object(),
                                   motion="kinematic"))


def test_solvers_are_drawn_as_one_and_hidden_entities_leave_the_picture():
    torch = pytest.importorskip("torch")
    from types import SimpleNamespace as NS

    from coaria.backends.nyx_mirror import HIDDEN_Z, _Solvers

    def solver(n, start):
        pos = start + torch.arange(3.0 * n).reshape(1, n, 3)
        ctx = NS(get_shapes=lambda: (NS(pos=pos, quat=torch.full((1, n, 4), start)),),
                 dynamic_textures=NS(get=lambda vmesh: [start]))
        return NS(n_vgeoms=n, vgeoms=[NS(entity=object()) for _ in range(n)], render_context=ctx)

    rigid, drawn, mirror = solver(3, 0.0), solver(2, 100.0), NS(hidden=frozenset())
    both = _Solvers(NS(rigid_solver=rigid, kinematic_solver=drawn), mirror)
    assert both.n_vgeoms == 5 and both.vgeoms == [*rigid.vgeoms, *drawn.vgeoms]
    assert both.render_context.dynamic_textures.get(None) == [0.0, 100.0]
    shapes = both.render_context.get_shapes()[0]
    assert shapes.pos[0, :, 0].tolist() == [0.0, 3.0, 6.0, 100.0, 103.0]
    assert shapes.quat[0, :, 0].tolist() == [0.0] * 3 + [100.0] * 2
    for hide in ([1], [0, 4], []):  # also shown again; the solver's own poses stay
        mirror.hidden = frozenset(id(both.vgeoms[i].entity) for i in hide)
        z = both.get_shapes()[0].pos[0, :, 2]
        assert (z == HIDDEN_Z).nonzero().flatten().tolist() == hide
    # an empty solver has no shapes to ask for
    alone = _Solvers(NS(rigid_solver=rigid, kinematic_solver=solver(0, 0.0)), mirror)
    assert alone.get_shapes()[0].pos.shape == (1, 3, 3)


def test_other_backends_refuse_nyx():
    from coaria.backends.render_setup import scene_kwargs
    from coaria.rendering.quality import render_quality
    q = render_quality(renderer="nyx")
    assert q.name == "balanced"
    with pytest.raises(ValueError, match="not offered by this backend"):
        scene_kwargs(q)
