"""Display meshes of the scenes (`coaria.backends.parts.scene_draw`): the shared steps, and what
each scene draws with them. No Genesis: the debug-mesh calls are recorded."""
from types import SimpleNamespace

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from coaria.backends import marker_inplace, scene_assets, scene_view, wl_visuals
from coaria.backends.parts import scene_draw as SD
from coaria.backends.site_scene import SiteView
from coaria.rendering.shading import terrain_colors
from coaria.robots.cad_models import CAD_MODELS
from coaria.robots.site_machines import site_machine
from coaria.robots.wheel_loader import MODELS
from coaria.terrain.heightfield import MATERIALS, BucketPose, HeightfieldTerrain
from coaria.terrain.vessel import VesselLoad

SOIL = MATERIALS["soil"]
SHADE = {"noise_amp": 0.05, "pile_height": 1.5, "shade": (0.8, 0.25), "detail": False,
         "fnoise": None}


def _needs(*machines):
    for m in machines:
        if not CAD_MODELS[m].available():
            pytest.skip(f"assets/models ({m}) not present")


def _T(x=0.0):
    T = np.eye(4)
    T[0, 3] = x
    return T


def _terrain(material=SOIL):
    t = HeightfieldTerrain(8.0, 4.8, 0.1, (0.0, -2.4), material)  # 3 x 2 tiles
    t.add_pile((4.0, 0.0), 2.0, 1.5)
    return t


def _noise(shape, seed=0):
    return np.random.default_rng(seed).normal(0, 1, shape)


def _load(depth=0.6):
    v = VesselLoad(((0.0, 2.0), (-1.0, 1.0), 0.5), SOIL)
    v.hf.height += np.linspace(0.0, depth, v.hf.nx)[:, None]
    return v


@pytest.fixture
def drawn(monkeypatch):
    """(key, mesh, T) of every debug mesh drawn or removed."""
    log = []

    def replace(scene, dbg, poses, key, mesh, T=None):
        log.append((key, mesh, T))
        if mesh is None:
            dbg.pop(key, None)
        else:
            dbg[key] = mesh
    monkeypatch.setattr(marker_inplace, "replace", replace)
    return log


@pytest.fixture
def calls(monkeypatch):
    """What the scenes pass to the shared steps: name -> [(args, kwargs)], the steps still run."""
    out = {}
    for host in (scene_view, wl_visuals):
        for name in ("terrain_tile_meshes", "payload_mesh", "payload_heap", "bed_load_mesh"):
            fn = getattr(host, name, None)
            if fn is None:
                continue

            def spy(*a, _fn=fn, _name=name, **k):
                out.setdefault(_name, []).append((a, k))
                return _fn(*a, **k)
            monkeypatch.setattr(host, name, spy)
    return out


# ---------------------------------------------------------------- shared steps
def test_a_mesh_goes_to_the_debug_markers_or_to_the_ray_tracer(monkeypatch):
    log, T = [], _T(1.0)
    monkeypatch.setattr(marker_inplace, "replace", lambda *a: log.append(a))
    scene, dbg, poses = object(), {}, {}
    SD.draw_mesh(scene, None, dbg, poses, "k", "mesh", T)
    (s, d, p, *rest), = log
    assert s is scene and d is dbg and p is poses and rest == ["k", "mesh", T]
    shapes = []
    SD.draw_mesh(scene, SimpleNamespace(set=lambda *a: shapes.append(a)), dbg, poses, "k",
                 "mesh", T)
    assert shapes == [("k", "mesh", T)] and len(log) == 1


@pytest.mark.parametrize("detail", [False, True])
def test_only_the_changed_tiles_are_meshed_in_the_colours_of_the_terrain(detail):
    t = _terrain()
    noise, h0 = _noise(t.height.shape), t.height.copy()
    kw = {**SHADE, "noise": noise, "h0": h0, "detail": detail,
          "fnoise": _noise(t.height.shape, 1) if detail else None}
    tiles = scene_assets.TerrainTiles(t.height.shape)
    first = list(SD.terrain_tile_meshes(t, tiles, SOIL.color, **kw))
    assert [k for k, _ in first] == [f"terrain_{k}" for k in range(len(tiles.tiles))]
    assert list(SD.terrain_tile_meshes(t, tiles, SOIL.color, **kw)) == []
    t.height[35:40, 24:28] += 0.2  # inside one tile
    got = list(SD.terrain_tile_meshes(t, tiles, SOIL.color, **kw))
    assert [k for k, _ in got] == ["terrain_2"]
    col = terrain_colors(t.height, t.base, t.cell, SOIL.color, **kw)
    X, Y = np.meshgrid(t.xs, t.ys, indexing="ij")
    want = scene_assets.grid_mesh(*(a[tiles.tiles[2]] for a in (
        X, Y, t.height + 0.02, col, t.height - t.base > 0.005)))
    np.testing.assert_array_equal(got[0][1].vertices, want.vertices)
    np.testing.assert_array_equal(got[0][1].faces, want.faces)
    np.testing.assert_array_equal(got[0][1].visual.vertex_colors, want.visual.vertex_colors)


def test_a_tile_without_material_has_no_mesh():
    t = HeightfieldTerrain(3.0, 3.0, 0.1, (0.0, 0.0), SOIL)
    out = list(SD.terrain_tile_meshes(t, scene_assets.TerrainTiles(t.height.shape), SOIL.color,
                                      noise=_noise(t.height.shape), h0=t.height, **SHADE))
    assert out and all(m is None for _, m in out)


def test_payload_mesh_is_the_heap_between_the_side_gaps():
    _needs("cad_wl")
    t, b, pose = _terrain(), MODELS["cad_wl"].bucket, BucketPose(np.zeros(3), np.eye(3))
    vol, rgb = 0.5 * b.struck_capacity, (0.5, 0.4, 0.3)
    got = SD.payload_mesh(t, b, pose, vol, rgb, side_gap=0.1, shrink=0.9)
    want = scene_assets.heap_mesh(SD.payload_heap(t, b, pose, vol, b.width / 2 - 0.1,
                                                  shrink=0.9), rgb)
    np.testing.assert_array_equal(got.vertices, want.vertices)
    np.testing.assert_array_equal(got.visual.vertex_colors, want.visual.vertex_colors)
    assert np.abs(got.vertices[:, 1]).max() <= b.width / 2 - 0.1 + 1e-9
    assert SD.payload_mesh(t, b, pose, 0.004, rgb, side_gap=0.1, shrink=0.9) is None


@pytest.mark.parametrize("speckled", [False, True])
def test_bed_load_is_shaded_by_its_depth(speckled):
    v, rgb = _load(), np.array([0.5, 0.4, 0.3])
    speckle = 0.04 * _noise(v.hf.height.shape) if speckled else None
    got = SD.bed_load_mesh(v, rgb, shade=(0.7, 0.2), full_depth=0.3, speckle=speckle)
    f = 0.7 + 0.2 * np.minimum((v.hf.height - 0.5) / 0.3, 1.0)
    want = scene_assets.vessel_load_mesh(v, rgb * (f + (speckle if speckled else 0.0))[..., None])
    np.testing.assert_array_equal(got.vertices, want.vertices)
    np.testing.assert_array_equal(got.visual.vertex_colors, want.visual.vertex_colors)
    assert SD.bed_load_mesh(_load(0.0), rgb, shade=(0.7, 0.2), full_depth=0.3) is None


# ---------------------------------------------------------------- what each scene draws
def _tool(name, geometry, x, volume=0.0):
    """A machine at `x` with `volume` in its tool."""
    return SimpleNamespace(name=name, bed=None, payload_volume=volume, unit=SimpleNamespace(
        tool_geometry=geometry, tool_T=lambda: _T(x)))


def _truck(name, x, load):
    return SimpleNamespace(name=name, bed=SimpleNamespace(load=load, T=_T(x)))


def _view(members=(), piles=(1.1, 1.7), cls=scene_view.SceneView):
    t = _terrain()
    v = object.__new__(cls)
    v.__dict__.update(
        scene=None, mirror=None, _drawn={}, _drawn_T={}, _drawn_sig={}, terrain=t, material=SOIL,
        members=members, cfg=SimpleNamespace(piles=[SimpleNamespace(height=h) for h in piles]),
        quality=SimpleNamespace(terrain_detail=True), _drawn_rev=-1, _flow=None,
        _tiles=scene_assets.TerrainTiles(t.height.shape), _h0=t.height.copy(),
        _noise=_noise(t.height.shape), _fnoise=_noise(t.height.shape, 1), _floor=None)
    return v


def _two_tools(*volumes, **kw):
    _needs("cad_backhoe", "cad_wl")
    return _view((_tool("a", site_machine("cad_backhoe").tool.geometry, 1.0, volumes[0]),
                  _tool("b", MODELS["cad_wl"].bucket, 2.0, volumes[1])), **kw)


@pytest.mark.parametrize("piles, peak", [((1.1, 1.7), 1.7), ((), 1.0)])
def test_scene_terrain_tiles(drawn, calls, piles, peak):
    v = _view(piles=piles)
    v._draw_material()
    assert [k for k, _, _ in drawn] == [f"terrain_{k}" for k in range(len(v._tiles.tiles))]
    assert all(T is None for _, _, T in drawn)
    ((terrain, tiles, rgb), kw), = calls["terrain_tile_meshes"]
    assert terrain is v.terrain and tiles is v._tiles and rgb == SOIL.color
    assert kw.pop("noise") is v._noise and kw.pop("fnoise") is v._fnoise
    assert kw.pop("h0") is v._h0
    assert kw == {"noise_amp": 0.05, "pile_height": peak, "shade": (0.8, 0.25), "detail": True,
                  "floor": None}
    drawn.clear()
    v._draw_material()  # the same terrain revision: no tiles
    assert drawn == []


def test_scene_tool_contents(drawn, calls):
    v = _two_tools(0.2, 0.5)
    v._draw_material()
    got = {k: (m, T) for k, m, T in drawn if k.startswith("load")}
    assert list(got) == ["load_a", "load_b"]
    for (args, kw), m, x in zip(calls["payload_mesh"], v.members, (1.0, 2.0), strict=True):
        mesh, T = got[f"load_{m.name}"]
        assert mesh is not None and T[0, 3] == args[2].origin[0] == x
        assert args[0] is v.terrain and args[1] is m.unit.tool_geometry
        assert args[3:] == (m.payload_volume, SOIL.color)
        assert kw == {"side_gap": 0.05, "shrink": 0.95}
    drawn.clear()
    v._draw_material()  # the same heaps: kept
    assert drawn == [] and len(calls["payload_mesh"]) == 2
    v.members[0].payload_volume = 0.005
    v._draw_material()
    assert drawn == [("load_a", None, None)]


def test_the_picture_of_a_site_simulator_draws_the_tool_content_every_time(drawn, calls):
    v = _two_tools(0.2, 0.0, cls=SiteView)
    for _ in range(2):
        drawn.clear()
        v._draw_material()
        assert [(k, m is None) for k, m, _ in drawn[-2:]] == [("load_a", False), ("load_b", True)]
    assert len(calls["payload_mesh"]) == 2


def test_scene_bed_load(drawn, calls):
    load = _load()
    v = _view((_truck("t", 3.0, load),))
    v._draw_material()
    key, mesh, T = drawn[-1]
    assert key == "load_t" and mesh is not None and T[0, 3] == 3.0
    want = ((load, SOIL.color), {"shade": (0.85, 0.15), "full_depth": 1.5})
    assert calls["bed_load_mesh"] == [want]
    v._draw_material()  # the same surface: kept
    assert len(calls["bed_load_mesh"]) == 1
    load.hf.revision += 1
    v._draw_material()
    assert calls["bed_load_mesh"] == [want, want]
    load.hf.height[...] = load.hf.base
    v._draw_material()
    assert drawn[-1] == ("load_t", None, None)


def _wl(material=SOIL):
    _needs("cad_wl")
    t = _terrain(material)
    nx, ny = t.height.shape
    v = object.__new__(wl_visuals.WLVisuals)
    v.__dict__.update(
        scene=None, mirror=None, _dbg={}, _dbg_T={}, spec=MODELS["cad_wl"], material=material,
        cfg=SimpleNamespace(pile_height=2.2, seed=4), truck_T=_T(6.0), _tiles=None,
        rocky=material.display_stone_diameter is not None,
        quality=SimpleNamespace(terrain_detail=True), _color_noise=_noise((nx, ny)),
        _fnoise=_noise((nx + 1, ny + 1), 1))
    v.invalidate()
    return v, t, BucketPose(np.array([1.0, 0.0, 1.0]), np.eye(3))


@pytest.mark.parametrize("name, amp", [("soil", 0.04), ("coarse_rock", 0.09)])
def test_wheel_loader_terrain_tiles(drawn, calls, name, amp):
    v, t, _ = _wl(MATERIALS[name])
    keys = [k for k, _ in v._terrain_meshes(t)]
    assert keys == [f"terrain_{k}" for k in range(len(v._tiles.tiles))]
    ((terrain, tiles, rgb), kw), = calls["terrain_tile_meshes"]
    assert terrain is t and tiles is v._tiles and rgb == v.material.color
    nx, ny = t.height.shape
    np.testing.assert_array_equal(kw.pop("noise"), v._color_noise)
    np.testing.assert_array_equal(kw.pop("fnoise"), v._fnoise[:nx, :ny])
    np.testing.assert_array_equal(kw.pop("h0"), t.height)
    assert kw == {"noise_amp": amp, "pile_height": 2.2, "shade": (0.78, 0.3), "detail": True}


def test_wheel_loader_draws_tiles_payload_and_truck_load(drawn, calls):
    v, t, pose = _wl()
    load = _load()
    t.payload_volume = 0.009  # below the wheel loader's limit
    v.draw(t, pose, load, 0.0)
    n = len(v._tiles.tiles)
    assert [k for k, _, _ in drawn] == [*(f"terrain_{k}" for k in range(n)), "payload",
                                        "payload_rocks", "truck_load"]
    assert drawn[n][1] is None and drawn[-1][1] is not None and drawn[-1][2] is v.truck_T
    ((vl, rgb), kw), = calls["bed_load_mesh"]
    assert vl is load and rgb == SOIL.color
    np.testing.assert_array_equal(kw.pop("speckle"),
                                  0.04 * v._color_noise[:load.hf.nx, :load.hf.ny])
    assert kw == {"shade": (0.82, 0.25), "full_depth": 1.2}
    drawn.clear()
    t.payload_volume = 0.5
    v.draw(t, pose, load, 0.05)  # tiles and load unchanged
    (key, mesh, T), = drawn
    assert key == "payload" and mesh is not None and T[0, 3] == 1.0
    (args, kw), = calls["payload_heap"]
    assert args == (t, v.spec.bucket, pose, 0.5, v.spec.bucket.width / 2 - 0.08)
    assert kw == {"seed": 25}
    want = scene_assets.heap_mesh(SD.payload_heap(*args, **kw), SOIL.color, color_amp=0.05)
    np.testing.assert_array_equal(mesh.visual.vertex_colors, want.visual.vertex_colors)
    load.hf.height[...] = load.hf.base
    load.hf.revision += 1
    v.draw(t, pose, load, 0.1)
    assert drawn[-1][:2] == ("truck_load", None)  # an emptied bed: removed


@pytest.mark.parametrize("make", [_view, lambda: _wl()[0]], ids=["scene", "wheel_loader"])
def test_with_a_ray_tracer_the_scene_meshes_go_to_its_mirror(drawn, make):
    sim, shapes, T = make(), [], _T(1.0)
    sim.mirror = SimpleNamespace(set=lambda *a: shapes.append(a))
    sim._replace("k", "mesh", T)
    assert shapes == [("k", "mesh", T)] and drawn == []


def test_wheel_loader_payload_of_rocky_material(drawn):
    v, t, pose = _wl(MATERIALS["coarse_rock"])
    v._pay = {k: np.zeros(0) for k in ("a", "s", "r")}
    t.payload_volume = 0.5
    v._draw_payload(t, pose)
    b = v.spec.bucket
    want = scene_assets.heap_mesh(SD.payload_heap(t, b, pose, 0.5, b.width / 2 - 0.08, seed=25),
                                  v.material.color, color_amp=0.09)
    assert [k for k, _, _ in drawn] == ["payload", "payload_rocks"] and drawn[1][1] is None
    np.testing.assert_array_equal(drawn[0][1].visual.vertex_colors, want.visual.vertex_colors)
