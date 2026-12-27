"""Display meshes of the scenes (`coaria.backends.parts.scene_draw`): the shared steps, and what
each scene draws with them. No Genesis: the debug-mesh calls are recorded."""
from types import SimpleNamespace

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from coaria.backends import (
    fleet_own_scene,
    marker_inplace,
    scene_assets,
    site_own_scene,
    wl_visuals,
)
from coaria.backends.parts import scene_draw as SD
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
    """(key, mesh, T) of every debug mesh drawn or removed. The drawn robots stay where they are."""
    log = []
    monkeypatch.setattr(fleet_own_scene, "pose_entities", lambda poses: None)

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
    for host in (fleet_own_scene, site_own_scene, wl_visuals):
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
def _site(machine="cad_backhoe", piles=(1.1, 1.7), vessel=None):
    _needs(machine)
    t = _terrain()
    sim = object.__new__(site_own_scene.OwnSceneSite)
    pose = BucketPose(np.array([4.0, 0.0, 1.0]), np.eye(3))
    sim.__dict__.update(
        scene=None, mirror=None, _dbg={}, _dbg_T={}, terrain=t, material=SOIL, _drawn_rev=-1,
        cfg=SimpleNamespace(piles=[SimpleNamespace(height=h) for h in piles], conveyor=None),
        spec=site_machine(machine), quality=SimpleNamespace(terrain_detail=True), vessel=vessel,
        conveyor=None, conveyor_on=False, _tiles=scene_assets.TerrainTiles(t.height.shape),
        _h0=t.height.copy(), _noise=_noise(t.height.shape), _fnoise=_noise(t.height.shape, 1),
        _update_tool=lambda track_velocity=True: pose, vessel_T=lambda: _T(5.0))
    return sim, t, pose


@pytest.mark.parametrize("piles, peak", [((1.1, 1.7), 1.7), ((), 1.0)])
def test_site_terrain_tiles(drawn, calls, piles, peak):
    sim, t, _ = _site(piles=piles)
    sim._draw()
    n = len(sim._tiles.tiles)
    assert [k for k, _, _ in drawn] == [*(f"terrain_{k}" for k in range(n)), "payload"]
    assert all(T is None for _, _, T in drawn) and drawn[-1][1] is None
    ((terrain, tiles, rgb), kw), = calls["terrain_tile_meshes"]
    assert terrain is t and tiles is sim._tiles and rgb == SOIL.color
    assert kw.pop("noise") is sim._noise and kw.pop("fnoise") is sim._fnoise
    assert kw.pop("h0") is sim._h0
    assert kw == {"noise_amp": 0.05, "pile_height": peak, "shade": (0.8, 0.25), "detail": True}
    drawn.clear()
    sim._draw()  # the same terrain revision: no tiles
    assert [k for k, _, _ in drawn] == ["payload"]


def test_site_payload(drawn, calls):
    sim, t, pose = _site()
    t.payload_volume = 0.005
    sim._draw()
    assert drawn[-1][:2] == ("payload", None) and "payload_mesh" not in calls
    t.payload_volume = 0.2
    sim._draw()
    key, mesh, T = drawn[-1]
    assert key == "payload" and mesh is not None
    np.testing.assert_array_equal(T, [[1, 0, 0, 4], [0, 1, 0, 0], [0, 0, 1, 1], [0, 0, 0, 1]])
    (args, kw), = calls["payload_mesh"]
    assert args == (t, sim.spec.tool.geometry, pose, 0.2, SOIL.color)
    assert kw == {"side_gap": 0.05, "shrink": 0.95}


def test_site_vessel_load(drawn, calls):
    load = _load()
    sim, _, _ = _site("cad_truck", vessel=load)
    sim._draw()
    key, mesh, T = drawn[-2]
    assert key == "vessel_load" and mesh is not None and T[0, 3] == 5.0
    assert drawn[-1] == ("flow", None, None)
    assert calls["bed_load_mesh"] == [((load, SOIL.color),
                                       {"shade": (0.85, 0.15), "full_depth": 1.5})]
    load.hf.height[...] = load.hf.base
    sim._draw()
    assert drawn[-2] == ("vessel_load", None, None)


class _Entity:
    def __init__(self, T, tool_T, tool_geometry):
        self.T, self._tool_T, self.tool_geometry = T, tool_T, tool_geometry

    def display_q(self):
        return {}

    def base_T(self):
        return self.T

    def tool_T(self):
        return self._tool_T


def _fleet():
    _needs("cad_backhoe", "cad_wl")
    t = _terrain()
    sim = object.__new__(fleet_own_scene.OwnSceneFleet)
    exc = _Entity(_T(), _T(1.0), site_machine("cad_backhoe").tool.geometry)
    loader = _Entity(_T(), _T(2.0), MODELS["cad_wl"].bucket)
    slot = lambda v: SimpleNamespace(payload_volume=v)
    loader.slot = slot(0.0)
    sim.__dict__.update(
        _built=True, scene=None, mirror=None, _dbg={}, _dbg_T={}, _dbg_sig={},
        terrain=t, material=SOIL, _drawn_rev=-1,
        quality=SimpleNamespace(terrain_detail=True, renderer="rasterizer"),
        _tiles=scene_assets.TerrainTiles(t.height.shape), _h0=t.height.copy(),
        _noise=_noise(t.height.shape), _fnoise=_noise(t.height.shape, 1), exc=exc, loader=loader,
        exc_slot=slot(0.0), exc_robot=None, wl_robot=None, pool=None, cams={}, pipe=None,
        trucks=[SimpleNamespace(name="truck_a", T=_T(3.0), load=_load())], _truck_ents={},
        _truck_mesh={"truck_a": "truck mesh"}, _truck_drawn={}, t_ns=0,
        timing={"vis": 0.0, "render": 0.0}, _pose_robot=lambda *a: a,
        _cam_frames=SimpleNamespace(begin=lambda pipe: None, end=lambda pipe: None))
    return sim, t


def test_fleet_terrain_tiles(drawn, calls):
    sim, t = _fleet()
    sim._render()
    n = len(sim._tiles.tiles)
    assert [k for k, _, _ in drawn] == [*(f"terrain_{k}" for k in range(n)), "pay_exc", "pay_wl",
                                        "truck_a", "truck_a_load"]
    ((terrain, tiles, rgb), kw), = calls["terrain_tile_meshes"]
    assert terrain is t and tiles is sim._tiles and rgb == SOIL.color
    assert kw.pop("noise") is sim._noise and kw.pop("fnoise") is sim._fnoise
    assert kw.pop("h0") is sim._h0
    assert kw == {"noise_amp": 0.05, "pile_height": 2.0, "shade": (0.8, 0.25), "detail": True}
    drawn.clear()
    sim._render()  # nothing changed
    assert [k for k, _, _ in drawn] == ["pay_exc", "pay_wl"]


def test_fleet_payloads(drawn, calls):
    sim, t = _fleet()
    sim.exc_slot.payload_volume, sim.loader.slot.payload_volume = 0.2, 0.5
    sim._render()
    got = {k: (m, T) for k, m, T in drawn if k.startswith("pay")}
    assert got["pay_exc"][0] is not None and got["pay_exc"][1][0, 3] == 1.0
    assert got["pay_wl"][0] is not None and got["pay_wl"][1][0, 3] == 2.0
    for (args, kw), geom, x, vol in zip(
            calls["payload_mesh"], (sim.exc.tool_geometry, sim.loader.tool_geometry),
            (1.0, 2.0), (0.2, 0.5), strict=True):
        assert args[0] is t and args[1] is geom and args[2].origin[0] == x
        assert args[3:] == (vol, SOIL.color) and kw == {"side_gap": 0.08, "shrink": 0.95}
    sim._render()  # the same heaps: kept
    assert len(calls["payload_mesh"]) == 2
    sim.exc_slot.payload_volume = 0.005
    sim._render()
    assert drawn[-1] == ("pay_exc", None, None)


def test_fleet_truck_load(drawn, calls):
    sim, _ = _fleet()
    sim._render()
    key, mesh, T = drawn[-1]
    assert key == "truck_a_load" and mesh is not None and T[0, 3] == 3.0
    load = sim.trucks[0].load
    assert calls["bed_load_mesh"] == [((load, SOIL.color),
                                       {"shade": (0.82, 0.25), "full_depth": 1.2})]
    load.hf.revision += 1
    sim._render()
    assert len(calls["bed_load_mesh"]) == 2


def test_fleet_mesh_drawn_directly_is_not_taken_for_a_kept_one(drawn):
    sim, _ = _fleet()
    sim._place("k", lambda s: True, lambda: ("built", 1), _T())
    sim._replace("k", "other", _T())
    sim._place("k", lambda s: True, lambda: ("built again", 1), _T())
    assert [m for _, m, _ in drawn] == ["built", "other", "built again"]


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


@pytest.mark.parametrize("scene", [_site, _fleet, _wl])
def test_with_a_ray_tracer_the_scene_meshes_go_to_its_mirror(drawn, scene):
    sim, shapes, T = scene()[0], [], _T(1.0)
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
