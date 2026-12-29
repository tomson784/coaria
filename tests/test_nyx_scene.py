"""`--renderer nyx` in a `MachineScene`: what reaches `NyxMirror` and the cameras. Nyx itself is
replaced by the rasterizer (it needs native Linux and an environment of its own), so the pictures
are not tested here."""
from contextlib import contextmanager
from typing import ClassVar

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")
gs = pytest.importorskip("genesis")

from coaria.backends import nyx_mirror
from coaria.backends.genesis_site import Pile
from coaria.backends.machine_scene import MachineEntry, MachineScene, MachineSceneConfig
from coaria.robots.cad_models import CAD_MODELS

pytestmark = pytest.mark.skipif(not all(m.available() for m in CAD_MODELS.values()),
                                reason="assets/models not present")


class Mirror(nyx_mirror.NyxMirror):
    """The real arena and mesh conversion, without the plugin."""

    made: ClassVar[list] = []

    def __init__(self, triangles, cache_dir):
        self.arena = nyx_mirror.TriangleArena(triangles)
        self.hidden, self.updates, self.shown = frozenset(), 0, {}
        self.built = False
        self.made.append(self)

    def set(self, key, mesh, T=None):
        super().set(key, mesh, T)
        self.shown[key] = 0 if mesh is None else len(mesh.faces)

    @contextmanager
    def building(self):
        yield self
        self.built = True


class Camera:
    """The rasterizer with the arguments of a `NyxCamera`; it draws no display mesh."""

    def __init__(self, cam):
        self.cam, self.poses = cam, 0

    def set_pose(self, pos, lookat, up=(0.0, 0.0, 1.0)):
        self.cam.set_pose(pos=pos, lookat=lookat, up=up)
        self.poses += 1

    def render(self, rgb=True, depth=False, force_render=False):
        assert not depth
        return self.cam.render(rgb=rgb, force_render=force_render)


@pytest.fixture
def mirrors(monkeypatch):
    monkeypatch.setattr(Mirror, "made", [])
    monkeypatch.setattr(nyx_mirror, "NyxMirror", Mirror)
    monkeypatch.setattr(nyx_mirror, "add_nyx_camera", lambda scene, q, res, fov, far: Camera(
        scene.add_camera(res=res, fov=fov, far=far)))
    return Mirror.made


def _scene(tmp_path, **kw):
    return MachineScene(MachineSceneConfig(**{
        "machines": (MachineEntry("digger", "cad_backhoe", (0.0, 0.0, 0.0), "kinematic"),
                     MachineEntry("truck", "cad_truck", (0.0, 9.0, 0.0), "kinematic")),
        "piles": (Pile((7.0, 0.0), 2.0, 1.2),), "out_dir": str(tmp_path), "renderer": "nyx",
        "cameras": ("overview", "ego_digger"), "camera_res": (96, 64), "grain_pool": 0, **kw}))


@pytest.mark.parametrize("mode", ["sync", "deferred"])
def test_everything_that_changes_reaches_the_mirror(tmp_path, mirrors, mode):
    s = _scene(tmp_path, render_mode=mode)
    s.connect()
    m, = mirrors
    assert m.built and any(k.startswith("scenery") for k in m.shown)
    assert m.shown.get("load_truck", 0) == 0
    before = dict(s.frames)
    s.machines["digger"].unit.yaw += 1.0
    s.machines["truck"].bed.load.add(np.array([2.3, 0.0]), 1.5)
    s.terrain.deposit(7.0, 0.0, 3.0)
    n = m.updates
    s.step(5)
    assert m.shown["load_truck"] > 0 and m.updates > n + 1  # the load and a terrain tile
    assert (s.frames["overview"] != before["overview"]).any()  # drawn anew, never stepped
    s.reset()
    s.step(5)
    assert m.shown["load_truck"] == 0 and len(mirrors) == 1


def test_only_the_active_grains_are_drawn(tmp_path, mirrors):
    s = _scene(tmp_path, grain_pool=6, scenery=False)
    s.connect()
    s.step(5)
    drawn, active = s._view._drawn_grains.entities, s._grains.pool.active
    assert not active.all()
    assert mirrors[0].hidden == {id(e) for e, on in zip(drawn, active, strict=True) if not on}


@pytest.mark.parametrize("motion", ["kinematic", "dynamic"])
def test_a_wheel_loader_with_grains_in_both_motion_models(tmp_path, mirrors, motion):
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    from coaria.core.contracts import Action
    wl = GenesisWheelLoaderBackend(GenesisWLConfig(
        model="cad_wl", motion=motion, grain_pool=6, cameras=("side",), renderer="nyx",
        camera_res=(96, 64), scenery=False, out_dir=str(tmp_path)))
    wl.connect()
    wl.reset(seed=0)
    first = wl._frames["side"][0].copy()
    for k in range(20):
        st = wl._stamp()
        wl.send_action(Action(st, st.ns + 100_000_000, k, 2.0, 0.0, 0.0, 0.0))
        wl.step(5)
    assert (np.abs(wl._frames["side"][0].astype(int) - first) > 20).any(axis=-1).sum() > 20
    m, = mirrors
    drawn, active = wl._host.view._drawn_grains.entities, wl.grains.active
    assert len(drawn) == 6 and not active.all()
    assert m.hidden == {id(e) for e, on in zip(drawn, active, strict=True) if not on}
    wl.disconnect()


def test_the_single_machine_backends_and_the_fleet_draw_with_nyx(tmp_path, mirrors):
    from coaria.backends.genesis_fleet import FleetConfig, FleetSimulator
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    from coaria.backends.site_scenarios import build_scenario
    kw = {"renderer": "nyx", "camera_res": (96, 64), "scenery": False}
    site = SiteSimulator(build_scenario("cad_backhoe20", cameras=("chase",), grain_pool=6,
                                        out_dir=str(tmp_path / "site"), **kw)[0])
    site.step(5)
    wl = GenesisWheelLoaderBackend(GenesisWLConfig(
        model="cad_wl", cameras=("ego", "chase"), out_dir=str(tmp_path / "wl"), **kw))
    wl.connect()
    wl.reset(seed=0)
    wl.step(5)
    fleet = FleetSimulator(FleetConfig(cameras=("overview",), grain_pool=6, out_dir=str(tmp_path / "fleet"),
                                       **kw))
    fleet.step()
    assert len(mirrors) == 3 and all(m.built and m.updates for m in mirrors)
    assert mirrors[0].hidden and mirrors[2].hidden  # their grains that wait
    for frames in (site.frames, wl._frames, fleet.frames):
        assert frames
