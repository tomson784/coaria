"""What the backends hand to the shared tool step (`coaria.backends.parts.tool`): edge
velocity, edge point, and no occupied cells while the T0 tool is off. No Genesis scene."""
from types import SimpleNamespace

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from coaria.backends.genesis_fleet import KinematicLoader, KinematicLoaderConfig
from coaria.backends.genesis_wl import GenesisWheelLoaderBackend
from coaria.backends.site_own_scene import OwnSceneSite
from coaria.backends.site_scenarios import build_scenario
from coaria.robots.cad_models import CAD_MODELS
from coaria.terrain.heightfield import MATERIALS, BucketPose, HeightfieldTerrain, StepReport


def _needs(machine):
    if not CAD_MODELS[machine].available():
        pytest.skip(f"assets/models ({machine}) not present")


def _site(machine, **kw):
    _needs(machine)
    return OwnSceneSite(build_scenario(machine, grain_pool=0, **{"motion": "kinematic", **kw})[0])


def _edge(T, g):
    return T[:3, 3] + T[:3, :3] @ np.array([g.edge_xz[0], 0.0, g.edge_xz[1]])


@pytest.mark.parametrize("machine", ["cad_backhoe", "cad_dozer"])
@pytest.mark.parametrize("motion", ["kinematic", "dynamic"])
def test_site_tool_occupies_no_cells_while_the_t0_tool_is_off(machine, motion):
    sim = _site(machine, motion=motion)
    if motion == "dynamic":
        nothing = lambda *a, **k: None
        sim._phys = SimpleNamespace(roles=(), reaction=nothing, command=nothing,
                                    update_support=nothing)
    tick = sim._tick_once if motion == "kinematic" else sim.crawler_pre
    t = sim.terrain
    cells = np.ones(t.height.shape, bool)
    t.blocked, t.shove_blocked, t.shove_hold, t.blade_v = cells, cells, True, np.ones(3)
    t.payload_volume = 0.1
    sim.t0_tool_off = lambda: True
    tick()
    assert t.blocked is None and t.shove_blocked is None and t.blade_v is None
    assert t.shove_hold is False and t.payload_volume == 0.1
    assert sim.gt.last.cut_volume == 0.0


def test_site_pool_update_gives_the_cutting_edge_velocity():
    sim = _site("cad_backhoe")
    got = []
    sim.pool = SimpleNamespace(update_tools=lambda tools, dt: got.append(tools),
                               active_volume=0.0)
    sim.pool_log, sim.proxies, sim._tool_prev = sim._new_pool_log(), {}, None
    g, link = sim.spec.tool.geometry, sim.spec.tool.link
    e0 = _edge(sim.link_T(link), g)
    sim._pool_update(0.05)
    sim.q[sim.spec.joints["bucket"]] += 0.05
    e1 = _edge(sim.link_T(link), g)
    sim._pool_update(0.05)
    assert np.all(got[0][0][1].velocity == 0)
    np.testing.assert_allclose(got[1][0][1].velocity, (e1 - e0) / 0.05, atol=1e-12)
    assert np.linalg.norm(e1 - e0) > 0.01


class _Terrain(HeightfieldTerrain):
    """Records the poses and the relaxed points; every step counts as a cut."""

    def __init__(self):
        super().__init__(20.0, 10.0, 0.5, (-5.0, -5.0), MATERIALS["soil"])
        self.poses, self.centers = [], []

    def interact(self, geom, pose, dt):
        self.poses.append(pose)
        return StepReport(cut_volume=1e-9)

    def relax_local(self, center, half):
        self.centers.append(np.array(center))


def test_kinematic_loader_gives_the_cutting_edge_velocity(tmp_path):
    _needs("cad_wl")
    t = _Terrain()
    m = KinematicLoader(KinematicLoaderConfig(model="cad_wl"), t.material, tmp_path)
    g, dt, edges = m.spec.bucket, 0.01, []
    m.v = 1.0  # rolls out: no Action, so it brakes from here
    for k in range(3):
        m.tick(dt, k, t)
        edges.append(_edge(m.link_T(m.spec.bucket_link), g))
    assert np.all(t.poses[0].velocity == 0)
    for k in (1, 2):
        np.testing.assert_allclose(t.poses[k].velocity, (edges[k] - edges[k - 1]) / dt,
                                   atol=1e-9)
        assert np.linalg.norm(t.poses[k].velocity) > 0.5
    np.testing.assert_allclose(t.centers, edges, atol=1e-12)


def test_wheel_loader_backend_relaxes_around_the_cutting_edge():
    from coaria.robots.wheel_loader import MODELS
    t, g = _Terrain(), MODELS["cad_wl"].bucket
    T = np.eye(4)
    T[:3, 3] = [2.0, 0.5, 0.3]
    be = SimpleNamespace(
        terrain=t, particles=False, truck_load=None, grains=None, kinematic=True,
        spec=SimpleNamespace(bucket=g), gt=SimpleNamespace(edge_pos=None), _prev_edge=None,
        cfg=SimpleNamespace(physics_hz=100, max_terrain_force=1e6),
        _bucket_pose=lambda: BucketPose(T[:3, 3].copy(), T[:3, :3].copy()),
        base_pose=lambda: (np.zeros(3), np.eye(3)))
    be._update_bucket_state = lambda: GenesisWheelLoaderBackend._update_bucket_state(be)
    want = []
    for x in (2.0, 2.01):
        T[0, 3] = x
        GenesisWheelLoaderBackend._terrain_tick(be, 0.01, False)
        want.append(_edge(T, g))
    np.testing.assert_allclose(t.centers, want, atol=1e-12)
    np.testing.assert_allclose(t.poses[1].velocity, [1.0, 0.0, 0.0], atol=1e-9)
    assert np.linalg.norm(want[0] - [2.0, 0.5, 0.3]) > 0.1  # not the link origin
