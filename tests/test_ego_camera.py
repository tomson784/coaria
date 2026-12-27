"""Body-fixed forward-facing robot camera ("ego"): mount data, pose math (follows the body's yaw /
pitch / roll and the excavator swing, never the tool), config parsing, and acquisition
stamps. CPU only; no private models; site / fleet checks build no Genesis scene."""
import subprocess
import sys
from types import SimpleNamespace

import pytest

np = pytest.importorskip("numpy")

from coaria.rendering.ego_camera import R_BODY_OPTICAL, ego_pose, mount_T, optical_T, pinhole_K
from coaria.robots.camera_mounts import EGO_CAMERA, EGO_MOUNTS, CameraMount, ego_mount
from coaria.robots.kinematics import rpy_matrix

M0 = CameraMount("base", (1.0, 0.2, 2.5), (0.0, 0.0, 0.0), 60.0)


def _T(R=None, p=(0.0, 0.0, 0.0)):
    T = np.eye(4)
    T[:3, :3] = np.eye(3) if R is None else R
    T[:3, 3] = p
    return T


# ---------------------------------------------------------------- pose math
def test_identity_parent_puts_camera_at_mount_looking_forward():
    pos, look, up = ego_pose(np.eye(4), M0)
    assert np.allclose(pos, M0.xyz)
    assert np.allclose(look - pos, (1, 0, 0)) and np.allclose(up, (0, 0, 1))


def test_positive_pitch_looks_down():
    m = CameraMount("base", (0, 0, 2), (0, 20, 0), 60)
    pos, look, up = ego_pose(np.eye(4), m)
    d = look - pos
    assert d[2] == pytest.approx(-np.sin(np.radians(20)))
    assert d[0] > 0 and up[0] > 0 and up[2] > 0  # up tilts forward with the nose down


@pytest.mark.parametrize("rpy", [(0.2, 0, 0), (0, -0.15, 0), (0.1, 0.12, 1.3)])
def test_camera_rolls_and_pitches_with_the_body(rpy):
    """The camera frame is the body frame times the mount: up / forward follow the body."""
    R = rpy_matrix(*rpy)
    base = _T(R, (3.0, -2.0, 0.7))
    pos, look, up = ego_pose(base, M0)
    assert np.allclose(pos, R @ np.asarray(M0.xyz) + base[:3, 3])
    assert np.allclose(look - pos, R[:, 0]) and np.allclose(up, R[:, 2])
    assert np.dot(look - pos, up) == pytest.approx(0.0, abs=1e-12)


def test_optical_frame_is_rep103():
    """camera_ego_optical: z forward, x right, y down (in the body frame of the camera)."""
    assert np.allclose(R_BODY_OPTICAL @ [0, 0, 1], [1, 0, 0])  # optical z = body forward
    assert np.allclose(R_BODY_OPTICAL @ [1, 0, 0], [0, -1, 0])  # optical x = body right
    assert np.allclose(R_BODY_OPTICAL @ [0, 1, 0], [0, 0, -1])  # optical y = body down
    assert np.isclose(np.linalg.det(R_BODY_OPTICAL), 1.0)
    T = optical_T(M0)
    assert np.allclose(T[:3, 3], M0.xyz) and np.allclose(T[:3, 2], mount_T(M0)[:3, 0])


def test_pinhole_K_from_vertical_fov():
    K = pinhole_K(60.0, (640, 360))
    assert K[0, 0] == K[1, 1] == pytest.approx(180.0 / np.tan(np.radians(30)))
    assert (K[0, 2], K[1, 2]) == (320.0, 180.0)
    # the top image edge is half the vertical FOV above the optical axis
    assert np.degrees(np.arctan(K[1, 2] / K[1, 1])) == pytest.approx(30.0)


# ---------------------------------------------------------------- mounts / config
PUBLIC = ("cad_wl", "cad_backhoe", "cad_backhoe20", "cad_dozer", "cad_truck")
# front x of the cab roof / glass in the parent frame (CPU mesh bounds, provisional;
# docs/interface_contract.md ポリシー用カメラ): the camera sits ahead of it, outside the glass
CAB_FRONT_X = {"cad_wl": 1.70, "cad_backhoe": 0.77,
               "cad_backhoe20": 1.785,  # front glass pane (x 1.775..1.785)
               "cad_dozer": 0.53, "cad_truck": 4.966}


def test_every_public_machine_has_a_mount_and_no_private_one():
    assert set(EGO_MOUNTS) == set(PUBLIC)
    for name in ("local_test_a", "local_test_b"):
        assert name not in EGO_MOUNTS
        with pytest.raises(ValueError, match="no 'ego' camera mount"):
            ego_mount(name)


@pytest.mark.parametrize("model", sorted(CAB_FRONT_X))
def test_mounts_are_ahead_of_the_cab_and_look_forward_down(model):
    m = EGO_MOUNTS[model]
    assert m.xyz[0] > CAB_FRONT_X[model]
    assert 0.0 <= m.rpy_deg[1] <= 45.0 and m.rpy_deg[0] == m.rpy_deg[2] == 0.0
    # the image top stays within 5 deg below the horizon (the view ahead, not only the tool)
    assert m.rpy_deg[1] - m.vfov_deg / 2 <= 5.0
    assert 50.0 <= m.vfov_deg <= 80.0


def test_excavator_mounts_are_on_the_upper_structure():
    pytest.importorskip("trimesh")
    from coaria.robots.site_machines import site_machine
    for name in ("cad_backhoe", "cad_backhoe20"):
        try:
            spec = site_machine(name)
        except (FileNotFoundError, KeyError, ValueError, OSError):
            continue  # assets not present
        assert EGO_MOUNTS[name].parent == spec.extra["body_link"]


def test_mount_config_parsing():
    m = CameraMount.from_dict({"parent": "swing_link", "xyz": [1, 0, 2], "rpy_deg": [0, 10, 0],
                               "vfov_deg": 70})
    assert m == CameraMount("swing_link", (1.0, 0.0, 2.0), (0.0, 10.0, 0.0), 70.0)
    assert ego_mount("cad_wl", {"xyz": (2, 0, 3)}).xyz == (2.0, 0.0, 3.0)  # override wins
    assert ego_mount("local_test_a", m) is m  # a calibrated override works for any model
    with pytest.raises(ValueError, match="unknown keys"):
        CameraMount.from_dict({"xyz": (0, 0, 0), "fov": 60})
    with pytest.raises(ValueError):
        CameraMount("base", (0, 0, 0), (0, 0, 0), 0.0)
    with pytest.raises(ValueError):
        CameraMount("base", (0, 0), (0, 0, 0), 60.0)


# ---------------------------------------------------------------- wheel loader
def _wl_cfg(cameras, model="cad_wl", **kw):
    return SimpleNamespace(model=model, cameras=cameras, camera_fixed={}, **kw)


def test_wheel_loader_ego_is_body_fixed_and_cab_unchanged():
    from coaria.backends.wl_visuals import CAMERA_PRESETS, camera_fov, camera_poses
    assert EGO_CAMERA in CAMERA_PRESETS and "cab" in CAMERA_PRESETS
    R = rpy_matrix(0.05, -0.08, 0.7)
    base = np.array([2.0, 1.0, 0.65])
    cfg = _wl_cfg(("cab", "ego"))
    p1 = camera_poses(cfg, base, R, np.array([8.0, 2.0, 0.3]))
    p2 = camera_poses(cfg, base, R, np.array([6.0, 4.0, 2.5]))  # bucket raised elsewhere
    # ego does not follow the tool; cab (looks at the bucket) still does, as before
    assert all(np.array_equal(a, b) for a, b in zip(p1["ego"], p2["ego"], strict=True))
    assert not np.allclose(p1["cab"][1], p2["cab"][1])
    fwd = np.array([R[0, 0], R[1, 0], 0.0]) / np.hypot(R[0, 0], R[1, 0])
    assert len(p1["cab"]) == 2  # regression: cab is (pos, look-at) with the old formula
    assert np.allclose(p1["cab"][0], base + 0.6 * fwd + [0, 0, 3.2])
    assert np.allclose(p1["cab"][1], np.array([8.0, 2.0, 0.3]) + 1.5 * fwd)
    pos, look, up = p1["ego"]
    m = EGO_MOUNTS["cad_wl"]
    Rm = R @ rpy_matrix(*np.radians(m.rpy_deg))
    assert np.allclose(pos, base + R @ np.asarray(m.xyz))
    assert np.allclose(look - pos, Rm[:, 0]) and np.allclose(up, Rm[:, 2])
    assert camera_fov(cfg, "ego") == m.vfov_deg and camera_fov(cfg, "cab") == 55.0
    # an ego_mount override in the config is used
    over = CameraMount("base", (0.0, 0.0, 4.0), (0.0, 0.0, 0.0), 90.0)
    cfg2 = _wl_cfg(("ego",), ego_mount=over)
    assert np.allclose(camera_poses(cfg2, base, R, base)["ego"][0], base + R @ [0, 0, 4.0])
    assert camera_fov(cfg2, "ego") == 90.0


def test_wheel_loader_backend_rejects_ego_for_model_without_mount():
    pytest.importorskip("genesis")
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    with pytest.raises(ValueError, match="no 'ego' camera mount"):
        GenesisWheelLoaderBackend(GenesisWLConfig(model="local_test_a", cameras=("ego",)))
    be = GenesisWheelLoaderBackend(GenesisWLConfig(model="cad_wl", cameras=("ego",), grain_pool=0))
    assert "camera_ego" in be.capabilities.sensors  # SensorFrame name; frame camera_ego_optical


# ---------------------------------------------------------------- site machines
def _site(machine, **kw):
    pytest.importorskip("genesis")
    pytest.importorskip("trimesh")
    from coaria.backends.genesis_site import SiteConfig, SiteSimulator
    try:
        return SiteSimulator(SiteConfig(machine=machine, cameras=("ego", "cab"),
                                        **{"motion": "kinematic", **kw}))
    except (FileNotFoundError, KeyError, OSError) as e:  # assets missing (assets/models)
        pytest.skip(f"{machine} assets missing: {e}")


@pytest.mark.parametrize("machine", ["cad_backhoe", "cad_backhoe20"])
def test_excavator_ego_follows_swing_not_the_tool(machine):
    sim = _site(machine)
    spec = sim.spec
    swing = spec.joints["swing"]
    pos0, look0, up0 = sim._camera_pose("ego")
    cab0 = sim._camera_pose("cab")
    # moving boom / arm / bucket does not move the camera (cab looks at the tool and does)
    for role in ("boom", "arm", "bucket"):
        sim.q[spec.joints[role]] += 0.3
    sim._update_tool()
    pos1, look1, _ = sim._camera_pose("ego")
    assert np.allclose(pos0, pos1) and np.allclose(look0, look1)
    assert not np.allclose(cab0[1], sim._camera_pose("cab")[1])
    # swing by 90 deg rotates the camera about the swing axis (z): it rides on the upper body
    sim.q[swing] += np.pi / 2
    pos2, look2, up2 = sim._camera_pose("ego")
    Tb = sim.base_T()
    axis = sim.link_T(spec.extra["body_link"])[:3, 3]
    d0, d2 = (pos0 - axis)[:2], (pos2 - axis)[:2]
    assert np.linalg.norm(d0) == pytest.approx(np.linalg.norm(d2), abs=1e-9)
    assert d0[0] * d2[1] - d0[1] * d2[0] > 0  # turned left
    f0, f2 = (look0 - pos0)[:2], (look2 - pos2)[:2]
    assert np.dot(f0, f2) == pytest.approx(0.0, abs=1e-9)
    assert up2[2] == pytest.approx(up0[2]) and np.allclose(Tb[:3, 2], (0, 0, 1))


def test_site_ego_pitches_and_rolls_with_the_ground_fit():
    sim = _site("cad_dozer")
    _, _, up0 = sim._camera_pose("ego")
    sim.gt.pitch, sim.gt.roll = 0.1, -0.05  # body on a slope (from the ground fit)
    pos1, look1, up1 = sim._camera_pose("ego")
    R = sim.base_T()[:3, :3]
    m = EGO_MOUNTS["cad_dozer"]
    Rm = R @ rpy_matrix(*np.radians(m.rpy_deg))
    assert np.allclose(look1 - pos1, Rm[:, 0]) and np.allclose(up1, Rm[:, 2])
    assert not np.allclose(up0, up1)
    assert sim.camera_fov("ego") == m.vfov_deg and sim.camera_fov("cab") == 55.0


def test_site_rejects_ego_for_bad_parent():
    pytest.importorskip("genesis")
    from coaria.backends.genesis_site import SiteConfig, SiteSimulator
    bad = CameraMount("no_such_link", (0, 0, 2), (0, 0, 0), 60)
    try:
        with pytest.raises(ValueError, match="not a link"):
            SiteSimulator(SiteConfig(machine="cad_dozer", cameras=("ego",), ego_mount=bad,
                                     motion="kinematic"))
    except (FileNotFoundError, OSError) as e:
        pytest.skip(f"assets missing: {e}")


# ---------------------------------------------------------------- fleet
def test_fleet_ego_cameras_ride_on_their_machines():
    pytest.importorskip("genesis")
    from coaria.backends.genesis_fleet import EGO_CAMERAS, FleetConfig, FleetSimulator
    sim = object.__new__(FleetSimulator)  # no scene: only the camera bookkeeping
    sim.cfg = FleetConfig(cameras=("ego_loader", "ego_truck_b", "overview"), motion="kinematic")
    sim._ego = sim._ego_mounts()
    assert set(sim._ego) == {"ego_loader", "ego_truck_b"}
    assert set(EGO_CAMERAS) <= set(sim.camera_names())
    T_loader = _T(rpy_matrix(0, 0.05, 0.4), (1.0, -24.0, 0.65))
    T_truck = _T(rpy_matrix(0, 0, -1.2), (3.0, -34.0, 0.0))
    sim.loader = SimpleNamespace(base_T=lambda: T_loader)
    sim.trucks = [SimpleNamespace(T=np.eye(4)), SimpleNamespace(T=T_truck)]
    for name, T, model in (("ego_loader", T_loader, "cad_wl"), ("ego_truck_b", T_truck,
                                                               "cad_truck")):
        pos, look, up = sim.camera_pose(name)
        ref = ego_pose(T, EGO_MOUNTS[model])
        assert all(np.allclose(a, b) for a, b in zip((pos, look, up), ref, strict=True))
    assert len(sim.camera_pose("overview")) == 2


# ---------------------------------------------------------------- stamps / layering
def test_wheel_loader_frames_carry_acquisition_stamps():
    """Sync rendering stamps each frame with the tick it was rendered at (acquisition time),
    and observe() returns it unchanged as SensorFrame.stamp (never the observation time)."""
    pytest.importorskip("genesis")
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    from coaria.core.contracts import ClockDomain
    be = GenesisWheelLoaderBackend(GenesisWLConfig(model="cad_wl", cameras=("ego",), grain_pool=0))
    rgb = np.zeros((4, 4, 3), np.uint8)
    seen = []

    class _Vis:
        def __init__(self):
            self.cams = {"ego": None}

        def render(self, poses, sync_scene):
            seen.append(poses)
            return {"ego": rgb}
    be.vis = _Vis()
    be.grains = None
    be._frames = {}
    be._tick = 37
    be._pose_display = lambda: None
    be._camera_poses = lambda: {"ego": (np.zeros(3), np.ones(3), np.array([0, 0, 1.0]))}
    be._render_cameras()
    frame, st = be._frames["ego"]
    assert frame is rgb and st.ns == 37 * be.tick_ns and st.domain == ClockDomain.SIM
    assert len(seen) == 1


def test_ego_camera_math_imports_no_simulator():
    code = ("import sys, coaria.rendering.ego_camera, coaria.robots.camera_mounts; "
            "bad = [m for m in ('genesis', 'torch', 'rclpy') if m in sys.modules]; "
            "assert not bad, bad")
    subprocess.run([sys.executable, "-c", code], check=True)
