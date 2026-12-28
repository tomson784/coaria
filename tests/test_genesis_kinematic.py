"""Kinematic variant of the Genesis wheel loader: the cad_wl pose comes from the
fleet's KinematicLoader, terrain cutting, the ledger and the grain pool keep working, the terrain
reaction is not fed back. Skipped when Genesis is not installed."""
import subprocess
import sys
from dataclasses import replace
from pathlib import Path

import pytest

np = pytest.importorskip("numpy")

pytest.importorskip("genesis")
pytest.importorskip("torch")

from coaria.backends.genesis_fleet import KinematicLoader, KinematicLoaderConfig
from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig, _np, _quat_to_R
from coaria.policies.wheel_loader_dig import DigParams, WheelLoaderDigPolicy
from coaria.robots.wheel_loader import MODELS
from coaria.terrain.protocol import ledger_errors

REPO = Path(__file__).resolve().parents[1]


def test_kinematic_dig_cuts_keeps_the_ledger_and_feeds_no_reaction_back(tmp_path):
    cfg = GenesisWLConfig(model="cad_wl", material="soil", motion="kinematic",
                          scenery=False, out_dir=str(tmp_path), cameras=("side",),
                          camera_res=(64, 36), camera_hz=1)
    be = GenesisWheelLoaderBackend(cfg)
    assert be.cfg.wheel_support is False and be.cfg.grain_pool == 60
    spec = MODELS["cad_wl"]
    ticks = be.cfg.physics_hz // 20
    pol = WheelLoaderDigPolicy(ticks * be.tick_ns, DigParams(
        dig_boom=spec.dig_boom,
        approach_distance=cfg.pile_center[0] - cfg.pile_radius + 3.0 - spec.edge_x0))
    # a stand-alone KinematicLoader fed the same actions and the same terrain gives the same pose
    ref = KinematicLoader(KinematicLoaderConfig(model="cad_wl"), be.material, tmp_path)
    be.connect()
    try:
        obs = be.reset()
        ref._place(be.terrain)
        v0 = be.terrain.total_volume()
        peak, force = 0.0, 0.0
        for _ in range(20 * 20):
            a = pol.act(obs)
            be.send_action(a)
            for _ in range(ticks):
                ref.action = a
                ref.advance(1.0 / be.cfg.physics_hz, be._stamp().ns, be.terrain)
                obs = be.step(1)
            gt = be.ground_truth()
            peak = max(peak, gt.payload_mass)
            force = max(force, float(np.linalg.norm(gt.last.force)))
            if pol.phase == "done":
                break
        assert pol.phase == "done" and pol.timeouts == [], pol.log
        np.testing.assert_allclose(be.base_pose()[0], ref.base_T()[:3, 3], atol=1e-9)
        assert obs.state.boom_angle == ref.q[spec.boom_joint]
        assert peak > 2000.0  # kg: the bucket filled
        assert force > 0.0  # the terrain reaction is computed (not applied)
        assert be.grains.stats["spawned"] > 0 and be.grains.stats["lost_fell"] == 0
        assert be.terrain.total_volume() == pytest.approx(v0, rel=1e-9)
        assert ledger_errors(be.terrain, v0) == []
        d = be.motion_summary()
        assert d["motion"] == "kinematic" and d["terrain_reaction_fed_back"] is False
        assert d["proxy"]["drives"] > 0
        # the drawn URDF follows the machine pose when it is posed for a frame
        be._pose_display()
        T = ref.base_T()
        np.testing.assert_allclose(_np(be.robot.get_pos()), T[:3, 3], atol=1e-5)
        np.testing.assert_allclose(_quat_to_R(_np(be.robot.get_quat())), T[:3, :3], atol=1e-5)
        lk = be.robot.get_link(spec.bucket_link)
        np.testing.assert_allclose(_np(lk.get_pos()), be._bucket_pose().origin, atol=1e-4)
    finally:
        be.disconnect()


def test_kinematic_rejects_what_it_does_not_have():
    with pytest.raises(ValueError, match="takes the 4-value Action only"):
        GenesisWheelLoaderBackend(GenesisWLConfig(model="cad_wl", motion="kinematic",
                                                  control_mode="machine"))
    with pytest.raises(ValueError, match="takes the MPM particle patch only"):
        GenesisWheelLoaderBackend(GenesisWLConfig(model="cad_wl", motion="kinematic",
                                                  granular="pbd", device="gpu"))
    with pytest.raises(ValueError, match="motion"):
        GenesisWheelLoaderBackend(GenesisWLConfig(model="cad_wl", motion="rigid"))
    be = GenesisWheelLoaderBackend(GenesisWLConfig(model="cad_wl", motion="kinematic"))
    with pytest.raises(ValueError, match="takes the 4-value Action only"):
        be.set_control_mode("machine")


def test_kinematic_dig_accepts_the_mpm_patch():
    """The kinematic wheel loader takes the MPM patch (region, cut, coarse 0.1 m)
    behind a MeshSet bucket proxy (constructed only: no Genesis build, no GPU)."""
    from coaria.backends.genesis_wl import apply_granular_profile
    from coaria.terrain.granular_profile import load_profile
    base = GenesisWLConfig(model="cad_wl", motion="kinematic", granular_scene="small_pile",
                           device="gpu")
    cfgs = [replace(base, granular="mpm")]
    for name in ("hybrid_dig", "coarse_0.1"):
        cfgs.append(apply_granular_profile(base, load_profile(
            str(REPO / "configs" / "granular" / f"{name}.yaml"))))
    for cfg in cfgs:
        be = GenesisWheelLoaderBackend(cfg)
        assert be.kinematic and be.particles and not be._built
        assert not be.cfg.wheel_support  # no wheel contact in the kinematic variant
    assert cfgs[1].granular_scheme == "cut" and cfgs[2].granular_psize == 0.1


@pytest.mark.parametrize("args, msg", [
    (("--motion", "kinematic", "--granular", "pbd", "--device", "gpu"),
     "takes the MPM particle patch only"),
    (("--motion", "dynamic", "--granular", "mpm"), "device"),
])
def test_dig_with_invalid_particles_exits_2(args, msg, tmp_path):
    p = subprocess.run([sys.executable, str(REPO / "scripts" / "run_dig.py"), *args, "--no-plots",
                        "--out", str(tmp_path)],
                       capture_output=True, text=True, timeout=300, cwd=REPO, check=False)
    assert p.returncode == 2 and msg in p.stderr.splitlines()[-1], p.stderr[-500:]
