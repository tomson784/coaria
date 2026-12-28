"""The scenes behind `GenesisWheelLoaderBackend`: which class a configuration takes, what the host
hands over, and the same results as the class with one scene of its own."""
from __future__ import annotations

import dataclasses
import subprocess
import sys

import pytest

pytest.importorskip("numpy")
pytest.importorskip("trimesh")

import numpy as np

from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
from coaria.backends.wl_own_scene import OwnSceneLoader
from coaria.core.contracts import Action
from coaria.robots.wheel_loader import MODELS

PERIOD = 100_000_000


def _cfg(tmp_path, **kw):
    return GenesisWLConfig(**{"model": "cad_wl", "scenery": False, "out_dir": str(tmp_path), **kw})


def _drive(be, k, v=2.0, boom=0.0):
    st = be._stamp()
    be.send_action(Action(st, st.ns + PERIOD, k, v, 0.0, boom, 0.0))
    return be.step(5)


@pytest.mark.parametrize("kw, own", [
    ({}, False), ({"grain_pool": 0}, False), ({"motion": "kinematic"}, False),
    ({"cameras": ("side",)}, False), ({"cameras": ("side",), "render_mode": "async"}, False),
    ({"cameras": ("side",), "render_mode": "deferred"}, False), ({"show_viewer": True}, False),
    ({"control_mode": "joint"}, False), ({"lidars": ("roof",)}, False),
    ({"device": "gpu"}, False), ({"renderer": "raytracer"}, False), ({"renderer": "nyx"}, True),
    ({"granular": "mpm", "granular_scheme": "cut", "device": "gpu"}, False)])
def test_the_class_of_a_configuration(tmp_path, kw, own):
    be = GenesisWheelLoaderBackend(_cfg(tmp_path, **kw))
    assert type(be) is (OwnSceneLoader if own else GenesisWheelLoaderBackend)


def test_a_device_is_the_cpu_or_the_gpu(tmp_path):
    with pytest.raises(ValueError, match="'cpu' or 'gpu'"):
        GenesisWheelLoaderBackend(_cfg(tmp_path, device="cuda"))


def test_without_a_configuration_and_the_own_scene_made_directly(tmp_path):
    assert type(GenesisWheelLoaderBackend()) is GenesisWheelLoaderBackend
    assert type(OwnSceneLoader(_cfg(tmp_path))) is OwnSceneLoader


def test_a_kinematic_loader_without_pictures_needs_no_genesis(tmp_path):
    code = f"""
import sys
from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
be = GenesisWheelLoaderBackend(GenesisWLConfig(motion="kinematic", grain_pool=0,
                                               log_contacts=True, out_dir={str(tmp_path)!r}))
be.connect()
be.step(20)
assert be.scene is None and be.robot is None and be.grains is None
assert be.ground_truth().contacts == 0
be.reset()
assert be.observe().stamp.epoch == 2
assert "genesis" not in sys.modules
"""
    r = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=False)
    assert r.returncode == 0, r.stderr


def test_a_model_that_is_not_in_the_registry(monkeypatch, tmp_path):
    """`MODELS` can hold descriptions that `robots.registry` does not list."""
    monkeypatch.setitem(MODELS, "other_wl", dataclasses.replace(MODELS["cad_wl"], name="other_wl"))
    be = GenesisWheelLoaderBackend(_cfg(tmp_path, model="other_wl", motion="kinematic",
                                        grain_pool=0))
    be.connect()
    assert _drive(be, 0).state.vehicle_velocity > 0.0


def test_a_reset_takes_the_configuration_of_now(tmp_path):
    be = GenesisWheelLoaderBackend(_cfg(tmp_path, motion="kinematic", grain_pool=0))
    be.connect()
    t = be.terrain
    be.cfg = dataclasses.replace(be.cfg, pile_center=(15.0, 1.0), relaxation="axis")
    be.reset()
    assert be.terrain is not t and be.terrain.relaxation == "axis"
    assert be.terrain.height_at(15.0, 1.0) > 1.5


# ---------------------------------------------------------------- with Genesis
def test_grain_options_follow_the_configuration(tmp_path):
    pytest.importorskip("genesis")
    be = GenesisWheelLoaderBackend(_cfg(tmp_path, motion="kinematic", grain_pool=4))
    be.connect()
    assert be.grains.be.cfg is be.cfg
    be.cfg = dataclasses.replace(be.cfg, grain_spawn_rate=7.0, terrain_hz=50)
    be.reset()
    assert be.grains.be.cfg.grain_spawn_rate == 7.0
    seen, update = [], be.grains.update
    be.grains.update = lambda bucket, pose, dt: (seen.append(dt), update(bucket, pose, dt))
    _drive(be, 0)
    assert np.allclose(seen, 0.02) and len(seen) == 3  # ticks 0, 2 and 4 of 5
    be.disconnect()


@pytest.mark.parametrize("kw", [
    {"motion": "dynamic", "resistance": "simple"}, {"motion": "dynamic"}, {"motion": "kinematic"}],
    ids=["dynamic-simple", "dynamic", "kinematic"])
def test_the_same_run_as_with_a_scene_of_its_own(tmp_path, kw):
    """From close to the pile, so that the bucket digs and grains spawn; two episodes."""
    pytest.importorskip("genesis")
    runs = []
    for cls in (OwnSceneLoader, GenesisWheelLoaderBackend):
        be = cls(_cfg(tmp_path, grain_pool=8, material="crushed_stone", pile_center=(10.0, 0.0),
                      **kw))
        be.connect()
        rec = []
        for episode in range(2):
            obs = be.reset()
            for k in range(60):
                obs = _drive(be, k, boom=0.0 if k < 40 else 0.3)
            rec.append((dataclasses.astuple(obs.state), be.terrain.height.copy(),
                        be.gt.payload_volume, be.gt.total_volume, dict(be.grains.stats)))
        be.disconnect()
        runs.append(rec)
    assert runs[0][0][2] > 0.0 and runs[0][0][4]["spawned"] > 0
    for a, b in zip(*runs, strict=True):
        assert a[0] == b[0] and np.array_equal(a[1], b[1]) and a[2:] == b[2:]


@pytest.mark.parametrize("cls", [GenesisWheelLoaderBackend, OwnSceneLoader])
def test_the_pictures_show_a_kinematic_machine_without_grains_moving(tmp_path, cls):
    pytest.importorskip("genesis")
    be = cls(_cfg(tmp_path, motion="kinematic", grain_pool=0, cameras=("side",),
                  camera_res=(160, 96)))
    be.connect()
    first = be._frames["side"][0].copy()
    for k in range(20):
        _drive(be, k)
    assert be.gt.payload_volume == 0.0  # the terrain looks the same
    assert (np.abs(be._frames["side"][0].astype(int) - first) > 20).any(axis=-1).sum() > 50
    be.disconnect()
