"""Firm soil in the digging resistance "wedge" and as a setting of the scenes (`pile_soil`,
`firm_soil`, `soil` of a pile; `coaria.terrain.firm`): configurations, run scripts, configuration
files, ROS bridge. No Genesis scene, no ROS."""
import dataclasses
from types import SimpleNamespace

import pytest

np = pytest.importorskip("numpy")

from test_resistance_option import ROOT, _needs, _refused, _script

from coaria import sim_config as S
from coaria.terrain.firm import firm_soil_report, scene_firm_soil
from coaria.terrain.heightfield import (
    MATERIALS,
    BucketGeometry,
    BucketPose,
    FirmSoil,
    HeightfieldTerrain,
)
from coaria.terrain.resistance import WedgeResistance

SOIL = MATERIALS["soil"]
OUTLINE = ((0.0, 0.0), (1.2, 0.0), (1.2, 0.9), (0.1, 0.9), (-0.1, 0.4))  # open towards +x
BUCKET = BucketGeometry(OUTLINE, (1.2, 0.0), (1.2, 0.9), 2.0)
BLADE = BucketGeometry(((0.0, 0.0), (0.2, 0.0), (0.2, 1.0), (0.0, 1.0)), (0.2, 0.0), (0.2, 1.0),
                       2.0, mode="push")
FIRM_FILE = "configs/sim/firm_soil.toml"


# ------------------------------------------------------------------------------- resistance
def sizes(geom, loose, firm=None, values=SOIL.firm, height=1.0, edge=0.4):
    """The wedge on level soil of `height`, `firm` of it firm, for an edge at `edge` above the base."""
    t = HeightfieldTerrain(8.0, 8.0, 0.1, (-4.0, -4.0), SOIL, resistance="wedge", firm_soil=values)
    t.height = t.base + height
    if firm is not None:
        t.firm = t.base + firm
    pose = BucketPose(np.array([0.0, 0.0, edge]), np.eye(3), np.array([0.5, 0.0, 0.0]))
    model = WedgeResistance()
    ahead = model.observe(t, geom, pose)
    return model.sizes(geom, pose.rotation, SOIL, ahead, loose, 0.5, values)


PARTS = [f.name for f in dataclasses.fields(sizes(BUCKET, 0.0)) if f.type == "float"]


def values(p):
    return [getattr(p, n) for n in PARTS]


@pytest.mark.parametrize("geom", [BUCKET, BLADE], ids=["bucket", "blade"])
def test_firm_soil_that_is_like_loose_soil_gives_the_same_force(geom):
    like = FirmSoil(1.0, 60.0, SOIL.strength.cohesion)
    want = values(sizes(geom, 0.2))
    assert values(sizes(geom, 0.2, 1.0, like)) == want
    assert values(sizes(geom, 0.2, 0.4)) == want  # firm soil only below the edge


@pytest.mark.parametrize("geom", [BUCKET, BLADE], ids=["bucket", "blade"])
def test_the_force_grows_with_the_share_and_the_cohesion_of_the_firm_soil(geom):
    # the edge is in firm soil from 0.1 m on, so its own part does not grow from 0.7 to 1.0 m
    got = [sizes(geom, 0.0, f) for f in (0.4, 0.45, 0.7, 1.0)]
    for name in ("wedge", "breakout", "speed"):
        v = [getattr(p, name) for p in got]
        assert v == sorted(v) and v[0] < v[1] < v[2] < v[3]
    edge = [p.edge for p in got]
    assert edge[0] < edge[1] < edge[2] == pytest.approx(edge[3], rel=1e-12)
    hard = sizes(geom, 0.0, 1.0, dataclasses.replace(SOIL.firm, cohesion=12e3))
    assert hard.wedge > 1.1 * got[3].wedge and got[3].wedge > 1.2 * got[0].wedge


def test_all_firm_soil_is_the_wedge_with_its_cohesion_and_density():
    s = SOIL.firm
    solid = dataclasses.replace(SOIL, density=SOIL.density * s.swell, strength=dataclasses.replace(
        SOIL.strength, cohesion=s.cohesion))
    t = HeightfieldTerrain(8.0, 8.0, 0.1, (-4.0, -4.0), solid, resistance="wedge")
    t.height = t.base + 1.0
    pose = BucketPose(np.array([0.0, 0.0, 0.4]), np.eye(3), np.array([0.5, 0.0, 0.0]))
    model = WedgeResistance()
    want = model.sizes(BUCKET, pose.rotation, solid, model.observe(t, BUCKET, pose), 0.0, 0.5)
    assert values(sizes(BUCKET, 0.0, 1.0)) == pytest.approx(values(want), rel=1e-12)


def test_loose_soil_above_the_lip_of_a_bucket_is_not_in_its_wedge():
    a, b = sizes(BUCKET, 0.0, 1.4, height=1.4), sizes(BUCKET, 0.0, 1.4, height=2.4)
    assert (a.wedge, a.breakout) == (b.wedge, b.breakout)
    a, b = sizes(BLADE, 0.0, 1.4, height=1.4), sizes(BLADE, 0.0, 1.4, height=2.4)
    assert b.wedge > a.wedge  # a blade pushes all of it


def test_the_soil_in_the_bucket_is_loose():
    load = 0.7
    a, b = sizes(BUCKET, load), sizes(BUCKET, load, 1.0, FirmSoil(1.5, 60.0, 20e3))
    assert a.fill > 0 and a.fill == b.fill and b.wedge > a.wedge


@pytest.mark.parametrize("cell", [0.1, 0.2])
def test_the_profile_of_the_firm_soil_is_the_same_with_numba_and_numpy(monkeypatch, cell):
    pytest.importorskip("numba")
    rng = np.random.default_rng(3)
    t = HeightfieldTerrain(8.0, 8.0, cell, (-4.0, -4.0), SOIL, resistance="wedge")
    t.height = t.base + 0.6 + 0.5 * rng.random(t.base.shape)
    t.firm = t.base + (t.height - t.base) * rng.random(t.base.shape)
    pose = BucketPose(np.array([0.3, 0.2, 0.3]), np.eye(3), np.zeros(3))
    monkeypatch.delenv("COARIA_TERRAIN_KERNEL", raising=False)
    a = WedgeResistance().observe(t, BUCKET, pose)
    monkeypatch.setenv("COARIA_TERRAIN_KERNEL", "numpy")
    b = WedgeResistance().observe(t, BUCKET, pose)
    assert np.array_equal(a.h, b.h) and np.array_equal(a.firm, b.firm)
    assert a.firm.any() and a.firm.shape == (len(a.h), 9)


@pytest.mark.parametrize("cohesion", [-1.0, float("nan"), float("inf")])
def test_cohesion_must_be_a_pressure(cohesion):
    with pytest.raises(ValueError, match="cohesion must be >= 0 Pa"):
        FirmSoil(cohesion=cohesion)


# ------------------------------------------------------------------------------- the setting
def test_which_piles_are_firm():
    f = scene_firm_soil
    assert f(SOIL, "loose", ()) is None and f(SOIL, "loose", (None, "loose")) is None
    assert f(SOIL, "firm", ("loose", None)) is f(SOIL, "loose", ("firm", None)) is SOIL.firm
    assert f(SOIL, "firm", (None,), {"swell": 1.3}) == dataclasses.replace(SOIL.firm, swell=1.3)
    own = FirmSoil(1.1, 50.0, 1e3)
    assert f(SOIL, "firm", (None,), own) is own


@pytest.mark.parametrize("args, reason", [
    ((SOIL, "hard", (None,)), "unknown soil 'hard' .one of loose, firm"),
    ((SOIL, "loose", ("hard",)), "soil of a pile: unknown soil 'hard'"),
    ((SOIL, "firm", ()), "the scene has no pile of it"),
    ((SOIL, "firm", ("loose",)), "the scene has no pile of it"),
    ((SOIL, "loose", (None,), {"swell": 1.3}), "no pile is firm"),
    ((MATERIALS["crushed_stone"], "firm", (None,)),
     "'crushed_stone' has no firm soil: its piles are always loose .firm soil: soil"),
    ((SOIL, "firm", (None,), None, True), "cannot be combined with particles"),
    ((SOIL, "firm", (None,), {"swel": 1.3}), "unknown values .'swel'"),
    ((SOIL, "firm", (None,), {"swell": 0.9}), "swell must be >= 1"),
])
def test_settings_that_do_not_fit(args, reason):
    with pytest.raises(ValueError, match=reason):
        scene_firm_soil(*args)


def test_simulators_make_the_piles_of_it(tmp_path, monkeypatch):
    _needs("cad_wl", "cad_backhoe", "cad_truck")
    from coaria.backends.genesis_fleet import FleetConfig, FleetSimulator
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.machine_scene import MachineEntry, MachineScene, MachineSceneConfig
    from coaria.backends.site_config import Pile
    from coaria.backends.site_scenarios import build_scenario
    monkeypatch.setattr(FleetSimulator, "_build", lambda self: None)
    kw = {"out_dir": str(tmp_path), "grain_pool": 0, "material": "soil"}
    firm = {"pile_soil": "firm", "firm_soil": {"swell": 1.4}}
    for make in (lambda **k: SiteSimulator(build_scenario("cad_backhoe", motion="kinematic",
                                                          **k)[0]),
                 lambda **k: FleetSimulator(FleetConfig(motion="kinematic", **k))):
        a, b = make(**kw), make(**kw, **firm)
        assert a.terrain.firm is None and a.firm_soil_report() is None
        assert np.array_equal(a.terrain.height, b.terrain.height)
        assert np.array_equal(b.terrain.firm, b.terrain.height)
        assert b.terrain.ground_volume() == pytest.approx(1.4 * a.terrain.ground_volume())
        got = b.firm_soil_report()
        assert got == {"swell": 1.4, "cohesion_kPa": 6.0, "angle_deg": 60.0, "loosened_m3": 0.0,
                       "start_m3": pytest.approx(a.terrain.ground_volume())}
    # one firm pile among loose ones, and a reset makes it whole again
    piles = (Pile((5.0, 0.0), 2.0, 1.0, 0.5), Pile((12.0, 0.0), 2.0, 1.0, 0.5, soil="firm"))
    scene = MachineScene(MachineSceneConfig(
        machines=(MachineEntry("a", "cad_backhoe", motion="kinematic"),), piles=piles, **kw))
    t, start = scene.terrain, scene.firm_start
    assert t.firm_volume() == start == pytest.approx(0.5 * float((t.height - t.base).sum())
                                                     * t.cell_area, rel=0.02)
    t.firm = np.minimum(t.firm, 0.5)
    assert firm_soil_report(t, start)["loosened_m3"] == scene.firm_soil_report()["loosened_m3"] > 0
    scene.connect()
    scene.reset()
    assert scene.firm_soil_report()["loosened_m3"] == 0.0


def test_firm_soil_and_particles_are_refused(tmp_path):
    _needs("cad_backhoe", "cad_dozer")
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_scenarios import build_scenario
    for machine in ("cad_backhoe", "cad_dozer"):
        for scheme in ("region", "cut"):
            cfg, _ = build_scenario(machine, material="soil", pile_soil="firm", granular="mpm",
                                    granular_scheme=scheme, device="gpu", out_dir=str(tmp_path))
            with pytest.raises(ValueError, match="firm soil cannot be combined with particles"):
                SiteSimulator(cfg)


# ------------------------------------------------------------------- run scripts and files
MACHINES = {S.DIG: ("cad_wl",), S.SITE: ("cad_backhoe",), S.TRUCK: ("cad_wl", "cad_truck"),
            S.FLEET: ("cad_wl", "cad_backhoe", "cad_truck")}


@pytest.mark.parametrize("script", MACHINES)
def test_options_of_the_run_scripts(monkeypatch, tmp_path, capsys, script):
    _needs(*MACHINES[script])
    cfg, settings = _script(monkeypatch, tmp_path, script)
    assert (cfg.pile_soil, cfg.firm_soil) == ("loose", None)
    assert not {"pile_soil", "swell"} & set(settings["method"])
    firm = ("--material", "soil", "--pile-soil", "firm")
    cfg, settings = _script(monkeypatch, tmp_path, script, *firm, "--swell", "1.3",
                            "--firm-cohesion", "9", "--firm-angle", "70")
    assert cfg.pile_soil == "firm"
    assert cfg.firm_soil == {"swell": 1.3, "cohesion": 9e3, "angle_deg": 70.0}
    m = settings["method"]
    assert (m["pile_soil"], m["swell"], m["firm_cohesion"], m["firm_angle"]) == ("firm", 1.3, 9.0,
                                                                                 70.0)
    # no cohesion is a value too, and it is written
    settings = _script(monkeypatch, tmp_path, script, *firm, "--firm-cohesion", "0")[1]
    assert settings["method"]["firm_cohesion"] == 0.0
    # abbreviations of the other options stay
    assert _script(monkeypatch, tmp_path, script, "--fi", "river")[0].scenery_field == "river"
    for argv, reason in ((("--material", "crushed_stone", "--pile-soil", "firm"),
                          "material 'crushed_stone' has no firm soil"),
                         (("--material", "soil", "--swell", "1.3"), "no pile is firm"),
                         ((*firm, "--swell", "0.5"), "swell must be >= 1"),
                         ((*firm, "--firm-angle", "90"), "must be between 0 and 90")):
        err = _refused(monkeypatch, tmp_path, capsys, script, *argv).splitlines()[-1]
        assert err.startswith(f"{script}: error: ") and reason in err


def test_the_shipped_file_and_typed_options(monkeypatch, tmp_path, capsys):
    _needs("cad_backhoe")
    script, args = S.script_for(str(ROOT / FIRM_FILE), [])
    cfg, _ = _script(monkeypatch, tmp_path, script, *args)
    assert (script, cfg.material, cfg.pile_soil, cfg.firm_soil) == (S.SITE, "soil", "firm", None)
    path = tmp_path / "a.toml"
    path.write_text((ROOT / FIRM_FILE).read_text().replace("# swell ", "swell "))
    cfg, _ = _script(monkeypatch, tmp_path, script, "--config", str(path))
    assert cfg.firm_soil == {"swell": 1.25}
    capsys.readouterr()
    cfg, settings = _script(monkeypatch, tmp_path, script, "--config", str(path), "--pile-soil",
                            "loose")
    assert (cfg.pile_soil, cfg.firm_soil) == ("loose", None)
    assert settings["method"]["pile_soil"] == "loose" and "swell" not in settings["method"]
    assert capsys.readouterr().err.count("method.swell = 1.25 is not used with --pile-soil "
                                         "loose") == 1
    path.write_text((ROOT / FIRM_FILE).read_text().replace('"soil" ', '"crushed_stone"'))
    err = _refused(monkeypatch, tmp_path, capsys, script, "--config", str(path))
    assert err.startswith(f"{path} (with the typed arguments): material 'crushed_stone' has no")
    assert err.count("\n") == 1


def free_file(path, soil='soil = "firm"', method=""):
    path.write_text(f'format = "{S.FORMAT}"\n[world]\nlayout = "free"\nmaterial = "soil"\n'
                    f'[method]\n{method}\n[[machines]]\nname = "a"\nmodel = "cad_wl"\n'
                    'pose = { x = 0, y = 0 }\n[[piles]]\nname = "p"\nx = 10\ny = 0\nradius = 2.0\n'
                    f'height = 1.0\n{soil}\n[[piles]]\nname = "q"\nx = 20\ny = 0\nradius = 2.0\n'
                    'height = 1.0\n')
    return str(path)


def test_one_pile_of_a_scene_of_named_machines(monkeypatch, tmp_path):
    _needs("cad_wl")
    path = free_file(tmp_path / "a.toml", method="swell = 1.3")
    script, args = S.script_for(path, [])
    cfg, settings = _script(monkeypatch, tmp_path, script, *args)
    assert [p.soil for p in cfg.piles] == ["firm", None] and cfg.pile_soil == "loose"
    assert cfg.firm_soil == {"swell": 1.3}
    assert [p.get("soil") for p in settings["piles"]] == ["firm", None]
    # the written settings give the same scene; --pile-soil is for the piles that set none
    again = tmp_path / "again.toml"
    again.write_text(S._toml(settings))
    assert _script(monkeypatch, tmp_path, script, "--config", str(again))[0].piles == cfg.piles
    cfg, _ = _script(monkeypatch, tmp_path, script, *args, "--pile-soil", "loose")
    assert cfg.firm_soil == {"swell": 1.3} and cfg.piles[0].soil == "firm"
    from coaria.adapters.ros2.scene_config import describe, parse_args, scene_from_args
    a = parse_args(["--config", path])
    scene = scene_from_args(a)
    assert scene.terrain.firm_soil.swell == 1.3 and scene.terrain.firm_volume() > 0
    assert "pile_soil=loose" in describe(a, scene)[0]
    with pytest.raises(S.ConfigError, match=r'piles\[0\].soil = "hard": choose from loose, firm'):
        S.read(free_file(tmp_path / "b.toml", 'soil = "hard"'))


@pytest.mark.parametrize("line, reason", [
    ("swell = 0.9", "method.swell must be at least 1"),
    ("firm_cohesion = -1", "method.firm_cohesion must be at least 0"),
    ('firm_angle = "steep"', "method.firm_angle must be a number")])
def test_values_of_a_file(tmp_path, line, reason):
    with pytest.raises(S.ConfigError, match=reason):
        S.read(free_file(tmp_path / "a.toml", method=line))


# ------------------------------------------------------------------------------- ROS bridge
def test_the_ros_bridge_passes_it(monkeypatch):
    _needs("cad_backhoe")
    from coaria.adapters.ros2 import backend as B
    from coaria.adapters.ros2.config import BridgeConfig, config_from_mapping
    c = config_from_mapping({"pile_soil": "firm", "firm_soil": {"swell": 1.3}})
    assert (c.pile_soil, c.firm_soil) == ("firm", {"swell": 1.3})
    with pytest.raises(ValueError, match="unknown soil 'hard'"):
        BridgeConfig(pile_soil="hard")
    with pytest.raises(ValueError, match="make_backend: pile_soil: unknown"):
        B.make_backend("mock", B.GENESIS_TICK_NS, pile_soil="hard")
    monkeypatch.setattr(B, "importlib", SimpleNamespace(
        util=SimpleNamespace(find_spec=lambda name: object())))
    kw = {"model": "cad_backhoe", "control_mode": "joint", "pile_soil": "firm"}
    be = B.make_backend("genesis", B.GENESIS_TICK_NS, material="soil", firm_soil={"swell": 1.3}, **kw)
    assert be.sim.terrain.firm_soil.swell == 1.3 and be.sim.terrain.firm_volume() > 0
    with pytest.raises(ValueError, match="crushed_stone"):
        B.make_backend("genesis", B.GENESIS_TICK_NS, material="crushed_stone", **kw)


def test_abbreviations_that_were_unique(monkeypatch):
    from coaria.adapters.ros2 import shm_host
    seen = []
    monkeypatch.setattr(shm_host, "run", lambda cfg, spin: seen.append(cfg) or 0)
    assert shm_host.main(["--f", "cpp", "--backend", "mock"]) == 0  # as the bridge hands it over
    assert shm_host.main(["--backend", "genesis", "--model", "cad_backhoe", "--joint-converter",
                          "sample_skid_drive", "--pile-soil", "firm", "--swell", "1.3"]) == 0
    assert (seen[1].pile_soil, seen[1].firm_soil) == ("firm", {"swell": 1.3})
