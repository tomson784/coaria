"""configs/actuators: one file per shipped machine, with channels that the machine has."""
from pathlib import Path

import pytest

from coaria.core.actuator_table import actuators_from_argument

DIR = Path(__file__).resolve().parents[1] / "configs" / "actuators"
ROLES = {
    "cad_backhoe": {"boom", "arm", "bucket", "swing", "travel"},
    "cad_backhoe20": {"boom", "arm", "bucket", "swing", "travel"},
    "cad_dozer": {"lift", "tilt", "travel"},
    "cad_truck": {"vessel", "travel"},
    "cad_wl": {"boom", "bucket", "steer", "travel"},
}


def test_every_machine_has_a_file():
    assert {p.stem for p in DIR.glob("*.toml")} == set(ROLES)


@pytest.mark.parametrize("machine", ROLES)
def test_values(machine):
    path = DIR / f"{machine}.toml"
    config = actuators_from_argument(str(path))
    assert config.model == "per_joint"
    assert set(config.channels) == ROLES[machine]
    assert all(0 < c.deadtime_s <= 0.35 and c.tau_s <= 0.3 for c in config.channels.values())
    # every value says where it comes from
    lines = path.read_text(encoding="utf-8").split("[channels]\n")[1].splitlines()
    assert all("# " in line and ("assumed" in line or "[" in line.split("#")[1])
               for line in lines)


@pytest.mark.parametrize("machine", ROLES)
def test_the_machine_takes_the_file(machine, tmp_path):
    pytest.importorskip("numpy")
    pytest.importorskip("trimesh")
    config = actuators_from_argument(str(DIR / f"{machine}.toml"))
    from coaria.terrain.heightfield import MATERIALS
    if machine == "cad_wl":
        from coaria.backends.parts.loader_kinematics import KinematicLoader, KinematicLoaderConfig
        unit = KinematicLoader(KinematicLoaderConfig(actuators=config),
                               MATERIALS["crushed_stone"], tmp_path)
    else:
        from coaria.backends.site_config import SiteConfig
        from coaria.backends.site_unit import make_site_unit
        from coaria.robots.site_machines import site_machine
        spec = site_machine(machine)
        unit = make_site_unit(SiteConfig(machine=machine, motion="kinematic", actuators=config),
                              spec, spec.kinematics(), MATERIALS["crushed_stone"],
                              {"machine": 0.0, "terrain": 0.0})
    assert unit.response is not None
