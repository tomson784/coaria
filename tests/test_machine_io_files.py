"""Profile / suite files: shipped configs, sha256, strictness, identified."""
import copy

import pytest

yaml = pytest.importorskip("yaml")

from coaria.machine_io.files import (
    CONFIG_DIR,
    _read_yaml,
    bind,
    canonical_sha256,
    find_profile,
    find_suite,
    load_bound,
    load_profile,
    load_suite,
    profile_from_mapping,
    suite_from_mapping,
)

PROFILES = sorted(p.stem for p in (CONFIG_DIR / "profiles").glob("*.yaml"))
SUITES = sorted(p.stem for p in (CONFIG_DIR / "suites").glob("*.yaml"))


def test_shipped_files_present():
    assert PROFILES == ["cad_wl_canonical", "wl_cab_lever_example", "wl_ecu_example",
                        "wl_joint_rate_example"]
    assert SUITES == ["cad_backhoe20_basic", "cad_backhoe_basic", "cad_dozer_basic", "cad_truck_basic",
                      "cad_wl_basic", "cad_wl_gnss_heading", "cad_wl_multi_sensor",
                      "wl_full_example", "wl_retrofit_example"]


# sha256 of the wheel-loader suites before suite.machine and track_speed added): the
# new optional key and type must not change them. wl_full_example / wl_retrofit_example: new
# values after the 2026-12-14 rename (suite id and doc text only);
# cad_wl_basic / wl_retrofit_example / cad_wl_gnss_heading: doc text changes only
WL_SUITE_SHA = {"cad_wl_basic": "c633c3d7815e",
                "cad_wl_gnss_heading": "88899e3e9799", "wl_full_example": "87c80c652acd",
                "wl_retrofit_example": "4b9b16a2ccfe"}


@pytest.mark.parametrize("name", sorted(WL_SUITE_SHA))
def test_wheel_loader_suites_unchanged(name):
    s = load_suite(find_suite(name))
    assert s.machine == "wheel_loader" and s.sha256.startswith(WL_SUITE_SHA[name])


SITE_SUITES = {"cad_backhoe_basic": "cad_backhoe", "cad_backhoe20_basic": "cad_backhoe20",
               "cad_dozer_basic": "cad_dozer", "cad_truck_basic": "cad_truck"}


@pytest.mark.parametrize("name", sorted(SITE_SUITES))
def test_site_suites_name_their_machine(name):
    from coaria.machines.site_machine_io import logical_names
    s = load_suite(find_suite(f"{name}/0.1"))
    assert s.machine == SITE_SUITES[name] and s.provisional
    links, joints, sides = logical_names(s.machine)
    assert {sp.mount.link for sp in s.sensors} <= set(links)
    enc = {sp.param("joint") for sp in s.sensors if sp.type == "joint_encoder"}
    assert enc == set(joints)  # every work joint has an encoder
    assert {sp.param("side") for sp in s.sensors if sp.type == "track_speed"} == set(sides)
    assert all(sp.supported for sp in s.sensors)
    with pytest.raises(ValueError, match="wheel-loader profiles"):
        bind(load_profile(find_profile("cad_wl_canonical")), s, allow_other_suite=True)


def test_site_suite_validation():
    d = _read_yaml(find_suite("cad_backhoe_basic"))
    d["sensors"][0]["mount"]["link"] = "rear_body"  # a wheel-loader link
    with pytest.raises(ValueError, match="swing_link"):
        suite_from_mapping(d)
    d = _read_yaml(find_suite("cad_backhoe_basic"))
    d["suite"]["machine"] = "old_site_machine"
    with pytest.raises(ValueError, match="suite.machine must be one of"):
        suite_from_mapping(d)
    d = _read_yaml(find_suite("cad_dozer_basic"))
    enc = next(x for x in d["sensors"] if x["type"] == "joint_encoder")
    enc["params"]["joint"] = "boom_joint"
    with pytest.raises(ValueError, match="blade_lift_joint"):
        suite_from_mapping(d)
    d = _read_yaml(find_suite("cad_truck_basic"))  # no tracks on the truck
    d["sensors"].append({"name": "t", "type": "track_speed", "frame_id": "base_link",
                         "mount": {"link": "base_link", "xyz": [0, 0, 0]}, "rate_hz": 50,
                         "noise": {}, "params": {"side": "left"}})
    with pytest.raises(ValueError, match="no tracks"):
        suite_from_mapping(d)
    d = _read_yaml(find_suite("cad_wl_basic"))  # nor on the wheel loader
    d["sensors"].append({"name": "t", "type": "track_speed", "frame_id": "base_link",
                         "mount": {"link": "rear_body", "xyz": [0, 0, 0]}, "rate_hz": 50,
                         "noise": {}, "params": {"side": "left"}})
    with pytest.raises(ValueError, match="no tracks"):
        suite_from_mapping(d)


def test_gnss_heading_example_suite_extends_cad_wl_basic():
    """The optional heading / velocity types appear only in the example suite;
    its other sensors equal cad_wl_basic, and cad_wl_canonical still binds cad_wl_basic."""
    a = load_suite(find_suite("cad_wl_basic"))
    b = load_suite(find_suite("cad_wl_gnss_heading"))
    assert b.sensors[:len(a.sensors)] == a.sensors and b.datum == a.datum and b.seed == a.seed
    extra = b.sensors[len(a.sensors):]
    assert [(x.name, x.type, x.encoding) for x in extra] == [
        ("gnss_heading", "gnss_heading", "coaria/gnss-heading-0.1"),
        ("gnss_velocity", "gnss_velocity", "coaria/gnss-velocity-0.1")]
    h = b.sensor("gnss_heading")
    assert h.mount.xyz == (0.4, 0.0, 3.43) and h.param("secondary_xyz") == (1.5, 0.0, 3.43)
    assert h.latency_ns == b.sensor("gnss_velocity").latency_ns == 100_000_000
    for name in SUITES:
        if name != "cad_wl_gnss_heading":
            assert not {x.type for x in load_suite(find_suite(name)).sensors} & {
                "gnss_heading", "gnss_velocity"}
    assert load_bound("cad_wl_canonical")[1].full_id == "cad_wl_basic/0.1"
    with pytest.raises(ValueError, match="expects sensor suite"):
        bind(load_profile(find_profile("cad_wl_canonical")), b)
    _, s = load_bound("cad_wl_canonical", "cad_wl_gnss_heading/0.1")
    assert s.full_id == "cad_wl_gnss_heading/0.1"


def test_gnss_heading_params_checked():
    d = _read_yaml(find_suite("cad_wl_gnss_heading"))
    h = next(x for x in d["sensors"] if x["type"] == "gnss_heading")
    h["params"]["secondary_xyz"] = [1.5, 0.0]
    with pytest.raises(ValueError, match="expected 3 values"):
        suite_from_mapping(d)
    h["params"]["secondary_xyz"] = [0.4, 1.0, 3.43]  # not along the mount x axis
    with pytest.raises(ValueError, match="x axis"):
        suite_from_mapping(d)
    h["params"] = {}
    with pytest.raises(ValueError, match="secondary_xyz"):
        suite_from_mapping(d)
    h["params"] = {"secondary_xyz": [1.5, 0.0, 3.43]}
    suite_from_mapping(d)
    v = next(x for x in d["sensors"] if x["type"] == "gnss_velocity")
    v["params"] = {"fix": "rtk_fixed"}
    with pytest.raises(ValueError, match="unknown parameter"):
        suite_from_mapping(d)


def test_cad_wl_basic_suite_and_canonical_profile():
    """cad_wl_basic: mounts from the cad_wl dimensions; cad_wl_canonical binds it and reads the
    geometry from the cad_wl model. (It mirrored the suite of an earlier generated wheel
    loader until that model was removed.)"""
    b = load_suite(find_suite("cad_wl_basic"))
    assert b.provisional
    mounts = {s.name: s.mount.xyz for s in b.sensors}
    assert mounts["gnss_rear"] == (-1.6, 0.0, 2.3)
    assert mounts["gnss_front"] == (0.3, 0.0, 0.8)
    assert mounts["imu_rear"] == (0.0, 0.0, 1.2)
    p, s = load_bound("cad_wl_canonical")
    assert s.full_id == "cad_wl_basic/0.1" and dict(p.geometry) == {"from_model": "cad_wl"}


@pytest.mark.parametrize("name", PROFILES)
def test_profiles_load_and_bind(name):
    p, s = load_bound(name)
    assert p.provisional and s.provisional
    assert len(p.sha256) == 64 and len(s.sha256) == 64
    assert p.sensor_suite == s.full_id


@pytest.mark.parametrize("name", SUITES)
def test_suites_load(name):
    s = load_suite(find_suite(name))
    assert s.full_id == f"{name}/0.1"


def test_sha_independent_of_key_order_and_changes_with_content():
    d = _read_yaml(find_profile("wl_ecu_example"))
    rev = {k: d[k] for k in reversed(list(d))}
    rev["profile"] = {k: d["profile"][k] for k in reversed(list(d["profile"]))}
    a = profile_from_mapping(d, env={}).sha256
    assert profile_from_mapping(rev, env={}).sha256 == a
    d2 = copy.deepcopy(d)
    d2["timing"]["ttl_periods"] = 2
    assert profile_from_mapping(d2, env={}).sha256 != a
    assert canonical_sha256({"a": 1, "b": 2}) == canonical_sha256({"b": 2, "a": 1})


def test_unknown_key_rejected_with_path():
    d = _read_yaml(find_profile("wl_ecu_example"))
    d["raw"]["inputs"][0]["colour"] = "red"
    with pytest.raises(ValueError, match=r"raw\.inputs\[0\].*colour"):
        profile_from_mapping(d, env={})
    s = _read_yaml(find_suite("cad_wl_basic"))
    s["sensors"][1]["noise"]["sparkle"] = 1.0
    with pytest.raises(ValueError, match=r"sensors\[1\]\.noise.*sparkle"):
        suite_from_mapping(s)
    s = _read_yaml(find_suite("cad_wl_basic"))
    s["extra"] = 1
    with pytest.raises(ValueError, match="unknown keys"):
        suite_from_mapping(s)


def test_wrong_format_rejected():
    d = _read_yaml(find_profile("wl_ecu_example"))
    d["format"] = "coaria.machine_io.profile/9.9"
    with pytest.raises(ValueError, match="format"):
        profile_from_mapping(d, env={})
    s = _read_yaml(find_suite("cad_wl_basic"))
    s["format"] = "coaria.machine_io.profile/0.1"
    with pytest.raises(ValueError, match="format"):
        suite_from_mapping(s)


def _without_sha(p):
    from dataclasses import fields
    return {f.name: getattr(p, f.name) for f in fields(p) if f.name != "sha256"}


@pytest.mark.parametrize("name", PROFILES)
def test_format_01_with_encoder_key_loads_like_02(name):
    """Profile format 0.2 names the INTENT -> RAW section `controller:`; a 0.1
    file with `encoder:` (and `encoder:` under 0.2) still loads, with a DeprecationWarning, to
    the same profile (only the sha256 of the different file content differs)."""
    d = _read_yaml(find_profile(name))
    assert d["format"] == "coaria.machine_io.profile/0.2" and "controller" in d
    new = profile_from_mapping(d, env={})
    for fmt in ("coaria.machine_io.profile/0.1", "coaria.machine_io.profile/0.2"):
        old = {("encoder" if k == "controller" else k): v for k, v in d.items()}
        old["format"] = fmt
        with pytest.warns(DeprecationWarning, match="controller:"):
            p = profile_from_mapping(old, env={})
        assert _without_sha(p) == _without_sha(new)
    # 0.1 with the new key is fine too (no warning needed)
    d01 = dict(d, format="coaria.machine_io.profile/0.1")
    assert _without_sha(profile_from_mapping(d01, env={})) == _without_sha(new)


def test_controller_and_encoder_keys_together_raise():
    d = _read_yaml(find_profile("wl_ecu_example"))
    d["encoder"] = copy.deepcopy(d["controller"])
    with pytest.raises(ValueError, match="controller: and encoder: both given"):
        profile_from_mapping(d, env={})


def test_hex_can_ids_parse_as_int():
    d = _read_yaml(find_profile("wl_ecu_example"))
    assert d["can"]["frames"][0]["id"] == 0x0CF00300  # J1939 EEC2, priority 3, SA 0x00
    p = load_profile(find_profile("wl_ecu_example"))
    assert p.can.frames[0].id == 0x0CF00300 and p.can.frames[0].extended


def test_identified_override_and_unset_env(tmp_path):
    d = _read_yaml(find_profile("wl_ecu_example"))
    p0 = profile_from_mapping(d, env={})  # path null -> placeholder values
    assert p0.identified_path is None
    assert p0.actuator("steer_valve").deadtime_s == 0.06
    d["identified"] = {"path": "${COARIA_PRIVATE_PARAMS}/ident.yaml"}
    with pytest.raises(ValueError, match="COARIA_PRIVATE_PARAMS.*unset"):
        profile_from_mapping(d, env={})  # review fix: no silent fallback to placeholders
    (tmp_path / "ident.yaml").write_text(
        "actuators:\n  steer_valve: {type: deadtime_lag, deadtime_s: 0.12, tau_s: 0.2}\n")
    p1 = profile_from_mapping(d, env={"COARIA_PRIVATE_PARAMS": str(tmp_path)})
    assert p1.identified_path == str(tmp_path / "ident.yaml")
    assert p1.actuator("steer_valve").deadtime_s == 0.12
    assert p1.actuator("boom_valve").deadtime_s == 0.04  # untouched default
    assert p1.sha256 != p0.sha256
    (tmp_path / "ident.yaml").write_text("actuators: {}\nsecret: 1\n")
    with pytest.raises(ValueError, match="secret"):
        profile_from_mapping(d, env={"COARIA_PRIVATE_PARAMS": str(tmp_path)})
    # values from identified files are never echoed in errors
    (tmp_path / "ident.yaml").write_text(
        "actuators:\n  steer_valve: {type: deadtime_lag, deadtime_s: 0.0123456, tau_s: -7.654}\n")
    with pytest.raises(ValueError) as ei:
        profile_from_mapping(d, env={"COARIA_PRIVATE_PARAMS": str(tmp_path)})
    assert "7.654" not in str(ei.value) and "0.0123456" not in str(ei.value)
    (tmp_path / "ident.yaml").write_text("actuators: [unclosed 9.8765\n")
    with pytest.raises(ValueError) as ei:
        profile_from_mapping(d, env={"COARIA_PRIVATE_PARAMS": str(tmp_path)})
    assert "9.8765" not in str(ei.value)


def test_identified_path_inside_repository_refused(tmp_path):
    """Review fix: identified files only outside the repository or under configs/local/."""
    from coaria.machine_io.files import REPO_ROOT, check_identified_location
    d = _read_yaml(find_profile("wl_ecu_example"))
    d["identified"] = {"path": str(REPO_ROOT / "configs" / "machine_io" / "ident.yaml")}
    with pytest.raises(ValueError, match="inside the repository"):
        profile_from_mapping(d, env={})
    assert not (REPO_ROOT / "configs" / "machine_io" / "ident.yaml").exists()
    check_identified_location(REPO_ROOT / "configs" / "local" / "x.yaml")  # allowed
    check_identified_location(tmp_path / "x.yaml")  # outside: allowed
    with pytest.raises(ValueError, match="inside the repository"):
        check_identified_location(REPO_ROOT / "configs" / "local" / ".." / "x.yaml")


def test_bind_rejects_slow_feedback_sensor():
    """Review fix: a feedback sensor that cannot be fresh within sensor_timeout_s is refused
    (the controller would otherwise fall back without an error)."""
    p = load_profile(find_profile("wl_ecu_example"))
    d = _read_yaml(find_suite("wl_full_example"))
    for x in d["sensors"]:
        if x["name"] == "articulation_encoder":
            x["rate_hz"] = 5
    with pytest.raises(ValueError, match="sensor_timeout_s"):
        bind(p, suite_from_mapping(d))
    for x in d["sensors"]:
        if x["name"] == "articulation_encoder":
            x["rate_hz"], x["latency_s"] = 100, 0.09
    with pytest.raises(ValueError, match="sensor_timeout_s"):
        bind(p, suite_from_mapping(d))


def test_bind_other_suite_only_when_asked():
    p = load_profile(find_profile("wl_ecu_example"))
    d = _read_yaml(find_suite("wl_full_example"))
    d["suite"]["id"] = "wl_degraded_example"
    s = suite_from_mapping(d)
    with pytest.raises(ValueError, match="expects sensor suite"):
        bind(p, s)
    bind(p, s, allow_other_suite=True)


def test_sensor_params_are_type_checked():
    d = _read_yaml(find_suite("wl_full_example"))
    imu = next(x for x in d["sensors"] if x["type"] == "imu")
    imu["params"]["orientation"] = "false"
    with pytest.raises(ValueError, match="true / false"):
        suite_from_mapping(d)
    imu["params"]["orientation"] = False
    imu["params"]["accel_lowpass_samples"] = 0
    with pytest.raises(ValueError, match=">= 1"):
        suite_from_mapping(d)


def test_bind_mismatch():
    p = load_profile(find_profile("wl_ecu_example"))
    s = load_suite(find_suite("cad_wl_basic"))
    with pytest.raises(ValueError, match="expects sensor suite"):
        bind(p, s)
    d = _read_yaml(find_suite("wl_full_example"))
    d["sensors"] = [x for x in d["sensors"] if x["name"] != "boom_encoder"]
    with pytest.raises(ValueError, match="boom_encoder"):
        bind(p, suite_from_mapping(d))


def test_suite_rate_and_link_validation():
    d = _read_yaml(find_suite("cad_wl_basic"))
    d["sensors"][0]["rate_hz"] = 30
    with pytest.raises(ValueError, match="rate_hz must divide 100"):
        suite_from_mapping(d)
    d = _read_yaml(find_suite("cad_wl_basic"))
    d["sensors"][0]["mount"]["link"] = "cabin"
    with pytest.raises(ValueError, match="rear_body"):
        suite_from_mapping(d)


def test_latency_and_mount_conversion():
    s = load_suite(find_suite("cad_wl_basic"))
    g = s.sensor("gnss_rear")
    assert g.latency_ns == 100_000_000
    assert g.mount.quat_xyzw == pytest.approx((0.0, 0.0, 0.0, 1.0))
    assert g.encoding == "coaria/gnss-0.1"


def test_local_config_dir_is_ignored():
    text = (CONFIG_DIR.parent / "local" / ".gitignore").read_text()
    assert text.split() == ["*", "!.gitignore"]


def test_check_cli(capsys):
    from coaria.machine_io.check import main
    assert main(["wl_ecu_example"]) == 0
    out = capsys.readouterr().out
    assert "wl_ecu_example/0.2" in out and "sha256" in out and "steer_valve" in out
    assert main(["no_such_profile"]) == 1
