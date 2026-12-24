import importlib.util
from pathlib import Path

_spec = importlib.util.spec_from_file_location(
    "video_coverage", Path(__file__).resolve().parents[1] / "scripts" / "video_coverage.py")
vc = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(vc)


def test_classify_reports_of_each_runner():
    assert vc.classify({"model": "cad_wl", "rock_pool": 0, "quality": "photo"}) == \
        ("cad_wl", "t0", "photo", False)
    assert vc.classify({"model": "cad_wl", "dynamic_layer": "rigid_pool", "rock_pool": 60,
                        "cameras": ["ego", "side"]})[1:] == ("pool", "fast", True)
    assert vc.classify({"model": "cad_wl", "granular": "mpm", "granular_scheme": "cut",
                        "particle_patch": {"psize": 0.05}})[1] == "mpm_cut"
    assert vc.classify({"model": "cad_wl", "granular": "mpm",
                        "particle_patch": {"psize": 0.1}})[1] == "mpm_coarse"
    assert vc.classify({"model": "cad_wl", "granular": "mpm",
                        "particle_patch": {"psize": 0.2}})[1] == "mpm_coarse_0.2"
    assert vc.classify({"model": "cad_wl", "granular": "pbd"})[1] == "pbd"
    assert vc.classify({"machine": "cad_dozer", "granular": "mpm",
                        "particle_mode": {"kind": "mpm", "scheme": "region", "psize": 0.05}}
                       )[:2] == ("cad_dozer", "mpm_region")
    assert vc.classify({"machine": "cad_backhoe"})[:2] == ("cad_backhoe", "t0")
    fleet = {"models": {"excavator": "cad_backhoe", "loader": "cad_wl"},
             "dynamic_layer": "rigid_pool", "cameras": ["ego_loader"]}
    assert vc.classify(fleet) == ("fleet_cad", "pool", "fast", True)
    # a report of an earlier fleet run (its loader, the generated model, was removed)
    assert vc.classify({"models": {"loader": "old_loader"}, "particle_mode": {"patch": {"psize": 0.05}}}
                       )[:2] == ("fleet_legacy", "mpm_cut")


def test_support_matrix():
    assert vc.unsupported("cad_wl", "pbd") is None
    # the CAD site machines have the grain pool
    assert all(vc.unsupported(m, "pool") is None for m in ("cad_backhoe", "cad_dozer", "cad_truck"))
    assert vc.unsupported("cad_backhoe", "mpm_cut") is None
    assert vc.unsupported("cad_backhoe", "mpm_coarse") is None  # 0.1 m: 3 across 0.36 m
    assert vc.unsupported("cad_dozer", "mpm_region") is None
    assert vc.unsupported("cad_backhoe20", "mpm_region")  # no particle scene
    assert vc.unsupported("fleet_cad", "mpm_region") is None  # fleet_region.yaml
    assert vc.unsupported("fleet_cad", "mpm_cut") is None
    for m, _ in vc.MACHINES:
        assert vc.unsupported(m, "t0") is None and vc.unsupported(m, "ego") is None


def test_motion_table_counts_every_run_and_the_others_only_the_default(tmp_path):
    import json
    for name, extra in (("phys", {}), ("kin", {"dynamics": "kinematic"}),
                        ("kin2", {"motion": "kinematic"}), ("dyn", {"motion": "dynamic"})):
        run = tmp_path / name
        run.mkdir()
        (run / "a.mp4").write_bytes(b"")
        (run / "report.json").write_text(json.dumps(
            {"model": "cad_wl", "rock_pool": 0, "quality": "photo", "cameras": ["ego"],
             **extra}))
    cells = vc.collect(tmp_path)
    assert sorted(p.name for p in cells[("cad_wl", "motion_kinematic")]) == ["kin", "kin2"]
    assert sorted(p.name for p in cells[("cad_wl", "motion_dynamic")]) == ["dyn", "phys"]
    for key in ("t0", "photo", "ego", "ego_t0"):
        assert sorted(p.name for p in cells[("cad_wl", key)]) == ["dyn", "phys"], key
    assert vc.unsupported("fleet_cad", "motion_dynamic") is None
    assert vc.unsupported("cad_dozer", "motion_dynamic") is None
    assert vc.unsupported("cad_dozer", "motion_kinematic") is None
    assert vc.unsupported("cad_wl", "motion_kinematic") is None


def test_classify_old_and_new_pool_keys_alike():
    """Report key grain_pool_size (rock_pool in older reports)."""
    for n, want in ((0, "t0"), (60, "pool")):
        old = vc.classify({"model": "cad_wl", "rock_pool": n})
        new = vc.classify({"model": "cad_wl", "grain_pool_size": n})
        assert old == new and old[1] == want
