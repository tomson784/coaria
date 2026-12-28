import datetime as dt
import json
import re
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import demo_manifest as dm
import video_coverage as vc


def test_cells_are_unique_supported_and_use_real_options():
    cells = dm.cells()
    assert len({c.id for c in cells}) == len(cells)
    for c in cells:
        assert dm.unsupported(c.machine, c.method, scene=c.scene) is None, c.id
        script = dm.REPO / c.argv[0]
        assert script.exists(), c.id
        text = script.read_text()
        opts = set(re.findall(r'add_argument\("(--[a-z-]+)"', text))
        # renamed options: add_renamed_option(parser, "--new", "--old", ...)
        opts |= set(re.findall(r'add_renamed_option\(\w+, "(--[a-z-]+)"', text))
        if re.search(r"add_render_options\(ap\)", text):  # --renderer, --quality
            opts |= {"--renderer", "--quality"}
        for a in c.argv[1:]:
            if a.startswith("--"):
                assert a in opts, f"{c.id}: {a} is not an option of {c.argv[0]}"
        for a in c.argv:
            if a.startswith("configs/"):
                assert (dm.REPO / a).exists(), f"{c.id}: {a}"


def test_every_supported_soil_pair_has_an_ego_cell():
    have = {(c.machine, c.method) for c in dm.cells() if c.ego and c.quality == "fast"}
    for mk, _ in dm.machines():
        for meth, _ in dm.methods():
            assert ((mk, meth) in have) == (dm.unsupported(mk, meth) is None), (mk, meth)


def test_particles_of_a_single_machine_cannot_be_recorded_with_the_ray_tracer():
    off = {(c.machine, c.method, c.quality) for c in dm.cells()
           if dm.quality_unsupported(c.machine, c.method, c.quality)}
    assert ("cad_wl", "mpm_cut", "raytrace") in off and len(off) == 11
    assert all(m.startswith("mpm") and q == "raytrace" and not k.startswith("fleet")
               for k, m, q in off)


def test_report_of_a_cell_matches_it_and_only_it():
    cell = next(c for c in dm.cells() if c.id == "cad_wl_pool_fast_ego")
    r = {"model": "cad_wl", "material": "soil", "dynamic_layer": "rigid_pool", "rock_pool": 60,
         "quality": "fast", "cameras": ["ego", "side"], "plant": "cad"}
    assert dm.run_matches(cell, r, vc.classify)
    assert not dm.run_matches(cell, {**r, "cameras": ["side"]}, vc.classify)
    assert not dm.run_matches(cell, {**r, "material": "crushed_stone"}, vc.classify)
    assert not dm.run_matches(cell, {**r, "truck": "some_other_truck"}, vc.classify)


def test_milestone_affects():
    ms = {m["id"]: m for m in dm.milestones()}
    by = {c.id: c for c in dm.cells()}
    assert dm.affects(ms["S14"], by["cad_wl_pool_fast_ego"])
    assert not dm.affects(ms["S14"], by["cad_wl_t0_fast_ego"])
    assert not dm.affects(ms["S14"], by["fleet_cad_pool_fast_ego"])
    assert dm.affects(ms["S8"], by["cad_dozer_t0_raytrace_ego"])
    assert not dm.affects(ms["S8"], by["cad_dozer_t0_photo_ego"])
    assert dm.affects(ms["S11"], by["cad_truck_t0_balanced_ego"])  # no affects: everything


def test_status_old_missing_and_changed_arguments(tmp_path: Path):
    by = {c.id: c for c in dm.cells()}
    cell = by["cad_wl_pool_fast_ego"]
    run = tmp_path / "a" / "cad_wl_soil"
    run.mkdir(parents=True)
    (run / "side.mp4").write_bytes(b"")
    rep = {"model": "cad_wl", "material": "soil", "dynamic_layer": "rigid_pool", "rock_pool": 60,
           "quality": "fast", "cameras": ["ego", "side"], "plant": "cad", "wall_s": 20.0,
           "provenance": {"argv": [*cell.argv[1:-2], "--out", "x"]}}  # no --cameras
    (run / "report.json").write_text(json.dumps(rep))
    s14 = next(m["date"] for m in dm.milestones() if m["id"] == "S14")

    def prov(_run):
        return {"time": dt.datetime(2026, 12, 9), "commit": "abc1234"}

    def contains(_prov, date):
        return date != s14  # the run lacks S14 only

    def run_status(cid):
        return dm.status(tmp_path, vc.classify, prov, contains, [by[cid]])[0]

    s = run_status("cad_wl_pool_fast_ego")
    assert s.state == "stale" and s.reasons == ["S14 未反映", "引数が変わった"]
    assert run_status("cad_wl_t0_fast_ego").state == "missing"
    rep["provenance"]["argv"] = [*cell.argv[1:], "--tag", "t"]
    (run / "report.json").write_text(json.dumps(rep))
    assert run_status("cad_wl_pool_fast_ego").reasons == ["S14 未反映"]


def test_old_flag_and_report_keys_keep_recorded_cells_ok(tmp_path: Path):
    """A run recorded with `--rocks 0` and the report key `rock_pool` matches the
    cell whose argv now says `--grains 0` (same argument, same classification)."""
    cell = next(c for c in dm.cells() if c.id == "cad_wl_t0_fast_ego")
    assert "--grains" in cell.argv and "--rocks" not in cell.argv
    i = cell.argv.index("--motion")  # older runs: the script's default, not named
    old_argv = ["--rocks" if a == "--grains" else a for a in cell.argv[1:i] + cell.argv[i + 2:]]
    run = tmp_path / "a" / "cad_wl_soil"
    run.mkdir(parents=True)
    (run / "ego.mp4").write_bytes(b"")
    rep = {"model": "cad_wl", "material": "soil", "dynamic_layer": "t0", "rock_pool": 0,
           "quality": "fast", "cameras": ["ego", "side"], "plant": "cad",
           "provenance": {"argv": old_argv}}
    new = {**{k: v for k, v in rep.items() if k != "rock_pool"}, "grain_pool_size": 0}
    assert vc.classify(rep) == vc.classify(new)
    (run / "report.json").write_text(json.dumps(rep))
    st = dm.status(tmp_path, vc.classify, lambda _r: {"time": dt.datetime(2026, 12, 18),
                                                       "commit": "abc1234"},
                   lambda c, a: True, [cell])[0]
    assert st.state == "ok", st.reasons
    assert dm.report_value(rep, "grain_pool_size", "rock_pool") == 0
    assert dm.report_value(new, "grain_pool_size", "rock_pool") == 0
    assert dm.report_value({}, "grain_pool_size", "rock_pool", default=5) == 5


@pytest.mark.parametrize("cid,old_q,new", [
    ("cad_wl_t0_photo_ego", "photo", ("rasterizer", "camera")),
    ("cad_wl_t0_raytrace_ego", "raytrace", ("raytracer", "camera")),
])
def test_adr0040_old_quality_spelling_keeps_recorded_cells_ok(tmp_path: Path, cid, old_q, new):
    """A run recorded with `--quality photo|raytrace` (report quality photo|raytrace)
    matches the cell whose argv now says `--quality camera` / `--renderer raytracer --quality
    camera`, and so does a new run (report renderer + quality camera); cell IDs unchanged."""
    cell = next(c for c in dm.cells() if c.id == cid)
    assert "--quality" in cell.argv and cell.argv[cell.argv.index("--quality") + 1] == "camera"
    assert ("--renderer" in cell.argv) == (old_q == "raytrace")
    i = cell.argv.index("--quality")
    j = i - 2 if old_q == "raytrace" else i  # the old argv had one flag in place of the pair
    old_argv = list(cell.argv[1:j]) + ["--quality", old_q] + list(cell.argv[i + 2:])
    base = {"model": "cad_wl", "material": "soil", "dynamic_layer": "t0", "grain_pool_size": 0,
            "cameras": ["ego", "side"], "plant": "cad"}
    rep_old = {**base, "quality": old_q, "provenance": {"argv": old_argv}}
    rep_new = {**base, "renderer": new[0], "quality": new[1],
               "provenance": {"argv": list(cell.argv[1:])}}
    assert vc.classify(rep_old) == vc.classify(rep_new)
    assert vc.classify(rep_new)[2] == old_q
    for k, rep in (("old", rep_old), ("new", rep_new)):
        run = tmp_path / k / "cad_wl_soil"
        run.mkdir(parents=True)
        (run / "ego.mp4").write_bytes(b"")
        (run / "report.json").write_text(json.dumps(rep))
        st = dm.status(tmp_path / k, vc.classify,
                       lambda _r: {"time": dt.datetime(2026, 12, 19), "commit": "abc1234"},
                       lambda c, a: True, [cell])[0]
        assert st.state == "ok", (k, st.reasons)


def test_coverage_uses_the_manifest_rules():
    assert vc.unsupported("cad_backhoe", "pool") is None  # the site machines have the grain pool
    assert vc.unsupported("cad_dozer", "mpm_cut") is None  # BladeFeeder
    assert vc.unsupported("cad_truck", "mpm_cut")
    assert [m for m, _ in vc.MACHINES] == [m for m, _ in dm.machines()]


def test_demos_use_only_the_cad_models():
    assert {m for m, _ in dm.machines()} == {"cad_wl", "cad_backhoe", "cad_backhoe20",
                                            "cad_dozer", "cad_truck", "fleet_cad"}


def test_material_cells_and_dry_soil():
    by = {c.id: c for c in dm.cells()}
    dry = by["cad_wl_pool_soil_dry_fast_ego"]
    assert "--grain-cohesion" in dry.argv and dry.argv.count("--material") == 1
    assert "cad_wl_t0_soil_dry_fast_ego" not in by          # cohesion: pool grains only
    assert "cad_wl_mpm_cut_coarse_rock_fast_ego" not in by  # MPM + coarse rock is an error
    r = {"model": "cad_wl", "material": "soil", "dynamic_layer": "rigid_pool", "rock_pool": 60,
         "quality": "fast", "cameras": ["ego", "side"], "plant": "cad",
         "grain_cohesion": {"cohesion_pa": 0.0, "viscous_damping": 0.0}}
    assert dm.run_matches(dry, r, vc.classify)
    assert not dm.run_matches(by["cad_wl_pool_fast_ego"], r, vc.classify)
    r["grain_cohesion"] = {"cohesion_pa": 4000.0, "viscous_damping": 10.0}
    assert dm.run_matches(by["cad_wl_pool_fast_ego"], r, vc.classify)
    assert dm.is_dry({"material": "soil", "grain_cohesion": 0.0})  # run_fleet: the factor


def test_motion_cells_only_where_offered_and_only_fast_ego():
    """The scene's other motion model at fast with the ego camera, for T0, the
    machine's default method and its MPM methods; kinematic cad_wl in dig and truck
    loading, dynamic cad_truck, cad_backhoe, cad_backhoe20 (no MPM methods) and
    cad_dozer in the site scene and the dynamic fleet (CAD models). The ids keep the suffix
    "physical" (id_suffix of [motion.dynamic])."""
    other = [c for c in dm.cells() if c.motion and not c.variant.startswith("cell")]
    mpm = [f"{m}_mpm_{s}_{d}_fast_ego" for m, d, ss in (
        ("cad_backhoe", "physical", ("coarse", "cut", "region")),
        ("cad_dozer", "physical", ("coarse", "cut", "region")),
        ("cad_truck", "physical", ("coarse", "region")),  # no cut tool on the truck
        ("cad_wl", "kinematic", ("coarse", "cut", "region")),
        ("fleet_cad", "physical", ("coarse", "cut", "region"))) for s in ss]
    assert sorted(c.id for c in other) == sorted(mpm + [
        "cad_backhoe_pool_physical_fast_ego", "cad_backhoe_t0_physical_fast_ego",
        "cad_backhoe20_pool_physical_fast_ego", "cad_backhoe20_t0_physical_fast_ego",
        "cad_dozer_pool_physical_fast_ego", "cad_dozer_t0_physical_fast_ego",
        "cad_truck_pool_physical_fast_ego", "cad_truck_t0_physical_fast_ego",
        "cad_wl_pool_kinematic_fast_ego", "cad_wl_t0_kinematic_fast_ego",
        "fleet_cad_pool_physical_fast_ego", "fleet_cad_t0_physical_fast_ego",
        "truck_loading_cad_wl_pool_kinematic_fast_ego",
        "truck_loading_cad_wl_t0_kinematic_fast_ego"])
    # + the T0 cell variants x both motion models (2026-12-11) + cad_backhoe20 (2026-12-15, 23 cells)
    assert len(dm.cells()) == 179 + 36 + 23
    site = ("cad_truck", "cad_backhoe", "cad_backhoe20", "cad_dozer", "fleet_cad")
    for c in other:
        want = "dynamic" if c.machine in site else "kinematic"
        assert c.quality == "fast" and c.ego and c.motion == want
        i = c.argv.index("--motion")
        assert c.argv[i + 1] == want
        assert "--dynamics" not in c.argv
    for c in dm.cells():
        assert c.argv.count("--motion") == 1, c.id  # always named, also in the plain cells
        assert c.argv[c.argv.index("--motion") + 1] == (c.motion or dm.scene_motion(c.scene))
    assert dm.scene_motion("dig") == dm.scene_motion("truck_loading") == "dynamic"
    assert dm.scene_motion("site") == dm.scene_motion("fleet") == "kinematic"
    # every machine has both variants (the kinematic-only local site machines were removed)
    assert dm.load().get("unsupported_motion", []) == []
    for mk in site:
        assert dm.motion_unsupported(mk, "dynamic") is None
    assert dm.motion_unsupported("cad_wl", "kinematic") is None


def test_runs_match_cells_by_their_motion_model():
    by = {c.id: c for c in dm.cells()}
    r = {"model": "cad_wl", "material": "soil", "dynamic_layer": "rigid_pool", "rock_pool": 60,
         "quality": "fast", "cameras": ["ego", "side"], "plant": "cad"}
    default, kin = by["cad_wl_pool_fast_ego"], by["cad_wl_pool_kinematic_fast_ego"]
    # a report without the key is the scene's default (older runs)
    assert dm.run_matches(default, r, vc.classify) and not dm.run_matches(kin, r, vc.classify)
    assert dm.run_matches(default, {**r, "dynamics": "physical"}, vc.classify)  # pre-0.4.0 key
    assert dm.run_matches(default, {**r, "motion": "dynamic"}, vc.classify)
    assert dm.run_matches(kin, {**r, "motion": "kinematic"}, vc.classify)
    k = {**r, "dynamics": "kinematic"}
    assert dm.run_matches(kin, k, vc.classify) and not dm.run_matches(default, k, vc.classify)
    # reports since the --machine rename: "machine" + the old "model" and their "scene"; without
    # "scene" the key-presence rule counts "machine" as site (as before the rename)
    new = {**r, "machine": "cad_wl", "scene": "dig"}
    assert dm.run_matches(default, new, vc.classify) and dm.report_motion(new) == "dynamic"
    assert not dm.run_matches(default, {**r, "machine": "cad_wl"}, vc.classify)
    site = {"machine": "cad_dozer", "material": "crushed_stone", "rock_pool": 0,
            "quality": "fast", "cameras": ["ego", "side"]}
    assert dm.report_motion(site) == "kinematic"
    assert dm.run_matches(by["cad_dozer_t0_fast_ego"], site, vc.classify)
    assert not dm.run_matches(by["cad_dozer_t0_fast_ego"], {**site, "dynamics": "physical"},
                              vc.classify)


def test_unsupported_motion_rule_with_methods_covers_only_those_methods():
    """A `[[unsupported_motion]]` rule may name soil methods; it then removes only
    those cells and does not apply without a method."""
    import copy
    m = copy.deepcopy(dm.load())
    m["unsupported_motion"] = [{"machines": ["cad_backhoe"], "motion": ["dynamic"],
                                "methods": ["mpm_region"], "reason": "test"}]
    assert dm.motion_unsupported("cad_backhoe", "dynamic", m, method="mpm_region") == "test"
    assert dm.motion_unsupported("cad_backhoe", "physical", m, method="mpm_region") == "test"
    assert dm.motion_unsupported("cad_backhoe", "dynamic", m, method="mpm_cut") is None
    assert dm.motion_unsupported("cad_backhoe", "dynamic", m) is None
    assert dm.motion_unsupported("cad_backhoe", "kinematic", m, method="mpm_region") is None


def test_t0_cell_cells_and_matching():
    """`--cell` 0.1 / 0.2 / 0.3 m for every scene (T0 only, fast, ego); a run on another grid
    matches only its cell variant, not the scene's plain cell."""
    cs = [c for c in dm.cells() if c.variant.startswith("cell")]
    scenes = {(c.scene, c.machine) for c in cs}
    assert scenes == {("dig", "cad_wl"), ("site", "cad_backhoe"), ("site", "cad_backhoe20"),
                      ("site", "cad_dozer"),
                      ("site", "cad_truck"), ("fleet", "fleet_cad"),
                      ("truck_loading", "cad_wl")}
    assert len(cs) == 2 * 3 * len(scenes)  # both motion models
    for c in cs:
        assert c.method == "t0" and c.quality == "fast" and c.ego
    for scene, mk in scenes:
        for v in ("cell01", "cell02", "cell03"):
            dyns = sorted(c.motion for c in cs
                          if (c.scene, c.machine, c.variant) == (scene, mk, v))
            other = "kinematic" if dm.scene_motion(scene) == "dynamic" else "dynamic"
            assert dyns == ["", other], (scene, mk, v)
        v = float(c.argv[c.argv.index("--cell") + 1])
        assert dict(c.match)["cell"] == v
    by = {c.id: c for c in dm.cells()}
    site = {"machine": "cad_dozer", "material": "crushed_stone", "rock_pool": 0,
            "quality": "fast", "cameras": ["ego", "side"]}
    plain = by["cad_dozer_t0_fast_ego"]
    assert dm.run_matches(plain, site, vc.classify)  # before --cell: no key
    assert dm.run_matches(plain, {**site, "cell": 0.1}, vc.classify)
    coarse = {**site, "cell": 0.3}
    assert not dm.run_matches(plain, coarse, vc.classify)
    assert dm.run_matches(by["cad_dozer_t0_cell03_fast_ego"], coarse, vc.classify)
    assert not dm.run_matches(by["cad_dozer_t0_cell02_fast_ego"], coarse, vc.classify)
    phys = {**coarse, "dynamics": "physical"}
    assert dm.run_matches(by["cad_dozer_t0_cell03_physical_fast_ego"], phys, vc.classify)
    assert not dm.run_matches(by["cad_dozer_t0_cell03_fast_ego"], phys, vc.classify)
    assert not dm.run_matches(by["cad_dozer_t0_physical_fast_ego"], phys, vc.classify)
    assert not dm.run_matches(by["cad_dozer_t0_cell01_fast_ego"], site, vc.classify)
    # an explicit --cell run belongs to its own table, even on the default grid
    given = {**site, "cell": 0.1, "provenance": {"argv": ["--machine", "cad_dozer", "--cell",
                                                          "0.1", "--rocks", "0"]}}
    assert not dm.run_matches(plain, given, vc.classify)
    assert dm.run_matches(by["cad_dozer_t0_cell01_fast_ego"], given, vc.classify)
    # the fleet's default grid is 0.2 m: a 0.2 m run is its plain cell too
    fleet = {"models": "cad", "material": "crushed_stone", "rock_pool": 0, "quality": "fast",
             "cameras": ["overview", "ego_excavator", "ego_loader", "ego_truck_b"],
             "cell": 0.2}
    assert dm.run_matches(by["fleet_cad_t0_fast_ego"], fleet, vc.classify)
    assert not dm.run_matches(by["fleet_cad_t0_fast_ego"], {**fleet, "cell": 0.1}, vc.classify)


def test_scene_default_cells_are_the_config_defaults():
    src = dm.REPO / "src/coaria/backends"
    for scene, mod, cls in (("dig", "genesis_wl.py", "GenesisWLConfig"),
                            ("truck_loading", "genesis_wl.py", "GenesisWLConfig"),
                            ("site", "genesis_site.py", "SiteConfig"),
                            ("fleet", "genesis_fleet.py", "FleetConfig")):
        text = (src / mod).read_text()
        body = text[text.index(f"class {cls}"):]
        d = float(re.search(r"\n    cell: float = ([0-9.]+)", body).group(1))
        assert dm.scene_cell(scene) == d, scene


def test_s4_old_motion_flag_and_report_key_keep_recorded_cells_ok(tmp_path: Path):
    """A run recorded with `--dynamics physical` and the report key `dynamics`
    matches the cell whose argv now says `--motion dynamic`; its id keeps "physical"."""
    cell = next(c for c in dm.cells() if c.id == "cad_backhoe_t0_physical_fast_ego")
    assert cell.motion == "dynamic" and "--motion" in cell.argv
    i = cell.argv.index("--motion")
    old_argv = list(cell.argv[1:i]) + ["--dynamics", "physical"] + list(cell.argv[i + 2:])
    old_argv = ["--rocks" if a == "--grains" else a for a in old_argv]
    run = tmp_path / "a" / "bh"
    run.mkdir(parents=True)
    (run / "ego.mp4").write_bytes(b"")
    rep = {"machine": "cad_backhoe", "material": "crushed_stone", "dynamic_layer": "t0",
           "rock_pool": 0, "quality": "fast", "cameras": ["ego", "side"],
           "dynamics": "physical", "provenance": {"argv": old_argv}}
    (run / "report.json").write_text(json.dumps(rep))
    st = dm.status(tmp_path, vc.classify, lambda _r: {"time": dt.datetime(2026, 12, 18),
                                                       "commit": "abc1234"},
                   lambda c, a: True, [cell])[0]
    assert st.state == "ok", st.reasons
    assert dm.report_motion(rep) == "dynamic"
    assert dm.report_motion({"machine": "cad_backhoe", "motion": "dynamic"}) == "dynamic"
    assert dm.report_motion({"machine": "cad_backhoe"}) == "kinematic"  # scene default
    assert dm.report_motion({"model": "cad_wl"}) == "dynamic"
    with pytest.warns(DeprecationWarning):
        assert cell.dynamics == "dynamic"  # old field name


def _old_style_manifest(tmp_path: Path) -> Path:
    """The real manifest with its motion keys written the pre-0.4.0 way."""
    text = dm.MANIFEST.read_text()
    text = re.sub(r'(?m)^motion = "dynamic"', 'dynamics = "physical"', text)
    text = re.sub(r'(?m)^motion = "kinematic"', 'dynamics = "kinematic"', text)
    text = re.sub(r'(?m)^motion = \["other"\]', 'dynamics = ["other"]', text)
    text = re.sub(r'(?ms)^\[motion\.dynamic\]\n.*?\n\n\[motion\.kinematic\]\n.*?\n\n',
                  '[dynamics.physical]\nlabel = "物理"\nargs = ["--dynamics", "physical"]\n\n'
                  '[dynamics.kinematic]\nlabel = "運動学"\nargs = ["--dynamics", "kinematic"]\n\n',
                  text)
    assert "[motion." not in text and "\nmotion = " not in text
    p = tmp_path / "manifest.toml"
    p.write_text(text)
    return p


def test_s4_old_manifest_keys_give_the_same_cells(tmp_path: Path):
    old = _old_style_manifest(tmp_path)
    with pytest.warns(DeprecationWarning):
        cs = dm.cells(old)
    new = dm.cells()
    assert [c.id for c in cs] == [c.id for c in new]
    assert [c.argv for c in cs] == [c.argv for c in new]
    assert [c.motion for c in cs] == [c.motion for c in new]


def test_s4_old_and_new_manifest_keys_together_raise(tmp_path: Path):
    p = tmp_path / "m.toml"
    p.write_text(dm.MANIFEST.read_text() + "\n[dynamics.physical]\nlabel = \"x\"\nargs = []\n")
    with pytest.raises(ValueError, match="both"):
        dm.load(p)
    q = tmp_path / "q.toml"
    q.write_text(dm.MANIFEST.read_text().replace(
        'motion = "kinematic"\ncell = 0.1', 'motion = "kinematic"\ndynamics = "kinematic"\ncell = 0.1', 1))
    with pytest.raises(ValueError, match="both"):
        dm.load(q)


def test_scene_of_report_prefers_the_scene_key():
    """report["scene"] (written by the run scripts) wins over key presence; runs without it
    (or with an unknown value) keep the old rule."""
    dig = {"model": "cad_wl", "material": "soil"}
    assert dm.scene_of_report(dig) == "dig"
    assert dm.scene_of_report({"machine": "cad_dozer"}) == "site"
    assert dm.scene_of_report({"model": "cad_wl", "truck": {}}) == "truck_loading"
    assert dm.scene_of_report({"models": {"loader": "cad_wl"}}) == "fleet"
    # a dig report that also names its machine stays dig with the key (site without: the
    # key-presence rule of the reports before the scene key)
    both = {**dig, "machine": "cad_wl"}
    assert dm.scene_of_report(both) == "site"
    assert dm.scene_of_report({**both, "scene": "dig"}) == "dig"
    assert dm.scene_of_report({"machine": "cad_wl", "truck": {}, "scene": "truck_loading"}
                              ) == "truck_loading"
    assert dm.scene_of_report({**both, "scene": "nonsense"}) == "site"
    assert dm.scene_of_report({"machine": "cad_dozer", "scene": "nonsense"}) == "site"
    fleet = {"scene": "fleet", "models": {"loader": "cad_wl"}, "machine": "x"}
    assert dm.scene_of_report(fleet) == "fleet"
    assert vc.classify(fleet)[0] == "fleet_cad"


def test_run_scripts_write_the_scene_of_their_manifest_scene():
    """Each scene's script writes `"scene": "<scene>"` into its report.json."""
    m = dm.load()
    assert set(m["scripts"]) == set(dm.REPORT_SCENES)
    for scene, sc in m["scripts"].items():
        text = (dm.REPO / sc["argv"][0]).read_text()
        assert re.findall(r'^    "scene": "(\w+)",', text, re.MULTILINE) == [scene], \
            sc["argv"][0]


def test_status_canonicalises_with_the_cell_scripts_table(tmp_path: Path):
    """A flag renamed in one script only (run_dig --model -> --machine): a run recorded with the
    old spelling and an old report stays ok, as does a new run."""
    from coaria import cli_compat as cc
    cell = next(c for c in dm.cells() if c.id == "cad_wl_t0_fast_ego")
    assert cell.argv[0] == "scripts/run_dig.py" and "--machine" in cell.argv
    assert "--model" not in cell.argv
    assert cc.SCRIPT_RENAMED_FLAGS["run_dig.py"] == {"--model": ("--machine", None)}
    old_argv = ["--model" if a == "--machine" else a for a in cell.argv[1:]]
    runs = (({"model": "cad_wl"}, old_argv),  # recorded before the rename
            ({"machine": "cad_wl", "model": "cad_wl"}, list(cell.argv[1:])))
    for i, (keys, argv) in enumerate(runs):
        root = tmp_path / str(i)
        run = root / "a" / "cad_wl_soil"
        run.mkdir(parents=True)
        (run / "ego.mp4").write_bytes(b"")
        rep = {"scene": "dig", **keys, "material": "soil", "dynamic_layer": "t0",
               "grain_pool_size": 0, "quality": "fast", "cameras": ["ego", "side"],
               "plant": "cad", "provenance": {"argv": argv}}
        (run / "report.json").write_text(json.dumps(rep))
        st = dm.status(root, vc.classify, lambda _r: {"time": dt.datetime(2026, 12, 25),
                                                       "commit": "abc1234"},
                       lambda c, a: True, [cell])[0]
        assert st.state == "ok", (i, st.reasons)
