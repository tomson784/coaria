"""coaria.local_models: the gitignored manifest of local-only machine descriptions.

Everything runs on fake manifests and stand-in files under tmp_path, so public CI needs no real
assets. Stdlib only, except the site-machine part of the ignored-tables test (NumPy) and the
spec test (NumPy, trimesh)."""
import hashlib
import re
import subprocess
from pathlib import Path

import pytest

from coaria import local_models as lm

ROOT = Path(__file__).resolve().parents[1]

# numbers every local wheel loader needs (dummy values, not those of any machine)
PARAMS = ('wheel_radius_m = 0.5\nspawn_height_m = 0.52\nbucket_edge_xz_m = [1.0, -0.5]\n'
          'bucket_lip_xz_m = [1.0, 1.0]\ndig_boom_rad = 0.05\nedge_x0_m = 5.0\n')


def wl_table(name, d, extra="", params=PARAMS):
    """A complete local wheel loader table in directory `d` (str or Path)."""
    d = d.as_posix() if isinstance(d, Path) else d
    return (f'[{name}]\ndir = "{d}"\nxacro = "a.xacro"\nbucket_mesh = "b.stl"\n'
            f'{params}{extra}')


def _write(tmp_path, text, monkeypatch=None):
    p = tmp_path / "local_models.toml"
    p.write_text(text, encoding="utf-8")
    if monkeypatch is not None:
        monkeypatch.setenv(lm.ENV_VAR, str(p))
    return p


def test_no_manifest_means_no_models(monkeypatch, tmp_path):
    monkeypatch.setenv(lm.ENV_VAR, str(tmp_path / "absent.toml"))
    assert lm.load_manifest() == {}
    assert lm.local_model("local_test_a") is None and not lm.available("local_test_a")
    assert lm.local_names() == []


def test_manifest_path_default_and_env(monkeypatch, tmp_path):
    monkeypatch.delenv(lm.ENV_VAR, raising=False)
    assert lm.manifest_path() == ROOT / "configs" / "local" / "local_models.toml"
    assert lm.manifest_path({lm.ENV_VAR: str(tmp_path / "m.toml")}) == tmp_path / "m.toml"


def test_entries_dirs_files_and_params(monkeypatch, tmp_path):
    d = tmp_path / "pkg"
    d.mkdir()
    a = wl_table("local_test_a", "assets/somewhere", "private = true\n")
    _write(tmp_path, f"""
[local_test_b]
dir = "{d.as_posix()}"
xacro = "urdf/a.urdf.xacro"
bucket_mesh = "mesh/b.stl"
kind = "wheel_loader"
wheel_radius_m = 0.7
spawn_height_m = 1
bucket_mesh_offset_m = [-1.5, 0, 0.25]
bucket_edge_xz_m = [1.25, -0.75]
bucket_lip_xz_m = [1, 0.5]
bucket_x_min_m = 0.1
dig_boom_rad = 0.03
edge_x0_m = 4.5
note = "test loader"

{a}""", monkeypatch)
    m = lm.load_manifest()
    assert set(m) == {"local_test_b", "local_test_a"}
    b = m["local_test_b"]
    assert b.available() and b.private and b.kind == "wheel_loader"
    assert b.path("xacro") == d / "urdf" / "a.urdf.xacro" and b.has("bucket_mesh")
    assert set(b.files) == {"xacro", "bucket_mesh"}  # numbers / meta keys are not files
    with pytest.raises(KeyError, match="urdf"):
        b.path("urdf")
    assert b.params == lm.WheelLoaderParams(
        wheel_radius=0.7, spawn_height=1.0, bucket_edge_xz=(1.25, -0.75),
        bucket_lip_xz=(1.0, 0.5), dig_boom=0.03, edge_x0=4.5,
        bucket_mesh_offset=(-1.5, 0.0, 0.25), bucket_x_min=0.1, note="test loader")
    assert lm.local_model("local_test_b") == b
    assert lm.local_model("local_test_a") is None  # listed, directory missing
    assert lm.local_names() == ["local_test_b"]
    w = m["local_test_a"]
    assert w.private and w.dir == ROOT / "assets" / "somewhere"  # relative: repository root
    # defaults of the optional keys
    assert w.params.bucket_mesh_offset == (0.0, 0.0, 0.0) and w.params.bucket_x_min == 0.04
    assert w.params.note == lm.DEFAULT_NOTE


@pytest.mark.parametrize("body,match", [
    ('[local_test_a]\nxacro = "a.xacro"\n', "needs dir"),
    ('[local_test_a]\ndir = "x"\nprivate = "yes"\n', "private must be"),
    (wl_table("local_test_a", "x", "private = false\n"), "every local model is private"),
    (wl_table("local_test_a", "x", 'kind = "excavator"\n'), "kind"),
    ('[local_test_a]\ndir = "x"\nxacro = 3\n', "xacro"),
    ('[local_test_a]\ndir = "x"\nxacro = "/abs/a.xacro"\n', "relative"),
    ('[local_test_a]\ndir = "x"\nxacro = "a.xacro"\n', "needs bucket_mesh"),
    ('local_test_a = "x"\n', "table"),
    ("[local_test_a\n", "invalid TOML"),
    # the numbers
    (wl_table("local_test_a", "x", params=""), ("needs wheel_radius_m, spawn_height_m, "
                                                "bucket_edge_xz_m, bucket_lip_xz_m, "
                                                "dig_boom_rad, edge_x0_m")),
    (wl_table("local_test_a", "x", params=PARAMS.replace("wheel_radius_m = 0.5\n", "")),
     r"needs wheel_radius_m \(see"),
    (wl_table("local_test_a", "x", params=PARAMS.replace("0.5\n", "0\n", 1)),
     "wheel_radius_m must be > 0"),
    (wl_table("local_test_a", "x", params=PARAMS.replace("0.52", "-1")),
     "spawn_height_m must be > 0"),
    (wl_table("local_test_a", "x", params=PARAMS.replace("0.5\n", '"x"\n', 1)),
     "wheel_radius_m must be a finite number"),
    (wl_table("local_test_a", "x", params=PARAMS.replace("0.5\n", "true\n", 1)),
     "wheel_radius_m must be a finite number"),
    (wl_table("local_test_a", "x", params=PARAMS.replace("5.0", "nan")),
     "edge_x0_m must be a finite number"),
    (wl_table("local_test_a", "x", params=PARAMS.replace("5.0", "inf")),
     "edge_x0_m must be a finite number"),
    (wl_table("local_test_a", "x", params=PARAMS.replace("5.0", "-2.0")),
     "edge_x0_m must be > 0"),
    (wl_table("local_test_a", "x", params=PARAMS.replace("[1.0, -0.5]", "[1.0]")),
     "bucket_edge_xz_m must be a list of 2 numbers"),
    (wl_table("local_test_a", "x", params=PARAMS.replace("[1.0, 1.0]", "1.0")),
     "bucket_lip_xz_m must be a list of 2 numbers"),
    (wl_table("local_test_a", "x", 'bucket_mesh_offset_m = [0, "a", 0]\n'),
     "bucket_mesh_offset_m must be a finite number"),
    (wl_table("local_test_a", "x", "bucket_mesh_offset_m = [0, 0]\n"),
     "bucket_mesh_offset_m must be a list of 3 numbers"),
    (wl_table("local_test_a", "x", 'bucket_x_min_m = "0.04"\n'), "bucket_x_min_m must be"),
    (wl_table("local_test_a", "x", params=PARAMS.replace("0.05", "-0.1")),
     r"dig_boom_rad must be in \[0, pi/2\)"),
    (wl_table("local_test_a", "x", params=PARAMS.replace("0.05", "1.6")), "dig_boom_rad"),
    (wl_table("local_test_a", "x", "note = 3\n"), "note must be a string"),
])
def test_bad_manifest_raises(tmp_path, body, match):
    with pytest.raises(ValueError, match=match):
        lm.load_manifest(_write(tmp_path, body))


def test_broken_entries_do_not_break_public_models(monkeypatch, tmp_path):
    """Review fix: a broken entry is dropped with a warning by local_model / available /
    coaria.private_models (strict load still raises); public models never read the manifest."""
    import coaria.private_models as pm
    d = tmp_path / "d"
    d.mkdir()
    p = _write(tmp_path, f'[local_test_a]\ndir = "{d.as_posix()}"\nxacro = "a.xacro"\n'
                         + wl_table("local_test_b", d)
                         + wl_table("local_test_c", d, params=PARAMS.replace("0.52", "0")),
               monkeypatch)
    with pytest.raises(ValueError, match="bucket_mesh"):
        lm.load_manifest(p)
    with pytest.warns(RuntimeWarning, match="bucket_mesh"):
        assert lm.local_model("local_test_a") is None
    with pytest.warns(RuntimeWarning, match="spawn_height_m"):
        assert lm.local_model("local_test_c") is None  # bad number: dropped
    with pytest.warns(RuntimeWarning, match="bucket_mesh"):
        assert lm.available("local_test_b")  # the good entry still counts
    p.write_text("[local_test_a\n", encoding="utf-8")
    with pytest.warns(RuntimeWarning, match="invalid TOML"):
        assert not lm.available("local_test_a")
    assert not pm.is_private("cad_backhoe") and not pm.is_private("cad_wl")  # no manifest read
    pm.check_private_model("cad_backhoe")


def test_package_uris_resolve_without_naming_the_package(tmp_path):
    (tmp_path / "meshes").mkdir()
    (tmp_path / "meshes" / "a.dae").write_text("")
    text = ('<mesh filename="package://some_description/meshes/a.dae"/>'
            '<mesh filename="package://meshes/a.dae"/>'
            '<mesh filename="package://other/meshes/missing.stl"/>')
    out = lm.resolve_package_uris(text, tmp_path)
    assert "package://" not in out
    assert out.count(str(tmp_path / "meshes" / "a.dae")) == 2  # both styles
    assert str(tmp_path / "meshes" / "missing.stl") in out  # unresolved: dir/<rest>


def test_example_manifest_has_placeholders_only():
    ex = ROOT / "configs" / "local_models.example.toml"
    m = lm.load_manifest(ex)  # strict: the placeholders are valid
    assert m and all(n.startswith("local_example") for n in m)
    for e in m.values():
        assert e.private and e.params is not None
        assert "<" in str(e.dir) and not e.available()
        assert all("<" in f for f in e.files.values())


def test_manifest_and_local_assets_are_gitignored():
    gi = (ROOT / ".gitignore").read_text().splitlines()
    assert "configs/local/*" in gi and "assets/*" in gi


def test_table_names():
    for ok in ("local_a", "local_test_b", "local_x1_2"):
        assert lm.is_local_name(ok)
    for bad in ("local_", "local", "Local_a", "local-a", "old_site_machine", "cad_wl", "xlocal_a"):
        assert not lm.is_local_name(bad)


def test_other_tables_are_ignored_with_a_warning(monkeypatch, tmp_path):
    """Tables whose name is not a local model name (for example those of site machines removed
    from the tree) load (strict too) with one warning naming the tables of the user's file
    (each once per file and process), the other entries still count, and site_machine() does
    not know the names."""
    d = tmp_path / "d"
    d.mkdir()
    p = _write(tmp_path, f'[old_site_machine]\ndir = "{d.as_posix()}"\nurdf = "a.urdf"\n'
                         f'tool_mesh = "b.dae"\nprivate = true\n'
                         f'[other_machine]\ndir = "{d.as_posix()}"\n'
                         + wl_table("local_test_a", d), monkeypatch)
    monkeypatch.setattr(lm, "_WARNED_IGNORED", set())
    with pytest.warns(RuntimeWarning, match="not a local model") as rec:
        assert set(lm.load_manifest(p)) == {"local_test_a"}
    assert len(rec) == 1 and "[old_site_machine], [other_machine]" in str(rec[0].message)
    import warnings
    with warnings.catch_warnings():
        warnings.simplefilter("error")  # once per file, name and process
        assert lm.available("local_test_a") and not lm.available("old_site_machine")
    pytest.importorskip("numpy")
    pytest.importorskip("trimesh")
    monkeypatch.setenv(lm.ENV_VAR, str(tmp_path / "absent.toml"))  # wheel_loader reads it
    from coaria.robots import site_machines as sm
    assert not hasattr(sm, "SITE_MACHINES")
    with pytest.raises(KeyError, match="not available"):
        sm.site_machine("old_site_machine")


@pytest.mark.filterwarnings("ignore:invalid value:RuntimeWarning")  # the box has no inner outline
def test_local_spec_is_built_from_the_manifest(monkeypatch, tmp_path):
    """Every number of a local wheel loader spec comes from its manifest table (tracked code
    holds none); a stand-in bucket mesh (a box) under tmp_path."""
    pytest.importorskip("numpy")
    trimesh = pytest.importorskip("trimesh")
    d = tmp_path / "pkg"
    d.mkdir()
    trimesh.creation.box(extents=(1.0, 2.0, 1.0)).export(d / "b.stl")
    _write(tmp_path, wl_table("local_test_a", d, 'bucket_mesh_offset_m = [0.5, 0.0, 0.0]\n'
                              'note = "stand-in"\n'), monkeypatch)
    from coaria.robots import wheel_loader as wl
    specs = wl._local_specs()
    assert set(specs) == {"local_test_a"}
    s = specs["local_test_a"]
    assert (s.wheel_radius, s.spawn_height, s.dig_boom, s.edge_x0) == (0.5, 0.52, 0.05, 5.0)
    assert s.local == "local_test_a" and s.note == "stand-in"
    assert s.bucket.edge_xz == (1.0, -0.5) and s.bucket.lip_xz == (1.0, 1.0)
    # the offset moved the box (x -0.5..0.5) to x 0..1; the envelope keeps x >= 0.04
    assert min(x for x, _ in s.bucket.profile_xz) >= 0.04 - 1e-9
    assert max(x for x, _ in s.bucket.profile_xz) == pytest.approx(1.0)
    monkeypatch.setenv(lm.ENV_VAR, str(tmp_path / "absent.toml"))
    assert wl._local_specs() == {}


def _tracked_text():
    try:
        files = subprocess.run(["git", "ls-files", "-z"], cwd=ROOT, capture_output=True,
                               check=True).stdout.decode().split("\0")
    except (OSError, subprocess.CalledProcessError):
        pytest.skip("not a git checkout")
    for f in files:
        p = ROOT / f
        if f and p.is_file() and not p.is_symlink():
            data = p.read_bytes()
            if b"\0" not in data[:8192]:  # text files only
                yield f, data.decode("utf-8", "ignore").casefold()


# (length, SHA-256 of the casefolded name) of every private wheel-loader name prefix, the private
# description folder and the removed earlier site machines. Only digests are kept, so this file does
# not spell the names out. Real-world model names are not listed here in any form (short names are
# easy to recover from a digest); the owner checks those with an untracked local script.
_FORBIDDEN_DIGESTS = {
    (8, "430c46a7a764aa0488551f145517317ef2b21f43047b4d04bca806b64b2654f0"),
    (14, "58de58c4f9adb6391d332fab01bb2ef4ec5c9b455572b93bd0a20019f0c6acbd"),
    (14, "5f9aad5742340d5ede62983d83734fc2d8d67ccc2164731180b1392ec4a2d502"),
    (12, "3141983ce0fe764fe1b018043541507b2349b2f051110a7735b34e406ffd8051"),
    (19, "9fbd58e6cc267b3b0f9f614b7e34acc89af54b70bd3aa4eff87fa2db63758a36"),
    (5, "3c5a71125c911ade84571f1911c7d80d0bd80b762cfc33e37cfb3572ca92a61e"),
    (5, "fd51b9cfeea58fe62577fd39bb15a99185110bece22aca083a47659f16b53190"),
    (6, "afbef0d027a7e6d2a31dd5c1b2ac9058795ec3d15b99fc1c4c75242ef891a49b"),
}


def test_tracked_files_name_no_private_or_removed_model():
    """OSS hygiene: no tracked file names a private wheel loader, its description folder or a
    removed earlier site machine, in any casing. Every substring of the needle lengths inside each
    [a-z0-9_] token is hashed and compared with the digests above. Unrelated identifiers that
    merely start with legacy_ are fine (they hash differently)."""
    lengths = sorted({n for n, _ in _FORBIDDEN_DIGESTS})
    digests = {d for _, d in _FORBIDDEN_DIGESTS}
    hits = set()
    for f, text in _tracked_text():
        subs = {tok[i:i + n] for tok in set(re.findall(rf"[a-z0-9_]{{{lengths[0]},}}", text))
                for n in lengths for i in range(len(tok) - n + 1)}
        hits |= {(f, s) for s in subs if hashlib.sha256(s.encode()).hexdigest() in digests}
    assert not hits, sorted(hits)
