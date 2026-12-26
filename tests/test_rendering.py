"""Render quality presets and the camera sensor model (pure NumPy; no simulator)."""
import pytest

np = pytest.importorskip("numpy")

from coaria.rendering import CameraModel, CameraModelRanges, render_quality
from coaria.rendering.camera_model import make_camera_models
from coaria.rendering.quality import PRESETS, parse_overrides
from coaria.rendering.shading import fractal_noise, terrain_colors


def _img(h=36, w=64, seed=0):
    return np.random.default_rng(seed).integers(0, 256, (h, w, 3), np.uint8)


def test_presets_and_overrides():
    assert set(PRESETS) == {("rasterizer", "fast"), ("rasterizer", "balanced"),
                            ("rasterizer", "camera"), ("raytracer", "camera"),
                            ("nyx", "balanced"), ("nyx", "camera")}
    fast = render_quality("fast")
    assert fast.camera_model is None and fast.supersample == 1 and fast.sun is None
    cam = render_quality("camera")
    assert cam.supersample == 2 and cam.sky_haze and cam.camera_model is not None
    q = render_quality("camera", **parse_overrides("supersample=1, sky_haze=0, camera_model=none"))
    assert q.supersample == 1 and not q.sky_haze and q.camera_model is None
    assert render_quality("fast", **parse_overrides("sun=default")).sun is not None
    with pytest.raises(ValueError):
        render_quality("cinema")
    with pytest.raises(ValueError):
        parse_overrides("fov=90")


def test_fast_is_the_identity():
    m = make_camera_models(render_quality("fast"), ["a"])["a"]
    img = _img()
    assert m.identity and m.process(img) is img


@pytest.mark.parametrize("name", ["balanced", "camera"])
def test_output_size_dtype_and_determinism(name):
    q = render_quality(name)
    k = q.supersample
    img = _img(36 * k, 64 * k)
    depth = np.full((36 * k, 64 * k), 30.0, np.float32)
    outs = []
    for _ in range(2):
        m = make_camera_models(q, ["a"], seed=3)["a"]
        outs.append(m.process(img, depth if m.needs_depth else None))
    assert outs[0].shape == (36, 64, 3) and outs[0].dtype == np.uint8
    assert np.array_equal(outs[0], outs[1])  # same seed -> same image (noise included)


def test_randomized_cameras_differ_but_are_reproducible():
    q = render_quality("balanced", randomize=True)
    a = make_camera_models(q, ["c1", "c2"], seed=5)
    b = make_camera_models(q, ["c1", "c2"], seed=5)
    assert a["c1"].p == b["c1"].p and a["c1"].p != a["c2"].p
    r = CameraModelRanges.mild()
    p = a["c1"].p
    assert r.exposure_ev[0] <= p.exposure_ev <= r.exposure_ev[1]


def test_sky_and_haze_use_depth_only_for_the_picture():
    q = render_quality("camera", **parse_overrides("camera_model=none"))
    m = make_camera_models(q, ["a"])["a"]
    img = np.full((72, 128, 3), 100, np.uint8)
    depth = np.zeros((72, 128), np.float32)  # background (sky) everywhere ...
    depth[36:] = 20.0  # ... except the lower half: ground at 20 m
    out = m.process(img, depth).astype(int)
    sky, ground = out[:10].mean((0, 1)), out[-10:].mean((0, 1))
    assert sky[2] > sky[0]  # blue-ish sky gradient replaces the background
    assert abs(ground - 100).max() < 12  # near ground barely hazed
    far = m.process(img, np.where(depth > 0, 2000.0, 0.0).astype(np.float32)).astype(int)
    assert far[-10:].mean() > out[-10:].mean()  # distant ground fades into the haze


def test_supersample_box_filter_is_exact_on_flat_images():
    m = CameraModel(None, supersample=2)
    out = m.process(np.full((8, 8, 3), 128, np.uint8))
    assert out.shape == (4, 4, 3) and np.all(np.abs(out.astype(int) - 128) <= 1)


def test_terrain_colours_legacy_and_detail():
    rng = np.random.default_rng(0)
    h = np.zeros((40, 30))
    h[10:30, 5:25] = 1.0
    base = np.zeros_like(h)
    noise = rng.normal(0, 1, h.shape)
    rgb = np.array([0.5, 0.4, 0.3])
    col = terrain_colors(h, base, 0.1, rgb, noise=noise, pile_height=2.2)
    # legacy formula (wl_visuals before the presets)
    dh = h - base
    leg = rgb * (0.78 + 0.3 * np.clip(dh / 2.2, 0, 1)[..., None] + 0.04 * noise[..., None])
    a = np.clip(dh / 0.05, 0, 1)[..., None]
    leg = a * leg + (1 - a) * np.array([0.60, 0.57, 0.52])
    assert np.allclose(col, np.clip(leg, 0, 1))
    h2 = h.copy()
    h2[15:18, 10:13] -= 0.3  # dug
    det = terrain_colors(h2, base, 0.1, rgb, noise=noise, pile_height=2.2, detail=True, h0=h,
                         fnoise=fractal_noise(h.shape, rng))
    assert det.shape == col.shape and 0 <= det.min() and det.max() <= 1
    assert det[16, 11].sum() < det[12, 20].sum() + 0.3  # disturbed ground is not brighter


def test_palette_mesh_maps_each_face_to_its_colour_texel():
    import trimesh

    from coaria.backends.raytrace_mirror import SIZE, palette_image, palette_mesh, palette_uv
    img = palette_image()
    assert img.shape == (SIZE, SIZE, 3)
    rgb = np.random.default_rng(0).integers(0, 256, (500, 3)).astype(np.uint8)
    uv = palette_uv(rgb)
    texel = img[(uv[:, 1] * SIZE).astype(int), (uv[:, 0] * SIZE).astype(int)]  # v down
    assert np.abs(texel.astype(int) - rgb).max() <= 2  # 64 levels: half a step is 2.0
    m = trimesh.Trimesh(vertices=[[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0]],
                        faces=[[0, 1, 2], [1, 3, 2]], process=False)
    m.visual.vertex_colors = [[255, 0, 0, 255]] * 3 + [[0, 0, 255, 255]]
    verts, faces, normals, uvs = palette_mesh(m)
    assert verts.shape == (6, 3) and faces.shape == (2, 3) and normals.shape == (6, 3)
    for k in range(2):  # every vertex of face k samples the mean colour of face k
        u, v = uvs[3 * k]
        expect = m.visual.vertex_colors[m.faces[k], :3].astype(float).mean(0)
        assert np.abs(img[int(v * SIZE), int(u * SIZE)] - expect).max() <= 2.5


def test_raytracer_fails_clearly_without_luisa_or_optix():
    pytest.importorskip("genesis")  # scene_renderer sets up the Genesis GL tracking first
    from coaria.backends.render_setup import raytracer_available, scene_renderer
    if raytracer_available():
        pytest.skip("LuisaRender and OptiX are available here")
    with pytest.raises(RuntimeError, match="LuisaRender"):
        scene_renderer(render_quality("camera", renderer="raytracer"))
