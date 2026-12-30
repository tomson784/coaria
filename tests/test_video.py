"""Videos and stills of a run (`coaria.rendering.video`)."""
import pytest

np = pytest.importorskip("numpy")
video = pytest.importorskip("coaria.rendering.video")


def _frames(n, seed):
    rng = np.random.default_rng(seed)
    flat = rng.integers(0, 256, (n, 1, 1, 3), dtype=np.uint8)
    return list(np.broadcast_to(flat, (n, 32, 48, 3)).copy())


def test_tiles():
    a, b, c = (np.full((2, 3, 3), v, np.uint8) for v in (1, 2, 3))
    two, three = video.tile([a, b]), video.tile([a, b, c])
    assert two.shape == (2, 6, 3) and three.shape == (4, 6, 3)
    assert (two[:, :3] == 1).all() and (two[:, 3:] == 2).all()
    assert (three[2:, :3] == 3).all() and (three[2:, 3:] == 0).all()


@pytest.mark.parametrize("views", [1, 2, 3])
def test_videos_and_stills(tmp_path, views):
    imageio = pytest.importorskip("imageio")
    pytest.importorskip("imageio_ffmpeg")
    frames = {f"v{k}": _frames(12, k) for k in range(views)}
    whole = [video.tile(row) if views > 1 else row[0] for row in zip(*frames.values(), strict=True)]
    video.write_videos(tmp_path, "x", frames, 20, {"dig": 3, "dump": 3, "done": 99})
    names = {f"x_{v}.mp4" for v in frames} | {f"frame_{p}.png" for p in ("dig", "dump", "done")}
    assert {p.name for p in tmp_path.iterdir()} == names | ({"x_grid.mp4"} if views > 1 else set())
    for phase, i in (("dig", 3), ("dump", 3), ("done", 11)):  # past the end: the last frame
        np.testing.assert_array_equal(imageio.v2.imread(tmp_path / f"frame_{phase}.png"), whole[i])
    if views > 1:  # the same file as from all tiled frames at once
        imageio.v2.mimsave(tmp_path / "ref.mp4", whole, fps=20, macro_block_size=8)
        assert (tmp_path / "x_grid.mp4").read_bytes() == (tmp_path / "ref.mp4").read_bytes()


def test_the_tiled_frames_are_not_kept(tmp_path, monkeypatch):
    imageio = pytest.importorskip("imageio")
    import gc
    import weakref
    alive, most = [], []

    class Writer:
        def __enter__(self):
            return self

        def __exit__(self, *a):
            pass

        def append_data(self, image):
            alive.append(weakref.ref(image))
            gc.collect()
            most.append(sum(r() is not None for r in alive))

    monkeypatch.setattr(imageio, "mimsave", lambda *a, **k: None)
    monkeypatch.setattr(imageio, "get_writer", lambda *a, **k: Writer())
    video.write_videos(tmp_path, "x", {"a": _frames(20, 0), "b": _frames(20, 1)}, 20, {})
    assert len(most) == 20 and max(most) <= 2
