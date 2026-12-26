"""render_setup.CameraFrames: sync / deferred hand-over of camera images (no Genesis for the
rules; the site test compares against sync rendering and needs Genesis)."""
import pytest

np = pytest.importorskip("numpy")

from coaria.backends.render_setup import CameraFrames


class FakePipe:
    """submit() keeps the image until collect(); cameras named 'depth*' cannot be deferred."""

    def __init__(self):
        self.n = 0
        self.pending = {}

    def _img(self):
        self.n += 1
        return np.full((2, 2, 3), self.n, np.uint8)

    def render(self, name, cam, force_render=False):
        return self._img()

    def submit(self, name, cam, force_render=False):
        if name.startswith("depth"):
            return self._img()
        self.pending[name] = self._img()
        return None

    def collect(self, name, cam):
        return self.pending.pop(name, None)


def _tick(cf, pipe, names, t):
    cf.begin(pipe)
    for n in names:
        cf.render(pipe, n, object(), t)
    cf.end(pipe)


def test_sync_reads_at_once():
    frames, stamps = {}, {}
    cf, pipe = CameraFrames(frames, stamps, "sync"), FakePipe()
    _tick(cf, pipe, ["a"], 10)
    assert stamps == {"a": 10} and frames["a"][0, 0, 0] == 1


def test_deferred_is_one_render_late_with_the_acquisition_stamp():
    frames, stamps = {}, {}
    cf, pipe = CameraFrames(frames, stamps, "deferred"), FakePipe()
    _tick(cf, pipe, ["a", "depth"], 0)  # first render: read at once
    assert stamps == {"a": 0, "depth": 0}
    _tick(cf, pipe, ["a", "depth"], 50)
    assert stamps["a"] == 0 and stamps["depth"] == 50  # depth cannot be deferred
    _tick(cf, pipe, ["a", "depth"], 100)
    assert stamps["a"] == 50
    assert cf.flush(pipe) == 1 and stamps["a"] == 100  # the last frame at flush
    assert cf.flush(pipe) == 0


def test_deferred_discard_drops_the_pending_image(monkeypatch):
    import coaria.backends.deferred_readback as dr
    monkeypatch.setattr(dr, "discard", lambda cam: True)
    frames, stamps = {}, {}
    cf, pipe = CameraFrames(frames, stamps, "deferred"), FakePipe()
    _tick(cf, pipe, ["a"], 0)
    _tick(cf, pipe, ["a"], 50)
    assert cf.discard() == 1 and cf.flush(pipe) == 0 and stamps["a"] == 0


def test_unknown_mode_raises():
    with pytest.raises(ValueError, match="render_mode"):
        CameraFrames({}, {}, "later")


def test_site_deferred_frames_are_the_sync_frames_one_render_late():
    pytest.importorskip("genesis")
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_scenarios import build_scenario

    def run(mode, n=12):
        cfg, pol = build_scenario("cad_backhoe", cameras=("side", "ego"), camera_res=(160, 96),
                                  render_mode=mode, scenery=False, motion="kinematic")
        sim = SiteSimulator(cfg)
        sim._build()  # renders once (acquisition 0)
        st, seq = sim.state(), []
        for _ in range(n):
            sim.send(pol.act(st))
            st = sim.step(cfg.physics_hz // 20)
            seq.append({c: (sim.frames[c].copy(), sim.frame_stamps[c]) for c in cfg.cameras})
        k = sim.flush_render()
        last = {c: (sim.frames[c].copy(), sim.frame_stamps[c]) for c in cfg.cameras}
        return seq, k, last, sim.ground_truth()

    S, ks, _, gs_ = run("sync")
    D, kd, last, gd = run("deferred")
    assert ks == 0 and kd == 2
    for c in S[0]:
        assert D[0][c][1] == 0  # the frame rendered at build
        for i in range(1, len(S)):
            assert np.array_equal(S[i - 1][c][0], D[i][c][0]) and S[i - 1][c][1] == D[i][c][1]
        assert np.array_equal(S[-1][c][0], last[c][0]) and S[-1][c][1] == last[c][1]
    assert gs_.payload_volume == gd.payload_volume  # rendering does not touch the machine


def test_site_deferred_with_viewer_raises():
    pytest.importorskip("genesis")
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_scenarios import build_scenario
    cfg, _ = build_scenario("cad_backhoe", render_mode="deferred", show_viewer=True,
                            motion="kinematic")
    with pytest.raises(ValueError, match="deferred"):
        SiteSimulator(cfg)
