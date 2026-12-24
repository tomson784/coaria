"""Sensor specs, geodesy, sensor models and the sampler."""
import math
import statistics

import pytest

from coaria.core.contracts import ClockDomain, Stamp
from coaria.core.sensors import Datum, MountPose, Noise, SensorSpec, SensorSuite
from coaria.machine_io.sensors.geodesy import LocalTangentPlane
from coaria.machine_io.sensors.models import LinkState, SensorTaps, quat_from_yaw
from coaria.machine_io.sensors.sampler import SensorSampler

TICK = 10_000_000
DATUM = Datum(35.0, 139.0, 50.0)


NO_NOISE = Noise()


def spec(name, typ, rate=100, latency_ns=0, noise=NO_NOISE, link="rear_body", xyz=(0, 0, 0),
         params=()):
    return SensorSpec(name, typ, f"{name}_link", MountPose(link, xyz), rate, latency_ns, noise,
                      params=params)


def suite(*sensors, seed=0):
    return SensorSuite("t", "0.1", DATUM, seed, tuple(sensors))


def taps(tick, x=0.0, y=0.0, yaw=0.0, v=0.0, w=0.0, front_yaw=None, q=None, epoch=1):
    rear = LinkState((x, y, 0.0), quat_from_yaw(yaw),
                     (v * math.cos(yaw), v * math.sin(yaw), 0.0), (0.0, 0.0, w))
    fy = yaw if front_yaw is None else front_yaw
    hx, hy = x + 1.7 * math.cos(yaw), y + 1.7 * math.sin(yaw)
    front = LinkState((hx, hy, 0.0), quat_from_yaw(fy), rear.lin_vel, (0.0, 0.0, w))
    return SensorTaps(Stamp(tick * TICK, ClockDomain.SIM, epoch),
                      {"rear_body": rear, "front_body": front},
                      q or {"articulation": 0.1, "boom": 0.2, "bucket": -0.3},
                      {"articulation": 0.0, "boom": 0.0, "bucket": 0.0}, v)


def run(sampler, ticks, make=taps, **kw):
    out = []
    for t in range(1, ticks + 1):
        sampler.on_tick(t, make(t, **kw))
        out.extend((t, f) for f in sampler.release(t))
    return out


# ---------------------------------------------------------------------------- geodesy
def test_enu_lla_round_trip_1km():
    ltp = LocalTangentPlane(DATUM)
    for e, n, u in ((1000.0, 0.0, 0.0), (0.0, -1000.0, 5.0), (707.0, 707.0, -3.0)):
        lat, lon, alt = ltp.enu_to_lla(e, n, u)
        back = ltp.lla_to_enu(lat, lon, alt)
        assert max(abs(a - b) for a, b in zip(back, (e, n, u))) < 1e-3
    assert ltp.enu_to_lla(0, 0, 0) == pytest.approx((35.0, 139.0, 50.0), abs=1e-9)
    lat, lon, _ = ltp.enu_to_lla(0.0, 1000.0, 0.0)  # 1 km north: ~0.009 deg latitude
    assert lat - 35.0 == pytest.approx(1000.0 / 110_950, rel=5e-3) and lon == pytest.approx(139)


def test_two_antenna_heading_exact_without_noise():
    s = suite(spec("gr", "gnss", 10, xyz=(-1.5, 0, 3)),
              spec("gf", "gnss", 10, link="front_body", xyz=(1.2, 0, 3)))
    yaw = 0.7
    smp = SensorSampler(s, TICK)
    smp.reset(1)
    fr = run(smp, 10, x=5.0, y=-3.0, yaw=yaw)
    ltp = LocalTangentPlane(DATUM)
    pos = {f.name: ltp.lla_to_enu(*f.payload[:3]) for _, f in fr}
    h = math.atan2(pos["gf"][1] - pos["gr"][1], pos["gf"][0] - pos["gr"][0])
    assert h == pytest.approx(yaw, abs=1e-9)
    assert pos["gr"] == pytest.approx((5.0 - 1.5 * math.cos(yaw), -3.0 - 1.5 * math.sin(yaw),
                                       3.0), abs=1e-6)
    assert fr[0][1].payload[3] == 3.0  # rtk_fixed
    assert len(fr[0][1].payload) == 7 and fr[0][1].encoding == "coaria/gnss-0.1"


# ---------------------------------------------------------------------------- IMU
def test_imu_at_rest_measures_plus_g():
    smp = SensorSampler(suite(spec("imu", "imu", xyz=(0.5, 0.2, 1.0))), TICK)
    smp.reset(1)
    fr = run(smp, 20)
    for _, f in fr:
        assert f.payload[:4] == (0.0, 0.0, 0.0, 0.0)  # no orientation output
        assert f.payload[4:7] == pytest.approx((0, 0, 0))
        assert f.payload[7:10] == pytest.approx((0.0, 0.0, 9.81))


def test_imu_constant_yaw_rate_and_centripetal():
    w, r = 0.3, 2.0
    smp = SensorSampler(suite(spec("imu", "imu", xyz=(r, 0.0, 0.0))), TICK)
    smp.reset(1)
    fr = run(smp, 50, make=lambda t: taps(t, yaw=w * t * TICK / 1e9, w=w))
    for _, f in fr[5:]:
        assert f.payload[6] == pytest.approx(w)
        # mount point on a circle of radius r: centripetal -w^2 r along sensor x
        assert f.payload[7] == pytest.approx(-w * w * r, rel=1e-3)
        assert f.payload[9] == pytest.approx(9.81)


def test_imu_noise_statistics_fixed_seed():
    n = Noise(extra=(("gyro_std", 0.01), ("accel_std", 0.05)))
    smp = SensorSampler(suite(spec("imu", "imu", noise=n), seed=3), TICK)
    smp.reset(1)
    fr = run(smp, 2000)
    gz = [f.payload[6] for _, f in fr]
    az = [f.payload[9] for _, f in fr]
    assert statistics.pstdev(gz) == pytest.approx(0.01, rel=0.1)
    assert statistics.mean(gz) == pytest.approx(0.0, abs=0.002)
    assert statistics.pstdev(az) == pytest.approx(0.05, rel=0.1)
    assert statistics.mean(az) == pytest.approx(9.81, abs=0.01)


# ---------------------------------------------------------------------------- schedule
def test_rates_latency_and_acquisition_stamp():
    s = suite(spec("g", "gnss", 10, latency_ns=100_000_000),
              spec("j", "joint_encoder", 100, params=(("joint", "boom"),)),
              spec("w", "wheel_speed", 50))
    smp = SensorSampler(s, TICK)
    smp.reset(1)
    fr = run(smp, 100)
    by = {}
    for t, f in fr:
        by.setdefault(f.name, []).append((t, f))
    assert len(by["j"]) == 100 and len(by["w"]) == 50
    assert len(by["g"]) == 9  # acquired at ticks 10..100, released 10 ticks later (<= 100)
    for t, f in by["g"]:
        acq = f.stamp.ns // TICK
        assert acq % 10 == 0 and t == acq + 10  # stamp = acquisition, release after latency
    for t, f in by["j"]:
        assert f.stamp.ns == t * TICK and f.payload == (0.2,)
    for t in range(1, 101):
        batch = [f.stamp.ns for tt, f in fr if tt == t]
        assert batch == sorted(batch)


def test_rate_must_divide_100():
    with pytest.raises(ValueError, match="rate_hz must divide"):
        spec("x", "imu", rate=30)


def test_dropout_produces_no_frame_and_is_counted():
    s = suite(spec("j", "joint_encoder", params=(("joint", "boom"),),
                   noise=Noise(dropout_p=0.3)), seed=5)
    smp = SensorSampler(s, TICK)
    smp.reset(1)
    fr = run(smp, 1000)
    h = smp.health["j"]
    assert h["acquired"] == len(fr) and h["acquired"] + h["dropped"] == 1000
    assert 230 < h["dropped"] < 370
    assert all(f.payload != (0.0,) for _, f in fr)  # never zero-filled


def test_outage_window():
    s = suite(spec("g", "gnss", 10, noise=Noise(outages_ns=((200_000_000, 500_000_000),))))
    smp = SensorSampler(s, TICK)
    smp.reset(1)
    fr = run(smp, 100)
    got = {f.stamp.ns // 100_000_000 for _, f in fr}
    assert got == {1, 5, 6, 7, 8, 9, 10}
    assert smp.health["g"]["dropped"] == 3


def test_same_seed_same_stream_epoch_reseeds():
    n = Noise(std=(0.05, 0.05, 0.1))
    s = suite(spec("g", "gnss", 10, noise=n), spec("i", "imu", noise=Noise(
        extra=(("gyro_std", 0.01),))), seed=9)

    def stream(epoch):
        smp = SensorSampler(s, TICK)
        smp.reset(epoch)
        return [f.payload for _, f in run(smp, 50, epoch=epoch)]
    assert stream(1) == stream(1)
    assert stream(1) != stream(2)


def test_encoder_quantum_and_wheel_speed():
    s = suite(spec("j", "joint_encoder", params=(("joint", "articulation"),),
                   noise=Noise(quantum=0.0015)),
              spec("w", "wheel_speed", 50, noise=Noise(scale_error=0.02)))
    smp = SensorSampler(s, TICK)
    smp.reset(1)
    fr = run(smp, 10, v=2.0)
    j = [f.payload[0] for _, f in fr if f.name == "j"]
    w = [f.payload[0] for _, f in fr if f.name == "w"]
    assert all(abs(x / 0.0015 - round(x / 0.0015)) < 1e-9 for x in j)
    assert j[0] == pytest.approx(0.1, abs=0.00075)
    assert w[0] == pytest.approx(2.04)


def test_unsupported_types_counted_no_frames():
    s = suite(spec("strain", "strain", 10), spec("env", "env", 1),
              spec("j", "joint_encoder", params=(("joint", "boom"),)))
    smp = SensorSampler(s, TICK)
    smp.reset(1)
    fr = run(smp, 100)
    assert {f.name for _, f in fr} == {"j"}
    assert smp.health["strain"]["unsupported"] == 10
    assert smp.health["env"]["unsupported"] == 1
    assert s.sensor("strain").encoding == "coaria/unsupported"


def test_spec_validation():
    with pytest.raises(ValueError, match="type"):
        spec("x", "radar")
    with pytest.raises(ValueError, match="encoding"):
        SensorSpec("x", "imu", "f", MountPose("rear_body", (0, 0, 0)), 100, 0, Noise(),
                   encoding="coaria/gnss-0.1")
    with pytest.raises(ValueError, match="joint"):
        spec("x", "joint_encoder")
    with pytest.raises(ValueError, match="dropout"):
        Noise(dropout_p=1.0)
    with pytest.raises(ValueError, match="duplicate"):
        suite(spec("a", "imu"), spec("a", "imu"))
    with pytest.raises(ValueError, match="normalised"):
        MountPose("rear_body", (0, 0, 0), (0, 0, 0, 2))


# ---------------------------------------------------------------------------- review: gaps
def test_imu_rotated_mount_and_orientation_output():
    """Mount rolled +90 deg about x: sensor y = world z, sensor z = world -y."""
    s2 = math.sqrt(0.5)
    sp = SensorSpec("imu", "imu", "imu_link", MountPose("rear_body", (0, 0, 0), (s2, 0, 0, s2)),
                    100, 0, NO_NOISE, params=(("orientation", True),))
    smp = SensorSampler(suite(sp), TICK)
    smp.reset(1)
    w = 0.2
    fr = run(smp, 30, make=lambda t: taps(t, yaw=0.0, w=w))
    for _, f in fr[3:]:
        assert f.payload[:4] == pytest.approx((s2, 0.0, 0.0, s2))  # world <- sensor
        assert f.payload[4:7] == pytest.approx((0.0, w, 0.0), abs=1e-12)
        assert f.payload[7:10] == pytest.approx((0.0, 9.81, 0.0), abs=1e-9)


def _imu_taps(tick, v=(0.0, 0.0, 0.0), q=(0.0, 0.0, 0.0, 1.0), pos=(0.0, 0.0, 0.0)):
    lk = LinkState(pos, q, v, (0.0, 0.0, 0.0))
    return SensorTaps(Stamp(tick * TICK, ClockDomain.SIM, 1), {"rear_body": lk}, {}, {}, 0.0)


def test_imu_pitched_body_at_rest_rotates_gravity():
    """Body pitched by th about y, at rest: specific force (-g sin th, 0, g cos th)."""
    th = 0.3
    smp = SensorSampler(suite(spec("imu", "imu", xyz=(0.5, 0.0, 1.0))), TICK)
    smp.reset(1)
    q = (0.0, math.sin(th / 2), 0.0, math.cos(th / 2))
    for _, f in run(smp, 10, make=lambda t: _imu_taps(t, q=q)):
        assert f.payload[7:10] == pytest.approx((-9.81 * math.sin(th), 0.0,
                                                 9.81 * math.cos(th)), abs=1e-9)


def test_imu_free_fall_and_rate_below_physics():
    """Finite difference over the sample period (not the tick): a 50 Hz IMU under a constant
    world acceleration (2, 0, -9.81) reads (2, 0, 0) from the second sample on. The first
    sample has no previous velocity and reads +g by convention (documented)."""
    a = (2.0, 0.0, -9.81)
    smp = SensorSampler(suite(spec("imu", "imu", rate=50)), TICK)
    smp.reset(1)
    fr = run(smp, 40, make=lambda t: _imu_taps(t, v=tuple(c * t * TICK / 1e9 for c in a)))
    assert fr[0][1].payload[7:10] == pytest.approx((0.0, 0.0, 9.81))
    assert len(fr) == 20
    for _, f in fr[1:]:
        assert f.payload[7:10] == pytest.approx((2.0, 0.0, 0.0), abs=1e-9)


def test_imu_accel_lowpass_spreads_a_contact_impulse():
    """A velocity jump of 0.1 m/s in one tick (a contact impulse) reads 10 m/s^2 for one
    sample per default; accel_lowpass_samples 5 spreads it as 2 m/s^2 over 5 samples."""
    def make(t):
        return _imu_taps(t, v=(0.1 if t >= 10 else 0.0, 0.0, 0.0))
    for n, peak, width in ((1, 10.0, 1), (5, 2.0, 5)):
        smp = SensorSampler(suite(spec("imu", "imu",
                                       params=(("accel_lowpass_samples", n),))), TICK)
        smp.reset(1)
        ax = [f.payload[7] for _, f in run(smp, 30, make=make)]
        assert max(ax) == pytest.approx(peak)
        assert sum(1 for x in ax if x > 1e-9) == width
        assert sum(ax) * TICK / 1e9 == pytest.approx(0.1)  # same velocity change


def test_imu_orientation_noise():
    n = Noise(extra=(("orientation_std", 0.01),))
    sp = SensorSpec("imu", "imu", "imu_link", MountPose("rear_body", (0, 0, 0)), 100, 0, n,
                    params=(("orientation", True),))
    smp = SensorSampler(suite(sp, seed=5), TICK)
    smp.reset(1)
    angles = []
    for _, f in run(smp, 1000):
        q = f.payload[:4]
        assert math.isclose(math.sqrt(sum(c * c for c in q)), 1.0, rel_tol=1e-9)
        angles.append(2.0 * math.atan2(q[0], q[3]))  # roll error (small angle)
    assert statistics.pstdev(angles) == pytest.approx(0.01, rel=0.15)


def test_gnss_bias_random_walk_grows_with_sqrt_time():
    """bias_rw in m / sqrt(s): after T seconds the bias std is bias_rw * sqrt(T)."""
    brw, T = 0.1, 10.0
    ltp = LocalTangentPlane(DATUM)
    finals = []
    for seed in range(60):
        n = Noise(bias_rw=(brw, brw, 0.0))
        smp = SensorSampler(suite(spec("g", "gnss", rate=10, noise=n), seed=seed), TICK)
        smp.reset(1)
        fr = run(smp, int(T * 100))
        lat, lon, alt = fr[-1][1].payload[:3]
        finals.append(ltp.lla_to_enu(lat, lon, alt)[0])
    assert statistics.pstdev(finals) == pytest.approx(brw * math.sqrt(T), rel=0.3)


# ---------------------------------------------------------------------------- GNSS heading /
# velocity (optional types)
HEAD = (("secondary_xyz", (1.5, 0.0, 3.43)),)


def heading_spec(name="gh", noise=NO_NOISE, xyz=(0.4, 0.0, 3.43), params=HEAD, rate=10,
                 latency_ns=100_000_000, quat=(0.0, 0.0, 0.0, 1.0)):
    return SensorSpec(name, "gnss_heading", f"{name}_link", MountPose("rear_body", xyz, quat),
                      rate, latency_ns, noise, params=params)


def pitched_taps(tick, yaw, pitch, x=0.0, y=0.0, epoch=1):
    """rear_body with yaw then pitch (REP-103: + = nose down)."""
    from coaria.machine_io.sensors.models import quat_mul
    q = quat_mul(quat_from_yaw(yaw), (0.0, math.sin(pitch / 2), 0.0, math.cos(pitch / 2)))
    rear = LinkState((x, y, 0.0), q, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    return SensorTaps(Stamp(tick * TICK, ClockDomain.SIM, epoch), {"rear_body": rear},
                      {"articulation": 0.0, "boom": 0.0, "bucket": 0.0},
                      {"articulation": 0.0, "boom": 0.0, "bucket": 0.0}, 0.0)


def test_gnss_heading_exact_without_noise_stamp_and_latency():
    smp = SensorSampler(suite(heading_spec()), TICK)
    smp.reset(1)
    for yaw, pitch in ((0.7, 0.0), (-2.9, 0.05), (3.1, -0.1)):
        fr = run(smp, 30, make=lambda t, yaw=yaw, pitch=pitch: pitched_taps(t, yaw, pitch))
        assert [t for t, _ in fr] == [20, 30]  # acquired at 10, 20 (and 30), released +10
        for released, f in fr:
            assert f.stamp.ns == (released - 10) * TICK  # acquisition stamp
            assert f.encoding == "coaria/gnss-heading-0.1" and f.shape == (4,)
            assert f.payload[0] == pytest.approx(yaw, abs=1e-9)
            assert f.payload[1] == pytest.approx(pitch, abs=1e-9)
            assert f.payload[2:] == (0.0, 0.0)  # no noise -> zero variance
        smp.reset(1)


def test_gnss_heading_noise_matches_reported_variance():
    sig = 0.01
    n = Noise(std=(sig, sig, 2 * sig))
    smp = SensorSampler(suite(heading_spec(noise=n), seed=5), TICK)
    smp.reset(1)
    fr = run(smp, 20_000, make=lambda t: pitched_taps(t, 1.0, 0.0))
    yaws = [f.payload[0] for _, f in fr]
    pitches = [f.payload[1] for _, f in fr]
    want = math.sqrt(2) * sig / 1.1
    assert statistics.pstdev(yaws) == pytest.approx(want, rel=0.1)
    assert statistics.mean(yaws) == pytest.approx(1.0, abs=0.002)
    assert statistics.pstdev(pitches) == pytest.approx(math.sqrt(2) * 2 * sig / 1.1, rel=0.1)
    assert math.sqrt(statistics.mean(f.payload[2] for _, f in fr)) == pytest.approx(want,
                                                                                    rel=0.02)


def test_gnss_heading_wraps_and_dropouts_make_no_frame():
    n = Noise(std=(0.02, 0.02, 0.0), dropout_p=0.3)
    smp = SensorSampler(suite(heading_spec(noise=n, latency_ns=0), seed=2), TICK)
    smp.reset(1)
    fr = run(smp, 2000, make=lambda t: pitched_taps(t, math.pi, 0.0))
    h = smp.health["gh"]
    assert h["acquired"] == len(fr) and h["acquired"] + h["dropped"] == 200
    assert 0.2 < h["dropped"] / 200 < 0.4
    assert all(-math.pi < f.payload[0] <= math.pi for _, f in fr)
    assert any(f.payload[0] < 0 for _, f in fr) and any(f.payload[0] > 0 for _, f in fr)
    err = [math.remainder(f.payload[0] - math.pi, 2 * math.pi) for _, f in fr]
    assert max(abs(e) for e in err) < 0.15


def test_gnss_heading_spec_validation():
    with pytest.raises(ValueError, match="secondary_xyz"):
        heading_spec(params=())
    with pytest.raises(ValueError, match="shorter"):
        heading_spec(params=(("secondary_xyz", (0.45, 0.0, 3.43)),))
    with pytest.raises(ValueError, match="x axis"):  # baseline along y, mount x along x
        heading_spec(params=(("secondary_xyz", (0.4, 1.0, 3.43)),))
    s = heading_spec(params=(("secondary_xyz", (0.4, 1.0, 3.43)),),
                     quat=(0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4)))
    smp = SensorSampler(suite(s), TICK)  # side-by-side antennas: frame yaw = body yaw + 90 deg
    smp.reset(1)
    fr = run(smp, 20, make=lambda t: pitched_taps(t, 0.3, 0.0))
    assert fr[0][1].payload[0] == pytest.approx(0.3 + math.pi / 2, abs=1e-9)


def test_gnss_velocity_is_antenna_velocity_in_enu():
    v, w, yaw = 2.0, 0.4, 0.5
    s = suite(spec("gv", "gnss_velocity", 10, latency_ns=100_000_000, xyz=(-1.6, 0.5, 2.3)))
    smp = SensorSampler(s, TICK)
    smp.reset(1)
    fr = run(smp, 30, make=lambda t: taps(t, yaw=yaw, v=v, w=w))
    assert [t for t, _ in fr] == [20, 30]
    rx = -1.6 * math.cos(yaw) - 0.5 * math.sin(yaw)  # mount offset in the map
    ry = -1.6 * math.sin(yaw) + 0.5 * math.cos(yaw)
    want = (v * math.cos(yaw) - w * ry, v * math.sin(yaw) + w * rx, 0.0)
    for released, f in fr:
        assert f.stamp.ns == (released - 10) * TICK
        assert f.encoding == "coaria/gnss-velocity-0.1" and len(f.payload) == 6
        assert f.payload[:3] == pytest.approx(want, abs=1e-12)
        assert f.payload[3:] == (0.0, 0.0, 0.0)


def test_gnss_velocity_noise_statistics():
    n = Noise(std=(0.03, 0.03, 0.05))
    smp = SensorSampler(suite(spec("gv", "gnss_velocity", 10, noise=n), seed=4), TICK)
    smp.reset(1)
    fr = run(smp, 20_000, v=1.0)
    ve = [f.payload[0] for _, f in fr]
    vu = [f.payload[2] for _, f in fr]
    assert statistics.mean(ve) == pytest.approx(1.0, abs=0.003)
    assert statistics.pstdev(ve) == pytest.approx(0.03, rel=0.1)
    assert statistics.pstdev(vu) == pytest.approx(0.05, rel=0.1)
    assert fr[0][1].payload[3:] == pytest.approx((0.03 ** 2, 0.03 ** 2, 0.05 ** 2))


def test_optional_types_leave_existing_streams_unchanged():
    """Adding gnss_heading / gnss_velocity to a suite changes no frame of the other sensors
    (random streams are seeded per sensor name)."""
    n = Noise(std=(0.02, 0.02, 0.04), dropout_p=0.1)
    base = (spec("g", "gnss", 10, noise=n, latency_ns=100_000_000),
            spec("i", "imu", noise=Noise(extra=(("gyro_std", 0.01),))))
    a = SensorSampler(suite(*base, seed=7), TICK)
    b = SensorSampler(suite(*base, heading_spec(noise=n),
                            spec("gv", "gnss_velocity", 10, noise=n), seed=7), TICK)
    a.reset(3)
    b.reset(3)
    fa = run(a, 300, v=1.0, w=0.1)
    fb = [(t, f) for t, f in run(b, 300, v=1.0, w=0.1) if f.name in ("g", "i")]
    assert fa == fb


def test_gnss_heading_and_velocity_bias_random_walk_grows_with_sqrt_time():
    """bias_rw per antenna (heading, m / sqrt(s)) and per axis (velocity, m/s / sqrt(s)); the
    reported variances stay std-only (bias not included)."""
    brw, T, L = 0.01, 10.0, 1.1
    yaws, vels = [], []
    for seed in range(60):
        n = Noise(bias_rw=(brw, brw, 0.0))
        smp = SensorSampler(suite(heading_spec(noise=n, latency_ns=0),
                                  spec("gv", "gnss_velocity", 10, noise=n), seed=seed), TICK)
        smp.reset(1)
        fr = run(smp, int(T * 100), make=lambda t: pitched_taps(t, 0.0, 0.0))
        last = {f.name: f for _, f in fr}
        assert last["gh"].payload[2:] == (0.0, 0.0) and last["gv"].payload[3:] == (0, 0, 0)
        yaws.append(last["gh"].payload[0])
        vels.append(last["gv"].payload[1])
    # yaw 0: the lateral (north) bias of both antennas moves the heading, /L
    assert statistics.pstdev(yaws) == pytest.approx(math.sqrt(2) * brw * math.sqrt(T) / L,
                                                    rel=0.3)
    assert statistics.pstdev(vels) == pytest.approx(brw * math.sqrt(T), rel=0.3)


def test_gnss_heading_and_velocity_outage_window():
    n = Noise(outages_ns=((200_000_000, 500_000_000),))
    smp = SensorSampler(suite(heading_spec(noise=n, latency_ns=0),
                              spec("gv", "gnss_velocity", 10, noise=n)), TICK)
    smp.reset(1)
    fr = run(smp, 100, make=lambda t: pitched_taps(t, 0.2, 0.0))
    for name in ("gh", "gv"):
        got = {f.stamp.ns // 100_000_000 for _, f in fr if f.name == name}
        assert got == {1, 5, 6, 7, 8, 9, 10}
        assert smp.health[name]["dropped"] == 3


def test_gnss_heading_axis_tolerance_and_param_type():
    heading_spec(params=(("secondary_xyz", (1.5, 0.001, 3.43)),))  # 1 mm lateral over 1.1 m
    with pytest.raises(ValueError, match="x axis"):  # 0.01 rad off
        heading_spec(params=(("secondary_xyz", (1.5, 0.011, 3.43)),))
    with pytest.raises(ValueError, match="a tuple of 3"):
        heading_spec(params=(("secondary_xyz", [1.5, 0.0, 3.43]),))
    with pytest.raises(ValueError, match="secondary_xyz"):
        heading_spec(params=(("secondary_xyz", (True, 0.0, 3.43)),))


# ---------------------------------------------------------------------------- track_speed
def _track_taps(tick, left=0.4, right=0.6, epoch=1):
    import dataclasses
    return dataclasses.replace(taps(tick, v=(left + right) / 2, epoch=epoch),
                               track_surface_speed={"left": left, "right": right})


def test_track_speed_reads_its_side_with_scale_noise_and_quantum():
    s = suite(spec("tl", "track_speed", 50, params=(("side", "left"),),
                   noise=Noise(scale_error=0.05, quantum=0.01)),
              spec("tr", "track_speed", 50, params=(("side", "right"),)))
    assert s.sensor("tl").encoding == "coaria/track-speed-0.1"
    smp = SensorSampler(s, TICK)
    smp.reset(1)
    fr = run(smp, 10, make=_track_taps)
    tl = [f.payload for _, f in fr if f.name == "tl"]
    tr = [f.payload for _, f in fr if f.name == "tr"]
    assert len(tl) == len(tr) == 5
    assert tl[0] == (pytest.approx(0.42),) and tr[0] == (0.6,)
    assert all(f.shape == (1,) for _, f in fr)


def test_track_speed_spec_and_missing_side():
    with pytest.raises(ValueError, match="params.side"):
        spec("t", "track_speed")
    with pytest.raises(ValueError, match="params.side"):
        spec("t", "track_speed", params=(("side", "front"),))
    s = suite(spec("t", "track_speed", params=(("side", "left"),)))
    smp = SensorSampler(s, TICK)
    smp.reset(1)
    with pytest.raises(ValueError, match="track side 'left' not provided"):
        smp.on_tick(1, taps(1))  # a wheel-loader tap has no tracks


def test_taps_default_without_tracks_and_suite_machine_default():
    assert taps(1).track_surface_speed == {}
    assert suite().machine == "wheel_loader"
    with pytest.raises(ValueError, match="machine"):
        SensorSuite("t", "0.1", DATUM, 0, (), machine="")


def test_track_speed_type_leaves_existing_streams_unchanged():
    """Adding a track_speed sensor does not change another sensor's stream (seeded per name)."""
    a = suite(spec("j", "joint_encoder", params=(("joint", "boom"),), noise=Noise(std=(0.01,))))
    b = suite(a.sensors[0], spec("t", "track_speed", params=(("side", "left"),),
                                 noise=Noise(std=(0.1,))))
    out = []
    for s in (a, b):
        smp = SensorSampler(s, TICK)
        smp.reset(3)
        out.append([f.payload for _, f in run(smp, 20, make=_track_taps) if f.name == "j"])
    assert out[0] == out[1]
