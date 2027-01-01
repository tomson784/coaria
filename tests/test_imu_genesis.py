"""IMU specific force on Genesis cad_wl (machine I/O sensor suite): the finite
difference of the sensor taps agrees with Genesis' own link acceleration, and the reading at
rest after the post-reset settling is +g. Skipped without Genesis (host, CPU, headless).
Characteristics (reset drop, braking impulses) are documented in docs/machine_io.md, measured
by scripts/measure_imu_accel.py; they are not asserted here."""
import pytest

np = pytest.importorskip("numpy")

def _np(x):
    return np.asarray(x.cpu() if hasattr(x, "cpu") else x, float)


def test_imu_finite_difference_matches_genesis_acceleration():
    gs = pytest.importorskip("genesis")
    if getattr(gs, "_initialized", False) and gs.backend != gs.cpu:
        pytest.skip("Genesis runs on the GPU in this process (one device per process): run this "
                    "file alone")
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    from coaria.machine_io import MachineIoBackend, load_bound
    from coaria.machine_io.sensors.models import cross, quat_conj, rotate

    prof, suite = load_bound("cad_wl_canonical")
    imu = suite.sensor("imu_rear")
    g = GenesisWheelLoaderBackend(GenesisWLConfig(model="cad_wl", device="cpu",
                                                  control_mode="machine",
                                                  pile_center=(100.0, 0.0), cameras=(),
                                                  show_viewer=False, grain_pool=0))
    io = MachineIoBackend(g, prof, suite)
    io.connect()
    try:
        rear = g._taps_setup()["idx"][0]
        obs, prev, seq = io.observe(), None, 0
        rest, diffs, model_az = [], [], []
        for k in range(300):  # 1.5 s at rest, then 1.5 s straight acceleration
            drive = k >= 150
            if k % 5 == 0:
                st = obs.stamp
                io.send_command(prof.raw.command(st, st.ns + 10**8, seq,
                                                 accelerator=0.25 if drive else 0.0,
                                                 direction=1 if drive else 0))
                seq += 1
            obs = io.step(1)
            lk = g.sensor_taps().links["rear_body"]
            r = np.array(rotate(lk.quat_xyzw, imu.mount.xyz))
            v = np.array(lk.lin_vel) + np.array(cross(lk.ang_vel, tuple(r)))
            if prev is not None:
                qi = quat_conj(lk.quat_xyzw)
                f_fd = np.array(rotate(qi, tuple((v - prev) / 0.01 + (0.0, 0.0, 9.81))))
                w = np.array(lk.ang_vel)
                alpha = _np(g.robot.get_links_acc_ang([rear]))[0]
                rm = np.array(lk.pos) + r - _np(g.robot.get_links_pos([rear]))[0]
                a = (_np(g.robot.get_links_acc([rear]))[0] + np.cross(alpha, rm)
                     + np.cross(w, np.cross(w, rm)))
                f_an = np.array(rotate(qi, tuple(a + (0.0, 0.0, 9.81))))
                if 120 <= k < 150:
                    rest.append(f_fd)
                if k >= 160:
                    diffs.append(np.abs(f_fd - f_an).max())
            prev = v
            model_az += [f.payload[9] for f in obs.sensors if f.name == "imu_rear"]
    finally:
        io.disconnect()
    rest = np.array(rest)
    # after ~1 s the suspension has settled: specific force ~ +g (cad_wl, flat, provisional)
    assert np.all(np.abs(rest[:, 2] - 9.81) < 0.3) and np.all(np.abs(rest[:, :2]) < 0.3)
    # differencing over one tick == Genesis' acceleration on a smooth run (measured 0.006)
    assert max(diffs) < 0.1
    assert len(model_az) == 300 and 9.0 < float(np.median(model_az)) < 10.5
