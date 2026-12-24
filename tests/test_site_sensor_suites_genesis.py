"""Site machine sensor suites on the PHYSICAL machines in Genesis, direct path
(`SensorSuiteBackend` around `SiteJointBackend`, no ROS): cad_backhoe, cad_dozer, cad_truck.

- every GNSS fix within 5 sigma of the true antenna point at its acquisition stamp, encoders
  within half a quantum of the joint, track / wheel speeds and the IMU yaw rate within noise of
  the taps (`run_and_check` of tests/test_site_sensor_suites.py);
- the taps against Genesis itself: link positions / orientations / velocities of the simulated
  links of the same name (crawler work links; the truck's `bed`, tipped, whose frame is the CAD
  `bed` frame by construction, `TippingBed`) and the chassis; joint values against the
  simulated dofs;
- IMU at standstill: specific force z = g * cos(tilt of the base link) (taps, same stamps).

Needs Genesis and assets/models (public CAD models); minutes on the CPU. Runs on the host .venv
(Genesis CPU) and in coaria:ros2-mio (scripts/ros2_machine_io.sh test-genesis
tests/test_site_sensor_suites_genesis.py). Measured values are printed. The taps are the
privileged evaluation reference here."""
import time

import pytest

np = pytest.importorskip("numpy")

pytest.importorskip("yaml")
pytest.importorskip("trimesh")
pytest.importorskip("genesis")

from test_site_sensor_suites import _backend, drive_values, run_and_check

from coaria.backends.site_joint import JOINT_SITE_MACHINES
from coaria.core.machine import MachineCommand
from coaria.machine_io import SensorSuiteBackend, find_suite, load_suite
from coaria.machines.site_machine_io import SITE_LOGICAL_JOINTS, SITE_LOGICAL_LINKS
from coaria.robots.cad_models import CAD_MODELS

pytestmark = pytest.mark.skipif(
    not all(CAD_MODELS[m].available() for m in JOINT_SITE_MACHINES),
    reason="assets/models (cad_backhoe, cad_dozer, cad_truck) not present")


def _np(x):
    from coaria.backends.genesis_wl import _np as f
    return f(x).astype(float)


def _compare_with_genesis(inner):
    """Max |taps - Genesis| of link origin positions / velocities (links the simulated entity
    has by the same name) and of the joint values."""
    sim, ph = inner.sim, inner.sim._phys
    e = ph.entity
    taps = inner.sensor_taps()
    from coaria.machine_io.sensors.models import rotate
    out = {"pos": 0.0, "rot": 0.0, "vel": 0.0, "ang": 0.0, "q": 0.0, "links": []}
    names = {lk.name for lk in e.links}
    for urdf in SITE_LOGICAL_LINKS[sim.cfg.machine]:
        if urdf == "base_link":
            p, v, w = _np(e.get_pos()), _np(e.get_vel()), _np(e.get_ang())
            qw = _np(e.get_quat())
        elif urdf in names:  # crawler work links; the truck's `bed` (TippingBed: CAD frame)
            i = [e.get_link(urdf).idx_local]
            p = _np(e.get_links_pos(i))[0]
            v = _np(e.get_links_vel(i))[0]
            w = _np(e.get_links_ang(i))[0]
            qw = _np(e.get_links_quat(i))[0]
        else:
            continue
        lk = taps.links[urdf]
        out["links"].append(urdf)
        # orientation: max |difference| of the rotated unit axes (rotation matrix entries)
        qx = (qw[1], qw[2], qw[3], qw[0])
        for ax in ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)):
            d = np.subtract(rotate(lk.quat_xyzw, ax), rotate(qx, ax))
            out["rot"] = max(out["rot"], float(np.abs(d).max()))
        out["pos"] = max(out["pos"], float(np.abs(np.subtract(lk.pos, p)).max()))
        out["vel"] = max(out["vel"], float(np.abs(np.subtract(lk.lin_vel, v)).max()))
        out["ang"] = max(out["ang"], float(np.abs(np.subtract(lk.ang_vel, w)).max()))
    if sim._crawler:
        qs = _np(e.get_dofs_position(ph.jdof))
        for j in SITE_LOGICAL_JOINTS[sim.cfg.machine]:
            out["q"] = max(out["q"], abs(taps.joint_q[j] - qs[ph.driven.index(j)]))
    else:
        out["q"] = abs(taps.joint_q["bed_joint"] - ph.bed_q())
    return out


@pytest.mark.parametrize("machine", JOINT_SITE_MACHINES)
def test_physical_suite_tracks_the_taps_and_genesis(machine, tmp_path):
    inner = _backend(machine, tmp_path, "dynamic")
    t0 = time.perf_counter()
    be, truth, worst = run_and_check(inner, machine, ticks=200)
    wall = time.perf_counter() - t0
    if machine == "cad_truck":  # tip the bed (rate command at its lower limit) for 1 s
        S = be.schema
        tip = tuple(c.lo if c.name == "bed_joint" else 0.0 for c in S.inputs)
        for k in range(100):
            st = be.observe().stamp
            be.send_command(MachineCommand(st, st.ns + 100_000_000, 1000 + k, S.id, tip, S))
            be.step(1)
        q_bed = inner.sensor_taps().joint_q["bed_joint"]
        print(f"cad_truck physical: bed tipped to {q_bed:.3f} rad")
        assert q_bed < -0.1
    cmp = _compare_with_genesis(inner)
    n = 200
    t1 = time.perf_counter()
    for _ in range(n):
        inner.sensor_taps()
    taps_ms = (time.perf_counter() - t1) / n * 1e3
    print(f"\n{machine} physical: connect+200 ticks {wall:.1f} s; worst |err| {worst}; "
          f"taps vs Genesis {cmp}; sensor_taps() {taps_ms:.2f} ms/call")
    p0, p1 = truth[min(truth)].links["base_link"].pos, truth[max(truth)].links["base_link"].pos
    moved = float(np.hypot(p1[0] - p0[0], p1[1] - p0[1]))
    print(f"{machine} physical: base moved {moved:.3f} m in 2 s")
    assert moved > 0.1  # it moved (tracks / wheels slip; the tool may push soil)
    # analytic link twists = the simulated links (float32 state; joint PD in motion)
    assert cmp["pos"] < 1e-3 and cmp["q"] < 1e-4 and cmp["rot"] < 1e-4
    if machine == "cad_truck":
        assert cmp["links"] == ["base_link", "bed"]  # the bed link against Genesis (tipped)
    assert cmp["vel"] < 0.02 and cmp["ang"] < 0.02
    # standstill (command expired): the base IMU's specific force z = g * cos(tilt) with the
    # tilt of the base link at the same acquisition stamps (taps, evaluation only); the backhoe
    # stands pitched (about -11.5 deg after the drive), so 9.81 alone would not do
    from coaria.machine_io.sensors.models import G_WORLD, rotate
    S = be.schema
    st = be.observe().stamp
    be.send_command(MachineCommand(st, st.ns + 10_000_000, 10_000, S.id,
                                   S.fallback_inputs(), S))
    taps, imu = {}, []

    def window():
        """The last 20 base-IMU samples: (mean specific force z, g cos(tilt), tilts, speeds)."""
        last = imu[-20:]
        up_z, tilt, speed = [], [], []
        for f in last:
            lk = taps[f.stamp.ns].links["base_link"]
            q = lk.quat_xyzw
            uz = rotate((-q[0], -q[1], -q[2], q[3]), (0.0, 0.0, 1.0))[2]  # world up, base frame
            up_z.append(uz)
            tilt.append(np.degrees(np.arccos(min(1.0, uz))))
            speed.append(float(np.linalg.norm(lk.lin_vel)))
        return (float(np.mean([f.payload[9] for f in last])),
                -G_WORLD[2] * float(np.mean(up_z)), tilt, speed)

    # wait for rest, at most 400 ticks: a support plate drops at once when the terrain under
    # the track changes (track_plate_poses), and a machine standing on the pile toe after the
    # drive can rock again after settling (cad_backhoe20 at about tick 128)
    for k in range(400):
        obs = be.step(1)
        taps[obs.stamp.ns] = inner.sensor_taps()
        imu += [f for f in obs.sensors if f.name.startswith("imu_")
                and be.suite.sensor(f.name).mount.link == "base_link"]
        if k >= 149 and k % 50 == 49 and max(window()[3]) < 0.05:
            break
    fz, want, tilt, speed = window()
    print(f"{machine} physical: base IMU specific force z at rest {fz:.3f} m/s^2, "
          f"g*cos(tilt) {want:.3f} (tilt {np.mean(tilt):.2f} deg), base |v| max "
          f"{max(speed):.4f} m/s after {k + 1} ticks")
    # accel noise 0.03 m/s^2 per sample (20 averaged), bias random walk; residual motion small
    assert fz == pytest.approx(want, abs=0.05)
    assert max(speed) < 0.05
    be.disconnect()


def test_physical_reset_restarts_the_suite(tmp_path):
    inner = _backend("cad_dozer", tmp_path, "dynamic")
    be = SensorSuiteBackend(inner, load_suite(find_suite("cad_dozer_basic/0.1")))
    be.connect()
    S = be.schema
    st = be.observe().stamp
    be.send_command(MachineCommand(st, st.ns + 500_000_000, 0, S.id, drive_values(S), S))
    a = be.step(30)
    e0 = a.stamp.epoch
    obs = be.reset()
    assert obs.stamp.epoch == e0 + 1 and obs.stamp.ns == 0 and obs.sensors == ()
    b = be.step(30)
    assert all(f.stamp.epoch == e0 + 1 for f in b.sensors)
    assert be.sensor_health()["imu_base"]["acquired"] == 30
