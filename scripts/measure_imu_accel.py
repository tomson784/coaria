"""IMU specific force of the machine I/O sensor suite on Genesis cad_wl (rest, straight, turn,
braking): where the acceleration outliers come from.

  env -u PYTHONPATH PYTHONPATH=src .venv/bin/python scripts/measure_imu_accel.py \
      [--out docs/bench/imu_accel_cad_wl.csv]          # Genesis 1.5, CPU, headless (one run)
  env -u PYTHONPATH PYTHONPATH=src .venv/bin/python scripts/measure_imu_accel.py --plot \
      [--csv docs/bench/imu_accel_cad_wl.csv] [--png docs/images/machine_io_imu_accel.png]

One run on flat ground (`cad_wl_canonical` profile, `cad_wl_basic` suite, `imu_rear` at 100 Hz)
of a fixed RAW command timeline. Logged every physics tick (100 Hz):
- `f*_fd`: the specific force the `ImuModel` computes (finite difference of the mount-point
  velocity from `sensor_taps()` over one tick, minus gravity, in the sensor frame), WITHOUT
  noise or bias;
- `f*_an`: the same quantity from Genesis' own link acceleration (`get_links_acc` /
  `get_links_acc_ang` of the rear link, transported to the mount point): an independent
  reference for the differencing;
- `a*_model`: the published payload (with the suite's provisional noise);
- forward speed of the rear_body frame, wheel surface speed, articulation angle, number of
  wheels whose spin is under the brake-hold threshold, whether any wheel-support box is
  active (always 0 on flat ground).
Every parameter is PROVISIONAL (drive model, suite noise); not machine data. `--plot` reads the
CSV only (no Genesis import).
"""
from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
TICK_NS = 10_000_000
# (end time s, phase, RAW canonical inputs) -- commands at 20 Hz, TTL 0.1 s
TIMELINE = [
    (2.0, "rest", {"accelerator": 0.0, "direction": 0}),
    (5.0, "straight", {"accelerator": 0.25, "direction": 1}),
    (7.0, "steer_in", {"accelerator": 0.1, "direction": 1, "steering": 0.5}),
    (10.0, "turn", {"accelerator": 0.1, "direction": 1}),  # steering is a rate: angle held
    (12.0, "brake", {"accelerator": 0.0, "direction": 1, "service_brake": 1.0}),
]
FIELDS = ["t", "phase", "fx_fd", "fy_fd", "fz_fd", "fx_an", "fy_an", "fz_an", "ax_model",
          "ay_model", "az_model", "v_fwd", "v_wheel", "articulation", "wheels_held",
          "support_active"]


def _np(x):
    return np.asarray(x.cpu() if hasattr(x, "cpu") else x, float)


def phase_at(t: float):
    for end, name, cmd in TIMELINE:
        if t < end:
            return name, cmd
    return TIMELINE[-1][1], TIMELINE[-1][2]


def measure(out: Path) -> None:
    from coaria.backends.genesis_wl import (
        WHEEL_HOLD_OMEGA,
        GenesisWheelLoaderBackend,
        GenesisWLConfig,
    )
    from coaria.machine_io import MachineIoBackend, load_bound
    from coaria.machine_io.sensors.models import cross, quat_conj, rotate

    prof, suite = load_bound("cad_wl_canonical")
    imu = suite.sensor("imu_rear")
    assert imu.rate_hz == 100 and imu.mount.quat_xyzw == (0.0, 0.0, 0.0, 1.0)
    g = GenesisWheelLoaderBackend(GenesisWLConfig(model="cad_wl", device="cpu",
                                                  control_mode="machine",
                                                  pile_center=(100.0, 0.0), cameras=(),
                                                  show_viewer=False, grain_pool=0))
    io = MachineIoBackend(g, prof, suite)
    io.connect()
    rear = g._taps_setup()["idx"][0]
    obs, seq, prev, rows = io.observe(), 0, None, []
    try:
        for k in range(int(TIMELINE[-1][0] * 100)):
            t = obs.stamp.ns / 1e9
            name, cmd = phase_at(t)
            if k % 5 == 0:
                st = obs.stamp
                io.send_command(prof.raw.command(st, st.ns + 10 * TICK_NS, seq, **cmd))
                seq += 1
            obs = io.step(1)
            taps = g.sensor_taps()
            lk = taps.links["rear_body"]
            r = np.array(rotate(lk.quat_xyzw, imu.mount.xyz))
            v = np.array(lk.lin_vel) + np.array(cross(lk.ang_vel, tuple(r)))
            fd = np.zeros(3) if prev is None else (v - prev) / (TICK_NS / 1e9)
            prev = v
            qi = quat_conj(lk.quat_xyzw)
            f_fd = rotate(qi, tuple(fd + (0.0, 0.0, 9.81)))
            # Genesis' classical acceleration of the rear link origin, moved to the mount point
            w = np.array(lk.ang_vel)
            alpha = _np(g.robot.get_links_acc_ang([rear]))[0]
            rm = np.array(lk.pos) + r - _np(g.robot.get_links_pos([rear]))[0]
            a_m = (_np(g.robot.get_links_acc([rear]))[0] + np.cross(alpha, rm)
                   + np.cross(w, np.cross(w, rm)))
            f_an = rotate(qi, tuple(a_m + (0.0, 0.0, 9.81)))
            fr = [f.payload for f in obs.sensors if f.name == "imu_rear"]
            pm = fr[-1][7:10] if fr else (math.nan,) * 3
            x, y, z, ww = lk.quat_xyzw
            yaw = math.atan2(2 * (ww * z + x * y), 1 - 2 * (y * y + z * z))
            om = g._wheel_omega if g._wheel_omega is not None else np.zeros(4)
            rows.append({"t": f"{(k + 1) * TICK_NS / 1e9:.2f}", "phase": name,
                         **{f"f{a}_fd": f"{f_fd[i]:.3f}" for i, a in enumerate("xyz")},
                         **{f"f{a}_an": f"{f_an[i]:.3f}" for i, a in enumerate("xyz")},
                         **{f"a{a}_model": f"{pm[i]:.3f}" for i, a in enumerate("xyz")},
                         "v_fwd": f"{math.cos(yaw) * lk.lin_vel[0] + math.sin(yaw) * lk.lin_vel[1]:.3f}",
                         "v_wheel": f"{taps.wheel_surface_speed:.3f}",
                         "articulation": f"{taps.joint_q['articulation']:.4f}",
                         "wheels_held": int(np.sum(np.abs(om) < WHEEL_HOLD_OMEGA)),
                         "support_active": int(bool(getattr(g, "_patch_active", False)))})
    finally:
        io.disconnect()
    out.parent.mkdir(parents=True, exist_ok=True)
    with open(out, "w", newline="") as fh:
        wr = csv.DictWriter(fh, fieldnames=FIELDS)
        wr.writeheader()
        wr.writerows(rows)
    summarize(rows)


def moving_average(x: np.ndarray, n: int) -> np.ndarray:
    """Mean of the last n samples (the `accel_lowpass_samples` filter), causal."""
    c = np.cumsum(np.insert(x, 0, 0.0))
    out = np.empty_like(x)
    for i in range(len(x)):
        lo = max(0, i + 1 - n)
        out[i] = (c[i + 1] - c[lo]) / (i + 1 - lo)
    return out


def summarize(rows) -> None:
    print("phase      axis  N   median    min      max     (noise-free finite difference)")
    for _, name, _ in TIMELINE:
        m = np.array([r["phase"] == name for r in rows])
        for ax in "xyz":
            col = np.array([float(r[f"f{ax}_fd"]) for r in rows])
            for n in (1, 5, 10):
                y = moving_average(col, n)[m]
                print(f"{name:10s} f{ax}  {n:3d} {np.median(y):7.3f} {y.min():8.3f} "
                      f"{y.max():8.3f}")
        held = np.array([int(r["wheels_held"]) for r in rows])[m]
        sup = np.array([int(r["support_active"]) for r in rows])[m]
        v = np.array([float(r["v_fwd"]) for r in rows])[m]
        print(f"{name:10s} v_fwd {v[0]:.2f} -> {v[-1]:.2f} m/s; ticks with >=1 wheel held "
              f"{int(np.sum(held > 0))}/{m.sum()}; support box active {int(sup.max())}")
    fd = np.array([[float(r[f"f{a}_fd"]) for a in "xyz"] for r in rows])
    an = np.array([[float(r[f"f{a}_an"]) for a in "xyz"] for r in rows])
    calm = np.array([r["phase"] == "straight" for r in rows])
    print(f"finite difference vs Genesis acceleration, straight phase: max |diff| "
          f"{np.abs(fd[calm] - an[calm]).max():.3f} m/s^2")


def plot(csv_path: Path, png: Path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    with open(csv_path, newline="") as fh:
        rows = list(csv.DictReader(fh))
    t = np.array([float(r["t"]) for r in rows])
    blue, orange, ink2 = "#257de0", "#f47230", "#666666"
    fig, axs = plt.subplots(4, 1, figsize=(9.6, 9.0), sharex=True,
                            gridspec_kw={"height_ratios": [2, 2, 2, 1.2]})
    for ax, a, lim in zip(axs[:3], "xyz", ((-46, 8), (-12, 18), (-2, 26)), strict=True):
        y = np.array([float(r[f"f{a}_fd"]) for r in rows])
        ax.plot(t, y, color=blue, lw=0.9, label="per sample (accel_lowpass_samples 1, default)")
        ax.plot(t, moving_average(y, 10), color=orange, lw=1.8,
                label="mean of 10 samples (accel_lowpass_samples 10)")
        lo, hi = y.min(), y.max()
        ax.set_ylim(*lim)
        ax.set_ylabel(f"f{a} [m/s$^2$]")
        ax.text(0.005, 0.04, f"per sample: min {lo:.1f} / max {hi:.1f}",
                transform=ax.transAxes, ha="left", va="bottom", fontsize=9.5, color=ink2)
    axs[0].legend(loc="center left", fontsize=9)
    ax = axs[3]
    ax.plot(t, [float(r["v_fwd"]) for r in rows], color=blue, lw=1.6, label="rear body speed")
    ax.plot(t, [float(r["v_wheel"]) for r in rows], color=orange, lw=1.0, ls="--",
            label="wheel surface speed")
    ax.set_ylabel("[m/s]")
    ax.set_xlabel("sim time [s]  (Genesis 1.5 CPU, cad_wl, flat ground, one run; imu_rear 100 Hz, "
                  "noise-free)")
    ax.legend(loc="upper left", fontsize=9)
    for a in axs:
        for end, name, _ in TIMELINE:
            a.axvline(end, color="#bbbbbb", lw=0.8)
    start = 0.0
    for end, name, _ in TIMELINE:
        axs[0].text((start + end) / 2, 8.6, name, ha="center", va="bottom", fontsize=10,
                    color=ink2, clip_on=False)
        start = end
    fig.tight_layout()
    png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(png, dpi=110)
    print(f"wrote {png}")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", default=str(ROOT / "outputs/imu_accel/imu_accel_cad_wl.csv"))
    ap.add_argument("--plot", action="store_true")
    ap.add_argument("--csv", default=str(ROOT / "docs/bench/imu_accel_cad_wl.csv"))
    ap.add_argument("--png", default=str(ROOT / "docs/images/machine_io_imu_accel.png"))
    args = ap.parse_args()
    if args.plot:
        plot(Path(args.csv), Path(args.png))
    else:
        measure(Path(args.out))


if __name__ == "__main__":
    main()
