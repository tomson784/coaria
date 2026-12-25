"""Step responses of the Genesis wheel loader driven by machine-level commands.

  PYTHONPATH=src .venv/bin/python scripts/measure_machine_response.py \
      --out docs/bench/machine_response_cad_wl.csv

Headless (no cameras), flat ground (the pile is moved away), SIM time: a 100 ms command is sent
every 20 ms and the feedback is logged at each command. Each test
starts from a fresh reset. The responses come from PROVISIONAL drive parameters
(`coaria.machines.wheel_loader`); they are not real-machine data.

Tests: accelerator step (forward, full pedal), service brake from 5 m/s, boom raise / lower,
bucket curl / dump, steering left (standing). Results are deterministic for a given Genesis
version and backend (checked by running twice on CPU).
"""
from __future__ import annotations

import argparse
import csv
from pathlib import Path

import numpy as np

from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
from coaria.backends.mock_machine import MockMachineBackend
from coaria.cli_compat import add_renamed_option, check_renamed
from coaria.core.machine import WHEEL_LOADER_SCHEMA as S

PUBLIC = {"cad_wl"}  # allowlist: local-only descriptions are never published
DT_CMD = 0.02  # s between commands
VALID_NS = 100_000_000
IN = [c.name for c in S.inputs]
OUT = [c.name for c in S.outputs]

ap = argparse.ArgumentParser()
add_renamed_option(ap, "--machine", "--model", default="cad_wl",
                   help="wheel loader (formerly --model)")
ap.add_argument("--device", default="cpu")
ap.add_argument("--out", default="outputs/machine_response/machine_response_cad_wl.csv")
args = ap.parse_args()
check_renamed(ap, args)
if args.machine not in PUBLIC:
    raise SystemExit(f"{args.machine} is not a public model: measure one of {sorted(PUBLIC)}")

be = GenesisWheelLoaderBackend(GenesisWLConfig(model=args.machine, device=args.device,
                                               control_mode="machine", pile_center=(100.0, 0.0),
                                               grain_pool=0))  # T0 only, comparable
be.connect()
rows: list[dict] = []


def run_mock(phases: list[tuple[float, dict]], until=None) -> np.ndarray:
    """Same phases on the point-mass mock (same drive model, no Genesis): (t, vehicle_speed)."""
    m = MockMachineBackend(tick_ns=be.tick_ns, params=be.drive.p)
    m.connect()
    obs = m.observe()
    seq, log, t_last = 0, [], sum(d for d, _ in phases[:-1])
    for k, (dur, inputs) in enumerate(phases):
        for _ in range(round(dur / DT_CMD)):
            seq += 1
            st = obs.stamp
            m.send_command(S.command(st, st.ns + VALID_NS, seq, **inputs))
            obs = m.step(round(DT_CMD * be.cfg.physics_hz))
            fb = S.named(obs.machine.values, outputs=True)
            log.append([obs.stamp.ns / 1e9, fb["vehicle_speed"]])
            if until is not None and k < len(phases) - 1 and until(fb):
                t_last = log[-1][0]
                break
    a = np.asarray(log)
    a[:, 0] -= t_last
    return a


def run_test(name: str, phases: list[tuple[float, dict]], until=None) -> np.ndarray:
    """phases: (duration s, inputs); `until(fb)` may end a phase early. Returns the log
    (t, outputs...) with t = 0 at the start of the last phase."""
    obs = be.reset()
    seq = 0
    log = []
    t = 0.0
    t_last = sum(d for d, _ in phases[:-1])
    for k, (dur, inputs) in enumerate(phases):
        n = round(dur / DT_CMD)
        for _ in range(n):
            seq += 1
            st = obs.stamp
            be.send_command(S.command(st, st.ns + VALID_NS, seq, **inputs))
            obs = be.step(round(DT_CMD * be.cfg.physics_hz))
            t = obs.stamp.ns / 1e9
            fb = S.named(obs.machine.values, outputs=True)
            row = {"test": name, "t": round(t, 3), "phase": k,
                   **{f"in_{c}": v for c, v in S.named(obs.machine.applied_inputs).items()},
                   **{c: round(fb[c], 5) for c in OUT},
                   "command_state": obs.machine.command_state.value}
            rows.append(row)
            log.append([t] + [fb[c] for c in OUT])
            if until is not None and k < len(phases) - 1 and until(fb):
                t_last = t
                break
    a = np.asarray(log)
    a[:, 0] -= t_last
    return a


col = {c: i + 1 for i, c in enumerate(OUT)}


def t_frac(t, y, y0, y1, frac):
    """First time (t >= 0) y reaches y0 + frac (y1 - y0)."""
    target = y0 + frac * (y1 - y0)
    s = np.sign(y1 - y0) or 1.0
    k = np.flatnonzero((t >= 0) & (s * (y - target) >= 0))
    return float(t[k[0]]) if len(k) else float("nan")


summary: list[tuple[str, str, str]] = []

# 1. accelerator step: neutral idle 1 s, then forward + full pedal for 12 s
phases = [(1.0, {"direction": 1.0}), (12.0, {"direction": 1.0, "accelerator": 1.0})]
a = run_test("accelerator_step", phases)
mk = run_mock(phases)
t, v, rpm = a[:, 0], a[:, col["vehicle_speed"]], a[:, col["engine_speed"]]
pre = t < 0
v0, rpm0 = float(v[pre][-1]), float(rpm[pre][-1])
vmax, rpm_end = float(v.max()), float(rpm[-1])
summary += [
    ("accelerator_step", "engine_speed before / after [rpm]", f"{rpm0:.0f} / {rpm_end:.0f}"),
    ("accelerator_step", "engine 63% rise time [s]", f"{t_frac(t, rpm, rpm0, rpm_end, 0.63):.2f}"),
    ("accelerator_step", "creep speed before the pedal [m/s]", f"{v0:.2f}"),
    ("accelerator_step", "speed at 1 / 2 / 5 s [m/s]",
     " / ".join(f"{np.interp(x, t, v):.2f}" for x in (1, 2, 5))),
    ("accelerator_step", "top speed in 12 s [m/s]", f"{vmax:.2f}"),
    ("accelerator_step", "time to 63% / 90% of top speed [s]",
     f"{t_frac(t, v, v0, vmax, 0.63):.2f} / {t_frac(t, v, v0, vmax, 0.9):.2f}"),
    ("accelerator_step", "mean acceleration 0-2 s [m/s2]",
     f"{(np.interp(2.0, t, v) - v0) / 2.0:.2f}"),
    ("accelerator_step", "point-mass mock: speed at 1 / 2 / 5 s, top [m/s]",
     " / ".join(f"{np.interp(x, mk[:, 0], mk[:, 1]):.2f}" for x in (1, 2, 5))
     + f", {mk[:, 1].max():.2f}"),
]

# 2. service brake from 5 m/s (pedal released, forward gear kept: creep against the brake)
phases = [(10.0, {"direction": 1.0, "accelerator": 1.0}),
          (5.0, {"direction": 1.0, "service_brake": 1.0})]
a = run_test("service_brake", phases, until=lambda fb: fb["vehicle_speed"] >= 5.0)
mk = run_mock(phases, until=lambda fb: fb["vehicle_speed"] >= 5.0)
km = np.flatnonzero((mk[:, 0] >= 0) & (np.abs(mk[:, 1]) < 0.05))
t, v = a[:, 0], a[:, col["vehicle_speed"]]
v_b = float(np.interp(0.0, t, v))
k = np.flatnonzero((t >= 0) & (np.abs(v) < 0.05))
t_stop = float(t[k[0]]) if len(k) else float("nan")
x = np.concatenate([[0.0], np.cumsum(0.5 * (v[1:] + v[:-1]) * np.diff(t))])
d_stop = float(np.interp(t_stop, t, x) - np.interp(0.0, t, x))
summary += [
    ("service_brake", "speed at brake [m/s]", f"{v_b:.2f}"),
    ("service_brake", "time to stop (|v| < 0.05) [s]", f"{t_stop:.2f}"),
    ("service_brake", "stopping distance [m]", f"{d_stop:.2f}"),
    ("service_brake", "mean deceleration [m/s2]", f"{v_b / t_stop:.2f}"),
    ("service_brake", "speed 2 s after stop [m/s]",
     f"{np.interp(t_stop + 2.0, t, v):.3f}"),
    ("service_brake", "point-mass mock: speed at brake, time to stop [s]",
     f"{np.interp(0.0, mk[:, 0], mk[:, 1]):.2f}, {mk[km[0], 0] if len(km) else float('nan'):.2f}"),
]


def lever_test(name, channel, lever, out, warm=2.0, hold=3.0, after=1.5, pre=None):
    """Engine at full pedal for `warm` s (with the `pre` inputs, e.g. to raise the boom first),
    lever step for `hold` s, then released."""
    a = run_test(name, [(warm, {"accelerator": 1.0, **(pre or {})}),
                        (hold, {"accelerator": 1.0, channel: lever}),
                        (after, {"accelerator": 1.0})])
    # run_test sets t = 0 at the last phase (release); shift to the lever step
    t = a[:, 0] + hold
    y = a[:, col[out]]
    p = a[:, col["pump_pressure"]]
    rate = np.gradient(y, t)
    on = (t >= 0) & (t < hold)
    r_peak = float(rate[on].max() if lever > 0 else rate[on].min())
    # steady rate: median over the part of the hold where the joint is still moving
    moving = on & (np.abs(rate) > 0.5 * abs(r_peak))
    r_ss = float(np.median(rate[moving])) if moving.any() else 0.0
    k = np.flatnonzero(on & (np.sign(lever) * rate >= 0.63 * abs(r_ss)))
    t63 = float(t[k[0]]) if len(k) else float("nan")
    y0 = float(y[t < 0][-1])
    y_rel = float(np.interp(hold, t, y))
    y_end = float(y[-1])
    summary.extend([
        (name, f"{out} start / at release / end [rad]", f"{y0:.3f} / {y_rel:.3f} / {y_end:.3f}"),
        (name, "steady rate [rad/s]", f"{r_ss:.3f}"),
        (name, "time to 63% of the steady rate [s]", f"{t63:.2f}"),
        (name, "movement after release (spool closing) [rad]", f"{y_end - y_rel:+.4f}"),
        (name, "pump pressure median while moving / max held [bar]",
         f"{np.median(p[moving]):.0f} / {p[on].max():.0f}" if moving.any() else "-"),
    ])


lever_test("boom_raise", "boom_lever", 1.0, "boom_angle")
lever_test("boom_lower", "boom_lever", -1.0, "boom_angle", warm=3.0, pre={"boom_lever": 1.0})
lever_test("bucket_curl", "bucket_lever", 1.0, "bucket_angle")
lever_test("bucket_dump", "bucket_lever", -1.0, "bucket_angle", warm=3.0,
           pre={"boom_lever": 1.0})
lever_test("steering_left", "steering", 1.0, "articulation_angle")

be.disconnect()

out = Path(args.out)
out.parent.mkdir(parents=True, exist_ok=True)
with out.open("w", newline="", encoding="utf-8") as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0]))
    w.writeheader()
    w.writerows(rows)
print(f"machine {args.machine}, device {args.device}, physics {be.cfg.physics_hz} Hz, "
      f"command every {DT_CMD * 1e3:.0f} ms (valid {VALID_NS / 1e6:.0f} ms); {len(rows)} rows -> {out}")
print(f"drive model mass (URDF get_mass, also given to the point-mass mock): {be.drive.p.mass:.1f} kg")
for test, metric, value in summary:
    print(f"{test:18s} {metric:44s} {value}")
