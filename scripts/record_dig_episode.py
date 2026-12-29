"""Record one scripted dig of cad_wl as an episode for a LeRobot dataset (provisional).

The built-in dig motion runs through joint-level commands (`cad_wl_joints/0.1`) at 20 Hz; the
recording holds the joint feedback, the commands and the ego camera
(`coaria.adapters.lerobot.recording`). Convert it with `scripts/lerobot_convert.py`."""
from __future__ import annotations

import argparse
import time
from pathlib import Path

from coaria.adapters.lerobot.recording import EpisodeRecorder
from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
from coaria.cli_compat import add_actuators_option
from coaria.core.contracts import Action, Observation
from coaria.core.machine import MachineCommand
from coaria.machines.package import machine_actuators
from coaria.policies.wheel_loader_dig import DigParams, WheelLoaderDigPolicy

FPS = 20
STEER_GAIN = 2.0  # 1/s: articulation rate per rad of articulation error


def joint_command(act: Action, obs: Observation, schema, spec) -> MachineCommand:
    """The four target values of the scripted motion as joint rates: every wheel at
    v / radius, the articulation at a rate proportional to its error, within the ranges."""
    want = {spec.steer_joint: STEER_GAIN * (act.target_articulation_angle
                                            - obs.machine.values[schema.output_index(
                                                f"{spec.steer_joint}_position")]),
            spec.boom_joint: act.target_boom_velocity,
            spec.bucket_joint: act.target_bucket_velocity,
            **{w: act.target_vehicle_velocity / spec.wheel_radius for w in spec.wheel_joints}}
    values = tuple(min(c.hi, max(c.lo, want[c.name])) for c in schema.inputs)
    return MachineCommand(act.stamp, act.valid_until_ns, act.sequence, schema.id, values, schema)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--out", required=True, help="folder of this episode (new or empty)")
    ap.add_argument("--task", default="dig one bucket of soil from the pile")
    ap.add_argument("--seconds", type=float, default=40.0, help="longest episode")
    ap.add_argument("--res", default="640x360")
    ap.add_argument("--device", default="cpu", choices=("cpu", "gpu"))
    add_actuators_option(ap)
    a = ap.parse_args()
    w, h = (int(v) for v in a.res.split("x"))
    cfg = GenesisWLConfig(model="cad_wl", control_mode="joint", cameras=("ego",),
                          camera_res=(w, h), camera_hz=FPS, render_mode="sync", device=a.device,
                          actuators=a.actuators)
    try:
        be = GenesisWheelLoaderBackend(cfg)
    except ValueError as e:  # e.g. actuators of a joint that the machine does not have
        ap.error(str(e))
    ticks = cfg.physics_hz // FPS
    sp = be.spec
    pol = WheelLoaderDigPolicy(ticks * be.tick_ns, DigParams(
        dig_boom=sp.dig_boom, dump=False,
        approach_distance=cfg.pile_center[0] - cfg.pile_radius + 3.0 - sp.edge_x0))
    be.connect()
    obs = be.reset()
    rec = EpisodeRecorder(Path(a.out), be.schema, machine=cfg.model, fps=FPS, task=a.task,
                          actuators=machine_actuators(cfg.actuators, cfg.model),
                          cameras=("ego",), calibration=be.camera_intrinsics())
    v0, top, t0 = be.terrain.total_volume(), 0.0, time.perf_counter()
    for _ in range(int(a.seconds * FPS)):
        act = pol.act(obs)
        if pol.phase == "done":  # what follows only levels the bucket
            break
        cmd = joint_command(act, obs, be.schema, sp)
        rec.add(obs, cmd)
        be.send_command(cmd)
        obs = be.step(ticks)
        top = max(top, be.ground_truth().payload_volume)
    wall, n = time.perf_counter() - t0, len(rec)
    rec.close(result={"payload_max_m3": top, "payload_end_m3": be.ground_truth().payload_volume,
                      "phases": pol.log, "timeouts": pol.timeouts,
                      "volume_rel_error": abs(be.terrain.total_volume() - v0) / v0})
    be.disconnect()
    print(f"{n} steps, {n / FPS:.1f} s, RTF {n / FPS / wall:.2f}, bucket {top:.2f} m3 -> {a.out}")


if __name__ == "__main__":
    main()
