"""How a machine digs or pushes with the T0 terrain force: one built-in demo motion, dynamic
motion model, no cameras, summarised in a JSON file and a CSV file with one row per phase.

  PYTHONPATH=src .venv/bin/python scripts/measure_dig_work.py --case cad_backhoe \
      --out outputs/dig_work/cad_backhoe.json

Cases: the demos of run_dig.py (cad_wl), run_site.py (cad_backhoe, cad_backhoe20, cad_dozer) and
run_fleet.py (fleet: its backhoe and wheel loader are recorded). A run ends when the motion is
done, at the latest after --seconds.

Per machine ("tools"), from a reading after every physics tick:
- cycles: largest T0 payload, payload at the start of the carrying phase (a blade has none),
  grains in the bucket; volume cut and pushed, summed over the ticks, so soil that slides back
  counts again.
- travel_m: distance in the commanded direction while a speed is commanded, of the ramped demand,
  the wheels / rollers (mean spin x radius) and the base. standing_slide_m: largest distance of
  the base from where a zero demand began (coasting to a stop is in it).
- stall_s: time in which the base or a joint moves at less than STALL_RATIO of its demand for at
  least STALL_HOLD s; a joint within AT_STOP rad of its stop does not count.
- joints, drive_limit_ticks: torques, and the ticks with a joint / any wheel or roller at its limit.
  torque_unread_ticks: ticks without a torque reading, which these counts miss (Genesis gives none
  right after a site machine's grain pool has moved a grain).
- force_N: force of the terrain model and its parts, "applied" what reached the machine; mean over
  the ticks in which it acts. clamp_ticks: ticks in which the limit of the applied force acts.
raised_m3: ground above its start height at the end. "not_readable" names what the simulators do
not show. Only "timing" depends on the wall clock; it leaves the readings out. Soil values are
uncalibrated, actuator limits provisional.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import tempfile
import time
from collections.abc import Callable
from dataclasses import dataclass, field
from itertools import pairwise
from pathlib import Path
from typing import Any

import dev_golden as dg  # scripts/: dig policy of cad_wl, array hash

CASES = {  # default material, longest run (s)
    "cad_wl": ("soil", 40.0), "cad_backhoe": ("crushed_stone", 180.0),
    "cad_backhoe20": ("crushed_stone", 180.0), "cad_dozer": ("crushed_stone", 180.0),
    "fleet": ("crushed_stone", 150.0)}
DT, TICKS = 0.01, 5  # s, physics tick of every scene; ticks per control period
STALL_RATIO, STALL_HOLD, AT_STOP = 0.1, 0.2, 0.02
STALL_MIN_SPEED, STALL_MIN_RATE = 0.1, 0.05  # m/s, rad/s: smaller demands are not judged
AFTER = ("home", "park", "done")  # phases after the last cycle
CARRY = ("reverse", "reverse_turn", "swing_dump")  # phases that start with the load in the bucket
PARTS = {"cut": "force_cut", "passive": "force_passive", "weight": "force_weight",
         "total": "force"}  # name -> StepReport field
NOT_READABLE = [
    "true digging depth of the edge (the terrain reports the height cut in one tick)",
    "soil carried in front of a blade",
    "resisting and weight parts of the applied force (only their sum)",
    "fleet: grains in each bucket (the pool sums them over both tools)"]


# ---------------------------------------------------------------- pure functions
def stall_ticks(ref, act, min_ref: float) -> list[bool]:
    """Ticks that belong to a stall: demand |ref| >= min_ref, movement in its direction below
    STALL_RATIO of it, for at least STALL_HOLD s in a row."""
    slow = [abs(r) >= min_ref and a * math.copysign(1.0, r) < STALL_RATIO * abs(r)
            for r, a in zip(ref, act, strict=True)]
    return [s and (b - a) * DT >= STALL_HOLD - 1e-9
            for a, b in segments(slow) for s in slow[a:b]]


def standing_slide(ref, x, y) -> float:
    """Largest distance from the place where a stretch of zero speed demand began."""
    still = [abs(r) <= 1e-6 for r in ref]
    return max((math.hypot(x[k] - x[a], y[k] - y[a])
                for a, b in segments(still) if still[a] for k in range(a, b)), default=0.0)


def segments(keys) -> list[tuple[int, int]]:
    """[start, end) of every stretch of equal keys."""
    keys = list(keys)
    cuts = [0, *(k for k in range(1, len(keys)) if keys[k] != keys[k - 1]), len(keys)]
    return list(pairwise(cuts)) if keys else []


def mean_max(values, eps: float = 1.0) -> dict:
    """Mean over the values above eps and their number, maximum of all values."""
    on = [v for v in values if v > eps]
    return {"mean": sum(on) / len(on) if on else 0.0, "max": max(values), "ticks": len(on)}


def travel(rows) -> dict:
    """Distances in the commanded direction over the rows with a speed demand."""
    on = [(math.copysign(DT, r["v_ref"]), r) for r in rows if abs(r["v_ref"]) > 1e-6]
    return {n: sum(s * r[k] for s, r in on)
            for n, k in (("demand", "v_ref"), ("drive", "v_drive"), ("base", "v"))}


def tilt(rows) -> dict:
    return {f"{k}_max_deg": math.degrees(max(abs(r[k]) for r in rows)) for k in ("pitch", "roll")}


def phase_row(rows) -> dict:
    """One line of the phase table: the rows of one visit of a phase."""
    a, F = rows[0], mean_max([r["total"] for r in rows])
    return {"cycle": a["cycle"], "phase": a["phase"], "t0": a["t"], "duration_s": len(rows) * DT,
            **{f"travel_{k}_m": v for k, v in travel(rows).items()},
            "payload_end_m3": rows[-1]["payload"], "cut_m3": sum(r["cut_m3"] for r in rows),
            "force_mean_N": F["mean"], "force_max_N": F["max"],
            **tilt(rows), "stall_s": sum(r["stall"] for r in rows) * DT,
            "clamp_ticks": sum(r["clamp"] for r in rows),
            "drive_limit_ticks": sum(r["drive_limit"] for r in rows),
            "joint_limit_ticks": sum(any(r["at_limit"]) for r in rows)}


def cycle_row(rows) -> dict:
    """Load of one dig cycle / push pass."""
    return {"cycle": rows[0]["cycle"], "payload_max_m3": max(r["payload"] for r in rows),
            "payload_carried_m3": next((r["payload"] for r in rows if r["phase"] in CARRY), None),
            "grains_max_m3": max((r["grains"] for r in rows if r["grains"] is not None),
                                 default=None),
            **{k: sum(r[k] for r in rows) for k in ("cut_m3", "pushed_m3")}}


def summarise(rows, joints: list[dict]) -> dict:
    """Results of one machine from its rows (one per tick). joints: name, limit_Nm, lo, hi."""
    col = lambda k: [r[k] for r in rows]
    for r, s in zip(rows, stall_ticks(col("v_ref"), col("v"), STALL_MIN_SPEED), strict=True):
        r["stall"] = s
    work, out = [r for r in rows if r["phase"] not in AFTER], {}
    for j, info in enumerate(joints):
        free = [r["dq_ref"][j] if info["lo"] + AT_STOP < r["q"][j] < info["hi"] - AT_STOP else 0.0
                for r in rows]
        out[info["name"]] = {
            "limit_Nm": info["limit_Nm"], "max_Nm": max(abs(r["tau"][j]) for r in rows),
            "ticks_at_limit": sum(r["at_limit"][j] for r in rows),
            "stall_s": sum(stall_ticks(free, [r["dq"][j] for r in rows], STALL_MIN_RATE)) * DT}
    return {"finished": rows[-1]["phase"] == "done", "ticks": len(rows),
            "cycles": [cycle_row(work[a:b]) for a, b in segments(r["cycle"] for r in work)],
            "travel_m": travel(rows), "stall_s": sum(col("stall")) * DT,
            "standing_slide_m": standing_slide(col("v_ref"), col("x"), col("y")),
            "joints": out, "drive_limit_ticks": sum(col("drive_limit")),
            "torque_unread_ticks": len(rows) - sum(col("torque_read")),
            "force_N": {p: mean_max(col(p)) for p in (*PARTS, "applied")},
            "clamp_ticks": sum(col("clamp")), **tilt(rows),
            "phases": [phase_row(rows[a:b])
                       for a, b in segments((r["cycle"], r["phase"]) for r in rows)]}


# ---------------------------------------------------------------- reading one machine
@dataclass
class Tool:
    """Reads one digging machine after a physics tick."""
    policy: Any
    entity: Any
    base_T: Callable
    last: Callable  # the StepReport of the tick
    joints: list[dict]
    joint_dofs: list
    drive_dofs: list  # wheels / rollers
    radius: float
    # StepReport -> v_ref, dq_ref, tau, at_limit, drive_limit, torque_read, payload, grains,
    # applied, clamp
    extra: Callable
    rows: list[dict] = field(default_factory=list)

    def read(self, t: float) -> None:
        import numpy as np
        e, T, rep, pol = self.entity, self.base_T(), self.last(), self.policy
        get = lambda f, dofs: np.asarray(dg._np(f(dofs)), float)
        self.rows.append({
            "t": round(t, 3), "phase": pol.phase,
            "cycle": next((getattr(pol, n) for n in ("cycle", "pass_k", "k") if hasattr(pol, n)),
                          0),
            "x": float(T[0, 3]), "y": float(T[1, 3]),
            "pitch": math.asin(max(-1.0, min(1.0, float(T[2, 0])))),
            "roll": math.atan2(float(T[2, 1]), float(T[2, 2])),
            "v": float(dg._np(e.get_vel()) @ T[:3, 0]),
            "v_drive": float(get(e.get_dofs_velocity, self.drive_dofs).mean()) * self.radius,
            "q": get(e.get_dofs_position, self.joint_dofs).tolist(),
            "dq": get(e.get_dofs_velocity, self.joint_dofs).tolist(),
            "cut_m3": float(rep.cut_volume), "pushed_m3": float(rep.pushed),
            **{k: float(np.linalg.norm(getattr(rep, f))) for k, f in PARTS.items()},
            **self.extra(rep)})


def at_limit(body, drive: str) -> Callable:
    """Joints and drive at their limit in this tick, from the running counts of a machine."""
    count = lambda: [*map(int, body.sat_ticks), getattr(body, drive), body.ticks]
    last = [count()]

    def rise() -> dict:
        now = count()
        up, last[0] = [n > k for n, k in zip(now, last[0], strict=True)], now
        return {"at_limit": up[:-2], "drive_limit": up[-2], "torque_read": up[-1]}
    return rise


def crawler_tool(unit, policy, payload, grains) -> Tool:
    from coaria.backends.site_physical import GRAVITY
    ph = unit.phys
    clamp = ph.p.reaction_clamp_w * ph.mass * GRAVITY
    joints = [{"name": r, "limit_Nm": float(lim), "lo": unit.kin.limits(j)[0],
               "hi": unit.kin.limits(j)[1]}
              for r, j, lim in zip(ph.roles, ph.driven, ph.tau_lim, strict=True)]
    limits = at_limit(ph, "roller_sat_ticks")
    return Tool(policy, ph.entity, unit.base_T, lambda: unit.last, joints, ph.jdof, ph.rdof,
                ph.p.roller_radius, lambda rep: {
                    **limits(), "tau": ph.tau_last.tolist(), "v_ref": float(unit.v_ref),
                    "dq_ref": ph.rate_last.tolist(),
                    "payload": float(payload()), "grains": grains(),
                    "applied": float(ph.reaction_last),
                    "clamp": (bool(ph.reaction_last >= (1 - 1e-9) * clamp)
                              if unit.cfg.resistance == "simple" else ph.resist_clamped)})


def loader_tool(unit, policy, last, limits, action, host) -> Tool:
    """action(): the Action in force; host(rep): the other values of `Tool.extra`."""
    c, d = unit.cfg, unit.d
    joints = [{"name": n, "limit_Nm": float(lim), "lo": float(lo), "hi": float(hi)}
              for n, lim, lo, hi in zip(("steer", "boom", "bucket"), limits, d.arm_lo, d.arm_hi,
                                        strict=True)]

    def extra(rep) -> dict:  # the articulation takes an angle, not a rate: no stall time
        a = action()
        return {"dq_ref": [0.0, max(-c.boom_rate, min(c.boom_rate, a.target_boom_velocity)),
                           max(-c.bucket_rate, min(c.bucket_rate, a.target_bucket_velocity))],
                **host(rep)}
    return Tool(policy, unit.entity, unit.base_T, last, joints, d.arm_dofs, d.wheel_dofs,
                unit.spec.wheel_radius, extra)


# ---------------------------------------------------------------- scenes
def open_scene(case: str, common: dict):
    """(host, tools by name, control(): one policy step, step(ticks), finished())."""
    if case == "fleet":
        from coaria.backends.genesis_fleet import FleetConfig, FleetSimulator
        sim = FleetSimulator(FleetConfig(plant="cad", **common))
        ld = sim.loader
        clamp = ld.p.reaction_clamp_w * ld.mass * 9.81
        limits = at_limit(ld, "wheel_sat_ticks")

        def host(rep):  # the running maximum, cleared every tick, is the force of the tick
            n, ld.reaction_max = float(ld.reaction_max), 0.0
            return {**limits(), "tau": ld.tau_max.tolist(),  # the largest so far
                    "v_ref": float(ld.targets_log[0]), "grains": None, "applied": n,
                    "payload": float(ld.slot.payload_volume), "clamp": n >= (1 - 1e-9) * clamp}
        tools = {"excavator": crawler_tool(sim.exc, sim.exc_policy,
                                           lambda: sim.exc_slot.payload_volume, lambda: None),
                 "loader": loader_tool(ld, sim.loader_policy, lambda: ld.last, ld.tau_lim,
                                       lambda: ld.action, host)}
        return sim, tools, lambda: None, lambda n: sim.step(), sim.finished
    if case == "cad_wl":
        from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
        from coaria.backends.parts.loader_dynamics import ACTION_ARM_FORCE
        be = GenesisWheelLoaderBackend(GenesisWLConfig(model=case, **common))
        pol = dg._wl_dig_policy(be)
        be.connect()
        now = {"obs": be.reset(seed=common["seed"])}

        def control():
            now["act"] = pol.act(now["obs"])
            be.send_action(now["act"])

        def host(rep):
            n, clamp = math.hypot(*map(float, rep.force)), be.cfg.max_terrain_force
            applied, held = min(n, clamp), n > clamp
            if be.cfg.resistance != "simple" and not be.kinematic:  # the weight is not limited
                applied, held = float(be.unit.reaction_last), be.unit.resist_clamped
            f = lambda dofs: dg._np(be.robot.get_dofs_control_force(dofs)).astype(float)
            tau = f(be.unit.d.arm_dofs)
            return {"tau": tau.tolist(), "torque_read": math.isfinite(tau.sum()),
                    "at_limit": (abs(tau) >= 0.999 * ACTION_ARM_FORCE).tolist(),
                    "drive_limit": bool((abs(f(be.unit.d.wheel_dofs)) >= 0.999 * wheel).any()),
                    "payload": float(be.gt.payload_volume), "applied": applied,
                    "grains": float(be.gt.rocks_in_bucket_volume), "clamp": held,
                    "v_ref": float(be.targets_log[0])}
        wheel = be.cfg.tractive_force / 4 * be.spec.wheel_radius  # N m
        tool = loader_tool(be.unit, pol, lambda: be.gt.last, [ACTION_ARM_FORCE] * 3,
                           lambda: now["act"], host)
        return (be, {case: tool}, control, lambda n: now.update(obs=be.step(n)),
                lambda: pol.phase == "done" and pol.phase_t > 1.5)
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_scenarios import build_scenario
    cfg, pol = build_scenario(case, **common)
    sim = SiteSimulator(cfg)
    sim._build()  # as run_site.py: before the loop
    tool = crawler_tool(sim.unit, pol, lambda: sim.gt.payload_volume,
                        lambda: float(sim.pool.in_bucket_volume) if sim.pool else 0.0)
    return (sim, {case: tool}, lambda: sim.send(pol.act(sim.state())), sim.step,
            lambda: pol.phase == "done" and pol.phase_t > 1.5)


def run(case: str, seconds: float, common: dict) -> dict:
    t0 = time.perf_counter()
    host, tools, control, step, finished = open_scene(case, common)
    build_s = time.perf_counter() - t0
    terrain, clock = host.terrain, {"ticks": 0, "read": 0.0}
    total = getattr(host, "total_volume", terrain.total_volume)  # with payloads and truck beds
    h0, v0, walls = terrain.height.copy(), total(), []

    def read(_host=None) -> None:
        t1 = time.perf_counter()
        clock["ticks"] += 1
        for tool in tools.values():
            tool.read(clock["ticks"] * DT)
        clock["read"] += time.perf_counter() - t1
    if case == "fleet":  # its step is a whole control period
        host.on_tick = read
    while len(walls) * TICKS * DT < seconds - 1e-9 and not finished():
        t1, r1 = time.perf_counter(), clock["read"]
        control()
        if case == "fleet":
            step(TICKS)
        else:
            for _ in range(TICKS):
                step(1)
                read()
        walls.append(time.perf_counter() - t1 - (clock["read"] - r1))
    dh, sim_s = terrain.height - h0, len(walls) * TICKS * DT
    out = {"sim_s": sim_s, "all_finished": bool(finished()),
           "tools": {n: {**summarise(t.rows, t.joints), "phase_timeouts": t.policy.timeouts}
                     for n, t in tools.items()},
           "raised_m3": float(dh[dh > 0].sum()) * terrain.cell ** 2,
           "volume_rel_error": abs(total() - v0) / v0,
           "height_sha256": dg.sha_array(terrain.height), "not_readable": NOT_READABLE,
           "timing": {"build_s": build_s, "wall_s": sum(walls), "rtf": sim_s / sum(walls),
                      # the first step compiles kernels
                      "rtf_without_first_step": ((sim_s - TICKS * DT) / sum(walls[1:])
                                                 if walls[1:] else None)}}
    pool = getattr(host, "pool", None) or getattr(host, "grains", None)
    out["grain_stats"] = dg.ser(dict(pool.stats)) if pool else None
    if case == "cad_wl":  # joint limits of control mode "machine"; the Action has none in practice
        out["machine_mode_joint_limit_Nm"] = dict(host.drive.p.effort_limit)
        host.disconnect()
    else:
        if case == "fleet":  # put the maximum back (see `open_scene`)
            host.loader.reaction_max = max(r["applied"] for r in tools["loader"].rows)
        out["dynamic_summary"] = host.dynamic_summary()
    if case == "fleet":
        out["truck_loads_m3"] = {tr.name: float(tr.load.volume) for tr in host.trucks}
    return out


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--case", required=True, choices=list(CASES))
    ap.add_argument("--material", help="default: soil for cad_wl, else crushed_stone")
    ap.add_argument("--seconds", type=float, help="longest run (sim time)")
    ap.add_argument("--device", default="cpu", choices=["cpu", "gpu"])
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", help="JSON file; the CSV file is written beside it")
    a = ap.parse_args(argv)
    head = {"material": a.material or CASES[a.case][0], "device": a.device, "seed": a.seed,
            "motion": "dynamic", "grain_pool": None}  # None: the pool of the material
    path = Path(a.out or f"outputs/dig_work/{a.case}_{head['material']}.json")
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="coaria_dig_work_") as work:
        res = {"case": a.case, **head, **run(a.case, a.seconds or CASES[a.case][1],
                                             {**head, "out_dir": work})}
    path.write_text(json.dumps(res, indent=1))
    table = [{"tool": n, **p} for n, t in res["tools"].items() for p in t["phases"]]
    with path.with_suffix(".csv").open("w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(table[0]))
        w.writeheader()
        w.writerows(table)
    print(f"{path}: {res['sim_s']:.2f} s simulated, finished: {res['all_finished']}")


if __name__ == "__main__":
    main()
