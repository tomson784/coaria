"""Telemetry of the coordinated loading demo (`FleetSimulator`): joint angles, bucket forces,
payloads, truck states and the time split of every control step, one row per control period
(20 Hz), for plots and the telemetry video (`scripts/make_fleet_telemetry_video.py`).

What the quantities are (see `COLUMNS` for units and sources):
- the bucket force of the excavator and the wheel loader is the one computed by the COARIA T0
  terrain model (`HeightfieldTerrain._reaction`, provisional, uncalibrated coefficients). It acts
  on the machine in the dynamic motion model and is NOT applied in the kinematic one (poses set),
- the dump trucks are Genesis rigid bodies: speed, pose, tyre contact force, wheel drive torque
  and suspension travel are read from Genesis (contact solver output, not validated),
- with a digging resistance other than "simple", `RESISTANCE_COLUMNS` add what the cutting force
  of each tool is made of,
- joint angles are URDF joint coordinates, not the maker's angle conventions; the signs in
  `JOINT_SIGN` were checked numerically (URDFKinematics, cutting-edge motion) at the median pose
  of one cad_backhoe / cad_wl run,
- material that fell over a truck-bed wall (`VesselLoad.spill_over_rim`) is moved to the T0
  terrain.

No Genesis / torch import here: it only reads the attributes of a `sim` object (its excavator
`sim.exc` is a `site_unit.SiteUnit`), so a stand-in object works in tests. Truck columns read from
Genesis are NaN when the truck has no entity.
"""
from __future__ import annotations

import csv
import json
import math
import time
from collections import deque
from pathlib import Path

import numpy as np

from coaria.backends.parts.scene_reads import body_vel, dofs_control_force, dofs_position
from coaria.terrain.resistance import PART_COLUMNS, part_values

FORCE_NOTE = ("computed by the COARIA T0 terrain model (provisional, uncalibrated coefficients); "
              "NOT applied to the machine in the kinematic motion model, where the magnitude is what "
              "the model computes for the commanded motion, which the force never slows, so it is "
              "not a breakout force")
PARTS_NOTE = ("cut / passive / weight are magnitudes of vectors in different directions: they do "
              "not add up to |F|")
GENESIS_NOTE = "read from Genesis (rigid solver output, not validated)"

# sign of the joint angles (cad_backhoe / cad_wl URDFs; other models may differ)
JOINT_SIGN = {
    "exc_swing_deg": "+ = swing left (counter-clockwise seen from above)",
    "exc_boom_deg": "+ = boom up",
    "exc_arm_deg": "+ = arm out (cutting edge away from the machine)",
    "exc_bucket_deg": "+ = bucket curl (cutting edge towards the machine)",
    "wl_artic_deg": "+ = front frame turned left (counter-clockwise seen from above)",
    "wl_lift_deg": "+ = lift arm up",
    "wl_tilt_deg": "+ = bucket rolled back (cutting edge up); - = dump",
}

# column -> (unit, source / definition)
COLUMNS: dict[str, tuple[str, str]] = {
    "t": ("s", "sim.t (SIM clock, end of the control period)"),
    "wall_step_s": ("s", ("wall time of sim.step() incl. the in-loop render of all cameras; excl. "
                         "frame storage / video encoding, telemetry sampling and logging")),
    "dt_physics_s": ("s", ("delta sim.timing['machines']: trucks (Genesis scene.step) + excavator "
                          "+ loader + terrain + on_tick telemetry")),
    "dt_trucks_s": ("s", ("delta sim.timing['trucks'] (Genesis scene.step of all simulated bodies and the "
                          "read of their state)")),
    "dt_exc_terrain_s": ("s", ("delta sim.exc.timing['terrain'] (terrain: excavator tool, slopes, truck "
                               "loads, plates and boxes under the machines)")),
    "dt_vis_s": ("s", "delta sim.timing['vis'] (posing and mesh updates before rendering)"),
    "dt_render_s": ("s", "delta sim.timing['render'] (camera renders)"),
    "telemetry_tick_s": ("s", "time in FleetTelemetry.on_tick during the step (inside wall_step_s)"),
    "telemetry_s": ("s", "time of FleetTelemetry.sample (outside wall_step_s)"),
    "encode_s": ("s", ("time of writing the frames to the video files (outside wall_step_s; NaN "
                      "when frames are kept in memory)")),
    "rtf_step": ("-", "control period / wall_step_s"),
    "rtf_1s": ("-", "sim time / sum of wall_step_s over the last 1 s of sim time (20 rows)"),
    "rtf_cum": ("-", "t / cumulative sum of wall_step_s"),
    "rtf_physics_only": ("-", ("control period / dt_physics_s (same run, render time excluded; "
                              "not a headless run)")),
    # excavator
    "exc_phase": ("-", "ExcavatorDigPolicy.phase"),
    "exc_cycle": ("-", "ExcavatorDigPolicy.cycle"),
    **{f"exc_{r}_deg": ("deg", (f"exc.q[exc.spec.joints['{r}']] (URDF joint coordinate; "
                               f"{JOINT_SIGN[f'exc_{r}_deg']})"))
       for r in ("swing", "boom", "arm", "bucket")},
    "exc_payload_m3": ("m3", "bucket payload volume (exc_slot.payload_volume)"),
    # wheel loader
    "wl_phase": ("-", "TruckLoadingPolicy.phase"),
    "wl_pass": ("-", "TruckLoadingPolicy.pass_k"),
    "wl_artic_deg": ("deg", ("loader.q[spec.steer_joint] (articulation, URDF joint coordinate; "
                             f"{JOINT_SIGN['wl_artic_deg']})")),
    "wl_lift_deg": ("deg", ("loader.q[spec.boom_joint] (lift, URDF joint coordinate; "
                            f"{JOINT_SIGN['wl_lift_deg']})")),
    "wl_tilt_deg": ("deg", ("loader.q[spec.bucket_joint] (tilt, URDF joint coordinate; "
                            f"{JOINT_SIGN['wl_tilt_deg']})")),
    "wl_speed_mps": ("m/s", "loader.v (rear axle speed)"),
    "wl_payload_m3": ("m3", "bucket payload volume (loader.slot.payload_volume)"),
}
for _m in ("exc", "wl"):
    COLUMNS.update({
        f"{_m}_F_total_kN": ("kN", f"|F| of the last physics tick of the period; {FORCE_NOTE}"),
        f"{_m}_F_peak_kN": ("kN", f"max |F| over the physics ticks of the period; {FORCE_NOTE}"),
        f"{_m}_F_cut_kN": ("kN", (f"|cutting / filling resistance| (StepReport.force_cut); "
                                 f"{PARTS_NOTE}; {FORCE_NOTE}")),
        f"{_m}_F_passive_kN": ("kN", (f"|Rankine passive pressure of a full bucket pushed into the "
                                     f"pile| (StepReport.force_passive); {PARTS_NOTE}; "
                                     f"{FORCE_NOTE}")),
        f"{_m}_F_weight_kN": ("kN", (f"|payload weight| (StepReport.force_weight); {PARTS_NOTE}; "
                                    f"{FORCE_NOTE}")),
        f"{_m}_Fz_kN": ("kN", f"vertical component of F (last tick); {FORCE_NOTE}"),
        f"{_m}_cut_m3": ("m3", ("volume cut from the terrain during the period (sum of "
                               "StepReport.cut_volume)")),
    })
for _k, _tr in (("truck_a", "A"), ("truck_b", "B")):
    COLUMNS.update({
        f"{_k}_phase": ("-", "RouteDriver.phase (approach / parked / leave / gone)"),
        f"{_k}_v_cmd_mps": ("m/s", "speed command of the route driver (RouteDriver.v_cmd)"),
        f"{_k}_v_mps": ("m/s", f"base velocity projected on the heading; {GENESIS_NOTE}"),
        f"{_k}_pitch_deg": ("deg", "chassis pitch from the Genesis pose (ZYX, + = nose down)"),
        f"{_k}_roll_deg": ("deg", "chassis roll from the Genesis pose (ZYX, + = left side up)"),
        f"{_k}_load_m3": ("m3", "bed load volume (VesselLoad ledger)"),
        f"{_k}_rim_overflow_m3": ("m3", ("cumulative volume that fell over this truck's bed walls "
                                        "(VesselLoad.spill_over_rim, sim.stats), moved to the T0 "
                                        "terrain")),
        f"{_k}_payload_t": ("t", "bed load volume x bulk density"),
        f"{_k}_payload_link_kg": ("kg", "mass set on the Genesis payload link (50 kg hysteresis)"),
        **{f"{_k}_tyre_Fz_axle{a}_kN": ("kN", (f"z contact force, left + right wheel of axle {a} "
                                              f"(0 = front); {GENESIS_NOTE}")) for a in range(3)},
        f"{_k}_tyre_Fz_sum_kN": ("kN", f"z contact force of all wheels; {GENESIS_NOTE}"),
        f"{_k}_drive_torque_kNm": ("kN m", (f"sum of the wheel control torques of the last physics "
                                           f"step (clamped to +-16 kN m per wheel); {GENESIS_NOTE}")),
        f"{_k}_susp_comp_mm": ("mm", (f"mean suspension joint position (compression, 0 = spring "
                                     f"free length); {GENESIS_NOTE}")),
    })
COLUMNS["truck_side_spill_m3"] = ("m3", ("cumulative T0 spill beside a truck bed, missed the bed "
                                         "(sim.stats['side_spill'])"))
COLUMNS["truck_rim_overflow_m3"] = ("m3", ("cumulative volume that fell over the bed walls of both "
                                           "trucks (VesselLoad.spill_over_rim, "
                                           "sim.stats['rim_overflow']), moved to the T0 terrain"))


# further columns with a digging resistance model other than "simple"
RESISTANCE_COLUMNS: dict[str, tuple[str, str]] = {
    f"{m}_{c}": (unit, f"digging resistance: {what} (last physics tick); {FORCE_NOTE}")
    for m in ("exc", "wl") for c, (unit, what) in PART_COLUMNS.items()}


def _np(x) -> np.ndarray | None:
    """Tensor / array -> numpy (None stays None)."""
    if x is None:
        return None
    if hasattr(x, "detach"):
        x = x.detach().cpu().numpy()
    return np.asarray(x, dtype=float)


def _mag_kN(v) -> float:
    return float(np.linalg.norm(v)) / 1e3 if v is not None else math.nan


class _ToolPeak:
    """Per-control-period accumulation for one bucket (fed every physics tick)."""

    def __init__(self) -> None:
        self.peak = 0.0
        self.cut = 0.0
        self.last_rep = None

    def tick(self, rep) -> None:
        if rep is None or rep is self.last_rep:  # no new terrain interaction this tick
            return
        self.last_rep = rep
        self.peak = max(self.peak, float(np.linalg.norm(rep.force)))
        self.cut += float(rep.cut_volume)

    def take(self) -> tuple[float, float]:
        p, c = self.peak, self.cut
        self.peak, self.cut = 0.0, 0.0
        return p, c


class FleetTelemetry:
    """Recorder: `sim.on_tick = tel.on_tick`; after every `sim.step()` call `sample(sim, wall)`;
    `save(out_dir)` at the end. `truck_genesis=False` skips the Genesis reads of the trucks
    (their columns are NaN)."""

    def __init__(self, sim, truck_genesis: bool = True, window_s: float = 1.0) -> None:
        self.truck_genesis = truck_genesis
        self.period = 1.0 / sim.cfg.control_hz
        self.resistance = getattr(sim.cfg, "resistance", "simple")
        self.columns = COLUMNS if self.resistance == "simple" else {**COLUMNS, **RESISTANCE_COLUMNS}
        self.rows: list[dict] = []
        self._prev = self._timing(sim)  # excludes the build / warm-up render before the loop
        self._wall_sum = 0.0
        self._win: deque[float] = deque(maxlen=max(1, round(window_s / self.period)))
        self._tools = {"exc": _ToolPeak(), "wl": _ToolPeak()}
        self._tick_s = 0.0

    @staticmethod
    def _timing(sim) -> dict:
        exc_t = getattr(sim.exc, "timing", {}) or {}
        return {**{k: float(v) for k, v in sim.timing.items()},
                "exc_terrain": float(exc_t.get("terrain", 0.0))}

    # ------------------------------------------------------------------ per physics tick
    def on_tick(self, sim) -> None:
        t0 = time.perf_counter()
        self._tools["exc"].tick(getattr(sim.exc.gt, "last", None))
        self._tools["wl"].tick(sim.loader.last)
        self._tick_s += time.perf_counter() - t0

    # ------------------------------------------------------------------ per control step
    def sample(self, sim, wall_step_s: float) -> dict:
        t0 = time.perf_counter()
        tm = self._timing(sim)
        d = {k: tm[k] - self._prev.get(k, 0.0) for k in tm}
        self._prev = tm
        self._wall_sum += wall_step_s
        self._win.append(wall_step_s)
        r: dict = {"t": round(float(sim.t), 4), "wall_step_s": wall_step_s,
                   "dt_physics_s": d.get("machines", math.nan),
                   "dt_trucks_s": d.get("trucks", math.nan),
                   "dt_exc_terrain_s": d.get("exc_terrain", math.nan),
                   "dt_vis_s": d.get("vis", math.nan), "dt_render_s": d.get("render", math.nan),
                   "telemetry_tick_s": self._tick_s}
        self._tick_s = 0.0
        r["rtf_step"] = self.period / wall_step_s if wall_step_s > 0 else math.nan
        r["rtf_1s"] = len(self._win) * self.period / sum(self._win) if sum(self._win) > 0 else math.nan
        r["rtf_cum"] = r["t"] / self._wall_sum if self._wall_sum > 0 else math.nan
        dp = r["dt_physics_s"]
        r["rtf_physics_only"] = self.period / dp if dp and dp > 0 else math.nan
        # excavator
        ep = sim.exc_policy
        r["exc_phase"], r["exc_cycle"] = ep.phase, getattr(ep, "cycle", 0)
        joints = sim.exc.spec.joints
        for role in ("swing", "boom", "arm", "bucket"):
            j = joints.get(role)
            r[f"exc_{role}_deg"] = math.degrees(sim.exc.q[j]) if j in sim.exc.q else math.nan
        r["exc_payload_m3"] = float(sim.exc_slot.payload_volume)
        self._tool_cols(r, "exc", getattr(sim.exc.gt, "last", None))
        # wheel loader
        lo, s = sim.loader, sim.loader.spec
        r["wl_phase"], r["wl_pass"] = sim.loader_policy.phase, sim.loader_policy.pass_k
        for col, j in (("wl_artic_deg", s.steer_joint), ("wl_lift_deg", s.boom_joint),
                       ("wl_tilt_deg", s.bucket_joint)):
            r[col] = math.degrees(lo.q[j])
        r["wl_speed_mps"] = float(lo.v)
        r["wl_payload_m3"] = float(lo.slot.payload_volume)
        self._tool_cols(r, "wl", lo.last)
        if self.resistance != "simple":
            for m, slot in (("exc", sim.exc_slot), ("wl", lo.slot)):
                r.update(zip((f"{m}_{c}" for c in PART_COLUMNS),
                             part_values(slot.last_resistance), strict=True))
        # trucks
        rho = sim.material.density
        for key, tr in zip(("truck_a", "truck_b"), sim.trucks, strict=True):
            self._truck_cols(r, key, tr, rho, sim.stats)
        r["truck_side_spill_m3"] = float(sim.stats.get("side_spill", 0.0))
        r["truck_rim_overflow_m3"] = float(sim.stats.get("rim_overflow", 0.0))
        r["encode_s"] = math.nan  # set by the caller when frames are streamed
        r["telemetry_s"] = time.perf_counter() - t0
        self.rows.append(r)
        return r

    def _tool_cols(self, r: dict, m: str, rep) -> None:
        peak, cut = self._tools[m].take()
        r[f"{m}_F_total_kN"] = _mag_kN(rep.force) if rep is not None else 0.0
        r[f"{m}_F_peak_kN"] = peak / 1e3
        for part in ("cut", "passive", "weight"):
            v = getattr(rep, f"force_{part}", None) if rep is not None else np.zeros(3)
            r[f"{m}_F_{part}_kN"] = _mag_kN(v)
        r[f"{m}_Fz_kN"] = float(rep.force[2]) / 1e3 if rep is not None else 0.0
        r[f"{m}_cut_m3"] = cut

    def _truck_cols(self, r: dict, k: str, tr, rho: float, stats: dict) -> None:
        T = np.asarray(tr.T, float)
        R = T[:3, :3]
        r[f"{k}_phase"] = tr.phase
        r[f"{k}_v_cmd_mps"] = float(tr.v_cmd)
        r[f"{k}_pitch_deg"] = math.degrees(math.atan2(-R[2, 0], math.hypot(R[0, 0], R[1, 0])))
        r[f"{k}_roll_deg"] = math.degrees(math.atan2(R[2, 1], R[2, 2]))
        vol = float(tr.load.volume)
        r[f"{k}_load_m3"] = vol
        r[f"{k}_rim_overflow_m3"] = float(stats.get(f"rim_overflow_{tr.name}", 0.0))
        r[f"{k}_payload_t"] = vol * rho / 1e3
        pm = getattr(tr, "_payload_mass", None)
        r[f"{k}_payload_link_kg"] = float(pm) if pm is not None else math.nan
        nan_cols = ([f"{k}_v_mps", f"{k}_tyre_Fz_sum_kN", f"{k}_drive_torque_kNm",
                     f"{k}_susp_comp_mm"] + [f"{k}_tyre_Fz_axle{a}_kN" for a in range(3)])
        for c in nan_cols:
            r[c] = math.nan
        e = getattr(tr, "entity", None)
        if not self.truck_genesis or e is None:
            return
        v = _np(body_vel(e))
        if v is not None:
            r[f"{k}_v_mps"] = float(v.reshape(-1)[:3] @ R[:, 0])
        wl = getattr(tr, "wheel_links", None)
        cf = _np(e.get_links_net_contact_force()) if wl else None  # None after a state change
        if cf is not None:
            fz = cf.reshape(-1, 3)[wl, 2] / 1e3
            for a in range(min(3, len(fz) // 2)):
                r[f"{k}_tyre_Fz_axle{a}_kN"] = float(fz[2 * a] + fz[2 * a + 1])
            r[f"{k}_tyre_Fz_sum_kN"] = float(fz.sum())
        u = _np(dofs_control_force(e, tr.wheel_dofs))
        if u is not None:
            r[f"{k}_drive_torque_kNm"] = float(u.sum()) / 1e3
        if getattr(tr, "susp_dofs", None):
            q = _np(dofs_position(e, tr.susp_dofs))
            r[f"{k}_susp_comp_mm"] = float(q.mean()) * 1e3

    # ------------------------------------------------------------------ output
    def save(self, out: Path | str, meta: dict | None = None) -> None:
        """telemetry.csv (one row per control period) and telemetry_meta.json (units, sources,
        notes, `meta` from the caller: run configuration, host, date)."""
        out = Path(out)
        cols = list(self.columns)
        with open(out / "telemetry.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(cols)
            for r in self.rows:
                w.writerow([_fmt(r.get(c, math.nan)) for c in cols])
        info = {
            "rows": len(self.rows), "control_period_s": self.period,
            "columns": {c: {"unit": u, "source": s} for c, (u, s) in self.columns.items()},
            "notes": [
                ("bucket forces are computed by the COARIA T0 terrain model; they act on the "
                 "excavator and the wheel loader in the dynamic motion model and are NOT applied in "
                 "the kinematic one (poses set)"),
                ("dump trucks: Genesis rigid bodies; tyre contact force, drive torque and "
                "suspension travel are Genesis solver outputs (not validated)"),
                ("joint angles: URDF joint coordinates, not the maker's angle conventions; signs "
                 "in the column sources (checked at the median pose of one run)"),
                ("bucket force magnitude in the kinematic motion model: what the T0 model computes "
                 "for the commanded motion; the machine is not slowed by it, so it is not a "
                 "breakout force; "
                 + PARTS_NOTE),
                ("rim overflow: material above a bed wall top (+ repose slope) is moved to the T0 "
                 "terrain beside the truck"),
                "real-time factors of one run; the first step includes warm-up",
            ],
            "truck_genesis_reads": self.truck_genesis,
            **({} if self.resistance == "simple" else {"resistance": self.resistance}),
            **(meta or {}),
        }
        (out / "telemetry_meta.json").write_text(json.dumps(info, indent=1, default=str))


def _fmt(x) -> str:
    if isinstance(x, float):
        return "nan" if math.isnan(x) else f"{x:.6g}"
    return str(x)


def truck_struck_m3(spec) -> float:
    """Struck (level-full) bed volume: inner floor area x side height."""
    (x0, x1), (y0, y1), _ = spec.bed_box
    return (x1 - x0) * (y1 - y0) * spec.side_height


__all__ = ["COLUMNS", "JOINT_SIGN", "RESISTANCE_COLUMNS", "FleetTelemetry", "truck_struck_m3"]
