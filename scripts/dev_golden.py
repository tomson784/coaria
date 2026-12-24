#!/usr/bin/env python3
"""Behaviour capture for refactors (developer tool): record short scripted runs per control
step and compare two captures field by field.

  PYTHONPATH=src .venv/bin/python scripts/dev_golden.py capture --label base
  PYTHONPATH=src .venv/bin/python scripts/dev_golden.py capture --label new --only site_cad_dozer_kinematic
  PYTHONPATH=src .venv/bin/python scripts/dev_golden.py diff base new        # exit 1 on a difference
  PYTHONPATH=src .venv/bin/python scripts/dev_golden.py diff base new --only site_cad_dozer_kinematic
  PYTHONPATH=src .venv/bin/python scripts/dev_golden.py selfcheck            # determinism check
  PYTHONPATH=src .venv/bin/python scripts/dev_golden.py list

Outputs: outputs/golden/<label>/<scenario>.json (one record per control step) and meta.json
(git HEAD, versions, kernel, thread counts, platform, wall time per scenario). Each scenario
runs in its own Python process (no Genesis state shared between scenarios), CPU only, fixed seed,
no cameras / LiDAR, at the production step size (step() with the control period, as the
run_* scripts). Floats are stored exactly (JSON writes repr); large arrays as sha256. No
wall-clock values in the scenario files. A scenario that cannot be built is recorded as
skipped with the reason (never faked).

diff exit codes: 0 same; 1 a difference or a scenario missing in one label (--allow-missing);
2 a label with no scenario files; 3 no difference but scenarios skipped in both labels
(--allow-skipped). Every differing part (config, init, ticks, final) is reported; --ignore
PATHGLOB leaves fields out (paths: config.*, init.*, per-step fields as state.*, terrain.*,
..., final summary keys at top level). capture refuses an existing label unless --force.
"""
from __future__ import annotations

import argparse
import dataclasses
import enum
import fnmatch
import hashlib
import json
import math
import os
import platform
import subprocess
import sys
import time
import traceback
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
GOLDEN = ROOT / "outputs" / "golden"
CONTROL_HZ = 20
SMALL_ARRAY = 64  # arrays up to this many elements are stored as values, larger as sha256
# wall-clock measurements inside the simulator's summaries / ground truth: not recorded
WALL_KEYS = {"activation_ms", "cohesion_wall_s", "drive_ms", "drive_ms_mean"}


def _wall_key(k) -> bool:
    k = str(k)
    return k in WALL_KEYS or k.endswith(("_wall_s", "_wall_ms"))


# ---------------------------------------------------------------------------- serialization
def sha_array(a) -> str:
    import numpy as np
    a = np.ascontiguousarray(np.asarray(a))
    h = hashlib.sha256()
    h.update(f"{a.dtype.str}{a.shape}".encode())
    h.update(a.tobytes())
    return h.hexdigest()


def _np(x):
    """A torch tensor / NumPy array / sequence as a NumPy array (CPU)."""
    import numpy as np
    if hasattr(x, "detach"):
        x = x.detach().cpu().numpy()
    return np.asarray(x)


def ser(obj, depth: int = 0):
    """JSON-able, exact copy of `obj` (floats kept as Python floats, repr round-trips)."""
    import numpy as np
    if depth > 8:
        return f"<depth {type(obj).__name__}>"
    if obj is None or isinstance(obj, (bool, int, str)):
        return obj
    if isinstance(obj, float):
        return obj
    if isinstance(obj, enum.Enum):
        return ser(obj.value, depth + 1)
    if isinstance(obj, np.generic):
        return obj.item()
    if hasattr(obj, "detach") and hasattr(obj, "cpu"):  # torch tensor
        obj = _np(obj)
    if isinstance(obj, np.ndarray):
        if obj.size <= SMALL_ARRAY:
            return obj.tolist()
        return {"sha256": sha_array(obj), "shape": list(obj.shape), "dtype": obj.dtype.str}
    if dataclasses.is_dataclass(obj) and not isinstance(obj, type):
        return {f.name: ser(getattr(obj, f.name), depth + 1) for f in dataclasses.fields(obj)
                if f.name != "schema" and not _wall_key(f.name)}  # schema: static, large
    if isinstance(obj, dict):
        return {str(k): ser(v, depth + 1) for k, v in obj.items() if not _wall_key(k)}
    if isinstance(obj, (list, tuple)):
        if len(obj) > SMALL_ARRAY and all(isinstance(v, (int, float)) for v in obj):
            return {"sha256": sha_array(np.asarray(obj, float)), "len": len(obj)}
        return [ser(v, depth + 1) for v in obj]
    return f"<{type(obj).__name__}>"


def terrain_rec(t) -> dict:
    return {"height_sha256": sha_array(t.height), "revision": int(t.revision),
            "total_volume": t.total_volume(), "payload_volume": t.payload_volume,
            "outside_volume": t.outside_volume, "dynamic_volume": t.dynamic_volume}


def vessel_rec(v) -> dict | None:
    if v is None:
        return None
    return {"volume": v.volume, "height_sha256": sha_array(v.hf.height)}


def pool_rec(pool, solver) -> dict | None:
    """Grain pool: active mask, stats and the sha256 of the grain link poses."""
    if pool is None:
        return None
    links = pool.links
    pos = _np(solver.get_links_pos(links))
    quat = _np(solver.get_links_quat(links))
    return {"active": int(pool.active.sum()), "active_sha256": sha_array(pool.active),
            "pos_sha256": sha_array(pos), "quat_sha256": sha_array(quat),
            "stats": ser(dict(pool.stats)), "in_bucket_count": int(pool.in_bucket_count)}


# ---------------------------------------------------------------------------- wheel loader
def _wl_backend(motion: str, control_mode: str = "action", grains: int | None = 0,
                material: str = "soil", truck: bool = False):
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    common = {"scenery": True, "scenery_field": "pit", "plant": "cad",
              "render_mode": "deferred", "device": "cpu", "motion": motion,
              "grain_pool": grains, "seed": 0, "out_dir": str(GOLDEN / "_work" / "outputs")}
    params = None
    if truck:
        from coaria.backends.truck_scenario import truck_loading_config
        cfg, params = truck_loading_config("cad_wl", material, 2, truck="cad_truck", **common)
    else:
        cfg = GenesisWLConfig(model="cad_wl", material=material, control_mode=control_mode,
                              **common)
    return GenesisWheelLoaderBackend(cfg), params


def _wl_dig_policy(be):
    from coaria.policies.wheel_loader_dig import DigParams, WheelLoaderDigPolicy
    from coaria.robots.wheel_loader import MODELS
    cfg = be.cfg
    ticks = cfg.physics_hz // CONTROL_HZ
    m = MODELS[cfg.model]
    return WheelLoaderDigPolicy(ticks * be.tick_ns, DigParams(
        dig_boom=m.dig_boom, dump=True,
        approach_distance=cfg.pile_center[0] - cfg.pile_radius + 3.0 - m.edge_x0))


def _machine_inputs(k: int) -> dict:
    """Scripted machine-level inputs (WHEEL_LOADER_SCHEMA) for control step k."""
    if k < 40:
        return {"accelerator": 0.6, "direction": 1.0, "boom_lever": 0.3}
    if k < 80:
        return {"accelerator": 0.3, "direction": 1.0, "steering": 0.3, "bucket_lever": 0.5}
    if k < 120:
        return {"accelerator": 0.4, "direction": -1.0, "steering": -0.3, "boom_lever": -0.2}
    return {"service_brake": 1.0}


def _joint_inputs(k: int, sp) -> dict:
    """Scripted joint-level rates (joint_schema) for control step k."""
    if k < 40:
        return {**{n: 2.0 for n in sp.wheel_joints}, sp.boom_joint: 0.2}
    if k < 80:
        return {**{n: 1.0 for n in sp.wheel_joints}, sp.steer_joint: 0.2, sp.bucket_joint: 0.4}
    if k < 120:
        return {**{n: -1.0 for n in sp.wheel_joints}, sp.steer_joint: -0.2,
                sp.boom_joint: -0.1}
    return {}


def wl_record(be, obs) -> dict:
    from coaria.backends.genesis_wl import _np as wnp
    rec = {"obs": ser(obs), "gt": ser(be.ground_truth()),
           "targets_log": ser(be.targets_log), "terrain": terrain_rec(be.terrain),
           "truck_load": vessel_rec(be.truck_load)}
    pos, R = be.base_pose()
    rec["base"] = {"pos": ser(pos), "R": ser(R)}
    if be.kinematic:
        k = be._kin
        rec["q"] = ser(dict(k.q))
        rec["kin"] = {"x": k.x, "y": k.y, "yaw": k.yaw, "v": k.v, "base_z": k.base_z,
                      "pitch": k.pitch}
    else:
        r = be.robot
        rec["q"] = ser(wnp(r.get_dofs_position()))
        rec["dq"] = ser(wnp(r.get_dofs_velocity()))
    if be.grains is not None:
        rec["grains"] = pool_rec(be.grains, be.scene.sim.rigid_solver)
    if be.patch is not None:
        rec["patch"] = ser(be.patch.summary())
    return rec


def run_wl(ticks: int, motion: str, mode: str = "action", grains: int | None = 0,
           material: str = "soil", truck: bool = False) -> dict:
    be, params = _wl_backend(motion, mode, grains, material, truck)
    steps = be.cfg.physics_hz // CONTROL_HZ
    if truck:
        from coaria.backends.truck_scenario import make_policy
        pol = make_policy(be, params, CONTROL_HZ)
    elif mode == "action":
        pol = _wl_dig_policy(be)
    else:
        pol = None
    be.connect()
    obs = be.reset(seed=0)
    if pol is not None:
        pol.reset()
    out = {"config": ser(be.cfg), "grain_pool": be.cfg.grain_pool, "steps_per_control": steps,
           "init": wl_record(be, obs), "ticks": []}
    S = be.schema
    for k in range(ticks):
        st = obs.stamp
        if pol is not None:
            act = pol.act(obs)
            be.send_action(act)
            sent = ser(act)
        elif mode == "machine":
            cmd = S.command(st, st.ns + 100_000_000, k + 1, **_machine_inputs(k))
            be.send_command(cmd)
            sent = ser(cmd)
        else:
            cmd = S.command(st, st.ns + 100_000_000, k + 1, **_joint_inputs(k, be.spec))
            be.send_command(cmd)
            sent = ser(cmd)
        obs = be.step(steps)
        rec = {"k": k, "sent": sent, **wl_record(be, obs)}
        if pol is not None:
            rec["phase"] = getattr(pol, "phase", None)
        out["ticks"].append(rec)
    out["final"] = {"motion_summary": ser(be.motion_summary()),
                    "grain_stats": ser(be.grains.stats) if be.grains else None}
    be.disconnect()
    return out


# ---------------------------------------------------------------------------- site
def site_record(sim, st, cmd=None) -> dict:
    rec = {"state": ser(st), "gt": ser(sim.ground_truth()), "q": ser(dict(sim.q)),
           "base_T": ser(sim.base_T()), "terrain": terrain_rec(sim.terrain),
           "vessel": vessel_rec(sim.vessel), "total_volume": sim.total_volume()}
    if cmd is not None:
        rec["cmd"] = ser(cmd)
    if sim.physical and sim._built:
        ph = sim._phys
        rec["phys"] = {k: ser(getattr(ph, k)) for k in ("tau_last", "reaction_last",
                                                         "q_target") if hasattr(ph, k)}
    if sim.pool is not None and sim._built:
        rec["grains"] = pool_rec(sim.pool, sim.scene.sim.rigid_solver)
    return rec


def run_site(ticks: int, machine: str, motion: str, grains: int | None = 0,
             package: str | None = None) -> dict:
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_scenarios import build_scenario
    if package:
        from coaria.machines.package import add_machine_file
        machine = add_machine_file(ROOT / package).name
    cfg, policy = build_scenario(machine, cycles=3, scenery=True, scenery_field="pit",
                                 render_mode="deferred", device="cpu", material="crushed_stone",
                                 grain_pool=grains, motion=motion,
                                 out_dir=str(GOLDEN / "_work" / "outputs"))
    sim = SiteSimulator(cfg)
    steps = cfg.physics_hz // CONTROL_HZ
    st = sim.state()
    if sim.needs_scene:
        sim._build()  # as run_site.py: build before the loop
    out = {"config": ser(cfg), "machine": machine, "n_grains": sim.n_grains,
           "needs_scene": sim.needs_scene, "steps_per_control": steps,
           "init": site_record(sim, st), "ticks": []}
    for k in range(ticks):
        cmd = policy.act(st)
        sim.send(cmd)
        st = sim.step(steps)
        out["ticks"].append({"k": k, "phase": getattr(policy, "phase", None),
                             **site_record(sim, st, cmd)})
    out["built"] = sim._built
    out["final"] = {"pool": ser(sim.pool_summary()) if sim.pool else None,
                    "dynamic": ser(sim.dynamic_summary()) if sim.physical else None}
    return out


# ---------------------------------------------------------------------------- fleet
def fleet_record(sim) -> dict:
    ex, ld = sim.exc, sim.loader
    rec = {"t": sim.t, "t_ns": sim.t_ns, "total_volume": sim.total_volume(),
           "terrain": terrain_rec(sim.terrain),
           "exc": {"state": ser(ex.state()), "q": ser(dict(ex.q)), "base_T": ser(ex.base_T()),
                   "gt": ser(ex.ground_truth()),
                   "phase": getattr(sim.exc_policy, "phase", None),
                   "cycle": getattr(sim.exc_policy, "cycle", None),
                   "slot_payload": sim.exc_slot.payload_volume},
           "loader": {"q": ser(dict(ld.q)), "base_T": ser(ld.base_T()), "v": ld.v,
                      "edge": ser(ld.edge), "last": ser(ld.last),
                      "slot_payload": ld.slot.payload_volume,
                      "phase": getattr(sim.loader_policy, "phase", None),
                      "pass_k": getattr(sim.loader_policy, "pass_k", None)},
           "trucks": [{"name": tr.name, "phase": tr.phase, "T": ser(tr.T),
                       "load": vessel_rec(tr.load)} for tr in sim.trucks],
           "stats": ser(dict(sim.stats))}
    if sim.pool is not None:
        rec["grains"] = pool_rec(sim.pool, sim.scene.sim.rigid_solver)
    return rec


def run_fleet(ticks: int, motion: str) -> dict:
    from coaria.backends.genesis_fleet import FleetConfig, FleetSimulator
    work = GOLDEN / "_work" / "fleet"
    cfg = FleetConfig(cameras=(), scenery=True, scenery_field="pit", shadow=True,
                      out_dir=str(work), render_mode="deferred", device="cpu",
                      grain_pool=None, material="crushed_stone", motion=motion, policy="demo",
                      cell=0.2, excavator="cad_backhoe", loader="cad_wl", truck="cad_truck",
                      plant="cad", seed=0)
    sim = FleetSimulator(cfg)
    out = {"config": ser(cfg), "on_tick": sim.on_tick is not None,
           "pool_n": sim.pool.n if sim.pool is not None else 0,
           "init": fleet_record(sim), "ticks": []}
    for k in range(ticks):
        sim.step()
        out["ticks"].append({"k": k, **fleet_record(sim)})
    out["final"] = {"events": ser(sim.events)}
    return out


# ---------------------------------------------------------------------------- scenarios
# name -> (runner, kwargs, default control steps, needs Genesis)
SCENARIOS = {
    "wl_kinematic_t0": (run_wl, {"motion": "kinematic"}, 360, True),
    "wl_dynamic_t0": (run_wl, {"motion": "dynamic"}, 360, True),
    "wl_dynamic_machine": (run_wl, {"motion": "dynamic", "mode": "machine"}, 140, True),
    "wl_dynamic_joint": (run_wl, {"motion": "dynamic", "mode": "joint"}, 140, True),
    "wl_dynamic_grains": (run_wl, {"motion": "dynamic", "grains": 12,
                                   "material": "crushed_stone"}, 360, True),
    "wl_truck_loading": (run_wl, {"motion": "dynamic", "grains": None,
                                  "material": "crushed_stone", "truck": True}, 400, True),
    "site_cad_backhoe_kinematic": (run_site, {"machine": "cad_backhoe",
                                              "motion": "kinematic"}, 300, False),
    "site_cad_backhoe20_kinematic": (run_site, {"machine": "cad_backhoe20",
                                                "motion": "kinematic"}, 300, False),
    "site_cad_dozer_kinematic": (run_site, {"machine": "cad_dozer",
                                            "motion": "kinematic"}, 300, False),
    "site_cad_truck_kinematic": (run_site, {"machine": "cad_truck",
                                            "motion": "kinematic"}, 1000, False),
    "site_cad_backhoe_kinematic_grains": (run_site, {"machine": "cad_backhoe",
                                                     "motion": "kinematic", "grains": None},
                                          300, True),
    "site_cad_backhoe_dynamic": (run_site, {"machine": "cad_backhoe", "motion": "dynamic"},
                                 300, True),
    "site_cad_backhoe20_dynamic": (run_site, {"machine": "cad_backhoe20",
                                              "motion": "dynamic"}, 300, True),
    "site_cad_dozer_dynamic": (run_site, {"machine": "cad_dozer", "motion": "dynamic"},
                               300, True),
    "site_cad_truck_dynamic": (run_site, {"machine": "cad_truck", "motion": "dynamic"},
                               600, True),
    "site_pkg_sample_excavator_kinematic": (
        run_site, {"machine": None, "motion": "kinematic",
                   "package": "examples/machine_package/sample_excavator"}, 260, False),
    "fleet_kinematic": (run_fleet, {"motion": "kinematic"}, 200, True),
    "fleet_dynamic": (run_fleet, {"motion": "dynamic"}, 200, True),
}


def run_scenario(name: str, ticks: int | None = None) -> dict:
    """Run one scenario in this process; a scenario that cannot be built: status skipped."""
    fn, kw, default_ticks, genesis = SCENARIOS[name]
    n = default_ticks if ticks is None else ticks
    head = {"scenario": name, "ticks_requested": n, "control_hz": CONTROL_HZ,
            "needs_genesis": genesis}
    if genesis:
        try:
            import genesis
        except Exception as e:  # noqa: BLE001 - recorded, not hidden
            return {**head, "status": "skipped", "reason": f"genesis import: {e!r}"}
    try:
        data = fn(n, **kw)
    except Exception as e:  # noqa: BLE001 - a scenario that cannot be built is reported
        return {**head, "status": "skipped", "reason": repr(e),
                "traceback": traceback.format_exc(limit=8)}
    return {**head, "status": "captured", **data}


def write_json(path: Path, obj) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(obj, indent=None, separators=(",", ":")))
    os.replace(tmp, path)


def meta() -> dict:
    import importlib.metadata as md
    vers = {"python": sys.version.split()[0]}
    for pkg in ("numpy", "genesis-world", "numba", "torch"):
        try:
            vers[pkg] = md.version(pkg)
        except md.PackageNotFoundError:
            vers[pkg] = None
    try:
        from coaria.robots.kinematics import kernel_name
        kernel = kernel_name()
    except Exception as e:  # noqa: BLE001
        kernel = repr(e)
    try:
        head = subprocess.run(["git", "rev-parse", "HEAD"], cwd=ROOT, capture_output=True,
                              text=True, check=True).stdout.strip()
        dirty = bool(subprocess.run(["git", "status", "--porcelain", "--", "src"], cwd=ROOT,
                                    capture_output=True, text=True, check=False).stdout.strip())
    except (OSError, subprocess.CalledProcessError):
        head, dirty = None, None
    env = {k: os.environ.get(k) for k in ("NUMBA_NUM_THREADS", "OMP_NUM_THREADS",
                                          "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS",
                                          "COARIA_KINEMATICS_KERNEL", "PYTHONHASHSEED")}
    try:
        import numba
        env["numba_get_num_threads"] = numba.get_num_threads()
    except Exception as e:  # noqa: BLE001 - metadata only
        env["numba_get_num_threads"] = repr(e)
    return {"git_head": head, "src_dirty": dirty, "versions": vers, "kinematics_kernel": kernel,
            "threads": env, "cpu_count": os.cpu_count(), "platform": platform.platform(),
            "machine": platform.machine()}


# ---------------------------------------------------------------------------- capture / diff
def capture(label: str, only: list[str] | None, ticks: int | None,
            root: Path = GOLDEN, force: bool = False) -> dict:
    names = only or list(SCENARIOS)
    bad = [n for n in names if n not in SCENARIOS]
    if bad:
        raise SystemExit(f"unknown scenario(s) {bad}; see `dev_golden.py list`")
    out = root / label
    if out.exists() and any(out.glob("*.json")):
        if not force:
            raise SystemExit(f"label {label!r} already exists ({out}); pick another label or "
                             "pass --force to replace it")
        for p in out.glob("*.json"):  # no stale scenario files from an earlier capture
            p.unlink()
    out.mkdir(parents=True, exist_ok=True)
    m = meta()
    m.update(label=label, scenarios={})
    for name in names:
        t0 = time.perf_counter()
        cmd = [sys.executable, str(Path(__file__).resolve()), "_run", name,
               "--out", str(out / f"{name}.json")]
        if ticks is not None:
            cmd += ["--ticks", str(ticks)]
        p = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, check=False)
        wall = time.perf_counter() - t0
        f = out / f"{name}.json"
        if p.returncode != 0 or not f.exists():
            write_json(f, {"scenario": name, "status": "skipped",
                           "reason": f"runner exit {p.returncode}",
                           "stderr_tail": p.stderr[-3000:]})
        d = json.loads(f.read_text())
        st = d.get("status")
        m["scenarios"][name] = {"status": st, "reason": d.get("reason"),
                                "ticks": len(d.get("ticks", [])), "wall_s": round(wall, 2)}
        print(f"{name:40s} {st:9s} {len(d.get('ticks', [])):4d} steps {wall:7.1f} s"
              + (f"  ({d.get('reason')})" if st != "captured" else ""), flush=True)
    (out / "meta.json").write_text(json.dumps(m, indent=1))
    return m


def flatten(obj, prefix: str = "") -> dict:
    if isinstance(obj, dict):
        d = {}
        for k, v in obj.items():
            d.update(flatten(v, f"{prefix}.{k}" if prefix else str(k)))
        return d
    if isinstance(obj, list):
        d = {}
        for i, v in enumerate(obj):
            d.update(flatten(v, f"{prefix}[{i}]"))
        if not obj:
            d[prefix] = []
        return d
    return {prefix: obj}


def _same(a, b, atol: float) -> bool:
    """Exact by default: the type and the sign of zero count (1 != 1.0, -0.0 != 0.0), NaN equals
    NaN. With atol > 0 numbers within atol are the same (equal infinities included)."""
    if isinstance(a, bool) or isinstance(b, bool):
        return a is b
    if isinstance(a, (int, float)) and isinstance(b, (int, float)):
        if isinstance(a, float) and isinstance(b, float) and math.isnan(a) and math.isnan(b):
            return True
        if atol <= 0:
            if type(a) is not type(b) or a != b:
                return False
            return not isinstance(a, float) or math.copysign(1.0, a) == math.copysign(1.0, b)
        return a == b or abs(a - b) <= atol
    if type(a) is not type(b):
        return False
    return a == b


def diff_record(a, b, atol: float = 0.0,
                ignore: tuple[str, ...] = ()) -> list[tuple[str, object, object]]:
    """Fields that differ between two records: [(path, a, b)] in path order. Paths matching
    one of the fnmatch patterns in `ignore` are left out."""
    fa, fb = flatten(a), flatten(b)
    out = []
    for k in sorted(set(fa) | set(fb)):
        if ignore and any(fnmatch.fnmatchcase(k, pat) for pat in ignore):
            continue
        va, vb = fa.get(k, "<missing>"), fb.get(k, "<missing>")
        if not _same(va, vb, atol):
            out.append((k, va, vb))
    return out


def diff_scenario(a: dict, b: dict, atol: float = 0.0, max_fields: int = 5,
                  ignore: tuple[str, ...] = ()) -> dict | None:
    """None when equal. Else the first difference {"where", "tick", "fields", "n_fields"
    [, "n_ticks_differ"]} plus "parts": every part that differs (config, init, ticks, final),
    so a config-only change still shows whether the steps changed."""
    if a.get("status") != b.get("status"):
        return {"where": "status", "tick": None, "n_fields": 1,
                "fields": [("status", a.get("status"), b.get("status"))], "parts": {}}
    if a.get("status") != "captured":
        return None  # skipped in both: nothing to compare (diff_labels counts these)
    parts: dict[str, dict] = {}
    for part in ("config", "init"):
        d = diff_record({part: a.get(part)}, {part: b.get(part)}, atol, ignore)
        if d:
            parts[part] = {"where": part, "tick": None, "fields": d[:max_fields],
                           "n_fields": len(d)}
    ta, tb = a.get("ticks", []), b.get("ticks", [])
    first, n_diff = None, 0
    for i in range(min(len(ta), len(tb))):
        d = diff_record(ta[i], tb[i], atol, ignore)
        if d:
            n_diff += 1
            if first is None:
                first = {"where": "ticks", "tick": i, "fields": d[:max_fields],
                         "n_fields": len(d)}
    if first is not None:
        first["n_ticks_differ"] = n_diff
        parts["ticks"] = first
    elif len(ta) != len(tb):
        parts["ticks"] = {"where": "ticks", "tick": min(len(ta), len(tb)), "n_fields": 1,
                          "fields": [("len(ticks)", len(ta), len(tb))]}
    rest = {k: v for k, v in a.items() if k not in ("config", "init", "ticks")}
    restb = {k: v for k, v in b.items() if k not in ("config", "init", "ticks")}
    d = diff_record(rest, restb, atol, ignore)
    if d:
        parts["final"] = {"where": "final", "tick": None, "fields": d[:max_fields],
                          "n_fields": len(d)}
    if not parts:
        return None
    r = dict(next(iter(parts.values())))  # config < init < ticks < final
    r["parts"] = parts
    return r


def _label_names(d: Path) -> set[str]:
    return {p.stem for p in d.glob("*.json")} - {"meta"}


def diff_labels(la: str, lb: str, atol: float = 0.0, root: Path = GOLDEN,
                quiet: bool = False, only: list[str] | None = None,
                ignore: tuple[str, ...] = ()) -> dict:
    """{scenario: diff_scenario result or None} for the scenarios in both labels (or `only`).
    A scenario in just one label is {"where": "missing", ...}. Raises FileNotFoundError when a
    label has no scenario files."""
    da, db = root / la, root / lb
    for lab, d in ((la, da), (lb, db)):
        if not d.is_dir() or not _label_names(d):
            raise FileNotFoundError(f"label {lab!r}: no scenario files in {d}")
    na, nb = _label_names(da), _label_names(db)
    names = sorted(only) if only else sorted(na | nb)
    result = {}
    for n in names:
        pa, pb = da / f"{n}.json", db / f"{n}.json"
        if not pa.exists() or not pb.exists():
            result[n] = {"where": "missing", "tick": None, "n_fields": 1,
                         "fields": [("exists", pa.exists(), pb.exists())], "parts": {}}
        else:
            result[n] = diff_scenario(json.loads(pa.read_text()), json.loads(pb.read_text()),
                                      atol, ignore=ignore)
    if not quiet:
        for n, r in result.items():
            if r is None:
                sa = json.loads((da / f"{n}.json").read_text()).get("status")
                print(f"{n:40s} same" + ("" if sa == "captured" else
                                         f"  ** {sa.upper()} IN BOTH: not compared **"))
            elif r["where"] == "missing":
                ea = r["fields"][0][1]
                print(f"{n:40s} MISSING in {lb if ea else la}")
            else:
                print(f"{n:40s} DIFF")
                for p in (r.get("parts") or {"": r}).values():
                    where = p["where"] + (f" tick {p['tick']}" if p.get("tick") is not None
                                          else "")
                    extra = (f", {p['n_ticks_differ']} steps differ" if "n_ticks_differ" in p
                             else "")
                    print(f"  at {where} ({p.get('n_fields', len(p['fields']))} fields{extra})")
                    for path, va, vb in p["fields"]:
                        print(f"    {path}: {va!r} != {vb!r}")
        ma, mb = da / "meta.json", db / "meta.json"
        if ma.exists() and mb.exists():
            xa, xb = json.loads(ma.read_text()), json.loads(mb.read_text())
            for k in ("git_head", "src_dirty", "versions", "kinematics_kernel", "threads",
                      "platform"):
                if xa.get(k) != xb.get(k):
                    print(f"  meta {k}: {xa.get(k)!r} != {xb.get(k)!r}")
    return result


def skipped_in_both(la: str, lb: str, res: dict, root: Path = GOLDEN) -> list[str]:
    out = []
    for n, r in res.items():
        if r is None and json.loads((root / la / f"{n}.json").read_text()).get(
                "status") != "captured":
            out.append(n)
    return out


def exit_code(la: str, lb: str, res: dict, allow_missing: bool = False,
              allow_skipped: bool = False, root: Path = GOLDEN) -> int:
    """0 all same; 1 a difference (or a scenario missing in one label, unless allowed);
    3 no difference but scenarios skipped in both labels (unless allowed)."""
    diffs = [n for n, r in res.items() if r is not None
             and not (allow_missing and r["where"] == "missing")]
    skipped = skipped_in_both(la, lb, res, root)
    n_same = sum(r is None for r in res.values()) - len(skipped)
    print(f"-- {n_same} same, {len(diffs)} differ, {len(skipped)} skipped in both"
          + (f", {sum(r is not None and r['where'] == 'missing' for r in res.values())} "
             "missing (allowed)" if allow_missing else ""))
    if diffs:
        return 1
    if skipped and not allow_skipped:
        print(f"-- not compared (skipped in both): {', '.join(skipped)}; "
              "pass --allow-skipped to accept")
        return 3
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("capture", help="run the scenarios, write outputs/golden/<label>/")
    c.add_argument("--label", required=True)
    c.add_argument("--only", default="", help="comma list of scenario names")
    c.add_argument("--ticks", type=int, default=None,
                   help="control steps per scenario (default: per scenario)")
    c.add_argument("--force", action="store_true",
                   help="replace an existing label (its scenario files are removed first)")
    d = sub.add_parser("diff", help="compare two labels (exit 1 on any difference, 2 on a "
                                    "missing label, 3 when scenarios are skipped in both)")
    d.add_argument("a")
    d.add_argument("b")
    d.add_argument("--atol", type=float, default=0.0, help="absolute tolerance (default exact)")
    d.add_argument("--only", default="", help="comma list: compare only these scenarios")
    d.add_argument("--ignore", action="append", default=[], metavar="PATHGLOB",
                   help="leave out fields whose path matches (fnmatch, e.g. 'config.*'); "
                        "repeatable")
    d.add_argument("--allow-missing", action="store_true",
                   help="a scenario present in only one label is not a failure")
    d.add_argument("--allow-skipped", action="store_true",
                   help="scenarios skipped in both labels are not a failure")
    s = sub.add_parser("selfcheck", help="capture twice into temp labels and diff")
    s.add_argument("--only", default="")
    s.add_argument("--ticks", type=int, default=None)
    s.add_argument("--keep", action="store_true", help="keep the two captures")
    s.add_argument("--allow-skipped", action="store_true")
    sub.add_parser("list", help="list the scenarios")
    r = sub.add_parser("_run", help=argparse.SUPPRESS)  # one scenario (subprocess)
    r.add_argument("name")
    r.add_argument("--out", required=True)
    r.add_argument("--ticks", type=int, default=None)
    a = ap.parse_args(argv)
    if a.cmd == "list":
        for n, (_, kw, t, g) in SCENARIOS.items():
            print(f"{n:40s} {t:4d} steps  {'genesis' if g else 'numpy  '}  {kw}")
        return 0
    if a.cmd == "_run":
        write_json(Path(a.out), run_scenario(a.name, a.ticks))
        return 0
    if a.cmd == "capture":
        capture(a.label, [x for x in a.only.split(",") if x] or None, a.ticks, force=a.force)
        return 0
    if a.cmd == "diff":
        only = [x for x in a.only.split(",") if x] or None
        try:
            res = diff_labels(a.a, a.b, a.atol, only=only, ignore=tuple(a.ignore))
        except FileNotFoundError as e:
            print(f"error: {e}", file=sys.stderr)
            return 2
        return exit_code(a.a, a.b, res, a.allow_missing, a.allow_skipped)
    # selfcheck
    only = [x for x in a.only.split(",") if x] or None
    tag = f"_selfcheck_{os.getpid()}"
    capture(tag + "_a", only, a.ticks)
    capture(tag + "_b", only, a.ticks)
    res = diff_labels(tag + "_a", tag + "_b")
    rc = exit_code(tag + "_a", tag + "_b", res, allow_skipped=a.allow_skipped)
    if not a.keep:
        import shutil
        for x in ("_a", "_b"):
            shutil.rmtree(GOLDEN / (tag + x), ignore_errors=True)
    else:
        print(f"kept {GOLDEN / (tag + '_a')} and {GOLDEN / (tag + '_b')}")
    return rc


if __name__ == "__main__":
    sys.exit(main())
