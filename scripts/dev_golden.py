#!/usr/bin/env python3
"""Behaviour capture for refactors (developer tool): record short scripted runs per control
step and compare two captures field by field.

  PYTHONPATH=src .venv/bin/python scripts/dev_golden.py capture --label base
  PYTHONPATH=src .venv/bin/python scripts/dev_golden.py capture --label new --only site_cad_dozer_kinematic
  PYTHONPATH=src .venv/bin/python scripts/dev_golden.py diff base new        # exit 1 on a difference
  PYTHONPATH=src .venv/bin/python scripts/dev_golden.py diff base new --only site_cad_dozer_kinematic
  PYTHONPATH=src .venv/bin/python scripts/dev_golden.py selfcheck            # determinism check
  PYTHONPATH=src .venv/bin/python scripts/dev_golden.py list
  PYTHONPATH=src .venv/bin/python scripts/dev_golden.py summary base         # what was reached

Outputs: outputs/golden/<label>/<scenario>.json (one record per control step) and meta.json
(git HEAD, versions, kernel, thread counts, platform, wall time per scenario). Each scenario
runs in its own Python process (no Genesis state shared between scenarios), fixed seed, on the CPU
except the gpu_* ones, at the production step size (step() with the control period, as the
run_* scripts). Floats are stored exactly (JSON writes repr); large arrays as sha256. No
wall-clock values in the scenario files. A scenario that cannot be built is recorded as
skipped with the reason (never faked).

The *_long scenarios run until loads have been dumped (truck beds, vessel tipping, trucks
leaving, blade raise). The draw_* scenarios add small cameras (render_mode sync, Mesa software
rendering) and record, per step, a sha256 of every display mesh drawn and of every frame; the
newer ones also the order of the drawing calls and the transforms of moved meshes. The draw_*
scenarios of the other render modes (deferred, split, async) also record the frame stamps and
the frames read back by the last flush.
The site_*_joint scenarios drive the site machines with joint-level commands (SiteJointBackend),
including a gap in which the command expires; scene_four_machines_reset and draw_scene_four_machines
drive the machines of a MachineScene the same way.
The *_reset scenarios run their steps, reset while a load is in the tool / vessel (or the blade
pushes) and run them again: --ticks counts per episode, "resets" holds the last record before
and the first after each reset. Other scenarios record more than the older ones: sensor taps
and extrinsics (*_taps), the bodies a LiDAR sees (*_lidar_objects), the contact, actuator and
grain summaries at the end, the fleet telemetry (*_telemetry, without its wall-clock columns).
*_taps and wl_*_lidar_objects configure a LiDAR; only the *_scans and *_joint_deferred /
*_joint_split scenarios record its scans, the images and the depth images. gpu_*: particles,
recorded by number, volumes and range; a run on the GPU need not repeat bit for bit.
`summary <label>` prints the phases, bed volumes and grain counts that a capture reached.

diff exit codes: 0 same; 1 a difference or a scenario missing in one label (--allow-missing);
2 a label with no scenario files; 3 no difference but scenarios skipped in both labels
(--allow-skipped). Every differing part (config, init, ticks, final) is reported; --ignore
PATHGLOB leaves fields out (paths: config.*, init.*, per-step fields as state.*, terrain.*,
..., final summary keys at top level). capture refuses an existing label unless --force.
"""
from __future__ import annotations

import argparse
import contextlib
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
import tempfile
import time
import traceback
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
GOLDEN = ROOT / "outputs" / "golden"
CONTROL_HZ = 20
SMALL_ARRAY = 64  # arrays up to this many elements are stored as values, larger as sha256
# wall-clock measurements inside the simulator's summaries / ground truth: not recorded
WALL_KEYS = {"activation_ms", "cohesion_wall_s", "drive_ms", "drive_ms_mean",
             "ms_per_tick", "activate_ms", "release_ms", "read_ms", "read_ms_mean"}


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


def patch_rec(patch, terrain) -> dict:
    """Particles: their number, volumes and the box around them. Values instead of a sha256: a run
    on the GPU need not repeat bit for bit."""
    pos = _np(patch.read_positions())
    return {"state": patch.state, "n_active": int(patch.n_active),
            "held_volume": float(patch.held_volume()),
            "in_bucket_volume": float(patch.in_bucket_volume),
            "dynamic_volume": float(terrain.dynamic_volume), "errors": patch.check(terrain),
            "low": pos.min(axis=0).tolist() if len(pos) else [],
            "high": pos.max(axis=0).tolist() if len(pos) else [],
            "mean": pos.mean(axis=0).tolist() if len(pos) else []}


def granular_rec(summary: dict | None) -> dict | None:
    """What a particle summary counted, without the wall-clock measurements."""
    if summary is None:
        return None
    out = {k: v for k, v in ser(summary).items() if k not in ("gpu_mem_mb", "patch", "proxies")}
    if "events" in out:  # an activation or release has its duration [ms] in the third place
        out["events"] = [[*e[:2], *e[3:]] if e[0] in ("activate", "release") else e
                         for e in out["events"]]
    return out


def sensor_frames_rec(be, cameras: bool, scans: bool) -> list[dict]:
    """Images, depth images and point clouds handed over since the last call."""
    got = (be.drain_frames() if cameras else []) + (be.drain_lidar() if scans else [])
    return [{"name": f.name, "stamp": ser(f.stamp), "frame_id": f.frame_id,
             "sha256": sha_array(_np(f.payload)), "shape": list(_np(f.payload).shape)}
            for f, _ in got]


def proxies_rec(proxies: dict) -> dict:
    """World pose of every tool proxy body (what the grains collide with)."""
    return {n: ser(px.pose()) for n, px in proxies.items()}


def lidar_objects_rec(o) -> dict:
    """A `LidarObjects` snapshot: the pose of every mesh instance, the spheres (grains), the
    vessel height fields and the boxes."""
    return {"meshes": [{"names": list(g.object_names()), "mesh": ser(g.mesh),
                        "T_sha256": sha_array(g.T)} for g in o.meshes],
            "n_spheres": o.n_spheres, "spheres_sha256": [sha_array(o.sph_c), sha_array(o.sph_r)],
            "fields": [{"T": ser(f.T), "height_sha256": sha_array(f.height),
                        "grid": [f.x0, f.y0, f.cell, f.thickness]} for f in o.fields],
            "boxes_sha256": [sha_array(a) for a in (o.box_c, o.box_R, o.box_h)]}


# what a scenario records on top of the older ones (kwarg `record`)
RECORDS = ("proxies", "lidar_objects", "taps", "summaries", "scans", "patch")


def _check_record(record: tuple, known: tuple) -> None:
    bad = set(record) - set(known)
    if bad:
        raise ValueError(f"unknown record {sorted(bad)} (choose from {known})")


# ---------------------------------------------------------------------------- drawing
CAMERA_RES = (160, 96)
SOFTWARE_GL = {"LIBGL_ALWAYS_SOFTWARE": "1", "GALLIUM_DRIVER": "llvmpipe"}


def mesh_sha(mesh) -> str:
    h = hashlib.sha256()
    for a in (mesh.vertices, mesh.faces, getattr(mesh.visual, "vertex_colors", None)):
        h.update(b"none" if a is None else sha_array(a).encode())
    return h.hexdigest()


class DrawLog:
    """Records the display meshes given to `marker_inplace.replace` (key -> [mesh sha256,
    transform sha256], or None for a removed one), in the scenario's own process. trace: also
    the calls in drawing order, each with what it did ("rewritten", "drawn", "removed"), and
    the transforms given to `Scene.update_debug_objects` (meshes moved, not replaced)."""

    def __init__(self, trace: bool = False) -> None:
        from coaria.backends import marker_inplace
        self.calls: dict[str, list] = {}
        self.order: list[str] | None = [] if trace else None
        orig = marker_inplace.replace

        def replace(scene, dbg, poses, key, mesh, T=None):
            self.calls.setdefault(key, []).append(
                None if mesh is None else
                [mesh_sha(mesh), None if T is None else sha_array(np_float(T))])
            done = orig(scene, dbg, poses, key, mesh, T)
            if self.order is not None:
                self.order.append(f"{key} {done}")
            return done
        marker_inplace.replace = replace
        if trace:
            import genesis as gs
            move = gs.Scene.update_debug_objects

            def update_debug_objects(scene, objs, poses):
                self.order.append(f"move {sha_array(np_float(poses))}")
                return move(scene, objs, poses)
            gs.Scene.update_debug_objects = update_debug_objects

    def take(self, frames: dict, stamps: dict | None = None, depths: dict | None = None) -> dict:
        """The meshes drawn since the last call and the sha256 of `frames` (name -> image);
        `stamps`: their acquisition times [ns], `depths`: depth images, recorded when given."""
        calls, self.calls = self.calls, {}
        rec = {"meshes": calls, "frames": {k: sha_array(_np(v)) for k, v in frames.items()}}
        if self.order is not None:
            rec["order"], self.order = self.order, []
        if stamps is not None:
            rec["stamps"] = {k: int(v) for k, v in stamps.items()}
        if depths is not None:
            rec["depths"] = {k: sha_array(_np(v)) for k, v in depths.items()}
        return rec


def np_float(x):
    import numpy as np
    return np.asarray(x, float)


def gl_info(cams) -> dict:
    """Vendor / renderer / version strings of the offscreen GL context (evidence of CPU GL)."""
    from OpenGL import GL

    from coaria.backends import gl_context
    r = gl_context._offscreen_renderer(cams)
    if r is None:
        return {"error": "no offscreen renderer"}
    r.make_current()
    try:
        return {k: GL.glGetString(getattr(GL, f"GL_{k.upper()}")).decode()
                for k in ("vendor", "renderer", "version")}
    finally:
        r.make_uncurrent()


# ---------------------------------------------------------------------------- wheel loader
def _wl_backend(motion: str, control_mode: str = "action", grains: int | None = 0,
                material: str = "soil", truck: bool = False, cameras: tuple = (),
                render: str = "sync", more: dict | None = None):
    """more: other fields of the configuration."""
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    common = {"scenery": True, "scenery_field": "pit", "plant": "cad",
              "render_mode": "deferred", "device": "cpu", "motion": motion,
              "grain_pool": grains, "seed": 0, "out_dir": str(GOLDEN / "_work" / "outputs")}
    if cameras:
        common.update(cameras=cameras, camera_res=CAMERA_RES, render_mode=render, camera_hz=5)
    common.update(more or {})
    params = None
    if truck:
        from coaria.backends.truck_scenario import truck_loading_config
        cfg, params = truck_loading_config("cad_wl", material, 2, truck="cad_truck", **common)
    else:
        cfg = GenesisWLConfig(model="cad_wl", material=material, control_mode=control_mode,
                              **common)
    return GenesisWheelLoaderBackend(cfg), params


def _episode_steps(episodes: int, ticks: int):
    """(episode, control step in it) of `episodes` runs of `ticks` steps."""
    return ((ep, k) for ep in range(episodes) for k in range(ticks))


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


def _mode_switch_inputs(k: int, segment: int) -> tuple[int, str, dict | None]:
    """(segment, control mode, inputs) of control step k: machine -> joint -> action ->
    machine, `segment` steps each. No command in the first 3 steps after a switch (the targets
    are held, the brakes act); the commands stay in force up to the next switch."""
    seg = min(k // segment, 3)
    j = k - seg * segment
    mode = ("machine", "joint", "action", "machine")[seg]
    if seg > 0 and j < 3:
        return seg, mode, None
    if mode == "machine":
        return seg, mode, _machine_inputs(j if seg == 0 else 40 + min(j, 39))
    if mode == "joint":
        return seg, mode, {"steer": 0.2, "boom": 0.2, "bucket": 0.3, "wheel": 2.0}
    return seg, mode, {"target_vehicle_velocity": 1.0, "target_articulation_angle": -0.2,
                       "target_boom_velocity": 0.15, "target_bucket_velocity": -0.2}


def run_wl_mode_switch(ticks: int) -> dict:
    """The dynamic wheel loader through every control mode while it moves (`set_control_mode`:
    dropped commands, held targets, actuator gains)."""
    from coaria.core.contracts import Action
    be, _ = _wl_backend("dynamic", "machine")
    steps = be.cfg.physics_hz // CONTROL_HZ
    be.connect()
    obs = be.reset(seed=0)
    out = {"config": ser(be.cfg), "steps_per_control": steps, "init": wl_record(be, obs),
           "ticks": []}
    sp, last = be.spec, 0
    for k in range(ticks):
        seg, mode, u = _mode_switch_inputs(k, max(ticks // 4, 1))
        if seg != last:
            be.set_control_mode(mode)
            last = seg
        st, sent = obs.stamp, None
        if u is not None and mode == "action":
            sent = Action(st, st.ns + 100_000_000, k + 1, **u)
            be.send_action(sent)
        elif u is not None:
            if mode == "joint":
                u = {sp.steer_joint: u["steer"], sp.boom_joint: u["boom"],
                     sp.bucket_joint: u["bucket"], **{n: u["wheel"] for n in sp.wheel_joints}}
            sent = be.schema.command(st, st.ns + 100_000_000, k + 1, **u)
            be.send_command(sent)
        obs = be.step(steps)
        out["ticks"].append({"k": k, "control_mode": be.control_mode, "schema_id": be.schema.id,
                             "sent": ser(sent), **wl_record(be, obs)})
    out["final"] = {"motion_summary": ser(be.motion_summary())}
    be.disconnect()
    return out


def wl_extra(be, record: tuple) -> dict:
    """The additional record fields of `record` (RECORDS) for the wheel loader."""
    rec = {}
    if "proxies" in record:
        rec["proxies"] = proxies_rec({} if be.proxy is None else {"bucket": be.proxy})
    if "lidar_objects" in record:
        rec["lidar_objects"] = lidar_objects_rec(be._lidar_objects())
    if "taps" in record:
        rec.update(taps=ser(be.sensor_taps()), eval_pose=ser(be.eval_pose()),
                   camera_extrinsics=ser(be.camera_extrinsics()),
                   lidar_extrinsics=ser(be.lidar_extrinsics()))
    if "scans" in record:
        rec["scans"] = sensor_frames_rec(be, False, True)
    if "patch" in record:
        rec["patch_state"] = patch_rec(be.patch, be.terrain)
    return rec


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
           material: str = "soil", truck: bool = False, cameras: tuple = (),
           render: str = "sync", trace: bool = False, episodes: int = 1,
           prepare: bool = False, record: tuple = (), depth: tuple = (),
           config: dict | None = None) -> dict:
    """episodes: runs of `ticks` steps with a reset in between. prepare: `prepare_next_tick`
    after every step, as the lockstep bridge does. record: additional fields (RECORDS). depth:
    cameras with a depth image. config: other fields of the configuration."""
    _check_record(record, RECORDS)
    log = DrawLog(trace) if cameras else None
    lidar = None
    if {"taps", "lidar_objects", "scans"} & set(record):  # 1 Hz: the scans are not looked at
        lidar = {"lidars": ("roof",), "lidar_hz": 10 if "scans" in record else 1,
                 "lidar_wait": True,
                 "lidar_objects": "all" if {"lidar_objects", "scans"} & set(record) else "off"}
    be, params = _wl_backend(motion, mode, grains, material, truck, cameras, render,
                             {**(lidar or {}), **({"depth_cameras": depth} if depth else {}),
                              **(config or {})})
    steps = be.cfg.physics_hz // CONTROL_HZ
    if truck:
        from coaria.backends.truck_scenario import make_policy
        pol = make_policy(be, params, CONTROL_HZ)
    elif mode == "action":
        pol = _wl_dig_policy(be)
    else:
        pol = None
    be.connect()
    if cameras:
        be.enable_frame_drain()
    if "scans" in record:
        be.enable_lidar_drain(64)
    obs = be.reset(seed=0)
    if pol is not None:
        pol.reset()
    out = {"config": ser(be.cfg), "grain_pool": be.cfg.grain_pool, "steps_per_control": steps,
           "init": {**wl_record(be, obs), **wl_extra(be, record)}, "ticks": []}

    def drawn():
        got = {f"{i}_{f.name}": f for i, (f, _) in enumerate(be.drain_frames())}
        return log.take({n: f.payload for n, f in got.items()},
                        None if render == "sync" else {n: f.stamp.ns for n, f in got.items()})
    if log:
        # async: the render worker process draws (its meshes are not seen here, its images are)
        out["gl"] = ({"error": "drawn by the render worker process"} if be.vis is None
                     else gl_info(be.vis.cams.values()))
        out["init"]["draw"] = drawn()
    S = be.schema
    for ep, k in _episode_steps(episodes, ticks):
        if ep > 0 and k == 0:
            before = {**wl_record(be, obs), **wl_extra(be, record)}
            obs = be.reset(seed=0)
            if pol is not None:
                pol.reset()
            out.setdefault("resets", []).append(
                {"before": before, "after": {**wl_record(be, obs), **wl_extra(be, record)}})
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
        if render == "async":  # when a frame comes back is wall-clock dependent: wait for it
            be.flush_render()
            obs = be.observe()
        rec = {"k": k, "sent": sent, **wl_record(be, obs), **wl_extra(be, record)}
        if episodes > 1:
            rec["episode"] = ep
        if pol is not None:
            rec["phase"] = getattr(pol, "phase", None)
        if log:
            rec["draw"] = drawn()
        if prepare:  # the terrain already shows the interaction of the next tick
            done = be.prepare_next_tick()
            rec["prepared"] = {"done": done, "gt": ser(be.ground_truth()),
                               "terrain": terrain_rec(be.terrain)}
        out["ticks"].append(rec)
    out["final"] = {"motion_summary": ser(be.motion_summary()),
                    "grain_stats": ser(be.grains.stats) if be.grains else None}
    if "summaries" in record:
        out["final"]["machine_contacts"] = ser(be.machine_contacts())
    if log and render != "sync":
        out["final"].update(flushed=be.flush_render(), draw=drawn())
        if episodes > 1:
            out["final"].update(drain_dropped=be.drain_dropped, reset_dropped=be.reset_dropped)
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


def _site_scenario(machine: str | None, motion: str, grains: int | None = 0,
                   package: str | None = None, cameras: tuple = (), render: str = "sync",
                   camera_hz: int = 5, lidar_objects: str = "off", **more):
    """(SiteConfig, policy) of a site machine or machine package, as run_site.py builds it.
    more: other fields of the configuration."""
    from coaria.backends.site_scenarios import build_scenario
    if package:
        from coaria.machines.package import add_machine_file
        machine = add_machine_file(ROOT / package).name
    return build_scenario(machine, cycles=3, motion=motion, grain_pool=grains,
                          render_mode=render if cameras else "deferred",
                          out_dir=str(GOLDEN / "_work" / "outputs"),
                          **{"scenery": True, "scenery_field": "pit", "device": "cpu",
                             "material": "crushed_stone", **more},
                          **({"cameras": cameras, "camera_res": CAMERA_RES,
                              "camera_hz": camera_hz} if cameras else {}),
                          **({} if lidar_objects == "off" else
                             {"lidar_objects": lidar_objects}))


def site_extra(sim, record: tuple) -> dict:
    """The additional record fields of `record` (RECORDS without "taps") for a site machine."""
    rec = {}
    if "proxies" in record:
        rec["proxies"] = proxies_rec(sim.proxies)
    if "lidar_objects" in record:
        rec["lidar_objects"] = lidar_objects_rec(sim.lidar_objects())
    if "patch" in record:
        rec["patch_state"] = patch_rec(sim.patch, sim.terrain)
    return rec


def run_site(ticks: int, machine: str | None, motion: str, grains: int | None = 0,
             package: str | None = None, cameras: tuple = (), render: str = "sync",
             camera_hz: int = 5, trace: bool = False, episodes: int = 1,
             record: tuple = (), config: dict | None = None) -> dict:
    """render "split" spreads the camera work over the step() calls, so the control period is
    then stepped tick by tick, as the realtime bridge does. episodes: runs of `ticks` steps
    with a reset (and a new policy) in between. record: additional fields (`site_extra`).
    config: other fields of the configuration."""
    from coaria.backends.genesis_site import SiteSimulator
    _check_record(record, ("proxies", "lidar_objects", "summaries", "patch"))

    def scenario():
        return _site_scenario(machine, motion, grains, package, cameras, render, camera_hz,
                              "all" if "lidar_objects" in record else "off",
                              **(config or {}))
    cfg, policy = scenario()
    log = DrawLog(trace) if cameras else None
    sim = SiteSimulator(cfg)
    steps = cfg.physics_hz // CONTROL_HZ
    st = sim.state()
    if sim.needs_scene:
        sim._build()  # as run_site.py: build before the loop
    out = {"config": ser(cfg), "machine": cfg.machine, "n_grains": sim.n_grains,
           "needs_scene": sim.needs_scene, "steps_per_control": steps,
           "init": {**site_record(sim, st), **site_extra(sim, record)}, "ticks": []}

    def drawn():
        return log.take(sim.frames, None if render == "sync" else sim.frame_stamps,
                        sim.depths if cfg.depth_cameras else None)
    if log:
        out["gl"] = gl_info(sim.cams.values())
        out["init"]["draw"] = drawn()
    for ep, k in _episode_steps(episodes, ticks):
        if ep > 0 and k == 0:
            before = {**site_record(sim, st), **site_extra(sim, record)}
            st = sim.reset()
            policy.reset()
            out.setdefault("resets", []).append(
                {"before": before, "after": {**site_record(sim, st), **site_extra(sim, record)}})
        cmd = policy.act(st)
        sim.send(cmd)
        if render == "split":
            for _ in range(steps):
                st = sim.step(1)
        else:
            st = sim.step(steps)
        rec = {"k": k, "phase": getattr(policy, "phase", None), **site_record(sim, st, cmd),
               **site_extra(sim, record)}
        if episodes > 1:
            rec["episode"] = ep
        if log:
            rec["draw"] = drawn()
        out["ticks"].append(rec)
    out["built"] = sim._built
    out["final"] = {"pool": ser(sim.pool_summary()) if sim.pool else None,
                    "dynamic": ser(sim.dynamic_summary()) if sim.physical else None}
    if "patch" in record:
        out["final"]["granular"] = granular_rec(sim.granular_summary())
    if "summaries" in record:
        out["final"]["work_contacts"] = ser(sim.work_contact_summary())
    if log and render != "sync":
        out["final"].update(flushed=sim.flush_render(), draw=drawn(),
                            discarded=sim.render_discarded)
    return out


def _site_joint_inputs(k: int, schema, drives: dict) -> dict | None:
    """Scripted joint-level inputs (site_joint_schema) for control step k, as fractions of the
    channel limits; `drives`: drive name -> side. None: no command is sent (steps 0-4: none
    yet; steps 90-109: the last one expires)."""
    if k < 5 or 90 <= k < 110:
        return None
    if k < 55:
        work, left, right = 0.4, 0.3, 0.3
    elif k < 90:
        work, left, right = -0.3, 0.1, 0.3
    else:
        work, left, right = 0.2, -0.3, -0.3
    frac = {n: left if side == "left" else right for n, side in drives.items()}
    out = {}
    for c in schema.inputs:
        f = frac.get(c.name, work)
        out[c.name] = f * (c.hi if f > 0 else -c.lo)
    return out


@contextlib.contextmanager
def _package_without_torque(package: str):
    """A temporary copy of a machine package whose torque-mode joint takes positions (the
    kinematic model applies no torques); the machine path is restored at the end."""
    import re
    import shutil

    from coaria.machines.package import ENV_VAR, MANIFEST
    old = os.environ.get(ENV_VAR)
    with tempfile.TemporaryDirectory(prefix="coaria_golden_") as tmp:
        d = Path(tmp) / "package"
        shutil.copytree(ROOT / package, d, ignore=shutil.ignore_patterns("__pycache__"))
        m = d / MANIFEST
        text, n = re.subn(r'(?m)^mode = "torque"', 'mode = "position"', m.read_text())
        if n != 1:
            raise ValueError(f"{package}: {n} torque-mode joints in the manifest, expected 1")
        m.write_text(text)
        try:
            yield str(d)
        finally:
            if old is None:
                os.environ.pop(ENV_VAR, None)
            else:
                os.environ[ENV_VAR] = old


def run_site_joint(ticks: int, machine: str | None, motion: str,
                   package: str | None = None, torque_as_position: bool = False,
                   record: tuple = (), grains: int | None = 0, cameras: tuple = (),
                   render: str = "sync", camera_hz: int = 5, episodes: int = 1,
                   config: dict | None = None) -> dict:
    """A site machine behind `SiteJointBackend`: joint-level commands, with a gap in which the
    command expires (`_site_joint_inputs`). torque_as_position: run a copy of `package` whose
    torque joint takes positions. record: "taps" adds `sensor_taps()`, "scans" the clouds of a
    roof LiDAR that sees everything. The images and depth images handed over are recorded.
    episodes: runs of `ticks` steps with a reset in between. config: other fields of the
    configuration."""
    _check_record(record, ("taps", "scans"))
    if torque_as_position:
        with _package_without_torque(package) as copy:
            return run_site_joint(ticks, machine, motion, copy, record=record)
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_joint import SiteJointBackend
    more = dict(config or {})
    if "scans" in record:
        more.update(lidars=("roof",), lidar_wait=True)
    cfg, _ = _site_scenario(machine, motion, grains, package, cameras, render, camera_hz,
                            "all" if "scans" in record else "off", **more)
    sim = SiteSimulator(cfg)
    be = SiteJointBackend(sim)
    drives = dict(zip(be.layout.names, be.layout.sides, strict=True))
    steps = cfg.physics_hz // CONTROL_HZ

    def extra():
        rec = {"taps": ser(be.sensor_taps())} if "taps" in record else {}
        if cameras or "scans" in record:
            rec["frames"] = sensor_frames_rec(be, bool(cameras), "scans" in record)
        return rec
    if cameras:
        be.enable_frame_drain()
    if "scans" in record:
        be.enable_lidar_drain(64)
    be.connect()
    obs = be.reset(seed=0)
    out = {"config": ser(cfg), "machine": cfg.machine, "schema_id": be.schema.id,
           "needs_scene": sim.needs_scene, "steps_per_control": steps,
           "init": {"obs": ser(obs), **site_record(sim, sim.state()), **extra()},
           "ticks": []}
    if cameras or "scans" in record:
        out["mounts"] = ser({"camera": be.camera_extrinsics(), "lidar": be.lidar_extrinsics(),
                             "intrinsics": be.camera_intrinsics()})
    for ep, k in _episode_steps(episodes, ticks):
        if ep > 0 and k == 0:
            obs = be.reset(seed=0)
            out.setdefault("resets", []).append({"obs": ser(obs), **extra()})
        inputs = _site_joint_inputs(k, be.schema, drives)
        sent = None
        if inputs is not None:
            st = obs.stamp
            sent = be.schema.command(st, st.ns + 100_000_000, k + 1, **inputs)
            be.send_command(sent)
        obs = be.step(steps)
        out["ticks"].append({"k": k, "sent": ser(sent), "obs": ser(obs),
                             **site_record(sim, sim.state(), sim.cmd), **extra()})
    out["final"] = {"dynamic": ser(sim.dynamic_summary()) if sim.physical else None}
    if cameras:
        out["final"].update(flushed=be.flush_render(), frames=sensor_frames_rec(be, True, False),
                            discarded=sim.render_discarded, reset_dropped=be.reset_dropped)
    be.disconnect()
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


def _wall_column(c: str) -> bool:
    """A `FleetTelemetry` column that is a wall-clock measurement."""
    return c.startswith(("dt_", "rtf_", "telemetry_")) or c in ("wall_step_s", "encode_s")


def run_fleet(ticks: int, motion: str, cameras: tuple = (), render: str = "sync",
              trace: bool = False, episodes: int = 1, grains: int | None = None,
              telemetry: bool = False, record: tuple = (), particles: str = "") -> dict:
    """episodes: runs of `ticks` steps with a reset in between. telemetry: a `FleetTelemetry`
    is attached (`on_tick`), its row and the excavator's total volume at every physics tick are
    recorded. record: additional fields ("proxies", "summaries", "patch"). particles: a profile of
    configs/granular, on the GPU."""
    from coaria.backends.genesis_fleet import FleetConfig, FleetSimulator
    from coaria.terrain.granular_profile import load_profile
    _check_record(record, ("proxies", "summaries", "patch"))
    work = GOLDEN / "_work" / "fleet"
    log = DrawLog(trace) if cameras else None
    cfg = FleetConfig(cameras=cameras, scenery=True, scenery_field="pit", shadow=True,
                      out_dir=str(work), render_mode=render if cameras else "deferred",
                      device="gpu" if particles else "cpu",
                      granular=load_profile(str(ROOT / f"configs/granular/{particles}.yaml"))
                      if particles else None, **({"camera_res": CAMERA_RES} if cameras else {}),
                      grain_pool=grains, material="crushed_stone", motion=motion,
                      policy="demo",
                      cell=0.2, excavator="cad_backhoe", loader="cad_wl", truck="cad_truck",
                      plant="cad", seed=0)
    sim = FleetSimulator(cfg)
    tel, totals = None, []
    if telemetry:
        from coaria.backends.fleet_telemetry import FleetTelemetry
        tel = FleetTelemetry(sim)

        def on_tick(sim):
            tel.on_tick(sim)
            totals.append(sim.exc.gt.total_volume)
        sim.on_tick = on_tick

    def state():
        extra = {"proxies": proxies_rec(sim.proxies)} if "proxies" in record else {}
        if "patch" in record:
            extra["patch_state"] = patch_rec(sim.patch, sim.terrain)
        return {**fleet_record(sim), **extra}
    out = {"config": ser(cfg), "on_tick": sim.on_tick is not None,
           "pool_n": sim.pool.n if sim.pool is not None else 0,
           "init": state(), "ticks": []}

    def drawn():
        return log.take(sim.frames, None if render == "sync" else sim.frame_stamps)
    for ep, k in _episode_steps(episodes, ticks):
        if ep > 0 and k == 0:
            before = state()
            sim.reset()
            out.setdefault("resets", []).append({"before": before, "after": state()})
        sim.step()
        rec = {"k": k, **state()}
        if episodes > 1:
            rec["episode"] = ep
        if tel is not None:
            row = tel.sample(sim, 1.0 / CONTROL_HZ)
            rec["telemetry"] = {c: ser(v) for c, v in row.items() if not _wall_column(c)}
            rec["exc_total_volume_ticks"] = list(totals)
            totals.clear()
        if log:
            if "gl" not in out:
                out["gl"] = gl_info(sim.cams.values())
            rec["draw"] = drawn()
        out["ticks"].append(rec)
    out["final"] = {"events": ser(sim.events)}
    if "summaries" in record:
        out["final"].update(dynamic=ser(sim.dynamic_summary()), pool=ser(sim.pool_summary()),
                            machine_contacts=ser(sim.machine_contacts()))
    if "patch" in record:
        out["final"]["granular"] = granular_rec(sim.granular_summary())
    if log and render != "sync":
        out["final"].update(flushed=sim.flush_render(), draw=drawn())
    return out


# ---------------------------------------------------------------------------- free scene
def _scene_inputs(k: int, machine) -> dict | None:
    """Inputs of one machine: tool down (an excavator curls its bucket, the others drive), tool
    up, back off; none in a gap in which the last command expires."""
    if 60 <= k < 66:
        return None
    phase = 0 if k < 60 else 1 if k < 110 else 2
    joints = getattr(machine.unit.spec, "joints", {})
    if "arm" in joints:
        frac = {joints["boom"]: (-0.5, 0.5, 0.0)[phase], joints["bucket"]: (0.4, 0.4, -0.5)[phase]}
    else:
        frac = {**dict.fromkeys(machine.work_joints, (-0.5, 0.5, 0.0)[phase]),
                **dict.fromkeys(machine.drives, (0.35, 0.0, -0.4)[phase])}
    return {c.name: f * (c.hi if f > 0 else -c.lo)
            for c in machine.schema.inputs for f in (frac.get(c.name, 0.0),)}


def haul_config(motion: str, **kw):
    """`MachineSceneConfig` of an excavator and a dump truck for `haul_inputs`."""
    from coaria.backends.genesis_site import Pile
    from coaria.backends.machine_scene import MachineEntry, MachineSceneConfig
    return MachineSceneConfig(
        machines=(MachineEntry("digger", "cad_backhoe20", (0.0, 0.0, 0.0), motion),
                  MachineEntry("truck", "cad_truck", (0.0, 5.0, 0.0), motion)),
        piles=(Pile((5.6, 0.0), 2.4, 1.5, 0.6),), **kw)


def trench_config(motion: str, **kw):
    """`MachineSceneConfig` of an excavator that digs a trench and fills a truck
    (`site_scenarios.trench_loading`)."""
    from coaria.backends.machine_scene import MachineEntry, MachineSceneConfig
    return MachineSceneConfig(
        machines=(MachineEntry("digger", "cad_backhoe20", (0.0, 0.0, 0.0), motion),
                  MachineEntry("truck", "cad_truck", (0.0, 5.7, math.pi), motion)),
        material="soil", cell=0.1, terrain_origin=(-7.0, -7.0), terrain_size=(20.0, 18.0),
        dig_area=(6.0, 0.0, 9.0, 4.0, 3.0), **kw)


def haul_inputs(k: int, scene) -> dict:
    """Inputs by machine of control step k: the excavator digs, swings and fills the bed (until
    14 s), the truck drives ahead (16 s), tips (21 s) and lowers its bed."""
    s = k / CONTROL_HZ
    digger, truck = scene.machines["digger"], scene.machines["truck"]
    out = {n: dict.fromkeys((c.name for c in m.schema.inputs), 0.0)
           for n, m in scene.machines.items()}
    lim = {c.name: c.hi for m in (digger, truck) for c in m.schema.inputs}
    if s < 14.0:
        joints, q = digger.unit.spec.joints, digger.unit.q
        level = q[joints["boom"]] + q[joints["arm"]] + 1.25  # the bucket keeps its load
        goal = ({"boom": -0.42, "arm": -0.2, "bucket": 0.4} if s < 2.5
                else {"boom": -0.3, "arm": -0.6, "bucket": level} if s < 4.0
                else {"boom": 0.45, "arm": -0.15, "bucket": level} if s < 7.5
                else {"boom": 0.45, "arm": -0.15 if s < 9.5 else 0.25, "bucket": level,
                      "swing": math.pi / 2} if s < 11.0
                else {"boom": 0.45, "arm": 0.25, "bucket": -0.4, "swing": math.pi / 2})
        for role, v in goal.items():
            j = joints[role]
            out["digger"][j] = min(max(3.0 * (v - q[j]), -lim[j]), lim[j])
    elif s < 16.0:
        out["truck"].update({d: 0.4 * lim[d] for d in truck.drives})
    else:
        (bed,) = truck.work_joints
        out["truck"][bed] = (-1.0 if s < 21.0 else 1.0) * lim[bed]
    return out


def run_scene(ticks: int, motion: str, cameras: tuple = (), render: str = "sync",
              episodes: int = 1, haul: bool = False, trench: bool = False, grains: int = 0,
              sensors: bool = False, **method) -> dict:
    """Four machines on one terrain, one model twice (`machine_scene.MachineScene`), with
    joint-level commands. haul: an excavator loads a dump truck, which carries and tips it.
    trench: an excavator digs a trench and fills a dump truck. sensors: LiDARs and sensor suites on two machines, their frames are recorded. method: other
    fields of the configuration."""
    from coaria.backends.genesis_site import Pile
    from coaria.backends.machine_scene import MachineEntry, MachineScene, MachineSceneConfig
    log = DrawLog(trace=True) if cameras else None
    cfg = MachineSceneConfig(
        machines=(MachineEntry("loader_1", "cad_wl", (-1.0, -7.0, 0.0), motion),
                  MachineEntry("digger_1", "cad_backhoe", (3.4, 2.5, 0.0), motion),
                  MachineEntry("digger_2", "cad_backhoe", (10.6, 2.5, math.pi), motion),
                  MachineEntry("dozer_1", "cad_dozer", (0.0, 9.0, 0.0), motion)),
        piles=(Pile((6.5, -7.0), 2.0, 1.1, 0.5), Pile((7.0, 2.5), 2.0, 1.1, 0.5),
               Pile((5.0, 9.0), 1.5, 0.8, 0.3)),
        out_dir=str(GOLDEN / "_work" / "scene"), cameras=cameras, camera_res=CAMERA_RES,
        render_mode=render, grain_pool=grains, **method)
    if haul:
        cfg = haul_config(motion, out_dir=cfg.out_dir, cameras=cameras, camera_res=CAMERA_RES,
                          render_mode=render, grain_pool=grains, **method)
    if trench:
        cfg = trench_config(motion, out_dir=cfg.out_dir, cameras=cameras, camera_res=CAMERA_RES,
                            render_mode=render, **method)
    if sensors:
        own = {"loader_1": {"lidars": ("roof", "rear"), "sensor_suite": "cad_wl_multi_sensor"},
               "digger_1": {"lidars": ("roof",), "sensor_suite": "cad_backhoe_basic"}}
        suites = ROOT / "configs" / "machine_io" / "suites"
        own = {n: {**kw, "sensor_suite": str(suites / f"{kw['sensor_suite']}.yaml")}
               for n, kw in own.items()}
        cfg = dataclasses.replace(cfg, lidar_wait=True, lidar_objects="scene", machines=tuple(
            dataclasses.replace(m, **own.get(m.name, {})) for m in cfg.machines))
    scene = MachineScene(cfg)
    scene.connect()

    def state(obs):
        return {"machines": {n: {"feedback": ser(o.machine), "state": ser(o.state),
                                 **({"sensors": ser(o.sensors)} if sensors else {})}
                             for n, o in obs.items()},
                "ground_truth": ser(scene.ground_truth()), "terrain": terrain_rec(scene.terrain),
                "total_volume": scene.total_volume(), "stamp": ser(scene.stamp())}

    def drawn():
        return log.take(scene.frames, scene.frame_stamps)
    obs = scene.observe()
    out = {"config": ser(cfg), "init": state(obs), "ticks": []}
    if log:
        out["gl"], out["init"]["draw"] = gl_info(scene._view.cams.values()), drawn()
    for ep, k in _episode_steps(episodes, ticks):
        if ep > 0 and k == 0:
            obs = scene.reset()
            out.setdefault("resets", []).append(state(obs))
        if trench:
            if k == 0:
                from coaria.backends.site_scenarios import trench_loading
                from coaria.policies.trench_loading import TrenchLoading
                policy = TrenchLoading({n: m.schema for n, m in scene.machines.items()},
                                       *trench_loading(cfg))
            for n, cmd in policy.act(obs).items():
                scene.machines[n].send_command(cmd)
        hauled = haul_inputs(k, scene) if haul else {}
        for n, m in () if trench else scene.machines.items():
            inputs = hauled[n] if haul else _scene_inputs(k, m)
            if inputs is not None:
                st = obs[n].stamp
                m.send_command(m.schema.command(st, st.ns + 100_000_000, k, **inputs))
        obs = scene.step(cfg.physics_hz // CONTROL_HZ)
        rec = {"k": k, "episode": ep, **state(obs)}
        if log:
            rec["draw"] = drawn()
        out["ticks"].append(rec)
    out["final"] = {"machine_contacts": ser(scene.machine_contacts())}
    if grains:
        out["final"]["grains"] = ser(scene.grain_summary())
    if log and render != "sync":
        out["final"].update(flushed=scene.flush_render(), draw=drawn())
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
    # long runs: until the loads are dumped (vessels, grain pool, dispatch)
    "wl_truck_loading_long": (run_wl, {"motion": "dynamic", "grains": None,
                                       "material": "crushed_stone", "truck": True}, 1560, True),
    "wl_truck_loading_kinematic_long": (
        run_wl, {"motion": "kinematic", "grains": None, "material": "crushed_stone",
                 "truck": True}, 1560, True),
    "site_cad_backhoe_dynamic_grains_long": (
        run_site, {"machine": "cad_backhoe", "motion": "dynamic", "grains": None}, 560, True),
    "site_cad_backhoe20_dynamic_grains_long": (
        run_site, {"machine": "cad_backhoe20", "motion": "dynamic", "grains": None}, 560, True),
    "site_cad_dozer_kinematic_long": (run_site, {"machine": "cad_dozer",
                                                 "motion": "kinematic"}, 960, False),
    "site_cad_dozer_dynamic_long": (run_site, {"machine": "cad_dozer", "motion": "dynamic"},
                                    1140, True),
    "site_cad_truck_kinematic_long": (run_site, {"machine": "cad_truck",
                                                 "motion": "kinematic"}, 1360, False),
    "site_cad_truck_dynamic_long": (run_site, {"machine": "cad_truck", "motion": "dynamic"},
                                    1360, True),
    "fleet_kinematic_long": (run_fleet, {"motion": "kinematic"}, 1600, True),
    "fleet_dynamic_long": (run_fleet, {"motion": "dynamic"}, 1600, True),
    # joint-level commands of the site machines (SiteJointBackend), with an expired command
    **{f"site_{m}_{motion}_joint": (run_site_joint, {"machine": m, "motion": motion}, 150,
                                    motion == "dynamic")
       for m in ("cad_backhoe", "cad_backhoe20", "cad_dozer", "cad_truck")
       for motion in ("kinematic", "dynamic")},
    # position / velocity / torque joints: the position and torque joints hold on expiry
    "site_pkg_sample_mucking_loader_dynamic_joint": (
        run_site_joint, {"machine": None, "motion": "dynamic",
                         "package": "examples/machine_package/sample_mucking_loader"}, 150, True),
    # drawing: display meshes and frames (small cameras, sync, software GL)
    "draw_wl_truck_loading": (run_wl, {"motion": "dynamic", "grains": None,
                                       "material": "crushed_stone", "truck": True,
                                       "cameras": ("truck_side", "bed")}, 620, True),
    # a material with display stones: the rocks on the terrain and on the payload
    "draw_wl_truck_loading_rocky": (run_wl, {"motion": "dynamic", "grains": 0,
                                             "material": "coarse_rock", "truck": True,
                                             "cameras": ("truck_side",)}, 240, True),
    "draw_site_cad_backhoe": (run_site, {"machine": "cad_backhoe", "motion": "kinematic",
                                         "grains": None, "cameras": ("side", "ego")}, 300, True),
    "draw_site_cad_truck": (run_site, {"machine": "cad_truck", "motion": "kinematic",
                                       "cameras": ("side",)}, 1200, True),
    "draw_fleet": (run_fleet, {"motion": "kinematic", "cameras": ("overview",)}, 520, True),
    # drawing, with the drawing order and the moved meshes (trace)
    "draw_site_cad_dozer": (run_site, {"machine": "cad_dozer", "motion": "kinematic",
                                       "cameras": ("side", "ego"), "trace": True}, 500, True),
    "draw_site_cad_backhoe20": (run_site, {"machine": "cad_backhoe20", "motion": "kinematic",
                                           "grains": None, "cameras": ("side", "ego"),
                                           "trace": True}, 420, True),
    "draw_site_cad_backhoe_dynamic": (run_site, {"machine": "cad_backhoe", "motion": "dynamic",
                                                 "grains": None, "cameras": ("side", "ego"),
                                                 "trace": True}, 300, True),
    "draw_site_cad_truck_dynamic": (run_site, {"machine": "cad_truck", "motion": "dynamic",
                                               "cameras": ("side", "ego"), "trace": True},
                                    1360, True),
    **{f"draw_wl_dig_{motion}": (run_wl, {"motion": motion, "grains": None,
                                          "material": "crushed_stone", "trace": True,
                                          "cameras": ("side", "ego")}, 360, True)
       for motion in ("kinematic", "dynamic")},
    "draw_fleet_dynamic": (run_fleet, {"motion": "dynamic", "trace": True,
                                       "cameras": ("overview", "ego_loader")}, 520, True),
    # drawing in the other render modes: images one render late, with their stamps
    "draw_site_cad_backhoe_deferred": (
        run_site, {"machine": "cad_backhoe", "motion": "kinematic", "grains": None,
                   "cameras": ("side", "ego"), "render": "deferred", "trace": True}, 300, True),
    "draw_site_cad_backhoe_split": (
        run_site, {"machine": "cad_backhoe", "motion": "kinematic", "grains": None,
                   "cameras": ("side", "ego"), "render": "split", "camera_hz": 20,
                   "trace": True}, 300, True),
    "draw_wl_dig_dynamic_deferred": (
        run_wl, {"motion": "dynamic", "grains": None, "material": "crushed_stone",
                 "cameras": ("side", "ego"), "render": "deferred", "trace": True}, 360, True),
    "draw_wl_truck_loading_async": (
        run_wl, {"motion": "dynamic", "grains": None, "material": "crushed_stone",
                 "truck": True, "cameras": ("truck_side",), "render": "async"}, 400, True),
    "draw_fleet_deferred": (run_fleet, {"motion": "kinematic", "cameras": ("overview",),
                                        "render": "deferred", "trace": True}, 200, True),
    # a scene of four machines, one model twice
    "scene_four_machines_reset": (run_scene, {"motion": "kinematic", "episodes": 2}, 140, False),
    "draw_scene_four_machines": (run_scene, {"motion": "kinematic", "render": "deferred",
                                             "cameras": ("overview", "ego_digger_2")}, 140, True),
    # two episodes: the steps count per episode, the reset comes with a loaded tool / vessel
    "wl_kinematic_grains_reset": (
        run_wl, {"motion": "kinematic", "grains": None, "material": "crushed_stone",
                 "episodes": 2, "record": ("proxies",)}, 125, True),
    "wl_dynamic_machine_reset": (run_wl, {"motion": "dynamic", "mode": "machine",
                                          "episodes": 2}, 100, True),
    "site_cad_backhoe_dynamic_grains_reset": (
        run_site, {"machine": "cad_backhoe", "motion": "dynamic", "grains": None,
                   "episodes": 2, "record": ("proxies", "summaries")}, 130, True),
    "site_cad_dozer_kinematic_reset": (run_site, {"machine": "cad_dozer", "motion": "kinematic",
                                                  "episodes": 2}, 120, False),
    "site_cad_truck_dynamic_reset": (run_site, {"machine": "cad_truck", "motion": "dynamic",
                                                "episodes": 2}, 380, True),
    **{f"fleet_{motion}_reset": (run_fleet, {"motion": motion, "episodes": 2,
                                             "record": ("proxies", "summaries")}, 135, True)
       for motion in ("kinematic", "dynamic")},
    # the terrain part of the next tick runs ahead of its command (lockstep bridge)
    "wl_dynamic_machine_prepared": (
        run_wl, {"motion": "dynamic", "mode": "machine", "grains": None,
                 "material": "crushed_stone", "prepare": True}, 140, True),
    "wl_dynamic_mode_switch": (run_wl_mode_switch, {}, 140, True),
    # machine I/O taps and the static mounts
    "wl_dynamic_machine_taps": (run_wl, {"motion": "dynamic", "mode": "machine",
                                         "cameras": ("ego",), "record": ("taps",)}, 140, True),
    **{f"site_{m}_{motion}_joint_taps": (
        run_site_joint, {"machine": m, "motion": motion, "record": ("taps",)}, 120,
        motion == "dynamic")
       for m in ("cad_backhoe", "cad_dozer", "cad_truck")
       for motion in ("kinematic", "dynamic")},
    # contact reports: the loader's bucket over the truck bed
    "wl_truck_loading_contacts": (
        run_wl, {"motion": "dynamic", "material": "crushed_stone", "truck": True,
                 "record": ("summaries",)}, 545, True),
    "wl_truck_loading_kinematic_contacts": (
        run_wl, {"motion": "kinematic", "material": "crushed_stone", "truck": True,
                 "record": ("summaries",)}, 480, True),
    **{f"fleet_{motion}_telemetry": (run_fleet, {"motion": motion, "telemetry": True,
                                                 "record": ("summaries",)}, 200, True)
       for motion in ("kinematic", "dynamic")},
    # grains from the dozer blade and from the tipping bed
    **{f"site_cad_dozer_{motion}_grains": (
        run_site, {"machine": "cad_dozer", "motion": motion, "grains": None,
                   "record": ("proxies", "summaries")}, 160, True)
       for motion in ("kinematic", "dynamic")},
    **{f"site_cad_truck_{motion}_grains_long": (
        run_site, {"machine": "cad_truck", "motion": motion, "grains": None,
                   "record": ("summaries",)}, 1130, True)
       for motion in ("kinematic", "dynamic")},
    "fleet_dynamic_no_pool": (run_fleet, {"motion": "dynamic", "grains": 0,
                                          "record": ("summaries",)}, 200, True),
    # the bodies a LiDAR sees: link meshes, grains, vessel load
    "wl_dynamic_lidar_objects": (
        run_wl, {"motion": "dynamic", "grains": None, "material": "crushed_stone",
                 "record": ("lidar_objects",)}, 160, True),
    "site_cad_backhoe_dynamic_lidar_objects": (
        run_site, {"machine": "cad_backhoe", "motion": "dynamic", "grains": None,
                   "record": ("lidar_objects",)}, 130, True),
    "site_cad_truck_dynamic_lidar_objects": (
        run_site, {"machine": "cad_truck", "motion": "dynamic",
                   "record": ("lidar_objects",)}, 380, True),
    # a custom machine on the kinematic path: position targets as rates, articulated travel
    "site_pkg_sample_mucking_loader_kinematic_joint": (
        run_site_joint, {"machine": None, "motion": "kinematic", "torque_as_position": True,
                         "package": "examples/machine_package/sample_mucking_loader"}, 150,
        False),
    # the four machines as simulated bodies
    "scene_four_machines_dynamic_reset": (run_scene, {"motion": "dynamic", "episodes": 2}, 140,
                                          True),
    "draw_scene_four_machines_dynamic": (
        run_scene, {"motion": "dynamic", "render": "deferred",
                    "cameras": ("overview", "ego_digger_2")}, 100, True),
    # an excavator fills a truck, which tips; the reset comes with a part of the load in the bed
    "scene_haul_reset": (run_scene, {"motion": "kinematic", "haul": True, "episodes": 2}, 390,
                         False),
    # an excavator digs a trench into the ground and fills a truck; the reset closes the trench
    "scene_trench_reset": (run_scene, {"motion": "kinematic", "trench": True, "episodes": 2}, 360,
                           False),
    "draw_scene_haul_dynamic": (run_scene, {"motion": "dynamic", "haul": True,
                                            "render": "deferred", "cameras": ("overview",)},
                                480, True),
    # rigid grains of every machine; the reset comes with grains in the air and in the tools
    "scene_four_machines_grains_reset": (run_scene, {"motion": "dynamic", "grains": 60,
                                                     "episodes": 2}, 100, True),
    "draw_scene_haul_grains": (run_scene, {"motion": "kinematic", "haul": True, "grains": 40,
                                           "render": "deferred", "cameras": ("overview",)},
                               420, True),
    "scene_four_machines_sensors_reset": (run_scene, {"motion": "dynamic", "sensors": True,
                                                      "episodes": 2}, 60, True),
    "scene_four_machines_wedge_isotropic_reset": (
        run_scene, {"motion": "dynamic", "resistance": "wedge", "relaxation": "isotropic",
                    "episodes": 2}, 140, True),
    # depth images, in every render mode; the reset drops the images still on their way
    **{f"draw_site_cad_backhoe_depth_{render}": (
        run_site, {"machine": "cad_backhoe", "motion": "dynamic", "grains": None,
                   "cameras": ("ego", "chase"), "render": render, "camera_hz": 20, "trace": True,
                   "episodes": 2, "config": {"depth_cameras": ("ego",)}}, 40, True)
       for render in ("sync", "deferred", "split")},
    "draw_wl_dig_depth": (
        run_wl, {"motion": "dynamic", "grains": None, "material": "crushed_stone",
                 "cameras": ("ego", "side"), "render": "deferred", "depth": ("ego",),
                 "trace": True}, 120, True),
    # the cameras that move with the machine; a drawn ground plane instead of the scenery
    "draw_site_cad_dozer_cameras": (
        run_site, {"machine": "cad_dozer", "motion": "dynamic", "grains": None, "trace": True,
                   "cameras": ("chase", "closeup", "cab", "orbit")}, 120, True),
    "draw_site_cad_truck_plain": (
        run_site, {"machine": "cad_truck", "motion": "dynamic", "trace": True, "grains": None,
                   "cameras": ("side",), "config": {"scenery": False}}, 120, True),
    "draw_site_cad_truck_cameras": (
        run_site, {"machine": "cad_truck", "motion": "dynamic", "trace": True,
                   "cameras": ("chase", "closeup", "cab", "orbit")}, 120, True),
    # the wheel loader with other options than the defaults
    "wl_dynamic_grains_simple_reset": (
        run_wl, {"motion": "dynamic", "grains": None, "material": "crushed_stone",
                 "episodes": 2, "config": {"resistance": "simple"}}, 180, True),
    "wl_dynamic_options": (
        run_wl, {"motion": "dynamic", "config": {
            "wheel_support": False, "substeps": 4, "terrain_hz": 10, "log_contacts": True}},
        180, True),
    "draw_wl_dig_kinematic_plain": (
        run_wl, {"motion": "kinematic", "cameras": ("side",), "trace": True,
                 "config": {"scenery": False, "shadow": False}}, 240, True),
    "draw_wl_dig_dynamic_cameras": (
        run_wl, {"motion": "dynamic", "grains": None, "material": "crushed_stone", "trace": True,
                 "cameras": ("cab", "chase", "closeup", "front", "ego"),
                 "config": {"render_quality": "balanced", "ego_mount": {
                     "parent": "base", "xyz": (0.4, 0.1, 3.0), "rpy_deg": (0.0, 15.0, 5.0),
                     "vfov_deg": 70.0}}}, 160, True),
    "draw_wl_truck_loading_kinematic_async": (
        run_wl, {"motion": "kinematic", "grains": None, "material": "crushed_stone",
                 "truck": True, "cameras": ("truck_side",), "render": "async"}, 400, True),
    "draw_wl_dig_deferred_reset": (
        run_wl, {"motion": "dynamic", "grains": None, "material": "crushed_stone",
                 "cameras": ("ego", "side"), "render": "deferred", "depth": ("ego",),
                 "trace": True, "episodes": 2}, 130, True),
    # LiDAR scans
    "wl_dynamic_scans": (run_wl, {"motion": "dynamic", "grains": None, "record": ("scans",),
                                  "material": "crushed_stone"}, 120, True),
    **{f"site_{m}_{motion}_joint_scans": (
        run_site_joint, {"machine": m, "motion": motion, "record": ("scans",), "episodes": 2},
        60, motion == "dynamic")
       for m in ("cad_backhoe", "cad_truck") for motion in ("kinematic", "dynamic")},
    # joint-level commands with every sensor, stepped as the bridge does
    **{f"draw_site_cad_backhoe_joint_{render}": (
        run_site_joint, {"machine": "cad_backhoe", "motion": "dynamic", "grains": None,
                         "record": ("scans", "taps"), "cameras": ("ego", "side"),
                         "render": render, "camera_hz": 20, "episodes": 2,
                         "config": {"depth_cameras": ("ego",)}}, 60, True)
       for render in ("deferred", "split")},
    # particles (GPU)
    **{f"gpu_wl_mpm_{name}": (
        run_wl, {"motion": motion, "material": "soil", "record": ("patch",),
                 "config": {"granular": "mpm", "granular_scene": "small_pile", "device": "gpu",
                            **more}}, ticks, True)
       for name, motion, ticks, more in (
           ("region", "kinematic", 200, {}),
           ("region_dynamic", "dynamic", 240, {}),
           ("face_region_dynamic", "dynamic", 240, {"granular_scene": "face"}),
           ("cut", "kinematic", 240, {"granular_scheme": "cut"}),
           ("cut_dynamic", "dynamic", 240, {"granular_scheme": "cut"}),
           ("cut_coarse_dynamic", "dynamic", 240, {"granular_scheme": "cut",
                                                   "granular_psize": 0.2}))},
    "gpu_wl_pbd_region_dynamic": (
        run_wl, {"motion": "dynamic", "material": "soil", "record": ("patch",),
                 "config": {"granular": "pbd", "granular_scene": "small_pile",
                            "device": "gpu"}}, 200, True),
    "gpu_wl_mpm_cut_reset": (  # reset with particles in the bucket
        run_wl, {"motion": "dynamic", "material": "soil", "record": ("patch",), "episodes": 2,
                 "config": {"granular": "mpm", "granular_scene": "small_pile",
                            "granular_scheme": "cut", "device": "gpu"}}, 140, True),
    "gpu_wl_mpm_region_scans": (
        run_wl, {"motion": "kinematic", "material": "soil", "record": ("patch", "scans"),
                 "config": {"granular": "mpm", "granular_scene": "small_pile",
                            "device": "gpu"}}, 120, True),
    **{f"gpu_draw_wl_mpm_{scheme}_{render}": (
        run_wl, {"motion": "dynamic", "material": "soil", "record": ("patch",),
                 "cameras": ("ego", "side"), "render": render,
                 "config": {"granular": "mpm", "granular_scene": "small_pile",
                            "granular_scheme": scheme, "device": "gpu"}}, 140, True)
       for scheme, render in (("cut", "sync"), ("region", "sync"), ("region", "async"))},
    **{f"gpu_site_{machine}_mpm_{scheme}{suffix}": (
        run_site, {"machine": machine, "motion": motion, "record": ("patch",),
                   "config": {"granular": "mpm", "granular_scheme": scheme, "device": "gpu"}},
        ticks, True)
       for machine, scheme, ticks in (("cad_backhoe", "region", 320), ("cad_backhoe", "cut", 320),
                                      ("cad_dozer", "region", 200), ("cad_dozer", "cut", 200),
                                      ("cad_truck", "region", 320))
       for motion, suffix in (("kinematic", ""), ("dynamic", "_dynamic"))},
    "gpu_site_cad_backhoe_mpm_region_reset": (
        run_site, {"machine": "cad_backhoe", "motion": "dynamic", "record": ("patch",),
                   "episodes": 2, "config": {"granular": "mpm", "device": "gpu"}}, 120, True),
    "gpu_site_cad_backhoe_mpm_region_scans": (
        run_site_joint, {"machine": "cad_backhoe", "motion": "dynamic", "record": ("scans",),
                         "config": {"granular": "mpm", "device": "gpu"}}, 80, True),
    **{f"gpu_draw_site_{machine}_mpm": (
        run_site, {"machine": machine, "motion": "dynamic", "record": ("patch",),
                   "cameras": ("ego", "side"),
                   "config": {"granular": "mpm", "granular_scheme": scheme, "device": "gpu"}},
        ticks, True)
       for machine, scheme, ticks in (("cad_backhoe", "region", 140), ("cad_dozer", "cut", 120),
                                      ("cad_truck", "region", 320))},
    **{f"gpu_fleet_mpm_{name}": (
        run_fleet, {"motion": motion, "grains": 0, "record": ("patch",), "particles": profile,
                    **more}, ticks, True)
       for name, motion, profile, ticks, more in (
           ("region_dynamic", "dynamic", "fleet_region", 280, {}),
           ("region", "kinematic", "fleet_region_0.1", 280, {}),
           ("cut_dynamic", "dynamic", "fleet_cut_0.1", 280, {}),
           ("region_dynamic_reset", "dynamic", "fleet_region_0.1", 90, {"episodes": 2}))},
    "gpu_draw_fleet_mpm_cut": (
        run_fleet, {"motion": "dynamic", "grains": 0, "record": ("patch",),
                    "particles": "fleet_cut_0.1", "cameras": ("overview", "ego_loader")}, 90, True),
    # the GPU without particles
    **{f"gpu_wl_{name}": (
        run_wl, {"motion": motion, "grains": grains, "config": {"device": "gpu"}}, 100, True)
       for name, motion, grains in (("dynamic", "dynamic", 0),
                                    ("dynamic_grains", "dynamic", 20),
                                    ("grains", "kinematic", 20))},
    **{f"gpu_site_{machine}_dynamic{suffix}": (
        run_site, {"machine": machine, "motion": "dynamic", "grains": grains,
                   "config": {"device": "gpu"}}, 100, True)
       for machine, suffix, grains in (("cad_backhoe", "_grains", 20), ("cad_dozer", "", 0),
                                       ("cad_truck", "", 0))},
}


def run_scenario(name: str, ticks: int | None = None) -> dict:
    """Run one scenario in this process; a scenario that cannot be built: status skipped."""
    fn, kw, default_ticks, genesis = SCENARIOS[name]
    n = default_ticks if ticks is None else ticks
    head = {"scenario": name, "ticks_requested": n, "control_hz": CONTROL_HZ,
            "needs_genesis": genesis}
    if kw.get("cameras"):
        os.environ.update(SOFTWARE_GL)  # before the GL context is made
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


# ---------------------------------------------------------------------------- summary
def _progress(t: dict) -> tuple[tuple, dict]:
    """(phases, loads) of one step record: loads are the payload / bed volumes [m3], the active
    grains and the grain counters."""
    vol: dict = {}
    if "exc" in t:
        phases = (f"exc:{t['exc']['phase']}", f"loader:{t['loader']['phase']}",
                  *(f"{tr['name']}:{tr['phase']}" for tr in t["trucks"]))
        vol.update({tr["name"]: tr["load"]["volume"] for tr in t["trucks"]})
        vol.update({k: v for k, v in t["stats"].items() if isinstance(v, float)})
    else:
        phases = (t.get("phase"),)
        vol["payload"] = t["terrain"]["payload_volume"]
        bed = t.get("truck_load") or t.get("vessel")
        if bed:
            vol["bed"] = bed["volume"]
    g = t.get("grains")
    if g:
        vol["grains"] = g["active"]
        vol.update({k: v for k, v in g["stats"].items() if isinstance(v, int) and v})
    return phases, vol


def summary(label: str, only: list[str] | None = None, root: Path = GOLDEN,
            verbose: bool = False) -> dict:
    """Per scenario: the steps, phases reached, and the maximum and last value of each load."""
    out = {}
    for n in only or sorted(_label_names(root / label)):
        d = json.loads((root / label / f"{n}.json").read_text())
        prog = [_progress(t) for t in d.get("ticks", [])]
        phases, peak, last = [], {}, None
        for k, (ph, vol) in enumerate(prog):
            for i, p in enumerate(ph):
                if p is not None and (last is None or p != last[i]) and p not in phases:
                    phases.append(p)
            for key, v in vol.items():
                peak[key] = max(v, peak.get(key, v))
            if verbose and ph != last:
                print(f"{n} step {k}: {ph} {vol}")
            last = ph
        out[n] = {"status": d.get("status"), "steps": len(prog), "phases": phases, "max": peak,
                  "end": prog[-1][1] if prog else {}}
        print(f"{n}: {out[n]['status']}, {len(prog)} steps")
        if any(phases):
            print(f"  phases: {', '.join(phases)}")
        print("  max/end: " + ", ".join(
            f"{k} {v:.4g}/{out[n]['end'].get(k, 0):.4g}" for k, v in peak.items()))
        if d.get("resets"):
            out[n]["resets"] = [_progress(r["before"])[1] for r in d["resets"]]
            for i, vol in enumerate(out[n]["resets"]):
                print(f"  reset {i + 1} at: " + ", ".join(f"{k} {v:.4g}" for k, v in vol.items()))
        if "gl" in d:
            draws = [t["draw"] for t in d["ticks"]]
            # a key with only removals (mesh None) was not drawn
            keys = sorted({k for r in draws for k, v in r["meshes"].items()
                           if not k[-1].isdigit() and any(x is not None for x in v)})
            out[n]["drawn"] = keys
            shas = {v for r in draws for v in r["frames"].values()}
            print(f"  gl: {d['gl'].get('renderer')}; meshes drawn (besides tiles): "
                  f"{', '.join(keys)}; distinct frames: {len(shas)}")
    return out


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
                   help="control steps per scenario, per episode in the *_reset ones "
                        "(default: per scenario)")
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
    y = sub.add_parser("summary", help="phases, loads and grain counts reached in a label")
    y.add_argument("label")
    y.add_argument("--only", default="", help="comma list of scenario names")
    y.add_argument("--verbose", action="store_true", help="print every phase change")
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
    if a.cmd == "summary":
        if not (GOLDEN / a.label).is_dir():
            print(f"error: no label {a.label!r} in {GOLDEN}", file=sys.stderr)
            return 2
        only = [x for x in a.only.split(",") if x] or None
        missing = sorted(set(only or ()) - _label_names(GOLDEN / a.label))
        if missing:
            print(f"error: label {a.label!r} has no scenario {', '.join(missing)}",
                  file=sys.stderr)
            return 2
        summary(a.label, only, verbose=a.verbose)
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
