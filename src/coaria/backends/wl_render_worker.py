"""Asynchronous rendering for the Genesis wheel loader: cameras rendered in a worker process.

The worker is a separate interpreter (`python -m coaria.backends.wl_render_worker`, connected
by a socket pair): multiprocessing "spawn" would re-import the caller's main script, and fork is
unsafe with Genesis / GL state.

Why a process (not a thread): Genesis / pyrender thread safety is unverified, the OpenGL context
is bound to the thread that created it, and Python threads would contend for the GIL. The
worker owns a visual-only Genesis scene (same URDF, rock meshes, scenery; never stepped) and
draws the state snapshots it receives; the physics scene has no cameras and no display meshes.

Protocol (one snapshot in flight at most):
- The physics process submits a snapshot only when the worker is idle, i.e. after it has
  received the previous frame. Large data goes through shared memory: the terrain heights
  (written by the physics process while the worker is idle) and one RGB buffer per camera
  (written by the worker, copied out by the physics process when the "frame" message arrives).
  The pipe carries only small messages (robot qpos, rock poses, camera poses, stamps).
- The frame carries the stamp of its snapshot: the acquisition time in the sim clock domain,
  which is earlier than the observation that delivers it (latency of one render).
- Lockstep / recording (`render_wait=True`): at each camera tick the physics process waits for
  the previous frame before submitting, so no frame is lost; physics and rendering of the
  previous frame overlap. Realtime (`render_wait=False`): if the worker is busy the camera tick
  is skipped (latest wins, counted in `skipped`).
"""
from __future__ import annotations

import contextlib
import os
import socket
import subprocess
import sys
import time
import traceback
from dataclasses import replace
from multiprocessing import shared_memory
from multiprocessing.connection import Connection
from pathlib import Path

import numpy as np


def _attach(name: str):
    from multiprocessing import resource_tracker
    shm = shared_memory.SharedMemory(name=name)
    # Python < 3.13 registers attached segments too; only the owner (physics process) unlinks
    resource_tracker.unregister(shm._name, "shared_memory")
    return shm


class AsyncRenderer:
    """Physics-process side of the render worker."""

    def __init__(self, cfg, height_shape: tuple[int, int]) -> None:
        self.cfg = cfg
        w, h = cfg.camera_res
        self._shm = [shared_memory.SharedMemory(create=True, size=8 * int(np.prod(height_shape)))]
        self.height = np.ndarray(height_shape, np.float64, buffer=self._shm[0].buf)
        self.frames: dict[str, np.ndarray] = {}
        names = {}
        for cam in cfg.cameras:
            s = shared_memory.SharedMemory(create=True, size=h * w * 3)
            self._shm.append(s)
            names[cam] = s.name
            self.frames[cam] = np.ndarray((h, w, 3), np.uint8, buffer=s.buf)
        # depth images: one float32 buffer per depth camera, written by the worker
        # with the RGB of the same render, copied out by poll()
        self.depth: dict[str, np.ndarray] = {}
        self._depth_out: dict[str, np.ndarray] = {}
        depth_names = {}
        for cam in getattr(cfg, "depth_cameras", ()):
            s = shared_memory.SharedMemory(create=True, size=h * w * 4)
            self._shm.append(s)
            depth_names[cam] = s.name
            self.depth[cam] = np.ndarray((h, w), np.float32, buffer=s.buf)
        mine, theirs = socket.socketpair()
        env = dict(os.environ)
        src = str(Path(__file__).resolve().parents[2])  # the directory holding `coaria`
        env["PYTHONPATH"] = src + os.pathsep + env.get("PYTHONPATH", "")
        self._proc = subprocess.Popen(
            [sys.executable, "-m", "coaria.backends.wl_render_worker", str(theirs.fileno())],
            pass_fds=(theirs.fileno(),), env=env)
        theirs.close()
        self._conn = Connection(mine.detach())
        self._conn.send((cfg, self._shm[0].name, tuple(height_shape), names, depth_names))
        self.ready = False
        self.busy = False
        self.build_s = float("nan")
        self._seq = 0
        self._t_submit = 0.0
        self.stats = {"submitted": 0, "delivered": 0, "skipped": 0}
        self.worker_ms: list[float] = []
        self.latency_ms: list[float] = []
        # per delivered frame: worker `vis.render` (includes the GPU->CPU readback,
        # glReadPixels, not separated), worker copy into the shared memory, and this process's
        # copy out of it in poll()
        self.render_ms: list[float] = []
        self.shm_write_ms: list[float] = []
        self.poll_copy_ms: list[float] = []
        self.last_submit_t = 0.0  # perf_counter of the submit of the frame poll() returned last

    def _recv(self, timeout: float):
        if not self._conn.poll(timeout):
            return None
        try:
            msg = self._conn.recv()
        except EOFError as e:
            raise RuntimeError("render worker exited") from e
        if msg[0] == "error":
            raise RuntimeError("render worker failed:\n" + msg[1])
        return msg

    def wait_ready(self, timeout: float = 600.0) -> None:
        if self.ready:
            return
        msg = self._recv(timeout)
        if msg is None or msg[0] != "ready":
            raise TimeoutError(f"render worker not ready after {timeout} s")
        self.build_s = msg[1]
        self.ready = True

    def submit(self, snapshot: dict) -> None:
        """Send a snapshot. Only when idle: the shared buffers belong to the worker until the
        frame comes back."""
        if not self.ready or self.busy:
            raise RuntimeError("render worker not ready or busy")
        self._seq += 1
        snapshot["seq"] = self._seq
        self._t_submit = time.perf_counter()
        self._conn.send(snapshot)
        self.busy = True
        self.stats["submitted"] += 1

    def poll(self, timeout: float = 0.0):
        """The finished frame as (frames copy, stamp_ns, epoch), or None if still rendering."""
        if not self.busy:
            return None
        msg = self._recv(timeout)
        if msg is None:
            return None
        _, seq, stamp_ns, epoch, worker_ms, render_ms, shm_ms = msg
        if seq != self._seq:
            raise RuntimeError(f"render worker answered frame {seq}, expected {self._seq}")
        t = time.perf_counter()
        frames = {name: a.copy() for name, a in self.frames.items()}
        # the depth of the same render (new arrays: the shared buffers are rewritten)
        self._depth_out = {name: a.copy() for name, a in self.depth.items()}
        self.poll_copy_ms.append(1e3 * (time.perf_counter() - t))
        self.render_ms.append(render_ms)
        self.shm_write_ms.append(shm_ms)
        self.last_submit_t = self._t_submit
        self.busy = False
        self.stats["delivered"] += 1
        self.worker_ms.append(worker_ms)
        self.latency_ms.append(1e3 * (time.perf_counter() - self._t_submit))
        return frames, stamp_ns, epoch

    def take_depths(self) -> dict[str, np.ndarray]:
        """The depth images of the frame poll() returned last, once."""
        out, self._depth_out = self._depth_out, {}
        return out

    def wait(self, timeout: float = 120.0):
        """Block until the in-flight frame is back (None if nothing was in flight)."""
        if not self.busy:
            return None
        out = self.poll(timeout)
        if out is None:
            raise TimeoutError(f"render worker did not answer within {timeout} s")
        return out

    def summary(self) -> dict:
        def pct(a, q):
            return round(float(np.percentile(a, q)), 1) if a else None

        def mean(a, nd=1):
            return round(float(np.mean(a)), nd) if a else None
        return {**self.stats, "build_s": round(self.build_s, 1),
                "worker_ms_mean": round(float(np.mean(self.worker_ms)), 1) if self.worker_ms else None,
                "worker_ms_p99": pct(self.worker_ms, 99),
                "latency_ms_mean": round(float(np.mean(self.latency_ms)), 1) if self.latency_ms else None,
                "latency_ms_p99": pct(self.latency_ms, 99),
                "render_ms_mean": mean(self.render_ms), "render_ms_p99": pct(self.render_ms, 99),
                "shm_write_ms_mean": mean(self.shm_write_ms, 3),
                "poll_copy_ms_mean": mean(self.poll_copy_ms, 3)}

    def close(self) -> None:
        with contextlib.suppress(OSError):
            if self._proc.poll() is None:
                self._conn.send(None)
        try:
            self._proc.wait(10)
        except subprocess.TimeoutExpired:
            self._proc.terminate()
            self._proc.wait(5)
        self._conn.close()
        self.frames.clear()
        self.depth.clear()
        self._depth_out = {}
        self.height = None
        for s in self._shm:
            s.close()
            s.unlink()
        self._shm = []


class _RockShim:
    """What GrainPool needs from a backend, for building the same grain entities (display)."""

    def __init__(self, cfg, material, scene) -> None:
        self.cfg, self.material, self.scene = cfg, material, scene
        self._tick = 0


def _worker_main(cfg, conn, height_name: str, height_shape, frame_names: dict,
                 depth_names: dict | None = None) -> None:
    try:
        t0 = time.perf_counter()
        import genesis as gs

        from coaria.backends.parts.grain_pool import EntityVisibility, GrainPool
        from coaria.backends.parts.util import _disable_marker_xray
        from coaria.backends.render_setup import quality_of, scene_kwargs, vis_options
        from coaria.backends.wl_visuals import WLVisuals, machine_qpos
        from coaria.robots.dump_truck import pose_matrix
        from coaria.robots.wheel_loader import MODELS
        from coaria.terrain.heightfield import MATERIALS, BucketPose, HeightfieldTerrain
        from coaria.terrain.vessel import VesselLoad

        # own output dir: the physics process writes the same URDF / rock files concurrently
        wcfg = replace(cfg, out_dir=str(Path(cfg.out_dir) / "render_worker"))
        spec = MODELS[cfg.model]
        material = MATERIALS[cfg.material]
        # cfg is the physics process's resolved config: grain_pool is an int
        n_grains = int(cfg.grain_pool or 0)
        gs.init(backend=gs.cpu, logging_level="warning", seed=cfg.seed)
        _disable_marker_xray()
        scene = gs.Scene(
            vis_options=vis_options(quality_of(cfg)),
            **scene_kwargs(quality_of(cfg)),
            show_viewer=False)
        scene.add_entity(gs.morphs.Plane(visualization=not cfg.scenery))
        urdf = spec.urdf_path(Path(wcfg.out_dir) / "urdf",
                              hollow_bucket=bool(n_grains) or cfg.granular != "t0")
        robot = scene.add_entity(gs.morphs.URDF(file=str(urdf), pos=(0, 0, spec.spawn_height)))
        rocks = GrainPool(_RockShim(wcfg, material, scene), n_grains) if n_grains else None
        truck_T = pose_matrix(*cfg.truck_pose)
        vis = WLVisuals(scene, cfg, spec, material, truck_T)
        vis.add_cameras()
        scene.build()
        solver = scene.sim.rigid_solver
        rock_links = np.array([e.base_link.idx for e in rocks.entities]) if rocks else None
        rock_vis = EntityVisibility(scene, rocks.entities) \
            if rocks is not None and cfg.hide_parked_grains else None
        vis.setup()
        terrain = HeightfieldTerrain(cfg.terrain_size[0], cfg.terrain_size[1], cfg.cell,
                                     cfg.terrain_origin, material)
        truck = VesselLoad(cfg.truck.bed_box, material) if cfg.truck is not None else None
        shm_h = _attach(height_name)
        height = np.ndarray(height_shape, np.float64, buffer=shm_h.buf)
        shm_f = {n: _attach(s) for n, s in frame_names.items()}
        w, h = cfg.camera_res
        out = {n: np.ndarray((h, w, 3), np.uint8, buffer=s.buf) for n, s in shm_f.items()}
        shm_d = {n: _attach(s) for n, s in (depth_names or {}).items()}
        out_d = {n: np.ndarray((h, w), np.float32, buffer=s.buf) for n, s in shm_d.items()}
        # warm-up: compile shaders and upload the static meshes before the first real frame
        vis.render({n: (np.array([0.0, -15.0, 5.0]), np.zeros(3)) for n in cfg.cameras}, True)
        conn.send(("ready", time.perf_counter() - t0))
        while True:
            snap = conn.recv()
            if snap is None:
                break
            t1 = time.perf_counter()
            robot.set_qpos(machine_qpos(robot, snap["machine"]))
            if rocks is not None and snap["grains"] is not None:
                pos, quat, active = snap["grains"]
                solver.set_base_links_pos(pos, rock_links)
                solver.set_base_links_quat(quat, rock_links)
                if rock_vis is not None:
                    rock_vis.apply(active)
            if snap["force"] or snap["terrain_rev"] != terrain.revision:
                terrain.height[...] = height
            terrain.revision = snap["terrain_rev"]
            terrain.payload_volume = snap["payload_volume"]
            if truck is not None and snap["truck"] is not None:
                truck.hf.revision, truck.hf.height[...] = snap["truck"]
            if snap["force"]:
                vis.invalidate()
            R, o = snap["bucket"]
            vis.draw(terrain, BucketPose(o, R), truck, snap["now"], force=snap["force"])
            t2 = time.perf_counter()
            frames = vis.render(snap["cams"], sync_scene=True)
            t3 = time.perf_counter()
            for n, rgb in frames.items():
                out[n][...] = rgb
            for n, a in out_d.items():
                d = vis.pipe.take_depth(n)
                if d is None:
                    raise RuntimeError(f"depth camera {n!r}: no depth image with the frame")
                a[...] = d
            t4 = time.perf_counter()
            conn.send(("frame", snap["seq"], snap["stamp_ns"], snap["epoch"], 1e3 * (t4 - t1),
                       1e3 * (t3 - t2), 1e3 * (t4 - t3)))
        for s in (shm_h, *shm_f.values(), *shm_d.values()):
            s.close()
    except Exception:  # noqa: BLE001 - any failure is reported to the physics process
        with contextlib.suppress(OSError):
            conn.send(("error", traceback.format_exc()))
    finally:
        conn.close()


if __name__ == "__main__":
    _conn = Connection(int(sys.argv[1]))
    _cfg, _height_name, _height_shape, _frame_names, _depth_names = _conn.recv()
    _worker_main(_cfg, _conn, _height_name, _height_shape, _frame_names, _depth_names)
