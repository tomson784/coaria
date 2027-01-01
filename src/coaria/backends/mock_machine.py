"""Mock wheel loader driven by machine-level commands; no physics engine.

The drive model (`coaria.machines.wheel_loader`) turns the inputs into actuator demands; this
mock integrates them trivially: point-mass speed along the heading, joint angles from the rate
demands within fixed limits, no loads (pump at standby pressure). Same command rules as a real
receiver: schema, clock / epoch, expiry, increasing sequence. On expiry the schema's fallback
inputs are applied and `command_state` is EXPIRED (simulation convention).

For the machine I/O sensor models the mock also integrates a planar pose of the rear
body (rear-axle point, articulated kinematics with the cad_wl lengths, no slip, flat
ground at z = 0) and exposes it through the PRIVILEGED `sensor_taps()` / `ground_truth()`
accessors (sensor sampler and evaluation only; never algorithm inputs). `observe()` is
unchanged and carries no pose.

Opt-in synthetic cameras (`cameras=("ego", ...)`; for the bridge's sensor tests): an
rgb8 frame of `camera_res` every 1 / camera_hz s of simulation time (and at reset), whose pixels
encode where it came from: R = tick & 255, G = (tick >> 8) & 255, B = epoch & 255, and pixel
(0, 0) channel 0..2 repeated over the image. No scene is drawn. Same hand-over as the Genesis
backend: `observe().sensors` (latest per camera), `enable_frame_drain` / `drain_frames`
(every frame), `camera_intrinsics`, `camera_extrinsics` (nominal cad_wl ego mount), `flush_render`.
`camera_async=True` emulates the Genesis async renderer in lockstep: a frame comes back at the
next camera tick (one render late) or at `flush_render()`; a reset drops the frame still "in
flight" (counted in `reset_dropped`) and delivers its own frame at once.

Opt-in synthetic LiDAR (`lidars=("roof", ...)`; for the bridge's LiDAR tests): every
1 / lidar_hz s of simulation time (not at reset: the first scan is at the first LiDAR tick) a
cloud of the pattern's rays intersected analytically with the flat ground z = 0, from a level
sensor MOCK_LIDAR_HEIGHT above the rear-axle point. On flat ground the cloud in the LiDAR
frame does not depend on the pose, so it is the same (read-only) array every scan; the
stamp, epoch and sequence differ. Same hand-over as the other backends: `enable_lidar_drain` /
`drain_lidar` / `flush_lidar` / `lidar_extrinsics` (nominal mount on rear_body).
`lidar_async=True` emulates the LiDAR worker: a scan comes back at the next `step()` or at
`flush_lidar()`; a reset drops it (counted in `lidar_reset_dropped`). `lidar_fields="xyzirt"`: (M, 6) "xyzirt_f32" clouds with the ring (channel index) and time
(azimuth index / n_azimuth / lidar_hz) of each ray, as the LiDAR model. `lidar_hz` <= 10
(`lidar_model.MAX_LIDAR_HZ_3D`, as the other backends).
"""
from __future__ import annotations

import math
import time
from collections import deque

from coaria.core.contracts import (
    Capabilities,
    ClockDomain,
    Observation,
    RobotState,
    SensorFrame,
    Stamp,
)
from coaria.core.machine import (
    WHEEL_LOADER_SCHEMA,
    CommandState,
    MachineCommand,
    MachineFeedback,
    validate_command,
)
from coaria.machines.wheel_loader import (
    ARTICULATION_LIMIT_RAD,
    WheelLoaderDrive,
    WheelLoaderDriveParams,
    longitudinal_step,
)

# Dimensions of the public CAD wheel loader cad_wl, as plain constants (the Mock does not read
# assets/models): its URDF (assets/models/wheel_loader_description) as the simulator
# copy has it (coaria.robots.wheel_loader.MODELS["cad_wl"]; checked 2026-12-19, also against
# coaria.machines.wheel_loader_io.geometry_from_model("cad_wl") = 1.65 / 1.65 m).
# rear axle -> hinge, hinge -> front axle (m): articulation_joint x, front wheel joints x
MOCK_GEOMETRY = (1.65, 1.65)
MOCK_CAMERA_VFOV_DEG = 55.0  # synthetic cameras: pinhole intrinsics only
# boom pivot in the front-body frame (hinge point on the ground): boom_joint 1.05 m ahead of the
# hinge, 1.0 m above it; the hinge is 1.15 m above the ground (wheel radius 0.8 + 0.35)
BOOM_PIVOT = (1.05, 0.0, 2.15)  # approximation for sensor mounts only
BOOM_LENGTH = 2.60  # boom pivot -> bucket pin, |(1.95, -1.72)| m (taken along the boom x axis)
MOCK_LIDAR_HEIGHT = 2.5  # synthetic LiDAR: level sensor above the rear-axle ground point (m)

JOINT_LIMITS = {  # rad
    "articulation": (-ARTICULATION_LIMIT_RAD, ARTICULATION_LIMIT_RAD),
    "boom": (-0.9, 1.0),
    "bucket": (-1.0, 0.8),
}


def _clamp(x: float, lo: float, hi: float) -> float:
    return min(hi, max(lo, x))


class MockMachineBackend:
    capabilities = Capabilities("mock_machine", simulation=True, can_step=True, can_reset=True,
                                state_source="ideal")
    schema = WHEEL_LOADER_SCHEMA

    def __init__(self, tick_ns: int = 10_000_000,
                 params: WheelLoaderDriveParams | None = None, *,
                 cameras: tuple[str, ...] = (), camera_hz: int = 20,
                 camera_res: tuple[int, int] = (32, 24), camera_async: bool = False,
                 depth_cameras: tuple[str, ...] = (),
                 lidars: tuple[str, ...] = (), lidar_hz: int = 10,
                 lidar_pattern: str = "generic16", lidar_async: bool = False,
                 lidar_fields: str = "xyzi") -> None:
        if type(tick_ns) is not int or tick_ns <= 0:
            raise ValueError("tick_ns must be a positive integer")
        self.tick_ns = tick_ns
        self.drive = WheelLoaderDrive(params)
        self.cameras = tuple(cameras)
        self.camera_res = (int(camera_res[0]), int(camera_res[1]))
        self._cam_every = 0
        if self.cameras:
            if 1_000_000_000 % tick_ns or camera_hz <= 0 \
                    or (1_000_000_000 // tick_ns) % camera_hz:
                raise ValueError("camera_hz must divide the physics rate")
            if min(self.camera_res) < 1:
                raise ValueError("camera_res must be positive")
            self._cam_every = (1_000_000_000 // tick_ns) // camera_hz
        # synthetic depth: 1 m + 0.01 m per tick (mod 1000) everywhere but the top
        # quarter of the rows (no return, +inf); handed over after the colour frame only
        # (drain_frames), not in observe()
        if depth_cameras:
            from coaria.rendering.depth_image import validate_depth_cameras
            validate_depth_cameras(depth_cameras, self.cameras)
        self.depth_cameras = tuple(depth_cameras)
        self.lidars = tuple(lidars)
        self.lidar_pattern = lidar_pattern
        self.lidar_fields = lidar_fields
        self.lidar_hz = int(lidar_hz)
        self._lidar_every = 0
        if self.lidars:
            if 1_000_000_000 % tick_ns or lidar_hz <= 0 \
                    or (1_000_000_000 // tick_ns) % lidar_hz:
                raise ValueError("lidar_hz must divide the physics rate")
            # the LiDAR presets (NumPy: imported only with synthetic LiDAR)
            from coaria.rendering.lidar_model import LIDAR_FIELDS, MAX_LIDAR_HZ_3D
            from coaria.rendering.lidar_model import lidar_pattern as _preset
            _preset(lidar_pattern)  # ValueError for an unknown name
            if lidar_hz > MAX_LIDAR_HZ_3D:  # the presets' cap
                raise ValueError(f"lidar_hz {lidar_hz} is above {MAX_LIDAR_HZ_3D} Hz, the scan "
                                 f"rate cap of the 3D LiDAR presets")
            if lidar_fields not in LIDAR_FIELDS:
                raise ValueError(f"unknown lidar_fields {lidar_fields!r} (choose from "
                                 f"{LIDAR_FIELDS})")
            self._lidar_every = (1_000_000_000 // tick_ns) // lidar_hz
        if self.cameras or self.lidars:
            self.capabilities = Capabilities(
                "mock_machine", simulation=True, can_step=True, can_reset=True,
                sensors=tuple(f"camera_{c}" for c in self.cameras)
                + tuple(f"lidar_{n}" for n in self.lidars), state_source="ideal")
        self.lidar_async = bool(lidar_async)
        self._lidar_cloud = None  # the flat-ground cloud (built at the first scan)
        self._lidar_drain: deque | None = None
        self._lidar_inflight: list[tuple[SensorFrame, float]] = []
        self.lidar_scans = 0
        self.lidar_skipped = 0  # never: the Mock's "worker" is never busy
        self.lidar_drain_dropped = 0
        self.lidar_reset_dropped = 0
        self._frames: dict[str, SensorFrame] = {}
        self._drain: deque | None = None
        self.drain_dropped = 0
        self.camera_async = bool(camera_async)
        self._inflight: list[tuple[SensorFrame, float]] = []
        self.reset_dropped = 0
        self._connected = False
        self._epoch = 0
        self._reset_state()

    def _reset_state(self) -> None:
        self._tick = 0
        self._v = 0.0
        self._q = {"articulation": 0.0, "boom": 0.0, "bucket": 0.0}
        self._cmd: MachineCommand | None = None
        self._last_sequence = -1
        self._state = CommandState.NO_COMMAND
        self._applied = self.schema.fallback_inputs()
        self._pose = [0.0, 0.0, 0.0]  # rear-axle x, y, yaw (map frame)
        self._yaw_rate = 0.0
        self._dq = {"articulation": 0.0, "boom": 0.0, "bucket": 0.0}
        self.drive.reset()

    # --- RobotBackend ---------------------------------------------------------------------
    def connect(self) -> None:
        if self._connected:
            raise RuntimeError("already connected")
        self._connected = True
        self.reset()

    def disconnect(self) -> None:
        self._cmd = None
        self._connected = False

    def _require_connected(self) -> None:
        if not self._connected:
            raise RuntimeError("backend is disconnected")

    def _stamp(self) -> Stamp:
        return Stamp(self._tick * self.tick_ns, ClockDomain.SIM, self._epoch)

    def observe(self) -> Observation:
        self._require_connected()
        st = self._stamp()
        out = self.drive.last
        S = self.schema
        values = [0.0] * len(S.outputs)
        named = {"engine_speed": out.engine_speed if out else self.drive.engine_rpm,
                 "vehicle_speed": self._v, "articulation_angle": self._q["articulation"],
                 "boom_angle": self._q["boom"], "bucket_angle": self._q["bucket"],
                 "pump_pressure": out.pump_pressure if out else self.drive.p.standby_bar,
                 "direction_state": out.direction if out else 0.0,
                 "parking_brake_state": out.parking_brake if out else 0.0}
        for k, v in named.items():
            values[S.output_index(k)] = float(v)
        fb = MachineFeedback(st, S.id, tuple(values), self._state, self._last_sequence,
                             self._applied)
        state = RobotState(self._v, self._q["articulation"], self._q["boom"], self._q["bucket"])
        return Observation(st, state, tuple(self._frames.values()), machine=fb)

    def send_action(self, action) -> None:
        raise TypeError("MockMachineBackend takes machine-level commands: use send_command")

    def send_command(self, cmd: MachineCommand) -> None:
        self._require_connected()
        validate_command(cmd, self.schema, self._stamp(), self._last_sequence)
        self._last_sequence = cmd.sequence
        self._cmd = cmd

    # --- SimulationBackend ----------------------------------------------------------------
    def reset(self, *, seed: int = 0) -> Observation:
        self._require_connected()
        self._epoch += 1
        self._reset_state()
        self._frames = {}
        if self._drain is not None:
            self.reset_dropped += len(self._drain) + len(self._inflight)
            self._drain.clear()
        self._inflight = []
        if self._lidar_drain is not None:
            self.lidar_reset_dropped += len(self._lidar_drain)
            self._lidar_drain.clear()
        self.lidar_reset_dropped += len(self._lidar_inflight)
        self._lidar_inflight = []
        self._capture(at_once=True)
        return self.observe()

    def step(self, ticks: int = 1) -> Observation:
        self._require_connected()
        if type(ticks) is not int or ticks < 1:
            raise ValueError("ticks must be a positive integer")
        dt = self.tick_ns / 1e9
        self.flush_lidar()  # lidar_async: the previous scan has finished by now
        for _ in range(ticks):
            cmd = self._cmd
            if cmd is not None and cmd.valid_at(self._stamp()):
                self._applied, self._state = cmd.values, CommandState.ACTIVE
            else:
                if cmd is not None:
                    self._state = CommandState.EXPIRED
                    self._cmd = None
                self._applied = self.schema.fallback_inputs()
            out = self.drive.update(self._applied, dt, self._v)
            self._v = longitudinal_step(self._v, out, self.drive.p.mass, dt)
            q0 = dict(self._q)
            for j, rate in (("articulation", out.articulation_rate), ("boom", out.boom_rate),
                            ("bucket", out.bucket_rate)):
                lo, hi = JOINT_LIMITS[j]
                self._q[j] = _clamp(self._q[j] + rate * dt, lo, hi)
            self._dq = {j: (self._q[j] - q0[j]) / dt for j in self._q}
            self._integrate_pose(dt)
            self._tick += 1
            if self._cam_every and self._tick % self._cam_every == 0:
                self._capture()
            if self._lidar_every and self._tick % self._lidar_every == 0:
                self._scan()
        return self.observe()

    # --- synthetic cameras (opt-in) --------------------------------------------------------
    def _capture(self, at_once: bool = False) -> None:
        if not self.cameras:
            return
        import numpy as np  # only with synthetic cameras: the mock stays NumPy-free otherwise

        if self.camera_async and not at_once:  # the previous frame comes back now
            self.flush_render()
        t_cap = time.perf_counter()
        st = self._stamp()
        w, h = self.camera_res
        for cam in self.cameras:
            img = np.empty((h, w, 3), np.uint8)
            img[..., 0] = self._tick & 255
            img[..., 1] = (self._tick >> 8) & 255
            img[..., 2] = self._epoch & 255
            f = SensorFrame(f"camera_{cam}", st, f"camera_{cam}_optical", "rgb8", img.shape,
                            "uint8", "cpu", img)
            out = [f]
            if cam in self.depth_cameras:
                from coaria.rendering.depth_image import depth_sensor_frame
                d = np.full((h, w), 1.0 + 0.01 * (self._tick % 1000), np.float32)
                d[: h // 4] = np.inf
                out.append(depth_sensor_frame(cam, st, d))
            for x in out:
                if self.camera_async and not at_once:
                    self._inflight.append((x, t_cap))
                else:
                    self._deliver(x, t_cap)

    def _deliver(self, f: SensorFrame, t_cap: float) -> None:
        if f.encoding != "32FC1":  # depth only through the drain
            self._frames[f.name.removeprefix("camera_")] = f
        if self._drain is not None:
            if len(self._drain) >= self._drain.maxlen:
                self.drain_dropped += 1
            self._drain.append((f, t_cap))

    def flush_render(self) -> int:
        """Same contract as GenesisWheelLoaderBackend.flush_render (camera_async only)."""
        n = sum(f.encoding != "32FC1" for f, _ in self._inflight)
        for f, t_cap in self._inflight:
            self._deliver(f, t_cap)
        self._inflight = []
        return n

    def enable_frame_drain(self, maxlen: int = 64) -> None:
        """Same contract as GenesisWheelLoaderBackend.enable_frame_drain."""
        if maxlen < 1:
            raise ValueError("maxlen must be >= 1")
        self._drain = deque(maxlen=maxlen)

    def drain_frames(self) -> list[tuple[SensorFrame, float]]:
        d = self._drain
        if not d:
            return []
        out = list(d)
        d.clear()
        return out

    def camera_intrinsics(self) -> dict[str, dict]:
        from coaria.rendering.ego_camera import pinhole_K
        return {c: {"K": pinhole_K(MOCK_CAMERA_VFOV_DEG, self.camera_res),
                    "res": self.camera_res, "vfov_deg": MOCK_CAMERA_VFOV_DEG,
                    "frame_id": f"camera_{c}_optical"} for c in self.cameras}

    def camera_extrinsics(self) -> dict[str, dict]:
        """Nominal static mount of a synthetic "ego" camera (the cad_wl ego mount, rear_body
        frame taken as the rear-axle centre; the Mock draws nothing, so it is nominal only)."""
        if "ego" not in self.cameras:
            return {}
        from coaria.rendering.ego_camera import optical_T
        from coaria.robots.camera_mounts import EGO_MOUNTS
        return {"ego": {"parent": "rear_body", "T": optical_T(EGO_MOUNTS["cad_wl"])}}

    # --- synthetic LiDAR (opt-in) -------------------------------------------------
    def _flat_ground_cloud(self):
        """(M, 4) float32 x y z intensity in the LiDAR frame: rays of the pattern that hit z = 0
        within [rmin, rmax] from a level sensor MOCK_LIDAR_HEIGHT above it. Intensity as the
        LiDAR sensor model (docs/ros2_sensors.md §17.3):
        clip(cos(incidence), 0, 1) * min(1, (10 m / r)^2). lidar_fields "xyzirt": (M, 6) with ring and time (`lidar_model.ring_time`)."""
        import numpy as np  # only with synthetic LiDAR

        from coaria.rendering.lidar_model import INTENSITY_REF_RANGE, lidar_pattern, ring_time
        pat = lidar_pattern(self.lidar_pattern)
        n_az, rmin, rmax = int(pat.n_azimuth), float(pat.rmin), float(pat.rmax)
        el = np.radians(np.asarray(pat.elevations_deg, dtype=np.float64))
        az = 2.0 * np.pi * np.arange(n_az) / n_az
        down = -np.sin(el)  # > 0 for rays below the horizon
        below = down > 0
        r_ch = np.full(len(el), np.inf)
        r_ch[below] = MOCK_LIDAR_HEIGHT / down[below]
        ch = np.nonzero((r_ch >= rmin) & (r_ch <= rmax))[0]  # channels that hit the ground
        rr = np.repeat(r_ch[ch], n_az)
        rho = np.repeat(r_ch[ch] * np.cos(el[ch]), n_az)  # horizontal distance
        a = np.tile(az, len(ch))
        x, y = rho * np.cos(a), rho * np.sin(a)
        inc = np.repeat(down[ch], n_az)  # cos(incidence) on the horizontal ground
        cloud = np.empty((len(rr), 6 if self.lidar_fields == "xyzirt" else 4), np.float32)
        cloud[:, 0], cloud[:, 1] = x, y
        cloud[:, 2] = -MOCK_LIDAR_HEIGHT
        cloud[:, 3] = np.clip(inc, 0.0, 1.0) * np.minimum(1.0, (INTENSITY_REF_RANGE / rr) ** 2)
        if cloud.shape[1] == 6:  # beam row = channel * n_az + azimuth index
            beam = (ch[:, None] * n_az + np.arange(n_az)[None]).reshape(-1)
            cloud[:, 4:] = ring_time(pat, beam, 1.0 / self.lidar_hz)
        cloud.setflags(write=False)  # handed over to every scan: never written again
        return cloud

    def _scan(self) -> None:
        if self._lidar_cloud is None:
            self._lidar_cloud = self._flat_ground_cloud()
        t_cap = time.perf_counter()
        st = self._stamp()
        cloud = self._lidar_cloud
        for n in self.lidars:
            f = SensorFrame(f"lidar_{n}", st, f"lidar_{n}", f"{self.lidar_fields}_f32",
                            cloud.shape, "float32", "cpu", cloud)
            self.lidar_scans += 1
            if self.lidar_async:
                self._lidar_inflight.append((f, t_cap))
            else:
                self._deliver_lidar(f, t_cap)

    def _deliver_lidar(self, f: SensorFrame, t_cap: float) -> None:
        d = self._lidar_drain
        if d is None:
            return
        if len(d) >= d.maxlen:
            self.lidar_drain_dropped += 1  # deque(maxlen) drops the oldest on append
        d.append((f, t_cap))

    def enable_lidar_drain(self, maxlen: int = 16) -> None:
        """Keep every scan (bounded; the oldest dropped and counted when full)."""
        if maxlen < 1:
            raise ValueError("maxlen must be >= 1")
        self._lidar_drain = deque(maxlen=maxlen)

    def drain_lidar(self) -> list[tuple[SensorFrame, float]]:
        d = self._lidar_drain
        if not d:
            return []
        out = list(d)
        d.clear()
        return out

    def flush_lidar(self) -> int:
        """Hand over the scan still "in flight" (lidar_async). Returns how many."""
        n = len(self._lidar_inflight)
        for f, t_cap in self._lidar_inflight:
            self._deliver_lidar(f, t_cap)
        self._lidar_inflight = []
        return n

    def lidar_extrinsics(self) -> dict[str, dict]:
        """Nominal static mount of each synthetic LiDAR: rear_body (rear-axle ground point),
        MOCK_LIDAR_HEIGHT up, level, x forward."""
        T = [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, MOCK_LIDAR_HEIGHT],
             [0.0, 0.0, 0.0, 1.0]]
        return {n: {"parent": "rear_body", "T": [row[:] for row in T]} for n in self.lidars}

    # --- privileged state (sensor models / evaluation only) ---------------------------------
    def _integrate_pose(self, dt: float) -> None:
        lr, lf = MOCK_GEOMETRY
        g, gd = self._q["articulation"], self._dq["articulation"]
        self._yaw_rate = (self._v * math.sin(g) - lf * gd) / (lf + lr * math.cos(g))
        x, y, yaw = self._pose
        mid = yaw + 0.5 * self._yaw_rate * dt
        self._pose = [x + self._v * math.cos(mid) * dt, y + self._v * math.sin(mid) * dt,
                      yaw + self._yaw_rate * dt]

    def ground_truth(self) -> dict[str, float]:
        """PRIVILEGED rear-axle pose (evaluation only)."""
        x, y, yaw = self._pose
        return {"stamp_ns": self._tick * self.tick_ns, "epoch": self._epoch, "x": x, "y": y,
                "yaw": yaw, "v": self._v, "yaw_rate": self._yaw_rate}

    def eval_pose(self) -> dict[str, float]:
        """PRIVILEGED rear-axle pose for evaluation (same keys as the Genesis backend)."""
        return self.ground_truth()

    def sensor_taps(self):
        """PRIVILEGED link states for the machine I/O sensor models."""
        from coaria.machine_io.sensors.models import (
            LinkState,
            SensorTaps,
            quat_from_yaw,
            quat_mul,
            rotate,
        )
        self._require_connected()
        lr, _ = MOCK_GEOMETRY
        x, y, yaw = self._pose
        w = self._yaw_rate
        v_rear = (self._v * math.cos(yaw), self._v * math.sin(yaw), 0.0)
        rear = LinkState((x, y, 0.0), quat_from_yaw(yaw), v_rear, (0.0, 0.0, w))
        hinge_off = (lr * math.cos(yaw), lr * math.sin(yaw), 0.0)
        v_hinge = (v_rear[0] - w * hinge_off[1], v_rear[1] + w * hinge_off[0], 0.0)
        fyaw = yaw + self._q["articulation"]
        w_f = w + self._dq["articulation"]
        front = LinkState((x + hinge_off[0], y + hinge_off[1], 0.0), quat_from_yaw(fyaw),
                          v_hinge, (0.0, 0.0, w_f))

        def child(parent: LinkState, offset, pitch: float, dpitch: float) -> LinkState:
            # rotation about the parent's y axis; raise / curl positive = nose up = -pitch
            qp = (0.0, math.sin(-pitch / 2.0), 0.0, math.cos(-pitch / 2.0))
            q = quat_mul(parent.quat_xyzw, qp)
            r = rotate(parent.quat_xyzw, offset)
            w_p = parent.ang_vel
            v = tuple(parent.lin_vel[i] + (w_p[1] * r[2] - w_p[2] * r[1],
                                           w_p[2] * r[0] - w_p[0] * r[2],
                                           w_p[0] * r[1] - w_p[1] * r[0])[i] for i in range(3))
            axis = rotate(parent.quat_xyzw, (0.0, -dpitch, 0.0))
            pos = tuple(parent.pos[i] + r[i] for i in range(3))
            return LinkState(pos, q, v, tuple(w_p[i] + axis[i] for i in range(3)))

        boom = child(front, BOOM_PIVOT, self._q["boom"], self._dq["boom"])
        bucket = child(boom, (BOOM_LENGTH, 0.0, 0.0), self._q["bucket"], self._dq["bucket"])
        return SensorTaps(self._stamp(), {"rear_body": rear, "front_body": front, "boom": boom,
                                          "bucket": bucket},
                          dict(self._q), dict(self._dq), self._v)


__all__ = ["MOCK_LIDAR_HEIGHT", "MockMachineBackend"]
