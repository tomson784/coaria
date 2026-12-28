"""Sensors of the machines of a `machine_scene.MachineScene`: LiDARs (`lidar_producer`), the
sensors of a suite (GNSS, IMU, joint encoders, ...; `coaria.machine_io.sensors`) and what a
receiver has to know about them (`SensorSetup`). No Genesis import.

Every machine has its own LiDARs and its own suite. A LiDAR sees the terrain; with
`lidar_objects` "scene" also the other machines, the loads of the other truck beds and the rigid
grains, with "all" its own machine and load too. The bodies are read once per LiDAR tick for all
machines, and in realtime the scans of all machines run one at a time. The sensor models read the simulated state; what they put out is all that an observation
gets."""
from __future__ import annotations

import threading
from collections.abc import Callable
from pathlib import Path

import numpy as np

from coaria.backends.lidar_producer import LidarProducer
from coaria.backends.parts.taps import loader_taps, rear_offset, site_taps, twist_fd
from coaria.core.contracts import SensorFrame, Stamp
from coaria.core.sensors import PHYSICS_HZ, SensorSetup, SensorSuite
from coaria.robots.registry import DUMP_TRUCK, WHEEL_LOADER

LOADER_FRAME = "rear_body"  # parent of the mounts of a wheel loader (ground under the rear axle)


def load_machine_suite(member) -> SensorSuite | None:
    """The suite of `member.entry`, for its machine; ValueError if it is for another one."""
    name = member.entry.sensor_suite
    if not name:
        return None
    from coaria.machine_io.files import find_suite, load_suite
    suite = load_suite(find_suite(name))
    names = (member.model, WHEEL_LOADER) if member.kind == WHEEL_LOADER else (member.model,)
    if suite.machine not in names:
        raise ValueError(f"suite {suite.full_id} is for {suite.machine}, not for {member.model}")
    return suite


def mount_frame(member, parent: str) -> tuple[str, np.ndarray]:
    """(name of the frame that a mount on `parent` is published in, 4x4 pose of `parent` in
    it)."""
    T = np.eye(4)
    if member.kind == WHEEL_LOADER:
        if parent != "base":
            raise ValueError(f"mount parent {parent!r}: a wheel loader has mounts on its base "
                             "only")
        T[:3, 3] = -rear_offset(member.unit.kin, member.unit.spec)
        return LOADER_FRAME, T
    return "base_link" if parent == "base" else parent, T


class MachineSensors:
    """LiDARs and suite of one machine."""

    def __init__(self, member, cfg, turn: threading.Lock) -> None:
        self.member, self.dt = member, 1.0 / cfg.physics_hz
        e = member.entry
        try:
            self.lidar = LidarProducer(
                member.model, e.lidars, physics_hz=cfg.physics_hz, lidar_hz=cfg.lidar_hz,
                pattern=cfg.lidar_pattern, wait=cfg.lidar_wait, fields=cfg.lidar_fields,
                objects=cfg.lidar_objects, turn=turn) if e.lidars else None
            self.suite = load_machine_suite(member)
            if self.suite is not None and cfg.physics_hz != PHYSICS_HZ:
                raise ValueError(f"a sensor suite needs physics_hz = {PHYSICS_HZ}")
        except (ValueError, FileNotFoundError) as err:
            raise ValueError(f"machine {e.name!r}: {err}") from err
        self.sampler = None
        self._reads = False  # the suite has a sensor that is simulated
        if self.suite is not None:
            from coaria.machine_io.sensors.sampler import SensorSampler
            self.sampler = SensorSampler(self.suite, round(1e9 * self.dt))
            self._reads = any(s.supported for s in self.suite.sensors)
        if self.lidar is not None:
            self.lidar.enable_drain(2 * len(e.lidars))  # emptied after every tick
        self.frames: list[SensorFrame] = []

    def setup(self, cameras: dict, camera_hz: int, lidar_hz: int) -> SensorSetup:
        lidars = {}
        if self.lidar is not None:
            lidars = self.lidar.extrinsics(lambda p: mount_frame(self.member, p)[0],
                                           lambda p: mount_frame(self.member, p)[1])
        return SensorSetup(self.suite, cameras, camera_hz, lidars, lidar_hz)

    # ------------------------------------------------------------------ episode
    def reset(self, epoch: int) -> None:
        """New episode, after the machine stands at its start."""
        self.frames = []
        if self.lidar is not None:
            self.lidar.reset(epoch)
        if self.sampler is not None:
            self.sampler.reset(epoch)
            self._T = self.member.unit.base_T()

    def _twist(self) -> tuple[np.ndarray, np.ndarray]:
        """Velocity of the base link: of the simulated body, else from its last two poses."""
        T, self._T = self._T, self.member.unit.base_T()
        measured = self.member.unit.base_twist()
        return twist_fd(T, self._T, self.dt) if measured is None else measured

    def taps(self, stamp: Stamp):
        """PRIVILEGED input of the sensor models (`parts.taps`), never of an algorithm."""
        m = self.member
        u = m.unit
        twist, dq, T = self._twist(), m.joint_velocity(), u.base_T()
        if m.kind == WHEEL_LOADER:
            return loader_taps(u.kin, u.spec, stamp, u.q, dq, T, twist, u.drive_velocity())
        return site_taps(m.model, m.kind != DUMP_TRUCK, u.kin, m.layout, stamp, u.q, dq, T, twist,
                         u.drive_velocity(m.layout))

    def sample(self, tick: int, stamp: Stamp) -> None:
        """The suite after the physics tick `tick`."""
        s = self.sampler
        if s.due(tick):
            s.on_tick(tick, self.taps(stamp) if self._reads else None)
        elif self._reads:
            self._T = self.member.unit.base_T()
        self.frames += s.release(tick)

    def take(self) -> tuple[SensorFrame, ...]:
        """The frames released since the last call."""
        out, self.frames = tuple(self.frames), []
        return out

    def stats(self) -> dict:
        """Counters since the start of the program (LiDAR) and of the episode (suite)."""
        out = {}
        if self.lidar is not None:
            out["lidar"] = self.lidar.stats()
        if self.sampler is not None:
            out["suite"] = self.sampler.health
        return out


class SceneSensors:
    """The machines of a scene that have a LiDAR or a suite."""

    def __init__(self, cfg, members, grains=None) -> None:
        self.cfg, self.members, self.grains = cfg, members, grains
        turn = threading.Lock()
        self.by_name = {m.name: MachineSensors(m, cfg, turn) for m in members
                        if m.entry.lidars or m.entry.sensor_suite}
        self._links: dict = {}  # machine name -> LinkMeshes

    def connect(self) -> None:
        """Read the meshes now, not at the first scan."""
        if self.cfg.lidar_objects != "off" and not self._links \
                and any(s.lidar is not None for s in self.by_name.values()):
            from coaria.rendering.lidar_mesh import LinkMeshes
            meshes: dict = {}
            for m in self.members:
                key = m.model, m.dynamic  # the same URDF
                if key not in meshes:
                    meshes[key] = LinkMeshes(
                        m.unit.urdf if m.kind == WHEEL_LOADER else m.unit.display_urdf(
                            Path(self.cfg.out_dir) / m.name / "urdf"))
                self._links[m.name] = meshes[key]

    def close(self) -> None:
        for s in self.by_name.values():
            if s.lidar is not None:
                s.lidar.close()  # started again by the next scan

    def reset(self, epoch: int) -> None:
        for s in self.by_name.values():
            s.reset(epoch)

    def after_tick(self, tick: int, stamp: Stamp, terrain: Callable[[], object]) -> None:
        """After a physics tick, `tick` counted from the reset. `terrain()`: what LiDARs see of it,
        read only when one scans."""
        bodies: dict = {}
        seen = None
        for name, s in self.by_name.items():
            if s.sampler is not None:
                s.sample(tick, stamp)
            if s.lidar is None:
                continue
            if s.lidar.due(tick):
                u = s.member.unit
                seen = terrain() if seen is None else seen
                s.lidar.capture(
                    stamp, seen, lambda p, u=u: u.base_T() if p == "base" else u.link_T(p),
                    objects=None if self.cfg.lidar_objects == "off"
                    else lambda name=name: self._objects(name, bodies))
            s.lidar.poll()
            s.frames += [f for f, _ in s.lidar.drain()]

    def _objects(self, viewer: str, bodies: dict):
        """What the LiDARs of `viewer` see besides the terrain; `bodies` keeps what was read in
        this tick."""
        from coaria.backends.parts.grain_pool import pool_spheres
        from coaria.rendering.lidar_objects import LidarObjects, concat, vessel_field
        if not bodies:
            for m in self.members:
                mesh = self._links[m.name].world(m.unit.display_q(), m.unit.base_T())
                load = m.bed.load if m.bed is not None else None
                bodies[m.name] = concat(
                    LidarObjects(meshes=(mesh,)),
                    vessel_field(load, m.bed.T) if load is not None and load.volume > 0.0
                    else None)
            bodies[None] = pool_spheres(self.grains.pool) if self.grains is not None else None
        return concat(*(b for n, b in bodies.items()
                        if n != viewer or self.cfg.lidar_objects == "all"))


__all__ = ["LOADER_FRAME", "MachineSensors", "SceneSensors", "load_machine_suite", "mount_frame"]
