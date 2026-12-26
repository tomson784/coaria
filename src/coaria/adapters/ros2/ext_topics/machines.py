"""Simulator adapters behind the external topic bridge (ROS-free).

Each adapter advances its simulator by one physics tick (100 Hz) with the commands in force
(`mapping.Resolved`) and reports a `Snapshot` in external units and names:

- `ExcavatorAdapter`: COARIA's kinematic site excavator (`SiteSimulator`) with the
  `cad_backhoe` model from assets/models. Kinematic: joints follow rate demands within
  speed and angle limits, the crawler base follows (v, yaw rate) with ramps, no dynamics, no
  slip. The T0 terrain is cut by the bucket. Genesis is not used (no cameras, no viewer).
- `WheelLoaderAdapter` (COARIA extension; the external topic set has no wheel loader): the Genesis wheel loader
  (cad_wl from assets/models) in machine mode (built by
  `coaria.adapters.ros2.backend.make_backend`), driven
  through the 4-value targets -> `coaria.control.TargetTracker` -> `MachineCommand`. The mock
  backend (no physics, no pose) is accepted for tests.

What feeds what (no ground truth into the command side):
- `joint_states`: joint angles / rates (excavator: from the kinematic state; wheel loader: from
  the machine feedback, wheel joints from the Genesis wheel dofs).
- `odom`: dead reckoning from the machine's own measurements (excavator: achieved track motion;
  wheel loader: wheel speed and articulation angle). Starts at the origin of `<m>/odom_pose`.
- `gnss`: the simulator's true base pose (+ optional Gaussian noise), published on
  `global_pose` as the analogue of a GNSS receiver. It is privileged data of the simulator:
  documented, and kept out of the bridge's own control path.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from coaria.core.contracts import Action, Observation
from coaria.machines.wheel_loader import ARTICULATION_LIMIT_RAD
from coaria.robots.registry import WHEEL_LOADER, list_machines

from .mapping import (
    EXCAVATOR_FRONT,
    EXCAVATOR_JOINTS,
    EXCAVATOR_TRACKS,
    WHEEL_JOINTS,
    WHEEL_LOADER_FRONT,
    WHEEL_LOADER_JOINTS,
    WHEEL_LOADER_STATE,
    DeadReckoning,
    FrontMode,
    Resolved,
    articulated_yaw_rate,
    joint_table,
    matrix_quat,
    position_rate,
    quat_yaw,
    twist_to_articulation,
    wrap_angle,
    yaw_quat,
)

TICK_NS = 10_000_000  # 100 Hz physics (the verified Genesis rate; the site simulator follows)
KINDS = ("excavator", "wheel_loader")
EXCAVATOR_MODELS = ("cad_backhoe",)  # assets/models only
# public model with a known articulation geometry: the CAD export of assets/models (cad_wl;
# geometry read from its URDF; the built-in wheel loaders of coaria.robots.registry)
WHEEL_LOADER_MODELS = list_machines(WHEEL_LOADER)
WHEEL_LOADER_BACKENDS = ("genesis", "mock")
SCENARIOS = ("pile", "flat")
# Wheel loader articulation (steering) angle limit, +/-40 deg, symmetric (the shared COARIA
# constant). The bridge clamps the cmd_vel -> articulation target to exactly this (no inner
# margin); a narrower native joint range (backend URDF or Mock limits) still wins.
WL_ARTICULATION_LIMIT = ARTICULATION_LIMIT_RAD


@dataclass(frozen=True)
class ExtTopicsMachineConfig:
    kind: str = "excavator"
    model: str = ""  # "" = default of the kind (cad_backhoe / cad_wl)
    backend: str = "genesis"  # wheel loader only: "genesis" | "mock"
    scenario: str = "pile"
    material: str = ""  # "" = default of the kind
    device: str = "cpu"
    seed: int = 0
    kp: float = 2.0  # 1/s, position-mode P gain (joint angle error -> rate demand)
    odom_scale: float = 1.0  # dead-reckoning speed scale (1.0 = exact)
    gnss_noise: float = 0.0  # m, std of the noise on the simulated GNSS position
    control_hz: int = 20  # wheel loader: TargetTracker rate

    def __post_init__(self) -> None:
        if self.kind not in KINDS:
            raise ValueError(f"unknown machine kind {self.kind!r} (choose from {KINDS})")
        if self.scenario not in SCENARIOS:
            raise ValueError(f"unknown scenario {self.scenario!r} (choose from {SCENARIOS})")
        if not (self.kp > 0 and self.odom_scale > 0 and self.gnss_noise >= 0):
            raise ValueError("kp and odom_scale must be positive, gnss_noise >= 0")
        if self.control_hz <= 0 or 100 % self.control_hz:
            raise ValueError("control_hz must divide 100")
        model = self.resolved_model
        if self.kind == "excavator":
            if model not in EXCAVATOR_MODELS:
                raise ValueError(f"excavator model {model!r} not allowed (choose from "
                                 f"{EXCAVATOR_MODELS}; assets/models only)")
        else:
            from coaria.private_models import check_private_model, is_private
            check_private_model(model, "the external topic bridge")
            from coaria.adapters.ros2.backend import is_wheel_loader_package
            if model not in WHEEL_LOADER_MODELS and not is_private(model) \
                    and not is_wheel_loader_package(model):
                raise ValueError(f"wheel loader model {model!r} not allowed (choose from "
                                 f"{WHEEL_LOADER_MODELS}, or a wheel-loader machine package)")
            if model == "cad_wl":
                from coaria.robots.cad_models import CAD_MODELS
                if not CAD_MODELS["cad_wl"].available():
                    raise ValueError("wheel loader model 'cad_wl' needs assets/models/"
                                     "wheel_loader_description (mount assets/models read-only)")
            if self.backend not in WHEEL_LOADER_BACKENDS:
                raise ValueError(f"unknown backend {self.backend!r} (choose from "
                                 f"{WHEEL_LOADER_BACKENDS})")

    @property
    def resolved_model(self) -> str:
        return self.model or ("cad_backhoe" if self.kind == "excavator" else "cad_wl")


@dataclass
class PoseReading:
    x: float
    y: float
    z: float
    quat: tuple[float, float, float, float]  # x, y, z, w
    v: float  # m/s, forward in the base frame
    w: float  # rad/s, yaw rate (CCW +)


@dataclass
class Snapshot:
    t_ns: int  # simulation time
    names: tuple[str, ...]
    position: tuple[float, ...]
    velocity: tuple[float, ...]
    odom: PoseReading
    gnss: PoseReading | None
    info: dict = field(default_factory=dict)


def _np(t):
    """Genesis tensor (torch) or array -> flat float NumPy array."""
    import numpy as np
    if hasattr(t, "detach"):
        t = t.detach().cpu().numpy()
    return np.asarray(t, dtype=float).ravel()


class _Gnss:
    def __init__(self, std: float, seed: int) -> None:
        import random
        self.std = std
        self.rng = random.Random(seed + 7919)

    def __call__(self, x: float, y: float, z: float) -> tuple[float, float, float]:
        if self.std <= 0:
            return x, y, z
        g = self.rng.gauss
        return x + g(0.0, self.std), y + g(0.0, self.std), z + g(0.0, self.std)


# ---------------------------------------------------------------------------- excavator
# Demo scenario (not site data): the machine starts at the origin facing +x; a pile of crushed
# stone at (9, 4). Base pose for digging: (5.4, 4.0, yaw 0) puts the pile 3.6 m ahead (the
# cad_backhoe digging radius of coaria.backends.site_scenarios). Dump by swinging +-90 deg.
EXCAVATOR_PILE = {"center": (9.0, 4.0), "radius": 2.0, "height": 1.1, "top_radius": 0.5}
EXCAVATOR_INIT = {"boom": 0.4, "arm": -0.6, "bucket": 1.2}  # COARIA roles (cad_backhoe)


class ExcavatorAdapter:
    kind = "excavator"
    front = EXCAVATOR_FRONT

    def __init__(self, cfg: ExtTopicsMachineConfig) -> None:
        if cfg.kind != "excavator":
            raise ValueError("not an excavator config")
        self.cfg = cfg
        self.maps = joint_table(EXCAVATOR_JOINTS)
        self.tick_ns = TICK_NS
        self.sim = None

    def connect(self) -> None:
        from coaria.backends.genesis_site import Pile, SiteConfig, SiteSimulator
        from coaria.robots.cad_models import CAD_MODELS
        c = self.cfg
        model = c.resolved_model
        if not CAD_MODELS[model].available():
            raise RuntimeError(f"model {model!r} needs assets/models/"
                               f"{CAD_MODELS[model].package} (mount assets/models read-only)")
        p = EXCAVATOR_PILE
        piles = () if c.scenario == "flat" else (
            Pile(p["center"], p["radius"], p["height"], p["top_radius"]),)
        scfg = SiteConfig(machine=model, material=c.material or "crushed_stone",
                          terrain_origin=(-6.0, -8.0), terrain_size=(22.0, 18.0), piles=piles,
                          start=(0.0, 0.0, 0.0), init_joints=dict(EXCAVATOR_INIT),
                          physics_hz=1_000_000_000 // TICK_NS, cameras=(), scenery=False,
                          motion="kinematic",
                          show_viewer=False, seed=c.seed)
        self.sim = SiteSimulator(scfg)  # headless: no Genesis scene is built
        self.spec = self.sim.spec
        self.roles = {m.native: self.spec.joints[m.native] for m in EXCAVATOR_JOINTS}
        self.limits = {m.ext_name: m.ext_limits(*self.sim.kin.limits(self.roles[m.native]))
                       for m in EXCAVATOR_JOINTS}
        self.odom = DeadReckoning(c.odom_scale)
        self.gnss = _Gnss(c.gnss_noise, c.seed)
        self._ticks = 0
        self._q_prev = self._native_q()
        self._qd = {r: 0.0 for r in self.roles}
        self._track_pos = [0.0, 0.0]  # left, right (m)

    def disconnect(self) -> None:
        self.sim = None

    def _native_q(self) -> dict[str, float]:
        return {r: float(self.sim.q[j]) for r, j in self.roles.items()}

    def joint_limits(self) -> dict[str, tuple[float, float]]:
        """external-side angle limits (rad) of the front joints."""
        return dict(self.limits)

    def _rates(self, cmd: Resolved, q: dict[str, float]) -> dict[str, float]:
        rates = {}
        for name, m in self.maps.items():
            role = m.native
            vmax = self.spec.joint_speed[role]
            if cmd.emg or name not in cmd.front:
                rates[role] = 0.0  # hold where it is
                continue
            x = cmd.front[name]
            if cmd.mode is FrontMode.POSITION:
                lo, hi = self.limits[name]
                if name == "swing_joint":
                    # External: swing modulo 2 pi, unwrapped to the nearest angle. The model's
                    # joint is limited, so a short-way target past a limit stops at the limit
                    # (no long-way swing).
                    q_op = m.to_ext(q[role])
                    x = q_op + wrap_angle(x - q_op)
                target = m.to_native(min(hi, max(lo, x)))
                rates[role] = position_rate(target, q[role], self.cfg.kp, vmax)
            else:
                rates[role] = max(-vmax, min(vmax, m.rate_to_native(x)))
        return rates

    def step(self, cmd: Resolved) -> Snapshot:
        from coaria.robots.site_commands import SiteDriveCommand
        sim = self.sim
        q = self._native_q()
        v, w = (0.0, 0.0) if cmd.emg or cmd.drive is None else cmd.drive
        sim.send(SiteDriveCommand(v=v, yaw_rate=w, joint_rates=self._rates(cmd, q)))
        sim.step(1)
        dt = self.tick_ns / 1e9
        self._ticks += 1
        qn = self._native_q()
        self._qd = {r: (qn[r] - q[r]) / dt for r in qn}
        g = self.spec.track_gauge
        vl, vr = sim.v - 0.5 * g * sim.w, sim.v + 0.5 * g * sim.w  # achieved track speeds
        self._track_pos[0] += vl * dt
        self._track_pos[1] += vr * dt
        self.odom.update(0.5 * (vl + vr), (vr - vl) / g, dt)
        return self.snapshot()

    def snapshot(self) -> Snapshot:
        sim = self.sim
        q = self._native_q()
        g = self.spec.track_gauge
        names, pos, vel = [], [], []
        for name in EXCAVATOR_FRONT:
            m = self.maps[name]
            names.append(name)
            pos.append(m.to_ext(q[m.native]))
            vel.append(m.rate_to_ext(self._qd[m.native]))
        # External order: right_track, left_track; position = travelled distance (m), speed m/s
        speeds = {"left_track": sim.v - 0.5 * g * sim.w, "right_track": sim.v + 0.5 * g * sim.w}
        for name in reversed(EXCAVATOR_TRACKS):
            names.append(name)
            pos.append(self._track_pos[0 if name == "left_track" else 1])
            vel.append(speeds[name])
        o = self.odom
        odom = PoseReading(o.x, o.y, 0.0, yaw_quat(o.yaw), o.v, o.w)
        T = sim.base_T()
        x, y, z = self.gnss(float(T[0, 3]), float(T[1, 3]), float(T[2, 3]))
        gnss = PoseReading(x, y, z, matrix_quat(T[:3, :3].tolist()), float(sim.v),
                           float(sim.w))
        return Snapshot(self._ticks * self.tick_ns, tuple(names), tuple(pos), tuple(vel),
                        odom, gnss, {"model": self.cfg.resolved_model})


# ---------------------------------------------------------------------------- wheel loader
class WheelLoaderAdapter:
    kind = "wheel_loader"
    front = WHEEL_LOADER_FRONT

    def __init__(self, cfg: ExtTopicsMachineConfig, backend=None) -> None:
        if cfg.kind != "wheel_loader":
            raise ValueError("not a wheel loader config")
        self.cfg = cfg
        self.maps = joint_table(WHEEL_LOADER_JOINTS)
        self.tick_ns = TICK_NS
        if backend is None:
            from coaria.adapters.ros2.backend import make_backend
            backend = make_backend(cfg.backend, TICK_NS, model=cfg.resolved_model,
                                   material=cfg.material or "soil", scenario=cfg.scenario,
                                   device=cfg.device, seed=cfg.seed)
        self.backend = backend
        from coaria.machines.wheel_loader_io import geometry_from_model
        g = geometry_from_model(cfg.resolved_model)  # generic designs; cad_wl: assets/models
        # export URDF; private: opt-in, runtime
        self.l_rear = g.rear_axle_to_hinge_m  # rear axle -> hinge
        self.l_front = g.hinge_to_front_axle_m  # hinge -> front axle
        self._obs: Observation | None = None

    def connect(self) -> None:
        from coaria.control import TargetTracker
        from coaria.machines.wheel_loader import WheelLoaderDriveParams
        b = self.backend
        b.connect()
        if getattr(b, "control_mode", "machine") != "machine":
            raise RuntimeError("the wheel loader backend must run in control_mode='machine'")
        self._obs = b.observe()
        if self._obs.machine is None:
            raise RuntimeError("backend reports no machine feedback")
        self.schema = b.schema
        if hasattr(b, "arm_lo"):  # Genesis: URDF limits of articulation, boom, bucket
            lo, hi = [float(v) for v in b.arm_lo], [float(v) for v in b.arm_hi]
        else:
            from coaria.backends.mock_machine import JOINT_LIMITS as L
            lo = [L["articulation"][0], L["boom"][0], L["bucket"][0]]
            hi = [L["articulation"][1], L["boom"][1], L["bucket"][1]]
        self.native_limits = {"articulation": (lo[0], hi[0]), "boom": (lo[1], hi[1]),
                              "bucket": (lo[2], hi[2])}
        self.art_limit = min(WL_ARTICULATION_LIMIT, abs(lo[0]), abs(hi[0]))
        rates = (getattr(b, "drive", None) and b.drive.p.rate_at_full_flow) or \
            WheelLoaderDriveParams().rate_at_full_flow
        self.rate_limits = {"boom": rates["boom"], "bucket": rates["bucket"]}
        self.tracker = TargetTracker(schema=self.schema)
        self.control_every = 1_000_000_000 // self.cfg.control_hz // self.tick_ns
        self.odom = DeadReckoning(self.cfg.odom_scale)
        self.gnss = _Gnss(self.cfg.gnss_noise, self.cfg.seed)
        self._ticks = 0
        self._action_seq = -1
        self._art_target = self._fb("articulation_angle")
        self._q_prev = self._native_q()
        self._qd = {k: 0.0 for k in self._q_prev}
        self._yaw_prev: float | None = None
        self._gnss_w = 0.0
        self.rejected = 0
        self.last_reject = ""

    def disconnect(self) -> None:
        try:
            self.backend.disconnect()
        except RuntimeError:
            pass

    def joint_limits(self) -> dict[str, tuple[float, float]]:
        out = {}
        for m in WHEEL_LOADER_JOINTS:
            out[m.ext_name] = m.ext_limits(*self.native_limits[m.native])
        return out

    def _fb(self, name: str) -> float:
        fb = self._obs.machine
        return float(fb.values[self.schema.output_index(name)])

    def _native_q(self) -> dict[str, float]:
        return {"boom": self._fb("boom_angle"), "bucket": self._fb("bucket_angle"),
                "articulation": self._fb("articulation_angle")}

    def _target(self, cmd: Resolved) -> Action | None:
        """4-value target Action from the external commands, or None (emg: the tracker holds the
        machine with the brake)."""
        if cmd.emg:
            return None
        fb = self._obs.machine
        q = self._native_q()
        if cmd.drive is None:
            v_t, self._art_target = 0.0, q["articulation"]
        else:
            v, w = cmd.drive
            v_t = max(-3.0, min(3.0, v))
            self._art_target = twist_to_articulation(v_t, w, self.l_front, self.l_rear,
                                                     self.art_limit, self._art_target)
        rates = {}
        for name in WHEEL_LOADER_FRONT:
            m = self.maps[name]
            up, down = self.rate_limits[m.native]
            if name not in cmd.front:
                rates[m.native] = 0.0
                continue
            x = cmd.front[name]
            if cmd.mode is FrontMode.POSITION:
                lo, hi = self.native_limits[m.native]
                target = min(hi, max(lo, m.to_native(x)))
                rates[m.native] = position_rate(target, q[m.native], self.cfg.kp, up, down)
            else:
                rates[m.native] = max(-down, min(up, m.rate_to_native(x)))
        self._action_seq += 1
        return Action(fb.stamp, fb.stamp.ns + 2 * self.control_every * self.tick_ns,
                      self._action_seq, v_t, self._art_target, rates["boom"], rates["bucket"])

    def step(self, cmd: Resolved) -> Snapshot:
        b = self.backend
        if self._ticks % self.control_every == 0:
            mc = self.tracker.command(self._obs.machine, self._target(cmd))
            try:
                b.send_command(mc)
            except ValueError as e:
                self.rejected += 1
                self.last_reject = str(e)
        q = self._native_q()
        self._obs = b.step(1)
        if self._obs.machine is None:
            raise RuntimeError("backend returned an observation without machine feedback")
        self._ticks += 1
        dt = self.tick_ns / 1e9
        qn = self._native_q()
        self._qd = {k: (qn[k] - q[k]) / dt for k in qn}
        v = self._fb("vehicle_speed")
        # rear body yaw rate incl. the articulation rate term (without it the heading drifts by
        # about 0.3 rad on a 90 deg turn of the generated loader, since removed; e2e run 2026-12-07)
        w = articulated_yaw_rate(v, qn["articulation"], self._qd["articulation"], self.l_front,
                                 self.l_rear)
        self.odom.update(v, w, dt)
        return self.snapshot()

    def _wheels(self):
        b = self.backend
        robot = getattr(b, "robot", None)
        if robot is None:
            return [], [], []
        pos = _np(robot.get_dofs_position(b.wheel_dofs))
        vel = _np(robot.get_dofs_velocity(b.wheel_dofs))
        names = [WHEEL_JOINTS.get(n, n) for n in b.spec.wheel_joints]
        return names, [float(x) for x in pos], [float(x) for x in vel]

    def _gnss_pose(self) -> PoseReading | None:
        robot = getattr(self.backend, "robot", None)
        if robot is None:  # mock: no pose
            return None
        p = _np(robot.get_pos())
        qw, qx, qy, qz = (float(v) for v in _np(robot.get_quat()))
        quat = (qx, qy, qz, qw)
        yaw = quat_yaw(quat)
        dt = self.tick_ns / 1e9
        if self._yaw_prev is not None:
            self._gnss_w = wrap_angle(yaw - self._yaw_prev) / dt
        self._yaw_prev = yaw
        vel = _np(robot.get_vel())
        v = float(vel[0] * math.cos(yaw) + vel[1] * math.sin(yaw))
        x, y, z = self.gnss(float(p[0]), float(p[1]), float(p[2]))
        return PoseReading(x, y, z, quat, v, self._gnss_w)

    def snapshot(self) -> Snapshot:
        q = self._native_q()
        names, pos, vel = [], [], []
        for name in WHEEL_LOADER_STATE:
            m = self.maps[name]
            names.append(name)
            pos.append(m.to_ext(q[m.native]))
            vel.append(m.rate_to_ext(self._qd[m.native]))
        wn, wp, wv = self._wheels()
        o = self.odom
        odom = PoseReading(o.x, o.y, 0.0, yaw_quat(o.yaw), o.v, o.w)
        info = {"model": self.cfg.resolved_model, "backend": self.cfg.backend,
                "tracker_target": self.tracker.target_state,
                "command_state": self._obs.machine.command_state.value,
                "articulation_target": round(self._art_target, 4),
                "tracker_rejected": self.rejected}
        return Snapshot(self._obs.stamp.ns, tuple(names + wn), tuple(pos + wp),
                        tuple(vel + wv), odom, self._gnss_pose(), info)


def make_adapter(cfg: ExtTopicsMachineConfig, backend=None):
    if cfg.kind == "excavator":
        if backend is not None:
            raise ValueError("the excavator adapter builds its own simulator")
        return ExcavatorAdapter(cfg)
    return WheelLoaderAdapter(cfg, backend)
