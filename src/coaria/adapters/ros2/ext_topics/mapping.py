"""External <-> COARIA conversions and command expiry for the external topic bridge (ROS-free, pure Python).

Everything here is PROVISIONAL: the external joint signs and zeros are inferred from a reference
URDF (not checked against a real machine), and the external topic set defines no wheel loader (the wheel-loader
names are a COARIA extension). See docs/ext_topics_bridge.md.

- Joint mapping tables (`EXCAVATOR_JOINTS`, `WHEEL_LOADER_JOINTS`): one place for the external
  name, the COARIA joint role, the sign and the zero offset: native = sign * ext + offset.
- `parse_joint_cmd`: a com3_msgs/JointCmd (as plain fields) -> {external name: value}, matched by
  name, never by index.
- Drive conversions: track speeds <-> (v, yaw rate); articulated steering (steady-state
  curvature of the rear body) <-> articulation angle.
- `CommandBook`: external commands carry no stamp, so the bridge stamps them on receipt (simulation
  time), gives each a bridge-local sequence number and a TTL. Expired entries are dropped and
  counted (velocities go to zero, positions are held). `emg_stop_cmd` true holds everything
  until it is released. A simulation convention.
- `DeadReckoning`: planar odometry from the machine's own speed and yaw-rate measurements.
"""
from __future__ import annotations

import math
import threading
from collections.abc import Sequence
from dataclasses import dataclass, field
from enum import Enum

# ---------------------------------------------------------------------------- joint tables
EXCAVATOR_FRONT = ("swing_joint", "boom_joint", "arm_joint", "bucket_joint")
EXCAVATOR_TRACKS = ("left_track", "right_track")
WHEEL_LOADER_FRONT = ("lift_joint", "tilt_joint")  # COARIA extension (the external topic set has no loader)
WHEEL_LOADER_STATE = ("lift_joint", "tilt_joint", "articulation_joint")
# Genesis wheel joints (coaria.robots.wheel_loader.WheelLoaderSpec) -> published names
WHEEL_JOINTS = {"rear2left_wheel": "rear_left_wheel_joint",
                "rear2right_wheel": "rear_right_wheel_joint",
                "front2left_wheel": "front_left_wheel_joint",
                "front2right_wheel": "front_right_wheel_joint",
                # cad_wl (assets/models)
                "wheel_rear_left_joint": "rear_left_wheel_joint",
                "wheel_rear_right_joint": "rear_right_wheel_joint",
                "wheel_front_left_joint": "front_left_wheel_joint",
                "wheel_front_right_joint": "front_right_wheel_joint"}


@dataclass(frozen=True)
class JointMap:
    """native = sign * ext + offset (angles rad, rates rad/s; rates use the sign only)."""
    ext_name: str
    native: str  # COARIA joint role ("swing", "boom", ...)
    sign: float
    offset: float = 0.0
    note: str = ""

    def __post_init__(self) -> None:
        if self.sign not in (1.0, -1.0):
            raise ValueError("sign must be +1 or -1")

    def to_native(self, x: float) -> float:
        return self.sign * x + self.offset

    def to_ext(self, q: float) -> float:
        return self.sign * (q - self.offset)  # sign is +-1: its own inverse

    def rate_to_native(self, r: float) -> float:
        return self.sign * r

    def rate_to_ext(self, r: float) -> float:
        return self.sign * r

    def ext_limits(self, lo: float, hi: float) -> tuple[float, float]:
        a, b = self.to_ext(lo), self.to_ext(hi)
        return (min(a, b), max(a, b))


# Excavator: COARIA cad_backhoe (assets/models) under the external excavator joint names.
# External (inferred from the reference URDF axes): swing + = CCW seen from above; boom, arm and
# bucket turn about +y, so + = boom down, arm in (crowd), bucket curl.
# cad_backhoe (normalised frames): swing + = CCW; boom + = up; arm + = out; bucket + = curl.
# The arm offset (1.0 rad) only moves the external-side range near the reference excavator's (0.59 .. 2.69 rad);
# the zero poses of the two machines do not correspond geometrically.
EXCAVATOR_JOINTS = (
    JointMap("swing_joint", "swing", 1.0, 0.0, "CCW +, both"),
    JointMap("boom_joint", "boom", -1.0, 0.0, "external + = down; cad_backhoe + = up"),
    JointMap("arm_joint", "arm", -1.0, 1.0, "external + = crowd in; cad_backhoe + = out"),
    JointMap("bucket_joint", "bucket", 1.0, 0.0, "curl +, both"),
)
# Wheel loader (COARIA extension): same signs as the COARIA wheel-loader contract.
WHEEL_LOADER_JOINTS = (
    JointMap("lift_joint", "boom", 1.0, 0.0, "raise +"),
    JointMap("tilt_joint", "bucket", 1.0, 0.0, "tilt back (curl) +"),
    JointMap("articulation_joint", "articulation", 1.0, 0.0, "left +, state only"),
)


def joint_table(maps: Sequence[JointMap]) -> dict[str, JointMap]:
    return {m.ext_name: m for m in maps}


def wrap_angle(a: float) -> float:
    """Wrap to (-pi, pi]."""
    w = math.fmod(a + math.pi, 2.0 * math.pi)
    if w <= 0.0:
        w += 2.0 * math.pi
    return w - math.pi


# ---------------------------------------------------------------------------- JointCmd
class FrontMode(str, Enum):
    POSITION = "position"
    VELOCITY = "velocity"


CONTROL_TYPES = {0: FrontMode.POSITION, 1: FrontMode.VELOCITY}  # 2 = effort: not supported


@dataclass(frozen=True)
class ParsedJointCmd:
    mode: FrontMode
    values: dict[str, float]  # external joint name -> position (rad) or velocity (rad/s)
    ignored: tuple[str, ...] = ()  # names this machine does not have
    control_type_mismatch: bool = False  # accepted although control_type disagrees (0 = unset)


class ControlTypeMismatch(ValueError):
    """A JointCmd whose control_type names another mode than the bridge applies."""


def parse_joint_cmd(names: Sequence[str], control_type: int, position: Sequence[float],
                    velocity: Sequence[float], known: Sequence[str], mode: FrontMode,
                    use_control_type: bool = False,
                    ignore_control_type: bool = False) -> ParsedJointCmd:
    """Values of a JointCmd by joint name. `mode` is the bridge's front_control_mode.

    `control_type` handling:
    - `use_control_type`: the message picks the mode (0 position, 1 velocity; 2 effort refused).
    - default: the bridge mode applies. External clients (the reference controller, teleop) never set
      control_type, so 0 is taken as "unset" and accepted in velocity mode too (flagged as a
      mismatch for the counters). A non-zero control_type that disagrees with the bridge mode
      is refused (ControlTypeMismatch): applying the other array would drive the joints to
      the zeros a client puts there.
    - `ignore_control_type`: control_type is not looked at (the external simulator's behaviour).
    Raises ValueError for a message that cannot be applied as a whole."""
    mismatch = False
    if use_control_type:
        if control_type not in CONTROL_TYPES:
            raise ValueError(f"control_type {control_type} not supported (0 position, "
                             "1 velocity)")
        mode = CONTROL_TYPES[control_type]
    elif not ignore_control_type:
        declared = CONTROL_TYPES.get(control_type)
        if declared is not mode:
            if control_type != 0:
                raise ControlTypeMismatch(
                    f"control_type {control_type} but the bridge applies {mode.value} "
                    "(--front-control-mode)")
            mismatch = True
    arr = list(position) if mode is FrontMode.POSITION else list(velocity)
    if len(set(names)) != len(names):
        raise ValueError("duplicate joint names")
    values: dict[str, float] = {}
    ignored = []
    for i, n in enumerate(names):
        if n not in known:
            ignored.append(n)
            continue
        if i >= len(arr):
            raise ValueError(f"{mode.value} array has {len(arr)} entries, joint {n!r} is #{i}")
        x = float(arr[i])
        if not math.isfinite(x):
            raise ValueError(f"non-finite {mode.value} for {n!r}")
        values[n] = x
    if not values:
        raise ValueError(f"no known joint in {list(names)} (known: {list(known)})")
    return ParsedJointCmd(mode, values, tuple(ignored), mismatch)


def position_rate(target: float, current: float, kp: float, max_up: float,
                  max_down: float | None = None) -> float:
    """P control of a joint angle: rate demand (rad/s), limited."""
    lo = -(max_up if max_down is None else max_down)
    return min(max_up, max(lo, kp * (target - current)))


# ---------------------------------------------------------------------------- drive
def tracks_to_twist(v_left: float, v_right: float, gauge: float) -> tuple[float, float]:
    """Track speeds (m/s) -> (forward speed m/s, yaw rate rad/s, CCW +)."""
    return 0.5 * (v_left + v_right), (v_right - v_left) / gauge


def twist_to_tracks(v: float, w: float, gauge: float) -> tuple[float, float]:
    """(v, yaw rate) -> (left, right) track speeds (m/s)."""
    return v - 0.5 * gauge * w, v + 0.5 * gauge * w


def articulated_curvature(gamma: float, l_front: float, l_rear: float) -> float:
    """Steady-state path curvature (1/m) of the rear-axle centre for articulation angle gamma
    (left +): kappa = sin(g) / (l_front + l_rear cos(g)). l_rear: rear axle to hinge, l_front:
    hinge to front axle. No tyre slip."""
    return math.sin(gamma) / (l_front + l_rear * math.cos(gamma))


def articulated_yaw_rate(v: float, gamma: float, gamma_rate: float, l_front: float,
                         l_rear: float) -> float:
    """Yaw rate (rad/s) of the rear body for rear-axle speed v, articulation angle gamma (left +,
    front heading minus rear heading) and its rate. From the no-side-slip condition of both
    axles: (v sin g - l_front g_dot) / (l_front + l_rear cos g). The g_dot term turns the rear
    body against the steering while the angle changes. No tyre slip."""
    return (v * math.sin(gamma) - l_front * gamma_rate) / (l_front + l_rear * math.cos(gamma))


def articulation_for_curvature(kappa: float, l_front: float, l_rear: float,
                               limit: float) -> float:
    """Inverse of `articulated_curvature`, clamped to +-limit."""
    k_max = articulated_curvature(limit, l_front, l_rear)
    if abs(kappa) >= k_max:
        return math.copysign(limit, kappa)
    # sin g - kappa l_rear cos g = kappa l_front
    phi = math.atan(kappa * l_rear)
    s = kappa * l_front / math.hypot(1.0, kappa * l_rear)
    return phi + math.asin(max(-1.0, min(1.0, s)))


def twist_to_articulation(v: float, w: float, l_front: float, l_rear: float, limit: float,
                          hold: float, v_eps: float = 0.05) -> float:
    """cmd_vel (v, yaw rate) -> articulation angle target. Below `v_eps` the curvature w / v is
    undefined (an articulated machine cannot turn on the spot): keep `hold`."""
    if abs(v) < v_eps:
        return hold
    return articulation_for_curvature(w / v, l_front, l_rear, limit)


# ---------------------------------------------------------------------------- commands
@dataclass
class Entry:
    value: float
    recv_ns: int  # simulation time at receipt
    sequence: int


@dataclass
class Resolved:
    """What the machine applies this tick."""
    mode: FrontMode
    front: dict[str, float] = field(default_factory=dict)  # active joint entries (external units)
    drive: tuple[float, float] | None = None  # (v m/s, yaw rate rad/s), None = stop
    emg: bool = False


@dataclass
class BookStats:
    received: dict = field(default_factory=lambda: {"front": 0, "drive": 0, "emg": 0})
    rejected: int = 0
    ignored_names: int = 0
    expired: dict = field(default_factory=lambda: {"front": 0, "drive": 0})
    discarded_emg: int = 0  # commands received while emg_stop is held
    control_type_mismatch: int = 0  # front_cmd whose control_type disagreed (refused or 0)
    last_reject: str = ""


class CommandBook:
    """Latest external commands with receipt stamp, bridge sequence and TTL (thread-safe).

    Writers (ROS callbacks) and the reader (physics thread) only hold the lock for a dict
    update; nothing waits on ROS. Front entries are per joint (a JointCmd may name a subset).
    A mode change (front_control_mode via control_type) replaces all front entries."""

    def __init__(self, ttl_ns: int, mode: FrontMode) -> None:
        if type(ttl_ns) is not int or ttl_ns <= 0:
            raise ValueError("ttl_ns must be a positive integer")
        self.ttl_ns = ttl_ns
        self.default_mode = mode
        self._lock = threading.Lock()
        self._mode = mode
        self._front: dict[str, Entry] = {}
        self._drive: tuple[Entry, float] | None = None  # (entry for v, w)
        self._drive_source = ""
        self._emg = False
        self._seq = -1
        self.stats = BookStats()
        self.state = {"front": "none", "drive": "none"}  # none | active | expired

    def _next(self) -> int:
        self._seq += 1
        return self._seq

    def put_front(self, cmd: ParsedJointCmd, now_ns: int) -> int | None:
        with self._lock:
            self.stats.received["front"] += 1
            self.stats.ignored_names += len(cmd.ignored)
            self.stats.control_type_mismatch += int(cmd.control_type_mismatch)
            if self._emg:
                self.stats.discarded_emg += 1
                return None
            if cmd.mode is not self._mode:
                self._front.clear()
                self._mode = cmd.mode
            seq = self._next()
            for n, x in cmd.values.items():
                self._front[n] = Entry(x, now_ns, seq)
            return seq

    def put_drive(self, v: float, w: float, now_ns: int, source: str) -> int | None:
        if not (math.isfinite(v) and math.isfinite(w)):
            self.reject(f"{source}: non-finite drive command")
            return None
        with self._lock:
            self.stats.received["drive"] += 1
            if self._emg:
                self.stats.discarded_emg += 1
                return None
            seq = self._next()
            self._drive = (Entry(v, now_ns, seq), w)
            self._drive_source = source
            return seq

    def set_emg(self, on: bool) -> None:
        with self._lock:
            self.stats.received["emg"] += 1
            if on != self._emg:  # engaging or releasing: start again from no command
                self._front.clear()
                self._drive = None
                self._mode = self.default_mode
            self._emg = bool(on)

    def reject(self, reason: str, control_type_mismatch: bool = False) -> None:
        with self._lock:
            self.stats.rejected += 1
            self.stats.control_type_mismatch += int(control_type_mismatch)
            self.stats.last_reject = reason

    @property
    def emg(self) -> bool:
        return self._emg

    @property
    def last_sequence(self) -> int:
        return self._seq

    def resolve(self, now_ns: int) -> Resolved:
        """Drop expired entries (counted) and return what is in force at `now_ns`."""
        with self._lock:
            if self._emg:
                return Resolved(self._mode, emg=True)
            dead = [n for n, e in self._front.items() if now_ns - e.recv_ns >= self.ttl_ns]
            for n in dead:
                del self._front[n]
            if dead:
                self.stats.expired["front"] += 1
            if self._front:
                self.state["front"] = "active"
            elif dead or self.state["front"] == "active":
                self.state["front"] = "expired"
            drive = None
            if self._drive is not None:
                e, w = self._drive
                if now_ns - e.recv_ns >= self.ttl_ns:
                    self._drive = None
                    self.stats.expired["drive"] += 1
                    self.state["drive"] = "expired"
                else:
                    drive = (e.value, w)
                    self.state["drive"] = "active"
            front = {n: e.value for n, e in self._front.items()}
            return Resolved(self._mode, front, drive, False)

    def summary(self) -> dict[str, object]:
        with self._lock:
            s = self.stats
            return {"front_mode": self._mode.value, "emg_stop": self._emg,
                    "front_state": self.state["front"], "drive_state": self.state["drive"],
                    "drive_source": self._drive_source, "last_sequence": self._seq,
                    "received_front": s.received["front"], "received_drive": s.received["drive"],
                    "received_emg": s.received["emg"], "rejected": s.rejected,
                    "ignored_names": s.ignored_names, "expired_front": s.expired["front"],
                    "expired_drive": s.expired["drive"], "discarded_emg": s.discarded_emg,
                    "control_type_mismatch": s.control_type_mismatch,
                    "last_reject": s.last_reject, "ttl_s": self.ttl_ns / 1e9}


# ---------------------------------------------------------------------------- odometry
class DeadReckoning:
    """Planar pose from measured forward speed and yaw rate (midpoint rule), starting at the
    origin of the odometry frame. `scale` multiplies the measured speed (a calibration error
    to make odometry drift visibly from the simulated GNSS; 1.0 = exact)."""

    def __init__(self, scale: float = 1.0) -> None:
        self.scale = scale
        self.reset()

    def reset(self) -> None:
        self.x = self.y = self.yaw = 0.0
        self.v = self.w = 0.0

    def update(self, v: float, w: float, dt: float) -> None:
        self.v, self.w = v * self.scale, w
        mid = self.yaw + 0.5 * w * dt
        self.x += self.v * math.cos(mid) * dt
        self.y += self.v * math.sin(mid) * dt
        self.yaw = wrap_angle(self.yaw + w * dt)


def yaw_quat(yaw: float) -> tuple[float, float, float, float]:
    """(x, y, z, w) of a rotation about z."""
    return (0.0, 0.0, math.sin(0.5 * yaw), math.cos(0.5 * yaw))


def matrix_quat(R: Sequence[Sequence[float]]) -> tuple[float, float, float, float]:
    """(x, y, z, w) of a 3x3 rotation matrix (rows)."""
    m00, m01, m02 = R[0][0], R[0][1], R[0][2]
    m10, m11, m12 = R[1][0], R[1][1], R[1][2]
    m20, m21, m22 = R[2][0], R[2][1], R[2][2]
    tr = m00 + m11 + m22
    if tr > 0:
        s = 2.0 * math.sqrt(tr + 1.0)
        return ((m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, 0.25 * s)
    if m00 > m11 and m00 > m22:
        s = 2.0 * math.sqrt(1.0 + m00 - m11 - m22)
        return (0.25 * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s)
    if m11 > m22:
        s = 2.0 * math.sqrt(1.0 + m11 - m00 - m22)
        return ((m01 + m10) / s, 0.25 * s, (m12 + m21) / s, (m02 - m20) / s)
    s = 2.0 * math.sqrt(1.0 + m22 - m00 - m11)
    return ((m02 + m20) / s, (m12 + m21) / s, 0.25 * s, (m10 - m01) / s)


def quat_yaw(q: Sequence[float]) -> float:
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
