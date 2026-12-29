"""Response of a machine to its commands: the delay between a command and the actuator targets.

One `JointResponse` belongs to one machine. In every physics tick it gets the commands of all
driven channels (work joints, then wheels / tracks or travel speed and yaw rate) and returns the
commands that act in this tick. Each channel carries a position, a velocity or a torque, so the
interface does not depend on the kind of machine, the number of joints or the physics rate. The
channels are handed over together: a model may couple them (a shared pump).

- `ActuatorConfig`: which model a machine uses and its values. "none": the commands act at once.
- `PerJointResponse` ("per_joint"): every channel on its own, dead time -> first-order lag ->
  rate limit (`ChannelDynamics`).
- A model of your own: a `JointResponse` class, given as "package.module:Class" or
  "path/to/file.py:Class".
- `CommandResponse`: what a machine holds; it makes the model for the form of command in use.

Rules that every model keeps to:

- A position channel gets the target position itself, not a rate derived from it.
- A velocity whose command is 0 gets to exactly 0 (a joint is held at rate 0).
- `hold` (no valid command): the velocity channels get 0 and go through the model like any other
  command, so the machine needs its response time to stop. The machine holds the joints of
  position and torque channels where they are, at once, and goes on until the model returns a value
  for them again (None: hold): a joint is never left without a torque while a command is on its way.

The simulator's model of a machine, not a safety function. Pure Python (stdlib only).
"""
from __future__ import annotations

from abc import ABC, abstractmethod
from collections import deque
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from inspect import isabstract
from math import exp, inf, isfinite

from coaria.core.machine import JOINT_MODES
from coaria.core.machine_io import ActuatorSpec
from coaria.core.plugins import load_attribute

__all__ = ["DEFAULT_KEY", "JOINT_RESPONSES", "NO_RESPONSE", "TRAVEL", "ActuatorConfig",
           "ChannelDynamics", "CommandResponse", "DelayLine", "JointResponse",
           "PerJointResponse", "ResponseChannel", "actuator_config", "clamp", "drive_channel", "torque_channel",
           "velocity_channel"]

NO_RESPONSE = "none"
DEFAULT_KEY = "default"  # settings of the channels without their own
TRAVEL = "travel"  # group of the channels that move the machine over the ground
JOINT_SPEC_TYPES = ("identity", "deadtime", "deadtime_lag")
SNAP = 1e-3  # share of the scale of a velocity below which, on its way to 0, it becomes 0


def clamp(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else (min(x, hi))


# ------------------------------------------------------------------ one channel
class DelayLine:
    """Pure delay of n ticks (n = round(deadtime / tick))."""

    def __init__(self, n: int, init: float) -> None:
        if n < 0:
            raise ValueError("delay must be >= 0 ticks")
        self.n = n
        self.buf: deque[float] = deque([init] * n, maxlen=n) if n else deque()

    def push(self, x: float) -> float:
        if self.n == 0:
            return x
        y = self.buf[0]
        self.buf.append(x)  # maxlen drops the oldest (= y)
        return y


class ChannelDynamics:
    """deadtime -> first-order lag -> rate limit -> backlash (play band).

    snap: a lag on its way to 0 becomes exactly 0 below this value (0: it only approaches)."""

    def __init__(self, spec: ActuatorSpec, tick_ns: int, init: float,
                 discrete: bool = False, snap: float = 0.0) -> None:
        dt = tick_ns / 1e9
        self.delay = DelayLine(round(spec.deadtime_s * 1e9 / tick_ns), init)
        self.discrete = discrete
        self.a = exp(-dt / spec.tau_s) if spec.tau_s > 0 and not discrete else 0.0
        self.max_step = (None if spec.rate_limit_per_s is None or discrete
                         else spec.rate_limit_per_s * dt)
        self.half_play = 0.0 if discrete else spec.backlash / 2.0
        self.snap = snap
        self.lag = self.rl = self.out = init

    def step(self, x: float) -> float:
        d = self.delay.push(x)
        if self.discrete:
            self.out = d
            return d
        self.lag = self.a * self.lag + (1.0 - self.a) * d
        if d == 0.0 and abs(self.lag) < self.snap:
            self.lag = 0.0
        y = self.lag
        if self.max_step is not None:
            y = self.rl + clamp(y - self.rl, -self.max_step, self.max_step)
        self.rl = y
        if self.half_play > 0:  # output follows only once the input leaves the play band
            if y > self.out + self.half_play:
                self.out = y - self.half_play
            elif y < self.out - self.half_play:
                self.out = y + self.half_play
        else:
            self.out = y
        return self.out


# ------------------------------------------------------------------ settings
@dataclass(frozen=True, slots=True)
class ResponseChannel:
    """One driven channel. `name`: the joint or drive; `group`: its role ("boom"), or `TRAVEL`
    for what moves the machine over the ground. Settings may use either."""
    name: str
    group: str
    mode: str  # "position" | "velocity" | "torque"
    lower: float  # range of the command [rad, rad/s, N m; m, m/s, N]; infinite: the machine's
    upper: float  # own limits count
    scale: float = 1.0  # size of a usual command: a velocity ends at 0 below `SNAP` of it

    def __post_init__(self) -> None:
        if self.mode not in JOINT_MODES:
            raise ValueError(f"channel {self.name}: mode must be one of {JOINT_MODES}")
        if not self.lower <= self.upper:
            raise ValueError(f"channel {self.name}: lower must be <= upper")

    @property
    def takes_rate_limit(self) -> bool:
        """A position is approached within the joint speed and the travel within its ramp."""
        return self.mode != "position" and self.group != TRAVEL


@dataclass(frozen=True)
class ActuatorConfig:
    """Response of one machine to its commands.

    model: "none", a name in `JOINT_RESPONSES`, "package.module:Class" or "path/to/file.py:Class".
    channels: `ActuatorSpec` (types identity, deadtime, deadtime_lag) by joint or drive name, role,
    "travel" or "default"; the first of these that is given counts for a channel, without any the
    channel has no delay. `rate_limit_per_s` is the change of a velocity or torque command per
    second [rad/s^2, N m/s]; position channels and the travel do not take one.
    params: values for a class of your own."""
    model: str = NO_RESPONSE
    channels: Mapping[str, ActuatorSpec] = field(default_factory=dict)
    params: Mapping[str, object] = field(default_factory=dict)

    def __post_init__(self) -> None:
        m = self.model
        if m != NO_RESPONSE and m not in JOINT_RESPONSES and ":" not in m:
            raise ValueError(f"unknown actuator model {m!r} (one of {NO_RESPONSE}, "
                             f"{', '.join(JOINT_RESPONSES)}, 'package.module:Class' or "
                             "'file.py:Class')")
        for key, s in self.channels.items():
            if not isinstance(s, ActuatorSpec):
                raise TypeError(f"actuators {key!r}: an ActuatorSpec is needed, not "
                                f"{type(s).__name__}")
            if s.type not in JOINT_SPEC_TYPES:
                raise ValueError(f"actuators {key!r}: type {s.type!r} belongs to a machine I/O "
                                 f"profile (joints: {', '.join(JOINT_SPEC_TYPES)})")
            if not all(isfinite(x) for x in (s.deadtime_s, s.tau_s, s.rate_limit_per_s or 0.0)):
                raise ValueError(f"actuators {key!r}: the values must be finite")
        if m == NO_RESPONSE and (self.channels or self.params):
            raise ValueError("actuators: values are given but the model is 'none'")
        if m in JOINT_RESPONSES and self.params:
            raise ValueError(f"actuators: model {m!r} takes no params")

    def key_of(self, c: ResponseChannel) -> str | None:
        """The key of `channels` that counts for `c`."""
        return next((k for k in (c.name, c.group, DEFAULT_KEY) if k in self.channels), None)

    def spec(self, c: ResponseChannel) -> ActuatorSpec:
        """The settings of `c`, without a rate limit where it takes none."""
        key = self.key_of(c)
        if key is None:
            return ActuatorSpec("identity")
        s = self.channels[key]
        if s.rate_limit_per_s is not None and not c.takes_rate_limit:
            s = ActuatorSpec("deadtime_lag", s.deadtime_s, s.tau_s)
        return s


def actuator_config(value: ActuatorConfig | str | None) -> ActuatorConfig:
    """`value` itself, or the configuration of a model name (None: "none")."""
    if value is None:
        return ActuatorConfig()
    if isinstance(value, str):
        return ActuatorConfig(value)
    if not isinstance(value, ActuatorConfig):
        raise TypeError("actuators must be None, a model name or an ActuatorConfig, not "
                        f"{type(value).__name__}")
    return value


# ------------------------------------------------------------------ models
class JointResponse(ABC):
    """Response model of one machine for the channels it is made with."""

    def __init__(self, channels: Sequence[ResponseChannel], tick_ns: int,
                 config: ActuatorConfig) -> None:
        self.channels = tuple(channels)
        self.tick_ns = tick_ns
        self.config = config

    @abstractmethod
    def reset(self, position: Sequence[float]) -> None:
        """Start at rest: velocities 0, the machine holds the joints of position and torque
        channels at `position` (one value per channel, 0 for the travel and the drives)."""

    @abstractmethod
    def step(self, command: Sequence[float], position: Sequence[float],
             velocity: Sequence[float], hold: bool) -> Sequence[float | None]:
        """The commands that act in this tick, one per channel in its unit; None for a position or
        torque channel: the machine holds the joint. command: the inputs in effect, within the
        ranges of the channels. position, velocity: of the channels now (joints: position and its
        change since the last tick; travel and drives: 0 and the measured speed). hold: no valid
        command, see the module text."""


class PerJointResponse(JointResponse):
    """Every channel on its own: dead time -> first-order lag -> rate limit. After a hold a position
    or torque channel stays held for the dead time of the first command; then the position goes on
    from the joint, the torque starts with that command."""

    def __init__(self, channels: Sequence[ResponseChannel], tick_ns: int,
                 config: ActuatorConfig) -> None:
        super().__init__(channels, tick_ns, config)
        self._specs = [config.spec(c) for c in self.channels]
        self._start()

    def _start(self) -> None:
        self._dyn = [self._dynamics(i, 0.0) if c.mode == "velocity" else None
                     for i, c in enumerate(self.channels)]  # None: held
        self._wait = [0] * len(self.channels)  # ticks until the first command is there

    def _dynamics(self, i: int, init: float) -> ChannelDynamics:
        c = self.channels[i]
        return ChannelDynamics(self._specs[i], self.tick_ns, init,
                               snap=SNAP * c.scale if c.mode == "velocity" else 0.0)

    def reset(self, position: Sequence[float]) -> None:
        self._start()

    def step(self, command: Sequence[float], position: Sequence[float],
             velocity: Sequence[float], hold: bool) -> list[float | None]:
        out: list[float | None] = []
        for i, c in enumerate(self.channels):
            if c.mode != "velocity":
                if hold:
                    self._dyn[i] = None
                    out.append(None)
                    continue
                if self._dyn[i] is None:
                    init = position[i] if c.mode == "position" else command[i]
                    self._dyn[i] = self._dynamics(i, init)
                    self._wait[i] = self._dyn[i].delay.n
            y = self._dyn[i].step(command[i])
            if self._wait[i] > 0:
                self._wait[i] -= 1
                y = None
            out.append(y)
        return out


JOINT_RESPONSES: dict[str, type[JointResponse]] = {"per_joint": PerJointResponse}


# ------------------------------------------------------------------ in a machine
class CommandResponse:
    """The response of one machine. A machine takes commands of several forms (travel speed and
    yaw rate, or the drives one by one; an angle, or a rate of the articulation): `forms` has the
    channels of each. The model is made at the first command of a form and starts at rest there;
    a change of the form starts it anew."""

    def __init__(self, config: ActuatorConfig, machine: str,
                 forms: Mapping[str, Sequence[ResponseChannel]]) -> None:
        """ValueError (TypeError: no JointResponse) for a class that cannot be loaded, for a key of the settings that is no
        channel of the machine and for a rate limit that no channel takes."""
        self.config, self.machine = config, machine
        self.forms = {k: tuple(v) for k, v in forms.items()}
        channels = [c for cs in self.forms.values() for c in cs]
        names = dict.fromkeys(n for c in channels for n in (c.group, c.name))
        for key, spec in config.channels.items():
            if key == DEFAULT_KEY:
                continue
            if key not in names:
                raise ValueError(f"{machine}: actuators has no channel {key!r} (one of "
                                 f"{DEFAULT_KEY}, {', '.join(names)})")
            if spec.rate_limit_per_s is not None and not any(
                    c.takes_rate_limit for c in channels if key in (c.name, c.group)):
                raise ValueError(f"{machine}: actuators {key!r} takes no rate_limit_per_s (a "
                                 "position is approached within the joint speed, the travel "
                                 "within its ramp)")
        self._cls = self._load(config.model)
        self.clear()

    def _load(self, model: str) -> type[JointResponse]:
        if model in JOINT_RESPONSES:
            return JOINT_RESPONSES[model]
        try:
            cls = load_attribute(model, "actuator model")
        except Exception as e:  # the developer's code
            raise ValueError(f"actuator model {model!r}: {type(e).__name__}: {e}") from e
        if not (isinstance(cls, type) and issubclass(cls, JointResponse)):
            raise TypeError(f"actuator model {model!r} is no coaria.core.joint_response."
                            "JointResponse class")
        if isabstract(cls):
            raise TypeError(f"actuator model {model!r} needs the methods "
                            f"{', '.join(sorted(cls.__abstractmethods__))}")
        return cls

    def _make(self, form: str, dt: float) -> JointResponse:
        try:
            return self._cls(self.forms[form], round(dt * 1e9), self.config)
        except Exception as e:  # the developer's code
            raise ValueError(f"{self.machine}: actuator model {self.config.model!r}: "
                             f"{type(e).__name__}: {e}") from e

    def clear(self) -> None:
        """At rest again: a new episode."""
        self._form: str | None = None
        self._model: JointResponse | None = None
        self._last: list[float] = []

    def step(self, form: str, command: Mapping[str, float], position: Mapping[str, float],
             speed: Mapping[str, float], dt: float, hold: bool = False
             ) -> dict[str, float | None]:
        """`command` by channel name (missing: 0) -> the commands that act in this tick, None for a
        joint that the machine holds. position: of the joints now; speed: of the travel and drive
        channels now."""
        channels = self.forms[form]
        q = [float(position.get(c.name, 0.0)) for c in channels]
        if form != self._form or self._model is None:
            self._model = self._make(form, dt)
            self._model.reset(q)
            self._form, self._last = form, q
        dq = [float(speed[c.name]) if c.name in speed else (a - b) / dt
              for c, a, b in zip(channels, q, self._last, strict=True)]
        self._last = q
        u = [clamp(float(command.get(c.name, 0.0)), c.lower, c.upper) for c in channels]
        out = [None if x is None else float(x) for x in self._model.step(u, q, dq, hold)]
        if len(out) != len(channels) or not all(
                c.mode != "velocity" if x is None else isfinite(x)
                for c, x in zip(channels, out, strict=True)):
            raise ValueError(f"{self.machine}: actuator model {self.config.model!r} must return "
                             f"{len(channels)} finite values (None: position and torque channels "
                             f"only), got {out}")
        return {c.name: x for c, x in zip(channels, out, strict=True)}


def velocity_channel(name: str, group: str, limit: float) -> ResponseChannel:
    return ResponseChannel(name, group, "velocity", -limit, limit, limit)


def drive_channel(name: str, limit: float) -> ResponseChannel:
    """Wheel or track: `limit` is its scale only, the machine takes the speed as it is."""
    return ResponseChannel(name, TRAVEL, "velocity", -inf, inf, limit)


def torque_channel(name: str, group: str) -> ResponseChannel:
    """Without a range: the machine clamps the torque to the effort limit and counts that."""
    return ResponseChannel(name, group, "torque", -inf, inf)
