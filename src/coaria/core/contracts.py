"""Versioned semantic contract. No simulator, ROS, NumPy or Torch imports."""
from dataclasses import dataclass, field
from enum import Enum
from math import isfinite
from typing import TYPE_CHECKING, Any

from .naming import STATE_SOURCES_LEGACY, warn_renamed

if TYPE_CHECKING:
    from .machine import MachineFeedback

INTERFACE_VERSION = "0.4.0"  # provisional until agreed with the real-machine integrator
# (0.2: machine level,
# 0.3: machine I/O roles, RAW profiles and sensor suites;
# 0.4: names — motion model, controller, ideal, dump_truck, grains)


class ClockDomain(str, Enum):
    SIM = "sim"
    ROS = "ros"
    REPLAY = "replay"
    STEADY = "steady"


@dataclass(frozen=True, slots=True)
class Stamp:
    ns: int
    domain: ClockDomain
    epoch: int

    def __post_init__(self) -> None:
        if type(self.ns) is not int or type(self.epoch) is not int:
            raise ValueError("stamp ns and epoch must be integers")
        if self.ns < 0 or self.epoch < 0 or not isinstance(self.domain, ClockDomain):
            raise ValueError("invalid stamp")

    def same_clock(self, other: "Stamp") -> bool:
        return self.domain == other.domain and self.epoch == other.epoch


@dataclass(frozen=True, slots=True)
class RobotState:
    vehicle_velocity: float = 0.0  # m/s, forward positive
    articulation_angle: float = 0.0  # rad, left positive
    boom_angle: float = 0.0  # rad, raising positive
    bucket_angle: float = 0.0  # rad, curling positive


@dataclass(frozen=True, slots=True)
class SensorFrame:
    """Optional bulk-data descriptor; payload remains in its original memory space.

    Producer must guarantee immutability/lifetime while consumer holds the frame.
    This descriptor itself does NOT implement ownership leases or CUDA synchronization.
    """
    name: str
    stamp: Stamp
    frame_id: str
    encoding: str
    shape: tuple[int, ...]
    dtype: str
    device: str
    payload: Any = field(repr=False, compare=False)


@dataclass(frozen=True, slots=True)
class Observation:
    stamp: Stamp
    state: RobotState
    sensors: tuple[SensorFrame, ...] = ()
    machine: "MachineFeedback | None" = None  # machine-level feedback, if provided


@dataclass(frozen=True, slots=True)
class Action:
    stamp: Stamp  # observation clock, not host wall time
    valid_until_ns: int  # exclusive
    sequence: int
    target_vehicle_velocity: float = 0.0
    target_articulation_angle: float = 0.0
    target_boom_velocity: float = 0.0
    target_bucket_velocity: float = 0.0

    def __post_init__(self) -> None:
        if (type(self.sequence) is not int or type(self.valid_until_ns) is not int
                or self.sequence < 0 or self.valid_until_ns <= self.stamp.ns):
            raise ValueError("invalid action sequence or expiration")
        if not all(isfinite(x) for x in self.values):
            raise ValueError("action values must be finite")

    @property
    def values(self) -> tuple[float, float, float, float]:
        return (self.target_vehicle_velocity, self.target_articulation_angle,
                self.target_boom_velocity, self.target_bucket_velocity)

    def valid_at(self, now: Stamp) -> bool:
        return (self.stamp.same_clock(now)
                and self.stamp.ns <= now.ns < self.valid_until_ns)


STATE_SOURCES = ("ideal", "measured")


@dataclass(frozen=True, slots=True)
class Capabilities:
    name: str
    simulation: bool
    can_step: bool
    can_reset: bool
    devices: tuple[str, ...] = ("cpu",)
    sensors: tuple[str, ...] = ()
    # Where `Observation.state` / `.machine` values come from: "ideal" = ideal
    # simulator values (exact joint angles, rigid-body speed: sim-only, a real machine cannot
    # report them as such; old name "privileged", still accepted with a DeprecationWarning);
    # "measured" = only what the machine reports (feedback channels with their latency /
    # noise / quantum; `state` is the default RobotState()). Sensor frames are classified per
    # sensor, not here.
    state_source: str = "ideal"

    def __post_init__(self) -> None:
        if self.state_source in STATE_SOURCES_LEGACY:  # pre-0.4 name
            new = STATE_SOURCES_LEGACY[self.state_source]
            warn_renamed(f"state_source={self.state_source}", f"state_source={new}",
                         "Capabilities", stacklevel=3)
            object.__setattr__(self, "state_source", new)
        if self.state_source not in STATE_SOURCES:
            raise ValueError(f"state_source must be one of {STATE_SOURCES}")
