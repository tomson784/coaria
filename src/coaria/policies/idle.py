"""Idle policies: the machines stand in the field and do nothing (`--policy idle` of the run scripts).

Travel 0 and every work joint held where it is (rate 0). The kinematic machines then keep their
pose exactly; the physical ones keep their PD targets, so their own controllers hold
the start pose against gravity (they may sag by the PD's steady-state error, they do not fall).
The wheel loader's articulation is an angle command: it is held at the angle of the first
observation. The phase is always "idle" and never "done", so a run lasts `--seconds`.

The idle behaviour is a sample, not part of the agreed contract.
"""
from __future__ import annotations

from coaria.core.contracts import Action, Observation

IDLE_PHASE = "idle"


class IdleSitePolicy:
    """Site machines (`coaria.backends.genesis_site`, the fleet's excavator): a zero
    `MachineCommand` every control step. Same attributes as the demo policies
    (`site_scripts._Phased`): phase, phase_t, log [(phase, t)], timeouts."""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.phase = IDLE_PHASE
        self.phase_t = 0.0
        self.log: list[tuple[str, float]] = [(IDLE_PHASE, 0.0)]
        self.timeouts: list[tuple[str, float]] = []
        self.cycle = 0  # read by run_fleet.py / fleet telemetry like ExcavatorDigPolicy.cycle
        self._last_t: float | None = None

    def act(self, s):
        from coaria.backends.genesis_site import MachineCommand  # no Genesis import
        if self._last_t is not None:
            self.phase_t += s.t - self._last_t
        self._last_t = s.t
        return MachineCommand()


class IdleWheelLoaderPolicy:
    """Wheel loaders (contract `Action`, genesis_wl and the fleet's loader): speed 0, boom and
    bucket rate 0, articulation held at the first observed angle. Same attributes as
    `WheelLoaderDigPolicy` / `TruckLoadingPolicy`: phase, phase_t, log [(t, phase)], timeouts,
    pass_k."""

    def __init__(self, period_ns: int) -> None:
        self.period_ns = int(period_ns)
        self.reset()

    def reset(self) -> None:
        self.sequence = 0
        self.phase = IDLE_PHASE
        self.phase_t = 0.0
        self.log: list[tuple[float, str]] = [(0.0, IDLE_PHASE)]
        self.timeouts: list[tuple[float, str]] = []
        self.pass_k = 0  # read by run_fleet.py / fleet telemetry like TruckLoadingPolicy.pass_k
        self.articulation: float | None = None
        self._last_ns: int | None = None

    def act(self, obs: Observation) -> Action:
        if self._last_ns is not None:
            self.phase_t += (obs.stamp.ns - self._last_ns) / 1e9
        self._last_ns = obs.stamp.ns
        if self.articulation is None:
            self.articulation = float(obs.state.articulation_angle)
        self.sequence += 1
        return Action(obs.stamp, obs.stamp.ns + self.period_ns + 1, self.sequence,
                      0.0, self.articulation, 0.0, 0.0)
