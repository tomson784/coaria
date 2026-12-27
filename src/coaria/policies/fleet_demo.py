"""The loading demo of four machines (`FleetDirector`): an excavator loads one dump truck, a wheel
loader the other. The trucks drive in, wait while they are loaded and drive away after the last
load.

It stands outside the scene: it gets what every machine reports of itself and returns a command
for each. "Truck in place" and "last load done" are dispatch signals between the machines, not
ground truth.

The behaviour is a sample, not part of the agreed contract."""
from __future__ import annotations

from collections.abc import Sequence

from coaria.core.contracts import Action, Observation
from coaria.policies.truck_route import RouteDriver
from coaria.robots.site_commands import SiteState


class FleetDirector:
    """`excavator` (`SiteState` -> command) loads the truck of the first of `drivers`, `loader`
    (`Observation` -> `Action`) that of the second. `events`: when a truck was sent off."""

    def __init__(self, excavator, loader, drivers: Sequence[RouteDriver]) -> None:
        self.excavator, self.loader = excavator, loader
        self.drivers = tuple(drivers)
        self.events: list[tuple[float, str]] = []

    def reset(self) -> None:
        for p in (self.excavator, self.loader, *self.drivers):
            if hasattr(p, "reset"):
                p.reset()
        self.events = []

    def dispatch(self, t: float) -> None:
        """The loaders wait for their truck; a truck leaves after the last load."""
        a, b = self.drivers
        self.excavator.dump_ready = a.parked
        self.loader.truck_ready = b.parked
        for name, driver, done in (
                ("truck_a", a, self.excavator.phase in ("home", "done")),
                ("truck_b", b, self.loader.phase in ("park", "done"))):
            if driver.parked and done:
                driver.depart(t)
                self.events.append((round(t, 2), f"{name} leaves"))

    def work(self, state: SiteState, obs: Observation) -> tuple[object, Action]:
        """The commands of the excavator and the wheel loader."""
        return self.excavator.act(state), self.loader.act(obs)

    def drive(self, states: Sequence[SiteState], dt: float, t: float
              ) -> list[tuple[float, float]]:
        """Travel speed [m/s] and yaw rate [rad/s] of every truck for the next `dt` seconds."""
        return [d.drive(s.x, s.y, s.yaw, dt, t) for d, s in zip(self.drivers, states, strict=True)]

    def finished(self) -> bool:
        return all(d.phase == "gone" for d in self.drivers)


__all__ = ["FleetDirector"]
