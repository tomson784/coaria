"""`HostedScene`: a `MachineScene` that a simulator (`genesis_site`, `genesis_fleet`) or the
wheel-loader backend (`genesis_wl`) commands, resets and draws at its own times."""
from __future__ import annotations

from coaria.backends.machine_scene import RELAX_HZ, MachineScene
from coaria.backends.parts.scene_start import check_not_in_pit


class HostedScene(MachineScene):
    """The host has checked its configuration, and shows what it needs of the scene."""

    def __init__(self, cfg) -> None:
        super().__init__(cfg)
        for m in self._members:
            m.driven_by_host = True

    def _check_rate(self, hz: int) -> None:
        """The stamps of the simulators are whole ns, rounded down."""
        if hz % RELAX_HZ:
            raise ValueError(f"physics_hz must be a multiple of {RELAX_HZ}")

    def _check(self) -> None:
        """The layout and the background are up to the host, except that no machine starts in a pit."""
        if self.terrain.pit_box is not None:
            for m in self._members:
                check_not_in_pit(m, self.terrain)

    def check_grip(self, ground_grip: str) -> None:
        """ValueError if the configuration of the host asks for another grip than the bodies have."""
        p = self._physics
        if p is not None and ground_grip != p.ground_grip:
            raise ValueError(f"ground_grip: the scene was built for {p.ground_grip!r}; "
                             f"{ground_grip!r} needs a new simulator")

    @property
    def body_scene(self):
        """The Genesis scene that is stepped; None without a simulated machine, grains and
        particles."""
        return self._physics.scene if self._physics is not None else None

    @property
    def cams(self) -> dict:
        return self._view.cams if self._view is not None else {}

    @property
    def pool(self):
        """`grain_pool.GrainPool`, None without grains."""
        return self._grains.pool if self._grains is not None else None

    @property
    def particles(self):
        """`scene_particles.SceneParticles`, None without particles."""
        return self._particles


__all__ = ["HostedScene"]
