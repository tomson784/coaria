"""Starter config intentionally supports only the deterministic mock backend."""
import tomllib
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True, slots=True)
class RunConfig:
    backend: str = "mock"
    physics_hz: int = 100
    control_hz: int = 20
    terrain_hz: int = 20
    camera_hz: int = 20
    lidar_hz: int = 10
    imu_hz: int = 100
    steps: int = 100  # control steps
    seed: int = 0

    def __post_init__(self) -> None:
        if self.backend != "mock":
            raise ValueError(f"backend {self.backend!r} is not implemented; only mock is enabled")
        if type(self.physics_hz) is not int or not 0 < self.physics_hz <= 1_000_000_000:
            raise ValueError("physics_hz must be a positive integer <= 1e9")
        if 1_000_000_000 % self.physics_hz:
            raise ValueError("physics_hz must divide 1e9 for exact integer timestamps")
        for name in ("control_hz", "terrain_hz", "camera_hz", "lidar_hz", "imu_hz"):
            hz = getattr(self, name)
            if type(hz) is not int or hz <= 0 or self.physics_hz % hz:
                raise ValueError(f"{name} must be a positive integer divisor of physics_hz")
        if type(self.steps) is not int or self.steps <= 0:
            raise ValueError("steps must be a positive integer")
        if type(self.seed) is not int or self.seed < 0:
            raise ValueError("seed must be a nonnegative integer")

    @property
    def tick_ns(self) -> int:
        return 1_000_000_000 // self.physics_hz

    @property
    def control_ticks(self) -> int:
        return self.physics_hz // self.control_hz


def load_config(path: str | Path) -> RunConfig:
    with open(path, "rb") as f:
        data = tomllib.load(f)
    if set(data) != {"run"} or not isinstance(data["run"], dict):
        raise ValueError("config must contain only [run]")
    return RunConfig(**data["run"])
