"""Sensor sampler: acquisition schedule, latency and health counters.

Each sensor is acquired every `100 / rate_hz` physics ticks (tick counted from the reset,
first acquisition at tick `period`). A frame carries its ACQUISITION stamp and is released
`round(latency / tick)` ticks later. A dropped sample produces no frame and is counted.
Unsupported types (strain, env, camera, lidar in this contract) are counted, never emitted.
Random streams are seeded per (suite seed, epoch, sensor name) through sha256, so they do not
depend on Python's per-process hash salt. Pure Python.
"""
from __future__ import annotations

import hashlib
import heapq
import random

from coaria.core.contracts import SensorFrame
from coaria.core.sensors import PAYLOAD_SIZE, SensorSuite
from coaria.machine_io.sensors.models import MODELS, SensorTaps


def sensor_seed(suite_seed: int, epoch: int, name: str) -> int:
    h = hashlib.sha256(f"{suite_seed}:{epoch}:{name}".encode()).digest()
    return int.from_bytes(h[:8], "little")


class SensorSampler:
    def __init__(self, suite: SensorSuite, tick_ns: int) -> None:
        self.suite, self.tick_ns = suite, tick_ns
        self.period: dict[str, int] = {}
        self.latency: dict[str, int] = {}
        for s in suite.sensors:
            per = 1_000_000_000 / s.rate_hz / tick_ns
            if abs(per - round(per)) > 1e-9 or round(per) < 1:
                raise ValueError(f"sensor {s.name}: {s.rate_hz} Hz is not a multiple of the "
                                 f"{tick_ns} ns tick")
            self.period[s.name] = round(per)
            self.latency[s.name] = round(s.latency_ns / tick_ns)
        self.reset(0)

    def reset(self, epoch: int) -> None:
        self.epoch = epoch
        self.models = {s.name: MODELS[s.type](s, self.suite.datum,
                                              random.Random(sensor_seed(self.suite.seed, epoch,
                                                                        s.name)))
                       for s in self.suite.sensors if s.supported}
        self._queue: list[tuple[int, int, int, SensorFrame]] = []
        self._n = 0
        self._health = {s.name: {"acquired": 0, "dropped": 0, "unsupported": 0}
                        for s in self.suite.sensors}

    def links(self) -> set[str]:
        return {s.mount.link for s in self.suite.sensors if s.supported and s.type in
                ("gnss", "imu", "gnss_heading", "gnss_velocity")}

    def due(self, tick: int) -> bool:
        return any(tick % p == 0 for p in self.period.values())

    def on_tick(self, tick: int, taps: SensorTaps | None) -> None:
        for order, s in enumerate(self.suite.sensors):
            if tick % self.period[s.name]:
                continue
            h = self._health[s.name]
            if not s.supported:
                h["unsupported"] += 1
                continue
            if taps is None:
                raise ValueError("sensor taps needed on a due tick")
            payload = self.models[s.name].sample(taps)
            if payload is None:
                h["dropped"] += 1
                continue
            h["acquired"] += 1
            n = PAYLOAD_SIZE[s.type]
            frame = SensorFrame(s.name, taps.stamp, s.frame_id, s.encoding, (n,), "float64",
                                "cpu", tuple(float(v) for v in payload))
            self._n += 1
            heapq.heappush(self._queue, (tick + self.latency[s.name], taps.stamp.ns,
                                         self._n * 64 + order, frame))

    def release(self, tick: int) -> list[SensorFrame]:
        out = []
        while self._queue and self._queue[0][0] <= tick:
            out.append(heapq.heappop(self._queue))
        out.sort(key=lambda e: (e[1], e[2]))  # acquisition order
        return [e[3] for e in out]

    @property
    def health(self) -> dict[str, dict[str, int]]:
        return {k: dict(v) for k, v in self._health.items()}


__all__ = ["SensorSampler", "sensor_seed"]
