"""Direct in-process stepping; never imports ROS or converts bulk sensor buffers."""
from dataclasses import dataclass
from time import perf_counter_ns

from .config import RunConfig
from .contracts import Observation
from .interfaces import Policy, SimulationBackend


@dataclass(frozen=True, slots=True)
class RunResult:
    final: Observation
    elapsed_ns: int
    sim_ns: int
    steps: int

    @property
    def rtf(self) -> float:
        return self.sim_ns / max(self.elapsed_ns, 1)


def run_episode(backend: SimulationBackend, policy: Policy, config: RunConfig) -> RunResult:
    backend.connect()
    try:
        obs = backend.reset(seed=config.seed)
        policy.reset()
        start_stamp = obs.stamp
        start = perf_counter_ns()
        for _ in range(config.steps):
            backend.send_action(policy.act(obs))
            obs = backend.step(config.control_ticks)
        elapsed = perf_counter_ns() - start
        if not obs.stamp.same_clock(start_stamp):
            raise RuntimeError("unexpected clock or epoch change during episode")
        return RunResult(obs, elapsed, obs.stamp.ns - start_stamp.ns, config.steps)
    finally:
        backend.disconnect()
