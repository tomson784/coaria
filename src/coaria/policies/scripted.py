"""Toy policy for contract testing; not an autonomous excavation policy."""
from coaria.core.contracts import Action, Observation


class ScriptedPolicy:
    def __init__(self, period_ns: int) -> None:
        self.period_ns = period_ns
        self.sequence = 0

    def reset(self) -> None:
        self.sequence = 0

    def act(self, observation: Observation) -> Action:
        self.sequence += 1
        return Action(observation.stamp, observation.stamp.ns + self.period_ns,
                      self.sequence, 0.5, 0.1, 0.05, 0.0)
