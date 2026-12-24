"""Controllers between the target level (`Action`) and the machine level (`MachineCommand`).

Pure Python, no simulator / ROS / NumPy / Torch imports: usable on the direct path (tests,
learning) and from the ROS 2 adapter (coaria.adapters.ros2.tracker). Inputs are machine
feedback only; no ground truth.
"""
from .front_sequence import (
    FrontCommand,
    FrontSequenceParams,
    FrontSequencer,
    JointSpec,
    SequenceStep,
    make_sequencer,
)
from .path_following import PathCommand, PathFollowerParams, Pose2D, PurePursuit
from .rule_sequence import RaiseLowerParams, RaiseLowerPolicy
from .target_tracking import (
    TARGET_SCHEMA,
    TargetTracker,
    TrackerParams,
    action_to_target_command,
    observation_from_feedback,
    target_command_to_action,
)

__all__ = ["TARGET_SCHEMA", "FrontCommand", "FrontSequenceParams", "FrontSequencer",
           "JointSpec", "PathCommand", "PathFollowerParams", "Pose2D", "PurePursuit",
           "RaiseLowerParams", "RaiseLowerPolicy", "SequenceStep", "TargetTracker",
           "TrackerParams", "action_to_target_command", "make_sequencer",
           "observation_from_feedback", "target_command_to_action"]
