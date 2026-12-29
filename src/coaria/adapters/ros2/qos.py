"""QoS of the topics of the SIM bridges, and the sizes that follow from the largest lockstep step."""
from __future__ import annotations

import math

from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

FEEDBACK_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                          reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
REALTIME_COMMAND_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                                  reliability=ReliabilityPolicy.RELIABLE)
LOCKSTEP_COMMAND_QOS = QoSProfile(history=HistoryPolicy.KEEP_ALL,
                                  reliability=ReliabilityPolicy.RELIABLE)
CLOCK_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                       reliability=ReliabilityPolicy.BEST_EFFORT)
STATUS_QOS = FEEDBACK_QOS  # latest status for late joiners
# machine I/O lockstep: a step may span at most this many ticks (1 s at 100 Hz) so that every
# sensor message of the step fits the queue and the topic depth below
MAX_IO_STEP_TICKS = 100
# machine I/O sensors: reliable, depth = twice the messages of a 100 Hz sensor in the largest
# lockstep step
SENSOR_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=2 * MAX_IO_STEP_TICKS,
                        reliability=ReliabilityPolicy.RELIABLE)
INFO_QOS = FEEDBACK_QOS  # latched: late joiners get the contract description
# lockstep sensor sync markers: latched, so a client joining late gets the current counts as
# its baseline (it compares per-step differences, not totals since the epoch start)
SYNC_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                      reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)
# cameras. realtime: latest wins (best effort, depth 1, volatile)
CAMERA_RT_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                           reliability=ReliabilityPolicy.BEST_EFFORT,
                           durability=DurabilityPolicy.VOLATILE)


def camera_frames_per_step(tick_ns: int, camera_hz: int) -> int:
    """Frames of one camera in the largest lockstep step (MAX_IO_STEP_TICKS ticks)."""
    every = (1_000_000_000 // tick_ns) // camera_hz
    return math.ceil(MAX_IO_STEP_TICKS / every)


def camera_lockstep_qos(tick_ns: int, camera_hz: int) -> QoSProfile:
    """lockstep: reliable, depth = twice the frames of one camera in the largest step."""
    return QoSProfile(history=HistoryPolicy.KEEP_LAST,
                      depth=2 * camera_frames_per_step(tick_ns, camera_hz),
                      reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.VOLATILE)
