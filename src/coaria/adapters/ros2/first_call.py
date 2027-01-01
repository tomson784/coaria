"""The first call of a lockstep client.

With Fast DDS (the default of ROS 2) a request sent before the bridge has discovered the client
is lost: no answer ever comes. `wait_for_service` does not exclude this, it only says that the
client has discovered the bridge. So a lockstep client first sends a request of 0 ticks, which the
bridge refuses without stepping, and repeats it until an answer comes. A request that steps must
not be repeated this way: if only its answer is late, the simulation steps twice.

Importing this module does not import rclpy.
"""
from __future__ import annotations

import time
from collections.abc import Callable

REPEAT_S = 0.5


def wait_step_answers(client, spin: Callable[[object, float], object], timeout_s: float,
                      stopped: Callable[[], bool] = lambda: False) -> bool:
    """Repeat a request of 0 ticks on `client` (Step or SceneStep) until the bridge answers.
    `spin(future, seconds)` lets the client's executor run for at most that time, or only sleeps
    if another thread spins it. False after `timeout_s` or when `stopped()`."""
    end = time.monotonic() + timeout_s
    while time.monotonic() < end and not stopped():
        if not client.wait_for_service(timeout_sec=0.05):
            continue
        fut = client.call_async(client.srv_type.Request(ticks=0))
        again = min(time.monotonic() + REPEAT_S, end)
        while not fut.done() and time.monotonic() < again and not stopped():
            spin(fut, 0.05)
        if fut.done():
            return True
        client.remove_pending_request(fut)
    return False
