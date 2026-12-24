"""`safe_subscribe`: subscriptions of algorithm-side nodes.

Algorithm-side nodes (controller, samples, user algorithms that adopt this helper) subscribe
only through `safe_subscribe`, which refuses any topic whose fully resolved name lies in the
evaluation namespace (`EVAL_PREFIX`, ground truth). This is a guard against wiring mistakes in
the samples, not an access control: ROS itself does not stop another node from subscribing.
ROS-free (works with any object that has `resolve_topic_name` / `create_subscription`).
"""
from __future__ import annotations

from coaria.adapters.ros2.config import EVAL_PREFIX


def is_eval_topic(full_name: str) -> bool:
    return full_name == EVAL_PREFIX or full_name.startswith(EVAL_PREFIX + "/")


def safe_subscribe(node, msg_type, topic: str, callback, qos, **kw):
    """`node.create_subscription(...)`, refused (ValueError) for the evaluation namespace."""
    full = node.resolve_topic_name(topic)
    if is_eval_topic(full):
        raise ValueError(f"refusing to subscribe to {full}: evaluation-only topic (ground "
                         "truth is never an algorithm input)")
    return node.create_subscription(msg_type, topic, callback, qos, **kw)


__all__ = ["is_eval_topic", "safe_subscribe"]
