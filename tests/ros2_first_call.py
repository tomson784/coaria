"""Waits for the ROS 2 tests: the first request of a client is not lost (`first_call`)."""
import time
import weakref

from coaria.adapters.ros2.first_call import wait_step_answers

_ANSWERED = weakref.WeakSet()


def step_ready(client, timeout=10.0):
    """Once per step client: 0-tick requests until the bridge answers. The client's executor
    runs in a thread of its own."""
    if client not in _ANSWERED and wait_step_answers(client, lambda *_: time.sleep(0.001),
                                                     timeout):
        _ANSWERED.add(client)
    return client in _ANSWERED


def request_seen(server_node, client_node, client):
    """Whether `server_node` has discovered the request writer of `client` (any service)."""
    topic = f"rq{client.srv_name}Request"

    def writers(node):
        return {bytes(i.endpoint_gid) for i in node.get_publishers_info_by_topic(
            topic, no_mangle=True) if i.node_name == client_node.get_name()}
    own = writers(client_node)
    return bool(own) and own <= writers(server_node)
