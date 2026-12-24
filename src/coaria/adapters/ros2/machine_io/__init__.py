"""Machine I/O over ROS 2, algorithm side (docs/machine_io.md §7). SIM only.

- `convert`: sensor frames <-> standard ROS sensor messages, the info message, the
  convenience intent entries (TwistStamped / JointState -> `IntentBook`).
- `safe`: `safe_subscribe` (refuses the evaluation namespace).
- `node`: `IoClientNode`, the base of the nodes below (contract sha check, feedback, sensors).
- `controller_node`: intent -> RAW command (realtime or lockstep); `encoder_node` is its
  deprecated name.
- `samples`: replaceable example algorithms (localizer, path follower, implement sequence).

The SIM side (sensor publishing, info, evaluation ground truth) is in
`coaria.adapters.ros2.bridge`. Nothing in this package reads simulator state or ground truth
(tests/test_gt_isolation.py scans it). Importing the package does not import rclpy; `safe`
needs no ROS at all.
"""
