"""ext_topics sample nodes (ROS 2 side, SIM only): they use external topics only.

- `path_follower`: pure pursuit on `global_pose` (simulated GNSS) or `odom_pose`, publishes
  `cmd_vel`.
- `front_controller`: implement sequence on `joint_states`, publishes `front_cmd`
  (position or velocity mode).
- `dig_and_drive`: drive along a path to the pile, then run the implement sequence.

Inputs are what a real machine also provides (joint_states, odom_pose, global_pose as the
GNSS analogue); no simulator ground truth. The algorithms are ROS-free in
`coaria.control.path_following` and `coaria.control.front_sequence`. Importing this package
does not import rclpy; `node` and the sample modules do (and need com3_msgs).
"""
