"""ROS 2 bridge for an external topic set (docs/ext_topics_bridge.md). Simulation only.

An external ROS 2 topic set (com3_msgs) on top of COARIA simulators: `/<m>/front_cmd`, `/<m>/cmd_vel`,
`/<m>/track_cmd`, `/<m>/emg_stop_cmd` in; `/<m>/joint_states`, `/<m>/odom_pose`,
`/<m>/global_pose`, `/clock` out. Message types: `com3_msgs` (fetched and built at image build
time, never vendored), `sensor_msgs`, `nav_msgs`, `geometry_msgs`, `std_msgs`.

Importing this package does not import rclpy. `mapping` (conversions, command expiry) and
`machines` (simulator adapters) are ROS-free; `bridge` needs rclpy and com3_msgs.
"""
