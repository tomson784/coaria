"""Machine I/O sample nodes (ROS 2; SIM only). REPLACEABLE EXAMPLES of "each
user's own algorithm": they consume only the published contract (sensor topics of the suite,
RAW feedback, machine_io/info) and output motion intent. No ground truth, no simulator import.

- `gnss_localizer`: rear-axle pose from the two GNSS antennas + articulation encoder, IMU yaw
  rate and wheel speed between fixes (`coaria.machine_io.samples.GnssLocalizer`) ->
  `<ns>/sample/odom` (nav_msgs/Odometry). A minimal example, not a tuned estimator.
- `path_follower`: pure pursuit (`coaria.control.path_following`) on `<ns>/sample/odom` ->
  `<ns>/intent/twist` (TwistStamped).
- `implement_sequence`: boom / bucket sequence (`coaria.control.front_sequence`, velocity
  mode) on the suite's boom / bucket encoders -> `<ns>/intent/implement` (JointState).

Importing this package does not import rclpy; the modules do.
"""
