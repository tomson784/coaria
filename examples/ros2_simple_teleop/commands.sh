# Standard-message teleop sample (docs/ros2.md §19): commands to copy, one machine at a time.
# Not a script to run as a whole.
#
# 1) Terminal 1: start the Genesis SIM bridge and the relay for one machine
#      scripts/ros2_simple_teleop.sh up cad_wl        # or cad_backhoe, cad_backhoe20, cad_dozer, cad_truck
# 2) Terminal 2: a ROS shell in the same network, then the lines of that machine below
#      scripts/ros2_simple_teleop.sh shell
# 3) Ctrl-C stops `ros2 topic pub`; 0.5 s later the relay sends 0 (drives stop, joints hold).
# 4) scripts/ros2_simple_teleop.sh down
#
# cmd_vel (geometry_msgs/Twist): linear.x m/s (forward +), angular.z rad/s (left +).
#   angular.z is the yaw rate on cad_backhoe / cad_backhoe20 / cad_dozer / cad_truck (left and
#   right drives) and the articulation rate on cad_wl (its steering joint).
# joint_cmd (sensor_msgs/JointState): name + velocity (rad/s), URDF joint names; only the
#   joints named move, the others keep their own timeout. position / effort are ignored.
# Values beyond the converter's range are clamped by the relay (it logs a warning).

# ---------------------------------------------------------------- cad_wl (/wheel_loader)
ros2 topic pub -r 10 /wheel_loader/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 1.0}, angular: {z: 0.1}}"
ros2 topic pub -r 10 /wheel_loader/joint_cmd sensor_msgs/msg/JointState "{name: [boom_joint], velocity: [0.2]}"
ros2 topic pub -r 10 /wheel_loader/joint_cmd sensor_msgs/msg/JointState "{name: [boom_joint, bucket_joint], velocity: [-0.2, 0.5]}"
# joints: articulation_joint (left +, max 0.5), boom_joint (raise +, max 0.35),
#         bucket_joint (curl +, max 0.8); travel max 3.0 m/s
ros2 topic echo /wheel_loader/joint_states

# ---------------------------------------------------------------- cad_backhoe, cad_backhoe20 (/backhoe)
ros2 topic pub -r 10 /backhoe/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}, angular: {z: 0.2}}"
ros2 topic pub -r 10 /backhoe/joint_cmd sensor_msgs/msg/JointState "{name: [swing_joint], velocity: [0.3]}"
ros2 topic pub -r 10 /backhoe/joint_cmd sensor_msgs/msg/JointState "{name: [boom_joint, arm_joint, bucket_joint], velocity: [0.2, -0.3, 0.4]}"
# joints: swing_joint (max 0.7), boom_joint (0.4), arm_joint (0.5), bucket_joint (0.8)
ros2 topic echo /backhoe/joint_states

# ---------------------------------------------------------------- cad_dozer (/dozer)
ros2 topic pub -r 10 /dozer/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 1.0}, angular: {z: 0.0}}"
ros2 topic pub -r 10 /dozer/joint_cmd sensor_msgs/msg/JointState "{name: [blade_lift_joint], velocity: [0.1]}"
# joints: blade_lift_joint (max 0.25), blade_tilt_joint (max 0.1)
ros2 topic echo /dozer/joint_states

# ---------------------------------------------------------------- cad_truck (/truck)
ros2 topic pub -r 10 /truck/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 1.0}, angular: {z: 0.1}}"
ros2 topic pub -r 10 /truck/joint_cmd sensor_msgs/msg/JointState "{name: [bed_joint], velocity: [-0.15]}"
# joints: bed_joint (negative raises the bed, max 0.25). The 6 wheels are driven left / right
#         from cmd_vel (skid steering in the sample: the joint command has no steering input)
ros2 topic echo /truck/joint_states

# ---------------------------------------------------------------- any machine
# feedback is published every tick (100 Hz) with keep-last-1: `ros2 topic echo` may print
# "A message was lost!!!" between messages (the CLI skipping samples; the relay is not affected).
ros2 topic echo /wheel_loader/feedback --field values        # encoder values (names: --field names)
ros2 topic echo /wheel_loader/feedback --field applied_inputs # what the bridge applies now
ros2 topic echo /wheel_loader/bridge_status
